// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using System.Drawing;
using System.Threading;
using System.Threading.Tasks;

namespace NOMAD.MissionPlanner
{
    // One depth frame for the 3D map: the view grid, its cell colours and the video pixels it came from.
    internal sealed class MapFrame
    {
        internal GroundCameraEstimate Camera { get; }
        internal float[] Grid { get; }
        internal int[] Colours { get; }
        internal Size Image { get; }
        internal VideoInputProfile Calibration { get; }
        // Image pixels of the tracked target's box, left out because it moves; null when none.
        internal RectangleF? Mover { get; }
        internal int[] Pixels { get; set; }
        internal long Generation { get; set; }

        internal MapFrame(GroundCameraEstimate camera, float[] grid, int[] colours, Size image,
            VideoInputProfile calibration, RectangleF? mover, int[] pixels = null)
        {
            Camera = camera; Grid = grid; Colours = colours; Image = image; Calibration = calibration; Mover = mover;
            Pixels = pixels;
        }
    }

    // Builds the 3D map's terrain heights, ground texture and object splats on one worker thread, so the video
    // never waits for it. The depth lane copies a frame's pixels into one reused buffer only while the worker is
    // idle (Capture); the UI thread then offers the matching depth sample (Offer) and the worker runs it. A
    // frame that arrives while the worker is busy is dropped. For viewing only: nothing here reaches flight
    // control, and the obstacle scan keeps its own level-ground depth.
    internal sealed class TerrainMapper
    {
        // At most this many frames per second, and none while hovering in place.
        internal const double MinimumIntervalSeconds = .25, HoverSeconds = 2, HoverMeters = .5, HoverDegrees = 2;
        // A 5 degree pose error moves a 30 m point 2.6 m: frames taken while the view turns fast smear colour.
        internal const double MaximumTurnDegreesPerSecond = DepthMap.MaximumTurnDegreesPerSecond;
        private readonly object _gate = new object(), _captureGate = new object();
        private readonly ParallelOptions _parallel =
            new ParallelOptions { MaxDegreeOfParallelism = Math.Max(1, Environment.ProcessorCount / 2) };
        private readonly long _startTicks = Stopwatch.GetTimestamp();
        private object _epoch;
        private long _generation;
        // Capture state, under _captureGate.
        private int[] _pixels;
        private Size _pixelSize;
        private long _captured, _captures, _nextCaptureTicks;
        private bool _running;
        // Last offered heading and time (turn filter) and last accepted pose (hover check).
        private double _offeredHeading = double.NaN, _offeredSeconds;
        private double _lastEast, _lastNorth, _lastHeading = double.NaN, _lastSeconds;

        internal TerrainHeights Terrain { get; }
        internal GroundTexture Ground { get; }
        internal SplatCloud Splats { get; } = new SplatCloud();
        internal int Frames { get; private set; }
        internal int Refused { get; private set; }
        internal double LastMilliseconds { get; private set; }

        internal TerrainMapper()
        {
            Terrain = new TerrainHeights(_parallel);
            Ground = new GroundTexture(_parallel);
        }

        // Readers on the UI thread take this lock with Monitor.TryEnter and skip a refresh while the worker runs.
        internal object Gate => _gate;

        internal void Clear()
        {
            Interlocked.Increment(ref _generation);
            lock (_gate) { ClearLocked(); }
        }

        private void ClearLocked()
        {
            Terrain.Clear(); Ground.Clear(); Splats.Clear(); _epoch = null; Frames = Refused = 0;
        }

        // Depth lane: copies the image's pixels for the map when the worker is idle and a frame is due. Returns the
        // capture number to offer with this image's depth sample, or 0.
        internal long Capture(Bitmap image)
        {
            lock (_captureGate)
            {
                long now = Stopwatch.GetTimestamp();
                if (_running || now < _nextCaptureTicks || image.Width < 2 || image.Height < 2) { return 0; }
                if (_pixels?.Length != image.Width * image.Height) { _pixels = new int[image.Width * image.Height]; }
                MediaPixels.CopyPixels(image, _pixels);
                _pixelSize = image.Size;
                _nextCaptureTicks = now + (long)(MinimumIntervalSeconds * Stopwatch.Frequency);
                return _captured = ++_captures;
            }
        }

        // UI thread: starts the worker on frame when capture is the latest capture, of the same image size, and the
        // view is neither hovering nor turning fast. Returns false when the frame was not taken.
        internal bool Offer(MapFrame frame, long capture)
        {
            double seconds = Seconds();
            frame.Generation = Interlocked.Read(ref _generation);
            lock (_captureGate)
            {
                if (_running || capture == 0 || capture != _captured || frame.Image != _pixelSize ||
                    !DepthMap.TryLocal(frame.Camera, out double east, out double north, out _)) { return false; }
                double heading = frame.Camera.HeadingDegrees, elapsed = seconds - _offeredSeconds;
                bool turning = GroundProjection.Finite(_offeredHeading) && elapsed > 0 && elapsed < 1 &&
                    Turn(heading, _offeredHeading) / elapsed > MaximumTurnDegreesPerSecond;
                _offeredHeading = heading; _offeredSeconds = seconds;
                if (turning) { return false; }
                double moved = Math.Sqrt(Math.Pow(east - _lastEast, 2) + Math.Pow(north - _lastNorth, 2));
                if (GroundProjection.Finite(_lastHeading) && seconds - _lastSeconds < HoverSeconds &&
                    Turn(heading, _lastHeading) < HoverDegrees && moved < HoverMeters) { return false; }
                _lastEast = east; _lastNorth = north; _lastHeading = heading; _lastSeconds = seconds;
                _running = true; _captured = 0;
                frame.Pixels = _pixels;
            }
            Task.Run(() =>
            {
                try { Process(frame); }
                catch (Exception error) { Log.Error("3D map frame failed: " + error.GetType().Name); }
                finally { lock (_captureGate) { _running = false; } }
            });
            return true;
        }

        // Worker (or a test): adds one frame. A frame from before a Clear is dropped; a new HOME, reboot or link
        // (a new camera epoch) starts the map over.
        internal bool Process(MapFrame frame)
        {
            long started = Stopwatch.GetTimestamp();
            lock (_gate)
            {
                if (frame.Generation != Interlocked.Read(ref _generation) || frame.Pixels == null ||
                    frame.Pixels.Length != frame.Image.Width * frame.Image.Height ||
                    !DepthMap.TryLocal(frame.Camera, out double east, out double north, out double up)) { return false; }
                if (!ReferenceEquals(_epoch, frame.Camera.Epoch)) { ClearLocked(); _epoch = frame.Camera.Epoch; }
                Terrain.Fallback = frame.Camera.GroundHeightAboveHomeMeters;
                if (Terrain.Keyframe(east, north, up) && Terrain.Add(new TerrainView(east, north, up, frame.Camera,
                    frame.Calibration, frame.Pixels, frame.Image.Width, frame.Image.Height)))
                { Splats.Settle(Terrain, east, north, up); }
                var scaled = ScaledDepth.Create(frame.Camera, frame.Grid, frame.Image, frame.Calibration, Terrain);
                if (scaled == null || !Splats.Add(scaled, frame.Colours, Terrain, frame.Mover)) { Refused++; return false; }
                Ground.Add(scaled, frame.Pixels, frame.Image.Width, frame.Image.Height, Terrain, frame.Mover, Seconds());
                Frames++;
                LastMilliseconds = (Stopwatch.GetTimestamp() - started) * 1000.0 / Stopwatch.Frequency;
                return true;
            }
        }

        private static double Turn(double a, double b) => Math.Abs(((a - b) % 360 + 540) % 360 - 180);

        private double Seconds() => (Stopwatch.GetTimestamp() - _startTicks) / (double)Stopwatch.Frequency;
    }
}
