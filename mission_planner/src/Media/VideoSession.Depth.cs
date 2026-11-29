// SPDX-License-Identifier: Apache-2.0
using System;
using System.Drawing;
using System.Threading;

namespace NOMAD.MissionPlanner
{
    // One pooled depth grid for one source frame, with the aircraft/camera estimate captured for that frame.
    internal sealed class VideoDepthSample
    {
        internal float[] Grid { get; }
        internal Size ImageSize { get; }
        internal long Generation { get; }
        internal long ReceivedTicks { get; }
        internal VideoMotionSnapshot Motion { get; }
        // Finer median disparity grid and the mean frame colour of each of its cells, for the 3D map's splats.
        internal float[] ViewGrid { get; }
        internal int[] Colours { get; }
        // The 3D map's capture of this frame's pixels (TerrainMapper.Capture), or 0.
        internal long MapCapture { get; }
        internal double AgeSeconds =>
            (System.Diagnostics.Stopwatch.GetTimestamp() - ReceivedTicks) / (double)System.Diagnostics.Stopwatch.Frequency;
        internal VideoDepthSample(float[] grid, Size image, long generation, long received, VideoMotionSnapshot motion,
            float[] view = null, int[] colours = null, long mapCapture = 0)
        {
            Grid = grid; ImageSize = image; Generation = generation; ReceivedTicks = received; Motion = motion;
            ViewGrid = view; Colours = colours; MapCapture = mapCapture;
        }
    }

    internal sealed partial class VideoSession
    {
        private bool _depthEnabled;
        private string _depthStatus;
        private long _depthRevision;
        private VideoDepthSample _pendingDepth;

        // Set once by the player before streaming: copies a depth frame's pixels for the 3D map (depth lane).
        internal Func<System.Drawing.Bitmap, long> MapCapture { get; set; }

        internal bool DepthEnabled { get { lock (_gate) { return _depthEnabled; } } }
        internal string DepthStatus { get { lock (_gate) { return _depthStatus; } } }

        // Depth needs the isolated media child; in-process fixtures have no depth model.
        internal void ConfigureDepth(bool enabled)
        {
            lock (_gate)
            {
                ++_depthRevision; _pendingDepth = null;
                _depthEnabled = enabled && _isolated;
                _depthStatus = !enabled ? null : _isolated ? "Depth loading" : "Depth needs the media worker.";
            }
        }

        internal VideoDepthSample TakeDepthSample()
        { lock (_gate) { var result = _pendingDepth; _pendingDepth = null; return result; } }

        // Loads lazily on the lane for the frame size it serves; a size or revision change reloads it.
        private sealed class DepthWorker : IDisposable
        {
            private readonly VideoSession _owner;
            private readonly CancellationToken _token;
            private MediaWorkerDepth _depth;
            private long _revision = -1;

            internal DepthWorker(VideoSession owner, CancellationToken token) { _owner = owner; _token = token; }

            internal void Process(VideoFrame frame, long generation)
            {
                bool enabled; long revision;
                lock (_owner._gate) { enabled = _owner._depthEnabled; revision = _owner._depthRevision; }
                if (revision != _revision || _depth?.FrameSize != frame.Image.Size) { Release(); _revision = revision; }
                if (!enabled || _revision < 0) { return; }
                try
                {
                    if (_depth == null)
                    {
                        _depth = new MediaWorkerDepth(frame.Image.Size, _token);
                        Status(revision, "Depth: " + _depth.Identity);
                    }
                    var grid = _depth.Estimate(frame.Image, _token, out var view);
                    var colours = MediaPixels.CellColours(frame.Image, DepthGrid.ViewColumns, DepthGrid.ViewRows);
                    long capture = CaptureForMap(frame.Image);
                    lock (_owner._gate)
                    {
                        if (revision != _owner._depthRevision || generation != _owner._generation) { return; }
                        _owner._pendingDepth = new VideoDepthSample(grid, frame.Image.Size, generation,
                            frame.ReceivedTicks, frame.Motion, view, colours, capture);
                    }
                }
                catch (OperationCanceledException) { throw; }
                catch (Exception error)
                {
                    Release();
                    lock (_owner._gate)
                    {
                        if (revision != _owner._depthRevision) { return; }
                        _owner._depthEnabled = false;
                        _owner._depthStatus = "Depth off: " + MediaWire.OperatorError(error.GetBaseException().Message);
                    }
                    Log.Error("Depth failed: " + error.GetType().Name);
                }
            }

            // The 3D map is for viewing only: its failure must never stop obstacle depth.
            private long CaptureForMap(Bitmap image)
            {
                try { return _owner.MapCapture?.Invoke(image) ?? 0; }
                catch (Exception error) { Log.Error("3D map capture failed: " + error.GetType().Name); return 0; }
            }

            private void Status(long revision, string status)
            { lock (_owner._gate) { if (revision == _owner._depthRevision) { _owner._depthStatus = status; } } }

            private void Release()
            {
                var depth = _depth; _depth = null;
                try { depth?.Dispose(); }
                catch (Exception error) { Log.Error("Depth release failed: " + error.GetType().Name); }
            }

            public void Dispose() { Release(); }
        }
    }
}
