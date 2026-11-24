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
        // Mean frame colour per depth cell, for the 3D map's splat view.
        internal int[] Colours { get; }
        internal double AgeSeconds =>
            (System.Diagnostics.Stopwatch.GetTimestamp() - ReceivedTicks) / (double)System.Diagnostics.Stopwatch.Frequency;
        internal VideoDepthSample(float[] grid, Size image, long generation, long received, VideoMotionSnapshot motion,
            int[] colours = null)
        {
            Grid = grid; ImageSize = image; Generation = generation; ReceivedTicks = received; Motion = motion;
            Colours = colours;
        }
    }

    internal sealed partial class VideoSession
    {
        private bool _depthEnabled;
        private string _depthStatus;
        private long _depthRevision;
        private VideoDepthSample _pendingDepth;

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
                    var grid = _depth.Estimate(frame.Image, _token);
                    var colours = MediaPixels.CellColours(frame.Image, MediaWorkerDepth.Columns, MediaWorkerDepth.Rows);
                    lock (_owner._gate)
                    {
                        if (revision != _owner._depthRevision || generation != _owner._generation) { return; }
                        _owner._pendingDepth = new VideoDepthSample(grid, frame.Image.Size, generation,
                            frame.ReceivedTicks, frame.Motion, colours);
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
