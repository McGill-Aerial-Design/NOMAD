// SPDX-License-Identifier: Apache-2.0
using System;
using System.Drawing;
using System.Threading;

namespace NOMAD.MissionPlanner
{
    // One pooled depth grid for one source frame, with the aircraft/camera estimate captured for that frame.
    // Airframe: share of the aircraft's own pixels per cell of its finer grid; null unless MarkAirframe is on.
    internal sealed class VideoDepthSample
    {
        internal float[] Grid { get; }
        internal float[] Airframe { get; }
        internal Size ImageSize { get; }
        internal long Generation { get; }
        internal long ReceivedTicks { get; }
        // Stopwatch time the depth lane published this sample (it is created at publication), for the latency report.
        internal long PublishedTicks { get; }
        internal VideoMotionSnapshot Motion { get; }
        internal double AgeSeconds =>
            (System.Diagnostics.Stopwatch.GetTimestamp() - ReceivedTicks) / (double)System.Diagnostics.Stopwatch.Frequency;
        internal VideoDepthSample(float[] grid, float[] airframe, Size image, long generation, long received,
            VideoMotionSnapshot motion)
        {
            Grid = grid; Airframe = airframe; ImageSize = image; Generation = generation; ReceivedTicks = received; Motion = motion;
            PublishedTicks = System.Diagnostics.Stopwatch.GetTimestamp();
        }
    }

    internal sealed partial class VideoSession
    {
        private bool _depthEnabled;
        private string _depthStatus, _depthError;
        private long _depthRevision;
        private VideoDepthSample _pendingDepth;
        // Depth frames offered per second. Measured 2026-12-11 (video case "native tracking latency under depth load",
        // RTX 3060 Laptop GPU, 1920x1080, 3 runs): with the CPU Object tracker, depth at 30 Hz kept the tracker update
        // p95 within 5% of the p95 without depth. DirectML depth took 33-58 ms a frame with IPC, so the lane paced
        // itself to 23-30 Hz. The GPU tracker shares the GPU through the worker's GpuGate: its p95 rose up to 10% at
        // 5 Hz, and 5-224% at 10-30 Hz. With it, depth stays at SlowDepthHz, as before.
        internal const int DepthOfferHz = 30;
        // The GPU Object tracker, and airframe learning: it votes 6 depth frames a hold, which span 1.2 s at 5 Hz.
        internal const int SlowDepthHz = 5;

        // Run the airframe model on each depth frame. Only learning the airframe mask needs it.
        internal bool MarkAirframe { get => _markAirframe; set => _markAirframe = value; }
        private volatile bool _markAirframe;
        internal bool DepthEnabled { get { lock (_gate) { return _depthEnabled; } } }
        internal string DepthStatus { get { lock (_gate) { return _depthStatus; } } }

        // Depth needs the isolated media child; in-process fixtures have no depth model.
        internal void ConfigureDepth(bool enabled)
        {
            lock (_gate)
            {
                ++_depthRevision; _pendingDepth = null;
                _depthEnabled = enabled && _isolated;
                _depthError = null;
                if (_depthEnabled) { ClearWorkerError(); }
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
                if (_depth == null)
                {
                    _depth = new MediaWorkerDepth(frame.Image.Size, _token);
                    Status(revision, "Depth: " + _depth.Identity);
                }
                var grid = _depth.Estimate(frame.Image, _owner._markAirframe, _token, out var airframe);
                lock (_owner._gate)
                {
                    if (revision != _owner._depthRevision || generation != _owner._generation) { return; }
                    _owner._pendingDepth = new VideoDepthSample(grid, airframe, frame.Image.Size, generation,
                        frame.ReceivedTicks, frame.Motion);
                }
                _owner.NotifyResult();
            }

            // Turns depth off, unless the operator changed it after the frame that failed.
            internal void Fail(Exception error)
            {
                Release();
                lock (_owner._gate)
                {
                    if (_revision != _owner._depthRevision) { return; }
                    _owner._depthEnabled = false;
                    _owner.SetDepthError("Depth off: " + (IsWorkerFailure(error) ?
                        "the media worker stopped (" + MediaWorkerHost.LastFailure + ")." :
                        MediaWire.OperatorError(error.GetBaseException().Message)));
                }
            }

            private void Status(long revision, string status)
            { lock (_owner._gate) { if (revision == _owner._depthRevision) { _owner._depthStatus = status; } } }

            private void Release()
            {
                var depth = _depth; _depth = null;
                // A failed release stops the media worker, and OnMediaWorkerFailed tells the operator.
                Guard.Try("Depth release", () => depth?.Dispose(), Guard.LogOnly);
            }

            public void Dispose() { Release(); }
        }
    }
}
