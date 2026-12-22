// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using System.Drawing;
using System.Threading;

namespace NOMAD.MissionPlanner
{
    internal sealed partial class VideoSession
    {
        private readonly Func<CancellationToken, VisualTrackingMode, IVisualTracker> _createTracker;
        private RegionSelection _pendingSelection;
        private CancellationTokenSource _selectionCancellation;
        private long _selectionRevision, _identityLostRevision = -1;
        private bool _trackerReady, _selectionFound, _selectionActive, _trackerLoading;
        private VisualTrackingMode _trackerMode;
        private string _trackerError;
        internal bool TrackerLoading { get { lock (_gate) { return _trackerLoading; } } }
        internal bool TrackerReady { get { lock (_gate) { return _trackerReady; } } }
        internal string TrackerError { get { lock (_gate) { return _trackerError; } } }
        internal bool IsRegionCurrent(long revision)
        { lock (_gate) { return _selectionFound && revision == _selectionRevision && _state == VideoState.Streaming; } }
        internal bool HasRegion(long revision)
        { lock (_gate) { return _selectionActive && revision == _selectionRevision && _state == VideoState.Streaming; } }

        // The selection ended because the tracker cannot tell which object is the target.
        internal bool IdentityLost(long revision) { lock (_gate) { return revision == _identityLostRevision; } }

        internal long RequestRegion(VideoFrame source, RectangleF bounds, VisualTrackingMode mode = VisualTrackingMode.Object)
        {
            if (source?.Fresh != true || !ValidRegion(bounds, source.Image.Size, true)) { return 0; }
            lock (_gate)
            {
                if (_createTracker == null || _trackerLoading || (!_trackerReady && mode == _trackerMode) ||
                    _state != VideoState.Streaming || source.Generation != _generation || !source.Fresh)
                { return 0; }
                var retained = source.Retain();
                RetireRegion();
                _pendingSelection = new RegionSelection
                { Frame = retained, Bounds = bounds, Sequence = source.Sequence,
                    Generation = source.Generation, ReceivedTicks = source.ReceivedTicks, Mode = mode };
                _selectionActive = true;
                ClearPendingFrame();
                return _selectionRevision;
            }
        }

        internal void RetireRegion()
        {
            lock (_gate)
            {
                ++_selectionRevision;
                _selectionFound = false;
                _selectionActive = false;
                _pendingTracking = null; _trackingSequence = 0;
                CancelLater(_selectionCancellation);
                _pendingSelection?.Dispose(); _pendingSelection = null;
            }
        }

        private static bool ValidRegion(RectangleF bounds, Size image, bool initial)
        {
            float minimum = initial ? 8 * Math.Max(1, Math.Max(image.Width, image.Height) / 640f) : 1;
            return VideoDetection.Finite(bounds.X) && VideoDetection.Finite(bounds.Y) &&
                VideoDetection.Finite(bounds.Width) && VideoDetection.Finite(bounds.Height) &&
                bounds.X >= 0 && bounds.Y >= 0 && bounds.Width >= minimum && bounds.Height >= minimum &&
                bounds.Right <= image.Width && bounds.Bottom <= image.Height;
        }

        private sealed class RegionSelection : IDisposable
        {
            internal VideoFrame Frame;
            internal Bitmap Image => Frame.Image;
            internal RectangleF Bounds;
            internal VisualTrackingMode Mode;
            internal long Sequence, ReceivedTicks, Generation;
            public void Dispose() => Frame.Dispose();
        }

        // The tracking lane owns native state; UI requests retain one immutable source frame.
        private sealed class RegionWorker : IDisposable
        {
            private readonly VideoSession _owner;
            private readonly CancellationToken _token;
            private IVisualTracker _tracker;
            private CancellationTokenSource _cancellation;
            private long _revision;
            private VideoRegionResult _lastResult;
            private VisualTrackingMode _mode;
            private GroundAreaAnchor _groundAnchor;
            private RectangleF _referenceSelection;
            private bool _groundPriorDisabled;
            private long _lastReceivedTicks;
            // Camera pose of the last offered frame that had one, and the target point its turn is measured at.
            private GroundCameraEstimate _shiftPose;
            private PointF _shiftPoint;

            internal RegionWorker(VideoSession owner, CancellationToken token)
            {
                _owner = owner; _token = token;
                lock (owner._gate) { owner._trackerReady = false; owner._trackerError = null; }

            }

            internal void Warm()
            {
                if (_owner._createTracker == null) { return; }
                if (_owner._plainRecovery)
                { lock (_owner._gate) { _owner._trackerReady = true; } return; }
                lock (_owner._gate)
                {
                    _owner._trackerLoading = true;
                    _owner._trackerMode = _owner._trackingProfile.TrackingMode == "Area"
                        ? VisualTrackingMode.Area : VisualTrackingMode.Object;
                }
                try
                {
                    _mode = _owner._trackerMode;
                    _tracker = _owner._createTracker(_token, _mode);
                    lock (_owner._gate) { _owner._trackerReady = true; _owner._trackerError = null; }
                }
                catch (OperationCanceledException) { }
                catch (Exception error)
                {
                    lock (_owner._gate)
                    { _owner._trackerReady = false; _owner._trackerError = error.Message + " Video continues."; }
                    Log.Error("Tracker load unavailable: " + error.GetType().Name);
                }
                finally { lock (_owner._gate) { _owner._trackerLoading = false; } }
            }

            internal VideoRegionResult Update(Bitmap image, long received, long sequence, VideoMotionSnapshot motion)
            {
                RegionSelection selection;
                long revision;
                lock (_owner._gate)
                {
                    revision = _owner._selectionRevision;
                    selection = _owner._pendingSelection; _owner._pendingSelection = null;
                }
                using (selection)
                try
                {
                    if (revision != _revision)
                    { Clear(_cancellation == null && (selection == null || selection.Mode == _mode)); _revision = revision; }
                    if (selection != null)
                    {
                        double age = (Stopwatch.GetTimestamp() - selection.ReceivedTicks) / (double)Stopwatch.Frequency;
                        if (age < 0 || age >= .5 || image.Size != selection.Image.Size || sequence <= selection.Sequence ||
                            selection.Generation != _owner.Generation)
                        { return Lost("Selection expired; select the current image again"); }
                        _mode = selection.Mode;
                        _referenceSelection = selection.Bounds;
                        if (_tracker == null)
                        {
                            lock (_owner._gate)
                            { _owner._trackerLoading = true; _owner._trackerMode = _mode; _owner._trackerError = null; }
                            try
                            {
                                _tracker = _owner._createTracker(_token, _mode);
                                lock (_owner._gate) { _owner._trackerReady = true; _owner._trackerError = null; }
                            }
                            catch (OperationCanceledException) { throw; }
                            catch (Exception error)
                            {
                                lock (_owner._gate)
                                { _owner._trackerReady = false; _owner._trackerError = error.Message + " Video continues."; }
                                return Lost("Tracker unavailable; choose another mode or restart video");
                            }
                            finally { lock (_owner._gate) { _owner._trackerLoading = false; } }
                            if (!selection.Frame.Fresh)
                            { return Lost("Tracker ready; select the current image again", keepWarm: true); }
                        }
                        _cancellation = CancellationTokenSource.CreateLinkedTokenSource(_token);
                        lock (_owner._gate)
                        {
                            if (revision != _owner._selectionRevision) { CancelLater(_cancellation); }
                            _owner._selectionCancellation = _cancellation;
                        }
                        _tracker.Initialize(selection.Image, selection.Bounds, _cancellation.Token);
                        _shiftPose = selection.Frame.Motion?.IsCurrent == true ? selection.Frame.Motion.Orientation : null;
                        _shiftPoint = new PointF(selection.Bounds.X + selection.Bounds.Width / 2,
                            selection.Bounds.Y + selection.Bounds.Height / 2);
                    }
                    if (_tracker == null || _cancellation == null) { return _lastResult; }
                    PointF? hint = GroundHint(image.Size, motion);
                    bool gap = _lastReceivedTicks != 0 && (received <= _lastReceivedTicks ||
                        (received - _lastReceivedTicks) / (double)Stopwatch.Frequency >= .5);
                    _lastReceivedTicks = received;
                    var context = new VisualFrameContext(_mode == VisualTrackingMode.Area ? hint :
                        CameraShift(image.Size, motion), gap);
                    var result = _tracker.Update(image, _cancellation.Token, context);
                    bool found = result.Found && result.Bounds.HasValue && result.AimPoint.HasValue &&
                        ValidRegion(result.Bounds.Value, image.Size, false) &&
                        new RectangleF(0, 0, image.Width, image.Height).Contains(result.AimPoint.Value);
                    if (result.Found && !found) { return Lost("Invalid visual result; select again"); }
                    _token.ThrowIfCancellationRequested();
                    bool current;
                    lock (_owner._gate)
                    { current = _revision == _owner._selectionRevision; if (current) { _owner._selectionFound = found; } }
                    if (!current) { Clear(); return null; }
                    if (result.State == VisualTrackingState.Lost) { return Lost(result.Status); }
                    if (result.State == VisualTrackingState.IdentityLost)
                    { return Lost(result.Status, state: result.State); }
                    if (found) { _shiftPoint = result.AimPoint.Value; }
                    if (found && hint.HasValue)
                    {
                        float radius = VisualFrameContext.PriorSearchRadius(image.Size, _referenceSelection);
                        if (Math.Abs(result.AimPoint.Value.X - hint.Value.X) > radius ||
                            Math.Abs(result.AimPoint.Value.Y - hint.Value.Y) > radius)
                        { _groundPriorDisabled = true; _groundAnchor = null; hint = null; }
                    }
                    if (found && _mode == VisualTrackingMode.Area && _owner._trackingProfile.GroundPredictionEnabled &&
                        !_groundPriorDisabled && _groundAnchor == null && motion?.IsCurrent == true &&
                        motion.Camera != null)
                    { GroundProjection.TryCreateAnchor(_owner._trackingProfile, image.Size, result.AimPoint.Value,
                        motion.Camera, motion.Camera.GroundHeightAboveHomeMeters, out _groundAnchor); }
                    return _lastResult = new VideoRegionResult(_revision, _mode, result, hint);
                }
                catch (OperationCanceledException) { Clear(); _token.ThrowIfCancellationRequested(); return null; }
                catch (Exception) { return Lost("Selection failed; choose a larger textured region"); }
            }

            private VideoRegionResult Lost(string status, bool keepWarm = false,
                VisualTrackingState state = VisualTrackingState.Lost)
            {
                bool current;
                lock (_owner._gate)
                {
                    current = _revision == _owner._selectionRevision;
                    if (current) { _owner._selectionFound = false; _owner._selectionActive = false; }
                    // With the end of the selection, not with its sample: the view can see the end first.
                    if (current && state == VisualTrackingState.IdentityLost) { _owner._identityLostRevision = _revision; }
                }
                Clear(keepWarm);
                if (!current) { return null; }
                return _lastResult = new VideoRegionResult(_revision, _mode,
                    new VisualTrackingResult(state, status));
            }

            private PointF? GroundHint(Size image, VideoMotionSnapshot motion)
            {
                if (_mode != VisualTrackingMode.Area || !_owner._trackingProfile.GroundPredictionEnabled ||
                    _groundPriorDisabled || motion?.IsCurrent != true) { return null; }
                if (_groundAnchor != null && !ReferenceEquals(_groundAnchor.Epoch, motion.Epoch)) { _groundAnchor = null; }
                return GroundProjection.TryProjectAnchor(_owner._trackingProfile, image, _groundAnchor,
                    motion.Camera, out var point) ? point : (PointF?)null;
            }

            // Object mode: image shift of a static point at the target since the previous offered frame, from the
            // reported camera turn. Null without a calibrated pose, so tracking then works as without a pose.
            private PointF? CameraShift(Size image, VideoMotionSnapshot motion)
            {
                var before = _shiftPose;
                var after = motion?.IsCurrent == true ? motion.Orientation : null;
                if (after != null) { _shiftPose = after; }
                return before != null && after != null && GroundProjection.TryRotationShift(_owner._trackingProfile,
                    image, before, after, _shiftPoint, out var shift) ? shift : (PointF?)null;
            }

            private void Clear(bool keepWarm = false)
            {
                bool keepTracker = keepWarm && _cancellation == null;
                var source = _cancellation;
                _cancellation = null;
                _lastResult = null;
                _groundAnchor = null;
                _groundPriorDisabled = false;
                _lastReceivedTicks = 0; _shiftPose = null;
                lock (_owner._gate)
                { if (ReferenceEquals(_owner._selectionCancellation, source)) { _owner._selectionCancellation = null; } }
                try { if (!keepTracker) { _tracker?.Dispose(); } }
                finally { if (!keepTracker) { _tracker = null; } source?.Dispose(); }
            }

            public void Dispose()
            {
                Clear();
                lock (_owner._gate) { _owner._trackerReady = false; _owner._selectionFound = false; }
            }
        }
    }
}
