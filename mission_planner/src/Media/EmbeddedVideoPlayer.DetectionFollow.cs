// SPDX-License-Identifier: Apache-2.0
using System.Diagnostics;
using System.Drawing;
using System.Threading;
using Media = System.Windows.Media;

namespace NOMAD.MissionPlanner
{
    // Detection-led following: a clicked, re-found or automatically chosen detection seeds the visual tracker,
    // and the gimbal moves only after that tracker verifies the region and StartTracking's interlocks pass.
    public partial class EmbeddedVideoPlayer
    {
        private const double FollowMemorySeconds = 3;
        // A click that did not move the gimbal in this time does not move it later.
        private const double FollowClickSeconds = 5;
        private volatile bool _followWhenReady, _autoFollow;
        private string _followLabel;
        private RectangleF _followBounds;
        private long _followSeenTicks;
        // The gimbal claim at the request. A newer claim is a tracking that started later, also in another window.
        private long _followClaim;
        // Counts the cancels, which can come from other threads. A target from before the last cancel gives no request.
        private int _followCancels, _targetCancels;

        internal bool AutoFollow => _autoFollow;

        internal void SetAutoFollow(bool enabled)
        {
            ValidateUiThread();
            if (_autoFollow == enabled) { return; }
            if (!enabled) { CancelFollow(); UpdateVisionStatus(); return; }
            // EnableDetection ends an older request, so it comes first.
            if (!_session.DetectionEnabled) { EnableDetection(true); }
            _followClaim = GimbalController.CurrentTrackingClaim;
            _targetCancels = Volatile.Read(ref _followCancels);
            _autoFollow = true;
            lock (_visionGate) { RecordTrackingEvent("auto-follow-enabled"); }
            UpdateVisionStatus();
        }

        // Ends each request that can move the gimbal later: Auto follow, a clicked detection, the memory of a lost
        // target and a click that waits for the double-click time. Only the operator makes a new one.
        private void CancelFollow()
        {
            Interlocked.Increment(ref _followCancels);
            ForgetFollowTarget();
            _clickFollows = false;
            if (!_autoFollow) { return; }
            _autoFollow = false;
            lock (_visionGate)
            {
                _trackingEnd = _trackingEnd?.Replace(AutoAgain, SelectAgain);
                RecordTrackingEvent("auto-follow-disabled");
            }
        }

        private void ForgetFollowTarget() { _followWhenReady = false; _followLabel = null; }

        // The tracker does not know which object is the target: NOMAD must not select one of them.
        private void LoseTarget(string reason, string ended)
        {
            if (_session.IdentityLost(_regionRevision)) { CancelFollow(); }
            RetireTarget(reason, ended);
        }

        private bool FollowClicked(VideoFrame frame, VideoDetection detection)
        {
            if (!FollowDetection(frame, detection)) { return false; }
            _followClaim = GimbalController.CurrentTrackingClaim;
            return true;
        }

        private bool FollowDetection(VideoFrame frame, VideoDetection detection)
        {
            if (!RequestRegion(frame, detection.Bounds, detection.Label)) { return false; }
            _followWhenReady = true;
            return true;
        }

        // Runs once per UI frame after the latest tracking sample has been applied.
        private void UpdateDetectionFollow()
        {
            if (!_showControls) { return; }
            bool requested = _autoFollow || _followWhenReady;
            if ((requested && !_session.DetectionEnabled) ||
                ((requested || _followLabel != null) && _followClaim != GimbalController.CurrentTrackingClaim))
            { CancelFollow(); }
            bool current = _targetCancels == Volatile.Read(ref _followCancels);
            if (!current) { ForgetFollowTarget(); }
            if (_followWhenReady && !_autoFollow &&
                (Stopwatch.GetTimestamp() - _selectionStartedTicks) / (double)Stopwatch.Frequency > FollowClickSeconds)
            { _followWhenReady = false; }
            RectangleF? region;
            string label;
            bool ready;
            lock (_visionGate) { region = _selectedRegion; label = _selectedLabel; ready = _regionReady; }
            if (region.HasValue)
            {
                if (current && label != null && ready && (_followWhenReady || IsTracking))
                { _followLabel = label; _followBounds = region.Value; _followSeenTicks = Stopwatch.GetTimestamp(); }
                // An explicit refusal (calibration, limits, telemetry) ends the request; a transient one retries.
                if (_followWhenReady && ready && !IsTracking && (StartTracking() || _trackingFeedback != null))
                { _followWhenReady = false; }
                return;
            }
            _followWhenReady = false;
            // The session refuses a new target, and the refusal would replace the cause on the screen.
            if (_session.StreamFault != null) { return; }
            var frame = _displayedVideoFrame;
            if (frame?.Fresh != true || frame.Generation != _session.Generation || !CurrentDetections(frame)) { return; }
            float minimum = DetectionTargeting.MinimumSize(frame.Image.Size);
            VideoDetection next = null;
            if (_followLabel != null &&
                (Stopwatch.GetTimestamp() - _followSeenTicks) / (double)Stopwatch.Frequency <= FollowMemorySeconds)
            { next = DetectionTargeting.Reacquire(frame.Detections, _followLabel, _followBounds, minimum); }
            else { _followLabel = null; }
            if (next == null && _autoFollow && _trackingMode == VisualTrackingMode.Object)
            { next = DetectionTargeting.Auto(frame.Detections, frame.Image.Size, minimum); }
            if (next != null) { FollowDetection(frame, next); }
        }

        private static readonly Media.Pen ConfirmationPen = Pen(WpfTheme.Brush(NOMADTheme.OVERLAY_DETECTION, 255), 3);

        // Yellow is the verified tracker region; green corners and a caption show the detector agreeing with it.
        private static void PaintConfirmation(VideoSurface surface, Media.DrawingContext graphics, RectangleF display,
            VideoDetection detection, RectangleF area)
        {
            float arm = System.Math.Max(6, System.Math.Min(display.Width, display.Height) / 4);
            foreach (var corner in new[] { new PointF(display.Left, display.Top), new PointF(display.Right, display.Top),
                new PointF(display.Left, display.Bottom), new PointF(display.Right, display.Bottom) })
            {
                float x = corner.X == display.Left ? arm : -arm, y = corner.Y == display.Top ? arm : -arm;
                graphics.DrawLine(ConfirmationPen, At(corner.X, corner.Y), At(corner.X + x, corner.Y));
                graphics.DrawLine(ConfirmationPen, At(corner.X, corner.Y), At(corner.X, corner.Y + y));
            }
            DrawLabel(surface, graphics, detection.Label + " " + detection.Confidence.ToString("0.00") + " · tracked",
                RegionPen.Brush, display.X, display.Y, 0, 1, area);
        }
    }
}
