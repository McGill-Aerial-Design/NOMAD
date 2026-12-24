// SPDX-License-Identifier: Apache-2.0
using System.Drawing;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    public partial class EmbeddedVideoPlayer
    {
        internal void SetTrackingMode(VisualTrackingMode mode)
        {
            ValidateUiThread();
            if (_trackingMode == mode) { return; }
            RetireTracking("Tracking mode changed; select again"); _trackingMode = mode;
            if (_trackingModeSelector != null) { _trackingModeSelector.SelectedIndex = (int)mode; }
            UpdateVisionStatus();
        }

        private const string OperatorStop = "Tracking stopped", ManualInput = "Manual gimbal input";
        private const string ScreenStop = "the screen of NOMAD stood still", VideoStop = "the video stood still";
        private const string NoHeading = "no new heading or heartbeat from the aircraft";
        // Why NOMAD ended the gimbal tracking, until the operator starts it, stops it, moves the gimbal or selects a target.
        private string _trackingEnd;

        // The reasons come after "stopped: ". This one is for the start of a line.
        private static string AtStart(string reason) => char.ToUpperInvariant(reason[0]) + reason.Substring(1);

        // Null: the tracking can go on.
        private string TrackingEndCause() => _session.Generation != _trackingVideoGeneration ? "the video started again" :
            _trackingManualRevision != GimbalController.ManualRevision ? ManualInput :
            _trackingClaim != GimbalController.CurrentTrackingClaim ? "tracking started in another video view" :
            !TryAircraftHeading(_trackingTarget, _trackingMav, out _) ? NoHeading : null;

        // The pilot can look at the map at that moment. On the pool, because a toast opens a window.
        private static void TellTrackingEnd(string text)
        {
            Log.Warn(text);
            System.Threading.ThreadPool.QueueUserWorkItem(state => Guard.Try("Gimbal tracking alert", () =>
                NotificationService.Shared?.ShowFailure("Gimbal tracking end", "Gimbal tracking stopped", text), Guard.LogOnly));
        }

        private const string StartAgain = "Click Start tracking.", SelectAgain = "Select the target again.",
            AutoAgain = "Auto follow selects the next target.";

        // In the tracking lock. An older feedback text must not hide the reason.
        private void KeepTrackingEnd(string cause, string next)
        {
            _trackingFeedback = null;
            _trackingEnd = "Gimbal tracking stopped: " + cause.TrimEnd('.') + ". " + next;
            TellTrackingEnd(_trackingEnd);
        }

        // Without a verified target, the operator cannot click Start tracking.
        private string TrackingEndLine() => SelectedRegion.HasValue && !RegionReady
            ? _trackingEnd.Replace(StartAgain, "Searching for the target.") : _trackingEnd;

        // There is no new result. When the tracker gave up the target, the video can still play.
        private void EndWithoutResult()
        {
            if (RetireFailedTarget()) { return; }
            // Without the stream, there is no region too: this is not a usual loss.
            if (_tracking && !_session.HasRegion(_regionRevision) && _session.State == VideoState.Streaming)
            { LoseTarget("Target lost; select again", "target lost"); }
            else if (_tracking && !_session.HasRegion(_regionRevision))
            { RetireTracking("Target lost; select again", "target lost"); }
            else { DisarmTracking(VideoStop); }
        }

        private void DisarmTracking(string reason)
        {
            // The end of the tracker or of the media worker is the first cause of all other reasons.
            if (RetireFailedTarget()) { return; }
            StopFlyFollow(reason);
            // The end of a movement needs Start tracking or a new request, also for the next target of Auto follow.
            if (IsTracking) { CancelFollow(); }
            if (!SelectedRegion.HasValue)
            { RetireTracking(AtStart(reason) + "; select again"); return; }
            lock (_visionGate)
            {
                if (reason == OperatorStop || reason == ManualInput) { _trackingEnd = null; }
                else if (_tracking)
                {
                    KeepTrackingEnd(reason, StartAgain);
                }
                ++_trackingRevision; _tracking = false; _trackingPaused = false;
                _trackingTarget = null; _trackingMav = null; _trackingUnappliedYawChange = 0;
                _regionReady = _regionReady && _latestTrackingSample?.Fresh == true &&
                    _session.IsRegionCurrent(_regionRevision);
                if (!_regionReady) { _selectedAimPoint = null; }
                _lastStepTicks = _lastRequestTicks = _nextRequestTicks = 0;
                _servoTrackingController = default;
                _trackingStatus = _trackingEnd ??
                    AtStart(reason) + "; target retained, click Start tracking when verified";
                RecordTrackingEvent("tracking-disarmed");
            }
        }

        private void PauseTracking(string reason)
        {
            _regionReady = false; _selectedAimPoint = null;
            if (_tracking && !_trackingPaused)
            { ++_trackingRevision; _trackingPaused = true; RecordTrackingEvent("tracking-paused"); }
            _trackingUnappliedYawChange = 0; _lastStepTicks = _lastRequestTicks = _nextRequestTicks = 0;
            _servoTrackingController = default;
            _trackingStatus = reason;
        }

        private bool ResumeTracking(VideoTrackingSample sample)
        {
            long revision;
            OutputController.NativeTarget target;
            MAVState mav;
            lock (_visionGate)
            {
                if (!_tracking || !_trackingPaused) { return false; }
                revision = _trackingRevision; target = _trackingTarget; mav = _trackingMav;
            }
            // Native dispatch holds its output lock before entering our input guard.
            bool validHeading = TryAircraftHeading(target, mav, out float heading);
            // During an operator request, the next frame tries again.
            if (!GimbalController.TryWrittenTarget(out float pitch, out _, out float yaw, out _)) { return true; }
            lock (_visionGate)
            {
                if (!_tracking || !_trackingPaused || revision != _trackingRevision ||
                    !ReferenceEquals(target, _trackingTarget) || !ReferenceEquals(mav, _trackingMav) ||
                    sample.Region?.Revision != _regionRevision || sample.Sequence != _latestSequence ||
                    !_regionReady || !sample.Fresh) { return true; }
                if (!validHeading) { DisarmTracking(NoHeading); return true; }
                _trackingAircraftHeading = heading; _trackingUnappliedYawChange = 0;
                _trackingPitch = pitch; _trackingYaw = yaw;
                _lastStepTicks = sample.ReceivedTicks; _lastRequestTicks = _nextRequestTicks = 0; _trackingPaused = false;
                _trackingStatus = "Target verified; tracking resumed"; RecordTrackingEvent("tracking-resumed");
            }
            return true;
        }
    }
}
