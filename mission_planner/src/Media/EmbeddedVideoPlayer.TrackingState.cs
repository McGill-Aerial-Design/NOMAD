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
            CancelFollow();
            RetireTracking("Tracking mode changed; select again"); _trackingMode = mode;
            if (_trackingModeSelector != null) { _trackingModeSelector.SelectedIndex = (int)mode; }
            UpdateVisionStatus();
        }

        private void DisarmTracking(string reason)
        {
            // The end of the tracker or of the media worker is the first cause of all other reasons.
            if (RetireFailedTarget()) { return; }
            StopFlyFollow(reason);
            if (!SelectedRegion.HasValue)
            { RetireTracking(reason + "; select again"); return; }
            lock (_visionGate)
            {
                ++_trackingRevision; _tracking = false; _trackingPaused = false;
                _trackingTarget = null; _trackingMav = null; _trackingUnappliedYawChange = 0;
                _regionReady = _regionReady && _latestTrackingSample?.Fresh == true &&
                    _session.IsRegionCurrent(_regionRevision);
                if (!_regionReady) { _selectedAimPoint = null; }
                _lastStepTicks = _lastRequestTicks = _nextRequestTicks = 0;
                _servoTrackingController = default;
                _trackingStatus = reason + "; target retained, click Start tracking when verified";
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
                if (!validHeading) { DisarmTracking("Aircraft attitude unavailable"); return true; }
                _trackingAircraftHeading = heading; _trackingUnappliedYawChange = 0;
                _trackingPitch = pitch; _trackingYaw = yaw;
                _lastStepTicks = sample.ReceivedTicks; _lastRequestTicks = _nextRequestTicks = 0; _trackingPaused = false;
                _trackingStatus = "Target verified; tracking resumed"; RecordTrackingEvent("tracking-resumed");
            }
            return true;
        }
    }
}
