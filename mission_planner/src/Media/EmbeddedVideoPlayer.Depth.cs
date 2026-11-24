// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using System.Linq;
using System.Windows.Automation;

namespace NOMAD.MissionPlanner
{
    // Obstacle depth (embedded model, off until enabled) and NOMAD-owned aircraft follow of the gimbal-tracked ground target.
    public partial class EmbeddedVideoPlayer
    {
        private static readonly double[] Standoffs = { 15, 30, 60, 100 };
        private TargetFollowController _flightFollow;
        private DepthObstacleScan _lastScan;
        private long _lastFollowSampleTicks, _flyFollowRevision;

        private void InitializeDepth()
        {
            _flightFollow = new TargetFollowController(_aircraft);
            VideoControls.StandoffSelector.SelectedIndex = 1;
            VideoControls.StandoffSelector.SelectionChanged += (sender, args) =>
                _flightFollow.StandoffMeters = Standoffs[Math.Max(0, VideoControls.StandoffSelector.SelectedIndex)];
            VideoControls.DepthButton.Click += (sender, args) => EnableDepth(!_session.DepthEnabled);
            VideoControls.FlyFollowButton.Click += (sender, args) =>
            {
                if (_flightFollow.Active) { StopFlyFollow("operator stop"); }
                else { StartFlyFollow(); }
                UpdateVisionStatus();
            };
        }

        // Every retire or disarm of gimbal tracking ends fly follow; a pause only holds.
        private void StopFlyFollow(string reason)
        {
            if (_flightFollow?.Active != true) { return; }
            _flightFollow.Stop("Fly follow stopped: " + reason + "; holding.");
            lock (_visionGate) { RecordTrackingEvent("fly-follow-stopped"); }
        }

        private void EnableDepth(bool enabled)
        {
            ValidateUiThread();
            _session.ConfigureDepth(enabled);
            _lastScan = null;
            lock (_visionGate) { RecordTrackingEvent(enabled ? "depth-enabled" : "depth-disabled"); }
            UpdateVisionStatus();
        }

        private void StartFlyFollow()
        {
            string refusal = !IsTracking ? "Fly follow needs active gimbal tracking of a verified target." :
                !_input.TrackingCalibrated ? "Fly follow needs a calibrated camera." : _flightFollow.Start();
            if (refusal != null) { SetTrackingStatus(refusal); return; }
            _lastFollowSampleTicks = Stopwatch.GetTimestamp();
            lock (_visionGate) { _flyFollowRevision = _regionRevision; RecordTrackingEvent("fly-follow-started"); }
        }

        // Runs once per UI frame, after the tracking sample (or none) has been applied.
        private void UpdateDepthAndFollow(VideoTrackingSample sample)
        {
            if (!_showControls || _flightFollow == null) { return; }
            var depth = _session.TakeDepthSample();
            if (depth != null) { ApplyDepth(depth); }
            if (!_flightFollow.Active) { return; }
            long revision;
            lock (_visionGate) { revision = _regionRevision; }
            // A new selection (Clear, reselect or Auto follow's next detection) never inherits fly follow.
            if (revision != _flyFollowRevision) { StopFlyFollow("target selection changed"); return; }
            long now = Stopwatch.GetTimestamp();
            if (sample != null)
            {
                _lastFollowSampleTicks = now;
                var camera = sample.Motion?.IsCurrent == true ? sample.Motion.Camera : null;
                bool verified = IsTracking && sample.Region?.State == VisualTrackingState.Verified && sample.Region.Found;
                _flightFollow.Update(verified, sample.AgeSeconds, _input, sample.ImageSize, sample.Region?.AimPoint, camera);
            }
            // No sample at all: let the controller hold and time out rather than keep the last setpoint alive.
            else if ((now - _lastFollowSampleTicks) / (double)Stopwatch.Frequency > .3)
            { _flightFollow.Update(false, double.NaN, _input, System.Drawing.Size.Empty, null, null); }
            if (!_flightFollow.Active) { lock (_visionGate) { RecordTrackingEvent("fly-follow-stopped"); } }
        }

        private void ApplyDepth(VideoDepthSample depth)
        {
            var motion = depth.Motion;
            var camera = motion?.IsCurrent == true ? motion.Camera ?? motion.Ground : null;
            if (depth.Generation != _session.Generation || depth.AgeSeconds > .5 || camera == null ||
                motion.Heading == null ||
                !DepthObstacles.TryScan(depth.Grid, MediaWorkerDepth.Columns, MediaWorkerDepth.Rows, depth.ImageSize,
                    _input, camera, camera.HeadingDegrees + motion.Heading.RelativeDegrees, out var scan))
            { _lastScan = null; return; }
            _lastScan = scan;
            TargetFollowController.SendObstacles(OutputController.CaptureTarget(_aircraft), scan.DistancesCm);
        }

        private string DepthFollowStatus()
        {
            string depth = !_session.DepthEnabled ? _session.DepthStatus :
                _lastScan == null ? (_session.DepthStatus ?? "Depth") + " · needs fresh pose, altitude and level ground" :
                double.IsInfinity(_lastScan.NearestMeters) ? "Depth: clear within " + DepthObstacles.MaximumRangeMeters + " m" :
                "Depth: obstacle " + _lastScan.NearestMeters.ToString("0") + " m at " +
                    _lastScan.NearestBodyBearingDegrees.ToString("0") + "°";
            string follow = _flightFollow?.Active == true || _flightFollow?.Status != "Follow off" ? _flightFollow?.Status : null;
            VideoControls.DepthCaption.Text = _session.DepthEnabled ? "Depth on" : "Depth";
            AutomationProperties.SetName(VideoControls.DepthButton, VideoControls.DepthCaption.Text);
            VideoControls.FlyFollowCaption.Text = _flightFollow?.Active == true ? "Stop fly follow" : "Fly follow";
            AutomationProperties.SetName(VideoControls.FlyFollowButton, VideoControls.FlyFollowCaption.Text);
            return string.Join(" · ", new[] { follow, depth }.Where(text => !string.IsNullOrEmpty(text)));
        }
    }
}
