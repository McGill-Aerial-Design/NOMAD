// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Linq;
using System.Windows.Automation;
using System.Windows.Forms;

namespace NOMAD.MissionPlanner
{
    // Obstacle depth (embedded model, off until enabled) and NOMAD-owned aircraft follow of the gimbal-tracked ground target.
    public partial class EmbeddedVideoPlayer
    {
        private static readonly double[] Standoffs = { 15, 30, 60, 100 };
        private TargetFollowController _flightFollow;
        private DepthObstacleScan _lastScan;
        private VideoDepthSample _lastDepth;
        private string _depthRefusal;
        private bool _showDepthMap;
        private long _lastFollowSampleTicks, _flyFollowRevision;

        private void InitializeDepth()
        {
            _flightFollow = new TargetFollowController(_aircraft);
            VideoControls.StandoffSelector.SelectedIndex = 1;
            VideoControls.StandoffSelector.SelectionChanged += (sender, args) =>
                _flightFollow.StandoffMeters = Standoffs[Math.Max(0, VideoControls.StandoffSelector.SelectedIndex)];
            VideoControls.DepthButton.Click += (sender, args) => EnableDepth(!_session.DepthEnabled);
            VideoControls.DepthMapButton.Click += (sender, args) =>
            {
                _showDepthMap = !_showDepthMap;
                UpdateVisionStatus(); _videoBox.Invalidate(); _fullscreenBox?.Invalidate();
            };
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
            _lastScan = null; _lastDepth = null; _depthRefusal = null;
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
            _lastDepth = depth;
            var motion = depth.Motion;
            var camera = motion?.IsCurrent == true ? motion.Camera ?? motion.Ground : null;
            DepthObstacleScan scan = null;
            _depthRefusal = depth.Generation != _session.Generation || depth.AgeSeconds > .5 ? "depth frame is stale" :
                motion == null || !motion.IsCurrent ? "no current aircraft link for this frame" :
                camera == null ? motion.CameraGap ?? "no camera pose" :
                motion.Heading == null ? "no aircraft heading" :
                DepthObstacles.Scan(depth.Grid, MediaWorkerDepth.Columns, MediaWorkerDepth.Rows, depth.ImageSize,
                    _input, camera, camera.HeadingDegrees + motion.Heading.RelativeDegrees, out scan);
            _lastScan = scan;
            if (scan == null) { return; }
            TargetFollowController.SendObstacles(OutputController.CaptureTarget(_aircraft), scan.DistancesCm);
        }

        private string DepthFollowStatus()
        {
            string depth = !_session.DepthEnabled ? _session.DepthStatus :
                _lastScan == null ? (_session.DepthStatus ?? "Depth") + " · no obstacle scan: " +
                    (_depthRefusal ?? "waiting for the first depth frame") :
                double.IsInfinity(_lastScan.NearestMeters) ? "Depth: clear within " + DepthObstacles.MaximumRangeMeters + " m" :
                "Depth: obstacle " + _lastScan.NearestMeters.ToString("0") + " m at " +
                    _lastScan.NearestBodyBearingDegrees.ToString("0") + "°";
            string follow = _flightFollow?.Active == true || _flightFollow?.Status != "Follow off" ? _flightFollow?.Status : null;
            VideoControls.DepthCaption.Text = _session.DepthEnabled ? "Depth on" : "Depth";
            AutomationProperties.SetName(VideoControls.DepthButton, VideoControls.DepthCaption.Text);
            VideoControls.DepthMapCaption.Text = _showDepthMap ? "Hide depth map" : "Depth map";
            AutomationProperties.SetName(VideoControls.DepthMapButton, VideoControls.DepthMapCaption.Text);
            VideoControls.FlyFollowCaption.Text = _flightFollow?.Active == true ? "Stop fly follow" : "Fly follow";
            AutomationProperties.SetName(VideoControls.FlyFollowButton, VideoControls.FlyFollowCaption.Text);
            return string.Join(" · ", new[] { follow, depth }.Where(text => !string.IsNullOrEmpty(text)));
        }

        // Relative depth as a heatmap over the image: red is near, blue is far. Each frame is normalized on its own.
        private void PaintDepthMap(PictureBox box, Graphics graphics)
        {
            var depth = _lastDepth;
            var frame = _displayedVideoFrame;
            if (!_showDepthMap || depth == null || frame == null || depth.Generation != _session.Generation ||
                depth.AgeSeconds > 1 || depth.ImageSize != frame.Image.Size) { return; }
            float low = float.MaxValue, high = float.MinValue;
            foreach (float value in depth.Grid)
            { if (GroundProjection.Finite(value)) { low = Math.Min(low, value); high = Math.Max(high, value); } }
            if (!(high > low)) { return; }
            using (var map = new Bitmap(MediaWorkerDepth.Columns, MediaWorkerDepth.Rows))
            {
                for (int index = 0; index < depth.Grid.Length; index++)
                {
                    float value = depth.Grid[index];
                    map.SetPixel(index % MediaWorkerDepth.Columns, index / MediaWorkerDepth.Columns,
                        GroundProjection.Finite(value) ? HeatColor((value - low) / (high - low)) : Color.Transparent);
                }
                var area = VideoGeometry.ImageRectangle(frame.Image.Size, box.ClientSize);
                var previous = graphics.InterpolationMode;
                graphics.InterpolationMode = InterpolationMode.Bilinear;
                graphics.PixelOffsetMode = PixelOffsetMode.Half;
                graphics.DrawImage(map, area);
                graphics.InterpolationMode = previous;
                graphics.PixelOffsetMode = PixelOffsetMode.Default;
            }
        }

        // 0 = far (blue) through green and yellow to 1 = near (red), semi-transparent.
        internal static Color HeatColor(double near)
        {
            double t = Math.Max(0, Math.Min(1, near));
            int red = (int)(255 * Math.Min(1, Math.Max(0, 2 * t - .5) * 1.5));
            int green = (int)(255 * Math.Max(0, 1 - Math.Abs(2 * t - 1) * 1.2));
            int blue = (int)(255 * Math.Max(0, 1 - 2 * t));
            return Color.FromArgb(120, Math.Min(255, red), Math.Min(255, green), Math.Min(255, blue));
        }
    }
}
