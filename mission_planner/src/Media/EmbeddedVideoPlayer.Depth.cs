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
        private long _lastFollowSampleTicks, _flyFollowRevision, _lastScanTicks;
        private System.Drawing.Size _lastScanSize;
        private readonly DepthMap _map = new DepthMap();
        private readonly SplatCloud _splats = new SplatCloud();
        private MapViewer _mapViewer;

        private void InitializeDepth()
        {
            _flightFollow = new TargetFollowController(_aircraft) { Map = _map };
            VideoControls.MapButton.Click += (sender, args) => ShowMap();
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
                !_input.TrackingCalibrated ? "Fly follow needs a calibrated camera." :
                !_session.DepthEnabled ? "Fly follow needs Depth on, so ArduPilot can avoid obstacles." :
                _flightFollow.Start();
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
                var box = sample.Region?.Bounds;
                var contact = box.HasValue ? new System.Drawing.PointF(box.Value.X + box.Value.Width / 2,
                    Math.Min(box.Value.Bottom, sample.ImageSize.Height)) : sample.Region?.AimPoint;
                _flightFollow.Update(verified, sample.AgeSeconds, _input, sample.ImageSize, contact, camera,
                    DepthRangeAt(box, sample.ImageSize));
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
            long now = Stopwatch.GetTimestamp();
            double seconds = now / (double)Stopwatch.Frequency;
            if (_flightFollow != null) { _flightFollow.ObstacleGap = _depthRefusal; }
            // Without a live scan, NOMAD still sends remembered obstacles and marks the other sectors unknown (not
            // clear). ArduPilot's proximity then stays healthy, so it can arm on the ground, where depth cannot scale.
            var distances = Enumerable.Repeat(DepthObstacleScan.NoObstacle, DepthObstacleScan.Sectors).ToArray();
            if (scan != null)
            {
                _lastScanTicks = now; _lastScanSize = depth.ImageSize;
                if (_flightFollow != null) { _flightFollow.ObstacleTicks = now; }
                // Splats use the map's turn filter: a fast turn smears colour as much as it moves obstacles.
                if (_map.Integrate(camera, scan, seconds) && depth.Colours != null)
                {
                    _splats.Add(camera, scan, depth.Colours,
                        _input.HorizontalFovDeg * Math.PI / 180 / MediaWorkerDepth.Columns);
                }
                distances = scan.DistancesCm;
            }
            // Remembered obstacles join the live scan, so ArduPilot still brakes for what left the camera view.
            if (camera != null && motion?.Heading != null && _map.TryLocal(camera.Latitude, camera.Longitude,
                camera.AltitudeMslMeters - camera.HomeAltitudeMslMeters, out double east, out double north, out double up))
            {
                var near = _map.Near(east, north, up, DepthObstacles.MaximumRangeMeters,
                    DepthObstacles.BelowClearanceMeters, DepthObstacles.AboveBandMeters, seconds);
                var remembered = DepthMap.Sectors(near, camera.HeadingDegrees + motion.Heading.RelativeDegrees,
                    DepthObstacles.MinimumRangeMeters, DepthObstacles.MaximumRangeMeters);
                distances = distances.Zip(remembered, (live, kept) => Math.Min(live, kept)).ToArray();
            }
            TargetFollowController.SendObstacles(OutputController.CaptureTarget(_aircraft), distances);
        }

        // Horizontal depth range at the centre of the tracked box, from the latest fresh scan of the same frame size.
        private double? DepthRangeAt(RectangleF? box, System.Drawing.Size image)
        {
            var scan = _lastScan;
            if (scan == null || !box.HasValue || image != _lastScanSize || image.Width < 1 || image.Height < 1 ||
                (Stopwatch.GetTimestamp() - _lastScanTicks) / (double)Stopwatch.Frequency > .5) { return null; }
            int column = Math.Max(0, Math.Min(MediaWorkerDepth.Columns - 1,
                (int)((box.Value.X + box.Value.Width / 2) / image.Width * MediaWorkerDepth.Columns)));
            int row = Math.Max(0, Math.Min(MediaWorkerDepth.Rows - 1,
                (int)((box.Value.Y + box.Value.Height / 2) / image.Height * MediaWorkerDepth.Rows)));
            int index = row * MediaWorkerDepth.Columns + column;
            double range = Math.Sqrt(scan.North[index] * scan.North[index] + scan.East[index] * scan.East[index]);
            return GroundProjection.Finite(range) ? range : (double?)null;
        }

        private void ShowMap()
        {
            if (_mapViewer == null || _mapViewer.IsDisposed)
            {
                _mapViewer = new MapViewer(_map, _splats, LivePose);
                _mapViewer.Show(FindForm());
            }
            else { _mapViewer.Activate(); }
        }

        // Aircraft and camera pose of the frame on screen, in the map frame; null when that frame has none.
        private MapPose LivePose()
        {
            var frame = _displayedVideoFrame;
            var motion = frame?.Fresh == true && frame.Motion?.IsCurrent == true ? frame.Motion : null;
            var camera = motion?.Camera ?? motion?.Ground;
            if (camera == null || !DepthMap.TryLocal(camera, out double east, out double north, out double up))
            { return null; }
            double heading = camera.HeadingDegrees + (motion.Heading?.RelativeDegrees ?? 0);
            return new MapPose(east, north, up, heading, camera.HeadingDegrees, camera.PitchDegrees,
                _input.HorizontalFovDeg);
        }

        private const string DepthHelp = "Estimate obstacle distances from this camera with the built-in depth model " +
            "and send them to ArduPilot proximity.";
        private const string FlyFollowHelp = "Fly the aircraft to keep the standoff from the gimbal-tracked ground " +
            "target. Arm and select GUIDED in Mission Planner first; any mode change or loss stops it.";

        // Live depth and follow detail goes to the button captions, colours and tooltips. Only a warning or a
        // stop reason returns here, for the one-line status bar; null when there is nothing to warn about.
        private string DepthFollowStatus()
        {
            bool depthOn = _session.DepthEnabled, scanning = depthOn && _lastScan != null;
            string depth = !depthOn ? _session.DepthStatus :
                _lastScan == null ? "No obstacle scan: " + (_depthRefusal ?? "waiting for the first depth frame") :
                double.IsInfinity(_lastScan.NearestMeters) ? "Clear within " + DepthObstacles.MaximumRangeMeters + " m" :
                "Obstacle " + _lastScan.NearestMeters.ToString("0") + " m at " +
                    _lastScan.NearestBodyBearingDegrees.ToString("0") + "° from the nose";
            VideoControls.DepthCaption.Text = depthOn ? "Depth on" : "Depth";
            VideoControls.DepthButton.Foreground = depthOn && !scanning ? WpfTheme.Warning : WpfTheme.Text;
            VideoControls.DepthButton.ToolTip = depth == null ? DepthHelp : depth + "\n\n" + DepthHelp;
            AutomationProperties.SetName(VideoControls.DepthButton, VideoControls.DepthCaption.Text);
            VideoControls.DepthMapCaption.Text = _showDepthMap ? "Hide depth overlay" : "Depth overlay";
            AutomationProperties.SetName(VideoControls.DepthMapButton, VideoControls.DepthMapCaption.Text);
            bool following = _flightFollow?.Active == true;
            string follow = _flightFollow?.Status;
            VideoControls.FlyFollowCaption.Text = following ? "Stop fly follow" : "Fly follow";
            VideoControls.FlyFollowButton.Foreground = following ? WpfTheme.Accent : WpfTheme.Text;
            VideoControls.FlyFollowButton.ToolTip = following ? follow + "\n\n" + FlyFollowHelp : FlyFollowHelp;
            AutomationProperties.SetName(VideoControls.FlyFollowButton, VideoControls.FlyFollowCaption.Text);
            // A failed depth model and every follow hold or stop are warnings; normal following is not.
            if (!depthOn && depth != null && depth.StartsWith("Depth off", StringComparison.Ordinal)) { return depth; }
            if (follow != _shownFollowStatus) { _shownFollowStatus = follow; _followStatusTicks = Stopwatch.GetTimestamp(); }
            bool recent = (Stopwatch.GetTimestamp() - _followStatusTicks) / (double)Stopwatch.Frequency < 10;
            if (follow == null || follow == "Follow off" || (following && follow.StartsWith("Following", StringComparison.Ordinal)) ||
                (!following && !recent)) { return null; }
            return follow;
        }

        private string _shownFollowStatus;
        private long _followStatusTicks;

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
