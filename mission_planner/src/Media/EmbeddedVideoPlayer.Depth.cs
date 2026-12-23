// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Linq;
using System.Windows.Automation;
using Media = System.Windows.Media;

namespace NOMAD.MissionPlanner
{
    // Obstacle depth (embedded model, off until enabled) and NOMAD-owned aircraft follow of the gimbal-tracked ground target.
    public partial class EmbeddedVideoPlayer
    {
        private static readonly double[] Standoffs = { 15, 30, 60, 100 };
        private TargetFollowController _flightFollow;
        private DepthObstacleScan _lastScan;
        // The last OBSTACLE_DISTANCE_3D points sent, level (forward, right) metres: confirmed obstacles only.
        private List<float[]> _lastSent;
        private VideoDepthSample _lastDepth;
        private string _depthRefusal;
        private bool _showDepthMap;
        private long _lastFollowSampleTicks, _flyFollowRevision, _lastScanTicks, _lastObstacleSendTicks;
        // ArduPilot marks MAVLink proximity unhealthy after 0.5 s without data; a depth pass can take longer.
        // A new nearer obstacle sends at once, at most every NearerSendSeconds: up to 10 batches of 72 points a second
        // (29 kB/s) in place of 5 (14 kB/s).
        private const double ObstacleSendSeconds = .2, NearerSendSeconds = .1, DepthAliveSeconds = 2;
        private long _lastNearerSendTicks;
        private bool _nearerWaits;
        private readonly ObstacleMemory _map = new ObstacleMemory();
        private readonly GroundGrid _ground = new GroundGrid();
        private MapViewer _mapViewer;

        private void InitializeDepth()
        {
            _flightFollow = new TargetFollowController(_aircraft) { Map = _map, CommandFinished = QueueCommandEnd };
            InitializePreflight();
            InitializeGoTo();
            _ = FlightReady; // starts the load
            VideoControls.MapButton.Click += (sender, args) => ShowMap();
            VideoControls.StandoffSelector.SelectedIndex = 1;
            VideoControls.StandoffSelector.SelectionChanged += (sender, args) =>
                _flightFollow.StandoffMeters = Standoffs[Math.Max(0, VideoControls.StandoffSelector.SelectedIndex)];
            VideoControls.DepthButton.Click += (sender, args) => EnableDepth(!_session.DepthEnabled);
            VideoControls.DepthMapButton.Click += (sender, args) =>
            {
                _showDepthMap = !_showDepthMap;
                UpdateVisionStatus(); _surface.InvalidateVisual();
            };
            VideoControls.FlyFollowButton.Click += (sender, args) =>
            {
                if (_goTo.Active) { StopGoTo("operator stop"); }
                else if (_flightFollow.Active) { StopFlyFollow("operator stop"); }
                else { StartFlyFollow(); }
                UpdateVisionStatus();
            };
        }

        // Every retire or disarm of gimbal tracking ends fly follow; a pause only holds.
        private void StopFlyFollow(string reason)
        {
            if (_flightFollow?.Active != true) { return; }
            _flightFollow.Stop("Fly follow stopped: " + reason);
            lock (_visionGate) { RecordTrackingEvent("fly-follow-stopped"); }
        }

        // Any thread: the hold at the end of a command was written, or is known not to go out. The status bar shows it
        // also when the frame timer stopped.
        private void QueueCommandEnd() => Dispatcher.BeginInvoke(new Action(() =>
        { if (!IsDisposed) { Guarded(UpdateVisionStatus); } }));

        private void EnableDepth(bool enabled)
        {
            ValidateUiThread();
            _session.ConfigureDepth(enabled);
            _lastScan = null; _lastDepth = null; _depthRefusal = null; _lastSent = null; _nearerWaits = false;
            _scanIntervals.Clear(); _lastDepthCaptured = 0; _scanSeconds = double.NaN;
            lock (_visionGate) { RecordTrackingEvent(enabled ? "depth-enabled" : "depth-disabled"); }
            UpdateVisionStatus();
        }

        private void StartFlyFollow()
        {
            string refusal = (!FlightReady.IsCompleted ? FlightLoading : _goTo.Active ? OneCommand : null) ??
                FollowPreflight.Refusal(FlyFollowPreflight()) ?? _flightFollow.Start();
            if (refusal != null) { SetTrackingStatus(refusal); return; }
            _goToLast = false;
            _lastFollowSampleTicks = Stopwatch.GetTimestamp();
            lock (_visionGate) { _flyFollowRevision = _regionRevision; RecordTrackingEvent("fly-follow-started"); }
        }

        // Runs once per UI frame, after the tracking sample (or none) has been applied.
        private void UpdateDepthAndFollow(VideoTrackingSample sample)
        {
            if (!_showControls || _flightFollow == null) { return; }
            var depth = _session.TakeDepthSample();
            bool nearer = depth != null && ApplyDepth(depth);
            SendObstaclesWhenDue(depth, nearer);
            UpdateGoTo();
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
                UpdateFollow(verified, CaptureAge(sample.ReceivedTicks), sample.ImageSize, contact, camera,
                    DepthRangeAt(box, sample.ImageSize));
            }
            // No sample at all: let the controller hold and time out rather than keep the last setpoint alive.
            else if ((now - _lastFollowSampleTicks) / (double)Stopwatch.Frequency > .3)
            { UpdateFollow(false, double.NaN, System.Drawing.Size.Empty, null, null, null); }
            if (!_flightFollow.Active) { lock (_visionGate) { RecordTrackingEvent("fly-follow-stopped"); } }
        }

        // Capture time of a frame: its receipt less the profile's camera delay, as well as NOMAD knows it. The depth,
        // map and follow gates measure ages from it. Gimbal tracking keeps receipt times.
        private long CaptureTicks(long receivedTicks) =>
            receivedTicks - (long)(_input.CameraDelayEstimateMs / 1000.0 * Stopwatch.Frequency);

        private double CaptureAge(long receivedTicks) =>
            (Stopwatch.GetTimestamp() - CaptureTicks(receivedTicks)) / (double)Stopwatch.Frequency;

        // A fault in the follow update (planner, map, follow law) stops fly follow with one hold and says so. Video,
        // gimbal tracking, depth and the OBSTACLE_DISTANCE_3D output that ArduPilot avoidance uses go on.
        private void UpdateFollow(bool verified, double ageSeconds, System.Drawing.Size image,
            System.Drawing.PointF? contact, GroundCameraEstimate camera, double? depthRange)
        {
            try { _flightFollow.Update(verified, ageSeconds, _input, image, contact, camera, depthRange); }
            catch (Exception error)
            {
                // The hold goes first: nothing of the report of a fault may delay it.
                try
                {
                    _flightFollow.Stop("Fly follow stopped: fault in the follow update (" + error.GetType().Name +
                        "; see the log)");
                }
                finally { Log.Error("Fly follow stopped after a fault in its update", error); }
            }
        }

        // Returns true when the scan confirmed an obstacle nearer than the point last sent in its bearing bin.
        private bool ApplyDepth(VideoDepthSample depth)
        {
            _lastDepth = depth;
            long captured = CaptureTicks(depth.ReceivedTicks);
            MeasureScanInterval(captured);
            // A depth frame carries the pose of its own capture time, so a late (CPU) frame still places its points
            // right. It is applied while its link and aircraft are current and it is at most DepthAliveSeconds old,
            // the age at which the obstacle output stops. Fly follow has its own 1 s obstacle age limit.
            var motion = depth.Motion;
            bool linked = motion?.IsCurrentWithin(DepthAliveSeconds) == true;
            var camera = linked ? motion.Camera : null;
            DepthObstacleScan scan = null;
            string airframeGap = null;
            // While learning, the scan stays unmasked: it votes, and the obstacle memory does not take it.
            bool learning = _learner != null;
            _session.MarkAirframe = learning;
            var airframe = camera == null || learning ? null : AirframeCells(depth.ImageSize, motion, camera,
                out airframeGap);
            string frameGap = depth.Generation != _session.Generation ||
                CaptureAge(depth.ReceivedTicks) > DepthAliveSeconds ? "depth frame is stale" :
                !linked ? "no current aircraft link for this frame" : null;
            // Learning reads the airframe model, not metric depth: it needs no ground in view, GPS or HOME.
            if (learning)
            {
                ShowLearning(frameGap ?? LearnAirframe(depth, motion));
                _depthRefusal = LearningGap;
            }
            else
            {
                string poseGap = frameGap ?? (camera == null ? motion.CameraGap :
                    motion.Aircraft == null ? "no aircraft position or heading" : null);
                _depthRefusal = poseGap ?? airframeGap ?? DepthObstacles.Scan(depth.Grid, MediaWorkerDepth.Columns,
                    MediaWorkerDepth.Rows, depth.ImageSize, _input, camera, motion.Aircraft.HeadingDegrees, out scan,
                    airframe);
            }
            _lastScan = scan;
            // Map cells and the scan age carry the capture time, not the time this UI pass applied the frame.
            double seconds = captured / (double)Stopwatch.Frequency;
            // ArduPilot gets confirmed obstacles only: a single scan never reaches it, so a depth blunder (sky,
            // glare, a mis-scaled patch) does not brake the aircraft. Sectors without one are unknown, not clear, and
            // the message keeps ArduPilot proximity healthy, so the aircraft can arm on the ground, where depth
            // cannot scale.
            // Fly follow moves only while scans reach the memory. Scans taken while the view turns still do.
            bool nearer = false;
            if (scan != null)
            {
                _lastScanTicks = captured;
                if (_map.Integrate(camera, scan, seconds))
                {
                    _ground.Integrate(camera, scan);
                    _flightFollow.ObstacleTicks = captured;
                    nearer = NewObstacleNearer(motion.Aircraft);
                }
                else
                {
                    _depthRefusal = "the obstacle memory needs HOME within 900 m of the aircraft";
                }
            }
            _flightFollow.ObstacleGap = _depthRefusal;
            return nearer;
        }

        // Seconds between depth frames: the median of the last 5 capture intervals; NaN until there are 3. The first
        // intervals after Depth starts include worker and model start-up (1.4 s seen on a GPU machine), and one of
        // them must not read as a slow computer. A frame over DepthAliveSeconds old starts no interval.
        private readonly List<double> _scanIntervals = new List<double>();
        private long _lastDepthCaptured;
        private double _scanSeconds = double.NaN;

        private void MeasureScanInterval(long captured)
        {
            if ((Stopwatch.GetTimestamp() - captured) / (double)Stopwatch.Frequency > DepthAliveSeconds)
            { _lastDepthCaptured = 0; return; }
            if (_lastDepthCaptured != 0 && captured > _lastDepthCaptured)
            {
                _scanIntervals.Add((captured - _lastDepthCaptured) / (double)Stopwatch.Frequency);
                if (_scanIntervals.Count > 5) { _scanIntervals.RemoveAt(0); }
                _scanSeconds = ScanSeconds(_scanIntervals);
            }
            _lastDepthCaptured = captured;
        }

        internal const int MinimumScanIntervals = 3;

        internal static double ScanSeconds(IReadOnlyList<double> intervals) =>
            intervals.Count < MinimumScanIntervals ? double.NaN :
            intervals.OrderBy(value => value).ElementAt(intervals.Count / 2);

        // True when a cell that the last scan confirmed is nearer than the point last sent in its bearing bin.
        private bool NewObstacleNearer(AircraftFix aircraft)
        {
            var fresh = _map.NewlyConfirmed;
            if (fresh.Count == 0 || !_map.TryLocal(aircraft.Epoch, aircraft.Latitude, aircraft.Longitude,
                aircraft.AltitudeAboveHomeMeters, out double east, out double north, out double up)) { return false; }
            var relative = fresh.Where(cell => cell[2] >= up - DepthObstacles.BelowClearanceMeters)
                .Select(cell => new[] { cell[1] - north, cell[0] - east }).ToList();
            var sent = new Dictionary<int, double>();
            foreach (var point in _lastSent ?? new List<float[]>()) { sent[ObstacleMemory.Bin(point)] = ObstacleMemory.Range(point); }
            return ObstacleMemory.Points(relative, aircraft.HeadingDegrees, DepthObstacles.MinimumRangeMeters,
                DepthObstacles.MaximumRangeMeters).Any(point => !sent.TryGetValue(ObstacleMemory.Bin(point),
                out double range) || ObstacleMemory.Range(point) < range);
        }

        // Without the aircraft position, heading or attitude no obstacle can be placed: the batch is empty, as before
        // the first scan, so ArduPilot proximity stays healthy but holds nothing from NOMAD.
        private void SendObstacles(VideoMotionSnapshot motion, double seconds, long now)
        {
            _lastSent = Remembered(motion?.Aircraft, motion?.Body, seconds) ?? new List<float[]>();
            _flightFollow.SendObstacles(OutputController.CaptureTarget(_aircraft), _lastSent, motion?.Body);
            _lastObstacleSendTicks = now;
        }

        private bool _plannerCommanded;
        // The one video window that sends the points. ArduPilot keeps one distance for each 45 degree sector, and a new
        // batch replaces it: with two windows in turn, a far point of one hides a near point of the other
        // (docs/video.md). Only the UI thread uses it; it runs all windows.
        private static EmbeddedVideoPlayer _pointsOwner;
        // The sender of the owner, also after the owner closed: its last batch can still wait for the link.
        private static LatestSender _pointsSender;

        private bool DepthAlive => _session.DepthEnabled && _lastDepth != null &&
            _lastDepth.Generation == _session.Generation && CaptureAge(_lastDepth.ReceivedTicks) <= DepthAliveSeconds;

        // NOMAD could place its depth frames in the world: it had a pose and ground in view. A clear way counts too.
        private bool ScansAlive => DepthAlive &&
            (Stopwatch.GetTimestamp() - _lastScanTicks) / (double)Stopwatch.Frequency <= DepthAliveSeconds;

        // The frame timer runs, depth is alive and this window has the selected aircraft.
        private bool CanSendPoints => _frameTimer.Enabled && DepthAlive &&
            OutputController.CaptureTarget(_aircraft) != null;

        // For a window whose depth is alive. It takes the points when the owner cannot send, or when it can place its
        // depth frames and the owner cannot. Else the owner keeps them, also with a clear way in view, so that the
        // points do not change between two views. The last batch of the owner goes out first: ArduPilot takes a new
        // batch time as the end of a batch.
        private bool OwnsPoints()
        {
            var owner = _pointsOwner;
            if (owner == this) { return true; }
            if (OutputController.CaptureTarget(_aircraft) == null) { return false; }
            if (_pointsSender?.Pending > 0 || (owner != null && owner.CanSendPoints &&
                (owner.ScansAlive || !ScansAlive))) { return false; }
            _pointsOwner = this; _pointsSender = _flightFollow.Sender;
            return true;
        }

        // A closed player must not stay in memory. Its sender stays until its last batch is out (OwnsPoints).
        private void ReleasePoints() { if (_pointsOwner == this) { _pointsOwner = null; } }

        // Confirmed obstacles go to ArduPilot every 0.2 s, at any depth rate, so proximity stays healthy and the link
        // load stays bounded. A scan that confirms an obstacle nearer than the point last sent in its bearing bin sends
        // at once, or NearerSendSeconds after the last such send. Only while the depth lane works; when it stops,
        // ArduPilot sees the data stop too. The pose is the depth frame's when one was just applied and is current
        // (under 0.5 s), else the frame on screen: a CPU depth frame is older, and the points must be around the
        // aircraft as it is now. None while NOMAD's planner commands, also from another video window; when it stops, the
        // remembered points go at once. Only the owner sends; a new owner sends in the pass that makes it the owner.
        private void SendObstaclesWhenDue(VideoDepthSample applied, bool nearer)
        {
            long ticks = Stopwatch.GetTimestamp();
            bool commands = FlightCommand.Commanding, released = _plannerCommanded && !commands;
            _plannerCommanded = commands;
            if (commands) { _nearerWaits = false; return; }
            _nearerWaits |= nearer;
            bool urgent = released ||
                _nearerWaits && (ticks - _lastNearerSendTicks) / (double)Stopwatch.Frequency >= NearerSendSeconds;
            bool owned = _pointsOwner == this;
            if (!DepthAlive || !OwnsPoints() || (owned && !urgent &&
                (ticks - _lastObstacleSendTicks) / (double)Stopwatch.Frequency < ObstacleSendSeconds)) { return; }
            if (urgent) { _lastNearerSendTicks = ticks; }
            // Every batch carries the newest map, so it also sends a nearer obstacle that waits.
            _nearerWaits = false;
            var motion = applied?.Motion?.IsCurrent == true ? applied.Motion :
                _displayedVideoFrame?.Fresh == true ? _displayedVideoFrame.Motion : null;
            SendObstacles(motion?.IsCurrent == true ? motion : null, ticks / (double)Stopwatch.Frequency, ticks);
        }

        // Level points of confirmed obstacles around the aircraft; null without its position, heading or attitude.
        private List<float[]> Remembered(AircraftFix aircraft, BodyAttitude attitude, double seconds)
        {
            if (aircraft == null || attitude == null || !_map.TryLocal(aircraft.Epoch, aircraft.Latitude, aircraft.Longitude,
                aircraft.AltitudeAboveHomeMeters, out double east, out double north, out double up)) { return null; }
            var near = _map.Near(east, north, up, DepthObstacles.MaximumRangeMeters,
                DepthObstacles.BelowClearanceMeters, seconds);
            return ObstacleMemory.Points(near, aircraft.HeadingDegrees, DepthObstacles.MinimumRangeMeters,
                DepthObstacles.MaximumRangeMeters);
        }

        // Horizontal depth range at the centre of the tracked box, from the latest scan of the same frame size captured
        // in the last 0.5 s.
        private double? DepthRangeAt(RectangleF? box, System.Drawing.Size image)
        {
            var scan = _lastScan;
            if (scan == null || !box.HasValue || image != _lastDepth.ImageSize || image.Width < 1 || image.Height < 1 ||
                (Stopwatch.GetTimestamp() - _lastScanTicks) / (double)Stopwatch.Frequency > .5) { return null; }
            int column = Math.Max(0, Math.Min(MediaWorkerDepth.Columns - 1,
                (int)((box.Value.X + box.Value.Width / 2) / image.Width * MediaWorkerDepth.Columns)));
            int row = Math.Max(0, Math.Min(MediaWorkerDepth.Rows - 1,
                (int)((box.Value.Y + box.Value.Height / 2) / image.Height * MediaWorkerDepth.Rows)));
            int index = row * MediaWorkerDepth.Columns + column;
            double range = Math.Sqrt(scan.North[index] * scan.North[index] + scan.East[index] * scan.East[index]);
            return GeoMath.Finite(range) ? range : (double?)null;
        }

        private void ShowMap()
        {
            if (_mapViewer == null || _mapViewer.IsDisposed)
            {
                _mapViewer = new MapViewer(_map, _ground, LivePose);
                _mapViewer.Show(WpfUi.OwnerForm(this));
            }
            else { _mapViewer.Activate(); }
        }

        // Aircraft and camera pose of the frame on screen, in the map frame; null when that frame has none.
        private MapPose LivePose()
        {
            var frame = _displayedVideoFrame;
            var motion = frame?.Fresh == true && frame.Motion?.IsCurrent == true ? frame.Motion : null;
            var camera = motion?.Camera;
            if (camera == null || motion.Heading == null ||
                !ObstacleMemory.TryLocal(camera, out double east, out double north, out double up)) { return null; }
            double heading = camera.HeadingDegrees + motion.Heading.RelativeDegrees;
            return new MapPose(east, north, up, heading, camera.HeadingDegrees, camera.PitchDegrees,
                _input.HorizontalFovDeg);
        }

        private const string DepthHelp = "Estimate obstacle distances from this camera with the built-in depth model " +
            "and send them to ArduPilot proximity while NOMAD does not command the aircraft.";
        private const string FlyFollowHelp = "Fly the aircraft to keep the standoff from the gimbal-tracked ground " +
            "target. Arm and select GUIDED in Mission Planner first; any mode change or loss stops it.";
        private const string GoToHelp = "NOMAD flies the aircraft to the map point around mapped obstacles in the " +
            "camera view. Click to stop with a zero-velocity hold; any mode change in Mission Planner stops it.";

        private const string ThisWindowSends = "This window sends its obstacles to ArduPilot";
        private const string OtherWindowSends =
            "ArduPilot does not get this window's obstacles: another NOMAD window sends its own";

        // Live depth and follow detail goes to the button captions, colours and tooltips. Only a warning, a
        // stop reason or another window that sends the points returns here, for the one-line status bar; else null.
        private string DepthFollowStatus()
        {
            bool depthOn = _session.DepthEnabled, scanning = depthOn && _lastScan != null;
            bool otherOwns = depthOn && _pointsOwner != this && _pointsOwner?.CanSendPoints == true;
            string sender = !depthOn || FlightCommand.Commanding ? null : otherOwns ? OtherWindowSends :
                _pointsOwner == this && CanSendPoints ? ThisWindowSends : null;
            string depth = !depthOn ? _session.DepthStatus :
                _lastScan == null ? "No obstacle scan: " + (_depthRefusal ?? "waiting for the first depth frame") :
                otherOwns ? "Obstacle scan active" : ConfirmedStatus(_lastSent);
            if (sender != null) { depth += "\n" + sender + "."; }
            if (depthOn) { depth += "\n" + ScanRateText(_session.DepthStatus, _scanSeconds); }
            if (scanning && _lastScan.AirframeCells > 0)
            { depth += "\nAirframe mask: " + _lastScan.AirframeCells + " depth cells ignored (blind there)."; }
            else if (scanning && !ActiveAirframe().IsEmpty)
            { depth += "\nAirframe mask: none marked at this gimbal angle."; }

            VideoControls.DepthCaption.Text = depthOn ? "Depth on" : "Depth";
            VideoControls.DepthButton.Foreground = depthOn && !scanning ? WpfTheme.Warning : WpfTheme.Text;
            if (scanning && sender != OtherWindowSends)
            {
                // Read-only: NOMAD never writes these parameters.
                string avoidance = TargetFollowController.AvoidanceAdvice(OutputController.CaptureTarget(_aircraft));
                depth += "\n" + (FlightCommand.Commanding ? PlannerAvoids + ": ArduPilot gets no points now." :
                    avoidance != null ? avoidance + " See the Fly follow preflight (the mark beside Fly follow)." :
                    "ArduPilot avoidance uses these points in Loiter and on Guided commands that NOMAD does not send. " +
                    "Guided \"Fly to here\" of Mission Planner also needs OA_TYPE = 1 and GUID_OPTIONS bit 6 (64).");
            }
            VideoControls.DepthButton.ToolTip = depth == null ? DepthHelp : depth + "\n\n" + DepthHelp;
            AutomationProperties.SetName(VideoControls.DepthButton, VideoControls.DepthCaption.Text);
            // The overlay has nothing to show without Depth: off and disabled; its tooltip says to turn on Depth.
            if (!depthOn) { _showDepthMap = false; }
            VideoControls.DepthMapButton.IsEnabled = depthOn;
            System.Windows.Controls.ToolTipService.SetShowOnDisabled(VideoControls.DepthMapButton, true);
            VideoControls.DepthMapCaption.Text = _showDepthMap ? "Hide depth overlay" : "Depth overlay";
            AutomationProperties.SetName(VideoControls.DepthMapButton, VideoControls.DepthMapCaption.Text);
            bool goingTo = _goTo?.Active == true, following = _flightFollow?.Active == true || goingTo;
            string follow = _goToLast ? _goTo?.Status : _flightFollow?.Status;
            VideoControls.FlyFollowCaption.Text = goingTo ? "Stop fly to here" : following ? "Stop fly follow" : "Fly follow";
            VideoControls.FlyFollowButton.Foreground = following ? WpfTheme.Info : WpfTheme.Text;
            VideoControls.FlyFollowButton.ToolTip = goingTo ? GoToBadge(follow) + "\n" + PlannerBadge + "\n\n" +
                GoToHelp : following ? FlyFollowText(follow) + "\n" + PlannerBadge + "\n\n" + FlyFollowHelp :
                FlyFollowTip();
            AutomationProperties.SetName(VideoControls.FlyFollowButton, VideoControls.FlyFollowCaption.Text);
            // A failed depth model and every follow hold or stop are warnings; normal following is not.
            if (!depthOn && depth != null && depth.StartsWith("Depth off", StringComparison.Ordinal))
            { return _session.AnalysisError ?? depth; }
            if (follow != _shownFollowStatus) { _shownFollowStatus = follow; _followStatusTicks = Stopwatch.GetTimestamp(); }
            bool recent = (Stopwatch.GetTimestamp() - _followStatusTicks) / (double)Stopwatch.Frequency < 10;
            bool progress = follow != null && (follow.StartsWith("Following:", StringComparison.Ordinal) ||
                follow.StartsWith("GO TO: ", StringComparison.Ordinal));
            if (follow == null || follow == "Follow off" || follow == "GO TO off" || (following && progress) ||
                (!following && !recent)) { return sender == OtherWindowSends ? sender : null; }
            return FlyFollowText(follow);
        }

        // The provider ("Depth: <model> (CPU)") and the measured depth frame interval. Confirmation needs ConfirmScans
        // scans within ConfirmSeconds, so frames more than 1 s apart confirm no obstacle.
        internal static string ScanRateText(string provider, double seconds)
        {
            string text = (provider ?? "Depth") + (double.IsNaN(seconds) ? ": waiting for two depth frames." :
                ": one depth frame every " + seconds.ToString("0.00") + " s.");
            double slowest = ObstacleMemory.ConfirmSeconds / (ObstacleMemory.ConfirmScans - 1);
            return seconds > slowest ? text + " Too slow to confirm obstacles: " + ObstacleMemory.ConfirmScans +
                " scans must see one within " + ObstacleMemory.ConfirmSeconds + " s." : text;
        }

        // The controller says "Follow stopped/holding/off"; the operator sees one name for the mode: "Fly follow".
        internal static string FlyFollowText(string status) => status != null &&
            status.StartsWith("Follow ", StringComparison.Ordinal) ? "Fly f" + status.Substring(1) : status;

        // The nearest confirmed obstacle that ArduPilot gets, from the last sent sectors.
        // sent is nearest first.
        internal static string ConfirmedStatus(List<float[]> sent)
        {
            if (sent == null || sent.Count == 0)
            { return "No confirmed obstacle within " + DepthObstacles.MaximumRangeMeters + " m"; }
            double bearing = Math.Atan2(sent[0][1], sent[0][0]) * 180 / Math.PI;
            return "Confirmed obstacle " + Math.Sqrt(sent[0][0] * sent[0][0] + sent[0][1] * sent[0][1]).ToString("0") +
                " m at " + ((bearing + 360) % 360).ToString("0") + "° from the nose";
        }

        private string _shownFollowStatus;
        private long _followStatusTicks;

        // Relative depth as a heatmap over the image: red is nearest in view, blue is farthest. Each frame is
        // normalized on its own. A depth frame more than DepthTintSeconds from the shown image is not drawn.
        private const double DepthTintSeconds = .15;
        private void PaintDepthMap(VideoSurface surface, Media.DrawingContext graphics)
        {
            var depth = _lastDepth;
            var frame = _displayedVideoFrame;
            if (!_showDepthMap || depth == null || frame == null || depth.Generation != _session.Generation ||
                Math.Abs(depth.ReceivedTicks - frame.ReceivedTicks) > DepthTintSeconds * Stopwatch.Frequency ||
                depth.ImageSize != frame.Image.Size) { return; }
            // One tint per depth sample: a sample's grid never changes after it is published.
            if (!ReferenceEquals(depth, _tintDepth)) { _tintDepth = depth; _tint = DepthTint(depth.Grid); }
            if (_tint == null) { return; }
            DrawCells(graphics, _tint, VideoGeometry.ImageRectangle(frame.Image.Size, surface.Viewport),
                Media.BitmapScalingMode.Linear);
        }

        private VideoDepthSample _tintDepth;
        private Media.ImageSource _tint;

        // Null when the grid has no depth range.
        private static Media.ImageSource DepthTint(float[] grid)
        {
            float low = float.MaxValue, high = float.MinValue;
            foreach (float value in grid)
            { if (GeoMath.Finite(value)) { low = Math.Min(low, value); high = Math.Max(high, value); } }
            if (!(high > low)) { return null; }
            var cells = new int[grid.Length];
            for (int index = 0; index < grid.Length; index++)
            {
                float value = grid[index];
                cells[index] = GeoMath.Finite(value) ? HeatColor((value - low) / (high - low)).ToArgb() : 0;
            }
            return CellImage(cells, MediaWorkerDepth.Columns, MediaWorkerDepth.Rows);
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
