// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    // One fly follow plan in the obstacle memory frame (ENU metres from HOME): the path from the aircraft, or no
    // points when no path inside the camera view was found and the aircraft holds.
    internal sealed class FollowRoute
    {
        internal object Epoch { get; }
        internal IReadOnlyList<double[]> EastNorth { get; }
        internal long Ticks { get; }
        internal FollowRoute(object epoch, double east, double north, List<double[]> path, long ticks)
        {
            Epoch = epoch; Ticks = ticks;
            EastNorth = (path ?? new List<double[]>()).Select(point => new[] { east + point[1], north + point[0] })
                .ToList();
        }
    }

    // NOMAD-owned target follow for ArduCopter. The operator arms and selects GUIDED in Mission Planner;
    // NOMAD only streams velocity setpoints while every interlock holds. NOMAD's planner and stop rule avoid mapped
    // obstacles; ArduPilot gets no NOMAD obstacle points meanwhile, and its guided timeout stops the aircraft if the
    // setpoints cease.
    internal sealed class TargetFollowController
    {
        private const uint CopterGuided = 4;
        // A short miss coasts: ArduPilot keeps the last velocity, so one late frame does not brake the aircraft.
        // A hidden moving target is followed at its predicted position (TargetFollowLaw.Predict), then held.
        private const double SendPeriod = .1, LostSeconds = 3, MaximumSampleAge = .5;
        private const double MaximumObstacleAge = 1, ViewMarginDegrees = 5;
        private const ushort SetpointMask = 1 | 2 | 4 | 64 | 128 | 256 | 2048; // velocity + yaw only
        // A running deer reaches about 14 m/s, and fly follow flies at 15 m/s at most (TargetFollowLaw.TryVelocity).
        // A new anchor farther from the predicted position than this speed allows, plus the larger of 3 m and 20% of
        // the range (projection noise), is another object: that sample is not a measurement.
        private const double MaximumTargetSpeed = 15, JumpNoiseMeters = 3, JumpNoiseShare = .2;
        private readonly NOMADConfig _config;
        private readonly TargetVelocityEstimate _velocity = new TargetVelocityEstimate();
        private FlightCommand _command;
        private string _status = "Follow off";
        private long _lastSend, _lastSeen;
        // Last measured target position, the start point of a prediction.
        private double _seenLatitude, _seenLongitude;
        // Capture time of that position; 0 until the first anchor after Start, which is always taken.
        private long _seenTicks;
        private bool _holding;
        private double? _yaw;
        // Setpoints written to the link (Stopwatch ticks of the write, north, east): the aircraft still flies them for
        // its delay. A setpoint replaced before its write never enters. The sender thread adds; lock _sentGate.
        private readonly List<(long Ticks, double North, double East)> _sent = new List<(long, double, double)>();
        private readonly object _sentGate = new object();
        // Acceleration from the change of GLOBAL_POSITION_INT velocity between two reports (0 at the start).
        private double _velocityNorth, _velocityEast, _accelerationNorth, _accelerationEast;
        private uint _velocityMilliseconds;
        // ArduCopter GUID_TIMEOUT: it keeps flying the last setpoint this long if NOMAD or the link stops.
        private double _guidedTimeout;
        internal bool Active => _command?.Active == true;
        // Any thread, when the end of a command (fly follow or fly to here) is known; it must not block.
        internal Action CommandFinished { get; set; }
        internal double StandoffMeters { get; set; } = 30;
        internal double MaximumSpeed { get; set; } = 5;
        internal double Gain { get; set; } = .5;
        // After the end, the command says why it ended and what went out: the hold is written later, on another thread.
        internal string Status { get => _command?.EndText ?? _status; private set => _status = value; }
        // Stopwatch capture time of the frame of the last obstacle scan in the memory; without a fresh one NOMAD only
        // holds.
        internal long ObstacleTicks { get; set; }
        // Why the latest depth frame gave no obstacle scan; null after a good scan.
        internal string ObstacleGap { get; set; }
        // Remembered obstacles; null when no map is kept.
        internal ObstacleMemory Map { get; set; }
        // The latest planned path, for the video overlay; null before the first plan.
        internal FollowRoute Route { get; private set; }

        internal TargetFollowController(NOMADConfig config) { _config = config; }

        // Returns a refusal reason, or null when following started.
        internal string Start()
        {
            var target = OutputController.CaptureTarget(_config);
            if (target == null || !target.IsCurrent) { return "Follow needs a writable aircraft connection."; }
            string refusal = FollowPreflight.Refusal(Preflight(target));
            if (refusal != null) { return refusal; }
            if (!TryAircraft(target, out _, out _, out _, out _, out _, out _, out _))
            { return "Fly follow needs a fresh position: " + PositionGap(target) + "."; }
            refusal = Begin(target, "fly follow", "Fly follow stopped: ", out var command, out _guidedTimeout);
            if (refusal != null) { return refusal; }
            _command = command; _velocity.Reset(); _holding = false; _yaw = null; _seenTicks = 0;
            _lastSeen = Stopwatch.GetTimestamp();
            Status = "Following";
            return null;
        }

        // Makes a new flight command the active one, with an empty setpoint history. Returns a refusal reason, or null.
        internal string Begin(OutputController.NativeTarget target, string name, string stopped,
            out FlightCommand command, out double guidedTimeout)
        {
            double timeout = target.Connection.MAV.param["GUID_TIMEOUT"].Value;
            guidedTimeout = Math.Max(PathPlanner.CommandSeconds, timeout);
            command = new FlightCommand(target, name, stopped, timeout, _output, ticks => Sent(ticks, 0, 0),
                () => CommandFinished?.Invoke());
            string refusal = command.Start();
            if (refusal == null) { ResetOutput(); }
            return refusal;
        }

        // Stop queues one zero-velocity hold only while the aircraft is still ours to command; returns whether it did.
        // The status of a command that already ended stays: it says what went out.
        internal bool Stop(string reason, bool fault = false) => _command?.End(reason, fault) == true;

        // Called with each fresh tracking result. contact is the target's ground contact pixel (bottom centre of
        // its box): the box centre sits above the ground, so its ray lands behind the target and reads too far.
        // depthRange is the horizontal depth-map range at the box, when known, with the pose of its own frame; the
        // nearer of the two ranges is used.
        internal void Update(bool verified, double sampleAgeSeconds, VideoInputProfile calibration,
            System.Drawing.Size image, System.Drawing.PointF? contact, GroundCameraEstimate camera,
            (double Meters, GroundCameraEstimate Camera)? depthRange = null)
        {
            if (!Active) { return; }
            var target = _command.Target;
            if (!target.IsCurrent) { Stop("Follow stopped: aircraft connection changed"); return; }
            AutopilotClock.Ask(target);
            // Mission Planner or another station flies the aircraft now.
            if (_command.NewGuidedTarget) { Stop("Follow stopped: a new guided target"); return; }
            string refusal = Refusal(target, out double heartbeatAge);
            // No news: the aircraft can still fly the last velocity. Stop decides on the hold and shows the alert.
            if (heartbeatAge > HeartbeatSeconds) { Stop("Follow stopped: heartbeat lost"); return; }
            // The pilot changed mode or disarmed: the aircraft is no longer ours; send nothing.
            if (refusal != null) { _command.EndSilent("Follow stopped: " + refusal + " No command sent."); return; }
            long now = Stopwatch.GetTimestamp();
            double quiet = QuietSeconds(now);
            if (quiet > 0)
            {
                // The target and scan timers start when the quiet start ends.
                _lastSeen = now;
                Status = "Follow starting: waiting " + quiet.ToString("0.0") + " s for ArduPilot to clear NOMAD's points";
                return;
            }
            if (Seconds(now - ObstacleTicks) > MaximumObstacleAge)
            {
                string why = ObstacleGap ?? "no depth frame";
                if (Seconds(now - _lastSeen) > LostSeconds)
                { Stop("Follow stopped: no obstacle scan for 3 s (" + why + ")"); return; }
                if (!_holding) { Send(_command, 0, 0, null); _holding = true; }
                Status = "Follow holding: no fresh obstacle scan (" + why + ").";
                return;
            }
            bool fresh = verified && contact.HasValue && camera != null && sampleAgeSeconds >= 0 &&
                sampleAgeSeconds <= MaximumSampleAge &&
                TryAircraft(target, out _, out _, out _, out _, out _, out _, out _);
            GroundAreaAnchor anchor = null;
            if (fresh)
            {
                fresh = GroundProjection.TryCreateAnchor(calibration, image, contact.Value, camera,
                    camera.GroundHeightAboveHomeMeters, out anchor);
            }
            string jumped = fresh && anchor != null ? Jump(camera, anchor) : null;
            if (jumped != null) { fresh = false; }
            if (!fresh || anchor == null)
            {
                double missing = Seconds(now - _lastSeen);
                // The tracker still searches for the same selection: follow where the target should be now.
                bool current = camera != null && sampleAgeSeconds >= 0 && sampleAgeSeconds <= MaximumSampleAge;
                if (current && TargetFollowLaw.Predict(_seenLatitude, _seenLongitude, _velocity.North,
                    _velocity.East, missing, out double predictedLatitude, out double predictedLongitude))
                {
                    if (Seconds(now - _lastSend) >= SendPeriod)
                    {
                        Command(target, now, calibration, camera, predictedLatitude, predictedLongitude, null,
                            "Following prediction: " + (jumped == null ? "" : jumped + "; ") + "target hidden " +
                            missing.ToString("0.0") + " of " +
                            TargetFollowLaw.PredictSeconds.ToString("0") + " s, predicted target ");
                    }
                    return;
                }
                if (missing > LostSeconds)
                {
                    // The tracker can have the target when nobody knows where the aircraft or its camera is.
                    bool seen = verified && contact.HasValue;
                    Stop("Follow stopped: " + (seen && !TryAircraft(target, out _, out _, out _, out _, out _, out _, out _) ?
                        PositionGap(target) : seen && camera == null ? "no current camera pose" :
                        "target lost for " + missing.ToString("0") + " s"));
                    return;
                }
                // Hold at once: PathPlanner's stop rule assumes a new setpoint within CommandSeconds, and ArduCopter
                // keeps a velocity for GUID_TIMEOUT. A frame or two without a target ends before the hold acts.
                if (!_holding)
                {
                    Send(_command, 0, 0, null); _holding = true;
                    // Without a place of the aircraft, that is the cause, and not the target.
                    Status = "Follow holding: " + (TryAircraft(target, out _, out _, out _, out _, out _, out _, out _) ?
                        "target not measured" : PositionGap(target)) + ".";
                }
                if (jumped != null) { Status = "Follow holding: " + jumped + "."; }
                return;
            }
            _lastSeen = now; _holding = false;
            _seenLatitude = anchor.Latitude; _seenLongitude = anchor.Longitude; _seenTicks = camera.CaptureTicks;
            _velocity.Update(anchor.Latitude, anchor.Longitude, camera.CaptureTicks);
            if (Seconds(now - _lastSend) < SendPeriod) { return; }
            Command(target, now, calibration, camera, anchor.Latitude, anchor.Longitude, depthRange, "Following: target ");
        }

        // Why a new anchor is too far from the predicted target position to be the same target; null when it is
        // plausible or it is the first anchor after Start.
        private string Jump(GroundCameraEstimate camera, GroundAreaAnchor anchor)
        {
            if (_seenTicks == 0) { return null; }
            double elapsed = Math.Max(0, Seconds(camera.CaptureTicks - _seenTicks));
            GeoMath.Offset(_seenLatitude, _seenLongitude, anchor.Latitude, anchor.Longitude, out double north,
                out double east);
            north -= _velocity.North * elapsed; east -= _velocity.East * elapsed;
            double jump = Math.Sqrt(north * north + east * east);
            double range = TargetFollowLaw.Range(camera.Latitude, camera.Longitude, _seenLatitude, _seenLongitude);
            double allowed = MaximumTargetSpeed * elapsed + Math.Max(JumpNoiseMeters, JumpNoiseShare * range);
            return jump <= allowed ? null : "target position jumped " + jump.ToString("0") + " m: not followed";
        }

        // One velocity setpoint toward a measured or predicted target, inside the camera view and around mapped
        // obstacles.
        private void Command(OutputController.NativeTarget target, long now, VideoInputProfile calibration,
            GroundCameraEstimate camera, double latitude, double longitude,
            (double Meters, GroundCameraEstimate Camera)? depthRange, string label)
        {
            double sinceSend = Seconds(now - _lastSend);
            // One place of the aircraft for the whole plan: range, goal, obstacles, height and route. The frame is
            // older (camera, link, decoder and tracker delay).
            if (!TryAircraft(target, out double aircraftLatitude, out double aircraftLongitude,
                out double aircraftAltitude, out double velocityNorth, out double velocityEast,
                out uint velocityMilliseconds, out double positionAge, out double ageError))
            {
                Send(_command, 0, 0, null); _holding = true;
                Status = "Follow holding: " + PositionGap(target) + ".";
                return;
            }
            double groundRange = TargetFollowLaw.Range(aircraftLatitude, aircraftLongitude, latitude, longitude);
            double targetLatitude = latitude, targetLongitude = longitude, range = groundRange;
            // The depth range starts where the depth frame was taken. The nearer of the two places the target.
            if (depthRange is (double depth, GroundCameraEstimate seen) && GeoMath.Finite(depth) && depth >= 1 &&
                depth < TargetFollowLaw.Range(seen.Latitude, seen.Longitude, latitude, longitude))
            {
                TargetFollowLaw.AtRange(seen.Latitude, seen.Longitude, latitude, longitude, depth,
                    out targetLatitude, out targetLongitude);
                range = TargetFollowLaw.Range(aircraftLatitude, aircraftLongitude, targetLatitude, targetLongitude);
            }
            if (!TargetFollowLaw.TryVelocity(aircraftLatitude, aircraftLongitude, targetLatitude, targetLongitude,
                _velocity.North, _velocity.East, StandoffMeters, MaximumSpeed, Gain,
                out double north, out double east, out double yaw))
            { Send(_command, 0, 0, null); _holding = true; Status = "Follow holding: target geometry out of range."; return; }
            // The first yaw turns from the aircraft heading at the same limited rate.
            _yaw = TargetFollowLaw.NextYaw(_yaw ?? Heading(target), yaw, sinceSend,
                TargetFollowLaw.YawRate(calibration.TrackingMaxRateDegSec));

            // The heading of the frame, not the newest one: only that view is in the map. The view starts at the
            // present place. After forward flight inside the view, the camera has seen all of it. After a sideways
            // drift, a strip at one edge is not seen: with 2.5 m of drift, up to 20 m ahead.
            double halfView = calibration.HorizontalFovDeg / 2 - ViewMarginDegrees;
            TargetFollowLaw.LimitToView(north, east, camera.HeadingDegrees, halfView, out north, out east);
            // Without the memory's frame (no scan since HOME, reboot, link change or Clear) neither the planner nor
            // the stop rule can run: hold, never the unchecked follow velocity.
            var near = DepthObstacles.ForPlan(Map, camera, aircraftLatitude, aircraftLongitude, aircraftAltitude,
                Seconds(now), out double mapEast, out double mapNorth);
            if (near == null)
            {
                Send(_command, 0, 0, null); _holding = true;
                Status = "Follow holding: the obstacle memory has no scan for this HOME and link yet.";
                return;
            }
            // The path leads to the standoff point on the line of sight to the target.
            GeoMath.Offset(aircraftLatitude, aircraftLongitude, targetLatitude, targetLongitude,
                out double goalNorth, out double goalEast);
            double along = Math.Max(0, range - StandoffMeters) / Math.Max(range, 1e-6);
            var motion = Motion(now, velocityNorth, velocityEast, velocityMilliseconds, positionAge, ageError, _guidedTimeout);
            // Only a moving command that the planner stopped is an obstacle hold.
            bool moving = north * north + east * east >= .0025;
            bool planned = PathPlanner.Plan(north, east, goalNorth * along, goalEast * along, motion, near,
                camera.HeadingDegrees, halfView, out north, out east, out var path);
            Route = new FollowRoute(camera.Epoch, mapEast, mapNorth, path, now);
            string steering = "";
            if (!planned) { steering = " (holding: no path inside the camera view. Stop and fly around by hand)"; }
            else if (moving && north * north + east * east < .0025)
            { steering = " (holding until the aircraft can turn clear of a mapped obstacle)"; }
            else if (path.Count > 2) { steering = " (path around " + near.Count + " mapped obstacle cells)"; }
            Send(_command, north, east, _yaw);
            _holding = false;
            if (!moving && range < StandoffMeters && north * north + east * east < .0025)
            {
                Status = "Holding position, yaw only: target is " + range.ToString("0") + " m away, inside the " +
                    StandoffMeters.ToString("0") + " m standoff.";
                return;
            }
            Status = label + range.ToString("0") + " m (ground ray " + groundRange.ToString("0") +
                (depthRange.HasValue ? " m, depth " + depthRange.Value.Meters.ToString("0") : "") + " m), standoff " +
                StandoffMeters.ToString("0") + " m, command " + Math.Sqrt(north * north + east * east).ToString("0.0") +
                " m/s" + (range < StandoffMeters ? " (closer than standoff; no backward flight)" : "") + steering;
        }

        // Obstacle points and setpoints go to ArduPilot through one LatestSender.
        // Posts queued or running there, for the latency report.
        internal int PendingSends => _output.Pending;
        private readonly LatestSender _output = new LatestSender();

        // One obstacle message. False when the target is no longer current and nothing was written.
        private static bool Write(OutputController.NativeTarget target, object message)
        {
            if (!target.IsCurrent) { return false; }
            target.Connection.sendPacket(message, target.System, target.Component);
            return true;
        }

        // Level (forward, right) obstacle points as one OBSTACLE_DISTANCE_3D batch in body FRD at the aircraft's
        // height. The batch shares time_boot_ms: ArduPilot rebuilds its proximity boundary when the next batch
        // arrives. No points is one zero point, which ArduPilot discards but still counts as data, so proximity stays
        // healthy and the aircraft can arm. A batch in progress stops when a command starts (FlightCommand.Commanding)
        // or a confirmed termination waits for the link.
        internal void SendObstacles(OutputController.NativeTarget target, List<float[]> points, BodyAttitude attitude)
        {
            if (target == null || !target.IsCurrent || points == null || (points.Count > 0 && attitude == null))
            { return; }
            uint batch = (uint)(Stopwatch.GetTimestamp() * 1000 / Stopwatch.Frequency);
            var body = points.Count == 0 ? new List<float[]> { new float[3] } :
                points.Select(point => ObstacleMemory.Body(point, attitude)).ToList();
            _output.Batch(body.Select(point => new MAVLink.mavlink_obstacle_distance_3d_t
            {
                time_boot_ms = batch, x = point[0], y = point[1], z = point[2],
                min_distance = (float)DepthObstacles.MinimumRangeMeters,
                max_distance = (float)DepthObstacles.MaximumRangeMeters, obstacle_id = ushort.MaxValue,
                sensor_type = (byte)MAVLink.MAV_DISTANCE_SENSOR.UNKNOWN, frame = (byte)MAVLink.MAV_FRAME.BODY_FRD,
            }).Select(message => (Func<bool>)(() =>
                !FlightCommand.Commanding && !TerminationController.FirstFrameWaits && Wrote(Write(target, message)))).ToArray());
        }

        // Quiet start: after the last obstacle point on the link, ArduPilot still acts on it for a while, and NOMAD sends
        // no motion setpoint until then. ArduCopter 4.7.3 SITL (AVOID_MARGIN 5, docs/video.md): proximity health went
        // false 0.41-0.48 s after the last point, but a held setpoint started to move only after 1.5 s, and the move
        // back from an obstacle (AVOID_BACKUP_SPD 0.75) went on for 1.8 s. 2.5 s covers 1.8 s with 0.7 s to spare.
        internal const double QuietStartSeconds = 2.5;
        // Of all video windows: each one with Depth on sends points to the same aircraft.
        private static long _obstacleWrittenTicks;

        private static bool Wrote(bool written)
        {
            if (written) { System.Threading.Interlocked.Exchange(ref _obstacleWrittenTicks, Stopwatch.GetTimestamp()); }
            return written;
        }

        // Seconds left in the quiet start; 0 when no obstacle point went out in the last QuietStartSeconds.
        internal double QuietSeconds(long now)
        {
            long written = System.Threading.Interlocked.Read(ref _obstacleWrittenTicks);
            return written == 0 ? 0 : Math.Max(0, QuietStartSeconds - Seconds(now - written));
        }

        // Forgets the setpoints and velocity reports of an earlier command (fly follow or fly to here).
        internal void ResetOutput()
        {
            lock (_sentGate) { _sent.Clear(); }
            _velocityMilliseconds = 0; _accelerationNorth = _accelerationEast = 0; _lastSend = 0;
        }

        // The stop rule's motion: this velocity report, its acceleration and the setpoints written in the delay.
        internal AircraftMotion Motion(long now, double velocityNorth, double velocityEast, uint milliseconds,
            double positionAge, double ageError, double guidedTimeout)
        {
            Accelerate(velocityNorth, velocityEast, milliseconds);
            List<double[]> written;
            lock (_sentGate)
            {
                written = _sent.Select(sent => new[] { Math.Max(0, Seconds(now - sent.Ticks)), sent.North, sent.East })
                    .ToList();
            }
            return new AircraftMotion(velocityNorth, velocityEast, _accelerationNorth, _accelerationEast, written,
                guidedTimeout, positionAge, ageError);
        }

        // A new report up to 1 s after the last one gives the acceleration; an older one starts again from 0.
        private void Accelerate(double velocityNorth, double velocityEast, uint milliseconds)
        {
            double seconds = (milliseconds - _velocityMilliseconds) / 1000.0;
            if (milliseconds == _velocityMilliseconds) { return; }
            bool recent = _velocityMilliseconds != 0 && milliseconds > _velocityMilliseconds && seconds <= 1;
            _accelerationNorth = recent ? (velocityNorth - _velocityNorth) / seconds : 0;
            _accelerationEast = recent ? (velocityEast - _velocityEast) / seconds : 0;
            _velocityNorth = velocityNorth; _velocityEast = velocityEast; _velocityMilliseconds = milliseconds;
        }

        // One GUIDED velocity setpoint (m/s, north and east; vertical held), with a yaw target or keeping the heading.
        internal void Send(FlightCommand command, double north, double east, double? yawDegrees)
        {
            _lastSend = Stopwatch.GetTimestamp();
            command.Send(Setpoint(command.Target, north, east, yawDegrees), ticks => Sent(ticks, north, east));
        }

        internal static MAVLink.mavlink_set_position_target_local_ned_t Setpoint(OutputController.NativeTarget target,
            double north, double east, double? yawDegrees) => new MAVLink.mavlink_set_position_target_local_ned_t
            {
                target_system = target.System, target_component = target.Component,
                coordinate_frame = (byte)MAVLink.MAV_FRAME.LOCAL_NED, vx = (float)north, vy = (float)east, vz = 0,
                yaw = (float)((yawDegrees ?? 0) * Math.PI / 180),
                // A hold without a yaw ignores yaw too, so the aircraft keeps its heading.
                type_mask = (ushort)(SetpointMask | (yawDegrees.HasValue ? 0 : 1024)),
            };

        // True when the newest setpoint on the link is a zero-velocity one written at or after ticks.
        internal bool HoldWrittenSince(long ticks)
        {
            lock (_sentGate)
            {
                return _sent.Count > 0 && _sent[_sent.Count - 1].Ticks >= ticks && _sent[_sent.Count - 1].North == 0 &&
                    _sent[_sent.Count - 1].East == 0;
            }
        }

        // A setpoint that reached the link (sender thread). Keeps the newest one older than the delay plus the oldest
        // position report, and all after it.
        private void Sent(long ticks, double north, double east)
        {
            double delay = PathPlanner.Slowest.DelaySeconds + PathPlanner.MaximumPositionAge;
            lock (_sentGate)
            {
                _sent.Add((ticks, north, east));
                while (_sent.Count > 1 && Seconds(ticks - _sent[1].Ticks) >= delay) { _sent.RemoveAt(0); }
            }
        }

        // An older heartbeat is no news of the aircraft: a command does not start, and a running one ends.
        internal const double HeartbeatSeconds = 3.5;
        internal const string NoHeartbeat = "Mission Planner has no heartbeat of the aircraft.";

        // What the newest heartbeat says, also when it is old: null for an armed ArduCopter in GUIDED.
        internal static string Refusal(OutputController.NativeTarget target, out double ageSeconds)
        {
            var heartbeat = Newest(target, MAVLink.MAVLINK_MSG_ID.HEARTBEAT, out ageSeconds);
            if (heartbeat == null) { return NoHeartbeat; }
            var value = heartbeat.ToStructure<MAVLink.mavlink_heartbeat_t>();
            if (value.autopilot != (byte)MAVLink.MAV_AUTOPILOT.ARDUPILOTMEGA || !IsCopter(value.type))
            { return "the aircraft is not an ArduCopter."; }
            if ((value.base_mode & (byte)MAVLink.MAV_MODE_FLAG.SAFETY_ARMED) == 0) { return "the aircraft is disarmed."; }
            return value.custom_mode == CopterGuided ? null :
                "the mode is " + FollowPreflight.ModeName(value.custom_mode) + ", not GUIDED.";
        }

        // ArduPilot uses NOMAD's obstacle points in flight NOMAD does not command (Loiter, Mission Planner commands)
        // only with proximity from MAVLink and avoidance that includes proximity. The first advice; null when both pass.
        internal static string AvoidanceAdvice(OutputController.NativeTarget target) => Preflight(target)
            .FirstOrDefault(item => (item.Name == "PRX1_TYPE" || item.Name == "AVOID_ENABLE") &&
                item.State != PreflightState.Pass)?.Fix;

        // The fly follow preflight from this aircraft's heartbeat and parameters (read-only), plus the video states
        // when given. The stop rule needs GUID_TIMEOUT: how long ArduCopter flies a setpoint when no other comes.
        // goTo: the fly to here video states, in place of the fly follow ones.
        internal static List<PreflightItem> Preflight(OutputController.NativeTarget target, bool? tracking = null,
            bool? calibrated = null, bool? depthOn = null, double? depthScanSeconds = null,
            FollowPreflightInput goTo = null, VideoInputProfile camera = null)
        {
            var input = goTo ?? new FollowPreflightInput
            { Tracking = tracking, Calibrated = calibrated, DepthOn = depthOn, DepthScanSeconds = depthScanSeconds };
            input.CameraDelayMs = camera?.PictureDelayMs; input.CameraDelayText = camera?.CameraDelayText;
            input.CameraDelayProblem = camera?.CameraDelayProblem;
            input.Connected = target != null && target.IsCurrent;
            if (!input.Connected) { return FollowPreflight.Check(input); }
            var heartbeat = Fresh(target, MAVLink.MAVLINK_MSG_ID.HEARTBEAT, HeartbeatSeconds);
            if (heartbeat != null)
            {
                var value = heartbeat.ToStructure<MAVLink.mavlink_heartbeat_t>();
                input.ArduCopter = value.autopilot == (byte)MAVLink.MAV_AUTOPILOT.ARDUPILOTMEGA && IsCopter(value.type);
                input.Armed = (value.base_mode & (byte)MAVLink.MAV_MODE_FLAG.SAFETY_ARMED) != 0;
                input.Mode = value.custom_mode;
            }
            var parameters = target.Connection.MAV?.param;
            double? Read(string name) =>
                parameters != null && parameters.ContainsKey(name) ? parameters[name].Value : (double?)null;
            input.ProximityType = Read("PRX1_TYPE"); input.AvoidEnable = Read("AVOID_ENABLE");
            input.GuidedTimeout = Read("GUID_TIMEOUT"); input.AvoidMargin = Read("AVOID_MARGIN");
            input.OtherProximity = string.Join(", ", new[] { 1, 2, 3, 4 }.Select(index => "PRX" + index + "_TYPE")
                .Where(name => Read(name) is double type && type != 0 && type != 2)
                .Select(name => name + " = " + Read(name).Value.ToString("0", CultureInfo.InvariantCulture)));
            if (input.OtherProximity.Length == 0) { input.OtherProximity = null; }
            input.Positions = PositionStream.Measured; input.PositionProblem = PositionStream.Problem;
            return FollowPreflight.Check(input);
        }

        private static bool IsCopter(byte type) =>
            type == (byte)MAVLink.MAV_TYPE.QUADROTOR || type == (byte)MAVLink.MAV_TYPE.HEXAROTOR ||
            type == (byte)MAVLink.MAV_TYPE.OCTOROTOR || type == (byte)MAVLink.MAV_TYPE.TRICOPTER ||
            type == (byte)MAVLink.MAV_TYPE.COAXIAL || type == (byte)MAVLink.MAV_TYPE.HELICOPTER ||
            type == (byte)MAVLink.MAV_TYPE.DODECAROTOR;

        // Why TryAircraft gives no position.
        internal static string PositionGap(OutputController.NativeTarget target)
        {
            var packet = Fresh(target, MAVLink.MAVLINK_MSG_ID.GLOBAL_POSITION_INT, double.MaxValue);
            if (packet == null) { return "no position report from the aircraft"; }
            if (!AutopilotClock.TryAge(target, packet.ToStructure<MAVLink.mavlink_global_position_int_t>().time_boot_ms,
                out double age)) { return "NOMAD cannot measure the delay of this link (no answer to TIMESYNC)"; }
            if (age <= PathPlanner.MaximumPositionAge) { return "the position report is not valid"; }
            return PositionStream.Problem ?? string.Format(CultureInfo.InvariantCulture,
                "the newest aircraft position is {0:0.00} s old, and the limit is {1} s. Check the telemetry link " +
                "and the position rate", age, PathPlanner.MaximumPositionAge);
        }

        // From the latest fresh GLOBAL_POSITION_INT: where the aircraft is now (the report plus its velocity for its
        // age), the reported ground velocity (north, east m/s), its boot time and its age with the link delay.
        // PathPlanner needs the age: its stop rule starts at the report.
        internal static bool TryAircraft(OutputController.NativeTarget target, out double latitude, out double longitude,
            out double altitudeMslMeters, out double velocityNorth, out double velocityEast, out uint milliseconds,
            out double ageSeconds) => TryAircraft(target, out latitude, out longitude, out altitudeMslMeters, out velocityNorth,
                out velocityEast, out milliseconds, out ageSeconds, out _);

        // errorSeconds: how much younger the report can be.
        internal static bool TryAircraft(OutputController.NativeTarget target, out double latitude, out double longitude,
            out double altitudeMslMeters, out double velocityNorth, out double velocityEast, out uint milliseconds,
            out double ageSeconds, out double errorSeconds)
        {
            latitude = longitude = altitudeMslMeters = velocityNorth = velocityEast = ageSeconds = errorSeconds = 0; milliseconds = 0;
            var packet = Fresh(target, MAVLink.MAVLINK_MSG_ID.GLOBAL_POSITION_INT, PathPlanner.MaximumPositionAge);
            if (packet == null) { return false; }
            var position = packet.ToStructure<MAVLink.mavlink_global_position_int_t>();
            if (!AutopilotClock.TryAge(target, position.time_boot_ms, out ageSeconds, out errorSeconds) ||
                ageSeconds > PathPlanner.MaximumPositionAge || (position.lat == 0 && position.lon == 0) ||
                !VideoMotionHistory.TryPredictPosition(position, ageSeconds, out latitude, out longitude,
                out altitudeMslMeters)) { return false; }
            velocityNorth = position.vx / 100.0; velocityEast = position.vy / 100.0;
            milliseconds = position.time_boot_ms;
            return true;
        }

        // Aircraft heading in degrees from a fresh ATTITUDE; null without one (then the first yaw faces the target).
        internal static double? Heading(OutputController.NativeTarget target)
        {
            var packet = Fresh(target, MAVLink.MAVLINK_MSG_ID.ATTITUDE, 1);
            if (packet == null) { return null; }
            return packet.ToStructure<MAVLink.mavlink_attitude_t>().yaw * 180 / Math.PI;
        }

        internal static MAVLink.MAVLinkMessage Fresh(OutputController.NativeTarget target, MAVLink.MAVLINK_MSG_ID id,
            double maximumAge)
        {
            var packet = Newest(target, id, out double age);
            return age <= maximumAge ? packet : null;
        }

        // The last packet, of any age. ageSeconds: infinite without a packet, or when the computer clock went back.
        private static MAVLink.MAVLinkMessage Newest(OutputController.NativeTarget target, MAVLink.MAVLINK_MSG_ID id,
            out double ageSeconds)
        {
            ageSeconds = double.PositiveInfinity;
            // The captured aircraft, not the selected one: the hold at the end can go to an aircraft no longer selected.
            var packet = target.Connection.MAVlist[target.System, target.Component]?.getPacketLast((uint)id);
            if (packet == null || packet.sysid != target.System || packet.compid != target.Component ||
                packet.rxtime.Kind != DateTimeKind.Utc) { return null; }
            double age = (DateTime.UtcNow - packet.rxtime).TotalSeconds;
            if (age >= 0) { ageSeconds = age; }
            return packet;
        }

        private static double Seconds(long ticks) => ticks / (double)Stopwatch.Frequency;
    }

    // Fly follow output off the UI thread: Mission Planner writes can block on a slow link. Latest wins: at most one
    // setpoint and one obstacle batch wait, and a newer one replaces an unsent older one. One thread writes them. A
    // waiting setpoint goes before the next message of a batch, so it waits for the one message being written at most,
    // and a hold (the newest setpoint) never waits behind an older velocity. The hold that ends a flight command goes
    // first and nothing replaces it. A batch in progress finishes; ArduPilot rebuilds its boundary from each batch.
    // Each send returns false when it wrote nothing (target not current).
    internal sealed class LatestSender
    {
        private readonly object _gate = new object();
        private Func<bool> _setpoint;
        private Action<long> _setpointSent;
        private readonly Queue<(Func<bool> Send, Action<long> Sent)> _holds = new Queue<(Func<bool>, Action<long>)>();
        private Func<bool>[] _batch;
        // _running: the thread lives. _writing: it has a message. _commands: how many flight commands keep it.
        private bool _running, _writing;
        private int _commands;
        // A field, so that a test can make a start fail.
        private Action<System.Threading.Thread> _start = thread => thread.Start();

        // Posts waiting plus the one being written: at most 3 during a command.
        internal int Pending
        {
            get
            {
                lock (_gate)
                { return _holds.Count + (_setpoint == null ? 0 : 1) + (_batch == null ? 0 : 1) + (_writing ? 1 : 0); }
            }
        }

        // A flight command keeps the thread from its start until its hold is finished. Throws when no thread starts.
        internal void Keep() { lock (_gate) { Drain(); _commands++; } }

        internal void Release() { lock (_gate) { _commands--; System.Threading.Monitor.Pulse(_gate); } }

        // sent gets the Stopwatch time after the write; it never runs for a setpoint that was replaced or not written.
        internal void Setpoint(Func<bool> send, Action<long> sent)
        { lock (_gate) { Drain(); _setpoint = send; _setpointSent = sent; } }

        // The end of a flight command: before each waiting message, and no newer setpoint replaces it.
        internal void Hold(Func<bool> send, Action<long> sent) { lock (_gate) { Drain(); _holds.Enqueue((send, sent)); } }

        internal void Batch(Func<bool>[] sends) { lock (_gate) { Drain(); _batch = sends; } }

        // Before each post, in the lock: when no thread starts, this throws and nothing stays queued. The thread reads
        // the post after the lock.
        private void Drain()
        {
            if (_running) { System.Threading.Monitor.Pulse(_gate); return; }
            // Its own thread: a full thread pool must not delay the hold at the end of a command.
            _start(new System.Threading.Thread(Write) { IsBackground = true, Name = "NOMAD setpoints" });
            _running = true;
        }

        private void Write()
        {
            Func<bool>[] batch = null;
            int next = 0;
            while (true)
            {
                Func<bool> send;
                Action<long> sent = null;
                bool setpoint;
                lock (_gate)
                {
                    setpoint = _holds.Count > 0 || _setpoint != null;
                    if (_holds.Count > 0) { (send, sent) = _holds.Dequeue(); }
                    else if (setpoint) { send = _setpoint; sent = _setpointSent; _setpoint = null; _setpointSent = null; }
                    else
                    {
                        if (batch == null || next >= batch.Length) { batch = _batch; _batch = null; next = 0; }
                        if (batch == null || batch.Length == 0)
                        {
                            _writing = false;
                            if (_commands <= 0) { _running = false; return; }
                            System.Threading.Monitor.Wait(_gate);
                            continue;
                        }
                        send = batch[next++];
                    }
                    _writing = true;
                }
                // A batch stops at its first unwritten or failed message, so a failing link logs once per batch.
                try
                {
                    if (send()) { sent?.Invoke(Stopwatch.GetTimestamp()); }
                    else if (!setpoint) { next = batch.Length; }
                }
                catch (Exception error)
                {
                    Log.Error("Fly follow send failed: " + error.GetType().Name);
                    if (!setpoint) { next = batch.Length; }
                }
            }
        }
    }
}
