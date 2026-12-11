// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    // Pure follow law: hold a horizontal standoff from a ground target along the line of sight, add the
    // target's own velocity, clamp speed. Altitude is held (vz = 0); yaw faces the target.
    internal static class TargetFollowLaw
    {
        private const double EarthRadiusMeters = 6378137, Radians = Math.PI / 180;

        internal static bool TryVelocity(double aircraftLatitude, double aircraftLongitude, double targetLatitude,
            double targetLongitude, double targetNorth, double targetEast, double standoffMeters, double maximumSpeed,
            double gain, out double north, out double east, out double yawDegrees)
        {
            north = east = yawDegrees = 0;
            if (!Finite(aircraftLatitude, aircraftLongitude, targetLatitude, targetLongitude, targetNorth, targetEast,
                standoffMeters, maximumSpeed, gain) || Math.Abs(aircraftLatitude) > 85 || Math.Abs(targetLatitude) > 85 ||
                standoffMeters < 5 || standoffMeters > 300 || maximumSpeed <= 0 || maximumSpeed > 15 ||
                gain <= 0 || gain > 2) { return false; }
            GroundProjection.Offset(aircraftLatitude, aircraftLongitude, targetLatitude, targetLongitude,
                out double dn, out double de);
            double range = Math.Sqrt(dn * dn + de * de);
            if (range < .5 || range > 1000) { return false; }
            double closing = gain * (range - standoffMeters);
            north = closing * dn / range + targetNorth;
            east = closing * de / range + targetEast;
            double speed = Math.Sqrt(north * north + east * east);
            if (speed > maximumSpeed) { north *= maximumSpeed / speed; east *= maximumSpeed / speed; }
            yawDegrees = Math.Atan2(de, dn) / Radians;
            return true;
        }

        // Projection noise swings the bearing, most at close range. Ignore small changes and turn at a bounded
        // rate, so the aircraft yaw does not chase noise or outrun the gimbal tracking loop.
        internal const double YawDeadbandDegrees = 5, YawRateDegrees = 30;
        // The gimbal counters aircraft yaw from the same rate budget it uses to follow the target in the image
        // (Settings → Video tracking rate). The aircraft turns at 70% of that rate at most, so the gimbal keeps up
        // and keeps 30% to centre the target.
        internal const double GimbalYawShare = .7;

        internal static double YawRate(VideoInputProfile calibration) =>
            Math.Min(YawRateDegrees, GimbalYawShare * calibration.TrackingMaxRateDegSec);

        internal static double NextYaw(double? previousDegrees, double bearingDegrees, double seconds,
            double rateDegrees = YawRateDegrees)
        {
            if (!previousDegrees.HasValue || !GroundProjection.Finite(previousDegrees.Value))
            { return GroundProjection.Wrap(bearingDegrees); }
            double error = GroundProjection.Wrap(bearingDegrees - previousDegrees.Value);
            if (Math.Abs(error) <= YawDeadbandDegrees) { return previousDegrees.Value; }
            double step = rateDegrees * Math.Max(0, Math.Min(.5, seconds));
            return GroundProjection.Wrap(previousDegrees.Value + Math.Max(-step, Math.Min(step, error)));
        }

        // The camera has seen only what is in front of it: never move backwards or outside its view.
        // Velocity outside a cone of halfAngle around the camera heading is cut; a backward command becomes a hold.
        internal static void LimitToView(double north, double east, double cameraHeadingDegrees, double halfAngleDegrees,
            out double limitedNorth, out double limitedEast)
        {
            limitedNorth = limitedEast = 0;
            if (!Finite(north, east, cameraHeadingDegrees, halfAngleDegrees) || halfAngleDegrees <= 0) { return; }
            double heading = cameraHeadingDegrees * Radians;
            double along = north * Math.Cos(heading) + east * Math.Sin(heading);
            if (along <= 0) { return; }
            double cross = -north * Math.Sin(heading) + east * Math.Cos(heading);
            double limit = along * Math.Tan(Math.Min(80, halfAngleDegrees) * Radians);
            cross = Math.Max(-limit, Math.Min(limit, cross));
            limitedNorth = along * Math.Cos(heading) - cross * Math.Sin(heading);
            limitedEast = along * Math.Sin(heading) + cross * Math.Cos(heading);
        }

        // Moves a target point along the line of sight to a nearer range (for the depth range cross-check).
        internal static void AtRange(double fromLatitude, double fromLongitude, double toLatitude, double toLongitude,
            double rangeMeters, out double latitude, out double longitude)
        {
            GroundProjection.Offset(fromLatitude, fromLongitude, toLatitude, toLongitude, out double north,
                out double east);
            double scale = rangeMeters / Math.Max(1e-6, Math.Sqrt(north * north + east * east));
            latitude = fromLatitude + north * scale / (Radians * EarthRadiusMeters);
            longitude = fromLongitude + east * scale / (Radians * EarthRadiusMeters * Math.Cos(fromLatitude * Radians));
        }

        // A hidden target keeps its last measured velocity for a bounded time and distance. False when it was
        // standing still, the time or distance limit is spent, or the inputs are not finite. With 0.5 m projection
        // noise, a still target reads 0.33 m/s at most and a 1.2 m/s walker 0.87 m/s at least (tests).
        internal const double PredictSeconds = 4, PredictMeters = 25, PredictMinimumSpeed = .6;

        internal static bool Predict(double latitude, double longitude, double north, double east, double seconds,
            out double predictedLatitude, out double predictedLongitude)
        {
            predictedLatitude = latitude; predictedLongitude = longitude;
            double speed = Math.Sqrt(north * north + east * east);
            if (!Finite(latitude, longitude, north, east, seconds) || Math.Abs(latitude) > 85 || seconds < 0 ||
                seconds > PredictSeconds || speed < PredictMinimumSpeed || speed * seconds > PredictMeters)
            { return false; }
            predictedLatitude = latitude + north * seconds / (Radians * EarthRadiusMeters);
            predictedLongitude = longitude +
                east * seconds / (Radians * EarthRadiusMeters * Math.Cos(latitude * Radians));
            return true;
        }

        internal static double Range(double fromLatitude, double fromLongitude, double toLatitude, double toLongitude)
        {
            GroundProjection.Offset(fromLatitude, fromLongitude, toLatitude, toLongitude, out double north,
                out double east);
            return Math.Sqrt(north * north + east * east);
        }

        private static bool Finite(params double[] values)
        {
            foreach (double value in values) { if (!GroundProjection.Finite(value)) { return false; } }
            return true;
        }
    }

    // Target ground velocity: the least-squares slope of the positions of the last 2 s. With per-frame projection
    // jitter (about 0.5 m) at 30 Hz, a still target reads 0.33 m/s at most that way; the earlier average of 0.5 s
    // differences read up to 2 m/s. No velocity before 1.8 s of positions: a shorter fit is too noisy (about
    // 0.9 m/s over 0.5 s). A gap or impossible jump restarts it.
    internal sealed class TargetVelocityEstimate
    {
        private const double MaximumSpeed = 25, Window = 2, Baseline = 1.8, Gap = 1.5;
        // North and east metres from the first position, with Stopwatch ticks, oldest first.
        private readonly List<(double North, double East, long Ticks)> _positions = new List<(double, double, long)>();
        private double _latitude, _longitude;
        internal double North { get; private set; }
        internal double East { get; private set; }

        internal void Update(double latitude, double longitude, long ticks)
        {
            if (_positions.Count == 0) { _latitude = latitude; _longitude = longitude; }
            GroundProjection.Offset(_latitude, _longitude, latitude, longitude, out double north, out double east);
            if (_positions.Count > 0)
            {
                var last = _positions[_positions.Count - 1];
                double seconds = Seconds(ticks - last.Ticks);
                if (seconds <= 0) { return; }
                double step = Math.Sqrt((north - last.North) * (north - last.North) +
                    (east - last.East) * (east - last.East));
                if (seconds > Gap || step / Math.Max(seconds, .5) > MaximumSpeed)
                { Reset(); Update(latitude, longitude, ticks); return; }
            }
            _positions.Add((north, east, ticks));
            while (Seconds(ticks - _positions[0].Ticks) > Window) { _positions.RemoveAt(0); }
            North = East = 0;
            if (Seconds(ticks - _positions[0].Ticks) < Baseline) { return; }
            double meanTime = _positions.Average(p => Seconds(p.Ticks - ticks));
            double meanNorth = _positions.Average(p => p.North), meanEast = _positions.Average(p => p.East);
            double spread = 0;
            foreach (var p in _positions)
            {
                double time = Seconds(p.Ticks - ticks) - meanTime;
                spread += time * time; North += time * (p.North - meanNorth); East += time * (p.East - meanEast);
            }
            North /= spread; East /= spread;
        }

        internal void Reset() { North = East = 0; _positions.Clear(); }

        private static double Seconds(long ticks) => ticks / (double)Stopwatch.Frequency;
    }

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
    // NOMAD only streams velocity setpoints while every interlock holds. ArduPilot's simple avoidance acts on
    // those setpoints with the proximity data sent below, and its guided timeout stops the aircraft if they cease.
    internal sealed class TargetFollowController
    {
        private const uint CopterGuided = 4;
        // A short miss coasts: ArduPilot keeps the last velocity, so one late frame does not brake the aircraft.
        // A hidden moving target is followed at its predicted position (TargetFollowLaw.Predict), then held.
        private const double SendPeriod = .1, LostSeconds = 3, MaximumSampleAge = .5;
        private const double MaximumPositionAge = 1, MaximumObstacleAge = 1, ViewMarginDegrees = 5;
        private const ushort SetpointMask = 1 | 2 | 4 | 64 | 128 | 256 | 2048; // velocity + yaw only
        // A running deer reaches about 14 m/s, and fly follow flies at 15 m/s at most (TargetFollowLaw.TryVelocity).
        // A new anchor farther from the predicted position than this speed allows, plus the larger of 3 m and 20% of
        // the range (projection noise), is another object: that sample is not a measurement.
        private const double MaximumTargetSpeed = 15, JumpNoiseMeters = 3, JumpNoiseShare = .2;
        private readonly NOMADConfig _config;
        private readonly TargetVelocityEstimate _velocity = new TargetVelocityEstimate();
        private OutputController.NativeTarget _target;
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
        internal bool Active => _target != null;
        internal double StandoffMeters { get; set; } = 30;
        internal double MaximumSpeed { get; set; } = 5;
        internal double Gain { get; set; } = .5;
        internal string Status { get; private set; } = "Follow off";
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
            _target = target; _velocity.Reset(); _holding = false; _yaw = null;
            lock (_sentGate) { _sent.Clear(); }
            _velocityMilliseconds = 0; _accelerationNorth = _accelerationEast = 0; _seenTicks = 0;
            _guidedTimeout = Math.Max(PathPlanner.CommandSeconds, target.Connection.MAV.param["GUID_TIMEOUT"].Value);
            _lastSeen = Stopwatch.GetTimestamp(); _lastSend = 0;
            Status = "Following";
            return null;
        }

        // Stop sends one zero-velocity hold only while the aircraft is still ours to command; returns whether it sent.
        internal bool Stop(string reason)
        {
            var target = _target; _target = null; _velocity.Reset();
            bool send = target != null && target.IsCurrent && Refusal(target) == null;
            if (send) { Send(target, 0, 0, null); }
            Status = reason + (send ? "; zero-velocity setpoint sent." : "; no command sent.");
            return send;
        }

        // Called with each fresh tracking result. contact is the target's ground contact pixel (bottom centre of
        // its box): the box centre sits above the ground, so its ray lands behind the target and reads too far.
        // depthRange is the horizontal depth-map range at the box, when known; the nearer of the two is used.
        internal void Update(bool verified, double sampleAgeSeconds, VideoInputProfile calibration,
            System.Drawing.Size image, System.Drawing.PointF? contact, GroundCameraEstimate camera,
            double? depthRange = null)
        {
            var target = _target;
            if (target == null) { return; }
            if (!target.IsCurrent) { _target = null; Status = "Follow stopped: aircraft connection changed."; return; }
            string refusal = Refusal(target);
            // The pilot changed mode or disarmed: the aircraft is no longer ours; send nothing.
            if (refusal != null) { _target = null; _velocity.Reset(); Status = "Follow stopped: " + refusal; return; }
            long now = Stopwatch.GetTimestamp();
            if (Seconds(now - ObstacleTicks) > MaximumObstacleAge)
            {
                string why = ObstacleGap ?? "no depth frame";
                if (Seconds(now - _lastSeen) > LostSeconds)
                { Stop("Follow stopped: no obstacle scan for 3 s (" + why + ")"); return; }
                if (!_holding) { Send(target, 0, 0, null); _holding = true; }
                Status = "Follow holding: no fresh obstacle scan (" + why + ").";
                return;
            }
            bool fresh = verified && contact.HasValue && camera != null && sampleAgeSeconds >= 0 &&
                sampleAgeSeconds <= MaximumSampleAge &&
                TryAircraft(target, out double latitude, out double longitude, out _, out _, out _, out _);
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
                { Stop("Follow stopped: target lost for " + missing.ToString("0") + " s"); return; }
                // Hold at once: PathPlanner's stop rule assumes a new setpoint within CommandSeconds, and ArduCopter
                // keeps a velocity for GUID_TIMEOUT. A frame or two without a target ends before the hold acts.
                if (!_holding)
                { Send(target, 0, 0, null); _holding = true; Status = "Follow holding: target not measured."; }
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
            GroundProjection.Offset(_seenLatitude, _seenLongitude, anchor.Latitude, anchor.Longitude, out double north,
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
            GroundCameraEstimate camera, double latitude, double longitude, double? depthRange, string label)
        {
            double sinceSend = Seconds(now - _lastSend);
            if (!TryAircraft(target, out double aircraftLatitude, out double aircraftLongitude, out double velocityNorth,
                out double velocityEast, out uint velocityMilliseconds, out double positionAge))
            { Send(target, 0, 0, null); _holding = true; Status = "Follow holding: no fresh aircraft position."; return; }
            double groundRange = TargetFollowLaw.Range(aircraftLatitude, aircraftLongitude, latitude, longitude);
            double targetLatitude = latitude, targetLongitude = longitude, range = groundRange;
            if (depthRange.HasValue && GroundProjection.Finite(depthRange.Value) && depthRange.Value >= 1 &&
                depthRange.Value < groundRange)
            {
                range = depthRange.Value;
                TargetFollowLaw.AtRange(aircraftLatitude, aircraftLongitude, latitude, longitude, range,
                    out targetLatitude, out targetLongitude);
            }
            if (!TargetFollowLaw.TryVelocity(aircraftLatitude, aircraftLongitude, targetLatitude, targetLongitude,
                _velocity.North, _velocity.East, StandoffMeters, MaximumSpeed, Gain,
                out double north, out double east, out double yaw))
            { Send(target, 0, 0, null); _holding = true; Status = "Follow holding: target geometry out of range."; return; }
            // The first yaw turns from the aircraft heading at the same limited rate.
            _yaw = TargetFollowLaw.NextYaw(_yaw ?? Heading(target), yaw, sinceSend, TargetFollowLaw.YawRate(calibration));

            double halfView = calibration.HorizontalFovDeg / 2 - ViewMarginDegrees;
            TargetFollowLaw.LimitToView(north, east, camera.HeadingDegrees, halfView, out north, out east);
            // Without the memory's frame (no scan since HOME, reboot, link change or Clear) neither the planner nor
            // the stop rule can run: hold, never the unchecked follow velocity.
            if (Map == null || !Map.TryLocal(camera.Epoch, camera.Latitude, camera.Longitude,
                camera.AltitudeMslMeters - camera.HomeAltitudeMslMeters, out double mapEast, out double mapNorth,
                out double mapUp))
            {
                Send(target, 0, 0, null); _holding = true;
                Status = "Follow holding: the obstacle memory has no scan for this HOME and link yet.";
                return;
            }
            var near = Map.Near(mapEast, mapNorth, mapUp, PathPlanner.RadiusMeters + PathPlanner.ComfortMeters,
                DepthObstacles.BelowClearanceMeters, Seconds(now));
            // The path leads to the standoff point on the line of sight to the target.
            GroundProjection.Offset(aircraftLatitude, aircraftLongitude, targetLatitude, targetLongitude,
                out double goalNorth, out double goalEast);
            double along = Math.Max(0, range - StandoffMeters) / Math.Max(range, 1e-6);
            Accelerate(velocityNorth, velocityEast, velocityMilliseconds);
            List<double[]> written;
            lock (_sentGate)
            {
                written = _sent.Select(sent => new[] { Math.Max(0, Seconds(now - sent.Ticks)), sent.North, sent.East })
                    .ToList();
            }
            var motion = new AircraftMotion(velocityNorth, velocityEast, _accelerationNorth, _accelerationEast, written,
                _guidedTimeout, positionAge);
            // Only a moving command that the planner stopped is an obstacle hold.
            bool moving = north * north + east * east >= .0025;
            bool planned = PathPlanner.Plan(north, east, goalNorth * along, goalEast * along, motion, near,
                camera.HeadingDegrees, halfView, out north, out east, out var path);
            Route = new FollowRoute(camera.Epoch, mapEast, mapNorth, path, now);
            string steering = "";
            if (!planned) { steering = " (no path inside the camera view; holding)"; }
            else if (moving && north * north + east * east < .0025)
            { steering = " (holding until the aircraft can turn clear of a mapped obstacle)"; }
            else if (path.Count > 2) { steering = " (path around " + near.Count + " mapped obstacle cells)"; }
            Send(target, north, east, _yaw);
            _holding = false;
            if (!moving && range < StandoffMeters && north * north + east * east < .0025)
            {
                Status = "Holding position, yaw only: target is " + range.ToString("0") + " m away, inside the " +
                    StandoffMeters.ToString("0") + " m standoff.";
                return;
            }
            Status = label + range.ToString("0") + " m (ground ray " + groundRange.ToString("0") +
                (depthRange.HasValue ? " m, depth " + depthRange.Value.ToString("0") : "") + " m), standoff " +
                StandoffMeters.ToString("0") + " m, command " + Math.Sqrt(north * north + east * east).ToString("0.0") +
                " m/s" + (range < StandoffMeters ? " (closer than standoff; no backward flight)" : "") + steering;
        }

        // Obstacle points and setpoints go to ArduPilot (proximity expires after 0.5 s) through one LatestSender.
        // Posts queued or running there, for the latency report.
        internal int PendingSends => _output.Pending;
        private readonly LatestSender _output = new LatestSender();

        // False when the target is no longer current and nothing was written.
        private static bool Write(OutputController.NativeTarget target, object message)
        {
            if (!target.IsCurrent) { return false; }
            target.Connection.sendPacket(message, target.System, target.Component);
            return true;
        }

        // Level (forward, right) obstacle points as one OBSTACLE_DISTANCE_3D batch in body FRD at the aircraft's
        // height. The batch shares time_boot_ms: ArduPilot rebuilds its proximity boundary when the next batch
        // arrives. No points is one zero point, which ArduPilot discards but still counts as data, so proximity stays
        // healthy and the aircraft can arm.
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
            }).Select(message => (Func<bool>)(() => Write(target, message))).ToArray());
        }

        // One GUIDED velocity setpoint (m/s, north and east; vertical held), with a yaw target or keeping the heading.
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

        private void Send(OutputController.NativeTarget target, double north, double east, double? yawDegrees)
        {
            _lastSend = Stopwatch.GetTimestamp();
            var message = new MAVLink.mavlink_set_position_target_local_ned_t
            {
                target_system = target.System, target_component = target.Component,
                coordinate_frame = (byte)MAVLink.MAV_FRAME.LOCAL_NED, vx = (float)north, vy = (float)east, vz = 0,
                yaw = (float)((yawDegrees ?? 0) * Math.PI / 180),
                // A hold without a yaw ignores yaw too, so the aircraft keeps its heading.
                type_mask = (ushort)(SetpointMask | (yawDegrees.HasValue ? 0 : 1024)),
            };
            _output.Setpoint(() => Write(target, message), ticks => Sent(ticks, north, east));
        }

        // A setpoint that reached the link (sender thread). Keeps the newest one older than the delay plus the oldest
        // position report, and all after it.
        private void Sent(long ticks, double north, double east)
        {
            double delay = PathPlanner.Slowest.DelaySeconds + MaximumPositionAge;
            lock (_sentGate)
            {
                _sent.Add((ticks, north, east));
                while (_sent.Count > 1 && Seconds(ticks - _sent[1].Ticks) >= delay) { _sent.RemoveAt(0); }
            }
        }

        // Null when the aircraft is an armed ArduCopter in GUIDED with a fresh heartbeat.
        internal static string Refusal(OutputController.NativeTarget target)
        {
            var heartbeat = Fresh(target, MAVLink.MAVLINK_MSG_ID.HEARTBEAT, 3.5);
            if (heartbeat == null) { return "no fresh heartbeat."; }
            var value = heartbeat.ToStructure<MAVLink.mavlink_heartbeat_t>();
            if (value.autopilot != (byte)MAVLink.MAV_AUTOPILOT.ARDUPILOTMEGA || !IsCopter(value.type))
            { return "follow supports ArduCopter only."; }
            if ((value.base_mode & (byte)MAVLink.MAV_MODE_FLAG.SAFETY_ARMED) == 0) { return "aircraft is disarmed."; }
            if (value.custom_mode != CopterGuided) { return "select GUIDED in Mission Planner first."; }
            return null;
        }

        // ArduPilot must use NOMAD's obstacle data: proximity from MAVLink, and avoidance that includes proximity.
        // Then its simple avoidance also acts in Loiter and on GUIDED velocity, without NOMAD commands.
        internal static string AvoidanceRefusal(OutputController.NativeTarget target) => FollowPreflight.Refusal(
            Preflight(target).Where(item => item.Name == "PRX1_TYPE" || item.Name == "AVOID_ENABLE"));

        // The fly follow preflight from this aircraft's heartbeat and parameters (read-only), plus the video states
        // when given. The stop rule needs GUID_TIMEOUT: how long ArduCopter flies a setpoint when no other comes.
        internal static List<PreflightItem> Preflight(OutputController.NativeTarget target, bool? tracking = null,
            bool? calibrated = null, bool? depthOn = null)
        {
            var input = new FollowPreflightInput
            {
                Tracking = tracking, Calibrated = calibrated, DepthOn = depthOn,
                Connected = target != null && target.IsCurrent,
            };
            if (!input.Connected) { return FollowPreflight.Check(input); }
            var heartbeat = Fresh(target, MAVLink.MAVLINK_MSG_ID.HEARTBEAT, 3.5);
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
            input.GuidedTimeout = Read("GUID_TIMEOUT");
            return FollowPreflight.Check(input);
        }

        private static bool IsCopter(byte type) =>
            type == (byte)MAVLink.MAV_TYPE.QUADROTOR || type == (byte)MAVLink.MAV_TYPE.HEXAROTOR ||
            type == (byte)MAVLink.MAV_TYPE.OCTOROTOR || type == (byte)MAVLink.MAV_TYPE.TRICOPTER ||
            type == (byte)MAVLink.MAV_TYPE.COAXIAL || type == (byte)MAVLink.MAV_TYPE.HELICOPTER ||
            type == (byte)MAVLink.MAV_TYPE.DODECAROTOR;

        // Position, ground velocity (north, east m/s) and its boot time from the latest fresh GLOBAL_POSITION_INT.
        private static bool TryAircraft(OutputController.NativeTarget target, out double latitude, out double longitude,
            out double velocityNorth, out double velocityEast, out uint milliseconds, out double ageSeconds)
        {
            latitude = longitude = velocityNorth = velocityEast = ageSeconds = 0; milliseconds = 0;
            var packet = Fresh(target, MAVLink.MAVLINK_MSG_ID.GLOBAL_POSITION_INT, MaximumPositionAge);
            if (packet == null) { return false; }
            var position = packet.ToStructure<MAVLink.mavlink_global_position_int_t>();
            if ((position.lat == 0 && position.lon == 0) || Math.Abs((double)position.lat) > 850000000 ||
                Math.Abs((double)position.lon) > 1800000000) { return false; }
            latitude = position.lat / 1e7; longitude = position.lon / 1e7;
            ageSeconds = (DateTime.UtcNow - packet.rxtime).TotalSeconds;
            velocityNorth = position.vx / 100.0; velocityEast = position.vy / 100.0;
            milliseconds = position.time_boot_ms;
            return true;
        }

        // Aircraft heading in degrees from a fresh ATTITUDE; null without one (then the first yaw faces the target).
        private static double? Heading(OutputController.NativeTarget target)
        {
            var packet = Fresh(target, MAVLink.MAVLINK_MSG_ID.ATTITUDE, 1);
            if (packet == null) { return null; }
            return packet.ToStructure<MAVLink.mavlink_attitude_t>().yaw * 180 / Math.PI;
        }

        private static MAVLink.MAVLinkMessage Fresh(OutputController.NativeTarget target, MAVLink.MAVLINK_MSG_ID id,
            double maximumAge)
        {
            var packet = target.Connection.MAV?.getPacketLast((uint)id);
            if (packet == null || packet.sysid != target.System || packet.compid != target.Component ||
                packet.rxtime.Kind != DateTimeKind.Utc) { return null; }
            double age = (DateTime.UtcNow - packet.rxtime).TotalSeconds;
            return age >= 0 && age <= maximumAge ? packet : null;
        }

        private static double Seconds(long ticks) => ticks / (double)Stopwatch.Frequency;
    }

    // Fly follow output off the UI thread: Mission Planner writes can block on a slow link. Latest wins: at most one
    // setpoint and one obstacle batch wait, and a newer one replaces an unsent older one. One drain writes them. A
    // waiting setpoint goes before the next message of a batch, so it waits for the one message being written at most,
    // and a hold (the newest setpoint) never waits behind an older velocity. A batch in progress finishes; ArduPilot
    // rebuilds its boundary from each batch. Each send returns false when it wrote nothing (target not current).
    internal sealed class LatestSender
    {
        private readonly object _gate = new object();
        private Func<bool> _setpoint;
        private Action<long> _setpointSent;
        private Func<bool>[] _batch;
        private bool _draining;

        // Posts waiting plus the drain, if it is writing: at most 3.
        internal int Pending
        {
            get { lock (_gate) { return (_setpoint == null ? 0 : 1) + (_batch == null ? 0 : 1) + (_draining ? 1 : 0); } }
        }

        // sent gets the Stopwatch time after the write; it never runs for a setpoint that was replaced or not written.
        internal void Setpoint(Func<bool> send, Action<long> sent)
        { lock (_gate) { _setpoint = send; _setpointSent = sent; Drain(); } }

        internal void Batch(Func<bool>[] sends) { lock (_gate) { _batch = sends; Drain(); } }

        private void Drain()
        {
            if (_draining) { return; }
            _draining = true;
            System.Threading.Tasks.Task.Run(() => Write());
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
                    setpoint = _setpoint != null;
                    if (setpoint) { send = _setpoint; sent = _setpointSent; _setpoint = null; _setpointSent = null; }
                    else
                    {
                        if (batch == null || next >= batch.Length) { batch = _batch; _batch = null; next = 0; }
                        if (batch == null || batch.Length == 0) { _draining = false; return; }
                        send = batch[next++];
                    }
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
