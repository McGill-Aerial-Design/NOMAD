// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    // Aircraft position and heading at a frame time, without any gimbal: what world-fixed data (the obstacle
    // memory) needs to be expressed around the aircraft.
    internal sealed class AircraftFix
    {
        internal object Epoch { get; }
        internal double Latitude { get; }
        internal double Longitude { get; }
        internal double AltitudeAboveHomeMeters { get; }
        internal double HeadingDegrees { get; }
        internal AircraftFix(object epoch, double latitude, double longitude, double altitudeAboveHome, double heading)
        {
            Epoch = epoch; Latitude = latitude; Longitude = longitude; AltitudeAboveHomeMeters = altitudeAboveHome;
            HeadingDegrees = heading;
        }
    }

    // The newest attitude report of an autopilot mount. Demand: some mounts report the angle that they were told, not
    // the angle that they have.
    internal sealed class GimbalReport
    {
        internal long Ticks { get; }
        internal double Pitch { get; }
        internal bool Demand { get; }
        internal GimbalReport(long ticks, double pitch, bool demand) { Ticks = ticks; Pitch = pitch; Demand = demand; }
    }

    internal sealed class VideoMotionSnapshot
    {
        // Same link and aircraft, and the frame received less than the given seconds ago.
        private readonly Func<double, bool> _isCurrent;
        // Camera pose at the frame time, for placing anything in the world: the reported gimbal attitude when
        // available, else the latest submitted request. A demand (servo report or request) counts only once the
        // gimbal has had time to reach it; null while it may still be moving.
        internal GroundCameraEstimate Camera { get; }
        internal VideoHeadingEstimate Heading { get; }
        // Aircraft attitude at the frame time, for the airframe mask; null without ATTITUDE.
        internal BodyAttitude Body { get; }
        // The last heartbeat said armed. NOMAD learns the airframe mask only on the ground, disarmed.
        internal bool Armed { get; }
        // Why Camera is null, for the operator; null when Camera is present.
        internal string CameraGap { get; }
        // Camera orientation only (attitude and gimbal pose; position NaN), for the airframe mask: it needs no GPS
        // or HOME. Null without ATTITUDE or a gimbal pose, or while the gimbal may still be moving.
        internal GroundCameraEstimate Orientation { get; }
        // Aircraft position and heading at the frame time; null without HOME, position or ATTITUDE.
        internal AircraftFix Aircraft { get; }
        // For the camera delay check; null without an autopilot mount or a report in the last 0.5 s.
        internal GimbalReport Gimbal { get; }
        internal object Epoch { get; }
        internal bool IsCurrent => IsCurrentWithin(.5);
        // The pose stays that of the frame time; a depth frame applied late keeps it (see ApplyDepth).
        internal bool IsCurrentWithin(double seconds) => _isCurrent?.Invoke(seconds) == true;
        internal VideoMotionSnapshot(object epoch, VideoHeadingEstimate heading, Func<double, bool> isCurrent,
            GroundCameraEstimate camera = null, string cameraGap = null, BodyAttitude body = null,
            GroundCameraEstimate orientation = null, AircraftFix aircraft = null, bool armed = false,
            GimbalReport gimbal = null)
        {
            Gimbal = gimbal;
            Armed = armed;
            Epoch = epoch; Heading = heading; _isCurrent = isCurrent; Camera = camera; Aircraft = aircraft;
            CameraGap = cameraGap; Body = body; Orientation = orientation;
        }
    }

    // Only the video worker owns this bounded history; it reads the selected MP connection without requesting data.
    internal sealed class VideoMotionHistory : IDisposable
    {
        private readonly NOMADConfig _config;
        private readonly List<AttitudeSample> _attitudes = new List<AttitudeSample>();
        private readonly List<PositionSample> _positions = new List<PositionSample>();
        private readonly List<PoseSample> _poses = new List<PoseSample>();
        private readonly List<PoseSample> _submittedPoses = new List<PoseSample>();
        private readonly DemandFollower _reportedDemand = new DemandFollower(DemandFollower.ReportGapSeconds);
        private readonly DemandFollower _submittedDemand = new DemandFollower(double.PositiveInfinity);
        private VideoInputProfile _profile;
        private OutputController.NativeTarget _target;
        private MAVState _mav;
        private volatile object _epoch = new object();
        private MAVLink.MAVLinkMessage _lastAttitude, _lastPosition, _lastPose;
        private MAVLink.mavlink_home_position_t? _home;
        private GimbalController.SubmittedPose _lastSubmission;
        // The autopilot sends gimbal attitude at about 2 Hz by default; NOMAD asks for 20 Hz once per link.
        internal const int GimbalReportMicroseconds = 50000;
        // One series of requests per autopilot boot on each link, shared by every video session. An uptime below the
        // last one seen means the autopilot restarted.
        private static readonly object ReportsGate = new object();
        private static MAVState _reportsLink;
        private static uint _reportsUptimeMs;
        private static readonly ReportRate GimbalReports =
            new ReportRate(MAVLink.MAVLINK_MSG_ID.GIMBAL_DEVICE_ATTITUDE_STATUS, GimbalReportMicroseconds);
        private string _gap, _groundGap = "no aircraft position yet";
        // Mission Planner streams GLOBAL_POSITION_INT at about 2 Hz by default (1.9 Hz measured in SITL, gaps up to
        // 1.5 s), so position samples may be 1 s apart. Attitude and gimbal samples keep the 0.5 s limit.
        // While Depth is on, PositionStream asks for 10 Hz.
        internal const double PositionGapSeconds = 1;
        private bool _freshGround, _freshAircraft, _armed;
        private double _groundHeight;
        private string _groundSource;
        // The latest downward rangefinder and terrain reports on this link; once seen, each is required.
        private MAVLink.MAVLinkMessage _downward, _terrain;
        private long _now;
        private long _minimumTicks;
        // The samples have the times at which the autopilot made the reports, not the times at which they came: a report that
        // is 0.25 s late puts a trunk 1.25 m from its place at 5 m/s. The camera delay is measured with the same times.
        // Without the clock of the autopilot there is no pose.
        internal const string NoClock = "no clock of the aircraft (no answer to TIMESYNC)";
        internal object Epoch => _epoch;
        internal VideoHeadingEstimate Heading { get; private set; }

        internal VideoMotionHistory(NOMADConfig config) { _config = config; }

        // profile: the camera's calibration; its gimbal limits and tracking rate time a demand's travel.
        internal void Capture(long frameReceivedTicks, VideoInputProfile profile)
        {
            _profile = profile ?? throw new ArgumentNullException(nameof(profile));
            _now = Stopwatch.GetTimestamp();
            _freshAircraft = false; _freshGround = false; Heading = null;
            _groundGap = "no recent ArduPilot heartbeat or attitude";
            if (frameReceivedTicks > _now || Seconds(_now - frameReceivedTicks) >= .5) { return; }
            var target = OutputController.CaptureTarget(_config);
            if (target == null) { Reset(); return; }
            var mav = target.Connection.MAV;
            if (_target == null || !_target.IsCurrent || !ReferenceEquals(_mav, mav))
            { Reset(); _target = target; _mav = mav; }
            AutopilotClock.Ask(target);
            DateTime utc = DateTime.UtcNow;
            var heartbeat = Packet(mav, MAVLink.MAVLINK_MSG_ID.HEARTBEAT, target.Component, utc, 3.5);
            var attitudePacket = Packet(mav, MAVLink.MAVLINK_MSG_ID.ATTITUDE, target.Component, utc, .5);
            if (heartbeat == null || attitudePacket == null || heartbeat.ToStructure<MAVLink.mavlink_heartbeat_t>()
                .autopilot != (byte)MAVLink.MAV_AUTOPILOT.ARDUPILOTMEGA) { return; }
            var attitude = attitudePacket.ToStructure<MAVLink.mavlink_attitude_t>();
            _armed = (heartbeat.ToStructure<MAVLink.mavlink_heartbeat_t>().base_mode &
                (byte)MAVLink.MAV_MODE_FLAG.SAFETY_ARMED) != 0;
            if (!VideoTrackingAngles.TryPredictHeading(attitude.yaw, attitude.roll, attitude.pitch,
                attitude.pitchspeed, attitude.yawspeed, 0, out _)) { return; }
            if (_lastAttitude != null && Rebooted(_lastAttitude.ToStructure<MAVLink.mavlink_attitude_t>()
                .time_boot_ms, attitude.time_boot_ms))
            { ResetSamples(); _minimumTicks = Ticks(attitudePacket, utc); }
            if (!TryMade(attitudePacket, utc, attitude.time_boot_ms, out long made)) { _groundGap = NoClock; return; }
            if (!ReferenceEquals(_lastAttitude, attitudePacket))
            {
                Add(_attitudes, new AttitudeSample(made, attitude));
                _lastAttitude = attitudePacket;
            }
            _freshAircraft = true;
            CapturePose(utc);
            CapturePosition(utc);
            if (!target.IsCurrent || !ReferenceEquals(target.Connection.MAV, mav)) { Reset(); return; }
            Heading = GetHeading(frameReceivedTicks, 0);
        }

        internal VideoMotionSnapshot Snapshot(long frameReceivedTicks, int delayMilliseconds)
        {
            TryEstimate(frameReceivedTicks, delayMilliseconds, out var camera);
            string gap = camera == null ? _gap : null;
            var epoch = _epoch; var target = _target; var mav = _mav;
            return new VideoMotionSnapshot(epoch, GetHeading(frameReceivedTicks, delayMilliseconds),
                seconds => ReferenceEquals(epoch, _epoch) && target?.IsCurrent == true &&
                    ReferenceEquals(target.Connection.MAV, mav) &&
                    Seconds(Stopwatch.GetTimestamp() - frameReceivedTicks) >= 0 &&
                    Seconds(Stopwatch.GetTimestamp() - frameReceivedTicks) < seconds, camera, gap,
                Body(frameReceivedTicks, delayMilliseconds), Orientation(frameReceivedTicks, delayMilliseconds),
                Aircraft(frameReceivedTicks, delayMilliseconds), _armed, NewestReport());
        }

        private GimbalReport NewestReport()
        {
            var pose = _poses.Count == 0 ? null : _poses[_poses.Count - 1];
            return pose == null ? null : new GimbalReport(pose.Ticks, pose.Pitch, pose.Demand);
        }

        private AircraftFix Aircraft(long frameReceivedTicks, int delayMilliseconds)
        {
            if (!_freshGround || !_home.HasValue || !Current() ||
                !QueryTicks(frameReceivedTicks, delayMilliseconds, out long ticks) ||
                !TryHeading(ticks, out double heading) ||
                !TryPosition(ticks, out double latitude, out double longitude, out double altitude)) { return null; }
            return new AircraftFix(_epoch, latitude, longitude, altitude - _home.Value.altitude / 1000.0, heading);
        }

        // Camera orientation at the frame time, without position (see VideoMotionSnapshot.Orientation).
        private GroundCameraEstimate Orientation(long frameReceivedTicks, int delayMilliseconds)
        {
            if (!Current() || !QueryTicks(frameReceivedTicks, delayMilliseconds, out long ticks) ||
                !TryHeading(ticks, out double heading) || !TryPose(ticks, out var pose) || ticks < pose.ReachedTicks ||
                !TryCameraAngles(ticks, pose, heading, out double pitch, out double roll, out double cameraHeading))
            { return null; }
            return new GroundCameraEstimate(_epoch, double.NaN, double.NaN, double.NaN, double.NaN, pitch, roll,
                cameraHeading, ticks, pose.Source);
        }

        // Earth-frame camera angles of a pose at the frame time. A body-relative (servo) pose turns with the aircraft:
        // its angles are applied after the aircraft attitude.
        private bool TryCameraAngles(long ticks, PoseSample pose, double aircraftHeading, out double pitch,
            out double roll, out double heading)
        {
            pitch = pose.Pitch; roll = pose.Roll;
            heading = GeoMath.Wrap(pose.Yaw + (pose.EarthYaw ? 0 : aircraftHeading));
            if (!pose.BodyTilt) { return true; }
            var body = BodyAt(ticks, aircraftHeading);
            if (body == null) { return false; }
            Compose(body, pose.Roll, pose.Pitch, pose.Yaw, out roll, out pitch, out heading);
            return true;
        }

        // Earth roll, pitch and heading of a camera at servo joint angles on this body. The joints nest yaw (on the
        // body), then roll, then pitch (camera), as on a 3-axis servo gimbal; the servo demand is joint angles, so
        // they compose in that mechanical order. debt: the order is that of the sim gimbal; revisit when a gimbal
        // with another nesting is used; then add the nesting to the profile.
        internal static void Compose(BodyAttitude body, double roll, double pitch, double yaw,
            out double earthRoll, out double earthPitch, out double earthHeading)
        {
            var joints = Multiply(Multiply(Matrix(0, 0, yaw), Matrix(roll, 0, 0)), Matrix(0, pitch, 0));
            var m = Multiply(Matrix(body.RollDegrees, body.PitchDegrees, body.YawDegrees), joints);
            earthPitch = -Math.Asin(Math.Max(-1, Math.Min(1, m[2, 0]))) * 180 / Math.PI;
            earthRoll = Math.Atan2(m[2, 1], m[2, 2]) * 180 / Math.PI;
            earthHeading = Math.Atan2(m[1, 0], m[0, 0]) * 180 / Math.PI;
        }

        // Body-to-earth (north, east, down) rotation of Z-Y-X angles in degrees.
        private static double[,] Matrix(double roll, double pitch, double yaw)
        {
            double r = roll * Math.PI / 180, p = pitch * Math.PI / 180, y = yaw * Math.PI / 180;
            double cr = Math.Cos(r), sr = Math.Sin(r), cp = Math.Cos(p), sp = Math.Sin(p);
            double cy = Math.Cos(y), sy = Math.Sin(y);
            return new[,]
            {
                { cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr },
                { sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr },
                { -sp, cp * sr, cp * cr },
            };
        }

        private static double[,] Multiply(double[,] a, double[,] b)
        {
            var m = new double[3, 3];
            for (int row = 0; row < 3; row++)
            {
                for (int column = 0; column < 3; column++)
                {
                    for (int k = 0; k < 3; k++) { m[row, column] += a[row, k] * b[k, column]; }
                }
            }
            return m;
        }

        // Roll and pitch between the two ATTITUDE samples around the frame time (or the nearest), heading as above.
        private BodyAttitude Body(long frameReceivedTicks, int delayMilliseconds)
        {
            if (!QueryTicks(frameReceivedTicks, delayMilliseconds, out long ticks) || !TryHeading(ticks, out double yaw))
            { return null; }
            return BodyAt(ticks, yaw);
        }

        private BodyAttitude BodyAt(long ticks, double yaw)
        {
            if (!Bracket(_attitudes, ticks, out int before, out int after, out double fraction)) { return null; }
            var first = _attitudes[before].Value; var second = _attitudes[after].Value;
            double roll = first.roll + fraction * (second.roll - first.roll);
            double pitch = first.pitch + fraction * (second.pitch - first.pitch);
            return new BodyAttitude(roll * 180 / Math.PI, pitch * 180 / Math.PI, yaw);
        }

        // Camera pose at the frame time (see VideoMotionSnapshot.Camera); false with the reason in the gap.
        internal bool TryEstimate(long frameReceivedTicks, int delayMilliseconds, out GroundCameraEstimate estimate)
        {
            estimate = null;
            PoseSample pose = null;
            long ticks = 0;
            double aircraftHeading = 0, latitude = 0, longitude = 0, altitude = 0;
            _gap = !_freshGround || !_home.HasValue ? _groundGap :
                !Current() ? "aircraft link changed" :
                !QueryTicks(frameReceivedTicks, delayMilliseconds, out ticks) ? "frame is outside the motion history" :
                !TryHeading(ticks, out aircraftHeading) ? "no aircraft attitude" :
                !TryPose(ticks, out pose) ? PoseGap() :
                ticks < pose.ReachedTicks ? "the gimbal is still moving to its target" :
                !TryPosition(ticks, out latitude, out longitude, out altitude)
                    ? "no recent aircraft position" : null;
            if (_gap != null) { return false; }
            if (!TryCameraAngles(ticks, pose, aircraftHeading, out double pitch, out double roll, out double heading))
            { _gap = "no aircraft attitude for the servo gimbal angles"; return false; }
            estimate = new GroundCameraEstimate(_epoch, latitude, longitude, altitude, _home.Value.altitude / 1000.0,
                pitch, roll, heading, ticks, pose.Source, _groundHeight, _home.Value.latitude / 1e7,
                _home.Value.longitude / 1e7, _groundSource);
            return true;
        }

        internal VideoHeadingEstimate GetHeading(long frameReceivedTicks, int delayMilliseconds)
        {
            if (!_freshAircraft || !Current() || !QueryTicks(frameReceivedTicks, delayMilliseconds, out long ticks) ||
                !TryHeading(_now, out double currentHeading) ||
                !TryHeading(ticks, out double frameHeading) || !TryPose(ticks, out var pose))
            { return null; }
            double cameraHeading = pose.Yaw + (pose.EarthYaw ? 0 : frameHeading);
            return new VideoHeadingEstimate((float)GeoMath.Wrap(currentHeading - cameraHeading),
                pose.Source, frameReceivedTicks);
        }

        private void CapturePosition(DateTime utc)
        {
            var homePacket = Packet(_mav, MAVLink.MAVLINK_MSG_ID.HOME_POSITION, _target.Component, utc, double.MaxValue);
            var positionPacket = Packet(_mav, MAVLink.MAVLINK_MSG_ID.GLOBAL_POSITION_INT, _target.Component, utc,
                PositionGapSeconds);
            var gpsPacket = Packet(_mav, MAVLink.MAVLINK_MSG_ID.GPS_RAW_INT, _target.Component, utc, 1.5);
            if (homePacket == null || (_minimumTicks > 0 && Ticks(homePacket, utc) < _minimumTicks))
            { _groundGap = "no HOME position since the aircraft started"; return; }
            if (positionPacket == null || Ticks(positionPacket, utc) < _minimumTicks)
            { _groundGap = "no aircraft position in the last " + PositionGapSeconds + " s"; return; }
            if (gpsPacket == null || Ticks(gpsPacket, utc) < _minimumTicks)
            { _groundGap = "no GPS report in the last 1.5 s"; return; }
            var home = homePacket.ToStructure<MAVLink.mavlink_home_position_t>();
            var position = positionPacket.ToStructure<MAVLink.mavlink_global_position_int_t>();
            var gps = gpsPacket.ToStructure<MAVLink.mavlink_gps_raw_int_t>();
            if (gps.fix_type < 3 || gps.fix_type > 8)
            { _groundGap = "no 3D GPS fix (GPS 1 fix type " + gps.fix_type + ")"; return; }
            if (Math.Abs((double)home.latitude) > 850000000 || Math.Abs((double)home.longitude) > 1800000000 ||
                Math.Abs((double)position.lat) > 850000000 || Math.Abs((double)position.lon) > 1800000000)
            { _groundGap = "aircraft or HOME position is out of range"; return; }
            if (Math.Abs((double)position.alt - position.relative_alt - home.altitude) > 3000)
            { _groundGap = "HOME altitude does not match the aircraft position"; return; }
            if (_home.HasValue && (_home.Value.latitude != home.latitude || _home.Value.longitude != home.longitude ||
                _home.Value.altitude != home.altitude))
            { _epoch = new object(); _positions.Clear(); _lastPosition = null; }
            _home = home;
            if (_lastPosition != null && Rebooted(_lastPosition.ToStructure<MAVLink.mavlink_global_position_int_t>()
                .time_boot_ms, position.time_boot_ms))
            { ResetSamples(); _minimumTicks = Ticks(positionPacket, utc); _groundGap = "aircraft restarted"; return; }

            if (!TryMade(positionPacket, utc, position.time_boot_ms, out long made)) { _groundGap = NoClock; return; }
            if (!ReferenceEquals(_lastPosition, positionPacket))
            {
                Add(_positions, new PositionSample(made, position));
                _lastPosition = positionPacket;
            }
            _freshGround = MeasureGroundHeight(position, home.altitude / 1000.0, utc);
        }

        // The mounts of ArduPilot that report their target angle, because their gimbal sends none: servo, Solo, SToRM32
        // with MAVLink, brushless PWM and CADDX (get_attitude_quaternion of each AP_Mount backend).
        internal static bool ReportsDemand(double mountType) =>
            mountType == 1 || mountType == 2 || mountType == 4 || mountType == 7 || mountType == 13;

        // A gimbal on NOMAD servo outputs has no feedback: NOMAD's own command is its pose. An autopilot mount has only
        // its own attitude reports; NOMAD never uses its command for that, so a missing report refuses the pose.
        private void CapturePose(DateTime utc)
        {
            if (CustomServo()) { CaptureSubmittedPose(); _poses.Clear(); _lastPose = null; return; }
            _submittedPoses.Clear(); _lastSubmission = null; _submittedDemand.Reset();
            var packet = Packet(_mav, MAVLink.MAVLINK_MSG_ID.GIMBAL_DEVICE_ATTITUDE_STATUS, _target.Component, utc, .5);
            byte primary = PrimaryMount();
            if (primary != 0) { RequestGimbalReports(packet); }
            if (packet != null && packet.ToStructure<MAVLink.mavlink_gimbal_device_attitude_status_t>()
                .gimbal_device_id != primary) { packet = null; }
            if (primary != 0 && packet != null && Ticks(packet, utc) >= _minimumTicks)
            {
                var reported = packet.ToStructure<MAVLink.mavlink_gimbal_device_attitude_status_t>();
                // ArduPilot servo mounts (MNT_TYPE 1) have no attitude feedback: they report the servo demand,
                // which is relative to the body (AP_Mount_Servo::get_attitude_quaternion), in every mode.
                string typeName = "MNT" + primary + "_TYPE";
                double type = _mav.param.ContainsKey(typeName) ? _mav.param[typeName].Value : 0;
                bool servo = type == 1, demand = ReportsDemand(type);
                if (!TryReportedPose(reported, out double pitch, out double roll, out double yaw, out bool earth, servo))
                { _poses.Clear(); _lastPose = null; _reportedDemand.Reset(); return; }
                if (_lastPose != null && Rebooted(_lastPose
                    .ToStructure<MAVLink.mavlink_gimbal_device_attitude_status_t>().time_boot_ms, reported.time_boot_ms))
                { ResetSamples(); _minimumTicks = Ticks(packet, utc); return; }
                string source = "Estimated autopilot primary mount " + primary + " report";
                source += servo ? " / servo body angles" : earth ? " / earth yaw" : " / vehicle yaw";
                if (!ReferenceEquals(_lastPose, packet) && TryMade(packet, utc, reported.time_boot_ms, out long ticks))
                {
                    // A demand is not a measurement: it holds only once the gimbal can be there.
                    long reached = demand ? _reportedDemand.Step(ticks, pitch, roll, yaw, _profile) : ticks;
                    Add(_poses, new PoseSample(ticks, reached, pitch, roll, yaw, earth && !servo, source, servo, demand));
                    _lastPose = packet;
                    ObserveMount();
                }
                return;
            }
            _poses.Clear(); _lastPose = null;
        }

        // Gives the newest mount report to the gimbal controls, with the time since which it stands still.
        private void ObserveMount()
        {
            long binding = GimbalController.BindingRevision;
            if (!_target.IsCurrent || !TryCommandAngles(_poses[_poses.Count - 1], out double pitch, out double yaw)) { return; }
            // Straight down or up, a small movement gives a large change of the yaw.
            bool vertical = Math.Abs(pitch) > 80;
            long newest = _poses[_poses.Count - 1].Ticks, since = newest;
            for (int index = _poses.Count - 2; index >= 0 && Seconds(newest - since) < SteadySeconds; index--)
            {
                if (Seconds(since - _poses[index].Ticks) > ReportGapSeconds ||
                    !TryCommandAngles(_poses[index], out double before, out double yawBefore) ||
                    Math.Abs(before - pitch) > SteadyDegrees ||
                    (!vertical && Math.Abs(GeoMath.Wrap(yawBefore - yaw)) > SteadyDegrees)) { break; }
                since = _poses[index].Ticks;
            }
            GimbalController.Observe(binding, Seconds(newest - since) < SteadySeconds ? (long?)null : since, (float)pitch,
                vertical ? (float?)null : (float)yaw, TiltLimit(_poses[_poses.Count - 1]));
        }

        // -1 or 1 when the tilt servo is at its lower or upper limit: each command beyond that angle gives the same report.
        private int TiltLimit(PoseSample pose)
        {
            if (!pose.BodyTilt) { return 0; }
            string name = "MNT" + PrimaryMount() + "_PITCH_";
            bool At(string end, int side) => _mav.param.ContainsKey(name + end) &&
                side * (pose.Pitch - _mav.param[name + end].Value) > -.5;
            return At("MIN", -1) ? -1 : At("MAX", 1) ? 1 : 0;
        }
        // A mount that turns faster than 0.5 deg/s does not stand still: a slow motor must not end its own command.
        private const double SteadySeconds = 2, SteadyDegrees = 1, ReportGapSeconds = .5;

        // The frames of DO_MOUNT_CONTROL: the pitch is to the horizon, the yaw is to the nose of the aircraft.
        private bool TryCommandAngles(PoseSample pose, out double pitch, out double yaw)
        {
            pitch = yaw = 0;
            if (pose.BodyTilt)
            {
                var body = TryHeading(pose.Ticks, out double nose) ? BodyAt(pose.Ticks, nose) : null;
                if (body == null) { return false; }
                pitch = ServoCommandPitch(body, pose.Pitch, pose.Yaw, HasPanServo());
                yaw = GeoMath.Wrap(pose.Yaw);
                return true;
            }
            if (!TryHeading(pose.Ticks, out double aircraft) ||
                !TryCameraAngles(pose.Ticks, pose, aircraft, out pitch, out _, out double heading)) { return false; }
            yaw = GeoMath.Wrap(heading - aircraft);
            return true;
        }

        // The pitch command that gave this tilt servo angle. ArduPilot sends the yaw to the pan servo as it is, and takes the lean of
        // the aircraft from the pitch, turned to the pan servo if there is one (AP_Mount_Servo::update_angle_outputs). The
        // camera direction (Compose) is different: a mount without a roll servo leans with the aircraft.
        internal static double ServoCommandPitch(BodyAttitude body, double tilt, double pan, bool hasPan)
        {
            double turn = hasPan ? pan * Math.PI / 180 : 0;
            return tilt + body.PitchDegrees * Math.Cos(turn) - body.RollDegrees * Math.Sin(turn);
        }

        private bool HasPanServo()
        {
            // SERVOn_FUNCTION: 6 is the yaw of mount 1, 12 the yaw of mount 2.
            int function = PrimaryMount() == 2 ? 12 : 6;
            for (int output = 1; output <= 32; output++)
            {
                string name = "SERVO" + output + "_FUNCTION";
                if (_mav.param.ContainsKey(name) && _mav.param[name].Value == function) { return true; }
            }
            return false;
        }

        private byte PrimaryMount()
        {
            if (!_mav.param.ContainsKey("MNT1_TYPE")) { return 0; }
            double first = _mav.param["MNT1_TYPE"].Value;
            if (!GeoMath.Finite(first) || first < 0 || first != Math.Truncate(first)) { return 0; }
            if (first > 0) { return 1; }
            if (!_mav.param.ContainsKey("MNT2_TYPE")) { return 0; }
            double second = _mav.param["MNT2_TYPE"].Value;
            return GeoMath.Finite(second) && second > 0 && second == Math.Truncate(second) ? (byte)2 : (byte)0;
        }

        private void CaptureSubmittedPose()
        {
            var submitted = GimbalController.LastSubmittedPose;
            if (submitted == null || submitted.Generation != _target.Generation ||
                submitted.SubmittedTicks < _minimumTicks || submitted.SubmittedTicks > _now)
            { _submittedPoses.Clear(); _lastSubmission = null; _submittedDemand.Reset(); return; }
            if (!ReferenceEquals(submitted, _lastSubmission) && (submitted.Acknowledged ?
                AutopilotClock.TryLeft(_target, submitted.SubmittedTicks, out long ticks) :
                AutopilotClock.TryReached(_target, submitted.SubmittedTicks, out ticks)))
            {
                // A shorter round trip gives an earlier time. The newest command stays the last one.
                if (_submittedPoses.Count > 0) { ticks = Math.Max(ticks, _submittedPoses[_submittedPoses.Count - 1].Ticks + 1); }
                long reached = _submittedDemand.Step(ticks, submitted.Pitch, submitted.Roll,
                    submitted.Yaw, _profile);
                Add(_submittedPoses, new PoseSample(ticks, reached, submitted.Pitch,
                    submitted.Roll, submitted.Yaw, false, "Estimated NOMAD servo gimbal command / body angles", true));
                _lastSubmission = submitted;
            }
        }

        // Z-Y-X angles of a mount report. servoJoints: the report is the joint demand of a servo mount (Compose).
        internal static bool TryReportedPose(MAVLink.mavlink_gimbal_device_attitude_status_t reported,
            out double pitch, out double roll, out double yaw, out bool earth, bool servoJoints = false)
        {
            pitch = roll = yaw = 0; earth = false;
            int frameFlags = reported.flags & 96;
            // Retracted (flag 1) stows the camera. Neutral (flag 2) is a real, fixed pointing: its attitude is valid.
            if (reported.failure_flags != 0 || (reported.flags & 1) != 0 || frameFlags == 96 ||
                reported.q == null || reported.q.Length != 4) { return false; }
            double norm = 0;
            foreach (float value in reported.q)
            { if (!GeoMath.Finite(value)) { return false; } norm += value * value; }
            if (norm < .95 || norm > 1.05) { return false; }
            double scale = Math.Sqrt(norm), w = reported.q[0] / scale, x = reported.q[1] / scale;
            double y = reported.q[2] / scale, z = reported.q[3] / scale;
            double sinPitch = Math.Max(-1, Math.Min(1, 2 * (w * y - z * x)));
            pitch = Math.Asin(sinPitch) * 180 / Math.PI;
            roll = Math.Atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)) * 180 / Math.PI;
            yaw = Math.Atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)) * 180 / Math.PI;
            // Straight down or up, roll and yaw turn about the same axis and their split is noise: all goes to yaw.
            if (Math.Abs(sinPitch) > 1 - 1e-6)
            { roll = 0; yaw = Math.Atan2(2 * (w * z - x * y), 1 - 2 * (x * x + z * z)) * 180 / Math.PI; }
            // Past ±90° pitch the extraction gives the same rotation as roll + 180, 180 - pitch, yaw + 180. A servo
            // roll joint never turns that far, and Compose nests the joints in another order: undo the flip.
            if (servoJoints && Math.Abs(roll) > 90)
            {
                roll -= Math.Sign(roll) * 180;
                pitch = (pitch < 0 ? -180 : 180) - pitch;
                yaw = GeoMath.Wrap(yaw + 180);
            }
            earth = frameFlags == 64 || (frameFlags == 0 && (reported.flags & 16) != 0);
            return true;
        }

        private bool TryHeading(long ticks, out double heading)
        {
            heading = 0;
            if (!Bracket(_attitudes, ticks, out int before, out int after, out double fraction)) { return false; }
            var first = _attitudes[before]; var second = _attitudes[after];
            if (before != after)
            {
                heading = GeoMath.Wrap(first.Value.yaw * 180 / Math.PI + fraction *
                    GeoMath.Wrap((second.Value.yaw - first.Value.yaw) * 180 / Math.PI));
                return true;
            }
            if (!VideoTrackingAngles.TryPredictHeading(first.Value.yaw, first.Value.roll, first.Value.pitch,
                first.Value.pitchspeed, first.Value.yawspeed, Seconds(ticks - first.Ticks), out float radians))
            { return false; }
            heading = radians * 180 / Math.PI; return true;
        }

        private bool TryPosition(long ticks, out double latitude, out double longitude, out double altitude)
        {
            latitude = longitude = altitude = 0;
            if (!Bracket(_positions, ticks, out int before, out int after, out double fraction, PositionGapSeconds))
            { return false; }
            var first = _positions[before].Value; var second = _positions[after].Value;
            if (before == after)
            { return TryPredictPosition(first, Seconds(ticks - _positions[before].Ticks), out latitude, out longitude,
                out altitude); }
            latitude = (first.lat + fraction * ((double)second.lat - first.lat)) / 1e7;
            longitude = GeoMath.Wrap(first.lon / 1e7 + fraction *
                GeoMath.Wrap((second.lon - (double)first.lon) / 1e7));
            altitude = (first.alt + fraction * ((double)second.alt - first.alt)) / 1000;
            return true;
        }

        internal static bool TryPredictPosition(MAVLink.mavlink_global_position_int_t position, double age,
            out double latitude, out double longitude, out double altitude)
        {
            latitude = longitude = altitude = 0;
            double northSpeed = position.vx / 100.0, eastSpeed = position.vy / 100.0, downSpeed = position.vz / 100.0;
            if (!GeoMath.Finite(age) || age < 0 || age >= PositionGapSeconds ||
                Math.Abs((double)position.lat) > 850000000 || Math.Abs((double)position.lon) > 1800000000 ||
                Math.Sqrt(northSpeed * northSpeed + eastSpeed * eastSpeed) > 100 || Math.Abs(downSpeed) > 50)
            { return false; }
            latitude = position.lat / 1e7 + northSpeed * age / 6378137 * 180 / Math.PI;
            longitude = GeoMath.Wrap(position.lon / 1e7 + eastSpeed * age /
                (6378137 * Math.Cos(position.lat / 1e7 * Math.PI / 180)) * 180 / Math.PI);
            altitude = position.alt / 1000.0 - downSpeed * age;
            return Math.Abs(latitude) <= 85;
        }

        // Ground below the aircraft relative to HOME, read from the flight controller each position update. Once a
        // downward rangefinder or terrain report has been seen on this link, it is required: a stale or invalid
        // reading refuses the ground. Only above the rangefinder range does the next source take over, named so.
        private bool MeasureGroundHeight(MAVLink.mavlink_global_position_int_t position, double homeMslMeters,
            DateTime utc)
        {
            var distance = Packet(_mav, MAVLink.MAVLINK_MSG_ID.DISTANCE_SENSOR, _target.Component, utc, double.MaxValue);
            if (distance != null && Ticks(distance, utc) >= _minimumTicks && distance.ToStructure<
                MAVLink.mavlink_distance_sensor_t>().orientation ==
                (byte)MAVLink.MAV_SENSOR_ORIENTATION.MAV_SENSOR_ROTATION_PITCH_270) { _downward = distance; }
            var report = Packet(_mav, MAVLink.MAVLINK_MSG_ID.TERRAIN_REPORT, _target.Component, utc, double.MaxValue);
            if (report != null && Ticks(report, utc) >= _minimumTicks) { _terrain = report; }
            var attitude = _lastAttitude.ToStructure<MAVLink.mavlink_attitude_t>();
            _groundGap = GroundHeight(position, homeMslMeters, attitude.roll, attitude.pitch,
                _downward == null ? (double?)null : (utc - _downward.rxtime).TotalSeconds,
                _downward?.ToStructure<MAVLink.mavlink_distance_sensor_t>(),
                _terrain == null ? (double?)null : (utc - _terrain.rxtime).TotalSeconds,
                _terrain?.ToStructure<MAVLink.mavlink_terrain_report_t>(), out _groundHeight, out _groundSource);
            return _groundGap == null;
        }

        // Ground height above HOME from the downward rangefinder; above its range, or without it, from terrain data,
        // else HOME level (the autopilot's altitude above HOME). Returns null, or why the ground is unknown. Ages are
        // seconds since the last reading; null when that sensor was never seen.
        internal static string GroundHeight(MAVLink.mavlink_global_position_int_t position, double homeMslMeters,
            double rollRadians, double pitchRadians, double? rangefinderAge, MAVLink.mavlink_distance_sensor_t? downward,
            double? terrainAge, MAVLink.mavlink_terrain_report_t? terrain, out double height, out string source)
        {
            height = 0; source = null;
            string reason = " (no downward rangefinder or terrain data)";
            if (downward.HasValue)
            {
                var sensor = downward.Value;
                if (rangefinderAge > .5) { return "no downward rangefinder reading in the last 0.5 s"; }
                if (sensor.current_distance <= sensor.min_distance)
                {
                    return "downward rangefinder reads at its minimum (" + sensor.min_distance / 100.0 +
                        " m); the aircraft is too low";
                }
                if (sensor.current_distance < sensor.max_distance)
                {
                    double tilt = Math.Cos(rollRadians) * Math.Cos(pitchRadians);
                    if (tilt < Math.Cos(30 * Math.PI / 180))
                    { return "the aircraft tilts more than 30°, so the downward rangefinder does not give height"; }
                    // Same datum as every user of the ground (altitude less HOME less ground), not relative_alt:
                    // the two may differ by up to 3 m, and that error would go into the height above the ground.
                    height = position.alt / 1000.0 - homeMslMeters - sensor.current_distance / 100.0 * tilt;
                    source = "downward rangefinder";
                    return Checked(height, source);
                }
                reason = " (above the " + sensor.max_distance / 100.0 + " m downward rangefinder range)";
            }
            if (terrain.HasValue)
            {
                var ground = terrain.Value;
                // The report describes terrain under the aircraft; one from a position ~50 m away or more is old.
                double lonScale = Math.Max(.1, Math.Cos(position.lat / 1e7 * Math.PI / 180));
                if (terrainAge > 3) { return "no terrain report in the last 3 s"; }
                if (ground.spacing == 0 || Math.Abs((double)ground.lat - position.lat) >= 5000 ||
                    Math.Abs((double)ground.lon - position.lon) * lonScale >= 5000)
                { return "the terrain report is not for the aircraft position"; }
                height = ground.terrain_height - homeMslMeters;
                source = "terrain data" + (downward.HasValue ? reason : "");
                return Checked(height, source);
            }
            source = "HOME level" + reason;
            return null;
        }

        private static string Checked(double height, string source) =>
            GeoMath.Finite(height) && Math.Abs(height) <= 10000 ? null
                : "ground height from " + source + " is invalid";

        private bool TryPose(long ticks, out PoseSample pose)
        {
            pose = null;
            if (CustomServo()) { return TrySubmittedPose(ticks, out pose); }
            for (int index = _poses.Count - 1; index >= 0; --index)
            {
                if (_poses[index].Ticks > ticks) { continue; }
                double age = Seconds(ticks - _poses[index].Ticks);
                if (age <= .5) { pose = _poses[index]; return true; }
                break;
            }
            return false;
        }

        private bool CustomServo() => _target?.Profile?.SelectedGimbalAxes?.Count > 0;

        private string PoseGap() =>
            CustomServo() ? "no NOMAD servo gimbal command yet" :
            PrimaryMount() == 0 ? "no autopilot mount (MNT1_TYPE) and no NOMAD servo gimbal" :
            "no gimbal attitude report from the autopilot in the last 0.5 s (NOMAD asked for 20 Hz)";

        // Asks the autopilot for GIMBAL_DEVICE_ATTITUDE_STATUS at 20 Hz. A new link or a restart needs new requests.
        private void RequestGimbalReports(MAVLink.MAVLinkMessage newest)
        {
            var attitude = _mav.getPacketLast((uint)MAVLink.MAVLINK_MSG_ID.ATTITUDE);
            uint uptime = attitude == null ? 0 : attitude.ToStructure<MAVLink.mavlink_attitude_t>().time_boot_ms;
            lock (ReportsGate)
            {
                if (!ReferenceEquals(_reportsLink, _mav) || uptime < _reportsUptimeMs) { GimbalReports.Restart(); }
                _reportsLink = _mav; _reportsUptimeMs = uptime;
            }
            GimbalReports.Keep(_target, newest);
        }

        private bool TrySubmittedPose(long ticks, out PoseSample pose)
        {
            pose = null;
            var current = GimbalController.LastSubmittedPose;
            if (current == null || current.Generation != _target.Generation ||
                !ReferenceEquals(current, _lastSubmission)) { return false; }
            for (int index = _submittedPoses.Count - 1; index >= 0; --index)
            {
                if (_submittedPoses[index].Ticks > ticks) { continue; }
                pose = _submittedPoses[index]; return true;
            }
            return false;
        }

        // A frame newer than the newest sample is predicted from it for up to 0.5 s: telemetry often lags the frame.
        private static bool Bracket<T>(List<T> samples, long ticks, out int before, out int after,
            out double fraction, double maximumGap = .5) where T : TimedSample
        {
            before = after = 0; fraction = 0;
            for (int index = samples.Count - 1; index >= 0; --index)
            {
                if (samples[index].Ticks > ticks) { continue; }
                before = index; after = index;
                if (samples[index].Ticks == ticks) { return true; }
                if (index == samples.Count - 1) { return Seconds(ticks - samples[index].Ticks) < maximumGap; }
                after = index + 1;
                long interval = samples[after].Ticks - samples[before].Ticks;
                if (interval <= 0 || Seconds(interval) > maximumGap) { return false; }

                fraction = (ticks - samples[before].Ticks) / (double)interval; return true;
            }
            return false;
        }

        private MAVLink.MAVLinkMessage Packet(MAVState mav, MAVLink.MAVLINK_MSG_ID id, byte component,
            DateTime utc, double maximumAge)
        {
            var packet = mav?.getPacketLast((uint)id);
            if (packet == null || packet.sysid != _target.System || packet.compid != component ||
                packet.rxtime.Kind != DateTimeKind.Utc) { return null; }
            double age = (utc - packet.rxtime).TotalSeconds;
            return age >= 0 && age <= maximumAge ? packet : null;
        }

        private void Add<T>(List<T> samples, T sample) where T : TimedSample
        {
            if (samples.Count > 0 && sample.Ticks <= samples[samples.Count - 1].Ticks) { return; }
            // The newest of the old samples stays: a servo command is the pose until the next one.
            while (samples.Count >= 128 || (samples.Count > 1 && Seconds(_now - samples[1].Ticks) > 3))
            { samples.RemoveAt(0); }
            samples.Add(sample);
        }

        // A negative delay asks for a time after the picture: heading and position are then predicted within the limit
        // of Bracket, and the gimbal pose is the newest report.
        private bool QueryTicks(long received, int delayMilliseconds, out long ticks)
        {
            ticks = received - (long)(delayMilliseconds / 1000.0 * Stopwatch.Frequency);
            return delayMilliseconds >= VideoInputProfile.MinimumPoseDelayMs &&
                delayMilliseconds <= VideoInputProfile.MaximumPoseDelayMs && received <= _now &&
                Seconds(_now - received) < .5 && ticks > 0;
        }
        private bool Current() => _target?.IsCurrent == true && ReferenceEquals(_target.Connection.MAV, _mav);
        private long Ticks(MAVLink.MAVLinkMessage packet, DateTime utc) =>
            _now - (long)((utc - packet.rxtime).TotalSeconds * Stopwatch.Frequency);
        // The time at which the autopilot made a report, never later than its arrival.
        private bool TryMade(MAVLink.MAVLinkMessage packet, DateTime utc, uint bootMs, out long ticks)
        {
            if (!AutopilotClock.TryMade(_target, bootMs, out ticks)) { return false; }
            ticks = Math.Min(ticks, Ticks(packet, utc));
            return true;
        }
        private static double Seconds(long ticks) => ticks / (double)Stopwatch.Frequency;
        private static bool Rebooted(uint previous, uint current) => current != previous &&
            unchecked(current - previous) > 0x80000000;
        private void ResetSamples()
        {
            _epoch = new object(); _attitudes.Clear(); _positions.Clear(); _poses.Clear(); _submittedPoses.Clear();
            _lastAttitude = _lastPosition = _lastPose = null; _lastSubmission = null;
            _reportedDemand.Reset(); _submittedDemand.Reset();
            _downward = _terrain = null;
            _home = null; _freshGround = false; Heading = null;
        }
        internal void Reset()
        { ResetSamples(); _target = null; _mav = null; _freshAircraft = false; _minimumTicks = 0; }
        public void Dispose() => Reset();

        // The physical gimbal behind a stream of demand angles (servo reports or NOMAD requests). It is modelled to
        // move at the profile's tracking rate: the slowest the gimbal may be, since the tracker already commands that
        // rate. Step returns when the gimbal can have reached the new demand (within ReachedDegrees). The model only
        // delays trust in a demand; its intermediate angles are never used as a pose. After a reset or a gap in the
        // demands the gimbal position is unknown: a demand holds once it has been steady for a full limit-to-limit
        // travel.
        internal sealed class DemandFollower
        {
            internal const double ReachedDegrees = 1, ReportGapSeconds = 1;
            private readonly double _gapSeconds;
            private readonly double[] _position = new double[3], _demand = new double[3];
            private long _ticks, _steadySince;
            private bool _started, _known;

            internal DemandFollower(double gapSeconds) { _gapSeconds = gapSeconds; }

            internal void Reset() { _started = _known = false; }

            // After a report gap the gimbal can be anywhere: it is known again after a steady demand of this long.
            internal static double FullTravelSeconds(VideoInputProfile profile) => Math.Max(
                profile.PitchMaxDeg - profile.PitchMinDeg, profile.YawMaxDeg - profile.YawMinDeg) /
                (double)profile.TrackingMaxRateDegSec;

            internal long Step(long ticks, double pitch, double roll, double yaw, VideoInputProfile profile)
            {
                double rate = profile.TrackingMaxRateDegSec;
                double travelSeconds = FullTravelSeconds(profile);
                var demand = new[] { pitch, roll, yaw };
                double elapsed = Seconds(ticks - _ticks);
                // Unseen time proves nothing: after a gap the gimbal is unknown and steadiness counts from now.
                if (_started && elapsed > _gapSeconds) { _known = false; _steadySince = ticks; }
                if (_started && !_known && elapsed >= 0 && Seconds(ticks - _steadySince) >= travelSeconds)
                { _known = true; Array.Copy(_demand, _position, 3); }
                if (_known)
                {
                    double step = rate * Math.Max(0, elapsed), remaining = 0;
                    for (int axis = 0; axis < 3; axis++)
                    {
                        _position[axis] += Math.Max(-step, Math.Min(step, _demand[axis] - _position[axis]));
                        remaining = Math.Max(remaining, Math.Abs(demand[axis] - _position[axis]) - ReachedDegrees);
                    }
                    Array.Copy(demand, _demand, 3); _ticks = ticks;
                    return ticks + (long)(Math.Max(0, remaining) / rate * Stopwatch.Frequency);
                }
                bool moved = !_started;
                for (int axis = 0; axis < 3; axis++) { moved |= Math.Abs(demand[axis] - _demand[axis]) > ReachedDegrees; }
                if (moved) { _steadySince = ticks; }
                _started = true; Array.Copy(demand, _demand, 3); _ticks = ticks;
                return _steadySince + (long)(travelSeconds * Stopwatch.Frequency);
            }
        }

        private abstract class TimedSample
        {
            internal long Ticks { get; }
            protected TimedSample(long ticks) { Ticks = ticks; }
        }
        private sealed class AttitudeSample : TimedSample
        {
            internal MAVLink.mavlink_attitude_t Value { get; }
            internal AttitudeSample(long ticks, MAVLink.mavlink_attitude_t value) : base(ticks) { Value = value; }
        }
        private sealed class PositionSample : TimedSample
        {
            internal MAVLink.mavlink_global_position_int_t Value { get; }
            internal PositionSample(long ticks, MAVLink.mavlink_global_position_int_t value) : base(ticks) { Value = value; }
        }
        private sealed class PoseSample : TimedSample
        {
            // When the gimbal can be at this pose; a frame before it must not use the pose to place anything.
            internal long ReachedTicks { get; }
            internal double Pitch { get; }
            internal double Roll { get; }
            internal double Yaw { get; }
            internal bool EarthYaw { get; }
            // Roll and pitch relative to the aircraft body (servo demand), not to the horizon.
            internal bool BodyTilt { get; }
            // The report is the angle that the mount was told.
            internal bool Demand { get; }
            internal string Source { get; }
            internal PoseSample(long ticks, long reached, double pitch, double roll, double yaw, bool earth,
                string source, bool bodyTilt = false, bool demand = false) : base(ticks)
            {
                ReachedTicks = reached; Pitch = pitch; Roll = roll; Yaw = yaw; EarthYaw = earth; Source = source;
                BodyTilt = bodyTilt; Demand = demand;
            }
        }
    }
}
