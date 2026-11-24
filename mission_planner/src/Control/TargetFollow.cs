// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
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
            Offset(aircraftLatitude, aircraftLongitude, targetLatitude, targetLongitude, out double dn, out double de);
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

        internal static double NextYaw(double? previousDegrees, double bearingDegrees, double seconds)
        {
            if (!previousDegrees.HasValue || !GroundProjection.Finite(previousDegrees.Value))
            { return GroundProjection.Wrap(bearingDegrees); }
            double error = GroundProjection.Wrap(bearingDegrees - previousDegrees.Value);
            if (Math.Abs(error) <= YawDeadbandDegrees) { return previousDegrees.Value; }
            double step = YawRateDegrees * Math.Max(0, Math.Min(.5, seconds));
            return GroundProjection.Wrap(previousDegrees.Value + Math.Max(-step, Math.Min(step, error)));
        }

        internal static double Range(double fromLatitude, double fromLongitude, double toLatitude, double toLongitude)
        {
            Offset(fromLatitude, fromLongitude, toLatitude, toLongitude, out double north, out double east);
            return Math.Sqrt(north * north + east * east);
        }

        private static void Offset(double fromLatitude, double fromLongitude, double toLatitude, double toLongitude,
            out double north, out double east)
        {
            north = (toLatitude - fromLatitude) * Radians * EarthRadiusMeters;
            east = GroundProjection.Wrap(toLongitude - fromLongitude) * Radians * EarthRadiusMeters *
                Math.Cos(fromLatitude * Radians);
        }

        private static bool Finite(params double[] values)
        {
            foreach (double value in values) { if (!GroundProjection.Finite(value)) { return false; } }
            return true;
        }
    }

    // Smoothed target ground velocity. Positions are differenced over at least 0.5 s, because per-frame
    // projection jitter (about 0.5 m) at 30 Hz would read as 15 m/s. A gap or impossible jump restarts it.
    internal sealed class TargetVelocityEstimate
    {
        private const double EarthRadiusMeters = 6378137, Radians = Math.PI / 180, MaximumSpeed = 25, Smoothing = .3;
        private const double Baseline = .5, Gap = 1.5;
        private double _latitude, _longitude;
        private long _ticks;
        internal double North { get; private set; }
        internal double East { get; private set; }

        internal void Update(double latitude, double longitude, long ticks)
        {
            double seconds = _ticks == 0 ? -1 : (ticks - _ticks) / (double)Stopwatch.Frequency;
            if (seconds >= 0 && seconds < Baseline) { return; }
            if (seconds >= Baseline && seconds <= Gap)
            {
                double north = (latitude - _latitude) * Radians * EarthRadiusMeters / seconds;
                double east = GroundProjection.Wrap(longitude - _longitude) * Radians * EarthRadiusMeters *
                    Math.Cos(latitude * Radians) / seconds;
                if (Math.Sqrt(north * north + east * east) <= MaximumSpeed)
                {
                    North += Smoothing * (north - North); East += Smoothing * (east - East);
                    _latitude = latitude; _longitude = longitude; _ticks = ticks;
                    return;
                }
            }
            North = East = 0; _latitude = latitude; _longitude = longitude; _ticks = ticks;
        }

        internal void Reset() { North = East = 0; _ticks = 0; }
    }

    // NOMAD-owned target follow for ArduCopter. The operator arms and selects GUIDED in Mission Planner;
    // NOMAD only streams velocity setpoints while every interlock holds. ArduPilot's simple avoidance acts on
    // those setpoints with the proximity data sent below, and its guided timeout stops the aircraft if they cease.
    internal sealed class TargetFollowController
    {
        private const uint CopterGuided = 4;
        // A short miss coasts: ArduPilot keeps the last velocity, so one late frame does not brake the aircraft.
        private const double SendPeriod = .1, CoastSeconds = 1, LostSeconds = 3, MaximumSampleAge = .5;
        private const double MaximumPositionAge = 1;
        private const ushort SetpointMask = 1 | 2 | 4 | 64 | 128 | 256 | 2048; // velocity + yaw only
        private readonly NOMADConfig _config;
        private readonly TargetVelocityEstimate _velocity = new TargetVelocityEstimate();
        private OutputController.NativeTarget _target;
        private long _lastSend, _lastSeen;
        private bool _holding;
        private double? _yaw;
        internal bool Active => _target != null;
        internal double StandoffMeters { get; set; } = 30;
        internal double MaximumSpeed { get; set; } = 5;
        internal double Gain { get; set; } = .5;
        internal string Status { get; private set; } = "Follow off";

        internal TargetFollowController(NOMADConfig config) { _config = config; }

        // Returns a refusal reason, or null when following started.
        internal string Start()
        {
            var target = OutputController.CaptureTarget(_config);
            if (target == null || !target.IsCurrent) { return "Follow needs a writable aircraft connection."; }
            string refusal = Refusal(target);
            if (refusal != null) { return refusal; }
            _target = target; _velocity.Reset(); _holding = false; _yaw = null;
            _lastSeen = Stopwatch.GetTimestamp(); _lastSend = 0;
            Status = "Following";
            return null;
        }

        // Stop always sends one zero-velocity hold while the aircraft is still ours to command.
        internal void Stop(string reason)
        {
            var target = _target; _target = null; _velocity.Reset();
            if (target != null && target.IsCurrent && Refusal(target) == null) { Send(target, 0, 0, null); }
            Status = reason;
        }

        // Called with each fresh tracking result. camera is the delay-compensated pose at that frame.
        internal void Update(bool verified, double sampleAgeSeconds, VideoInputProfile calibration,
            System.Drawing.Size image, System.Drawing.PointF? aim, GroundCameraEstimate camera)
        {
            var target = _target;
            if (target == null) { return; }
            if (!target.IsCurrent) { _target = null; Status = "Follow stopped: aircraft connection changed."; return; }
            string refusal = Refusal(target);
            // The pilot changed mode or disarmed: the aircraft is no longer ours; send nothing.
            if (refusal != null) { _target = null; _velocity.Reset(); Status = "Follow stopped: " + refusal; return; }
            long now = Stopwatch.GetTimestamp();
            bool fresh = verified && aim.HasValue && camera != null && sampleAgeSeconds >= 0 &&
                sampleAgeSeconds <= MaximumSampleAge && TryAircraft(target, out double latitude, out double longitude);
            GroundAreaAnchor anchor = null;
            if (fresh)
            {
                fresh = GroundProjection.TryCreateAnchor(calibration, image, aim.Value, camera,
                    camera.GroundHeightAboveHomeMeters, out anchor);
            }
            if (!fresh || anchor == null)
            {
                double missing = Seconds(now - _lastSeen);
                if (missing > LostSeconds) { Stop("Follow stopped: target lost for 3 s; holding."); return; }
                if (missing > CoastSeconds && !_holding)
                { Send(target, 0, 0, null); _holding = true; Status = "Follow holding: target not measured."; }
                return;
            }
            _lastSeen = now; _holding = false;
            _velocity.Update(anchor.Latitude, anchor.Longitude, camera.CaptureTicks);
            double sinceSend = Seconds(now - _lastSend);
            if (sinceSend < SendPeriod) { return; }
            TryAircraft(target, out double aircraftLatitude, out double aircraftLongitude);
            if (!TargetFollowLaw.TryVelocity(aircraftLatitude, aircraftLongitude, anchor.Latitude, anchor.Longitude,
                _velocity.North, _velocity.East, StandoffMeters, MaximumSpeed, Gain,
                out double north, out double east, out double yaw))
            { Send(target, 0, 0, null); _holding = true; Status = "Follow holding: target geometry out of range."; return; }
            _yaw = TargetFollowLaw.NextYaw(_yaw, yaw, sinceSend);
            Send(target, north, east, _yaw);
            Status = "Following: target " + TargetFollowLaw.Range(aircraftLatitude, aircraftLongitude, anchor.Latitude,
                anchor.Longitude).ToString("0") + " m, standoff " + StandoffMeters.ToString("0") + " m, command " +
                Math.Sqrt(north * north + east * east).ToString("0.0") + " m/s";
        }

        // Body-frame 5-degree sectors (cm) for ArduPilot proximity (PRX1_TYPE = 2); it expires them after 0.5 s.
        // MP writes can block on the link; one ordered chain keeps them off the UI thread and never reorders
        // a hold behind an older velocity. A failed write is logged; the guided timeout covers lost setpoints.
        private static readonly object SendGate = new object();
        private static System.Threading.Tasks.Task _sends = System.Threading.Tasks.Task.CompletedTask;

        private static void Post(OutputController.NativeTarget target, object message)
        {
            lock (SendGate)
            {
                _sends = _sends.ContinueWith(_ =>
                {
                    try { if (target.IsCurrent) { target.Connection.sendPacket(message, target.System, target.Component); } }
                    catch (Exception error) { Log.Error("Fly follow send failed: " + error.GetType().Name); }
                }, System.Threading.Tasks.TaskScheduler.Default);
            }
        }

        internal static void SendObstacles(OutputController.NativeTarget target, ushort[] distances)
        {
            if (target == null || !target.IsCurrent || distances == null || distances.Length != 72) { return; }
            var message = new MAVLink.mavlink_obstacle_distance_t
            {
                time_usec = (ulong)(DateTime.UtcNow.Ticks / 10), distances = distances,
                min_distance = (ushort)(DepthObstacles.MinimumRangeMeters * 100),
                max_distance = (ushort)(DepthObstacles.MaximumRangeMeters * 100),
                sensor_type = (byte)MAVLink.MAV_DISTANCE_SENSOR.UNKNOWN, increment = 5,
                frame = (byte)MAVLink.MAV_FRAME.BODY_FRD,
            };
            Post(target, message);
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
            Post(target, message);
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

        private static bool IsCopter(byte type) =>
            type == (byte)MAVLink.MAV_TYPE.QUADROTOR || type == (byte)MAVLink.MAV_TYPE.HEXAROTOR ||
            type == (byte)MAVLink.MAV_TYPE.OCTOROTOR || type == (byte)MAVLink.MAV_TYPE.TRICOPTER ||
            type == (byte)MAVLink.MAV_TYPE.COAXIAL || type == (byte)MAVLink.MAV_TYPE.HELICOPTER ||
            type == (byte)MAVLink.MAV_TYPE.DODECAROTOR;

        private static bool TryAircraft(OutputController.NativeTarget target, out double latitude, out double longitude)
        {
            latitude = longitude = 0;
            var packet = Fresh(target, MAVLink.MAVLINK_MSG_ID.GLOBAL_POSITION_INT, MaximumPositionAge);
            if (packet == null) { return false; }
            var position = packet.ToStructure<MAVLink.mavlink_global_position_int_t>();
            if ((position.lat == 0 && position.lon == 0) || Math.Abs((double)position.lat) > 850000000 ||
                Math.Abs((double)position.lon) > 1800000000) { return false; }
            latitude = position.lat / 1e7; longitude = position.lon / 1e7;
            return true;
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
}
