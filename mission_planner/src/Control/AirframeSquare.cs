// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;

namespace NOMAD.MissionPlanner
{
    // The learning square: four 5 m legs around the start point, nose along each leg, so the airframe learner gets
    // views from four headings and the background moves behind every body direction.
    internal static class AirframeSquareLaw
    {
        internal const double HalfMeters = 2.5, SpeedMetersPerSecond = 1, TurnDegreesPerSecond = 20;
        internal const double ArriveMeters = .4, AlignedDegrees = 8;
        // Corners clockwise from north-east, as north and east metres from the start point.
        private static readonly int[] CornerNorth = { 1, -1, -1, 1 }, CornerEast = { 1, 1, -1, -1 };

        internal static void Corner(int corner, out double north, out double east)
        {
            north = CornerNorth[corner % 4] * HalfMeters; east = CornerEast[corner % 4] * HalfMeters;
        }

        // One step from the aircraft position (metres from the start) and heading: the corner to fly to (the next
        // one once this one is reached), the velocity, and the yaw target. Turns in place until the nose is along
        // the leg, then flies it; the yaw target moves at TurnDegreesPerSecond at most.
        internal static int Step(int corner, double north, double east, double headingDegrees, double? previousYaw,
            double seconds, out double velocityNorth, out double velocityEast, out double yawDegrees)
        {
            Corner(corner, out double toNorth, out double toEast);
            if (Math.Sqrt(Math.Pow(toNorth - north, 2) + Math.Pow(toEast - east, 2)) < ArriveMeters)
            {
                corner++;
                Corner(corner, out toNorth, out toEast);
            }
            double dn = toNorth - north, de = toEast - east, distance = Math.Sqrt(dn * dn + de * de);
            double bearing = Math.Atan2(de, dn) * 180 / Math.PI;
            yawDegrees = TargetFollowLaw.NextYaw(previousYaw ?? headingDegrees, bearing, seconds, TurnDegreesPerSecond);
            velocityNorth = velocityEast = 0;
            if (Math.Abs(GroundProjection.Wrap(bearing - headingDegrees)) > AlignedDegrees || distance <= 0)
            { return corner; }
            double speed = Math.Min(SpeedMetersPerSecond, .6 * distance);
            velocityNorth = speed * dn / distance; velocityEast = speed * de / distance;
            return corner;
        }
    }

    // Flies the learning square in GUIDED with the same velocity setpoints as fly follow. The operator arms, takes
    // off and selects GUIDED in Mission Planner; any mode change, disarm, stale position, leaving the area or the
    // time limit stops it. If NOMAD stops sending, ArduPilot's guided timeout stops the aircraft.
    internal sealed class AirframeSquareFlight
    {
        internal const double MinimumAltitudeMeters = 5, LeaveMeters = 5, LimitMinutes = 10;
        private const double SendPeriod = .1, PositionLostSeconds = 3;
        private readonly NOMADConfig _config;
        private OutputController.NativeTarget _target;
        private double _startLatitude, _startLongitude;
        private int _corner;
        private double? _yaw;
        private long _started, _lastSend, _lastPosition;
        internal bool Active => _target != null;
        internal string Status { get; private set; }

        internal AirframeSquareFlight(NOMADConfig config) { _config = config; }

        // Returns a refusal reason, or null when the square started. A refusal also stays as the status.
        internal string Start()
        {
            string refusal = Begin();
            if (refusal != null) { Status = refusal; }
            return refusal;
        }

        private string Begin()
        {
            var target = OutputController.CaptureTarget(_config);
            if (target == null || !target.IsCurrent) { return "The square needs a writable aircraft connection."; }
            string refusal = TargetFollowController.Refusal(target);
            if (refusal != null) { return "The square cannot start: " + refusal; }
            if (!TryPose(target, out double latitude, out double longitude, out double altitude, out _))
            { return "The square needs a fresh aircraft position and heading."; }
            if (altitude < MinimumAltitudeMeters)
            { return "Climb to " + MinimumAltitudeMeters + " m or more above HOME before the square."; }
            _target = target; _startLatitude = latitude; _startLongitude = longitude;
            _corner = 0; _yaw = null;
            _started = _lastPosition = Stopwatch.GetTimestamp(); _lastSend = 0;
            Status = "flying the 5 m square";
            return null;
        }

        // Stop sends one zero-velocity hold while the aircraft is still ours to command.
        internal void Stop(string reason)
        {
            var target = _target; _target = null;
            if (target != null && target.IsCurrent && TargetFollowController.Refusal(target) == null)
            { TargetFollowController.SendVelocity(target, 0, 0, null); }
            Status = reason;
        }

        // Called about every 0.1 s while active.
        internal void Tick()
        {
            var target = _target;
            if (target == null) { return; }
            if (!target.IsCurrent) { _target = null; Status = "square stopped: aircraft connection changed"; return; }
            string refusal = TargetFollowController.Refusal(target);
            // The pilot changed mode or disarmed: the aircraft is no longer ours; send nothing.
            if (refusal != null) { _target = null; Status = "square stopped: " + refusal; return; }
            long now = Stopwatch.GetTimestamp();
            double seconds = Seconds(now - _lastSend);
            if (seconds < SendPeriod) { return; }
            if (Seconds(now - _started) > LimitMinutes * 60) { Stop("square stopped after 10 minutes; holding"); return; }
            if (!TryPose(target, out double latitude, out double longitude, out _, out double heading))
            {
                if (Seconds(now - _lastPosition) > PositionLostSeconds)
                { Stop("square stopped: no aircraft position for 3 s; holding"); return; }
                _lastSend = now; TargetFollowController.SendVelocity(target, 0, 0, null);
                Status = "square holding: no fresh aircraft position";
                return;
            }
            _lastPosition = now;
            TargetFollowLaw.Offset(_startLatitude, _startLongitude, latitude, longitude, out double north, out double east);
            if (Math.Sqrt(north * north + east * east) > LeaveMeters)
            { Stop("square stopped: the aircraft left the 5 m area; holding"); return; }
            _corner = AirframeSquareLaw.Step(_corner, north, east, heading, _yaw, _lastSend == 0 ? SendPeriod : seconds,
                out double velocityNorth, out double velocityEast, out double yaw);
            _yaw = yaw; _lastSend = now;
            TargetFollowController.SendVelocity(target, velocityNorth, velocityEast, yaw);
            Status = "flying the 5 m square, leg " + (_corner % 4 + 1) + " of 4" +
                (velocityNorth == 0 && velocityEast == 0 ? ", turning" : "");
        }

        // Aircraft position, height above HOME (m) and heading (degrees) from one fresh GLOBAL_POSITION_INT.
        private static bool TryPose(OutputController.NativeTarget target, out double latitude, out double longitude,
            out double altitude, out double heading)
        {
            altitude = heading = 0;
            if (!TargetFollowController.TryAircraft(target, out latitude, out longitude)) { return false; }
            var packet = TargetFollowController.Fresh(target, MAVLink.MAVLINK_MSG_ID.GLOBAL_POSITION_INT, 1);
            if (packet == null) { return false; }
            var position = packet.ToStructure<MAVLink.mavlink_global_position_int_t>();
            if (position.hdg == ushort.MaxValue) { return false; }
            altitude = position.relative_alt / 1000.0; heading = position.hdg / 100.0;
            return true;
        }

        private static double Seconds(long ticks) => ticks / (double)Stopwatch.Frequency;
    }
}
