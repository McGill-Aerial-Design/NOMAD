// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace NOMAD.MissionPlanner
{
    // "NOMAD fly to here": flies an armed ArduCopter in GUIDED to a map point through mapped obstacles. It uses fly
    // follow's safety path: the follow controller's sender, setpoint history, obstacle memory and scan state, the
    // fly follow preflight, PathPlanner.Plan with its stop rule and the GUID_TIMEOUT hold. Only the law differs
    // (PlannedGoToLaw): a fixed goal in place of a tracked target. One NOMAD flight command runs at a time.
    internal sealed class PlannedGoToController
    {
        private const double SendPeriod = .1, LostSeconds = 3, MaximumObstacleAge = 1, MaximumFrameAge = .5;
        private const double ViewMarginDegrees = 5;
        private readonly NOMADConfig _config;
        private readonly TargetFollowController _output;
        private FlightCommand _command;
        private string _status = "GO TO off";
        private double _goalLatitude, _goalLongitude, _guidedTimeout;
        private double? _yaw;
        private long _lastSend;
        private bool _holding;
        internal bool Active => _command?.Active == true;
        internal string Status { get => _command?.EndText ?? _status; private set => _status = value; }
        // The latest planned path, for the video overlay; no points while the aircraft yaws or holds.
        internal FollowRoute Route { get; private set; }
        internal double GoalLatitude => _goalLatitude;
        internal double GoalLongitude => _goalLongitude;

        internal PlannedGoToController(NOMADConfig config, TargetFollowController output)
        { _config = config; _output = output; }

        // The fly to here start checks: the shared fly follow items and the go-to items (FollowPreflight.GoToMark).
        // scanSeconds: the measured depth scan interval; null before it is measured. camera: for the camera delay.
        internal List<PreflightItem> Preflight(bool tracking, bool depthOn, double? scanSeconds,
            VideoInputProfile camera = null) =>
            TargetFollowController.Preflight(OutputController.CaptureTarget(_config), goTo: new FollowPreflightInput
            {
                GoTo = true, Tracking = tracking, DepthOn = depthOn, DepthScanSeconds = scanSeconds,
                ScanGap = _output.ObstacleGap,
                ScanFresh = Seconds(Stopwatch.GetTimestamp() - _output.ObstacleTicks) <= MaximumObstacleAge,
            }, camera: camera);

        // Returns a refusal reason, or null when the go-to started. camera: the pose of the frame on screen. A new
        // go-to replaces a running one.
        internal string Start(double latitude, double longitude, GroundCameraEstimate camera, bool tracking,
            bool depthOn, double? scanSeconds, VideoInputProfile profile = null)
        {
            if (_output.Active) { return "Stop fly follow first: one NOMAD flight command runs at a time."; }
            var target = OutputController.CaptureTarget(_config);
            if (target == null || !target.IsCurrent) { return "Fly to here needs a writable aircraft connection."; }
            string refusal = FollowPreflight.Refusal(Preflight(tracking, depthOn, scanSeconds, profile));
            if (refusal != null) { return refusal; }
            if (camera == null) { return "Fly to here needs a current camera pose."; }
            if (!TargetFollowController.TryAircraft(target, out double aircraftLatitude, out double aircraftLongitude,
                out _, out _, out _, out _)) { return "Fly to here needs a fresh aircraft position."; }
            if (!PlannedGoToLaw.TryGoal(aircraftLatitude, aircraftLongitude, latitude, longitude, out double north,
                out double east)) { return "Fly to here refused: the goal position is not valid."; }
            refusal = PlannedGoToLaw.Refusal(north, east, Near(camera, out _, out _));
            if (refusal != null) { return "Fly to here refused: " + refusal; }
            refusal = _output.Begin(target, "fly to here", "GO TO stopped: ", out var command, out _guidedTimeout);
            if (refusal != null) { return refusal; }
            _command = command; _goalLatitude = latitude; _goalLongitude = longitude;
            _yaw = null; _holding = false; _lastSend = 0; Route = null;
            Status = "GO TO: starting, " + Math.Sqrt(north * north + east * east).ToString("0") + " m";
            return null;
        }

        // As TargetFollowController.Stop.
        internal bool Stop(string reason, bool fault = false)
        { Route = null; return _command?.End(reason, fault) == true; }

        // Called once per UI frame while active. camera: the pose of the frame on screen and frameAge its age.
        // aircraftMinusCamera: the aircraft heading less the camera heading in that frame (the gimbal yaw offset).
        // A fault (planner, map, law) stops the go-to with one hold and says so; video, depth, obstacle output and
        // fly follow go on.
        internal void Update(GroundCameraEstimate camera, double frameAge, double? aircraftMinusCamera,
            VideoInputProfile calibration)
        {
            try { Advance(camera, frameAge, aircraftMinusCamera, calibration); }
            catch (Exception error)
            {
                // The hold goes first: nothing of the report of a fault may delay it.
                try { Stop("GO TO stopped: fault in the go-to update (" + error.GetType().Name + "; see the log)", fault: true); }
                finally { Log.Error("Fly to here stopped after a fault in its update", error); }
            }
        }

        private void Advance(GroundCameraEstimate camera, double frameAge, double? aircraftMinusCamera,
            VideoInputProfile calibration)
        {
            if (!Active) { return; }
            var target = _command.Target;
            if (!target.IsCurrent) { Stop("GO TO stopped: aircraft connection changed"); return; }
            // As in TargetFollowController.Update: a target of someone else, no news, and then a change by the pilot.
            if (_command.NewGuidedTarget) { Stop("GO TO stopped: a new guided target"); return; }
            string refusal = TargetFollowController.Refusal(target, out double heartbeatAge);
            if (heartbeatAge > TargetFollowController.HeartbeatSeconds) { Stop("GO TO stopped: heartbeat lost"); return; }
            // The pilot changed mode or disarmed: the aircraft is no longer ours; send nothing.
            if (refusal != null) { _command.EndSilent("GO TO stopped: " + refusal + " No command sent."); return; }
            long now = Stopwatch.GetTimestamp();
            double quiet = _output.QuietSeconds(now);
            if (quiet > 0)
            {
                Status = "GO TO: starting, waiting " + quiet.ToString("0.0") + " s for ArduPilot to clear NOMAD's points";
                return;
            }
            if (Seconds(now - _lastSend) < SendPeriod) { return; }
            string why = Seconds(now - _output.ObstacleTicks) > MaximumObstacleAge ?
                "no fresh obstacle scan (" + (_output.ObstacleGap ?? "no depth frame") + ")" :
                camera == null || !(frameAge >= 0 && frameAge <= MaximumFrameAge) ? "no current camera pose" :
                !aircraftMinusCamera.HasValue || !GeoMath.Finite(aircraftMinusCamera.Value) ?
                "no aircraft heading for this frame" : null;
            if (why != null) { Hold(now, why); return; }
            if (!TargetFollowController.TryAircraft(target, out double latitude, out double longitude,
                out double velocityNorth, out double velocityEast, out uint milliseconds, out double positionAge))
            { Hold(now, "no fresh aircraft position"); return; }
            if (!PlannedGoToLaw.TryGoal(latitude, longitude, _goalLatitude, _goalLongitude, out double goalNorth,
                out double goalEast)) { Stop("GO TO stopped: the goal position is not valid"); return; }
            var near = Near(camera, out double mapEast, out double mapNorth);
            // Without the memory's frame neither the planner nor the stop rule can run: hold.
            if (near == null) { Hold(now, "the obstacle memory has no scan for this HOME and link yet"); return; }
            if (PlannedGoToLaw.Blocked(goalNorth, goalEast, near))
            { Stop("GO TO stopped: the goal is within 1 m of a mapped obstacle"); return; }
            double halfView = calibration.HorizontalFovDeg / 2 - ViewMarginDegrees;
            var phase = PlannedGoToLaw.Step(goalNorth, goalEast, camera.HeadingDegrees, halfView,
                _output.MaximumSpeed, _output.Gain, out double north, out double east, out double bearing);
            if (phase == GoToPhase.Arrived)
            {
                Stop("GO TO: arrived within " + PlannedGoToLaw.ArrivalMeters.ToString("0") + " m, holding");
                return;
            }
            if (phase == GoToPhase.Invalid) { Hold(now, "go-to geometry out of range"); return; }
            var motion = _output.Motion(now, velocityNorth, velocityEast, milliseconds, positionAge, _guidedTimeout);
            List<double[]> path = null;
            bool planned = true, moving = phase == GoToPhase.Fly;
            if (moving)
            {
                TargetFollowLaw.LimitToView(north, east, camera.HeadingDegrees, halfView, out north, out east);
                planned = PathPlanner.Plan(north, east, goalNorth, goalEast, motion, near, camera.HeadingDegrees,
                    halfView, out north, out east, out path);
            }
            Route = new FollowRoute(camera.Epoch, mapEast, mapNorth, path, now);
            double course = PlannedGoToLaw.Course(north, east, bearing);
            _yaw = TargetFollowLaw.NextYaw(_yaw ?? TargetFollowController.Heading(target),
                PlannedGoToLaw.AircraftYaw(course, aircraftMinusCamera.Value), Seconds(now - _lastSend),
                TargetFollowLaw.YawRate(calibration.TrackingMaxRateDegSec));
            _output.Send(_command, north, east, _yaw);
            _lastSend = now; _holding = false;
            double range = Math.Sqrt(goalNorth * goalNorth + goalEast * goalEast);
            bool stopped = north * north + east * east < .0025;
            if (!moving)
            {
                Status = "GO TO: yawing to course, " + Math.Abs(GeoMath.Wrap(bearing -
                    camera.HeadingDegrees)).ToString("0") + "° to turn, " + range.ToString("0") + " m";
            }
            else if (!planned) { Status = "GO TO HOLDING: no path inside the camera view, " + range.ToString("0") + " m"; }
            else if (stopped)
            {
                Status = "GO TO HOLDING: until the aircraft can turn clear of a mapped obstacle, " +
                    range.ToString("0") + " m";
            }
            else
            {
                Status = "GO TO: " + range.ToString("0") + " m" + (path != null && path.Count > 2 ?
                    " (path around " + near.Count + " mapped obstacle cells)" : "");
            }
        }

        // Mapped points as (north, east) metres from the camera; null without the memory's frame for it.
        private List<double[]> Near(GroundCameraEstimate camera, out double mapEast, out double mapNorth)
        {
            mapEast = mapNorth = 0;
            var map = _output.Map;
            if (map == null || !map.TryLocal(camera.Epoch, camera.Latitude, camera.Longitude,
                camera.AltitudeMslMeters - camera.HomeAltitudeMslMeters, out mapEast, out mapNorth, out double mapUp))
            { return null; }
            return map.Near(mapEast, mapNorth, mapUp, PathPlanner.RadiusMeters + PathPlanner.ComfortMeters,
                DepthObstacles.BelowClearanceMeters, Seconds(Stopwatch.GetTimestamp()));
        }

        // One zero-velocity setpoint (once per hold); the go-to stops after LostSeconds without a command.
        private void Hold(long now, string reason)
        {
            if (!_holding) { _output.Send(_command, 0, 0, null); _holding = true; _lastSend = now; }
            Status = "GO TO HOLDING: " + reason +
                (_output.HoldWrittenSince(_lastSend) ? FlightCommand.HoldWritten : "");
            if (Seconds(now - _lastSend) > LostSeconds) { Stop("GO TO stopped: " + reason + " for 3 s"); }
        }

        private static double Seconds(long ticks) => ticks / (double)Stopwatch.Frequency;
    }
}
