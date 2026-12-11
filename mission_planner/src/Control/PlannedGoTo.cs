// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;

namespace NOMAD.MissionPlanner
{
    internal enum GoToPhase { Invalid, Yaw, Fly, Arrived }

    // Pure "NOMAD fly to here" law: the velocity toward a fixed goal before PathPlanner.Plan and its stop rule.
    // The planner sees only what the camera saw, so the aircraft first yaws in place until the goal is inside the
    // camera view, then flies at gain * range, capped at the speed limit (the fly follow limits). It depends only on
    // GroundProjection and PathPlanner, so the Linux SITL driver (tests/goto) can compile it.
    internal static class PlannedGoToLaw
    {
        // Inside the planner's goal tolerance a blocked straight line has no path; the go-to ends there.
        internal const double ArrivalMeters = PathPlanner.GoalToleranceMeters;
        // The planner maps 30 m around the aircraft; past that the course is unseen and unknown. 300 m (10 times the
        // planner radius) bounds a map pick to a distance that the operator can watch, and holds the 200 m SITL
        // corridor (forest-open).
        internal const double MaximumGoalMeters = 10 * PathPlanner.RadiusMeters;
        // The fly follow limits (TargetFollowLaw.TryVelocity).
        internal const double MaximumSpeedLimit = 15, MaximumGain = 2;
        private const double Radians = Math.PI / 180;

        // The goal as (north, east) metres from the aircraft; false when a position is not finite or not valid.
        internal static bool TryGoal(double aircraftLatitude, double aircraftLongitude, double goalLatitude,
            double goalLongitude, out double north, out double east)
        {
            north = east = 0;
            if (!Finite(aircraftLatitude, aircraftLongitude, goalLatitude, goalLongitude) ||
                Math.Abs(aircraftLatitude) > 85 || Math.Abs(goalLatitude) > 85 ||
                Math.Abs(aircraftLongitude) > 180 || Math.Abs(goalLongitude) > 180) { return false; }
            GroundProjection.Offset(aircraftLatitude, aircraftLongitude, goalLatitude, goalLongitude, out north,
                out east);
            return Finite(north, east);
        }

        // Why a go-to to this goal must not start; null when it may. near: mapped obstacle points as (north, east)
        // metres from the aircraft. Only mapped points count: unmapped space is unknown, not clear.
        internal static string Refusal(double goalNorth, double goalEast, IList<double[]> near)
        {
            if (!Finite(goalNorth, goalEast)) { return "the goal position is not valid."; }
            double range = Math.Sqrt(goalNorth * goalNorth + goalEast * goalEast);
            if (range > MaximumGoalMeters)
            {
                return "the goal is " + range.ToString("0") + " m away; fly to here reaches " +
                    MaximumGoalMeters.ToString("0") + " m at most.";
            }
            if (range <= ArrivalMeters)
            { return "the aircraft is already within " + ArrivalMeters.ToString("0") + " m of the goal."; }
            return Blocked(goalNorth, goalEast, near) ? "the goal is within " +
                PathPlanner.ClearanceMeters.ToString("0") + " m of a mapped obstacle." : null;
        }

        // True when a mapped point is nearer than the planner's clearance to the goal.
        internal static bool Blocked(double goalNorth, double goalEast, IList<double[]> near)
        {
            foreach (var point in near ?? Array.Empty<double[]>())
            {
                if (point == null || point.Length < 2 || !Finite(point[0], point[1])) { continue; }
                double dn = point[0] - goalNorth, de = point[1] - goalEast;
                if (dn * dn + de * de < PathPlanner.ClearanceMeters * PathPlanner.ClearanceMeters) { return true; }
            }
            return false;
        }

        // One step toward the goal (north, east metres from the aircraft). Fly: velocity toward the goal. Yaw: the goal
        // is outside the camera view (more than halfView from the camera heading), so the velocity is zero and the
        // aircraft turns first. Arrived: within ArrivalMeters. Invalid: an input is out of range; a hold.
        // bearingDegrees: the goal bearing, the course to face.
        internal static GoToPhase Step(double goalNorth, double goalEast, double cameraHeadingDegrees,
            double halfViewDegrees, double maximumSpeed, double gain, out double north, out double east,
            out double bearingDegrees)
        {
            north = east = bearingDegrees = 0;
            if (!Finite(goalNorth, goalEast, cameraHeadingDegrees, halfViewDegrees, maximumSpeed, gain) ||
                halfViewDegrees <= 0 || halfViewDegrees > 180 || maximumSpeed <= 0 ||
                maximumSpeed > MaximumSpeedLimit || gain <= 0 || gain > MaximumGain) { return GoToPhase.Invalid; }
            double range = Math.Sqrt(goalNorth * goalNorth + goalEast * goalEast);
            if (range > MaximumGoalMeters) { return GoToPhase.Invalid; }
            if (range <= ArrivalMeters) { return GoToPhase.Arrived; }
            bearingDegrees = Math.Atan2(goalEast, goalNorth) / Radians;
            if (Math.Abs(GroundProjection.Wrap(bearingDegrees - cameraHeadingDegrees)) > halfViewDegrees)
            { return GoToPhase.Yaw; }
            double speed = Math.Min(maximumSpeed, gain * range);
            north = speed * goalNorth / range; east = speed * goalEast / range;
            return GoToPhase.Fly;
        }

        // The course to face: the planned velocity's bearing while it moves (the camera looks where the aircraft
        // goes), else the goal bearing.
        internal static double Course(double plannedNorth, double plannedEast, double goalBearingDegrees)
        {
            if (!Finite(plannedNorth, plannedEast) || plannedNorth * plannedNorth + plannedEast * plannedEast < .09)
            { return GroundProjection.Wrap(goalBearingDegrees); }
            return Math.Atan2(plannedEast, plannedNorth) / Radians;
        }

        // The aircraft yaw that turns the camera onto the course. aircraftMinusCamera: the aircraft heading less the
        // camera heading, both of the same frame (a gimbal yaw offset stays where it is).
        internal static double AircraftYaw(double courseDegrees, double aircraftMinusCameraDegrees) =>
            GroundProjection.Wrap(courseDegrees + aircraftMinusCameraDegrees);

        private static bool Finite(params double[] values)
        {
            foreach (double value in values) { if (!GroundProjection.Finite(value)) { return false; } }
            return true;
        }
    }
}
