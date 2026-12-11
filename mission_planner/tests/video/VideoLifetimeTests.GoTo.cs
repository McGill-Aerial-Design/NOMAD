// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using NOMAD.MissionPlanner;

internal static partial class VideoLifetimeTests
{
    // The fly-to-here law: goal metres from positions, start refusals, yaw first, speed limits, arrival and course.
    private static void PlannedGoToLawCases()
    {
        Check(PlannedGoToLaw.TryGoal(45, 0, 45 + 100 / 111132.0, 0, out double north, out double east) &&
            Math.Abs(north - 100) < 1 && Math.Abs(east) < 1e-6, "100 m north read " + north + " N " + east + " E");
        Check(!PlannedGoToLaw.TryGoal(double.NaN, 0, 45, 0, out _, out _) && !PlannedGoToLaw.TryGoal(45, 0, 89, 0,
            out _, out _) && !PlannedGoToLaw.TryGoal(45, 0, 45, 181, out _, out _), "An invalid position gave a goal");

        Check(PlannedGoToLaw.Refusal(50, 0, new List<double[]>()) == null, "A clear 50 m goal was refused");
        Check(PlannedGoToLaw.Refusal(double.NaN, 0, null) == "the goal position is not valid.", "NaN goal accepted");
        Check(PlannedGoToLaw.Refusal(0, 300.5, null) == "the goal is 301 m away; fly to here reaches 300 m at most.",
            "A goal past 300 m: " + PlannedGoToLaw.Refusal(0, 300.5, null));
        Check(PlannedGoToLaw.Refusal(0, 299.5, null) == null, "A goal inside 300 m was refused");
        Check(PlannedGoToLaw.Refusal(1, 1, null) == "the aircraft is already within 2 m of the goal.",
            "A goal at the aircraft: " + PlannedGoToLaw.Refusal(1, 1, null));
        Check(PlannedGoToLaw.Refusal(30, 0, new List<double[]> { new[] { 30.5, .3 } }) ==
            "the goal is within 1 m of a mapped obstacle.", "A goal inside a mapped obstacle was accepted");
        Check(PlannedGoToLaw.Refusal(30, 0, new List<double[]> { new[] { 31.2, 0.0 }, null, new[] { double.NaN, 0 } })
            == null, "A point 1.2 m from the goal, or a bad point, blocked it");

        var phase = PlannedGoToLaw.Step(50, 0, 0, 40, 5, .5, out north, out east, out double bearing);
        Check(phase == GoToPhase.Fly && Math.Abs(north - 5) < 1e-9 && east == 0 && bearing == 0,
            "50 m ahead: " + phase + " " + north + " N " + east + " E");
        phase = PlannedGoToLaw.Step(0, 4, 90, 40, 5, .5, out north, out east, out bearing);
        Check(phase == GoToPhase.Fly && Math.Abs(east - 2) < 1e-9 && Math.Abs(north) < 1e-9 && bearing == 90,
            "4 m east slows to gain * range: " + phase + " " + north + " N " + east + " E");
        phase = PlannedGoToLaw.Step(-50, 0, 0, 40, 5, .5, out north, out east, out bearing);
        Check(phase == GoToPhase.Yaw && north == 0 && east == 0 && Math.Abs(Math.Abs(bearing) - 180) < 1e-9,
            "A goal behind must yaw first with zero velocity: " + phase + " " + north + " N, bearing " + bearing);
        phase = PlannedGoToLaw.Step(30, 30, 0, 40, 5, .5, out north, out east, out bearing);
        Check(phase == GoToPhase.Yaw, "A goal 45 degrees off a 40-degree half view must yaw first: " + phase);
        phase = PlannedGoToLaw.Step(1.5, 0, 0, 40, 5, .5, out north, out east, out _);
        Check(phase == GoToPhase.Arrived && north == 0 && east == 0, "1.5 m from the goal is arrival: " + phase);
        foreach (var (speed, gain) in new[] { (15.1, .5), (0.0, .5), (5.0, 0.0), (5.0, 2.1), (double.NaN, .5) })
        {
            phase = PlannedGoToLaw.Step(50, 0, 0, 40, speed, gain, out north, out east, out _);
            Check(phase == GoToPhase.Invalid && north == 0 && east == 0, "Speed " + speed + ", gain " + gain +
                " must be invalid: " + phase);
        }
        Check(PlannedGoToLaw.Step(301, 0, 0, 40, 5, .5, out _, out _, out _) == GoToPhase.Invalid,
            "A goal past 300 m must not fly");

        Check(PlannedGoToLaw.Course(0, 3, 10) == 90 && PlannedGoToLaw.Course(.1, .1, 10) == 10,
            "The course follows the planned velocity, or the goal when it is slow");
        Check(Math.Abs(PlannedGoToLaw.AircraftYaw(90, -30) - 60) < 1e-9 &&
            Math.Abs(PlannedGoToLaw.AircraftYaw(170, 30) + 160) < 1e-9, "The aircraft yaw keeps the gimbal offset");
    }

    // Random and special inputs: the law never throws and never gives a non-finite or too fast command.
    private static void PlannedGoToLawRobustness()
    {
        var random = new Random(20261211);
        double[] special = { double.NaN, double.PositiveInfinity, double.NegativeInfinity, 0, 1e-12, 1e300, -1e300 };
        double Value(double range) => random.Next(20) == 0 ? special[random.Next(special.Length)] :
            (random.NextDouble() * 2 - 1) * range;
        bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
        int flown = 0;
        for (int index = 0; index < 20000; index++)
        {
            double goalNorth = Value(new[] { 3, 50, 400 }[random.Next(3)]), goalEast = Value(50);
            double heading = Value(400), halfView = Value(90), speed = Value(16), gain = Value(2.5);
            var near = new List<double[]>();
            for (int point = random.Next(5); point > 0; point--) { near.Add(new[] { Value(60), Value(60) }); }
            string input = "input " + index + ": goal " + goalNorth + ", " + goalEast + "; view " + heading + " +/- " +
                halfView + "; speed " + speed + ", gain " + gain;
            PlannedGoToLaw.Refusal(goalNorth, goalEast, random.Next(10) == 0 ? null : near);
            PlannedGoToLaw.TryGoal(Value(90), Value(200), Value(90), Value(200), out double gn, out double ge);
            Check(Finite(gn) && Finite(ge), "TryGoal gave a non-finite goal");
            var phase = PlannedGoToLaw.Step(goalNorth, goalEast, heading, halfView, speed, gain, out double north,
                out double east, out double bearing);
            Check(Finite(north) && Finite(east) && Finite(bearing), "Non-finite step for " + input);
            double command = Math.Sqrt(north * north + east * east);
            Check(phase == GoToPhase.Fly ? command <= speed + 1e-9 : command == 0, phase + " commanded " + command +
                " m/s for " + input);
            if (phase == GoToPhase.Fly) { flown++; }
            double course = PlannedGoToLaw.Course(Value(6), Value(6), bearing);
            Check(Finite(course) && Finite(PlannedGoToLaw.AircraftYaw(course, random.NextDouble() * 360 - 180)),
                "Non-finite course for " + input);
        }
        Check(flown > 200, "Only " + flown + " random inputs flew; the case does not reach the Fly branch");
    }
}
