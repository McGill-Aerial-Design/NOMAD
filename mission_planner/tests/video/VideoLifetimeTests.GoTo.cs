// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.Linq;
using NOMAD.MissionPlanner;
using Setpoint = MAVLink.mavlink_set_position_target_local_ned_t;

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

    private static (double Latitude, double Longitude) GoToGoal(double north, double east) =>
        (45 + north / (6378137 * Math.PI / 180), east / (6378137 * Math.PI / 180 * Math.Cos(Math.PI / 4)));

    // A go-to started on the peer aircraft 50 m above HOME at 45 N, the camera looking north. scene: points of three
    // scans (north, east, down metres from the camera) in the obstacle memory; null leaves the memory without a frame.
    private static PlannedGoToController StartedGoTo(TrackingPeer peer, object epoch, ConcurrentQueue<Setpoint> setpoints,
        double goalNorth, double goalEast, List<double[]> scene, out TargetFollowController follow)
    {
        foreach (var (name, value) in new[] { ("PRX1_TYPE", 2.0), ("AVOID_ENABLE", 2.0), ("GUID_TIMEOUT", .5) })
        { peer.Connection.MAV.param[name] = new MAVLink.MAVLinkParam(name, value, MAVLink.MAV_PARAM_TYPE.REAL32, null); }
        peer.Observer = (packet, ticks) =>
        {
            if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.SET_POSITION_TARGET_LOCAL_NED)
            { setpoints.Enqueue(packet.ToStructure<Setpoint>()); }
        };
        var map = new ObstacleMemory();
        double now = Stopwatch.GetTimestamp() / (double)Stopwatch.Frequency;
        for (int scan = 0; scene != null && scan < 3; scan++)
        { map.Integrate(FollowCamera(epoch, Stopwatch.GetTimestamp()), PointScan(scene), now - 1 + scan * .3); }
        follow = new TargetFollowController(peer.Config) { Map = map };
        var goTo = new PlannedGoToController(peer.Config, follow);
        peer.ReadyToFly();
        follow.ObstacleTicks = Stopwatch.GetTimestamp();
        var goal = GoToGoal(goalNorth, goalEast);
        string refusal = goTo.Start(goal.Latitude, goal.Longitude, FollowCamera(epoch, Stopwatch.GetTimestamp()), false,
            true, .1);
        Check(refusal == null && goTo.Active, "Fly to here did not start: " + refusal);
        return goTo;
    }

    // One go-to update with a fresh position, scan and camera frame (heading north, no gimbal yaw offset).
    private static void GoToStep(TrackingPeer peer, PlannedGoToController goTo, TargetFollowController follow,
        object epoch, VideoInputProfile lens = null, double north = 0)
    {
        peer.MotionPosition(45 + north / (6378137 * Math.PI / 180), 0, 150, 100); peer.Receive(120);
        follow.ObstacleTicks = Stopwatch.GetTimestamp();
        var camera = new GroundCameraEstimate(epoch, 45 + north / (6378137 * Math.PI / 180), 0, 150, 100, -45, 0, 0,
            Stopwatch.GetTimestamp(), "test", 0, 45, 0);
        goTo.Update(camera, 0, 0, lens ?? FollowLens);
    }

    private static string Show(IEnumerable<Setpoint> setpoints) => string.Join("; ", setpoints.Select(value =>
        value.vx.ToString("0.00") + " N " + value.vy.ToString("0.00") + " E yaw " + (value.type_mask & 1024) +
        " " + (value.yaw * 180 / Math.PI).ToString("0.0")));

    // Start, yaw first, motion, a pole on the line, arrival hold, and the one-command rule with fly follow.
    private static void PlannedGoToFlight()
    {
        using (var peer = new TrackingPeer())
        {
            var setpoints = new ConcurrentQueue<Setpoint>();
            var epoch = new object();
            peer.Attitude(0); peer.Receive(50);
            var goTo = StartedGoTo(peer, epoch, setpoints, -50, 0, new List<double[]>(), out var follow);
            GoToStep(peer, goTo, follow, epoch);
            peer.Until(() => setpoints.Count > 0, "a setpoint after the go-to update");
            var first = setpoints.First();
            double turn = Math.Abs(GeoMath.Wrap(first.yaw * 180 / Math.PI));
            Check(first.vx == 0 && first.vy == 0 && (first.type_mask & 1024) == 0 && turn > 0 && turn <= 15 + 1e-3 &&
                goTo.Status.StartsWith("GO TO: yawing to course, 180° to turn, 50 m", StringComparison.Ordinal),
                "A goal behind must yaw in place at the limited rate first: " + Show(setpoints) + "; " + goTo.Status);
            goTo.Stop("GO TO stopped: test");

            var straight = new ConcurrentQueue<Setpoint>();
            goTo = StartedGoTo(peer, epoch, straight, 50, 0, new List<double[]>(), out follow);
            GoToStep(peer, goTo, follow, epoch);
            peer.Until(() => straight.Count > 0, "a moving setpoint");
            var go = straight.Last();
            Check(go.vx > 1 && Math.Abs(go.vy) < .05 && goTo.Status == "GO TO: 50 m" && goTo.Route.EastNorth.Count == 2,
                "A clear goal 50 m ahead must fly north: " + Show(straight) + "; " + goTo.Status);
            goTo.Stop("GO TO stopped: test");

            var steered = new ConcurrentQueue<Setpoint>();
            goTo = StartedGoTo(peer, epoch, steered, 40, 0, PoleScene(), out follow);
            Check(follow.Map.Obstacles(Stopwatch.GetTimestamp() / (double)Stopwatch.Frequency).Any(),
                "The pole did not reach the obstacle memory");
            GoToStep(peer, goTo, follow, epoch);
            peer.Until(() => steered.Count > 0, "a setpoint with the pole mapped");
            var around = steered.Last();
            Check(Math.Abs(around.vy) > .1 || Math.Abs(around.vx - go.vx) > .1, "A pole on the line must change the " +
                "command: " + Show(steered) + " against " + Show(new[] { go }) + "; " + goTo.Status);

            // A wall over the whole view: the go-to holds, and the status says why and what to do.
            goTo.Stop("GO TO stopped: test");
            var wall = Enumerable.Range(-30, 61).Select(step => new[] { 10.2, step * .5 + .2, 0 }).ToList();
            var held = new ConcurrentQueue<Setpoint>();
            goTo = StartedGoTo(peer, epoch, held, 40, 0, wall, out follow);
            GoToStep(peer, goTo, follow, epoch);
            peer.Until(() => held.Count > 0, "a setpoint in front of the wall");
            Check(held.Last().vx == 0 && held.Last().vy == 0 && goTo.Status ==
                "GO TO HOLDING: no path inside the camera view, 40 m. Stop and fly around by hand",
                "A wall must hold the go-to: " + Show(held) + "; " + goTo.Status);
            goTo.Stop("GO TO stopped: test");

            // The aircraft reaches the goal: one zero hold, and the go-to ends and says so.
            goTo = StartedGoTo(peer, epoch, steered, 40, 0, PoleScene(), out follow);
            GoToStep(peer, goTo, follow, epoch, north: 39);
            peer.Until(() => steered.Last().vx == 0 && steered.Last().vy == 0, "the arrival hold");
            peer.Until(() => !FlightCommand.Commanding, "the hold on the link");
            Check(!goTo.Active && goTo.Status == "GO TO: arrived within 2 m, holding; " +
                "zero-velocity setpoint written to the link.",
                "Arrival must end with a hold: " + goTo.Status);

            var followSetpoints = new ConcurrentQueue<Setpoint>();
            var running = StartedFollow(peer, epoch, followSetpoints);
            string refusal = new PlannedGoToController(peer.Config, running).Start(45.001, 0,
                FollowCamera(epoch, Stopwatch.GetTimestamp()), false, true, .1);
            Check(refusal == "Stop fly follow first: one NOMAD flight command runs at a time.",
                "A go-to during fly follow must be refused: " + refusal);
            running.Stop("test end");
        }
    }

    // The aircraft reports 50 m up at (0, 0) and 5 m/s north, as commanded for 1.2 s. The pose of the frame is older:
    // 2.5 m south, or 2 m higher before a descent. In the last pass the report is 0.3 s old: the aircraft is 1.5 m
    // north of it and the frame 1 m south. A pole stands 12 m north, its top 2 m below the aircraft. The command leads
    // to 10.5 m north. The stop rule refuses 5 m/s from the true place, but not 14.5 m from the pole or without it.
    private static void PlansFromThePositionReport()
    {
        using (var peer = new TrackingPeer())
        {
            var pole = new List<double[]> { new[] { 12.0, 0, 2 } };
            var faults = new List<string>();
            foreach (var (south, higher, age) in new[] { (2.5, 0.0, 0.0), (0.0, 2.0, 0.0), (1.0, 0.0, .3) })
            {
                var epoch = new object();
                GroundCameraEstimate Frame() => new GroundCameraEstimate(epoch, GoToGoal(-south, 0).Latitude, 0,
                    150 + higher, 100, -45, 0, 0, Stopwatch.GetTimestamp() - Stopwatch.Frequency / 2, "test", 0, 45, 0);
                // The setpoints of the flight before now.
                void Flown(TargetFollowController output)
                {
                    long now = Stopwatch.GetTimestamp();
                    SetField(output, "_sent", new List<(long Ticks, double North, double East)>(Enumerable.Range(0, 13)
                        .Select(step => (now - (12 - step) * Stopwatch.Frequency / 10, 5.0, 0.0))));
                }

                void CheckPlan(string command, FollowRoute route, ConcurrentQueue<Setpoint> setpoints, string status)
                {
                    string what = command + " with a frame " + south + " m south and " + higher +
                        " m higher and a report " + age + " s old: ";
                    peer.Until(() => setpoints.Count > 0, what + "a setpoint");
                    if (setpoints.Last().vx > 4.9)
                    { faults.Add(what + "no stop clear of the pole after " + Show(setpoints) + "; " + status); }
                    double from = route.EastNorth.First()[1], to = route.EastNorth.Last()[1];
                    if (from < 5 * age - .05 || from > 5 * age + 2 || Math.Abs(to - 10.5) > .3)
                    { faults.Add(what + "a path from " + from.ToString("0.0") + " to " + to.ToString("0.0") + " m north"); }
                }

                var sent = new ConcurrentQueue<Setpoint>();
                var goTo = StartedGoTo(peer, epoch, sent, 10.5, 0, pole, out var output);
                output.Gain = 1;  // 5 m/s until 5 m before the goal.
                peer.MotionPosition(45, 0, 150, 100, northSpeed: 5); peer.Receive(20 + (int)(age * 1000));
                output.ObstacleTicks = Stopwatch.GetTimestamp();
                Flown(output);
                goTo.Update(Frame(), .5, 0, FollowLens);
                CheckPlan("Fly to here", goTo.Route, sent, goTo.Status);
                goTo.Stop("GO TO stopped: test");
                peer.Until(() => !FlightCommand.Commanding, "the hold on the link");

                foreach (var (goal, blocked) in new[] { (14.0, false), (12.5, true) })
                {
                    peer.MotionPosition(45, 0, 150, 100); peer.Receive(50);
                    output.ObstacleTicks = Stopwatch.GetTimestamp();
                    string refusal = goTo.Start(GoToGoal(goal, 0).Latitude, 0, Frame(), false, true, .1);
                    if (refusal != (blocked ? "Fly to here refused: the goal is within 1 m of a mapped obstacle." : null))
                    { faults.Add("The pole is " + Math.Abs(goal - 12) + " m from the goal: " + (refusal ?? "started")); }
                    goTo.Stop("GO TO stopped: test");
                    peer.Until(() => !FlightCommand.Commanding, "the hold on the link");
                }

                // The target is 40.5 m north of the report, so the standoff point is 10.5 m north. In pass 2 the
                // ray reaches the ground 60 m north, and the depth range from the frame places the target.
                foreach (bool byDepth in new[] { false, true })
                {
                    sent = new ConcurrentQueue<Setpoint>();
                    var follow = StartedFollow(peer, epoch, sent);
                    double now = Stopwatch.GetTimestamp() / (double)Stopwatch.Frequency;
                    for (int scan = 0; scan < 3; scan++)
                    { follow.Map.Integrate(FollowCamera(epoch, 1), PointScan(pole), now - 1 + scan * .3); }
                    follow.Gain = 1;
                    peer.MotionPosition(45, 0, 150, 100, northSpeed: 5); peer.Receive(20 + (int)(age * 1000));
                    follow.ObstacleTicks = Stopwatch.GetTimestamp();
                    var frame = Frame();
                    Flown(follow);
                    follow.Update(true, .5, FollowLens, new Size(640, 480), ContactNorth(frame, byDepth ? 60 : 40.5),
                        frame, byDepth ? (40.5 + south, frame) : ((double, GroundCameraEstimate)?)null);
                    CheckPlan(byDepth ? "Fly follow by depth range" : "Fly follow", follow.Route, sent, follow.Status);
                    follow.Stop("test end");
                    peer.Until(() => !FlightCommand.Commanding, "the hold on the link");
                }
            }
            Check(faults.Count == 0, "A plan must start where the aircraft is, and its path lead to 10.5 m north:" +
                string.Concat(faults.Select(fault => Environment.NewLine + "  " + fault)));
        }
    }

    // Stop, a pilot mode change, a fault and a missing map frame each end or hold the go-to truthfully.
    private static void PlannedGoToEnds()
    {
        using (var peer = new TrackingPeer())
        {
            var epoch = new object();
            var setpoints = new ConcurrentQueue<Setpoint>();
            var goTo = StartedGoTo(peer, epoch, setpoints, 50, 0, new List<double[]>(), out var follow);
            GoToStep(peer, goTo, follow, epoch);
            peer.Until(() => setpoints.Count > 0, "a setpoint before Stop");
            Check(goTo.Stop("GO TO stopped: operator stop") && !goTo.Active, "Stop queued no hold: " + goTo.Status);
            peer.Until(() => !FlightCommand.Commanding, "the hold on the link");
            Check(goTo.Status == "GO TO stopped: operator stop; zero-velocity setpoint written to the link.",
                "Stop: " + goTo.Status);
            peer.Until(() => setpoints.Last().vx == 0 && setpoints.Last().vy == 0, "the Stop hold");

            // Without frames there are no updates, so the last setpoint must be a hold.
            foreach (bool failed in new[] { true, false })
            {
                setpoints = new ConcurrentQueue<Setpoint>();
                goTo = StartedGoTo(peer, epoch, setpoints, 50, 0, new List<double[]>(), out follow);
                GoToStep(peer, goTo, follow, epoch);
                peer.Until(() => setpoints.Count > 0, "a setpoint before the video ends");
                var pipeline = new FakeVideoPipeline();
                using (var player = new EmbeddedVideoPlayer(new VideoInputProfile { Name = "End", Url = OwnAddress() }, true,
                    System.Threading.CancellationToken.None, () => pipeline, peer.Config,
                    createTracker: (token, mode) => new FakeVisualTracker()))
                {
                    player.StartStream(); Wait(pipeline.ReadEntered, "the source of the go-to");
                    SetField(player, "_goTo", goTo);
                    if (failed)
                    {
                        typeof(EmbeddedVideoPlayer).GetMethod("Guarded", Private).Invoke(player,
                            new object[] { new Action(() => throw new InvalidOperationException("Injected view fault")) });
                    }
                    else { pipeline.Frames.CompleteAdding(); WaitUi(() => { Tick(player); return !goTo.Active; }, "the video end"); }
                    string reason = failed ? "the video view failed (InvalidOperationException; see the log)" : "the video ended";
                    peer.Until(() => !FlightCommand.Commanding, "the hold on the link");
                    Check(!goTo.Active && goTo.Status == "GO TO stopped: " + reason +
                        "; zero-velocity setpoint written to the link.",
                        "The go-to did not stop because " + reason + ": " + goTo.Status);
                    peer.Until(() => setpoints.Last().vx == 0 && setpoints.Last().vy == 0, "the hold because " + reason);
                }
            }

            setpoints = new ConcurrentQueue<Setpoint>();
            goTo = StartedGoTo(peer, epoch, setpoints, 50, 0, new List<double[]>(), out follow);
            peer.Heartbeat(5); peer.Receive(100);
            GoToStep(peer, goTo, follow, epoch);
            peer.Pump(150);
            Check(!goTo.Active && setpoints.Count == 0 &&
                goTo.Status == "GO TO stopped: the mode is LOITER, not GUIDED. No command sent.",
                "A pilot mode change must end the go-to without a command: " + goTo.Status + "; " + Show(setpoints));
            Check(!goTo.Stop("GO TO stopped: operator stop") && goTo.Status.EndsWith(" No command sent.",
                StringComparison.Ordinal), "Stop after a mode change must not claim a hold: " + goTo.Status);
            peer.Heartbeat(4); peer.Receive(100);

            setpoints = new ConcurrentQueue<Setpoint>();
            goTo = StartedGoTo(peer, epoch, setpoints, 50, 0, new List<double[]>(), out follow);
            peer.MotionPosition(45, 0, 150, 100); peer.Receive(100);
            follow.ObstacleTicks = Stopwatch.GetTimestamp();
            goTo.Update(FollowCamera(epoch, Stopwatch.GetTimestamp()), 0, 0, null);
            peer.Until(() => setpoints.Count > 0 && !FlightCommand.Commanding, "the fault hold");
            Check(!goTo.Active && setpoints.All(value => value.vx == 0 && value.vy == 0) && goTo.Status ==
                "GO TO stopped: fault in the go-to update (NullReferenceException; see the log); " +
                "zero-velocity setpoint written to the link.",
                "A fault must stop only the go-to with one hold: " + goTo.Status);
            peer.ReadyToFly();
            Check(!follow.Active && follow.Start() == null, "After a go-to fault fly follow must still start");
            follow.Stop("test end");

            setpoints = new ConcurrentQueue<Setpoint>();
            goTo = StartedGoTo(peer, epoch, setpoints, 50, 0, null, out follow);
            GoToStep(peer, goTo, follow, epoch);
            peer.Until(() => setpoints.Count > 0, "a setpoint without a map frame");
            GoToStep(peer, goTo, follow, epoch);
            Check(goTo.Active && setpoints.All(value => value.vx == 0 && value.vy == 0) && goTo.Status ==
                "GO TO HOLDING: the obstacle memory has no scan for this HOME and link yet; " +
                "zero-velocity setpoint written to the link",
                "Without a map frame the go-to must hold: " + goTo.Status + "; " + Show(setpoints));
            goTo.Stop("GO TO stopped: test");
        }
    }

    // A fault that knows whether its text was made, and whether the hold was on the wire before that, or in 2 s.
    private sealed class SlowTextFault : Exception
    {
        private readonly Func<bool> _holdSent;
        internal bool? HoldFirst;
        internal SlowTextFault(Func<bool> holdSent) { _holdSent = holdSent; }

        public override string ToString()
        {
            HoldFirst = HoldFirst ?? System.Threading.SpinWait.SpinUntil(_holdSent, 2000);
            return "Injected fault with a slow text";
        }
    }

    // A fault that leaves the result pass of the video view, while the log file is blocked: the hold is on the wire
    // before the log thread makes the text of the fault. A stop that throws skips no other hold and hides no fault.
    private static void ViewFaultHolds()
    {
        using (var peer = new TrackingPeer())
        {
            var epoch = new object();
            var guarded = typeof(EmbeddedVideoPlayer).GetMethod("Guarded", Private);
            EmbeddedVideoPlayer Player(TargetFollowController follow, PlannedGoToController goTo)
            {
                var pipeline = new FakeVideoPipeline();
                var player = new EmbeddedVideoPlayer(new VideoInputProfile { Name = "Fault", Url = OwnAddress() }, true,
                    System.Threading.CancellationToken.None, () => pipeline, peer.Config,
                    createTracker: (token, mode) => new FakeVisualTracker());
                player.StartStream(); Wait(pipeline.ReadEntered, "the source of the view fault");
                SetField(player, "_flightFollow", follow); SetField(player, "_goTo", goTo);
                return player;
            }

            foreach (bool goingTo in new[] { true, false })
            {
                var setpoints = new ConcurrentQueue<Setpoint>();
                TargetFollowController follow;
                PlannedGoToController goTo;
                if (goingTo)
                {
                    goTo = StartedGoTo(peer, epoch, setpoints, 50, 0, new List<double[]>(), out follow);
                    GoToStep(peer, goTo, follow, epoch);
                    peer.Until(() => setpoints.Count > 0 && setpoints.Last().vx > 1, "a moving setpoint before the fault");
                }
                else
                {
                    follow = StartedFollow(peer, epoch, setpoints);
                    goTo = new PlannedGoToController(peer.Config, follow);
                }
                using (var player = Player(follow, goTo))
                {
                    var fault = new SlowTextFault(() => setpoints.Count > 0 && setpoints.Last().vx == 0 &&
                        setpoints.Last().vy == 0);
                    var session = GetField<VideoSession>(player, "_session");
                    SetField(session, "_pendingDepth", new VideoDepthSample(new float[1], null,
                        new System.Drawing.Size(64, 48), session.Generation, Stopwatch.GetTimestamp(),
                        new VideoMotionSnapshot(epoch, null, seconds => throw fault)));
                    var pass = Delegate.CreateDelegate(typeof(Action), player,
                        typeof(EmbeddedVideoPlayer).GetMethod("ApplyResults", Private));
                    string command = goingTo ? "fly to here" : "fly follow";
                    using (var blocked = new BlockedLog())
                    {
                        guarded.Invoke(player, new object[] { pass });
                        peer.Until(() => setpoints.Count > 0 && setpoints.Last().vx == 0 && setpoints.Last().vy == 0,
                            () => "the hold of " + command + " while the log file is blocked: " + Show(setpoints));
                        blocked.Holds();
                        Check(!fault.HoldFirst.HasValue, "The UI thread made the text of the fault during " + command);
                    }
                    Check(Log.Flush(5000), "The fault of " + command + " was not logged");
                    // Only the log makes the text, so a value here means that the fault left the result pass.
                    Check(fault.HoldFirst.HasValue, "The result pass did not fault during " + command + ": session " +
                        session.State + ", thrown at " + fault.StackTrace);
                    Check(fault.HoldFirst == true && !goTo.Active && !follow.Active, "The hold of " + command +
                        " waited for the text of the fault: " + goTo.Status + "; " + follow.Status + "; " + Show(setpoints));
                }
            }

            var holds = new ConcurrentQueue<Setpoint>();
            var running = StartedFollow(peer, epoch, holds);
            // The end of its command throws, so Stop throws.
            var broken = new PlannedGoToController(peer.Config, null);
            void Arm() => SetField(broken, "_command", new FlightCommand(
                OutputController.CaptureTarget(peer.Config), "fly to here", "GO TO stopped: ", .5, null, null,
                () => throw new NullReferenceException("Injected end fault")));
            string log = Path.Combine(Path.GetTempPath(), "NOMAD-view-fault-" + Guid.NewGuid().ToString("N") + ".log");
            var logPath = typeof(Log).GetField("_logPath", System.Reflection.BindingFlags.Static |
                System.Reflection.BindingFlags.NonPublic);
            Check(Log.Flush(5000), "The log did not finish before the failed stop");
            object previous = logPath.GetValue(null);
            logPath.SetValue(null, log);
            try
            {
                using (var player = Player(running, broken))
                {
                    Arm();
                    guarded.Invoke(player,
                        new object[] { new Action(() => throw new InvalidOperationException("Injected view fault")) });
                    peer.Until(() => holds.Count > 0, "the fly follow hold after a failed go-to stop: " + running.Status);
                    Check(!running.Active && holds.All(value => value.vx == 0 && value.vy == 0) &&
                        !GetField<VideoSession>(player, "_session").IsActive && GetField<System.Windows.Controls.TextBlock>(
                        player, "_lblStatus").Text == "Video unavailable; restart video",
                        "A failed go-to stop skipped a later step: " + running.Status + "; " + Show(holds));
                }
                Arm();
                bool thrown = false;
                try { broken.Update(null, 0, 0, FollowLens); }
                catch (NullReferenceException) { thrown = true; }
                Check(Log.Flush(5000), "The faults were not logged");
                string text = File.ReadAllText(log);
                Check(text.Contains("callback failure: System.InvalidOperationException: Injected view fault") &&
                    text.Contains("Video view cleanup failed: System.NullReferenceException"),
                    "A fault is not in the log: " + text);
                Check(thrown && text.Contains("Fly to here stopped after a fault in its update: " +
                    "System.NullReferenceException"), "A failed stop hid the first go-to fault: " + text);
            }
            finally { logPath.SetValue(null, previous); File.Delete(log); }
        }
    }

    // The fly to here preflight: shared items once, go-to items marked; tracking refuses. AVOID_MARGIN is not an item:
    // ArduPilot gets no NOMAD points during the go-to; only the avoidance division warns.
    private static void PlannedGoToPreflight()
    {
        var input = ReadyPreflight();
        input.GoTo = true; input.Tracking = false; input.Calibrated = null;
        input.ScanFresh = true; input.AvoidMargin = 5;
        var items = FollowPreflight.Check(input);
        Check(items.All(item => item.State == PreflightState.Pass || item.Fix == FollowPreflight.Division) &&
            FollowPreflight.Refusal(items) == null && items.All(item => !item.Name.StartsWith("AVOID_MARGIN")) &&
            items.Count(item => item.Name.EndsWith(FollowPreflight.GoToMark, StringComparison.Ordinal)) == 2 &&
            items.Select(item => item.Name).Distinct().Count() == items.Count && !items.Any(item =>
            item.Name == "Gimbal tracking" || item.Name == "Camera calibration"), "A ready go-to must pass: " +
            string.Join("; ", items.Select(item => item.Name + " " + item.State)));
        input.Tracking = true;
        Check(FollowPreflight.Refusal(FollowPreflight.Check(input)) ==
            "Stop gimbal tracking first: fly to here turns the aircraft so the camera faces the course.",
            "Active tracking must refuse the go-to");
        input.Tracking = false; input.ScanFresh = false; input.ScanGap = "no ground in view";
        Check(FollowPreflight.Refusal(FollowPreflight.Check(input)).StartsWith(
            "Fly to here needs a fresh obstacle scan (no ground in view).", StringComparison.Ordinal),
            "A stale obstacle scan must refuse the go-to");
        input.ScanFresh = true;
        Check(FollowPreflight.Check(input).Single(item => item.State == PreflightState.Warn).Fix ==
            FollowPreflight.Division, "The go-to must warn with the avoidance division only");
        var controls = new VideoToolbarView();
        Check(EmbeddedVideoPlayer.ShowPreflight(controls, FollowPreflight.Check(input)) == "Ready" &&
            controls.PreflightMark.Text == "✓", "A warning alone must not block the card");
    }

    // The map menu reaches the live player with controls; its refusal is the first go-to preflight fix, a refused
    // start leaves the button on Fly follow, and the badge drops the hold note. A closed player is no longer reached.
    private static void PlannedGoToInPlayer()
    {
        var pipeline = new FakeVideoPipeline();
        EmbeddedVideoPlayer reached;
        using (var form = new System.Windows.Forms.Form { ShowInTaskbar = false,
            StartPosition = System.Windows.Forms.FormStartPosition.Manual, Location = new System.Drawing.Point(-2000, -2000),
            ClientSize = new System.Drawing.Size(900, 600) })
        using (var player = new EmbeddedVideoPlayer(new VideoInputProfile { Name = "GoTo", Url = "udp://@:5600" },
            true, System.Threading.CancellationToken.None, () => pipeline, new NOMADConfig(),
            createTracker: (token, mode) => new FakeVisualTracker()))
        {
            form.Controls.Add(WpfUi.Host(player)); form.Show(); System.Windows.Forms.Application.DoEvents();
            reached = EmbeddedVideoPlayer.GoToHost;
            Check(reached == player, "The map menu does not reach the player with controls");
            using (var second = new EmbeddedVideoPlayer(new VideoInputProfile { Name = "Second", Url = "udp://@:5601" },
                true, System.Threading.CancellationToken.None, () => new FakeVideoPipeline(), new NOMADConfig(),
                createTracker: (token, mode) => new FakeVisualTracker()))
            { Check(EmbeddedVideoPlayer.GoToHost == second, "A second Video page is not reached"); }
            using (new EmbeddedVideoPlayer(new VideoInputProfile { Name = "Simulation", Url = "udp://@:5602" },
                true, System.Threading.CancellationToken.None, () => new FakeVideoPipeline(), createTracker: (token, mode) => new FakeVisualTracker()))
            { Check(EmbeddedVideoPlayer.GoToHost == player, "A preview without an aircraft took the joystick actions"); }
            Check(EmbeddedVideoPlayer.GoToHost == player, "Closing a second Video page disconnected the first one");
            WaitUi(() => EmbeddedVideoPlayer.FlightReady.IsCompleted, "the flight display");
            string refusal = player.GoToRefusal();
            Check(refusal == "Fly to here needs Depth on: NOMAD's planner avoids only the obstacles that Depth mapped.",
                "The go-to refusal is not the first failing item: " + refusal);
            Check(player.StartGoTo(45.001, 0) != null && player.GoToSummary(45.001, 0) == null,
                "A blocked go-to started or showed a summary without an aircraft");
            Tick(player);
            Check(player.VideoControls.FlyFollowCaption.Text == "Fly follow", "A refused go-to changed the button: " +
                player.VideoControls.FlyFollowCaption.Text);
            Check(player.GoToWarnings().StartsWith(FollowPreflight.Division, StringComparison.Ordinal),
                "The confirmation does not state the avoidance division: " + player.GoToWarnings());
        }
        Check(EmbeddedVideoPlayer.GoToHost == null && reached.GoToRefusal() == "open the NOMAD Video page first.",
            "A closed player is still reached by the map menu");
        Check(EmbeddedVideoPlayer.GoToBadge("GO TO HOLDING: no fresh obstacle scan (x); " +
            "zero-velocity setpoint written to the link") ==
            "GO TO HOLDING: no fresh obstacle scan (x)", "The badge keeps the hold note");
    }
}
