// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Reflection;
using System.Threading;
using NOMAD.MissionPlanner;
using Setpoint = MAVLink.mavlink_set_position_target_local_ned_t;

internal static partial class VideoLifetimeTests
{
    // The peer answers TIMESYNC with its boot clock. A command needs that answer to its own request: without it, the
    // delay of the link is not known. The age is never less than the true one, also when one way is slower.
    private static void PositionAgeHasTheLinkDelay()
    {
        using (var peer = new TrackingPeer())
        {
            foreach (var (name, value) in new[] { ("PRX1_TYPE", 2.0), ("AVOID_ENABLE", 2.0), ("GUID_TIMEOUT", .5) })
            {
                peer.Connection.MAV.param[name] = new MAVLink.MAVLinkParam(name, value,
                    MAVLink.MAV_PARAM_TYPE.REAL32, null);
            }
            int asked = 0;
            peer.Observer = (packet, ticks) =>
            { if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.TIMESYNC) { Interlocked.Increment(ref asked); } };
            var target = OutputController.CaptureTarget(peer.Config);
            var follow = new TargetFollowController(peer.Config) { Map = new ObstacleMemory() };
            void Refuses(string expected, string why)
            {
                string refusal = follow.Start();
                Check(refusal?.Contains(expected) == true && !follow.Active, why + ": " + (refusal ?? "started"));
            }

            const string NoClock = "NOMAD cannot measure the delay of this link (no answer to TIMESYNC)";
            peer.AnswerClock = false;
            peer.Until(() => { AutopilotClock.Ask(target); return Volatile.Read(ref asked) > 0; }, "the request");
            peer.MotionPosition(45, 0, 150, 100); peer.Receive(50);
            Refuses(NoClock, "Fly follow must not start without the clock of the aircraft");
            peer.Clock(peer.BootMs * 1000000L, 12345); peer.Receive(50);
            peer.MotionPosition(45, 0, 150, 100); peer.Receive(50);
            Refuses(NoClock, "The answer to the request of another station must not count");

            peer.AnswerClock = peer.OtherStation = true;
            foreach (var (up, down) in new[] { (0, 0), (300, 50), (50, 300) })
            {
                ForgetClock();  // No answer of the pass before.
                peer.ClockUpMs = up; peer.ClockDownMs = down;
                peer.Until(() =>
                {
                    AutopilotClock.Ask(target);
                    return AutopilotClock.TryAge(target, peer.BootMs, out _);
                }, "the answer to TIMESYNC");
                uint made = peer.BootMs;
                peer.Pump(200);
                uint least = peer.BootMs - made;
                Check(AutopilotClock.TryAge(target, made, out double age), "The answer is gone");
                uint most = peer.BootMs - made;
                Check(age * 1000 >= least - 2 && age * 1000 <= most + up + 150, "With " + up + " ms up and " + down +
                    " ms down, a report " + least + " ms old reads " + (age * 1000).ToString("0") + " ms");
            }

            // A good answer, and then the way up becomes slower. The next answers show it.
            peer.ClockUpMs = peer.ClockDownMs = 0; ForgetClock();
            peer.ReadClock();
            peer.ClockUpMs = 400;
            peer.Until(() =>
            {
                AutopilotClock.Ask(target);
                return AutopilotClock.TryAge(target, peer.BootMs, out double age) && age > .35;
            }, "the slower way to the aircraft in the age");
            peer.ClockUpMs = 0;
            peer.Until(() =>
            {
                AutopilotClock.Ask(target);
                return AutopilotClock.TryAge(target, peer.BootMs, out double age) && age < .2;
            }, "the end of the slower way in the age");
            // One slow answer and then no other one, after a good answer and as the only one: the age stays too large, and
            // its error must tell this.
            foreach (bool good in new[] { true, false })
            {
                ForgetClock(); peer.AnswerClock = true; peer.ClockUpMs = 0;
                if (good)
                {
                    peer.Until(() =>
                    {
                        AutopilotClock.Ask(target);
                        return AutopilotClock.TryAge(target, peer.BootMs, out double age) && age < .05;
                    }, "a fast answer");
                }
                peer.ClockUpMs = 400;
                int requests = Volatile.Read(ref asked);
                peer.Until(() =>
                {
                    // One request: a second slow answer would hide that the first one was the only one.
                    if (Volatile.Read(ref asked) == requests) { AutopilotClock.Ask(target); }
                    return AutopilotClock.TryAge(target, peer.BootMs, out double age) && age > .35;
                }, "one slow answer");
                peer.AnswerClock = false; peer.Pump(2700);
                Check(AutopilotClock.TryAge(target, peer.BootMs, out double large, out double error), "The slow answer is gone");
                Check(large > .35 && large - error < .1, "A new report reads " + large.ToString("0.00") + " s old with an error of " +
                    error.ToString("0.00") + " s, with a good answer before = " + good);
            }
            peer.AnswerClock = true; peer.ClockUpMs = 0; ForgetClock(); peer.ReadClock();
            peer.OtherStation = false;
            // A late task with the aircraft of before must not take the clock of the selected one.
            var stale = new OutputController.NativeTarget { Connection = target.Connection, Stream = target.Stream,
                System = 202, Component = target.Component, Generation = target.Generation - 1, Profile = target.Profile };
            AutopilotClock.Ask(stale);
            Check(!AutopilotClock.TryAge(stale, peer.BootMs, out _) && AutopilotClock.TryAge(target, peer.BootMs, out _),
                "An old target took the clock of the selected aircraft");
            // Mission Planner uses the same answers: the offset of the autopilot's clock from the local time of the PC.
            peer.ReadyToFly();
            double offset = peer.Connection.MAV.time_offset_ns / 1e9, expected =
                (DateTime.Now - new DateTime(1970, 1, 1)).TotalSeconds - peer.BootMs / 1000.0;
            Check(Math.Abs(offset - expected) < 1, "Mission Planner's clock offset is " + offset.ToString("0.0") +
                " s, not " + expected.ToString("0.0") + " s");
            peer.MotionPosition(45, 0, 150, 100); peer.Receive(850);
            Refuses(" s old, and the limit is 0.65 s. Check the telemetry link",
                "An old position must refuse the start");
            // After a reboot the clock starts again. A new answer replaces the ones from before it, also when it is slower
            // and when its boot time is already later than theirs.
            uint before = peer.BootMs;
            void Restarted(string which) => peer.Until(() =>
            {
                AutopilotClock.Ask(target);
                return AutopilotClock.TryAge(target, peer.BootMs, out double age) && age < .3;
            }, "the clock after " + which);
            peer.Reboot();
            Restarted("the first restart");
            Check(!AutopilotClock.TryAge(target, before, out double strange), "A report from before the restart has the age " +
                strange);
            peer.Until(() => peer.BootMs > 1500, "an autopilot that runs for 1.5 s");
            ForgetClock();
            Restarted("1.5 s");
            peer.Reboot(); peer.ClockUpMs = 30;
            peer.Until(() => peer.BootMs > 3000, "an autopilot that runs longer than the one before");
            Restarted("the second restart");
            peer.ClockUpMs = 0;
            peer.Reboot(); peer.MotionPosition(45, 0, 150, 100); peer.Receive(50);
            Restarted("the third restart");
            peer.ReadyToFly();
            string started = follow.Start();
            Check(started == null, "Fly follow did not start after the reboot: " + started);
            follow.Stop("test end");
            peer.Until(() => !FlightCommand.Commanding, "the hold on the link");

            // Two aircraft on the link, and the selection changes all the time: at most one request each second.
            var other = new OutputController.NativeTarget { Connection = target.Connection, Stream = target.Stream,
                System = 202, Component = target.Component, Generation = target.Generation, Profile = target.Profile };
            Interlocked.Exchange(ref asked, 0);
            var clock = Stopwatch.StartNew();
            for (int change = 0; change < 40; change++)
            {
                AutopilotClock.Ask(change % 2 == 0 ? other : target); peer.Pump(50);
            }
            int largest = (int)(clock.ElapsedMilliseconds / 1000) + 1;
            Check(asked >= 1 && asked <= largest, asked + " requests in " + clock.ElapsedMilliseconds +
                " ms with two aircraft");

            // The link gives no answer for longer than SampleSeconds, as in a long stall: the clock is not known then.
            peer.ReadyToFly();
            peer.AnswerClock = false;
            peer.Pump((int)(AutopilotClock.SampleSeconds * 1000) + 300);
            peer.MotionPosition(45, 0, 150, 100); peer.Receive(50);
            Refuses(NoClock, "An answer from before a long stall must not count");
        }
    }

    private static void ForgetClock() =>
        typeof(AutopilotClock).GetField("_target", BindingFlags.Static | BindingFlags.NonPublic).SetValue(null, null);

    // An aircraft flies north at 15 m/s, and its reports come 0.2 s late. With Depth on, the pose of a frame places the
    // trunk that the camera sees. The map must have it at its place, not 3 m before it. Without the clock of the
    // aircraft there is no pose, so the map gets no trunk.
    private static void LateReportsMapTheTrunkRight()
    {
        const double Speed = 15;
        const int LateMs = 200;
        using (var peer = new TrackingPeer { ClockUpMs = LateMs, ClockDownMs = LateMs, AnswerClock = false })
        using (var history = new VideoMotionHistory(peer.Config))
        {
            // This mount (Gremsy) reports its measured angle, so no time to reach a target counts.
            peer.Connection.MAV.param["MNT1_TYPE"] = new MAVLink.MAVLinkParam("MNT1_TYPE", 6,
                MAVLink.MAV_PARAM_TYPE.INT8, null);
            peer.Until(() => peer.BootMs > 1000, "an autopilot that runs for 1 s");
            peer.StreamAttitude = false;
            // Metres north of HOME, where the aircraft truly is at this boot time.
            double Place(uint bootMs) => Speed * bootMs / 1000;
            // How far north of its true place the map has the trunk; NaN without a trunk.
            double TrunkError(out string gap)
            {
                var map = new ObstacleMemory();
                double trunk = Place(peer.BootMs) + 40;
                gap = null;
                peer.Heartbeat(4);
                for (int scan = 0; scan < 6; scan++)
                {
                    uint made = peer.BootMs - LateMs;
                    peer.Attitude(0, boot: made);
                    peer.MotionMount(1, yawDegrees: 0, pitchDegrees: -10, boot: made);
                    peer.MotionPosition(45 + Place(made) / 6378137 * 180 / Math.PI, 0, 150, 100, boot: made,
                        northSpeed: Speed);
                    peer.Receive(50);
                    double seen = trunk - Place(peer.BootMs);
                    long frame = Stopwatch.GetTimestamp();
                    history.Capture(frame, MotionProfile);
                    var pose = history.Snapshot(frame, 0);
                    gap = pose.CameraGap ?? gap;
                    if (pose.Camera != null)
                    {
                        Check(map.Integrate(pose.Camera, PointScan(new List<double[]> { new[] { seen, .2, 0 } }),
                            frame / (double)Stopwatch.Frequency), "The map refused a scan");
                    }
                }
                var cells = map.Near(0, trunk, 50, 10, 3, Stopwatch.GetTimestamp() / (double)Stopwatch.Frequency);
                return cells.Count == 0 ? double.NaN : cells.Average(cell => cell[0]);
            }

            string text;
            double unknown = TrunkError(out text);
            Check(double.IsNaN(unknown) && text == VideoMotionHistory.NoClock,
                "A trunk on the map without the clock of the aircraft: " + unknown.ToString("0.00") + " m, " + text);
            peer.AnswerClock = true;
            peer.ReadyToFly();
            double error = TrunkError(out text);
            Check(Math.Abs(error) < 1, "The map has the trunk " + error.ToString("0.00") + " m from its place, " + text);
        }
    }

    // The autopilot does not answer the request for 20 Hz gimbal reports. The next command, for example a payload Safe,
    // must go out at once. NOMAD asks 3 times, 2 s apart, while no report comes.
    private static void ReportRateLeavesTheLinkFree()
    {
        using (var peer = new TrackingPeer { AnswerIntervals = false })
        using (var history = new VideoMotionHistory(peer.Config))
        {
            peer.Connection.MAV.param["MNT1_TYPE"] = new MAVLink.MAVLinkParam("MNT1_TYPE", 1,
                MAVLink.MAV_PARAM_TYPE.INT8, null);
            // A player asks for each picture. Here there is one request, so the clock of the aircraft must be known.
            peer.ReadClock(); peer.MotionPosition(45, 0, 200, 100); peer.Receive();
            var clock = Stopwatch.StartNew();
            history.Capture(Stopwatch.GetTimestamp(), MotionProfile);
            peer.Until(() => peer.IntervalRequests.Length == 1, "the request for gimbal reports");
            var sent = OutputController.CaptureTarget(peer.Config).SendAsync(MAVLink.MAV_CMD.DO_SET_SERVO, 9, 1500);
            peer.Until(() => sent.IsCompleted, "the next command");
            Check(!sent.IsFaulted && sent.Result && clock.ElapsedMilliseconds < 1500,
                "The rate request held the link: " + sent.Exception?.GetBaseException().Message + " after " +
                clock.ElapsedMilliseconds + " ms");
            while (clock.ElapsedMilliseconds < 7500)
            {
                history.Capture(Stopwatch.GetTimestamp(), MotionProfile); peer.Pump(100);
                int most = 1 + (int)(clock.ElapsedMilliseconds / 2000);
                Check(peer.IntervalRequests.Length <= most, peer.IntervalRequests.Length + " requests in " +
                    clock.ElapsedMilliseconds + " ms");
            }
            Check(peer.IntervalRequests.Length == 3, "Not 3 requests: " + peer.IntervalRequests.Length);
        }
    }

    // Two views have Depth on. The aircraft sends 2 positions each second, 0.3 s late, and does not take the request
    // for 10. NOMAD asks 3 times for both views, then the preflight warns before the first start and a hold names the
    // cause. The own rate comes back when no view has Depth on and no command runs. A restarted autopilot gets a new
    // request.
    private static void SlowPositionsWarn()
    {
        foreach (var (seconds, late, low, expected) in new[] { (.5, .3, false, null), (.5, .1, true, null),
            (.5, .3, true, "Positions come 2 times each second, 0.3 s late: NOMAD will stop often. Increase the " +
                "Position rate in Mission Planner"),
            (.1, .5, true, null), (.1, .7, false, "Positions come 10 times each second, 0.7 s late: NOMAD will stop " +
                "often. Use a faster telemetry link") })
        {
            string problem = FollowPreflight.PositionProblem(seconds, late, low);
            Check(problem == expected, seconds + " s, " + late + " s late, low " + low + ": " + problem);
        }
        foreach (var (late, seconds, warns) in new[] { (.2, .25, false), (.3, .25, true), (.1, .5, true), (.4, 0, false) })
        {
            string problem = FollowPreflight.AttitudeProblem(late, seconds);
            Check(problem?.StartsWith("Attitude comes " + (seconds == .25 ? 4 : 2) + " times each second") == true == warns,
                late + " s late, " + seconds + " s between two reports: " + problem);
        }
        const string Cause = " s late: NOMAD will stop often. Increase the Position rate in Mission Planner";
        const int Position = (int)MAVLink.MAVLINK_MSG_ID.GLOBAL_POSITION_INT;
        object first = new object(), second = new object();
        using (var peer = new TrackingPeer())
        {
            var target = OutputController.CaptureTarget(peer.Config);
            int Asked(int microseconds) => peer.IntervalRequests.Count(request => request == (Position, microseconds));
            PreflightItem Row() => TargetFollowController.Preflight(target)
                .Single(item => item.Name == "Position reports");
            // The reports are 300 ms old, so the autopilot must run for longer than that. Its boot time has no sign.
            peer.Until(() => peer.BootMs > 1000, "an autopilot that runs for 1 s");
            peer.ReadyToFly();
            var clock = Stopwatch.StartNew();
            long next = 0;
            void Until(double seconds, Action update = null)
            {
                while (clock.ElapsedMilliseconds < seconds * 1000)
                {
                    if (clock.ElapsedMilliseconds >= next)
                    { next += 500; peer.MotionPosition(45, 0, 150, 100, boot: peer.BootMs - 300); }
                    PositionStream.Use(first, target); PositionStream.Use(second, target);
                    peer.Pump(20); update?.Invoke();
                }
            }
            try
            {
                Until(3.5);
                Check(Row().State == PreflightState.Pass && Asked(100000) == 2, "Before the last request: " +
                    Row().State + ", " + Row().Current + ", " + Asked(100000) + " requests");
                Until(9);
                Check(Row().State == PreflightState.Warn && Row().Fix.Contains(Cause) && Asked(100000) == 3,
                    "Before the first start: " + Row().State + ", " + Row().Fix + ", " + Asked(100000) + " requests");

                var epoch = new object();
                var goTo = StartedGoTo(peer, epoch, new ConcurrentQueue<Setpoint>(), 50, 0, new List<double[]>(),
                    out var follow);
                bool named = false;
                Until(12, () =>
                {
                    follow.ObstacleTicks = Stopwatch.GetTimestamp();
                    goTo.Update(FollowCamera(epoch, Stopwatch.GetTimestamp()), 0, 0, FollowLens);
                    named |= goTo.Status.Contains(Cause);
                    Check(goTo.Active, "Short holds ended the command: " + goTo.Status);
                });
                Check(named, "No hold named the slow reports: " + goTo.Status);

                PositionStream.Release(first); PositionStream.Release(second); peer.Pump(200);
                Check(Asked(0) == 0, "The rate went away from a running command");
                goTo.Stop("GO TO stopped: test");
                peer.Until(() => !FlightCommand.Commanding, "the hold on the link");
                PositionStream.Use(second, target); PositionStream.Release(first); peer.Pump(200);
                Check(Asked(0) == 0, "The end of one view took the rate from the other");
                PositionStream.Release(second); PositionStream.Release(second); peer.Pump(200);
                Check(Asked(0) == 1, "The own rate must come back once: " + Asked(0));

                peer.MotionPosition(45, 0, 150, 100); peer.Receive(50);
                void Ask(int number, string reason)
                {
                    clock.Restart(); next = 0; Until(.8);
                    Check(Asked(100000) == number - 1, reason + " must first count the reports: " + Asked(100000));
                    Until(1.6);
                    Check(Asked(100000) == number, reason + " must ask again: " + Asked(100000));
                }
                Ask(4, "Depth on again");
                peer.Reboot(); peer.MotionPosition(45, 0, 150, 100); peer.Receive(50);
                // Its reports have a boot time from 0 on.
                peer.Until(() => peer.BootMs > 400, "the restarted autopilot");
                Ask(5, "A restarted autopilot");
            }
            finally { PositionStream.Release(first); PositionStream.Release(second); }
        }
    }

    // Reports that already come 20 times each second keep their rate. After an outage that used all requests, NOMAD asks
    // again, because Mission Planner can set its slow rates then.
    private static void FastReportsStay()
    {
        var view = new object();
        using (var peer = new TrackingPeer())
        {
            var target = OutputController.CaptureTarget(peer.Config);
            string Asked() => string.Join(", ", peer.IntervalRequests.Select(request => request.ToString()));
            int Count(MAVLink.MAVLINK_MSG_ID report) =>
                peer.IntervalRequests.Count(request => request == ((int)report, 100000));
            void During(double seconds, int period)
            {
                var clock = Stopwatch.StartNew();
                for (long next = 0; clock.ElapsedMilliseconds < seconds * 1000;)
                {
                    if (period > 0 && clock.ElapsedMilliseconds >= next)
                    { next += period; peer.MotionPosition(45, 0, 150, 100); peer.Attitude(1); }
                    PositionStream.Use(view, target); peer.Pump(20);
                }
            }
            try
            {
                During(.2, 50); int before = peer.IntervalRequests.Length;
                During(3, 50);
                Check(peer.IntervalRequests.Length == before, "NOMAD changed a rate of 20 Hz: " + Asked());
                PositionStream.Release(view); peer.Pump(200);
                Check(peer.IntervalRequests.Length == before, "NOMAD ended a rate that it did not ask for: " + Asked());
                peer.StreamAttitude = false;
                During(6.5, 0);
                Check(Count(MAVLink.MAVLINK_MSG_ID.GLOBAL_POSITION_INT) == 3 && Count(MAVLink.MAVLINK_MSG_ID.ATTITUDE) == 3,
                    "Not 3 requests for each report in an outage: " + Asked());
                During(3, 500);
                Check(Count(MAVLink.MAVLINK_MSG_ID.GLOBAL_POSITION_INT) > 3 && Count(MAVLink.MAVLINK_MSG_ID.ATTITUDE) > 3,
                    "No request after an outage: " + Asked());
                PositionStream.Release(view); peer.Pump(200);
                Check(peer.IntervalRequests.Count(request => request.Item2 == 0) == 2, "Both rates must come back: " + Asked());
            }
            finally { PositionStream.Release(view); }
        }
    }

    // Two aircraft on one link. The selection changes while Depth is on: the old aircraft gets interval 0, and the new
    // one gets the request.
    private static void OldAircraftGetsItsRate()
    {
        var view = new object();
        var asked = new ConcurrentQueue<(int System, int Microseconds)>();
        using (var peer = new TrackingPeer())
        {
            peer.Observer = (packet, ticks) =>
            {
                if (packet.msgid != (uint)MAVLink.MAVLINK_MSG_ID.COMMAND_LONG) { return; }
                var command = packet.ToStructure<MAVLink.mavlink_command_long_t>();
                if (command.command == (ushort)MAVLink.MAV_CMD.SET_MESSAGE_INTERVAL &&
                    command.param1 == (float)MAVLink.MAVLINK_MSG_ID.GLOBAL_POSITION_INT)
                { asked.Enqueue((command.target_system, (int)command.param2)); }
            };
            var old = OutputController.CaptureTarget(peer.Config);
            var selected = new OutputController.NativeTarget { Connection = old.Connection, Stream = old.Stream,
                System = 202, Component = old.Component, Generation = old.Generation, Profile = old.Profile };
            try
            {
                peer.Until(() => { PositionStream.Use(view, old); return asked.Contains((201, 100000)); },
                    "the request to the first aircraft");
                peer.Until(() => { PositionStream.Use(view, selected); return asked.Count >= 3; },
                    () => "the two messages after the change: " + asked.Count);
                PositionStream.Use(view, selected); peer.Pump(200);
                Check(asked.Count == 3 && asked.Contains((201, 0)) && asked.Contains((202, 100000)),
                    "After the aircraft change: " + string.Join("; ", asked));
            }
            finally { PositionStream.Release(view); }
        }
    }

    // One late report gives one hold, and the next report lets the go-to fly on.
    private static void OldPositionHoldsTheFlight()
    {
        using (var peer = new TrackingPeer())
        {
            var epoch = new object();
            var setpoints = new ConcurrentQueue<Setpoint>();
            var goTo = StartedGoTo(peer, epoch, setpoints, 50, 0, new List<double[]>(), out var follow);
            GoToStep(peer, goTo, follow, epoch);
            peer.Until(() => setpoints.Count > 0 && setpoints.Last().vx > .5, () => "a velocity: " + goTo.Status);

            peer.Pump(800);
            follow.ObstacleTicks = Stopwatch.GetTimestamp();
            goTo.Update(FollowCamera(epoch, Stopwatch.GetTimestamp()), 0, 0, FollowLens);
            peer.Until(() => setpoints.Last().vx == 0, () => "a hold with an old position: " + goTo.Status);
            Check(goTo.Active && goTo.Status.Contains(" s old, and the limit is 0.65 s"),
                "The hold must say how old the position is: " + goTo.Status);

            GoToStep(peer, goTo, follow, epoch);
            peer.Until(() => setpoints.Last().vx > .5, () => "a velocity after a new position: " + goTo.Status);
            goTo.Stop("GO TO stopped: test");
            peer.Until(() => !FlightCommand.Commanding, "the hold on the link");
        }
    }
}
