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

            peer.AnswerClock = true;
            foreach (var (up, down) in new[] { (0, 0), (300, 50), (50, 300) })
            {
                // No answer of the pass before.
                typeof(AutopilotClock).GetField("_target", BindingFlags.Static | BindingFlags.NonPublic)
                    .SetValue(null, null);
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

            peer.ClockUpMs = peer.ClockDownMs = 0;
            peer.MotionPosition(45, 0, 150, 100); peer.Receive(850);
            Refuses(" s old, and the limit is 0.65 s. Check the telemetry link",
                "An old position must refuse the start");
            // After a reboot the clock starts again. A new answer replaces the ones from before it.
            peer.Reboot(); peer.MotionPosition(45, 0, 150, 100); peer.Receive(50);
            peer.Until(() =>
            {
                AutopilotClock.Ask(target);
                return AutopilotClock.TryAge(target, peer.BootMs, out double age) && age < .3;
            }, "the clock after a reboot");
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
