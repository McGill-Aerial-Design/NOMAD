// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading.Tasks;

namespace NOMAD.MissionPlanner
{
    // The age of an aircraft report, with the delay of the link. The arrival time of a report does not show this delay.
    // NOMAD asks for the autopilot's boot clock with TIMESYNC. The autopilot read its clock (C) after NOMAD sent the
    // request (t0) and before the answer came. A report has the boot time B at which it was made. Thus:
    //   age of the report <= (now - t0) - (B - C)
    // This is the true age plus the time that the request needed on its way up. A setpoint needs the same time, so the
    // stop rule, which replays the setpoints from the report, puts them where they reach the autopilot.
    internal static class AutopilotClock
    {
        // An answer is used for this time. The clocks drift some 0.1 ms/s apart, so about 1 ms in it. If the way up
        // becomes slower, the answers show it after this time at the latest.
        internal const double SampleSeconds = 10;
        private const double AskSeconds = 1;
        private static readonly object Gate = new object();
        private static OutputController.NativeTarget _target;
        private static long _asked;
        private static bool _sending;
        // Send times (Stopwatch) of NOMAD's own requests with no answer yet, and its answers.
        private static readonly List<long> Open = new List<long>();
        private static readonly List<(long Sent, double RoundTrip, double BootMs)> Answers =
            new List<(long, double, double)>();

        // At most one request each second for all aircraft, off the caller's thread: a write can block on a slow link.
        internal static void Ask(OutputController.NativeTarget target)
        {
            if (target?.IsCurrent != true) { return; }
            lock (Gate)
            {
                Read(target);
                long now = Stopwatch.GetTimestamp();
                if (_sending || (_asked != 0 && Seconds(now - _asked) < AskSeconds)) { return; }
                _asked = now; _sending = true;
            }
            Task.Run(() =>
            {
                long sent = Stopwatch.GetTimestamp();
                lock (Gate) { Open.Add(sent); }
                try
                {
                    target.Connection.sendPacket(new MAVLink.mavlink_timesync_t { tc1 = 0, ts1 = sent }, target.System,
                        target.Component);
                }
                catch (Exception error) { Log.Warn("TIMESYNC request failed: " + error.GetType().Name); }
                finally { lock (Gate) { _sending = false; } }
            });
        }

        // The largest age that the report with this boot time can have; false without an answer in SampleSeconds.
        internal static bool TryAge(OutputController.NativeTarget target, uint bootMs, out double ageSeconds)
        {
            lock (Gate)
            {
                Read(target);
                ageSeconds = double.NaN;
                if (Answers.Count == 0) { return false; }
                var best = Answers.OrderBy(answer => answer.RoundTrip).First();
                ageSeconds = Math.Max(0, Seconds(Stopwatch.GetTimestamp() - best.Sent) - (bootMs - best.BootMs) / 1000);
                return true;
            }
        }

        // Takes the newest TIMESYNC packet when it answers a request of NOMAD (ts1). Others also use this message. Runs
        // in Gate, 10 times a second or more; a lost answer is not a problem.
        private static void Read(OutputController.NativeTarget target)
        {
            if (_target == null || _target.Connection != target.Connection || _target.Stream != target.Stream ||
                _target.System != target.System || _target.Component != target.Component)
            { _target = target; Open.Clear(); Answers.Clear(); }
            long now = Stopwatch.GetTimestamp();
            Open.RemoveAll(sent => Seconds(now - sent) > SampleSeconds);
            Answers.RemoveAll(answer => Seconds(now - answer.Sent) > SampleSeconds);
            var packet = TargetFollowController.Fresh(target, MAVLink.MAVLINK_MSG_ID.TIMESYNC, SampleSeconds);
            if (packet == null) { return; }
            var value = packet.ToStructure<MAVLink.mavlink_timesync_t>();
            if (value.tc1 == 0 || !Open.Remove(value.ts1)) { return; }
            double boot = value.tc1 / 1e6;
            // The clock went back: the autopilot started again.
            Answers.RemoveAll(answer => answer.Sent < value.ts1 && answer.BootMs > boot);
            Answers.Add((value.ts1, Seconds(now - value.ts1) - (DateTime.UtcNow - packet.rxtime).TotalSeconds, boot));
        }

        private static double Seconds(long ticks) => ticks / (double)Stopwatch.Frequency;
    }
}
