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
        // NOMAD's own requests with no answer yet, and the answers. Ts1 names a request on the link. Sent is its
        // Stopwatch time: a change of the PC clock does not change an age.
        private static readonly List<(long Ts1, long Sent)> Open = new List<(long, long)>();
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
                // Mission Planner also takes each answer, for its time_offset_ns. It expects its own form of ts1:
                // nanoseconds from 1970 to the local time of the PC, not to UTC.
                long ts1 = (DateTime.Now - new DateTime(1970, 1, 1)).Ticks * 100, sent = Stopwatch.GetTimestamp();
                lock (Gate) { Open.Add((ts1, sent)); }
                try
                {
                    target.Connection.sendPacket(new MAVLink.mavlink_timesync_t { tc1 = 0, ts1 = ts1 }, target.System,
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
                var best = Best();
                ageSeconds = Math.Max(0, Seconds(Stopwatch.GetTimestamp() - best.Sent) - (bootMs - best.BootMs) / 1000);
                return true;
            }
        }

        // When the report with this boot time was made, in Stopwatch ticks, for a value that must meet a video frame. It
        // takes both ways as equally long, so it is wrong by at most half of the round trip. TryAge is the safe limit.
        internal static bool TryMade(OutputController.NativeTarget target, uint bootMs, out long ticks)
        {
            lock (Gate)
            {
                Read(target);
                ticks = 0;
                if (Answers.Count == 0) { return false; }
                var best = Best();
                ticks = best.Sent + (long)((best.RoundTrip / 2 + (bootMs - best.BootMs) / 1000) * Stopwatch.Frequency);
                return true;
            }
        }

        // When the autopilot sent what arrived at this time, for example an acknowledgement. The ways count as in TryMade.
        internal static bool TryLeft(OutputController.NativeTarget target, long arrivedTicks, out long ticks)
        {
            lock (Gate)
            {
                Read(target);
                ticks = 0;
                if (Answers.Count == 0) { return false; }
                ticks = arrivedTicks - (long)(Best().RoundTrip / 2 * Stopwatch.Frequency);
                return true;
            }
        }

        private static (long Sent, double RoundTrip, double BootMs) Best() =>
            Answers.OrderBy(answer => answer.RoundTrip).First();

        // Takes the newest TIMESYNC packet when it answers a request of NOMAD (ts1). Others also use this message. Runs
        // in Gate, 10 times a second or more; a lost answer is not a problem.
        private static void Read(OutputController.NativeTarget target)
        {
            if (_target == null || _target.Connection != target.Connection || _target.Stream != target.Stream ||
                _target.System != target.System || _target.Component != target.Component)
            { _target = target; Open.Clear(); Answers.Clear(); }
            long now = Stopwatch.GetTimestamp();
            Open.RemoveAll(request => Seconds(now - request.Sent) > SampleSeconds);
            Answers.RemoveAll(answer => Seconds(now - answer.Sent) > SampleSeconds);
            var packet = TargetFollowController.Fresh(target, MAVLink.MAVLINK_MSG_ID.TIMESYNC, SampleSeconds);
            if (packet == null) { return; }
            var value = packet.ToStructure<MAVLink.mavlink_timesync_t>();
            int own = Open.FindIndex(request => request.Ts1 == value.ts1);
            if (value.tc1 == 0 || own < 0) { return; }
            long asked = Open[own].Sent;
            Open.RemoveAt(own);
            double boot = value.tc1 / 1e6;
            // The clock went back: the autopilot started again.
            Answers.RemoveAll(answer => answer.Sent < asked && answer.BootMs > boot);
            Answers.Add((asked, Seconds(now - asked) - (DateTime.UtcNow - packet.rxtime).TotalSeconds, boot));
        }

        private static double Seconds(long ticks) => ticks / (double)Stopwatch.Frequency;
    }
}
