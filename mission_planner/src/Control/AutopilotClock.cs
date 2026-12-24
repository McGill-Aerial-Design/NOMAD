// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading.Tasks;
using MissionPlanner;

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
        // The way up can become slower. The age takes the slowest of the answers of this time: two, or one after a loss.
        private const double NewSeconds = 2.5;
        // More than the drift of the clocks in SampleSeconds and the steps of the boot time.
        private const double ClockErrorSeconds = .05;
        private static readonly object Gate = new object();
        private static OutputController.NativeTarget _target;
        private static long _asked;
        // The stream with a request that is not written yet. A blocked link must not stop the requests on a new one.
        private static object _sending;
        // NOMAD's own requests with no answer yet, and the answers. Ts1 names a request on the link. Sent is its
        // Stopwatch time: a change of the PC clock does not change an age.
        private static readonly List<(long Ts1, long Sent)> Open = new List<(long, long)>();
        private static readonly List<(long Sent, double RoundTrip, double BootMs)> Answers =
            new List<(long, double, double)>();

        static AutopilotClock() { LinkPackets.Received += Receive; }

        // At most one request each second for all aircraft, off the caller's thread: a write can block on a slow link. Only this
        // call selects the aircraft of the clock.
        internal static void Ask(OutputController.NativeTarget target)
        {
            if (target?.IsCurrent != true) { return; }
            LinkPackets.Watch(target.Connection);
            lock (Gate)
            {
                if (!IsOwn(target)) { _target = target; Open.Clear(); Answers.Clear(); }
                RemoveOld();
                long now = Stopwatch.GetTimestamp();
                if (ReferenceEquals(_sending, target.Stream) || (_asked != 0 && Seconds(now - _asked) < AskSeconds)) { return; }
                _asked = now; _sending = target.Stream;
            }
            Task.Run(() =>
            {
                if (!target.IsCurrent) { Written(target); return; }
                // Mission Planner also takes each answer, for its time_offset_ns. It expects its own form of ts1:
                // nanoseconds from 1970 to the local time of the PC, not to UTC.
                long ts1 = (DateTime.Now - new DateTime(1970, 1, 1)).Ticks * 100, sent = Stopwatch.GetTimestamp();
                lock (Gate) { if (IsOwn(target)) { Open.Add((ts1, sent)); } }
                try
                {
                    target.Connection.sendPacket(new MAVLink.mavlink_timesync_t { tc1 = 0, ts1 = ts1 }, target.System,
                        target.Component);
                }
                catch (Exception error) { Log.Warn("TIMESYNC request failed: " + error.GetType().Name); }
                finally { Written(target); }
            });
        }

        private static void Written(OutputController.NativeTarget target)
        { lock (Gate) { if (ReferenceEquals(_sending, target.Stream)) { _sending = null; } } }

        // The largest age that the report with this boot time can have; false without an answer in SampleSeconds, and for a
        // report from before a restart of the autopilot: its boot time is later than now.
        internal static bool TryAge(OutputController.NativeTarget target, uint bootMs, out double ageSeconds) =>
            TryAge(target, bootMs, out ageSeconds, out _);

        // errorSeconds: how much younger the report can be, because one slow answer makes the age too large. The fastest
        // answer of SampleSeconds shows it. With one answer, its way up was between 0 and its round trip.
        internal static bool TryAge(OutputController.NativeTarget target, uint bootMs, out double ageSeconds, out double errorSeconds)
        {
            lock (Gate)
            {
                ageSeconds = double.NaN; errorSeconds = 0;
                if (!Knows(target)) { return false; }
                long now = Stopwatch.GetTimestamp();
                double Age((long Sent, double RoundTrip, double BootMs) answer) =>
                    Seconds(now - answer.Sent) - (bootMs - answer.BootMs) / 1000;
                double age = Answers.Where(answer => Seconds(now - answer.Sent) <= NewSeconds)
                    .DefaultIfEmpty(Answers.Last()).Max(Age);
                if (age < -ClockErrorSeconds) { return false; }
                ageSeconds = Math.Max(0, age);
                errorSeconds = Answers.Count == 1 ? Answers[0].RoundTrip : age - Answers.Min(Age);
                return true;
            }
        }

        // When the report with this boot time was made, in Stopwatch ticks, for a value that must meet a video frame. It
        // takes both ways as equally long, so it is wrong by at most half of the round trip. TryAge is the safe limit.
        internal static bool TryMade(OutputController.NativeTarget target, uint bootMs, out long ticks)
        {
            lock (Gate)
            {
                ticks = 0;
                if (!Knows(target)) { return false; }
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
                ticks = 0;
                if (!Knows(target)) { return false; }
                ticks = arrivedTicks - (long)(Best().RoundTrip / 2 * Stopwatch.Frequency);
                return true;
            }
        }

        // When what NOMAD sent at this time reached the autopilot, for example a command without an acknowledgement.
        internal static bool TryReached(OutputController.NativeTarget target, long sentTicks, out long ticks)
        {
            if (!TryLeft(target, sentTicks, out ticks)) { return false; }
            ticks = sentTicks + (sentTicks - ticks);
            return true;
        }

        private static (long Sent, double RoundTrip, double BootMs) Best() =>
            Answers.OrderBy(answer => answer.RoundTrip).First();

        // In Gate, as all methods below.
        private static bool IsOwn(OutputController.NativeTarget target) => _target != null &&
            _target.Connection == target.Connection && _target.Stream == target.Stream &&
            _target.System == target.System && _target.Component == target.Component;

        private static bool Knows(OutputController.NativeTarget target)
        { RemoveOld(); return IsOwn(target) && Answers.Count > 0; }

        private static void RemoveOld()
        {
            long now = Stopwatch.GetTimestamp();
            Open.RemoveAll(request => Seconds(now - request.Sent) > SampleSeconds);
            Answers.RemoveAll(answer => Seconds(now - answer.Sent) > SampleSeconds);
        }

        // On the reader thread of the link, so that the time is that of the arrival, and a TIMESYNC of a different station
        // cannot replace an answer. Only an answer to a request of NOMAD counts (ts1).
        private static void Receive(MAVLinkInterface link, MAVLink.MAVLinkMessage message)
        {
            if (message.msgid != (uint)MAVLink.MAVLINK_MSG_ID.TIMESYNC) { return; }
            long now = Stopwatch.GetTimestamp();
            var value = message.ToStructure<MAVLink.mavlink_timesync_t>();
            lock (Gate)
            {
                if (value.tc1 == 0 || _target?.Connection != link || _target.System != message.sysid ||
                    _target.Component != message.compid) { return; }
                int own = Open.FindIndex(request => request.Ts1 == value.ts1);
                if (own < 0) { return; }
                long asked = Open[own].Sent;
                Open.RemoveAt(own);
                double boot = value.tc1 / 1e6;
                // Less boot time went by than real time: the autopilot started again. It read its clock at the earliest at
                // this request, and for the older answer at the latest when that one arrived.
                Answers.RemoveAll(answer => (boot - answer.BootMs) / 1000 <
                    Seconds(asked - answer.Sent) - answer.RoundTrip - ClockErrorSeconds);
                Answers.Add((asked, Seconds(now - asked), boot));
            }
        }

        private static double Seconds(long ticks) => ticks / (double)Stopwatch.Frequency;
    }
}
