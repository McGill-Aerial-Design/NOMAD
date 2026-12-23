// SPDX-License-Identifier: Apache-2.0
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading.Tasks;

namespace NOMAD.MissionPlanner
{
    // The position and attitude reports of the selected aircraft while Depth is on in a video view: NOMAD asks for 10 Hz
    // and measures how often the positions come and how late. The pose of a picture needs both, each at most 0.5 s to 1 s
    // old. Both flight commands need Depth, so all this is known before a start.
    internal static class PositionStream
    {
        private const double WindowSeconds = 5;
        private static readonly object Gate = new object();
        private static readonly ReportRate Rate = new ReportRate(MAVLink.MAVLINK_MSG_ID.GLOBAL_POSITION_INT, 100000,
            onlyIfSlow: true);
        private static readonly ReportRate Attitude = new ReportRate(MAVLink.MAVLINK_MSG_ID.ATTITUDE, 100000,
            onlyIfSlow: true);
        // The video views with Depth on. They share one request.
        private static readonly HashSet<object> Users = new HashSet<object>();
        private static readonly List<(long Ticks, uint BootMs, double Late)> Reports = new List<(long, uint, double)>();
        private static OutputController.NativeTarget _target;
        private static MAVLink.MAVLinkMessage _newest;
        private static uint _bootMs;
        private static bool _looksAgain;

        // Once per UI frame of a view with Depth on. target: the selected aircraft; null without one.
        internal static void Use(object user, OutputController.NativeTarget target)
        {
            bool connected = target?.IsCurrent == true;
            if (connected) { AutopilotClock.Ask(target); }
            lock (Gate)
            {
                Users.Add(user);
                if (!connected || _target?.Connection != target.Connection || _target.Stream != target.Stream ||
                    _target.System != target.System || _target.Component != target.Component)
                { End(); }
                if (!connected) { return; }
                if (_target == null) { RestartRates(); _bootMs = 0; }
                _target = target;
                Reports.RemoveAll(report => Old(report.Ticks));
                var newest = TargetFollowController.Fresh(target, MAVLink.MAVLINK_MSG_ID.GLOBAL_POSITION_INT, 1);
                if (newest != null && !ReferenceEquals(newest, _newest))
                {
                    uint boot = newest.ToStructure<MAVLink.mavlink_global_position_int_t>().time_boot_ms;
                    // The autopilot started again and forgot the request. A copy from a second link is less far back.
                    if (boot + 1000L < _bootMs) { Reports.Clear(); RestartRates(); _bootMs = 0; }
                    _newest = newest;
                    if (boot > _bootMs && AutopilotClock.TryAge(target, boot, out double late))
                    { Reports.Add((Stopwatch.GetTimestamp(), boot, late)); }
                    _bootMs = System.Math.Max(boot, _bootMs);
                }
                Rate.Keep(target, newest);
                Attitude.Keep(target, TargetFollowController.Fresh(target, MAVLink.MAVLINK_MSG_ID.ATTITUDE, 1));
            }
        }

        private static void RestartRates() { Rate.Restart(); Attitude.Restart(); }

        // Once per UI frame of a view with Depth off, when its video stops and at its end. A running command keeps the
        // rate. Then this looks again each second, because the view can be gone at the end of the command.
        internal static void Release(object user)
        {
            // Before the lock: this takes the lock of the flight commands.
            bool commands = FlightCommand.ActiveName != null;
            lock (Gate)
            {
                Users.Remove(user);
                if (Users.Count > 0 || _target == null) { return; }
                if (!commands) { End(); return; }
                if (_looksAgain) { return; }
                _looksAgain = true;
            }
            Task.Delay(1000).ContinueWith(_ => { lock (Gate) { _looksAgain = false; } Release(null); });
        }

        private static void End()
        {
            if (_target != null) { Rate.End(_target); Attitude.End(_target); }
            _target = null; _newest = null; Reports.Clear();
        }

        private static bool Old(long ticks) =>
            (Stopwatch.GetTimestamp() - ticks) / (double)Stopwatch.Frequency > WindowSeconds;

        // Null, or why a flight command would hold for more than a tenth of the time.
        internal static string Problem
        {
            get
            {
                var measured = Measured;
                return measured == null ? null :
                    FollowPreflight.PositionProblem(measured.Value.Seconds, measured.Value.Late, Rate.Low) ??
                    FollowPreflight.AttitudeProblem(measured.Value.Late, Attitude.Low ? Attitude.IntervalSeconds : 0);
            }
        }

        // The mean seconds between reports and their mean delay; null without 3 reports in the window.
        internal static (double Seconds, double Late)? Measured
        {
            get
            {
                lock (Gate)
                {
                    return Reports.Count(report => !Old(report.Ticks)) < 3 ? ((double, double)?)null :
                        ((Reports[Reports.Count - 1].BootMs - Reports[0].BootMs) / 1000.0 / (Reports.Count - 1),
                        Reports.Average(report => report.Late));
                }
            }
        }
    }
}
