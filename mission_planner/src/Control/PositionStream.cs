// SPDX-License-Identifier: Apache-2.0
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;

namespace NOMAD.MissionPlanner
{
    // The position reports of the selected aircraft while Depth is on in a video view: NOMAD asks for 10 Hz and
    // measures how often they come and how late. Both flight commands need Depth, so all this is known before a start.
    internal static class PositionStream
    {
        private const double WindowSeconds = 5;
        private static readonly object Gate = new object();
        private static readonly ReportRate Rate = new ReportRate(MAVLink.MAVLINK_MSG_ID.GLOBAL_POSITION_INT, 100000);
        // The video views with Depth on. They share one request.
        private static readonly HashSet<object> Users = new HashSet<object>();
        private static readonly List<(long Ticks, uint BootMs, double Late)> Reports = new List<(long, uint, double)>();
        private static OutputController.NativeTarget _target;
        private static MAVLink.MAVLinkMessage _newest;
        private static uint _bootMs;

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
                if (_target == null) { Rate.Restart(); _bootMs = 0; }
                _target = target;
                Reports.RemoveAll(report => Old(report.Ticks));
                var newest = TargetFollowController.Fresh(target, MAVLink.MAVLINK_MSG_ID.GLOBAL_POSITION_INT, 1);
                if (newest != null && !ReferenceEquals(newest, _newest))
                {
                    uint boot = newest.ToStructure<MAVLink.mavlink_global_position_int_t>().time_boot_ms;
                    // The autopilot started again and forgot the request. A copy from a second link is less far back.
                    if (boot + 1000L < _bootMs) { Reports.Clear(); Rate.Restart(); _bootMs = 0; }
                    _newest = newest;
                    if (boot > _bootMs && AutopilotClock.TryAge(target, boot, out double late))
                    { Reports.Add((Stopwatch.GetTimestamp(), boot, late)); }
                    _bootMs = System.Math.Max(boot, _bootMs);
                }
                Rate.Keep(target, newest);
            }
        }

        // Once per UI frame of a view with Depth off, and at its end. A running command keeps the rate.
        internal static void Release(object user)
        {
            // Before the lock: this takes the lock of the flight commands.
            bool commands = FlightCommand.ActiveName != null;
            lock (Gate)
            {
                Users.Remove(user);
                if (Users.Count == 0 && !commands) { End(); }
            }
        }

        private static void End()
        {
            if (_target != null) { Rate.End(_target); }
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
                    FollowPreflight.PositionProblem(measured.Value.Seconds, measured.Value.Late, Rate.Low);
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
