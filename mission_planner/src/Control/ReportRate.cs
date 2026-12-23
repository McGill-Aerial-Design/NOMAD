// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using System.Threading.Tasks;

namespace NOMAD.MissionPlanner
{
    // Asks the autopilot to send one report faster. Mission Planner's command helper holds the link until the answer,
    // up to 8 s when it is lost: a payload Safe or a termination must wait then. So NOMAD writes the request directly
    // and reads the result from the reports that arrive.
    internal sealed class ReportRate
    {
        private const double WindowSeconds = 2;
        private const int MaximumRequests = 3;
        private readonly object _gate = new object();
        private readonly MAVLink.MAVLINK_MSG_ID _report;
        private readonly int _intervalMicroseconds;
        private MAVLink.MAVLinkMessage _newest;
        private long _started;
        private int _requests, _seen;

        internal ReportRate(MAVLink.MAVLINK_MSG_ID report, int intervalMicroseconds)
        { _report = report; _intervalMicroseconds = intervalMicroseconds; }

        // The requests did not give the rate.
        internal bool Low { get; private set; }

        // A new link, another aircraft or a restart of the autopilot.
        internal void Restart() { lock (_gate) { _requests = 0; Low = false; } }

        // Call this often. newest: the newest report, or null. Asks now, then after each 2 s in which less than two
        // thirds of the reports came, 3 times in total until Restart.
        internal void Keep(OutputController.NativeTarget target, MAVLink.MAVLinkMessage newest)
        {
            lock (_gate)
            {
                if (newest != null && !ReferenceEquals(newest, _newest)) { _newest = newest; _seen++; }
                long now = Stopwatch.GetTimestamp();
                double seconds = (now - _started) / (double)Stopwatch.Frequency;
                if (_requests > 0)
                {
                    if (seconds < WindowSeconds) { return; }
                    bool low = _seen * (double)_intervalMicroseconds < seconds * 1e6 * 2 / 3;
                    _started = now; _seen = 0;
                    // Nobody called for some time, so the reports of that time were not counted.
                    if (seconds > 2 * WindowSeconds) { return; }
                    if (!low || _requests >= MaximumRequests) { Low = low; return; }
                }
                _requests++; _started = now; _seen = 0;
            }
            Write(target, _intervalMicroseconds);
        }

        // The autopilot's own rate again: interval 0. One write; when it is lost, the fast rate stays.
        internal void End(OutputController.NativeTarget target) => Write(target, 0);

        // The aircraft of the request, on its own link: it can be no longer the selected one.
        private void Write(OutputController.NativeTarget target, int microseconds) => Task.Run(() =>
        {
            try
            {
                var link = target.Connection.BaseStream;
                if (link != target.Stream || link?.IsOpen != true || target.Connection.ReadOnly) { return; }
                target.Connection.sendPacket(new MAVLink.mavlink_command_long_t
                {
                    target_system = target.System, target_component = target.Component,
                    command = (ushort)MAVLink.MAV_CMD.SET_MESSAGE_INTERVAL, param1 = (float)_report,
                    param2 = microseconds,
                }, target.System, target.Component);
            }
            catch (Exception error) { Log.Warn(_report + " rate request failed: " + error.GetType().Name); }
        });
    }
}
