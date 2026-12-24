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
        private const double WindowSeconds = 2, FirstSeconds = 1;
        private const int MaximumRequests = 3;
        private readonly object _gate = new object();
        private readonly MAVLink.MAVLINK_MSG_ID _report;
        private readonly int _intervalMicroseconds;
        private readonly bool _onlyIfSlow;
        private MAVLink.MAVLinkMessage _newest;
        private long _started, _arrived;
        private int _requests, _seen;
        // The aircraft has a request of NOMAD.
        private bool _asked, _gap;
        private Task _writes = Task.CompletedTask;
        private object _stream;

        // onlyIfSlow: count the reports for 1 s before the first request, so that a faster rate stays.
        internal ReportRate(MAVLink.MAVLINK_MSG_ID report, int intervalMicroseconds, bool onlyIfSlow = false)
        { _report = report; _intervalMicroseconds = intervalMicroseconds; _onlyIfSlow = onlyIfSlow; }

        // The requests did not give the rate.
        internal bool Low { get; private set; }
        // The mean time between the reports of the last count.
        internal double IntervalSeconds { get; private set; }

        // A new link, another aircraft or a restart of the autopilot.
        internal void Restart()
        { lock (_gate) { _requests = _seen = 0; _started = _arrived = 0; Low = _asked = _gap = false; } }

        // Call this often. newest: the newest report, or null. Asks now, then after each 2 s in which less than two
        // thirds of the reports came, 3 times in total until Restart or until the reports come again after a gap: the
        // requests of the gap were lost, or Mission Planner set its own rates again.
        internal void Keep(OutputController.NativeTarget target, MAVLink.MAVLinkMessage newest)
        {
            lock (_gate)
            {
                long now = Stopwatch.GetTimestamp();
                // Depth can start in an outage: then the gap starts here.
                if (_arrived == 0) { _arrived = now; }
                if (newest != null && !ReferenceEquals(newest, _newest))
                {
                    bool gap = (now - _arrived) / (double)Stopwatch.Frequency > WindowSeconds;
                    // Two reports after the gap: a link with a report each 3 s has no end of an outage.
                    if (_gap && !gap) { _requests = _seen = 0; _started = 0; }
                    _gap = gap;
                    _newest = newest; _arrived = now; _seen++;
                }
                if (_onlyIfSlow && _started == 0) { _started = now; _seen = 0; return; }
                double seconds = (now - _started) / (double)Stopwatch.Frequency;
                if (_onlyIfSlow && _requests == 0)
                {
                    if (seconds < FirstSeconds) { return; }
                    // Nobody called for some time: count again.
                    if (seconds > 2 * FirstSeconds) { _started = now; _seen = 0; return; }
                    if (_seen * (double)_intervalMicroseconds >= seconds * 1e6 * 2 / 3)
                    { _started = now; _seen = 0; Low = false; return; }
                }
                if (_requests > 0)
                {
                    if (seconds < WindowSeconds) { return; }
                    bool low = _seen * (double)_intervalMicroseconds < seconds * 1e6 * 2 / 3;
                    IntervalSeconds = seconds / _seen;
                    _started = now; _seen = 0;
                    // Nobody called for some time, so the reports of that time were not counted.
                    if (seconds > 2 * WindowSeconds) { return; }
                    if (!low || _requests >= MaximumRequests) { Low = low; return; }
                }
                _requests++; _started = now; _seen = 0; _asked = true;
            }
            Write(target, _intervalMicroseconds);
        }

        // The autopilot's own rate again: interval 0. One write; when it is lost, the fast rate stays.
        internal void End(OutputController.NativeTarget target)
        {
            lock (_gate) { if (!_asked) { return; } _asked = false; }
            Write(target, 0);
        }

        // The aircraft of the request, on its own link: it can be no longer the selected one.
        private void Write(OutputController.NativeTarget target, int microseconds)
        {
            // In order: a request that waits for the link must not go out after the end of its rate.
            // A blocked link must not stop the requests on a new one.
            lock (_gate)
            {
                if (!ReferenceEquals(_stream, target.Stream)) { _stream = target.Stream; _writes = Task.CompletedTask; }
                _writes = _writes.ContinueWith(_ => Send(target, microseconds), TaskScheduler.Default);
            }
        }

        private void Send(OutputController.NativeTarget target, int microseconds)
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
        }
    }
}
