// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Threading;

namespace NOMAD.MissionPlanner
{
    // Shows that the aircraft made a report after it received the frames that NOMAD wrote before. NOMAD writes a TIMESYNC
    // request behind these frames on the same link. The answer has the boot time at which the aircraft received the request,
    // and the frames before it came earlier. So a report with a later boot time is newer than all these frames. Only the clock
    // of the aircraft counts: a slow link, a late report or the clock of the PC cannot make an old report look new.
    // A link that changes the order of its frames breaks this rule.
    internal sealed class AircraftTime
    {
        // The boot time in SERVO_OUTPUT_RAW starts again after 71.6 minutes. So a report counts only in a short time after the
        // answer, and a later answer replaces the first one.
        private const long RenewNs = 10L * 1000000000, WindowNs = 20L * 1000000000;
        private const int MaxRequests = 30;
        private static long _lastNumber;
        private readonly object _gate = new object();
        private readonly List<long> _requests = new List<long>();
        // The boot time of the aircraft in the answer. 0: no answer.
        private long _bootNs;

        internal bool Known { get { lock (_gate) { return _bootNs != 0; } } }

        // The ts1 of a new request. Mission Planner also takes each answer, for its time_offset_ns. It expects its own form of
        // ts1: nanoseconds from 1970 to the local time of the PC, not to UTC. Each request of NOMAD has its own number, also
        // two in one step of the PC clock, or when that clock goes back.
        internal static long NewNumber()
        {
            long local = (DateTime.Now - new DateTime(1970, 1, 1)).Ticks * 100, last, number;
            do { last = Interlocked.Read(ref _lastNumber); number = Math.Max(local, last + 1); }
            while (Interlocked.CompareExchange(ref _lastNumber, number, last) != last);
            return number;
        }

        internal MAVLink.mavlink_timesync_t Request()
        {
            long number = NewNumber();
            lock (_gate)
            {
                _requests.Add(number);
                if (_requests.Count > MaxRequests) { _requests.RemoveAt(0); }
            }
            return new MAVLink.mavlink_timesync_t { tc1 = 0, ts1 = number };
        }

        // Others also use this message, so only an answer to one of these requests counts.
        internal bool Read(MAVLink.mavlink_timesync_t answer)
        {
            lock (_gate)
            {
                if (answer.tc1 <= 0 || !_requests.Remove(answer.ts1)) { return false; }
                // An earlier time: the autopilot started again.
                if (_bootNs == 0 || answer.tc1 < _bootNs || answer.tc1 - _bootNs > RenewNs) { _bootNs = answer.tc1; }
                return true;
            }
        }

        // Forgets the requests until now: only frames that NOMAD writes from now on count.
        internal void Restart() { lock (_gate) { _requests.Clear(); _bootNs = 0; } }

        // True: the aircraft made the report at least marginMs after it received a request. unitNs is the unit of the boot time.
        internal bool IsNewer(uint reportBoot, int unitNs, int marginMs)
        {
            lock (_gate)
            {
                if (_bootNs == 0) { return false; }
                long ageNs = (long)unchecked((int)(reportBoot - (uint)(_bootNs / unitNs))) * unitNs;
                return ageNs >= marginMs * 1000000L && ageNs < WindowNs;
            }
        }
    }
}
