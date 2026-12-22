// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    // The messages of one aircraft since its start or its return. Mission Planner keeps the last values of an aircraft that is
    // silent or off, so a flight alert may use a value only after its message came again.
    internal sealed class AircraftMessages : IDisposable
    {
        private readonly object _gate = new object();
        private readonly MAVLinkInterface _link;
        private readonly byte _system, _component;
        private readonly HashSet<uint> _came = new HashSet<uint>();
        private readonly double[] _voltage = new double[2];
        private long _lastTicks = Stopwatch.GetTimestamp();
        private bool _armed;
        private int? _ekfFlags;

        internal AircraftMessages(MAVLinkInterface link, MAVState mav)
        {
            _link = link; _system = mav.sysid; _component = mav.compid;
            _link.OnPacketReceived += Receive;
        }

        internal long LastTicks { get { lock (_gate) { return _lastTicks; } } }
        internal bool Armed { get { lock (_gate) { return _armed; } } }
        internal int? EkfFlags { get { lock (_gate) { return _ekfFlags; } } }
        internal bool Has(MAVLink.MAVLINK_MSG_ID id) { lock (_gate) { return _came.Contains((uint)id); } }
        // Battery 1 or 2; null before its first message.
        internal double? Voltage(int battery)
        { lock (_gate) { return _voltage[battery - 1] > 0 ? _voltage[battery - 1] : (double?)null; } }

        internal void Forget()
        { lock (_gate) { _came.Clear(); _ekfFlags = null; _armed = false; Array.Clear(_voltage, 0, _voltage.Length); } }

        // Runs on the reader thread of Mission Planner, after Mission Planner stored the values.
        private void Receive(object sender, MAVLink.MAVLinkMessage message)
        {
            if (message.sysid == _system && message.compid == _component)
            { Guard.Try("Aircraft messages", () => Store(message), Guard.Notify); }
        }

        private void Store(MAVLink.MAVLinkMessage message)
        {
            lock (_gate)
            {
                _lastTicks = Stopwatch.GetTimestamp();
                switch ((MAVLink.MAVLINK_MSG_ID)message.msgid)
                {
                    case MAVLink.MAVLINK_MSG_ID.HEARTBEAT:
                        _armed = (message.ToStructure<MAVLink.mavlink_heartbeat_t>().base_mode &
                            (byte)MAVLink.MAV_MODE_FLAG.SAFETY_ARMED) != 0;
                        break;
                    case MAVLink.MAVLINK_MSG_ID.EKF_STATUS_REPORT:
                        _ekfFlags = message.ToStructure<MAVLink.mavlink_ekf_status_report_t>().flags;
                        break;
                    case MAVLink.MAVLINK_MSG_ID.BATTERY_STATUS:
                        var battery = message.ToStructure<MAVLink.mavlink_battery_status_t>();
                        if (battery.id < _voltage.Length) { _voltage[battery.id] = Filter(_voltage[battery.id], battery); }
                        break;
                }
                _came.Add(message.msgid);
            }
        }

        // The filter of Mission Planner. Its own value starts from the voltage of the battery before a battery change.
        private static double Filter(double old, MAVLink.mavlink_battery_status_t battery)
        {
            double volts = battery.voltages.Concat(battery.voltages_ext).Where(cell => cell != ushort.MaxValue)
                .Sum(cell => cell / 1000.0);
            return old > 0 ? volts * 0.4 + old * 0.6 : volts;
        }

        public void Dispose() => _link.OnPacketReceived -= Receive;
    }
}
