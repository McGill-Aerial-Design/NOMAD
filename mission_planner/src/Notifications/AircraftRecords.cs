// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    // The last arm state and the last batteries of each aircraft. They belong to the aircraft, so a different selection, a
    // different link or a reconnect does not change them. The heartbeats of all links that NOMAD watches write the arm state.
    internal sealed class AircraftRecords : IDisposable
    {
        // The last values, and the critical limit that NOMAD used.
        internal sealed class Battery
        {
            internal double Voltage; // With the filter.
            internal double Lowest; // Of the filtered and the last value: the filter hides a fast fall for some messages.
            internal double CriticalVoltage; // 0: none.
            internal bool CriticalMah;
            internal bool IsCritical(double voltage) => CriticalMah || (CriticalVoltage > 0 && voltage <= CriticalVoltage);
        }

        private sealed class Record
        {
            internal long ArmedTicks; // 0: disarmed.
            internal readonly Dictionary<int, Battery> Batteries = new Dictionary<int, Battery>();
        }

        private readonly object _gate = new object();
        private readonly Func<long> _clock;
        private readonly Dictionary<(byte System, byte Component), Record> _records =
            new Dictionary<(byte System, byte Component), Record>();

        internal AircraftRecords(Func<long> clock) { _clock = clock; LinkPackets.Received += Receive; }

        internal bool Contains((byte, byte) aircraft) { lock (_gate) { return _records.ContainsKey(aircraft); } }
        // The time of the last arming; 0: disarmed or not known.
        internal long ArmedTicks((byte, byte) aircraft)
        { lock (_gate) { return _records.TryGetValue(aircraft, out var record) ? record.ArmedTicks : 0; } }

        internal void SetArmed((byte, byte) aircraft, bool armed)
        {
            lock (_gate)
            {
                if (!_records.TryGetValue(aircraft, out var record)) { _records[aircraft] = record = new Record(); }
                record.ArmedTicks = !armed ? 0 : record.ArmedTicks == 0 ? _clock() : record.ArmedTicks;
                // On the ground, the operator can change the battery.
                if (!armed) { record.Batteries.Clear(); }
            }
        }

        // The batteries in flight. The caller must not change them.
        internal Dictionary<int, Battery> Batteries((byte, byte) aircraft)
        {
            lock (_gate)
            {
                return _records.TryGetValue(aircraft, out var record) ? new Dictionary<int, Battery>(record.Batteries)
                    : new Dictionary<int, Battery>();
            }
        }

        // The new voltages of the selected aircraft.
        internal void Update((byte, byte) aircraft, AircraftMessages messages, MAVState mav)
        {
            foreach (int battery in new[] { 1, 2 })
            {
                if (messages.Voltage(battery) is double voltage)
                { SetBattery(aircraft, battery, voltage, Math.Min(voltage, messages.RawVoltage(battery) ?? voltage), mav); }
            }
        }

        // Without a record, NOMAD has no heartbeat of this aircraft. Then the last values of Mission Planner count.
        internal void Start((byte, byte) aircraft, MAVState mav)
        {
            if (Contains(aircraft) || mav.lastvalidpacket == default) { return; }
            SetArmed(aircraft, mav.cs.armed);
            foreach (int battery in new[] { 1, 2 })
            {
                var last = BatteryHealth.Read(mav, battery);
                if (last != null) { SetBattery(aircraft, battery, last.Voltage, last.Voltage, mav); }
            }
        }

        private void SetBattery((byte, byte) aircraft, int number, double voltage, double lowest, MAVState mav)
        {
            // Without the limits, the critical limit before counts.
            var limits = mav != null && BatteryHealth.LimitsKnown(mav, number) ? BatteryHealth.Read(mav, number, voltage) : null;
            lock (_gate)
            {
                if (!_records.TryGetValue(aircraft, out var record) || record.ArmedTicks == 0) { return; }
                record.Batteries.TryGetValue(number, out var before);
                record.Batteries[number] = new Battery
                {
                    Voltage = voltage,
                    Lowest = lowest,
                    CriticalVoltage = limits?.CriticalVoltage ?? before?.CriticalVoltage ?? 0,
                    CriticalMah = limits == null ? before?.CriticalMah == true
                        : limits.HasRemainingCapacity && limits.CriticalMah > 0 && limits.RemainingMah <= limits.CriticalMah,
                };
            }
        }

        internal void Remove((byte, byte) aircraft) { lock (_gate) { _records.Remove(aircraft); } }

        private void Receive(MAVLinkInterface link, MAVLink.MAVLinkMessage message)
        {
            if (message.msgid != (uint)MAVLink.MAVLINK_MSG_ID.HEARTBEAT || link.logreadmode) { return; }
            SetArmed((message.sysid, message.compid), (message.ToStructure<MAVLink.mavlink_heartbeat_t>().base_mode &
                (byte)MAVLink.MAV_MODE_FLAG.SAFETY_ARMED) != 0);
        }

        public void Dispose() => LinkPackets.Received -= Receive;
    }
}
