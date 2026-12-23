// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Runtime.CompilerServices;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    // The packets of each aircraft on each link that NOMAD watches, selected or not. They give the messages of each aircraft
    // on each link, and one record for each aircraft: its last arm state and its last batteries. No selection, link or
    // connection writes a record, and no value of Mission Planner goes into it.
    internal sealed class AircraftRecords : IDisposable
    {
        // The last values, and the last critical limits that Mission Planner had.
        internal sealed class Battery
        {
            internal int Number;
            internal AircraftMessages Source;
            internal double Voltage; // With the filter.
            internal double Lowest; // Of the filtered and the last value.
            internal double UsedMah; // -1: not known.
            internal double CriticalVoltage; // 0: none.
            internal double CriticalUsedMah = double.MaxValue;
            // The filter hides a fast fall for some messages. So the lowest value counts if no next message comes. While the data
            // is live, one low value under load is not critical.
            internal double Value => Source.IsLive(AircraftMessages.BatteryKey(Number)) ? Voltage : Lowest;
            internal bool IsCritical => (CriticalVoltage > 0 && Value <= CriticalVoltage) ||
                (UsedMah >= 0 && UsedMah >= CriticalUsedMah);
            internal Battery With(double criticalVoltage, double criticalUsedMah)
            {
                var copy = (Battery)MemberwiseClone();
                copy.CriticalVoltage = criticalVoltage;
                copy.CriticalUsedMah = criticalUsedMah;
                return copy;
            }
        }

        private sealed class Record
        {
            internal long ArmedTicks; // 0: disarmed.
            internal MAVLinkInterface Link; // The link of the last heartbeat that the record used, and its time.
            internal long LinkTicks;
            internal readonly Dictionary<int, Battery> Batteries = new Dictionary<int, Battery>();
        }

        private readonly object _gate = new object();
        private readonly Func<long> _clock;
        private readonly Dictionary<(byte System, byte Component), Record> _records =
            new Dictionary<(byte System, byte Component), Record>();
        // The messages end with the link object.
        private readonly ConditionalWeakTable<MAVLinkInterface, Dictionary<(byte, byte), AircraftMessages>> _links =
            new ConditionalWeakTable<MAVLinkInterface, Dictionary<(byte, byte), AircraftMessages>>();

        internal AircraftRecords(Func<long> clock) { _clock = clock; LinkPackets.Received += Receive; }

        internal AircraftMessages Messages(MAVLinkInterface link, byte system, byte component)
        {
            lock (_gate)
            {
                var aircraft = _links.GetOrCreateValue(link);
                if (!aircraft.TryGetValue((system, component), out var messages))
                { aircraft[(system, component)] = messages = new AircraftMessages((link, system, component), _clock); }
                return messages;
            }
        }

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

        // The limits that Mission Planner has now count also for a voltage from before. Without them, the last limits count.
        internal void SetLimits((byte, byte) aircraft, MAVState mav)
        {
            foreach (int number in new[] { 1, 2 })
            {
                if (!BatteryHealth.LimitsKnown(mav, number)) { continue; }
                double Limit(string name) => BatteryHealth.GetBattParam(mav, number, name);
                bool monitored = Limit("MONITOR") > 0;
                double voltage = monitored ? Limit("CRT_VOLT") : 0;
                double usedMah = monitored && Limit("CAPACITY") > 0 && Limit("CRT_MAH") > 0
                    ? Limit("CAPACITY") - Limit("CRT_MAH") : double.MaxValue;
                lock (_gate)
                {
                    if (!_records.TryGetValue(aircraft, out var record) || !record.Batteries.TryGetValue(number, out var last))
                    { continue; }
                    record.Batteries[number] = last.With(voltage, usedMah);
                }
            }
        }

        // The simulator of NOMAD closes its connection at the end. Then its aircraft does not exist, selected or not.
        internal void RemoveSimulated()
        {
            lock (_gate)
            {
                foreach (var item in _records.Where(item => item.Value.Link != null &&
                    NativeSimulationConnection.IsOwn(item.Value.Link) && item.Value.Link.BaseStream?.IsOpen != true).ToList())
                { _records.Remove(item.Key); }
            }
        }

        private void Receive(MAVLinkInterface link, MAVLink.MAVLinkMessage message)
        {
            if (link.logreadmode) { return; } // A log playback is not an aircraft.
            lock (_gate)
            {
                var messages = Messages(link, message.sysid, message.compid);
                // Mission Planner has the values of a message at the latest when the next packet comes. Then a check may
                // use them.
                foreach (var item in _links.GetOrCreateValue(link).Values) { item.UseNewest(); }
                var battery = messages.Store(message);
                if (message.msgid == (uint)MAVLink.MAVLINK_MSG_ID.HEARTBEAT) { StoreHeartbeat(link, message); }
                if (battery != null) { StoreBattery(link, (message.sysid, message.compid), battery); }
            }
        }

        private void StoreHeartbeat(MAVLinkInterface link, MAVLink.MAVLinkMessage message)
        {
            var aircraft = (message.sysid, message.compid);
            if (_records.TryGetValue(aircraft, out var record) && !MayWrite(record, link)) { return; }
            SetArmed(aircraft, (message.ToStructure<MAVLink.mavlink_heartbeat_t>().base_mode &
                (byte)MAVLink.MAV_MODE_FLAG.SAFETY_ARMED) != 0);
            _records[aircraft].Link = link;
            _records[aircraft].LinkTicks = _clock();
        }

        private void StoreBattery(MAVLinkInterface link, (byte, byte) aircraft, Battery battery)
        {
            if (!_records.TryGetValue(aircraft, out var record) || record.ArmedTicks == 0 || !MayWrite(record, link)) { return; }
            record.Batteries[battery.Number] = record.Batteries.TryGetValue(battery.Number, out var before)
                ? battery.With(before.CriticalVoltage, before.CriticalUsedMah) : battery;
        }

        // An aircraft can have two radios, and one of them can be late. So only one link writes the record: the selected one,
        // or the one that wrote it before, until it is silent. The selected one is first, because two aircraft on two links can
        // have the same ids.
        private bool MayWrite(Record record, MAVLinkInterface link) => ReferenceEquals(link, record.Link) ||
            ReferenceEquals(link, MainV2.comPort) ||
            _clock() - record.LinkTicks >= AircraftMessages.SILENT_SECONDS * Stopwatch.Frequency;

        public void Dispose() => LinkPackets.Received -= Receive;
    }
}
