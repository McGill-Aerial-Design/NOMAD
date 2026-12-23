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
    // on each link, and one record for each aircraft: its last arm state, and its last batteries for the time without data.
    // No selection or connection writes a record, and no value of Mission Planner goes into it.
    internal sealed class AircraftRecords : IDisposable
    {
        private sealed class Record
        {
            internal long ArmedTicks; // 0: disarmed.
            internal MAVLinkInterface Link; // The link of the last heartbeat that the record used, and its time.
            internal long LinkTicks;
            internal readonly Dictionary<int, BatteryMessage> Batteries = new Dictionary<int, BatteryMessage>();
            // The last critical limits that Mission Planner had.
            internal readonly Dictionary<int, (double Voltage, double UsedMah)> Limits = new Dictionary<int, (double, double)>();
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
                // On the ground, the operator can change the battery.
                if (!armed) { record.ArmedTicks = 0; record.Batteries.Clear(); record.Limits.Clear(); }
                else if (record.ArmedTicks == 0)
                {
                    record.ArmedTicks = _clock();
                    // The last message before the arming can be the last one of the flight.
                    foreach (int number in new[] { 1, 2 })
                    { if (LiveBattery(aircraft, number) is BatteryMessage live) { record.Batteries[number] = live; } }
                }
            }
        }

        // The batteries in flight: the filtered voltage of live data, or the lowest last voltage if no link has live data. The
        // filter counts for live data, because one low value under load is not critical.
        internal Dictionary<int, (double Voltage, bool Critical)> Batteries((byte, byte) aircraft)
        {
            var batteries = new Dictionary<int, (double Voltage, bool Critical)>();
            lock (_gate)
            {
                if (!_records.TryGetValue(aircraft, out var record) || record.ArmedTicks == 0) { return batteries; }
                foreach (int number in new[] { 1, 2 })
                {
                    var live = LiveBattery(aircraft, number);
                    if (live == null && !record.Batteries.ContainsKey(number)) { continue; }
                    var battery = live ?? record.Batteries[number];
                    double voltage = live?.Voltage ?? battery.Lowest;
                    batteries[number] = (voltage, record.Limits.TryGetValue(number, out var limits) &&
                        (voltage <= limits.Voltage || (battery.UsedMah >= 0 && battery.UsedMah >= limits.UsedMah)));
                }
                return batteries;
            }
        }

        // An aircraft can have two radios. The selected link is first, and then the link with the newest message.
        private BatteryMessage LiveBattery((byte, byte) aircraft, int number)
        {
            BatteryMessage On(MAVLinkInterface link) => link != null && _links.TryGetValue(link, out var all) &&
                all.TryGetValue(aircraft, out var messages) ? messages.LiveBattery(number) : null;
            return On(MainV2.comPort) ??
                MainV2.Comports.ToArray().Select(On).OrderByDescending(battery => battery?.Ticks).FirstOrDefault();
        }

        // The limits that Mission Planner has now count also for a voltage from before. Without them, the last limits count.
        internal void SetLimits((byte, byte) aircraft, MAVState mav)
        {
            foreach (int number in new[] { 1, 2 }.Where(number => BatteryHealth.LimitsKnown(mav, number)))
            {
                double Limit(string name) => BatteryHealth.GetBattParam(mav, number, name);
                bool monitored = Limit("MONITOR") > 0;
                double voltage = monitored ? Limit("CRT_VOLT") : 0;
                double usedMah = monitored && Limit("CAPACITY") > 0 && Limit("CRT_MAH") > 0
                    ? Limit("CAPACITY") - Limit("CRT_MAH") : double.MaxValue;
                lock (_gate) { if (_records.TryGetValue(aircraft, out var record)) { record.Limits[number] = (voltage, usedMah); } }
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
                var aircraft = (message.sysid, message.compid);
                if (battery == null || !_records.TryGetValue(aircraft, out var record) || record.ArmedTicks == 0) { return; }
                // The value that counts now is the last one if the data stops. A lower one of a different link is possibly newer.
                var live = LiveBattery(aircraft, battery.Number);
                record.Batteries[battery.Number] = live == null || battery.Lowest < live.Lowest ? battery : live;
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

        // An aircraft can have two radios, and one of them can be late. So only one link writes the arm state: the selected one,
        // or the one that wrote it before, until it is silent. The selected one is first, because two aircraft on two links can
        // have the same ids.
        private bool MayWrite(Record record, MAVLinkInterface link) => ReferenceEquals(link, record.Link) ||
            ReferenceEquals(link, MainV2.comPort) ||
            _clock() - record.LinkTicks >= AircraftMessages.SILENT_SECONDS * Stopwatch.Frequency;

        public void Dispose() => LinkPackets.Received -= Receive;
    }
}
