// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    // The messages of one aircraft since its start or its return, with their times. Mission Planner keeps the last values of an
    // aircraft that is silent or off, and of a message that stopped. So a flight alert may use only a new value.
    internal sealed class AircraftMessages : IDisposable
    {
        // ArduPilot sends one battery in each EXTRA3 interval. With two batteries and a full radio, each one comes after 5 s.
        // During a transfer of a parameter list, files or a mission, ArduPilot makes each interval 4 times longer. After the transfer, each
        // message needs time to come at its normal rate, so the longer limit stays for some time.
        private const int OLD_SECONDS = 15, OLD_IN_TRANSFER_SECONDS = 30, TRANSFER_SECONDS = 15;

        private readonly object _gate = new object();
        private readonly Func<long> _clock;
        private readonly Dictionary<uint, long> _ticks = new Dictionary<uint, long>();
        private readonly HashSet<uint> _sent = new HashSet<uint>();
        private readonly HashSet<uint> _old = new HashSet<uint>();
        private (uint Key, long Ticks)? _newest;
        private readonly Dictionary<uint, double> _voltage = new Dictionary<uint, double>();
        private readonly Dictionary<uint, double> _rawVoltage = new Dictionary<uint, double>();
        private long _lastTicks;
        private long? _transferTicks;
        private bool _armed;
        private int _ekfFlags;
        private int? _worstEkfFlags;

        internal AircraftMessages((MAVLinkInterface Link, byte System, byte Component) aircraft, Func<long> clock)
        {
            Aircraft = aircraft; _clock = clock; _lastTicks = clock();
            LinkPackets.Received += Receive;
        }

        internal (MAVLinkInterface Link, byte System, byte Component) Aircraft { get; }
        internal long LastTicks { get { lock (_gate) { return _lastTicks; } } }
        internal bool Armed { get { lock (_gate) { return _armed; } } }

        // The key of a message is its id. Battery 1 and battery 2 use the same message, so battery 2 has its own key.
        internal static uint BatteryKey(int battery) => (uint)MAVLink.MAVLINK_MSG_ID.BATTERY_STATUS | (uint)(battery - 1) << 24;

        // Since the start or the return.
        internal bool Came(uint key) { lock (_gate) { return _ticks.ContainsKey(key); } }
        // Also true for a message before the aircraft was silent.
        internal bool Sent(uint key) { lock (_gate) { return _sent.Contains(key); } }
        // The limit is longer in a transfer. So a message that is old stays old until the next one comes.
        internal bool IsNew(uint key)
        {
            lock (_gate)
            {
                if (!_ticks.TryGetValue(key, out long ticks) || _old.Contains(key)) { return false; }
                if (_clock() - ticks < OldSeconds * Stopwatch.Frequency) { return true; }
                _old.Add(key);
                return false;
            }
        }

        // The age at which a value is old.
        internal int OldSeconds => InTransfer ? OLD_IN_TRANSFER_SECONDS : OLD_SECONDS;
        // Also some seconds after the last packet of the transfer.
        internal bool InTransfer
        { get { lock (_gate) { return _clock() - _transferTicks < TRANSFER_SECONDS * Stopwatch.Frequency; } } }

        internal double? Voltage(int battery) => NewValue(_voltage, BatteryKey(battery));
        // The last message, without the filter.
        internal double? RawVoltage(int battery) => NewValue(_rawVoltage, BatteryKey(battery));
        private double? NewValue(Dictionary<uint, double> values, uint key)
        { lock (_gate) { return IsNew(key) && values.TryGetValue(key, out double value) ? value : (double?)null; } }

        // The worst position validity since the last call, so a short loss between two checks is told.
        internal int TakeEkfFlags()
        {
            lock (_gate)
            {
                int flags = _worstEkfFlags ?? _ekfFlags;
                _worstEkfFlags = null;
                return flags;
            }
        }

        internal void Forget()
        {
            lock (_gate)
            {
                _ticks.Clear(); _old.Clear(); _voltage.Clear(); _rawVoltage.Clear();
                _newest = null; _worstEkfFlags = null; _transferTicks = null; _armed = false;
            }
        }

        // The last message before a silence has no next packet. After 1 s, Mission Planner has its values too.
        internal void Settle() { lock (_gate) { if (_newest?.Ticks <= _clock() - Stopwatch.Frequency) { UseNewest(); } } }

        private void UseNewest()
        {
            if (_newest is (uint key, long ticks)) { _ticks[key] = ticks; _sent.Add(key); _old.Remove(key); }
            _newest = null;
        }

        private void Receive(MAVLinkInterface link, MAVLink.MAVLinkMessage message)
        {
            if (!ReferenceEquals(link, Aircraft.Link)) { return; }
            lock (_gate)
            {
                // Mission Planner has the values of a message at the latest when the next packet comes. Then a check may use them.
                UseNewest();
                if (message.sysid == Aircraft.System && message.compid == Aircraft.Component) { Store(message); }
            }
        }

        private void Store(MAVLink.MAVLinkMessage message)
        {
            _lastTicks = _clock();
            uint key = message.msgid;
            switch ((MAVLink.MAVLINK_MSG_ID)message.msgid)
            {
                case MAVLink.MAVLINK_MSG_ID.HEARTBEAT:
                    _armed = (message.ToStructure<MAVLink.mavlink_heartbeat_t>().base_mode &
                        (byte)MAVLink.MAV_MODE_FLAG.SAFETY_ARMED) != 0;
                    break;
                case MAVLink.MAVLINK_MSG_ID.EKF_STATUS_REPORT:
                    _ekfFlags = message.ToStructure<MAVLink.mavlink_ekf_status_report_t>().flags & 0x18;
                    _worstEkfFlags = Math.Min(_worstEkfFlags ?? _ekfFlags, _ekfFlags);
                    break;
                case MAVLink.MAVLINK_MSG_ID.PARAM_VALUE:
                    // Only a parameter list makes the messages slow. The answer to a read by name has no index.
                    if (message.ToStructure<MAVLink.mavlink_param_value_t>().param_index != ushort.MaxValue)
                    { _transferTicks = _lastTicks; }
                    break;
                case MAVLink.MAVLINK_MSG_ID.FILE_TRANSFER_PROTOCOL:
                case MAVLink.MAVLINK_MSG_ID.MISSION_REQUEST:
                case MAVLink.MAVLINK_MSG_ID.MISSION_REQUEST_INT:
                    _transferTicks = _lastTicks;
                    break;
                case MAVLink.MAVLINK_MSG_ID.BATTERY_STATUS:
                    var battery = message.ToStructure<MAVLink.mavlink_battery_status_t>();
                    key = BatteryKey(battery.id + 1);
                    if (!StoreVoltage(key, battery)) { return; }
                    break;
            }
            _newest = (key, _lastTicks);
        }

        // A message without a voltage is not data of the battery.
        private bool StoreVoltage(uint key, MAVLink.mavlink_battery_status_t battery)
        {
            double volts = battery.voltages.Concat(battery.voltages_ext).Where(cell => cell != ushort.MaxValue)
                .Sum(cell => cell / 1000.0);
            if (volts <= 0) { _voltage.Remove(key); _rawVoltage.Remove(key); return false; }
            _rawVoltage[key] = volts;
            // The filter of Mission Planner. Its own value starts from the voltage of the battery before a battery change.
            _voltage[key] = IsNew(key) && _voltage.TryGetValue(key, out double old) ? volts * 0.4 + old * 0.6 : volts;
            return true;
        }

        public void Dispose() => LinkPackets.Received -= Receive;
    }
}
