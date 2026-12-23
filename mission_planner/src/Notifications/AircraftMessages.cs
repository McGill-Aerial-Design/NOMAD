// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    // One battery message with a voltage.
    internal sealed class BatteryMessage
    {
        internal int Number;
        internal long Ticks;
        internal double Voltage; // With the filter.
        internal double Lowest; // Of the filtered and the raw voltage: the filter hides a fast fall for some messages.
        internal double UsedMah; // -1: not known.
    }

    // The messages of one aircraft on one link since its start or its return, with their times. Mission Planner keeps the last
    // values of an aircraft that is silent or off, and of a message that stopped. So a flight alert may use only a new value.
    internal sealed class AircraftMessages
    {
        // An aircraft without a packet for this time is silent. Its next packet is a return, and its values from before are old.
        internal const int SILENT_SECONDS = 5;
        // ArduPilot sends one battery in each EXTRA3 interval. With two batteries and a full radio, each one comes after 5 s.
        // During a transfer of a parameter list, files or a mission, ArduPilot makes each interval 4 times longer. After the
        // transfer, each message needs time to come at its normal rate, so the longer limit stays for some time.
        private const int OLD_SECONDS = 15, OLD_IN_TRANSFER_SECONDS = 30, TRANSFER_SECONDS = 15;

        private readonly object _gate = new object();
        private readonly Func<long> _clock;
        private readonly Dictionary<uint, long> _ticks = new Dictionary<uint, long>();
        private readonly HashSet<uint> _sent = new HashSet<uint>();
        private readonly HashSet<uint> _old = new HashSet<uint>();
        private (uint Key, long Ticks)? _newest;
        private readonly Dictionary<uint, BatteryMessage> _batteries = new Dictionary<uint, BatteryMessage>();
        private long _lastTicks, _startTicks, _heardTicks;
        private object _state;
        private long? _transferTicks;
        private int _ekfFlags;
        private int? _worstEkfFlags;

        internal AircraftMessages((MAVLinkInterface Link, byte System, byte Component) aircraft, Func<long> clock)
        { Aircraft = aircraft; _clock = clock; _lastTicks = clock(); }

        internal (MAVLinkInterface Link, byte System, byte Component) Aircraft { get; }
        internal long LastTicks { get { lock (_gate) { return _lastTicks; } } }
        // The first packet and the first heartbeat since the start or the return; 0: none.
        internal long StartTicks { get { lock (_gate) { return _startTicks; } } }
        internal long HeardTicks { get { lock (_gate) { return _heardTicks; } } }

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

        // null: the aircraft is silent on this link, or its battery message stopped.
        internal BatteryMessage LiveBattery(int battery)
        {
            uint key = BatteryKey(battery);
            lock (_gate)
            {
                return _clock() - _lastTicks < SILENT_SECONDS * Stopwatch.Frequency && IsNew(key) &&
                    _batteries.TryGetValue(key, out var last) ? last : null;
            }
        }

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

        // Mission Planner makes a new state object for a new connection, and it has no values yet. So the messages start again.
        // state: null after the connection closed. On the ground, the next aircraft can be a different one.
        internal void UseState(object state, bool armed)
        {
            lock (_gate)
            {
                if (ReferenceEquals(state, _state)) { return; }
                if (_state != null) { End(); if (!armed) { _sent.Clear(); } }
                _state = state;
            }
        }

        private void End()
        {
            _ticks.Clear(); _old.Clear(); _batteries.Clear();
            _newest = null; _worstEkfFlags = null; _transferTicks = null;
            _startTicks = _heardTicks = 0;
        }

        // The last message before a silence has no next packet. After 1 s, Mission Planner has its values too.
        internal void Settle() { lock (_gate) { if (_newest?.Ticks <= _clock() - Stopwatch.Frequency) { UseNewest(); } } }

        internal void UseNewest()
        {
            lock (_gate)
            {
                if (_newest is (uint key, long ticks))
                {
                    _ticks[key] = ticks; _sent.Add(key); _old.Remove(key);
                    if (_heardTicks == 0 && key == (uint)MAVLink.MAVLINK_MSG_ID.HEARTBEAT) { _heardTicks = ticks; }
                }
                _newest = null;
            }
        }

        // Returns the battery message, if it has a voltage.
        internal BatteryMessage Store(MAVLink.MAVLinkMessage message)
        {
            lock (_gate)
            {
                if (_clock() - _lastTicks >= SILENT_SECONDS * Stopwatch.Frequency) { End(); }
                _lastTicks = _clock();
                if (_startTicks == 0) { _startTicks = _lastTicks; }
                return StoreMessage(message);
            }
        }

        private BatteryMessage StoreMessage(MAVLink.MAVLinkMessage message)
        {
            BatteryMessage result = null;
            uint key = message.msgid;
            switch ((MAVLink.MAVLINK_MSG_ID)message.msgid)
            {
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
                    result = StoreBattery(key, battery);
                    if (result == null) { return null; }
                    break;
            }
            _newest = (key, _lastTicks);
            return result;
        }

        // A message without a voltage is not data of the battery.
        private BatteryMessage StoreBattery(uint key, MAVLink.mavlink_battery_status_t battery)
        {
            double volts = battery.voltages.Concat(battery.voltages_ext).Where(cell => cell != ushort.MaxValue)
                .Sum(cell => cell / 1000.0);
            if (volts <= 0) { _batteries.Remove(key); return null; }
            // The filter of Mission Planner. Its own value starts from the voltage of the battery before a battery change.
            double filtered = IsNew(key) && _batteries.TryGetValue(key, out var last) ? volts * 0.4 + last.Voltage * 0.6 : volts;
            return _batteries[key] = new BatteryMessage { Number = battery.id + 1, Ticks = _lastTicks,
                Voltage = filtered, Lowest = Math.Min(filtered, volts), UsedMah = battery.current_consumed };
        }
    }
}
