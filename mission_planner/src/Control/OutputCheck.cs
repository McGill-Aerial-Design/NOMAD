// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    // One command of NOMAD to a servo or relay output, and what the aircraft tells about this output. An ACK names only the type
    // of a command, so it proves nothing about one output. Only a report of the output itself does (see AircraftTime).
    // While the safety switch is on, some boards report the value of a servo output that has no pulses. So for a servo output,
    // the aircraft must also report that the switch is off.
    // A report shows the output of the autopilot, not a movement.
    internal sealed class OutputCheck
    {
        // The autopilot writes an output one loop after its command, and SERVO_OUTPUT_RAW can come from a copy that a board with
        // an IO processor reads 20 times each second. A test can use a shorter time.
        internal static int MarginMs = 200;

        private readonly object _gate = new object();
        private readonly AircraftTime _time = new AircraftTime();
        internal object Stream;
        internal int System, Component, Channel, Value;
        internal bool Relay, Hazardous;
        internal MAVLink.MAV_CMD Type;
        // The parameters of the command.
        internal float P1, P2, P3, P4;
        // How long a pulse of this output can still run. A report from that time does not count.
        internal int PulseMs;
        // The start of the last write of this command (Stopwatch). 0: nothing went out.
        internal long Written { get { lock (_gate) { return _written; } } set { lock (_gate) { _written = value; } } }
        private long _written;
        // Takes the angle of a servo gimbal on this output back, for a command that the aircraft refused.
        internal Action TakeBack;
        private bool _reported, _shown, _accepted, _refused;
        // The safety switch in the last SYS_STATUS. Null: none came.
        private bool? _switchOn;
        private int? _other;

        // A newer report shows the value, and a servo output has pulses.
        internal bool Confirmed { get { lock (_gate) { return _shown && (Relay || _switchOn == false); } } }
        // A newer report shows a different value, or the safety switch is on.
        internal bool Differs { get { lock (_gate) { return _other.HasValue || (_shown && _switchOn == true); } } }
        // The aircraft answers NOMAD, but none of its reports has this relay. Each ArduPilot aircraft reports its servo outputs.
        internal bool NotReported { get { lock (_gate) { return Relay && !_reported && _time.Known; } } }
        // The aircraft answered a time request of this command in the last time. So the link works.
        internal bool Answers(int milliseconds)
        { lock (_gate) { return _answered != 0 && Stopwatch.GetTimestamp() - _answered < milliseconds * (Stopwatch.Frequency / 1000.0); } }
        private long _answered;
        // An ACK of this command type came. It can be that of a different command.
        internal bool Accepted { get { lock (_gate) { return _accepted; } } }
        internal bool Refused { get { lock (_gate) { return _refused; } } }
        internal string Refusal => Refused ? " The aircraft refused a command of this type." : "";
        internal string Output => Relay ? "relay " + Channel : "servo output " + Channel;

        // A second pulse could move the payload again.
        internal bool Once => Type == MAVLink.MAV_CMD.DO_REPEAT_RELAY || Type == MAVLink.MAV_CMD.DO_REPEAT_SERVO;
        // A relay pulse changes the relay to the other state, and back. So an OFF goes out directly before it: it also ends a
        // pulse from a different source.
        internal object[] Commands() => Type != MAVLink.MAV_CMD.DO_REPEAT_RELAY ? new object[] { Command(Type, P2) } :
            new object[] { Command(MAVLink.MAV_CMD.DO_SET_RELAY, 0), Command(Type, P2) };
        private MAVLink.mavlink_command_long_t Command(MAVLink.MAV_CMD type, float p2) => new MAVLink.mavlink_command_long_t
        {
            target_system = (byte)System, target_component = (byte)Component, command = (ushort)type,
            param1 = P1, param2 = p2, param3 = P3, param4 = P4,
        };
        internal MAVLink.mavlink_timesync_t TimeRequest() => _time.Request();
        internal static object[] ReportRequests(int system, int component, bool relay)
        {
            object Request(MAVLink.MAVLINK_MSG_ID message) => new MAVLink.mavlink_command_long_t
            {
                target_system = (byte)system, target_component = (byte)component,
                command = (ushort)MAVLink.MAV_CMD.REQUEST_MESSAGE, param1 = (float)message,
            };
            return relay ? new[] { Request(MAVLink.MAVLINK_MSG_ID.RELAY_STATUS) } :
                new[] { Request(MAVLink.MAVLINK_MSG_ID.SERVO_OUTPUT_RAW), Request(MAVLink.MAVLINK_MSG_ID.SYS_STATUS) };
        }

        // A different command wrote to this output after the last write. What the aircraft told before that does not count.
        internal void Restart()
        { lock (_gate) { _time.Restart(); _shown = false; _switchOn = null; _other = null; TakeBack = null; } }

        internal void Read(MAVLink.MAVLinkMessage packet)
        {
            lock (_gate)
            {
                switch ((MAVLink.MAVLINK_MSG_ID)packet.msgid)
                {
                    case MAVLink.MAVLINK_MSG_ID.TIMESYNC:
                        if (_time.Read(packet.ToStructure<MAVLink.mavlink_timesync_t>())) { _answered = Stopwatch.GetTimestamp(); }
                        break;
                    case MAVLink.MAVLINK_MSG_ID.COMMAND_ACK: ReadAck(packet.ToStructure<MAVLink.mavlink_command_ack_t>()); break;
                    case MAVLink.MAVLINK_MSG_ID.SYS_STATUS:
                        // No boot time, but the aircraft sent it after its answer to the time request.
                        const uint outputs = (uint)MAVLink.MAV_SYS_STATUS_SENSOR.MOTOR_OUTPUTS;
                        var status = packet.ToStructure<MAVLink.mavlink_sys_status_t>();
                        if (_time.Known) { _switchOn = (status.onboard_control_sensors_enabled & outputs) == 0; }
                        break;
                    case MAVLink.MAVLINK_MSG_ID.SERVO_OUTPUT_RAW:
                        var servos = packet.ToStructure<MAVLink.mavlink_servo_output_raw_t>();
                        // Port 0 has the outputs 1 to 16.
                        if (!Relay && servos.port == 0)
                        { ReadReport(Pwm(servos, Channel), _time.IsNewer(servos.time_usec, 1000, MarginMs + PulseMs)); }
                        break;
                    case MAVLink.MAVLINK_MSG_ID.RELAY_STATUS:
                        var relays = packet.ToStructure<MAVLink.mavlink_relay_status_t>();
                        if (Relay && (relays.present >> Channel & 1) != 0)
                        { ReadReport(relays.on >> Channel & 1, _time.IsNewer(relays.time_boot_ms, 1000000, MarginMs + PulseMs)); }
                        break;
                }
            }
        }
        private void ReadReport(int value, bool newer)
        {
            _reported = true;
            if (!newer) { return; }
            _shown = value == Value; _other = _shown ? (int?)null : value;
        }
        private void ReadAck(MAVLink.mavlink_command_ack_t ack)
        {
            // 0: the aircraft does not tell to whom it answers.
            if (_written == 0 || ack.command != (ushort)Type || ack.result == (byte)MAVLink.MAV_RESULT.IN_PROGRESS ||
                (ack.target_system != 0 && ack.target_system != MAVLinkInterface.gcssysid)) { return; }
            if (ack.result == (byte)MAVLink.MAV_RESULT.ACCEPTED) { _accepted = true; } else { _refused = true; }
        }
        private static int Pwm(MAVLink.mavlink_servo_output_raw_t servos, int channel)
        {
            switch (channel)
            {
                case 1: return servos.servo1_raw; case 2: return servos.servo2_raw;
                case 3: return servos.servo3_raw; case 4: return servos.servo4_raw;
                case 5: return servos.servo5_raw; case 6: return servos.servo6_raw;
                case 7: return servos.servo7_raw; case 8: return servos.servo8_raw;
                case 9: return servos.servo9_raw; case 10: return servos.servo10_raw;
                case 11: return servos.servo11_raw; case 12: return servos.servo12_raw;
                case 13: return servos.servo13_raw; case 14: return servos.servo14_raw;
                case 15: return servos.servo15_raw; default: return servos.servo16_raw;
            }
        }

        // Why there is no confirmation.
        internal string Problem()
        {
            lock (_gate)
            {
                if (_other.HasValue && Relay) { return "Relay " + Channel + " reports " + State(_other.Value) + "." + Refusal; }
                if (!Relay && _switchOn == true)
                { return "The safety switch is on, so servo output " + Channel + " possibly has no pulses. " +
                    "Release the switch, then use Safe." + Refusal; }
                if (_other.HasValue)
                { return "Servo output " + Channel + " reports " + State(_other.Value) + ", not " + State(Value) + "." + Refusal; }
                return (NotReported ? "The aircraft does not report relay " + Channel + ". ArduPilot 4.5 or later with RELAY_STATUS and a " +
                    "RELAY" + (Channel + 1) + "_FUNCTION are necessary." : "No new report of " + Output + " came.") + Refusal;
            }
        }
        internal string Report => Output + " reports " + State(Value) + ".";
        private string State(int value) => Relay ? (value == 0 ? "OFF" : "ON") : value + " µs";
    }
}
