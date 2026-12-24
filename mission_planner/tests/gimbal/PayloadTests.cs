// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using System.Threading;
using System.Threading.Tasks;
using Newtonsoft.Json.Linq;
using NOMAD.MissionPlanner;

public class MAVLink
{
    public enum MAV_CMD { DO_MOUNT_CONFIGURE, DO_SET_SERVO, DO_SET_RELAY, DO_REPEAT_SERVO, DO_REPEAT_RELAY, DO_SET_MODE, REQUEST_MESSAGE }
    public struct mavlink_command_long_t
    {
        public float param1, param2, param3, param4, param5, param6, param7;
        public ushort command;
        public byte target_system, target_component, confirmation;
    }
    public struct mavlink_command_ack_t { public ushort command; public byte result, target_system, target_component; }
    public enum MAV_SYS_STATUS_SENSOR { MOTOR_OUTPUTS = 32768 }
    public struct mavlink_sys_status_t { public uint onboard_control_sensors_enabled; }
    public struct mavlink_timesync_t { public long tc1, ts1; }
    public struct mavlink_relay_status_t { public uint time_boot_ms; public ushort on, present; }
    public struct mavlink_servo_output_raw_t
    {
        public uint time_usec;
        public byte port;
        public ushort servo1_raw, servo2_raw, servo3_raw, servo4_raw, servo5_raw, servo6_raw, servo7_raw, servo8_raw,
            servo9_raw, servo10_raw, servo11_raw, servo12_raw, servo13_raw, servo14_raw, servo15_raw, servo16_raw;
    }
    public enum MAV_RESULT { ACCEPTED, TEMPORARILY_REJECTED, DENIED, UNSUPPORTED, FAILED, IN_PROGRESS }
    public enum MAV_COMPONENT { MAV_COMP_ID_MISSIONPLANNER = 190 }
    public enum MAVLINK_MSG_ID { SYS_STATUS = 1, SERVO_OUTPUT_RAW = 36, COMMAND_LONG = 76, COMMAND_ACK = 77, TIMESYNC = 111, RELAY_STATUS = 376 }
    public sealed class MAVLinkMessage
    {
        public uint msgid;
        public byte sysid, compid;
        public object Payload;
        public T ToStructure<T>() => (T)Payload;
    }
}
namespace MissionPlanner
{
    public static class MainV2 { public static MAVLinkInterface comPort; }
    public sealed class TestStream { public bool IsOpen = true; }
    public sealed class NativeCommand
    {
        public MAVLink.MAV_CMD Kind;
        public byte System, Component;
        public float First, Second, Third, Fourth;
        public bool Ack;
    }
    // The outputs and the clock of one aircraft.
    public sealed class Aircraft
    {
        public readonly int[] Servos = new int[17];
        public int Relays;
        // The relays that RELAY_STATUS has. Null: the firmware does not know this message.
        public int? Present = 0xFFFF;
        // While the switch is on, no servo has pulses. Some boards then report 0, and other boards report the value.
        public volatile bool SwitchOn, SwitchHidesValue;
        // The clock of the autopilot in nanoseconds. It starts at the boot.
        public long BootNs = 3000000000000;
        private readonly System.Diagnostics.Stopwatch _clock = System.Diagnostics.Stopwatch.StartNew();
        private (bool Relay, int Channel, int After, long End) _repeat;
        public long NowNs => BootNs + (long)(_clock.Elapsed.TotalMilliseconds * 1000000);
        public int this[bool relay, int channel]
        {
            get { EndRepeat(); return relay ? Relays >> channel & 1 : Servos[channel]; }
            set
            {
                if (_repeat.Relay == relay && _repeat.Channel == channel) { _repeat = default; }
                Write(relay, channel, value);
            }
        }
        private void Write(bool relay, int channel, int value)
        { if (relay) { Relays = Relays & ~(1 << channel) | value << channel; } else { Servos[channel] = value; } }
        private void EndRepeat()
        { if (_repeat.End != 0 && NowNs >= _repeat.End) { Write(_repeat.Relay, _repeat.Channel, _repeat.After); _repeat = default; } }
        // ArduPilot ends a repeat with the servo at its trim, or with the relay at its value before.
        public void Repeat(bool relay, int channel, int value, double activeSeconds)
        {
            int after = relay ? this[true, channel] : 1500;
            Write(relay, channel, relay ? 1 - after : value);
            _repeat = (relay, channel, after, NowNs + (long)(activeSeconds * 1000000000));
        }
        public void Apply(NativeCommand command)
        {
            int channel = (int)command.First;
            switch (command.Kind)
            {
                case MAVLink.MAV_CMD.DO_SET_SERVO: this[false, channel] = (int)command.Second; break;
                case MAVLink.MAV_CMD.DO_SET_RELAY: this[true, channel] = (int)command.Second; break;
                case MAVLink.MAV_CMD.DO_REPEAT_SERVO: Repeat(false, channel, (int)command.Second, command.Fourth / 2); break;
                case MAVLink.MAV_CMD.DO_REPEAT_RELAY: Repeat(true, channel, 1, command.Third / 2); break;
            }
        }
    }
    public sealed class MAVLinkInterface
    {
        public readonly object writelock = new object();
        private readonly Dictionary<(int System, int Component), Aircraft> _aircraft = new Dictionary<(int, int), Aircraft>();
        public Aircraft At(int system = 4, int component = 2)
        {
            lock (_aircraft)
            {
                if (!_aircraft.TryGetValue((system, component), out var aircraft)) { _aircraft.Add((system, component), aircraft = new Aircraft()); }
                return aircraft;
            }
        }
        // The aircraft gets nothing of the time and report requests, or its answers are lost.
        public volatile bool Silent;
        public int Requests;
        private readonly List<Action> _uplink = new List<Action>();
        private bool _slow;
        // A slow uplink: the aircraft gets the frames in their order at Deliver.
        public void Delay() { lock (_uplink) { _slow = true; } }
        public void Deliver()
        {
            while (true)
            {
                Action[] frames;
                lock (_uplink) { frames = _uplink.ToArray(); _uplink.Clear(); if (frames.Length == 0) { _slow = false; return; } }
                foreach (var frame in frames) { frame(); }
            }
        }
        private void Arrive(Action frame)
        {
            lock (_uplink) { if (_slow) { _uplink.Add(frame); return; } }
            frame();
        }
        public void Receive(MAVLink.MAVLINK_MSG_ID id, object payload, int system = 4, int component = 2) =>
            _OnPacketReceived?.Invoke(this, new MAVLink.MAVLinkMessage { msgid = (uint)id, sysid = (byte)system, compid = (byte)component, Payload = payload });
        public void Status(int system = 4, int component = 2) => Receive(MAVLink.MAVLINK_MSG_ID.SYS_STATUS, new MAVLink.mavlink_sys_status_t
        { onboard_control_sensors_enabled = At(system, component).SwitchOn ? 0U : (uint)MAVLink.MAV_SYS_STATUS_SENSOR.MOTOR_OUTPUTS },
            system, component);
        // A report of the outputs, as the aircraft makes it now or made it ageMs before.
        public void Report(bool relay, int system = 4, int component = 2, long ageMs = 0)
        {
            var aircraft = At(system, component);
            long boot = aircraft.NowNs - ageMs * 1000000;
            if (relay)
            {
                if (!aircraft.Present.HasValue) { return; }
                int on = aircraft[true, 0] | aircraft.Relays;
                Receive(MAVLink.MAVLINK_MSG_ID.RELAY_STATUS, new MAVLink.mavlink_relay_status_t { time_boot_ms = (uint)(boot / 1000000),
                    on = (ushort)on, present = (ushort)aircraft.Present }, system, component);
                return;
            }
            object report = new MAVLink.mavlink_servo_output_raw_t { time_usec = unchecked((uint)(boot / 1000)) };
            for (int channel = 1; channel <= 16; channel++)
            {
                report.GetType().GetField("servo" + channel + "_raw").SetValue(report,
                    (ushort)(aircraft.SwitchOn && aircraft.SwitchHidesValue ? 0 : aircraft[false, channel]));
            }
            Receive(MAVLink.MAVLINK_MSG_ID.SERVO_OUTPUT_RAW, report, system, component);
        }
        public static byte gcssysid = 255;
        // Mission Planner raises both events for each packet, also while a request holds the link. NOMAD adds its handler to
        // these private fields.
        private event EventHandler<MAVLink.MAVLinkMessage> _OnPacketReceived;
        private event EventHandler<MAVLink.MAVLinkMessage> _OnPacketSent;
        public void Acknowledge(MAVLink.MAV_CMD kind, MAVLink.MAV_RESULT result, byte system = 4, byte component = 2,
            byte station = 0, byte program = 0) =>
            _OnPacketReceived?.Invoke(this, new MAVLink.MAVLinkMessage { msgid = (uint)MAVLink.MAVLINK_MSG_ID.COMMAND_ACK,
                sysid = system, compid = component, Payload = new MAVLink.mavlink_command_ack_t { command = (ushort)kind,
                    result = (byte)result, target_system = station, target_component = program } });
        private void RaiseSent(NativeCommand command) =>
            _OnPacketSent?.Invoke(this, new MAVLink.MAVLinkMessage { msgid = (uint)MAVLink.MAVLINK_MSG_ID.COMMAND_LONG,
                Payload = new MAVLink.mavlink_command_long_t { command = (ushort)command.Kind, target_system = command.System,
                    target_component = command.Component, param1 = command.First, param2 = command.Second } });
        // True: the aircraft does the command. False: it refuses it.
        private void Arrive(NativeCommand command, bool accepted) => Arrive(() =>
        {
            if (accepted) { At(command.System, command.Component).Apply(command); }
            Acknowledge(command.Kind, accepted ? MAVLink.MAV_RESULT.ACCEPTED : MAVLink.MAV_RESULT.DENIED, command.System, command.Component);
        });
        public TestStream BaseStream = new TestStream();
        public int sysidcurrent = 4, compidcurrent = 2;
        public bool ReadOnly, logreadmode, giveComport;
        public event EventHandler MavChanged;
        public event EventHandler CommsClose;
        public void Close() { CommsClose?.Invoke(this, EventArgs.Empty); }
        public void Select() { MavChanged?.Invoke(this, EventArgs.Empty); }
        public readonly List<NativeCommand> Commands = new List<NativeCommand>();
        public Func<NativeCommand, Task<bool>> Send = command => Task.FromResult(true);
        public Func<Task<float>> Trim = () => Task.FromResult(1500f);
        public Func<Task<bool>> Write = () => throw new InvalidOperationException("Unexpected parameter write.");
        public int Reads;
        public byte TrimSystem, TrimComponent;
        public string Parameter;
        public Task<float> GetParamAsync(byte system, byte component, string name)
        { Reads++; TrimSystem = system; TrimComponent = component; Parameter = name; return Trim(); }
        public Task<bool> setParamAsync(byte system, byte component, string name, double value, bool force) =>
            Write();
        // A different request can set the flag right after the end of a command with ACK.
        public Action<NativeCommand> Ended = command => { };
        public async Task<bool> doCommandAsync(byte system, byte component, MAVLink.MAV_CMD kind,
            float p1, float p2, float p3, float p4, float p5, float p6, float p7, bool requireack)
        {
            var command = new NativeCommand { Kind = kind, System = system, Component = component,
                First = p1, Second = p2, Third = p3, Fourth = p4, Ack = requireack };
            lock (writelock)
            {
                lock (Commands) { Commands.Add(command); Wire.Add(command); }
                RaiseSent(command);
            }
            // Mission Planner clears the flag after a command without ACK, also when another request set it.
            if (!requireack) { giveComport = false; AnswerLater(command, Send(command)); return true; }
            giveComport = true;
            bool accepted;
            try { accepted = await Send(command); }
            // Mission Planner clears the flag at its own timeout. A write fault leaves it set.
            catch (Exception error) when (error.Message.StartsWith("Timeout on read"))
            { giveComport = false; Ended(command); throw; }
            Arrive(command, accepted);
            giveComport = false; Ended(command);
            return accepted;
        }
        // A lost frame: its task fails or does not end.
        private async void AnswerLater(NativeCommand command, Task<bool> answer)
        {
            bool accepted;
            try { accepted = await answer; }
            catch (Exception) { return; }
            Ended(command); Arrive(command, accepted);
        }
        // The payload commands, and all frames in the order in which the aircraft receives them.
        public readonly List<NativeCommand> Direct = new List<NativeCommand>(), Wire = new List<NativeCommand>();
        public Action<NativeCommand> OnDirect = command => { };
        // Mission Planner writes one whole frame, hides a closed stream and leaves giveComport alone.
        public void sendPacket(object message, int system, int component)
        {
            if (message is MAVLink.mavlink_timesync_t time)
            {
                if (Silent || !BaseStream.IsOpen) { return; }
                Arrive(() => Receive(MAVLink.MAVLINK_MSG_ID.TIMESYNC,
                    new MAVLink.mavlink_timesync_t { tc1 = At(system, component).NowNs, ts1 = time.ts1 }, system, component));
                return;
            }
            var packet = (MAVLink.mavlink_command_long_t)message;
            if (packet.command == (ushort)MAVLink.MAV_CMD.REQUEST_MESSAGE)
            {
                Interlocked.Increment(ref Requests);
                if (!Silent && BaseStream.IsOpen)
                {
                    Arrive(() =>
                    {
                        if (packet.param1 == (float)MAVLink.MAVLINK_MSG_ID.SYS_STATUS) { Status(system, component); }
                        else { Report(packet.param1 == (float)MAVLink.MAVLINK_MSG_ID.RELAY_STATUS, system, component); }
                    });
                }
                return;
            }
            var command = new NativeCommand { Kind = (MAVLink.MAV_CMD)packet.command, System = packet.target_system,
                Component = packet.target_component, First = packet.param1, Second = packet.param2, Third = packet.param3,
                Fourth = packet.param4, Ack = true };
            OnDirect(command);
            if (!BaseStream.IsOpen) { return; }
            lock (Commands) { Commands.Add(command); Direct.Add(command); Wire.Add(command); }
            RaiseSent(command);
            AnswerLater(command, Send(command));
        }
        public static Task<bool> Lost => Task.FromException<bool>(new TimeoutException("Timeout on read"));
        public void setMountControl(byte system, byte component, double pitch, double roll, double yaw, bool coordinates) { }
    }
}
namespace MissionPlanner.Joystick
{
    public interface IMyJoystickState
    {
        int X { get; } int Y { get; } int Z { get; } int Rx { get; } int Ry { get; } int Rz { get; }
        int[] GetSlider(); bool[] GetButtons();
    }
    public sealed class JoystickBase : IDisposable
    {
        public static int Enumerations, Created;
        public static readonly System.Threading.ManualResetEventSlim Answer = new System.Threading.ManualResetEventSlim(true);
        public static IList<string> getDevices() { Enumerations++; Answer.Wait(); return new List<string> { "test" }; }
        public static JoystickBase Create(Func<MissionPlanner.MAVLinkInterface> connection) { Created++; return new JoystickBase(); }
        public bool AcquireJoystick(string device) => true;
        public IMyJoystickState GetCurrentState() => null;
        public void UnAcquireJoyStick() { }
        public void Dispose() { }
    }
}
namespace NOMAD.MissionPlanner
{
    public sealed partial class NOMADConfig
    {
        public JArray ActuatorDefinitions;
        public int GimbalMountMode = 2;
        public float JoystickGimbalMaxRateDegSec = 60;
        public string JoystickGimbalHorizontalAxis = "Yaw", JoystickGimbalVerticalAxis = "Pitch";
        public bool JoystickGimbalHorizontalInverted, JoystickGimbalVerticalInverted;
        public string SelectedVideoInputName = "";
        public IReadOnlyList<ServoGimbalAxis> SelectedGimbalAxes { get; set; }
        public JArray Inputs = new JArray();
        internal bool HasSameOutputSettings(NOMADConfig other) => JToken.DeepEquals(ActuatorDefinitions, other.ActuatorDefinitions);
    }
    // The first write of a termination that waits.
    internal static class TerminationController { internal static volatile bool FirstFrameWaits; }
    internal static class Guard
    {
        internal static void Notify(string name, Exception error) => throw error;
        internal static bool Try(string name, Action work, Action<string, Exception> failed) { work(); return true; }
    }
    public static class Log
    {
        public static void Warn(string text) { }
        public static void Error(string text) { }
        public static void Debug(string text) { }
    }
}

internal static partial class PayloadTests
{
    private static void Check(bool condition, string diagnostic)
    { if (!condition) { throw new Exception(diagnostic); } }
    private static JObject Definition(string id, string behavior, int channel, int safe = 1000, int confirmations = 0) =>
        new JObject { ["id"] = id, ["name"] = id, ["behavior"] = behavior, ["channel"] = channel,
            ["safe_pwm"] = safe, ["hazardous"] = confirmations >= 2, ["confirmation_count"] = confirmations,
            ["pulse_ms"] = 50, ["hold_ms"] = 50 };
    private static void EndPayloads()
    {
        var old = PayloadController.Current;
        PayloadController.Shutdown(); OutputController.Shutdown();
        // The end of the confirmation of an old position sets a lock.
        bool Waits(string status) => status.StartsWith("Position sent, not confirmed.") && !status.Contains("settings changed");
        Check(old == null || SpinWait.SpinUntil(() => !old.Definitions.Any(item => Waits(old.Status(item.Id))), 10000),
            "The confirmation of a position did not end");
    }
    private static (NOMADConfig Config, MissionPlanner.MAVLinkInterface Connection, PayloadController Owner) Reset(params JObject[] definitions)
    {
        EndPayloads();
        // The locks outlive a controller, and each fixture has the same aircraft.
        ((System.Collections.IDictionary)typeof(PayloadController).GetField("Locks", BindingFlags.Static | BindingFlags.NonPublic).GetValue(null)).Clear();
        var config = new NOMADConfig { ActuatorDefinitions = new JArray(definitions) };
        var connection = new MissionPlanner.MAVLinkInterface();
        MissionPlanner.MainV2.comPort = connection;
        OutputController.Initialize(config); PayloadController.ApplyProfile(config);
        return (config, connection, PayloadController.Current);
    }
    // The first payload is hazardous, so it needs a confirmed Safe before its first activation.
    private static (NOMADConfig Config, MissionPlanner.MAVLinkInterface Connection, PayloadController Owner) Hazardous(params JObject[] definitions)
    {
        var fixture = Reset(definitions);
        Check(Act(fixture.Owner, (string)definitions[0]["id"], "safe").Contains("Safe confirmed"), "The fixture has no confirmed Safe");
        fixture.Connection.Commands.Clear();
        return fixture;
    }
    private static string Act(PayloadController owner, string id, string operation, double? value = null) =>
        owner.ActAsync(id, operation, value).GetAwaiter().GetResult();
    private static void Wait(Task task)
    { Check(task.Wait(10000), "Native test deadline exceeded"); }
    private static void WaitCommands(MissionPlanner.MAVLinkInterface connection, int expected, string action)
    {
        Check(SpinWait.SpinUntil(() => { lock (connection.Commands) { return connection.Commands.Count >= expected; } }, 5000),
            action + " did not enter its native command helper");
        Check(connection.Commands.Count == expected, action + " emitted an unexpected extra native command");
    }
    private static void WaitReads(MissionPlanner.MAVLinkInterface connection, int expected, string action) =>
        Check(SpinWait.SpinUntil(() => Volatile.Read(ref connection.Reads) >= expected, 5000),
            action + " did not enter its native parameter helper");
    private static void BlockingNativeRequests()
    {
        foreach (string operation in new[] { "gimbal", "command", "read", "write" })
        {
            var fixture = Reset(Definition("servo", "ServoToggle", 8));
            var target = OutputController.CaptureTarget(fixture.Config);
            int caller = Thread.CurrentThread.ManagedThreadId;
            using (var entered = new ManualResetEventSlim())
            using (var release = new ManualResetEventSlim())
            {
                Action block = () =>
                {
                    Check(Thread.CurrentThread.ManagedThreadId != caller, "Native request ran on its caller thread");
                    entered.Set();
                    Check(release.Wait(5000), "Blocking native request was not released");
                };
                fixture.Connection.Send = command => { block(); return Task.FromResult(true); };
                fixture.Connection.Trim = () => { block(); return Task.FromResult(1500f); };
                fixture.Connection.Write = () => { block(); return Task.FromResult(true); };
                var watch = System.Diagnostics.Stopwatch.StartNew();
                Task pending = operation == "gimbal" ? (Task)OutputController.SendGimbalTargetAsync(2, 0, 0, 0,
                    OutputController.Generation, null) : operation == "command" ?
                    target.SendAsync(MAVLink.MAV_CMD.DO_SET_SERVO, 8, 1000) :
                    operation == "read" ? target.ReadParameterAsync("SERVO8_TRIM") :
                    target.WriteParameterAsync("SERVO8_TRIM", 1000, () => true);
                Check(watch.ElapsedMilliseconds < 500, "Native request blocked its caller before returning a Task");
                try
                {
                    Check(entered.Wait(2000), "Blocking native request did not enter");
                    var state = Task.Run(() => target.IsCurrent && target.NativeRequestBusy);
                    Check(state.Wait(500) && state.Result, "Native request blocked state reads or lost its reservation");
                    var gimbal = OutputController.SendGimbalTargetAsync(2, 0, 0, 0, OutputController.Generation, null);
                    Check(gimbal.Wait(500) && gimbal.Result.Outcome == GimbalRequestOutcome.Busy,
                        "Gimbal overlapped a pending native request");
                    bool payloadBusy = false;
                    try { target.SendAsync(MAVLink.MAV_CMD.DO_SET_SERVO, 8, 1000).GetAwaiter().GetResult(); }
                    catch (OutputController.NativeRequestBusyException) { payloadBusy = true; }
                    Check(payloadBusy, "Payload overlapped a pending native request");
                    OutputController.Shutdown();
                    OutputController.Initialize(fixture.Config);
                    var current = OutputController.CaptureTarget(fixture.Config);
                    Check(current.NativeRequestBusy, "Profile retirement cleared an unfinished native reservation");
                }
                finally { release.Set(); }
                Wait(pending);
                Check(!OutputController.CaptureTarget(fixture.Config).NativeRequestBusy,
                    "Completed native request retained its reservation");
            }
        }
    }
    private static void BusyActivationKeepsInputAvailable()
    {
        var fixture = Reset(Definition("servo", "ServoToggle", 8));
        fixture.Connection.giveComport = true;
        string busy = Act(fixture.Owner, "servo", "activate");
        Check(busy.Contains("busy") && !busy.Contains("uncertain") && fixture.Connection.Commands.Count == 0,
            "Known unsent native contention was reported as an uncertain activation");
        fixture.Connection.giveComport = false;
        Check(Act(fixture.Owner, "servo", "activate").Contains("Command confirmed") &&
            fixture.Connection.Commands.Count == 1, "Busy refusal required Safe before a fresh explicit activation");

        var pulse = Definition("pump", "RelayPulse", 1); pulse["pulse_ms"] = 1500;
        fixture = Reset(pulse, Definition("winch", "ServoBidirectional", 10, 1500));
        fixture.Connection.giveComport = true;
        Check(Act(fixture.Owner, "pump", "activate").Contains("busy") && fixture.Connection.Commands.Count == 0, "A pulse went out on a busy link");
        fixture.Connection.giveComport = false;
        Check(!PayloadController.HasPendingWork && Act(fixture.Owner, "winch", "positive").Contains("Command accepted") &&
            fixture.Connection.Commands.Count == 1 && fixture.Connection.Commands[0].Kind == MAVLink.MAV_CMD.DO_REPEAT_SERVO,
            "An unsent repeat retained the shared native repeat reservation");
        Act(fixture.Owner, "winch", "safe");
    }
    private static void BusyPositionRetriesFreshSamples()
    {
        foreach (bool hostBusy in new[] { true, false })
        {
            var fixture = Reset(Definition("position", "ServoPosition", 9, 1500));
            MapPosition(fixture.Config);
            var service = new NomadJoystickService(fixture.Config);
            Position(service, true, 0);
            Check(fixture.Connection.Commands.Count == 0, "A centered axis moved the payload at the start");
            Position(service, true, .5f);
            Check(fixture.Connection.Commands.Count == 1 && fixture.Connection.Commands[0].Second > 1500,
                "Busy position fixture did not establish its output");
            var held = new TaskCompletionSource<bool>();
            Task request = Task.CompletedTask;
            if (hostBusy) { fixture.Connection.giveComport = true; }
            else
            {
                fixture.Connection.Send = command => held.Task;
                request = OutputController.CaptureTarget(fixture.Config).SendAsync(MAVLink.MAV_CMD.DO_SET_SERVO, 8, 1000);
                WaitCommands(fixture.Connection, 2, "Held independent native request");
            }
            int before = fixture.Connection.Commands.Count;
            Position(service, true, 1);
            Check(fixture.Connection.Commands.Count == before,
                "Continuous HID position overlapped an independent native request");
            fixture.Connection.giveComport = false;
            fixture.Connection.Send = command => Task.FromResult(true);
            held.SetResult(true); Wait(request);
            Position(service, true, 1);
            Check(fixture.Connection.Commands.Count == before + 1 && fixture.Connection.Commands.Last().Second == 2000,
                "Unchanged fresh HID position did not resume after native contention cleared");
            Position(service, true, 1);
            Check(fixture.Connection.Commands.Count == before + 1, "Unchanged accepted HID position was duplicated");
            Act(fixture.Owner, "position", "safe");
            int afterSafe = fixture.Connection.Commands.Count;
            Position(service, true, 1);
            Check(fixture.Connection.Commands.Count == afterSafe && fixture.Connection.Commands.Last().Second == 1500,
                "Held HID position overrode an explicit UI Safe without fresh movement");
            Act(fixture.Owner, "position", "position", 0.25);
            int afterManual = fixture.Connection.Commands.Count;
            Position(service, true, 1);
            Check(fixture.Connection.Commands.Count == afterManual && fixture.Connection.Commands.Last().Second == 1250,
                "Held HID position overrode an explicit UI target without fresh movement");
            fixture.Connection.giveComport = true;
            string busy = fixture.Owner.ActAsync("position", "position", 1, "hid", "position_input").GetAwaiter().GetResult();
            Check(busy.Contains("busy") && fixture.Connection.Commands.Count == afterManual,
                "Busy admission race dispatched a position command");
            fixture.Connection.giveComport = false;
            // The Safe retired the axis, so it goes to its center first.
            Position(service, true, 0);
            afterManual = fixture.Connection.Commands.Count;
            Position(service, true, 1);
            Check(fixture.Connection.Commands.Count == afterManual + 1 && fixture.Connection.Commands.Last().Second == 2000,
                "Known busy HID admission remained cached after the native request finished");
            fixture.Connection.giveComport = true;
            fixture.Owner.ActAsync("position", "position", 1, "hid", "position_input").GetAwaiter().GetResult();
            fixture.Connection.giveComport = false;
            Act(fixture.Owner, "position", "safe");
            afterSafe = fixture.Connection.Commands.Count;
            Position(service, true, 1);
            Check(fixture.Connection.Commands.Count == afterSafe && fixture.Connection.Commands.Last().Second == 1500,
                "Explicit Safe did not retire a previously busy held HID position");
        }
    }
    private sealed class Sample : MissionPlanner.Joystick.IMyJoystickState
    {
        internal bool[] Buttons = new bool[6];
        internal int Raw = 32768;
        internal bool Broken;
        public int X => Broken ? throw new InvalidOperationException("Broken input") : Raw;
        public int Y => 32768; public int Z => 32768; public int Rx => 32768; public int Ry => 32768; public int Rz => 32768;
        public int[] GetSlider() => new[] { 32768, 32768 };
        public bool[] GetButtons() => Buttons;
    }
    private static void Map(NOMADConfig config, string action, string other = "")
    {
        config.Inputs = new JArray(JObject.FromObject(new InputBinding { Id = "test_input", Name = "Test", Device = "test",
            Enabled = true, Source = other == "" ? "Button" : "ButtonPair", Action = action, OtherAction = other }));
    }
    private static void MapPosition(NOMADConfig config)
    {
        config.Inputs = new JArray(JObject.FromObject(new InputBinding { Id = "position_input", Name = "Position", Device = "test",
            Enabled = true, Source = "Axis", Action = "position:position" }));
    }
    private static void Poll(NomadJoystickService service,
        IDictionary<string, MissionPlanner.Joystick.IMyJoystickState> samples, bool drain = true)
    {
        service.TranslateInputs(samples);
        if (!drain) { return; }
        Wait(PayloadController.Current.WaitForPendingAsync());
        var inflight = typeof(GimbalController).GetField("_inflight",
            System.Reflection.BindingFlags.Static | System.Reflection.BindingFlags.NonPublic);
        Check(SpinWait.SpinUntil(() => (int)inflight.GetValue(null) == 0, 5000),
            "HID gimbal request did not finish within its deadline");
    }
    private static void Buttons(NomadJoystickService service, bool[] buttons, bool drain = true) => Poll(service,
        new Dictionary<string, MissionPlanner.Joystick.IMyJoystickState> { ["test"] = buttons == null ? null :
            new Sample { Buttons = buttons } }, drain);
    private static void Position(NomadJoystickService service, bool valid, float value) => Poll(service,
        new Dictionary<string, MissionPlanner.Joystick.IMyJoystickState> { ["test"] = valid ?
            new Sample { Raw = (int)Math.Round((value + 1) * 32767.5) } : null });
    private static void InvalidDefinitions()
    {
        var valid = Definition("servo", "ServoToggle", 8);
        var cases = new List<JToken> { new JObject(), new JArray(1), new JArray(valid, valid.DeepClone()) };
        foreach (var mutation in new Action<JObject>[] {
            item => item["channel"] = "8", item => item["channel"] = 0, item => item["safe_pwm"] = 1500,
            item => item["pwm_max"] = 3000, item => item["pulse_ms"] = 1501,
            item => item["confirmation_count"] = 1.5, item => item["unknown"] = 1,
            item => { item["hazardous"] = true; item["confirmation_count"] = 0; } })
        { var item = (JObject)valid.DeepClone(); mutation(item); cases.Add(new JArray(item)); }
        foreach (var item in cases)
        {
            bool rejected = false;
            try { PayloadDefinition.Parse(item); } catch (Newtonsoft.Json.JsonException) { rejected = true; }
            Check(rejected, "Invalid typed/calibrated payload definition was accepted: " + item);
        }
        var duplicate = Definition("other", "ServoPosition", 8);
        bool duplicateRejected = false;
        try { PayloadDefinition.Parse(new JArray(valid, duplicate)); } catch { duplicateRejected = true; }
        Check(duplicateRejected, "Duplicate physical output was accepted");
    }
    private static void NativeMappings()
    {
        var fixture = Reset(Definition("servo", "ServoToggle", 8), Definition("position", "ServoPosition", 9, 1500),
            Definition("winch", "ServoBidirectional", 10, 1500), Definition("relay", "RelayToggle", 0), Definition("pump", "RelayPulse", 1));
        Act(fixture.Owner, "servo", "activate"); Act(fixture.Owner, "servo", "safe");
        Act(fixture.Owner, "position", "position", 0.25); Act(fixture.Owner, "relay", "activate");
        var winch = fixture.Owner.ActAsync("winch", "negative");
        WaitCommands(fixture.Connection, 5, "Servo repeat");
        Act(fixture.Owner, "pump", "activate");
        Check(fixture.Connection.Commands.Count == 5, "A second native repeat overwrote the global slot");
        Wait(winch);
        var commands = fixture.Connection.Commands;
        Check(commands.Count == 5 && commands[0].Kind == MAVLink.MAV_CMD.DO_SET_SERVO && commands[0].Second == 2000 &&
            commands[1].Second == 1000 && commands[2].Second == 1250 && commands[3].Kind == MAVLink.MAV_CMD.DO_SET_RELAY &&
            commands[3].First == 0 && commands[3].Second == 1, "Native SET/calibration mapping changed");
        Check(fixture.Connection.Reads == 1 && fixture.Connection.Parameter == "SERVO10_TRIM" && fixture.Connection.TrimSystem == 4 &&
            fixture.Connection.TrimComponent == 2 && commands[4].Kind == MAVLink.MAV_CMD.DO_REPEAT_SERVO && commands[4].Second == 1000 &&
            commands[4].Third == 1 && Math.Abs(commands[4].Fourth - 0.1f) < 0.0001, "Explicit trim query/repeat servo mapping changed");
        Act(fixture.Owner, "winch", "safe"); Act(fixture.Owner, "pump", "activate");
        Check(commands.Count == 8 && commands[6].Kind == MAVLink.MAV_CMD.DO_SET_RELAY && commands[6].Second == 0 &&
            commands[7].Kind == MAVLink.MAV_CMD.DO_REPEAT_RELAY && commands[7].Second == 1 && Math.Abs(commands[7].Third - 0.1f) < 0.0001 &&
            commands.All(command => command.System == 4 && command.Component == 2 && command.Ack), "Relay OFF/repeat units or native ACK policy changed");
        Act(fixture.Owner, "pump", "safe");
        Check(Act(fixture.Owner, "position", "position", double.NaN).Contains("Invalid") && commands.Count == 9,
            "Invalid normalized position emitted a native command");
    }
    private static void TrimAndTargetFences()
    {
        var fixture = Reset(Definition("winch", "ServoBidirectional", 10, 1500));
        fixture.Connection.Trim = () => Task.FromResult(1400f);
        Check(Act(fixture.Owner, "winch", "positive").Contains("TRIM") && fixture.Connection.Commands.Count == 0,
            "Mismatched native trim energized a timed servo");
        var held = new TaskCompletionSource<float>(); fixture.Connection.Trim = () => held.Task;
        var pending = fixture.Owner.ActAsync("winch", "positive");
        WaitReads(fixture.Connection, 2, "Held calibration query");
        fixture.Connection.sysidcurrent = 12;
        held.SetResult(1500); Wait(pending);
        Check(fixture.Connection.Commands.Count == 0, "Calibration query retargeted changed aircraft");
    }
    private static void StopAndFaults()
    {
        var fixture = Reset(Definition("pump", "RelayPulse", 1));
        OutputController.SendGimbalTargetAsync(2, 0, 0, 0, OutputController.Generation, null).GetAwaiter().GetResult();
        fixture.Connection.Commands.Clear();
        var held = new TaskCompletionSource<bool>();
        fixture.Connection.Send = command => command.Kind == MAVLink.MAV_CMD.DO_REPEAT_RELAY ? held.Task : Task.FromResult(true);
        var pending = fixture.Owner.ActAsync("pump", "activate");
        WaitCommands(fixture.Connection, 2, "Held relay repeat");
        Check(PayloadController.HasPendingWork, "Settings could retire an unfinished activation");
        var safe = fixture.Owner.ActAsync("pump", "safe");
        Wait(pending); Wait(safe);
        Check(fixture.Connection.Commands.Count == 3 && fixture.Connection.Commands[2].Kind == MAVLink.MAV_CMD.DO_SET_RELAY &&
            fixture.Connection.Commands[2].Second == 0, "Stop did not follow the held repeat with one Safe");
        fixture.Connection.Send = command => IsRepeat(command) ? throw new TimeoutException("injected timeout") : Task.FromResult(true);
        Check(Act(fixture.Owner, "pump", "activate").Contains("uncertain"), "A pulse with a failed write has a certain outcome");
        int count = fixture.Connection.Commands.Count;
        Act(fixture.Owner, "pump", "activate");
        Check(fixture.Connection.Commands.Count == count, "Uncertain output was automatically replayed");
        fixture.Connection.Send = command => Task.FromResult(true); Act(fixture.Owner, "pump", "safe");
    }
    private static void SequentialSafeDrain()
    {
        var fixture = Reset(Definition("first", "ServoToggle", 8), Definition("second", "ServoToggle", 9));
        Act(fixture.Owner, "first", "activate"); Act(fixture.Owner, "second", "activate");
        var held = new TaskCompletionSource<bool>();
        fixture.Connection.Send = command => command.First == 8 ? held.Task : Task.FromResult(true);
        var first = fixture.Owner.ActAsync("first", "safe");
        WaitCommands(fixture.Connection, 3, "First held Safe");
        var second = fixture.Owner.ActAsync("second", "safe");
        var drain = fixture.Owner.WaitForPendingAsync(10000);
        Check(!drain.IsCompleted && PayloadController.HasPendingWork,
            "Settings safe-drain returned before all original-target safe commands");
        held.SetResult(true); Wait(first); Wait(second); Wait(drain);
        OutputController.Initialize(new NOMADConfig());
        Check(first.Result.Contains("Safe confirmed") && second.Result.Contains("Safe confirmed") && Last(fixture.Connection, 9).Ack &&
            fixture.Connection.Commands.Skip(2).All(command => command.System == 4 && command.Second == 1000),
            "A queued Safe was retired before settings finished the original context");
    }
    private static void ConfirmationAndHid()
    {
        int apart = System.Windows.Forms.SystemInformation.DoubleClickTime + 20;
        var fixture = Hazardous(Definition("release", "ServoToggle", 8, confirmations: 2));
        Map(fixture.Config, "release:activate");
        var service = new NomadJoystickService(fixture.Config);
        Buttons(service, new[] { true, false, false, false, false, false });
        Buttons(service, new[] { true, false, false, false, false, false });
        Check(fixture.Connection.Commands.Count == 0, "Initially held HID activated payload");
        Buttons(service, new bool[6]);
        Buttons(service, new[] { true, false, false, false, false, false });
        Check(fixture.Connection.Commands.Count == 0, "Hazardous action ignored confirmation count");
        // The switch bounces at its release, directly after the press or after a long one.
        foreach (int hold in new[] { 0, apart })
        {
            Thread.Sleep(hold);
            long now = System.Diagnostics.Stopwatch.GetTimestamp(); PayloadController.Clock = () => now;
            try { Buttons(service, new bool[6]); Buttons(service, new[] { true, false, false, false, false, false }); }
            finally { PayloadController.Clock = System.Diagnostics.Stopwatch.GetTimestamp; }
            Check(fixture.Connection.Commands.Count == 0 && fixture.Owner.Status("release").Contains("did not count"),
                "A bounce of a joystick switch after " + hold + " ms was a second confirmation: " + fixture.Owner.Status("release"));
        }
        Buttons(service, new bool[6]); Thread.Sleep(apart);
        Buttons(service, new[] { true, false, false, false, false, false });
        Check(fixture.Connection.Commands.Count == 1, "Distinct neutral-separated HID confirmations failed");
        Buttons(service, null);
        Check(fixture.Connection.Commands.Count == 2 && fixture.Connection.Commands[1].Second == 1000,
            "HID loss did not request safe");
        fixture = Reset(Definition("servo", "ServoToggle", 8));
        Check(Act(fixture.Owner, "servo", "toggle").Contains("unknown") && fixture.Connection.Commands.Count == 0,
            "Unknown toggle inferred activation after restart");
        Act(fixture.Owner, "servo", "safe"); Act(fixture.Owner, "servo", "toggle"); Act(fixture.Owner, "servo", "toggle");
        Check(fixture.Connection.Commands.Select(command => command.Second).SequenceEqual(new[] { 1000f, 2000f, 1000f }),
            "Saved toggle mapping lost ACK-backed commanded state");
        fixture = Reset(Definition("position", "ServoPosition", 9, 1500));
        MapPosition(fixture.Config);
        service = new NomadJoystickService(fixture.Config);
        Position(service, true, 1); Position(service, false, 0); Position(service, true, 1);
        Check(fixture.Connection.Commands.Count == 0, "Invalid/held position input bypassed center fence");
        Position(service, true, 0); Position(service, true, 1);
        Check(fixture.Connection.Commands.Count == 1 && fixture.Connection.Commands.Last().Second == 2000,
            "Centered fresh continuous HID input failed");
        fixture.Connection.Select();
        Position(service, true, 1);
        Check(fixture.Connection.Commands.Count == 1, "Held continuous axis crossed selected-aircraft generation");
        var release = Definition("release", "ServoToggle", 8, confirmations: 2);
        release["confirmation_window_ms"] = 2 * apart;
        fixture = Hazardous(release);
        Act(fixture.Owner, "release", "activate"); Thread.Sleep(2 * apart + 20);
        Act(fixture.Owner, "release", "activate");
        Check(fixture.Connection.Commands.Count == 0, "Expired confirmation was reused");
        long first = System.Diagnostics.Stopwatch.GetTimestamp(); PayloadController.Clock = () => first;
        string fast = Act(fixture.Owner, "release", "activate");
        PayloadController.Clock = System.Diagnostics.Stopwatch.GetTimestamp;
        Check(fast.Contains("did not count") && fixture.Connection.Commands.Count == 0,
            "Two presses in the double-click time were two confirmations");
        Thread.Sleep(apart); Act(fixture.Owner, "release", "activate");
        Check(fixture.Connection.Commands.Count == 1, "Fresh confirmation sequence did not activate once");
        fixture = Reset(Definition("first", "ServoToggle", 8), Definition("second", "ServoToggle", 9));
        Map(fixture.Config, "first:activate", "second:activate");
        service = new NomadJoystickService(fixture.Config);
        Buttons(service, new bool[6]);
        Buttons(service, new[] { true, true, false, false, false, false });
        WaitSafes(fixture);
        Check(fixture.Connection.Commands.All(command => command.Second == 1000),
            "Contradictory switch pair activated its different outputs instead of safe");
    }
    // Each Safe ends by itself.
    private static void WaitSafes((NOMADConfig Config, MissionPlanner.MAVLinkInterface Connection, PayloadController Owner) fixture)
    {
        WaitStatus(fixture.Owner, "first", "Safe confirmed"); WaitStatus(fixture.Owner, "second", "Safe confirmed");
    }
    private static void ConflictSafetySurvivesNewInput()
    {
        var fixture = Reset(Definition("first", "ServoToggle", 8), Definition("second", "ServoToggle", 9));
        Act(fixture.Owner, "first", "activate");
        Act(fixture.Owner, "second", "activate");
        Map(fixture.Config, "first:activate", "second:activate");
        var service = new NomadJoystickService(fixture.Config);
        Buttons(service, new bool[6]);
        var held = new TaskCompletionSource<bool>();
        fixture.Connection.Send = command => held.Task;
        Buttons(service, new[] { true, true, false, false, false, false }, false);
        var drain = fixture.Owner.WaitForPendingAsync(10000);
        WaitCommands(fixture.Connection, 4, "The two Safes of the conflict");
        Check(!drain.IsCompleted, "The Safes were not held");
        Buttons(service, new bool[6], false);
        held.SetResult(true);
        Wait(drain); WaitSafes(fixture);
        Check(fixture.Connection.Commands.Skip(2).All(command => command.Second == 1000 && command.System == 4),
            "Input revision change discarded the second original-target Safe");
    }
    private static void RepeatSurvivesRetirement()
    {
        var winch = Definition("winch", "ServoBidirectional", 10, 1500); winch["hold_ms"] = 1000;
        var fixture = Reset(winch);
        var held = new TaskCompletionSource<bool>(); fixture.Connection.Send = command => held.Task;
        var pending = fixture.Owner.ActAsync("winch", "positive");
        WaitCommands(fixture.Connection, 1, "Retired native repeat");
        var next = Reset(Definition("pump", "RelayPulse", 1));
        // The aircraft can still do the repeat of the old owner for its hold time, 1 s here.
        Act(next.Owner, "pump", "activate");
        Check(next.Connection.Commands.Count == 0, "New owner overwrote retired pending native repeat");
        Wait(pending);
        Thread.Sleep(1100);
        Act(next.Owner, "pump", "activate");
        Check(next.Connection.Commands.Count == 2, "Expired native repeat reservation never released");
        Act(next.Owner, "pump", "safe");
    }
    private static void MixedBatchRetiresAcrossAircraftChange()
    {
        foreach (string retirement in new[] { "selection", "disconnect", "input" })
        {
            var fixture = Reset(Definition("first", "ServoToggle", 8), Definition("second", "ServoToggle", 9));
            Act(fixture.Owner, "first", "activate");
            Map(fixture.Config, "first:safe");
            fixture.Config.Inputs.Add(JObject.FromObject(new InputBinding { Id = "second_input", Name = "Second", Device = "test", Enabled = true, Button = 2, Action = "second:activate" }));
            var service = new NomadJoystickService(fixture.Config);
            Buttons(service, new bool[6]);
            var held = new TaskCompletionSource<bool>();
            fixture.Connection.Send = command => command.First == 8 ? held.Task : Task.FromResult(true);
            var flags = System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic;
            long revision = (long)typeof(NomadJoystickService).GetField("_inputRevision", flags).GetValue(service);
            var events = new List<(string Id, string Operation, string Input)> { ("first", "safe", "test_input"), ("second", "activate", "second_input") };
            var batch = (Task)typeof(NomadJoystickService).GetMethod("SendPayloadEvents", flags)
                .Invoke(service, new object[] { events, revision });
            WaitCommands(fixture.Connection, 2, "Mixed HID batch Safe");
            Check(!batch.IsCompleted && fixture.Connection.Commands.Count == 2, "Mixed HID batch did not pause at native Safe");
            if (retirement == "disconnect") { fixture.Connection.Close(); }
            else if (retirement == "selection") { fixture.Connection.sysidcurrent = 12; }
            else { Buttons(service, new[] { true, false, false, false, false, false }, false); }
            // No HID poll occurs here: its input revision still belongs to the retired aircraft.
            held.SetResult(true);
            Wait(batch);
            Check(fixture.Connection.Commands.Count == 2 && fixture.Connection.Commands.All(command => command.First == 8 && command.System == 4),
                "Old mixed HID batch activated an output after " + retirement);
        }
    }
    private static void NamedInputSafety()
    {
        var fixture = Hazardous(Definition("first", "ServoToggle", 8, confirmations: 2), Definition("second", "ServoToggle", 9));
        Map(fixture.Config, "first:activate");
        Check(fixture.Owner.ActAsync("second", "activate", source: "hid", inputId: "test_input").Result.Contains("Invalid input") &&
            fixture.Owner.ActAsync("first", "negative", source: "hid", inputId: "test_input").Result.Contains("Invalid input") &&
            fixture.Connection.Commands.Count == 0, "Known binding authorized the wrong payload or operation");
        var binding = InputBinding.Parse(fixture.Config.Inputs)[0];
        var second = JObject.FromObject(binding); second["Id"] = "other_input"; second["Button"] = 1;
        fixture.Config.Inputs.Add(second);
        var service = new NomadJoystickService(fixture.Config);
        Buttons(service, new bool[6]); Buttons(service, new[] { true, false, false, false, false, false });
        Buttons(service, new bool[6]); Buttons(service, new[] { false, true, false, false, false, false });
        Check(fixture.Connection.Commands.Count == 0, "Different stable identities combined their confirmations");
        Buttons(service, new bool[6]);
        var first = fixture.Config.Inputs[0]; fixture.Config.Inputs.RemoveAt(0); fixture.Config.Inputs.Add(first);
        Thread.Sleep(System.Windows.Forms.SystemInformation.DoubleClickTime + 20);
        Buttons(service, new[] { false, true, false, false, false, false });
        Check(fixture.Connection.Commands.Count == 1, "Reordering lost the same binding's neutral-separated confirmation: " + fixture.Connection.Commands.Count + " " + fixture.Owner.Status("first"));
        Buttons(service, null); Buttons(service, new[] { false, true, false, false, false, false });
        Check(fixture.Connection.Commands.Count == 2, "Held reconnect activated without neutral");
        Check(NomadJoystickService.ResolveDeviceName("test", new[] { "test", "TEST" }) == null &&
            NomadJoystickService.ResolveDeviceName("missing", new[] { "test" }) == null, "Ambiguous or missing device was substituted");
        var state = new InputControlState();
        binding.Source = "AxisSwitch3"; binding.Action = "first:activate"; binding.OtherAction = "second:safe";
        Check(state.Sample(binding, new Sample { Raw = 65535 }) && !state.Ready, "Held three-position endpoint armed input");
        state.Sample(binding, new Sample()); state.Sample(binding, new Sample { Raw = 65535 });
        Check(state.Ready && state.Direction == 1, "Center did not unlock three-position switch");
        state.Sample(binding, new Sample { Raw = 0 });
        Check(!state.Ready, "Skipped axis center was accepted as neutral");
        state.Sample(binding, new Sample()); state.Sample(binding, new Sample { Raw = 65535 });
        state.Sample(binding, new Sample { Raw = 47000 });
        Check(state.Direction == 1 && !state.Changed, "Axis threshold jitter retriggered endpoint");
        binding.Source = "AxisSwitch2"; state.Reset();
        state.Sample(binding, new Sample { Raw = 65535 }); Check(!state.Ready, "Held two-position axis armed input");
        state.Sample(binding, new Sample { Raw = 0 }); state.Sample(binding, new Sample { Raw = 65535 });
        Check(state.Ready && state.Direction == 1, "Two-position inactive endpoint did not arm fresh edge");
        binding.Invert = true; state.Reset(); state.Sample(binding, new Sample { Raw = 65535 }); state.Sample(binding, new Sample { Raw = 0 });
        Check(state.Ready && state.Direction == 1, "Inverted two-position endpoint did not work");
        Check(NomadJoystickService.TryReadAxisNorm(new Sample { Raw = 32767 }, "X", false, 0, out float midpoint) && midpoint == 0 &&
            NomadJoystickService.TryReadAxisNorm(new Sample { Raw = 32768 }, "X", false, 0, out midpoint) && midpoint == 0,
            "Unsigned axis midpoint lost zero-deadzone center");
        long now = System.Diagnostics.Stopwatch.GetTimestamp();
        var listen = new InputListenState(now);
        listen.Sample(new Sample { Buttons = new[] { true, false } }, false, now);
        listen.Sample(new Sample { Buttons = new[] { true, false }, Raw = 33000 }, false, now);
        Check(listen.Active && fixture.Connection.Commands.Count == 2, "Held/noisy Listen input dispatched or captured");
        listen.Sample(new Sample { Buttons = new[] { false, false } }, false, now);
        listen.Sample(new Sample { Buttons = new[] { true, false } }, false, now);
        Check(!listen.Active && listen.Button == 0 && fixture.Connection.Commands.Count == 2, "Fresh Listen press failed or dispatched output");
        listen = new InputListenState(now); listen.Sample(new Sample(), false, now); listen.Sample(new Sample { Raw = 65535 }, false, now);
        Check(!listen.Active && listen.Axis == "X", "Generic Listen failed to detect an axis without choosing its type");
        listen = new InputListenState(now); listen.Sample(new Sample(), false, now); listen.Sample(new Sample { Raw = 65535 }, true, now);
        Check(!listen.Active && listen.Axis == null && listen.Button == null, "New connection did not retire capture before detection");
        listen = new InputListenState(now);
        listen.Sample(new Sample(), false, now + 14 * System.Diagnostics.Stopwatch.Frequency);
        Check(listen.Active, "Listen stopped before its fifteen-second deadline");
        listen.Sample(new Sample(), false, now + 15 * System.Diagnostics.Stopwatch.Frequency);
        Check(!listen.Active, "Listen deadline did not retire capture");
        listen = new InputListenState(now); listen.Sample(null, false, now);
        Check(!listen.Active, "Device loss did not retire capture");
        string broken = null;
        try { new InputListenState(now).Sample(new Sample { Broken = true }, false, now); }
        catch (InvalidOperationException error) { broken = error.Message; }
        Check(broken == "Broken input", "Listen hid an unexpected error: " + broken);
        // An axis that fails during its hold must put its payload in Safe.
        fixture = Reset(Definition("first", "ServoToggle", 8));
        fixture.Config.Inputs = new JArray(JObject.FromObject(new InputBinding { Id = "switch", Name = "Switch", Device = "test",
            Enabled = true, Source = "AxisSwitch2", Axis = "X", Action = "first:activate" }));
        service = new NomadJoystickService(fixture.Config);
        void Switch(Sample sample) => Poll(service,
            new Dictionary<string, MissionPlanner.Joystick.IMyJoystickState> { ["test"] = sample });
        Switch(new Sample { Raw = 0 }); Switch(new Sample { Raw = 65535 });
        Check(fixture.Connection.Commands.Count == 1 && fixture.Connection.Commands[0].Second == 2000, "The switch did not activate");
        Switch(new Sample { Broken = true });
        Check(fixture.Connection.Commands.Count == 2 && fixture.Connection.Commands[1].Second == 1000,
            "A broken axis did not put its payload in Safe: " + fixture.Connection.Commands.Count + " commands");
        fixture = Reset(Definition("gimbal", "ServoToggle", 8)); Map(fixture.Config, "gimbal:activate");
        service = new NomadJoystickService(fixture.Config); Buttons(service, new bool[6]); Buttons(service, new[] { true, false, false, false, false, false });
        Check(fixture.Connection.Commands.Count == 1, "Payload named gimbal could not be bound");
        fixture = Reset(Definition("first", "ServoToggle", 8));
        fixture.Config.Inputs = new JArray(JObject.FromObject(new InputBinding { Id = "pitch", Name = "Pitch", Device = "test", Enabled = true,
            Source = "Axis", Action = "gimbal:pitch" }));
        service = new NomadJoystickService(fixture.Config); Known();
        Position(service, true, 1); Check(GimbalController.TargetPitchDeg == 0, "Held gimbal axis moved before center");
        Position(service, true, 0); Position(service, true, 1); Check(GimbalController.TargetPitchDeg > 0, "Centered gimbal axis did not move");
        float target = GimbalController.TargetPitchDeg; fixture.Connection.Select(); Position(service, true, 1);
        Check(GimbalController.TargetPitchDeg == target, "Held gimbal crossed generation");
    }
    private static void MixedInputArbitration()
    {
        var fixture = Reset(Definition("position", "ServoPosition", 9, 1500));
        MapPosition(fixture.Config);
        fixture.Config.Inputs.Add(JObject.FromObject(new InputBinding { Id = "safe", Name = "Safe", Device = "test", Enabled = true,
            Button = 0, Action = "position:safe" }));
        var service = new NomadJoystickService(fixture.Config);
        Position(service, true, 0); fixture.Connection.Commands.Clear();
        Poll(service, new Dictionary<string, MissionPlanner.Joystick.IMyJoystickState> { ["test"] = new Sample { Raw = 65535, Buttons = new[] { true, false } } });
        Check(fixture.Connection.Commands.Count == 1 && fixture.Connection.Commands[0].Second == 1500,
            "Same-sample position dispatched before its opposing Safe");
        foreach (int raw in new[] { 50000, 32768, 0, 32768, 65535 })
        {
            Poll(service, new Dictionary<string, MissionPlanner.Joystick.IMyJoystickState> { ["test"] = new Sample { Raw = raw, Buttons = new[] { true, false } } });
        }
        Check(fixture.Connection.Commands.All(command => command.Second == 1500), "Changing axis overrode a held Safe");
        fixture = Reset(Definition("position", "ServoPosition", 9, 1500)); MapPosition(fixture.Config);
        fixture.Config.Inputs.Add(JObject.FromObject(new InputBinding { Id = "axis2", Name = "Second axis", Device = "other", Enabled = true,
            Source = "Axis", Action = "position:position" }));
        service = new NomadJoystickService(fixture.Config);
        var both = new Dictionary<string, MissionPlanner.Joystick.IMyJoystickState> { ["test"] = new Sample(), ["other"] = new Sample() };
        Poll(service, both); both["test"] = new Sample { Raw = 65535 }; both["other"] = new Sample { Raw = 0 }; Poll(service, both);
        Check(fixture.Connection.Commands.Count == 1 && fixture.Connection.Commands[0].Second == 1500,
            "Two continuous inputs dispatched position instead of conflict Safe");
        fixture = Reset(Definition("winch", "ServoBidirectional", 10, 1500)); Map(fixture.Config, "winch:positive");
        fixture.Config.Inputs.Add(JObject.FromObject(new InputBinding { Id = "pitch", Name = "Pitch", Device = "test", Enabled = true,
            Source = "Axis", Action = "gimbal:pitch" }));
        var trim = new TaskCompletionSource<float>(); fixture.Connection.Trim = () => trim.Task;
        service = new NomadJoystickService(fixture.Config); Buttons(service, new bool[6]);
        Buttons(service, new[] { true, false, false, false, false, false }, false);
        var pending = fixture.Owner.WaitForPendingAsync(); Check(!pending.IsCompleted, "Delayed trim fixture was not pending");
        WaitReads(fixture.Connection, 1, "Mixed gimbal/payload calibration"); Known();
        Poll(service, new Dictionary<string, MissionPlanner.Joystick.IMyJoystickState> { ["test"] = new Sample { Raw = 65535, Buttons = new[] { true, false, false, false, false, false } } }, false);
        trim.SetResult(1500); Wait(pending);
        Check(fixture.Connection.Commands.Any(command => command.Kind == MAVLink.MAV_CMD.DO_REPEAT_SERVO),
            "Unrelated gimbal movement retired a legitimate pending payload action");
        Act(fixture.Owner, "winch", "safe");
        fixture = Reset(Definition("first", "ServoToggle", 8));
        fixture.Config.Inputs = new JArray(JObject.FromObject(new InputBinding { Id = "pitch", Name = "Pitch", Device = "test", Enabled = true,
            Source = "Axis", Action = "gimbal:pitch" }), JObject.FromObject(new InputBinding { Id = "roll", Name = "Roll", Device = "other", Enabled = true,
            Source = "Axis", Action = "gimbal:roll" }));
        service = new NomadJoystickService(fixture.Config); Known();
        both = new Dictionary<string, MissionPlanner.Joystick.IMyJoystickState> { ["test"] = new Sample(), ["other"] = null };
        Poll(service, both); both["test"] = new Sample { Raw = 65535 }; Poll(service, both);
        Check(GimbalController.TargetPitchDeg == 0, "One valid gimbal axis moved while the other was missing");
        both["test"] = new Sample(); both["other"] = new Sample { Raw = 65535 }; Poll(service, both);
        both["test"] = new Sample { Raw = 65535 }; Poll(service, both);
        Check(GimbalController.TargetPitchDeg == 0 && GimbalController.TargetRollDeg == 0, "One fresh gimbal center bypassed joint center");
        both["test"] = new Sample(); both["other"] = new Sample(); Poll(service, both);
        both["test"] = new Sample { Raw = 65535 }; Poll(service, both);
        Check(GimbalController.TargetPitchDeg > 0, "Joint centered gimbal axes failed to move");
        float target = GimbalController.TargetPitchDeg;
        OutputController.Initialize(new NOMADConfig()); Poll(service, both);
        Check(GimbalController.TargetPitchDeg == target, "Retired service profile continued gimbal movement");
    }
    private static void PreflightTestShowsInputsWithoutActing()
    {
        var fixture = Reset(Definition("light", "ServoToggle", 8)); Map(fixture.Config, "light:activate");
        var service = new NomadJoystickService(fixture.Config);
        bool armed = false;
        Dictionary<string, MissionPlanner.Joystick.IMyJoystickState> Pressed(bool on) =>
            new Dictionary<string, MissionPlanner.Joystick.IMyJoystickState> { ["test"] = new Sample { Buttons = new[] { on, false } } };
        void Tick(bool on) { var samples = Pressed(on); if (!service.ObserveTest(samples)) { Poll(service, samples); } }
        Tick(false); fixture.Connection.Commands.Clear();
        var test = new GroundInputTest(fixture.Config, () => armed, action => "Light");
        NomadJoystickService.Test = test;
        try
        {
            var item = test.Items.Single();
            Check(item.Problem && !item.Passed, "An input passed before its device was found");
            Tick(false); Check(!item.Problem && !item.Passed && item.State == "Off", "A released button was not shown as off");
            Tick(true); Wait(PayloadController.Current.WaitForPendingAsync());
            Check(item.Passed && item.Active && item.State == "Light", "A pressed button did not light up with its action");
            Check(fixture.Connection.Commands.Count == 0, "The preflight test moved a payload");
            NomadJoystickService.Test = null; Tick(true);
            Check(fixture.Connection.Commands.Count == 0, "A button held at the end of the test acted without a release");
            Tick(false); Tick(true);
            Check(fixture.Connection.Commands.Count > 0, "The button did not work again after the test");
            fixture.Connection.Commands.Clear(); NomadJoystickService.Test = test; armed = true;
            Tick(false); Tick(true);
            Check(fixture.Connection.Commands.Count > 0, "The test blocked a control on an armed aircraft");
            Check(item.Active && item.State == "Light", "The page did not show a control on an armed aircraft");
            Tick(false); Check(!item.Active && item.State == "Off", "The page did not show the release on an armed aircraft");
            armed = false; Tick(false); Tick(false); service.ObserveTest(Pressed(false)); armed = true; Tick(false); Tick(true); armed = false;
            fixture.Connection.Commands.Clear(); Tick(true); Wait(PayloadController.Current.WaitForPendingAsync());
            Check(fixture.Connection.Commands.Count > 0 && fixture.Connection.Commands.All(command => command.Second == 1000), "A held control did not go to Safe when the test took it");
            // The operator turned the payload on and released the button. The test starts, then the joystick is lost.
            foreach (bool unload in new[] { false, true })
            {
                NomadJoystickService.Test = null; Tick(false); Tick(true); Tick(false); Wait(PayloadController.Current.WaitForPendingAsync());
                fixture.Connection.Commands.Clear(); NomadJoystickService.Test = test; Tick(false); Tick(false);
                Check(fixture.Connection.Commands.Count == 0, "The start of the test moved a payload that no control holds");
                if (unload) { service.Stop(); }
                else { Check(service.ObserveTest(new Dictionary<string, MissionPlanner.Joystick.IMyJoystickState>()), "The test stopped with the joystick"); }
                Wait(PayloadController.Current.WaitForPendingAsync());
                Check(fixture.Connection.Commands.Count == 1 && fixture.Connection.Commands[0].Second == 1000,
                    "A payload did not go to Safe when the joystick " + (unload ? "stopped" : "was lost") + " during the test");
            }
            fixture.Connection.Commands.Clear();
            NomadJoystickService.Test = new GroundInputTest(new NOMADConfig(), () => false, action => action);
            Tick(false); Tick(true);
            Check(fixture.Connection.Commands.Count > 0, "A test for a different profile blocked this profile");
        }
        finally { NomadJoystickService.Test = null; }

        fixture = Reset(Definition("position", "ServoPosition", 9, 1000)); MapPosition(fixture.Config);
        service = new NomadJoystickService(fixture.Config);
        Position(service, true, 0); Position(service, true, 1); Position(service, true, 0);
        Act(fixture.Owner, "position", "safe"); fixture.Connection.Commands.Clear();
        test = new GroundInputTest(fixture.Config, () => false, action => action); NomadJoystickService.Test = test;
        try
        {
            void Move(float value)
            {
                var samples = new Dictionary<string, MissionPlanner.Joystick.IMyJoystickState> { ["test"] = new Sample { Raw = (int)Math.Round((value + 1) * 32767.5) } };
                if (!service.ObserveTest(samples)) { Poll(service, samples); }
            }
            Move(0); Move(1); Check(!test.Items.Single().Passed, "One end of an axis passed"); Move(-1); Move(0);
            Check(test.Items.Single().Passed, "Both ends of an axis did not pass");
            NomadJoystickService.Test = null; Move(0); Move(0);
            Check(fixture.Connection.Commands.Count == 0, "A centered axis moved its payload when the test stopped");
            Poll(service, new Dictionary<string, MissionPlanner.Joystick.IMyJoystickState>()); Wait(PayloadController.Current.WaitForPendingAsync());
            Check(fixture.Connection.Commands.Count == 1 && fixture.Connection.Commands[0].Second == 1000,
                "A device that was lost after the test did not send Safe");
            fixture.Connection.Commands.Clear(); Move(0); fixture.Connection.Commands.Clear();
            Move(1); Check(fixture.Connection.Commands.Count == 1, "The axis did not work after the test");
        }
        finally { NomadJoystickService.Test = null; }
        var toggle = new NOMADConfig { Inputs = new JArray(JObject.FromObject(new InputBinding { Id = "switch", Name = "Switch", Device = "test",
            Enabled = true, Source = "AxisSwitch2", Action = "light:activate" })) };
        test = new GroundInputTest(toggle, () => false, action => action);
        foreach (int raw in new[] { 32768, 65535 })
        { test.Observe(new Dictionary<string, MissionPlanner.Joystick.IMyJoystickState> { ["test"] = new Sample { Raw = raw } }); }
        Check(!test.Items.Single().Passed, "A switch passed without its low end");
        test.Observe(new Dictionary<string, MissionPlanner.Joystick.IMyJoystickState> { ["test"] = new Sample { Raw = 0 } });
        Check(test.Items.Single().Passed, "A switch did not pass after both ends");
    }
    private static void NomadActionsRunOncePerPress()
    {
        var fixture = Reset(Definition("light", "ServoToggle", 8));
        InputBinding Bind(string id, string source, string action, string other = "", int button = 0) => new InputBinding { Id = id, Name = id,
            Device = "test", Enabled = true, Source = source, Button = button, OtherButton = button + 1, Action = action, OtherAction = other };
        void Use(params InputBinding[] bindings) { fixture.Config.Inputs = new JArray(bindings.Select(JObject.FromObject)); }
        var ran = new List<string>();
        NomadActions.Run = (action, on) => ran.Add(action.Substring(6) + (on == null ? "" : on.Value ? "+" : "-"));
        try
        {
            string Take() { string result = string.Join(" ", ran); ran.Clear(); return result; }
            Use(Bind("detect", "Button", "nomad:detect"), Bind("pair", "ButtonPair", "nomad:center", "nomad:stop", 1), Bind("light", "Button", "light:activate", "", 3));
            var service = new NomadJoystickService(fixture.Config);
            void Send(params int[] pressed) => Buttons(service, Enumerable.Range(0, 6).Select(pressed.Contains).ToArray());
            Send(0); Send(0); Check(Take() == "", "A button that was held at the start ran an action");
            Send(); fixture.Connection.Commands.Clear(); Send(0); Send(0); Send();
            Check(Take() == "detect", "One press did not run its action exactly once");
            Send(1); Send(); Send(2); Send(); Check(Take() == "center stop", "A button pair did not run its two actions");
            Send(1); Take(); Send(1, 2); Check(Take() == "stop", "Stop did not win against the button beside it");
            Send(2); Check(Take() == "stop", "Stop did not work while the other button was down");
            Send(1, 2); Take(); Send(1); Take(); Send(2); Check(Take() == "stop", "Stop did not work without a neutral sample");
            Send(); Send(0, 2); Check(Take() == "stop detect", "Stop did not go first");
            Check(fixture.Connection.Commands.Count == 0, "A NOMAD action sent a payload command");
            Send(); Send(3); Check(Take() == "" && fixture.Connection.Commands.Count > 0, "A payload button stopped working beside NOMAD actions");
            Buttons(service, null); Send(0); Check(Take() == "", "A button that was held during a reconnect ran an action");

            Use(Bind("switch", "AxisSwitch2", "nomad:depth")); service = new NomadJoystickService(fixture.Config);
            Position(service, true, 1); Check(Take() == "", "A switch acted before the pilot moved it");
            foreach (float value in new[] { -1f, -1f, 1f, 1f, 0f, -1f }) { Position(service, true, value); }
            Check(Take() == "depth- depth+ depth-", "A switch did not set its own position once per movement");
            Use(Bind("switch", "AxisSwitch2", "nomad:clear")); service = new NomadJoystickService(fixture.Config);
            foreach (float value in new[] { -1f, 1f, -1f }) { Position(service, true, value); }
            Check(Take() == "clear", "A single action ran again when the switch went back");
            // The preflight test shows the action and does not run it.
            Use(Bind("detect", "Button", "nomad:detect")); service = new NomadJoystickService(fixture.Config); Send();
            var test = new GroundInputTest(fixture.Config, () => false, action => action); NomadJoystickService.Test = test;
            foreach (bool down in new[] { false, true, false })
            {
                Check(service.ObserveTest(new Dictionary<string, MissionPlanner.Joystick.IMyJoystickState> { ["test"] = new Sample { Buttons = new[] { down, false } } }),
                    "The preflight test did not take the input");
            }
            Check(Take() == "" && test.Items.Single().Passed, "The preflight test ran a NOMAD action, or it did not show it");
            NomadJoystickService.Test = null; Send(); Send(0); Check(Take() == "detect", "The action did not work after the preflight test");
            OutputController.Initialize(new NOMADConfig()); Position(service, true, 1); Check(Take() == "", "An old profile ran an action");
        }
        finally { NomadActions.Run = null; NomadJoystickService.Test = null; }
        foreach (var bad in new[] { Bind("axis", "Axis", "nomad:detect"), Bind("unknown", "Button", "nomad:takeoff") })
        {
            bool refused = false;
            try { InputBinding.Parse(new JArray(JObject.FromObject(bad))); } catch (Newtonsoft.Json.JsonSerializationException) { refused = true; }
            Check(refused, "An invalid NOMAD action was accepted: " + bad.Id);
        }
    }
    private static void AbsentDeviceDoesNotRetireOtherInput()
    {
        foreach (bool loseActiveDevice in new[] { false, true })
        {
            var fixture = Reset(Definition("winch", "ServoBidirectional", 10, 1500), Definition("other", "RelayToggle", 0));
            Map(fixture.Config, "winch:positive");
            fixture.Config.Inputs.Add(JObject.FromObject(new InputBinding { Id = "absent", Name = "Unplugged control",
                Device = "missing", Enabled = true, Action = "other:activate" }));
            var trim = new TaskCompletionSource<float>(); fixture.Connection.Trim = () => trim.Task;
            var service = new NomadJoystickService(fixture.Config);
            var samples = new Dictionary<string, MissionPlanner.Joystick.IMyJoystickState> { ["test"] = new Sample() };
            Poll(service, samples);
            samples["test"] = new Sample { Buttons = new[] { true, false, false, false, false, false } };
            Poll(service, samples, false);
            var activation = fixture.Owner.WaitForPendingAsync();
            WaitReads(fixture.Connection, 1, "Held HID calibration");
            Check(!activation.IsCompleted && fixture.Connection.Reads == 1, "Delayed trim did not establish pending HID work");
            for (int poll = 0; poll < 5; poll++) { Poll(service, samples, false); }
            if (loseActiveDevice)
            {
                samples["test"] = null;
                for (int poll = 0; poll < 5; poll++) { Poll(service, samples, false); }
            }
            var drain = fixture.Owner.WaitForPendingAsync();
            // The trim read holds the link, but not the Safe.
            if (loseActiveDevice) { WaitStatus(fixture.Owner, "winch", "Safe confirmed"); }
            trim.SetResult(1500); Wait(activation); Wait(drain);
            Check(fixture.Connection.Commands.Count == 1 &&
                fixture.Connection.Commands.All(command => command.First == 10 && command.Second == fixture.Connection.Commands[0].Second) &&
                fixture.Connection.Commands[0].Kind == (loseActiveDevice ? MAVLink.MAV_CMD.DO_SET_SERVO : MAVLink.MAV_CMD.DO_REPEAT_SERVO) &&
                fixture.Connection.Commands[0].Second == (loseActiveDevice ? 1500 : 2000),
                loseActiveDevice ? "Losing the active HID during trim did not refuse activation and send Safe" :
                    "An already absent unrelated HID retired unchanged pending trim input");
            if (!loseActiveDevice) { Act(fixture.Owner, "winch", "safe"); }
        }
    }
    private static void StableConflictDoesNotRetireOtherInput()
    {
        foreach (int conflictRaw in new[] { 32768, 65535 })
        {
            var fixture = Reset(Definition("position", "ServoPosition", 9, 1500), Definition("winch", "ServoBidirectional", 10, 1500));
            MapPosition(fixture.Config);
            fixture.Config.Inputs.Add(JObject.FromObject(new InputBinding { Id = "safe", Name = "Safe", Device = "test", Enabled = true,
                Button = 0, Action = "position:safe" }));
            fixture.Config.Inputs.Add(JObject.FromObject(new InputBinding { Id = "winch", Name = "Winch", Device = "other", Enabled = true,
                Button = 0, Action = "winch:positive" }));
            var service = new NomadJoystickService(fixture.Config);
            var samples = new Dictionary<string, MissionPlanner.Joystick.IMyJoystickState>
                { ["test"] = new Sample(), ["other"] = new Sample() };
            Poll(service, samples);
            int beforeConflict = fixture.Connection.Commands.Count;
            samples["test"] = new Sample { Raw = conflictRaw, Buttons = new[] { true, false } };
            Poll(service, samples);
            Check(fixture.Connection.Commands.Count == beforeConflict + 1 && fixture.Connection.Commands.Last().First == 9 &&
                fixture.Connection.Commands.Last().Second == 1500, "Conflict entry did not admit exactly one position Safe");
            fixture.Connection.Commands.Clear();
            var trim = new TaskCompletionSource<float>(); fixture.Connection.Trim = () => trim.Task;
            samples["other"] = new Sample { Buttons = new[] { true, false } };
            Poll(service, samples, false);
            var pending = fixture.Owner.WaitForPendingAsync();
            Check(!pending.IsCompleted, "Unrelated winch did not begin blocked trim during established conflict");
            WaitReads(fixture.Connection, 1, "Unrelated conflict calibration");
            for (int poll = 0; poll < 5; poll++) { Poll(service, samples, false); }
            trim.SetResult(1500); Wait(pending);
            Check(fixture.Connection.Commands.Count == 1 && fixture.Connection.Commands[0].Kind == MAVLink.MAV_CMD.DO_REPEAT_SERVO &&
                fixture.Connection.Commands[0].First == 10 && fixture.Connection.Commands[0].Second == 2000,
                "Unchanged conflict retired unrelated trim or emitted position/repeated Safe");
            Act(fixture.Owner, "winch", "safe");
            if (conflictRaw == 65535)
            {
                fixture.Connection.Commands.Clear();
                samples["test"] = new Sample { Raw = 65535 };
                Poll(service, samples);
                Check(fixture.Connection.Commands.Count == 0, "Held axis resumed position after conflict without fresh center");
                samples["test"] = new Sample(); Poll(service, samples);
                samples["test"] = new Sample { Raw = 65535 }; Poll(service, samples);
                Check(fixture.Connection.Commands.Count == 1 && fixture.Connection.Commands.Last().First == 9 &&
                    fixture.Connection.Commands.Last().Second == 2000, "Fresh neutral did not restore position after conflict");
            }
        }
    }
    private static void HidReacquisitionClock()
    {
        var config = new NOMADConfig { Inputs = new JArray(JObject.FromObject(new InputBinding { Id = "test_input", Name = "Test", Device = "test",
            Enabled = true, Button = 1, Action = "test:activate" })) };
        using var service = new NomadJoystickService(config);
        var flags = System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic;
        var acquire = typeof(NomadJoystickService).GetField("_lastAcquire", flags);
        var tick = typeof(NomadJoystickService).GetMethod("OnTick", flags);
        Check(acquire.FieldType == typeof(long), "HID reacquisition still depends on wall time");
        void Tick() => tick.Invoke(service, new object[] { null, EventArgs.Empty });
        bool Searched(int count) => System.Threading.SpinWait.SpinUntil(() => MissionPlanner.Joystick.JoystickBase.Enumerations == count, 5000);
        var answer = MissionPlanner.Joystick.JoystickBase.Answer;
        service.Start();
        int before = MissionPlanner.Joystick.JoystickBase.Enumerations, created = MissionPlanner.Joystick.JoystickBase.Created;
        // Windows takes long to list the devices. The timer is on the UI thread, so it must go on, and it must not search again.
        answer.Reset();
        var ticks = Task.Run(() =>
        {
            Tick();
            acquire.SetValue(service, System.Diagnostics.Stopwatch.GetTimestamp() - 4 * System.Diagnostics.Stopwatch.Frequency);
            Tick();
        });
        bool wentOn = ticks.Wait(5000), searched = Searched(before + 1);
        answer.Set(); ticks.Wait(5000);
        Check(wentOn, "The UI thread waits for the list of the devices");
        Check(searched && MissionPlanner.Joystick.JoystickBase.Created == created, "HID startup did not attempt one immediate search");
        Check(System.Threading.SpinWait.SpinUntil(() => { Tick(); return MissionPlanner.Joystick.JoystickBase.Created == created + 1; }, 2000),
            "The device of the slow search is not in use");
        acquire.SetValue(service, System.Diagnostics.Stopwatch.GetTimestamp() - 2 * System.Diagnostics.Stopwatch.Frequency);
        Tick();
        Check(!System.Threading.SpinWait.SpinUntil(() => MissionPlanner.Joystick.JoystickBase.Enumerations != before + 1, 200),
            "HID discovery repeated before its three-second interval");
        acquire.SetValue(service, System.Diagnostics.Stopwatch.GetTimestamp() - 4 * System.Diagnostics.Stopwatch.Frequency);
        Tick();
        Check(Searched(before + 2), "HID discovery stayed suppressed after its reacquisition interval");
    }

    // A payload on a gimbal output changes the gimbal angle only with a command that went out.
    private static void GimbalAngleFollowsTheSentPayload() => WithTimes(200, 1200, () =>
    {
        foreach (string answer in new[] { "accepted", "refused", "timed out", "busy", "not confirmed", "safe" })
        {
            int confirmations = answer == "not confirmed" ? 2 : 0;
            var fixture = Hazardous(Definition("camera", confirmations > 0 ? "ServoToggle" : "ServoPosition", 14, 1000, confirmations));
            // The Safe of the payload is outside the calibration of the gimbal axis.
            fixture.Config.SelectedGimbalAxes = new[] { new ServoGimbalAxis { Axis = "Pitch", Channel = 14, MinimumPwm = 1100 },
                new ServoGimbalAxis { Axis = "Yaw", Channel = 15 } };
            GimbalController.ApplyProfile(fixture.Config);
            Check(GimbalController.RequestScreenTargetAsync(10, 0, 20).GetAwaiter().GetResult().Submitted,
                "The fixture gimbal target was refused");
            int before = fixture.Connection.Commands.Count;
            long manual = GimbalController.ManualRevision;
            if (answer == "refused") { fixture.Connection.Send = async command => { await Task.Yield(); return false; }; }
            if (answer == "timed out")
            { fixture.Connection.Send = async command => { await Task.Yield(); throw new TimeoutException("Timeout on read - doCommand"); }; }
            fixture.Connection.giveComport = answer == "busy";
            if (answer == "not confirmed") { Act(fixture.Owner, "camera", "activate"); }
            else if (answer == "safe") { Act(fixture.Owner, "camera", "safe"); }
            else { Act(fixture.Owner, "camera", "position", 1); }
            Check(fixture.Connection.Commands.Count == before + (answer == "busy" || answer == "not confirmed" ? 0 : 1),
                answer + ": the fixture sent an unexpected number of commands");
            // The aircraft does not report the position that it refused.
            if (answer == "refused") { WaitStatus(fixture.Owner, "camera", "The aircraft refused a command of this type."); }
            float pitch = GimbalController.TargetPitchDeg;
            Check(GimbalController.TargetYawDeg == 20 && (answer == "safe" ? float.IsNaN(pitch) :
                pitch == (answer == "accepted" || answer == "timed out" ? 90 : 10)),
                "Payload command " + answer + ": the gimbal angle on the screen is " + pitch);
            Check(GimbalController.ManualRevision != manual == (answer != "not confirmed"),
                "Payload command " + answer + ": tracking and the gimbal requests " + (answer == "not confirmed" ? "stopped" : "go on"));
        }
    });
    // NOMAD knows the angles, as after Center. Sends nothing.
    private static void Known() => GimbalController.Record(GimbalController.BindingRevision, new GimbalDispatch(null, 0, 0, 0));
    private static (NOMADConfig Config, MissionPlanner.MAVLinkInterface Connection, PayloadController Owner) GimbalStick()
    {
        var fixture = Reset(Definition("camera", "ServoPosition", 14));
        fixture.Config.SelectedGimbalAxes = new[] { new ServoGimbalAxis { Axis = "Pitch", Channel = 14 },
            new ServoGimbalAxis { Axis = "Yaw", Channel = 15 } };
        fixture.Config.Inputs = new JArray(JObject.FromObject(new InputBinding { Id = "pitch", Name = "Pitch", Device = "test",
            Enabled = true, Source = "Axis", Action = "gimbal:pitch" }));
        GimbalController.ApplyProfile(fixture.Config); Known();
        return fixture;
    }
    // The operator holds the stick and sends the payload on the same output to Safe.
    private static void HeldStickLeavesThePayloadSafe()
    {
        var fixture = GimbalStick();
        var service = new NomadJoystickService(fixture.Config);
        Position(service, true, 0); Position(service, true, 1);
        Check(GimbalController.TargetPitchDeg > 0, "The fixture stick does not move the gimbal");
        Act(fixture.Owner, "camera", "safe");
        int commands = fixture.Connection.Commands.Count;
        Check(fixture.Connection.Commands.Last().First == 14 && fixture.Connection.Commands.Last().Second == 1000, "Safe was not sent");
        for (int index = 0; index < 5; index++) { Position(service, true, 1); }
        Check(fixture.Connection.Commands.Count == commands && GimbalController.TargetPitchDeg == -90,
            "A held stick moved the payload off its Safe to " + fixture.Connection.Commands.Last().Second + " us");
        Position(service, true, 0); Position(service, true, 1);
        Check(GimbalController.TargetPitchDeg > -90, "The stick does not move the gimbal after its center");
    }
    // The stick stops while the command of its first sample has no answer.
    private static void MovementEndsWithItsInput()
    {
        long now = System.Diagnostics.Stopwatch.GetTimestamp();
        GimbalController.Ticks = () => now;
        try { MovementEnds(); }
        finally { GimbalController.Ticks = System.Diagnostics.Stopwatch.GetTimestamp; }
    }
    private static void MovementEnds()
    {
        foreach (string end in new[] { "release", "device loss", "service stop" })
        {
            var fixture = GimbalStick();
            var service = new NomadJoystickService(fixture.Config);
            void Stick(float? value) => Poll(service, new Dictionary<string, MissionPlanner.Joystick.IMyJoystickState> { ["test"] =
                value.HasValue ? new Sample { Raw = (int)Math.Round((value.Value + 1) * 32767.5) } : null }, false);
            var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            fixture.Connection.Send = command => held.Task;
            Stick(0); Stick(1); WaitCommands(fixture.Connection, 1, "The first sample");
            float first = GimbalController.TargetPitchDeg;
            Stick(1); Stick(1);
            Check(GimbalController.TargetPitchDeg > first, "No movement waits before the " + end);
            if (end == "release") { Stick(0); } else if (end == "device loss") { Stick(null); } else { service.Stop(); }
            Check(GimbalController.TargetPitchDeg == first, "After a " + end + ", the target stays at " + GimbalController.TargetPitchDeg);
            held.SetResult(true); Poll(service, new Dictionary<string, MissionPlanner.Joystick.IMyJoystickState> { ["test"] = new Sample() });
            Check(fixture.Connection.Commands.Count == 2 && fixture.Connection.Commands[0].First == 14 &&
                fixture.Connection.Commands[1].First == 15, "A movement that waited went out after a " + end + ": " +
                fixture.Connection.Commands.Count + " commands");
        }
    }
    private static void SliderKeepsTheOtherAxes()
    {
        var fixture = Reset(Definition("camera", "ServoPosition", 14));
        fixture.Config.SelectedGimbalAxes = new[] { new ServoGimbalAxis { Axis = "Pitch", Channel = 14 },
            new ServoGimbalAxis { Axis = "Yaw", Channel = 15 } };
        GimbalController.ApplyProfile(fixture.Config);
        Check(GimbalController.RequestScreenTargetAsync(0, 0, 40).GetAwaiter().GetResult().Submitted, "The fixture target was refused");
        var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        fixture.Connection.Send = command => held.Task;
        var center = GimbalController.RequestScreenTargetAsync(0, 0, 0);
        WaitCommands(fixture.Connection, 3, "Center");
        Check(Act(fixture.Owner, "camera", "position", .75).Contains("busy"), "The payload did not wait for the gimbal command");
        fixture.Connection.Send = command => Task.FromResult(true);
        held.SetResult(true); Wait(center);
        Check(!center.Result.Submitted && fixture.Connection.Commands.Count == 3, "The payload click did not stop the yaw of Center");
        Act(fixture.Owner, "camera", "position", .75);
        Check(fixture.Connection.Commands.Last().Second == 1750 && GimbalController.TargetPitchDeg == 45 &&
            GimbalController.TargetYawDeg == 40, "A slider on the pitch output changed the target to " +
            GimbalController.TargetPitchDeg + " / " + GimbalController.TargetYawDeg + ", but the yaw of Center was not sent");
    }
    private static int Main()
    {
        // The aircraft of these tests writes an output at once, and its answer comes at once.
        OutputCheck.MarginMs = 10; OutputController.AskMs = 20;
        HidReacquisitionClock(); BusyActivationKeepsInputAvailable(); BusyPositionRetriesFreshSamples();
        BlockingNativeRequests();
        StableConflictDoesNotRetireOtherInput(); PreflightTestShowsInputsWithoutActing(); NomadActionsRunOncePerPress(); AbsentDeviceDoesNotRetireOtherInput(); MixedInputArbitration(); NamedInputSafety(); InvalidDefinitions(); NativeMappings(); TrimAndTargetFences(); StopAndFaults(); SequentialSafeDrain(); ConfirmationAndHid(); ConflictSafetySurvivesNewInput(); RepeatSurvivesRetirement(); MixedBatchRetiresAcrossAircraftChange();
        GimbalAngleFollowsTheSentPayload(); SliderKeepsTheOtherAxes(); HeldStickLeavesThePayloadSafe(); MovementEndsWithItsInput();
        SafeTests();
        Console.WriteLine("Payload tests passed (native mappings, strict calibration, ACK faults, HID edges, stale targets and repeat lifetime).");
        return 0;
    }
}
