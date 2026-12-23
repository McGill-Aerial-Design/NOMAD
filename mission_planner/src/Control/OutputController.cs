// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading.Tasks;
using MissionPlanner;
namespace NOMAD.MissionPlanner
{
    internal enum GimbalRequestOutcome { NotSent, Submitted, Unknown, Busy }
    internal sealed class GimbalRequestResult
    {
        internal GimbalRequestOutcome Outcome
        {
            get;
        }
        internal string Message
        {
            get;
        }
        internal bool Submitted => Outcome == GimbalRequestOutcome.Submitted;
        internal GimbalRequestResult(GimbalRequestOutcome outcome, string message)
        {
            Outcome = outcome;
            Message = message;
        }
    }
    // The host owns the stream. NOMAD never opens, closes or reads it.
    internal static partial class OutputController
    {
        // Lock order: PayloadController's lock, then this one, then each lock that an input check or a ConnectionChanged
        // handler takes in it: the tracking lock of a player, termination, a parameter session. So code in those locks
        // uses no member of OutputController that takes this lock, directly or through a call: for example IsCurrent,
        // Generation, CaptureTarget, a send method or VideoMotionSnapshot.IsCurrent. The end of a flight command
        // (FlightCommand.End) runs in the tracking lock too, so the same rule applies to it.
        private static readonly object Gate = new object();
        // MP 1.3.83 event logging dereferences Delegate.Target, so these handlers must have an instance target.
        private static readonly EventHandler ConnectionChangedHandler = new ConnectionEvents().OnChanged;
        private static NOMADConfig _config;
        private static MAVLinkInterface _connection;
        private static object _stream;
        private static int _system, _component;
        private static bool _open;
        private static bool _writable;
        private static long _generation;
        private static long _planGeneration;
        private static long _modeGeneration = -1;
        private static int _submittedMode = -1;
        private static long _servoTrackingGeneration = -1, _servoTrackingClaim = -1, _servoTrackingBinding = -1;
        private static string _servoTrackingInput;
        private static ServoGimbalAxis[] _servoTrackingAxes;
        internal static Func<MAVLinkInterface> CurrentConnection = () => MainV2.comPort;
        internal static event Action ConnectionChanged;
        internal static IReadOnlyList<ServoGimbalAxis> GimbalAxes
        { get { lock (Gate) { return _config?.SelectedGimbalAxes; } } }
        // Shared reservation for one admitted host helper, including its native retries. It belongs to the connection of the
        // helper: a request without an answer on one connection does not hold a different one.
        private static bool _payloadBusy;
        private static MAVLinkInterface _requestConnection;
        private static long _request;
        private static long BeginRequest(MAVLinkInterface connection)
        {
            lock (Gate)
            {
                _payloadBusy = true; _requestConnection = connection;
                return ++_request;
            }
        }
        private static void EndRequest(long request)
        { lock (Gate) { if (request == _request) { _payloadBusy = false; _requestConnection = null; } } }
        // Termination requests that have not ended. While there is one, no other NOMAD request takes the link.
        private static int _terminations;
        // One servo or relay command to an aircraft. An ACK names only the command type, not the output.
        internal sealed class OutputCommand
        {
            internal object Stream;
            internal int System, Component;
            internal MAVLink.MAV_CMD Type;
            // A payload Safe. NOMAD writes it again until an answer is its own.
            internal bool Safe;
            // The start of the last write, then its end. 0 before the first write.
            internal long WriteTime;
            private bool? _accepted;
            // The first certain answer of the aircraft.
            internal bool? Accepted
            {
                get { lock (Gate) { return _accepted; } }
                set { lock (Gate) { _accepted = _accepted ?? value; } }
            }
            // An ACK came, but it can also be that of a different command.
            internal bool InDoubt;
            internal bool SameAck(OutputCommand other) => Stream == other.Stream && System == other.System &&
                Component == other.Component && Type == other.Type;
        }
        // One write whose ACK can still come.
        private sealed class SentWrite
        {
            internal OutputCommand Command;
            internal long Start = Stopwatch.GetTimestamp();
            // The end of the write. Until then the write can still go out, so an ACK does not remove it.
            internal long End = long.MaxValue;
            // Its own ACK came before the end.
            internal bool Answered;
            // An ACK came after this write. The next Safe waits then until no older ACK can come.
            internal bool AfterAck;
        }
        // The oldest write is first.
        // debt: a servo or relay command from Mission Planner itself is not in this list, so its ACK can count for a payload
        // command; revisit when LinkPackets.Sent (PR 242) is in main; then add each such frame here from that event.
        private static readonly List<SentWrite> SentWrites = new List<SentWrite>();
        // The payload commands without an answer.
        private static readonly List<OutputCommand> OpenCommands = new List<OutputCommand>();
        // doCommandAsync takes an ACK as lost after 2 s. NOMAD uses the same time. A test can use a shorter time.
        internal static int AckWaitMs = 2000;
        private static long AckWait => AckWaitMs * Stopwatch.Frequency / 1000;
        // The caller holds Gate in these three methods.
        private static List<SentWrite> WaitingWrites(OutputCommand command)
        {
            long now = Stopwatch.GetTimestamp();
            SentWrites.RemoveAll(write => now - write.End > AckWait);
            return SentWrites.Where(write => write.Command.SameAck(command)).ToList();
        }
        private static SentWrite BeginWrite(OutputCommand command)
        {
            var write = new SentWrite { Command = command };
            SentWrites.Add(write);
            command.WriteTime = write.Start;
            return write;
        }
        private static void EndWrite(SentWrite write)
        {
            lock (Gate)
            {
                write.End = write.Command.WriteTime = Stopwatch.GetTimestamp();
                // After 2 s, doCommandAsync wrote the command again, and a second ACK can come.
                if (write.Answered && write.End - write.Start < AckWait) { SentWrites.Remove(write); }
            }
        }
        // The aircraft answers in the order of the writes, and each frame can be lost. So an ACK is certain only if all writes
        // that wait are of one command. If not, it can be that of the oldest write or of a later one.
        private static void Answer(OutputCommand ack, bool accepted)
        {
            lock (Gate)
            {
                var waiting = WaitingWrites(ack);
                if (waiting.Count == 0) { return; }
                var first = waiting[0].Command;
                bool certain = waiting.All(write => write.Command == first);
                // A repeat command of the same payload has a different type. Its write can still go out after the Safe.
                if (first.Safe && SentWrites.Any(write => write.End == long.MaxValue && write.Command != first &&
                    write.Command.Stream == first.Stream && OpenCommands.Contains(write.Command))) { certain = false; }
                waiting[0].Answered = certain;
                if (waiting[0].End != long.MaxValue) { SentWrites.Remove(waiting[0]); }
                foreach (var write in waiting) { write.AfterAck = true; }
                if (certain) { first.Accepted = accepted; }
                else if (SentWrites.All(write => write.Command != first)) { first.InDoubt = true; }
            }
        }
        // A servo payload command has no answer yet. The servo gimbal waits: its frames have the same command type, so with
        // them no ACK would be certain.
        internal static bool ServoGimbalWaits
        {
            get
            {
                lock (Gate)
                {
                    return _config?.SelectedGimbalAxes?.Count > 0 && OpenCommands.Any(command =>
                        command.Stream == _stream && command.Type == MAVLink.MAV_CMD.DO_SET_SERVO);
                }
            }
        }
        internal const string GimbalWaitText = "The servo gimbal waits: a payload command has no answer yet.";
        // Reads each ACK of the selected aircraft, also while a request of Mission Planner holds the link.
        static partial void ReadAcks(bool on);
        // For each servo channel, the last gimbal command. The payload of that channel is not at its own target after it.
        private static readonly Dictionary<int, long> GimbalWrites = new Dictionary<int, long>();
        internal static bool GimbalWroteSince(int channel, long time)
        { lock (Gate) { return GimbalWrites.TryGetValue(channel, out long last) && last > time; } }
        // The helper's own timeout: each of its writes went out, and no answer came.
        internal static bool NoAnswer(Exception error) => error.Message.StartsWith("Timeout on read", StringComparison.Ordinal);
        // doCommandAsync and GetParamAsync set giveComport and clear it at each normal end and at their own timeout. A write
        // or read fault leaves it set, and then nobody clears it: each later request looks busy for ever. NOMAD calls the
        // helper only on a free link, so the helper set the flag. A Mission Planner request that starts during the helper
        // loses the flag here in the same way as at a normal end. After the helper's own timeout the flag is already clear and
        // can belong to a new request, so it stays.
        private static async Task<T> ReleaseOnFaultAsync<T>(MAVLinkInterface connection, Func<Task<T>> helper)
        {
            try { return await helper().ConfigureAwait(false); }
            catch (Exception error) when (!NoAnswer(error))
            {
                connection.giveComport = false;
                throw;
            }
        }
        private static async Task<bool> SendGimbalServoAsync(MAVLinkInterface connection, byte system, byte component,
            int channel, int pwm, bool acknowledge, SentWrite write)
        {
            try
            {
                Task<bool> Send() => connection.doCommandAsync(system, component, MAVLink.MAV_CMD.DO_SET_SERVO, channel, pwm,
                    0, 0, 0, 0, 0, acknowledge);
                // Without an ACK, doCommandAsync never sets giveComport.
                return await (acknowledge ? ReleaseOnFaultAsync(connection, Send) : Send()).ConfigureAwait(false);
            }
            // With an ACK, the helper can write again until here.
            finally { EndWrite(write); }
        }
        internal static long Generation
        {
            get
            {
                RefreshConnection();
                lock (Gate)
                {
                    return _generation;
                }
            }
        }
        internal static bool IsCurrentProfile(NOMADConfig config)
        {
            lock (Gate)
            {
                return _config != null && ReferenceEquals(config, _config);
            }
        }
        internal static void Initialize(NOMADConfig config)
        {
            lock (Gate) { _planGeneration++; }
            UpdateSettings(config);
        }
        internal static long PlanGeneration
        {
            get { RefreshConnection(); lock (Gate) { return _planGeneration; } }
        }
        internal static void UpdateSettings(NOMADConfig config)
        {
            lock (Gate)
            {
                _config = config;
                _generation++;
            }
            RefreshConnection();
        }
        internal static void RefreshConnection()
        {
            lock (Gate)
            {
                if (_config == null)
                {
                    return;
                }
                var connection = CurrentConnection();
                object stream = connection?.BaseStream;
                int system = connection?.sysidcurrent ?? 0;
                int component = connection?.compidcurrent ?? 0;
                bool open = connection?.BaseStream?.IsOpen == true;
                bool writable = connection != null && !connection.ReadOnly && !connection.logreadmode;
                if (connection == _connection && stream == _stream && system == _system &&
                    component == _component && open == _open && writable == _writable)
                    {
                        return;
                    }
                Unsubscribe();
                // The old helper goes on, and giveComport of its own connection still shows it.
                if (_requestConnection != null && _requestConnection != connection) { EndRequest(_request); }
                _connection = connection;
                _stream = stream;
                _system = system;
                _component = component;
                _open = open;
                _writable = writable;
                _generation++;
                _planGeneration++;
                if (_connection != null)
                {
                    _connection.MavChanged += ConnectionChangedHandler;
                    _connection.CommsClose += ConnectionChangedHandler;
                    ReadAcks(true);
                }
            }
            ConnectionChanged?.Invoke();
        }
        private sealed class ConnectionEvents
        {
            internal void OnChanged(object sender, EventArgs args)
            {
                lock (Gate)
                {
                    _generation++;
                    _planGeneration++;
                }
                ConnectionChanged?.Invoke();
            }
        }
        private static void Unsubscribe()
        {
            if (_connection == null)
            {
                return;
            }
            ReadAcks(false);
            _connection.MavChanged -= ConnectionChangedHandler;
            _connection.CommsClose -= ConnectionChangedHandler;
        }
        internal static void Shutdown()
        {
            lock (Gate)
            {
                Unsubscribe();
                _config = null;
                _connection = null;
                _stream = null;
                _generation++;
                _planGeneration++;
            }
        }
        internal static async Task<GimbalRequestResult> SendGimbalTargetAsync(int mode, double? pitch, double? roll,
            double yaw, long generation, Func<bool> inputStillCurrent, string videoInputName = null,
            long? trackingClaim = null)
        {
            RefreshConnection();
            MAVLinkInterface connection;
            byte system, component;
            bool configure, acknowledgeServos;
            long request;
            IReadOnlyList<ServoGimbalAxis> binding;
            ServoGimbalAxis[] axes;
            string inputName;
            long bindingRevision = GimbalController.BindingRevision;
            bool BindingCurrent() => _config != null && inputName == _config.SelectedVideoInputName &&
                bindingRevision == GimbalController.BindingRevision &&
                ReferenceEquals(binding, _config.SelectedGimbalAxes) && ServoGimbalAxis.Same(axes, _config.SelectedGimbalAxes);
            lock (Gate)
            {
                if (generation != _generation || _config == null || inputStillCurrent?.Invoke() == false)
                {
                    return Result(GimbalRequestOutcome.NotSent, "Gimbal input was retired; no command was sent.");
                }
                connection = _connection;
                if (connection == null || !_open || connection.ReadOnly || connection.logreadmode ||
                    _system < 1 || _system > 255 || _component < 1 || _component > 255)
                {
                    return Result(GimbalRequestOutcome.NotSent, "Select a live, writable Mission Planner aircraft.");
                }
                binding = _config.SelectedGimbalAxes;
                inputName = _config.SelectedVideoInputName;
                try
                {
                    ServoGimbalAxis.Validate(binding ?? Array.Empty<ServoGimbalAxis>());
                    axes = binding?.Select(axis => axis.Copy()).ToArray() ?? Array.Empty<ServoGimbalAxis>();
                }
                catch (Newtonsoft.Json.JsonException)
                { return Result(GimbalRequestOutcome.NotSent, "Review the servo gimbal calibration; no command was sent."); }
                bool custom = axes.Length != 0;
                if (custom && videoInputName != null && !string.Equals(videoInputName, inputName, StringComparison.OrdinalIgnoreCase))
                { return Result(GimbalRequestOutcome.NotSent, "The video input changed; no gimbal command was sent."); }
                if (mode < 0 || mode > 3 || pitch.HasValue != roll.HasValue || !Finite(yaw) ||
                    yaw < GimbalCommand.YAW_MIN_DEG || yaw > GimbalCommand.YAW_MAX_DEG ||
                    (!pitch.HasValue && yaw != 0) ||
                    (pitch.HasValue && mode != (int)MountMode.MavlinkTargeting) ||
                    (pitch.HasValue && (!Finite(pitch.Value) || !Finite(roll.Value))) ||
                    (!custom && pitch.HasValue && (
                    pitch < GimbalCommand.PITCH_MIN_DEG || pitch > GimbalCommand.PITCH_MAX_DEG ||
                    roll < GimbalCommand.ROLL_MIN_DEG || roll > GimbalCommand.ROLL_MAX_DEG)))
                {
                    return Result(GimbalRequestOutcome.NotSent, "Invalid gimbal mode or target; no command was sent.");
                }
                if (custom && (!pitch.HasValue ||
                    (!axes.Any(axis => axis.Axis == "Pitch") && pitch.Value != 0) ||
                    (!axes.Any(axis => axis.Axis == "Roll") && roll.Value != 0) ||
                    (!axes.Any(axis => axis.Axis == "Yaw") && yaw != 0) || axes.Any(axis =>
                    !axis.TryPwm(axis.Axis == "Pitch" ? pitch.Value : axis.Axis == "Roll" ? roll.Value : yaw, out _))))
                { return Result(GimbalRequestOutcome.NotSent, "Servo gimbals require calibrated angle targets; no command was sent."); }
                // Busy is returned only before invoking any native command helper.
                if (ServoGimbalWaits) { return Result(GimbalRequestOutcome.Busy, GimbalWaitText); }
                if (_payloadBusy || _terminations != 0 || connection.giveComport)
                { return Result(GimbalRequestOutcome.Busy, "Mission Planner is busy; no gimbal command was sent."); }
                system = (byte)_system;
                component = (byte)_component;
                configure = _modeGeneration != generation || _submittedMode != mode;
                // Confirm each new tracking owner/binding once, then stream fresh absolute positions without ACK waits.
                acknowledgeServos = !trackingClaim.HasValue || _servoTrackingGeneration != generation ||
                    _servoTrackingClaim != trackingClaim.Value || _servoTrackingBinding != bindingRevision ||
                    _servoTrackingInput != inputName || !ServoGimbalAxis.Same(axes, _servoTrackingAxes);
                if (!trackingClaim.HasValue) { _servoTrackingClaim = -1; }
                request = BeginRequest(connection);
            }
            try
            {
                return await Task.Run(async () =>
                {
                    RefreshConnection();
                    lock (Gate)
                    {
                        if (generation != _generation || !BindingCurrent() || inputStillCurrent?.Invoke() == false ||
                            connection != _connection || connection != CurrentConnection() || connection.BaseStream != _stream ||
                            connection.BaseStream?.IsOpen != true || connection.ReadOnly || connection.logreadmode ||
                            connection.giveComport)
                        { return Result(GimbalRequestOutcome.NotSent, "Gimbal input was retired; no command was sent."); }
                        if (ServoGimbalWaits) { return Result(GimbalRequestOutcome.Busy, GimbalWaitText); }
                        if (_terminations != 0)
                        { return Result(GimbalRequestOutcome.Busy, "A termination goes first; no gimbal command was sent."); }
                    }
                    if (axes.Length != 0)
                    {
                        bool dispatched = false;
                        foreach (var axis in axes)
                        {
                            RefreshConnection();
                            axis.TryPwm(axis.Axis == "Pitch" ? pitch.Value : axis.Axis == "Roll" ? roll.Value : yaw, out int pwm);
                            SentWrite write;
                            lock (Gate)
                            {
                                if (generation != _generation || !BindingCurrent() || inputStillCurrent?.Invoke() == false ||
                                    connection != _connection || connection != CurrentConnection() || connection.BaseStream != _stream ||
                                    connection.BaseStream?.IsOpen != true || connection.ReadOnly || connection.logreadmode || connection.giveComport)
                                { return Result(dispatched ? GimbalRequestOutcome.Unknown : GimbalRequestOutcome.NotSent,
                                    "Servo gimbal input changed; already-dispatched commands may finish."); }
                                // An axis that waits for its ACK can hold the link for 8 s. The stream without ACK takes
                                // only its write time, so it finishes and tracking goes on later.
                                if (dispatched && acknowledgeServos && (_terminations != 0 || ServoGimbalWaits))
                                { return Result(GimbalRequestOutcome.Unknown,
                                    "A payload command or a termination goes first; the other gimbal axes were not sent."); }
                                GimbalWrites[axis.Channel] = Stopwatch.GetTimestamp();
                                write = BeginWrite(new OutputCommand { Stream = _stream, System = system,
                                    Component = component, Type = MAVLink.MAV_CMD.DO_SET_SERVO });
                            }
                            dispatched = true;
                            if (!await SendGimbalServoAsync(connection, system, component, axis.Channel, pwm,
                                acknowledgeServos, write).ConfigureAwait(false))
                            { return Result(GimbalRequestOutcome.Unknown, "Servo target not confirmed; check before retrying."); }
                        }
                        lock (Gate)
                        {
                            if (trackingClaim.HasValue && generation == _generation && BindingCurrent() &&
                                inputStillCurrent?.Invoke() != false)
                            {
                                _servoTrackingGeneration = generation; _servoTrackingClaim = trackingClaim.Value;
                                _servoTrackingBinding = bindingRevision; _servoTrackingInput = inputName;
                                _servoTrackingAxes = axes;
                            }
                        }
                        return Result(GimbalRequestOutcome.Submitted, acknowledgeServos
                            ? "Servo targets acknowledged; physical position not observed."
                            : "Servo targets sent; acceptance and physical position not observed.");
                    }
                    // Native helpers may emit before returning a Task; never invoke them on the UI or under Gate.
                    if (configure && !await connection.doCommandAsync(system, component,
                        MAVLink.MAV_CMD.DO_MOUNT_CONFIGURE, mode, 1, 1, 0, 0, 0, 0, false).ConfigureAwait(false))
                    { return Result(GimbalRequestOutcome.NotSent, "Mission Planner did not submit the mount command."); }
                    lock (Gate)
                    {
                        if (generation == _generation)
                        {
                            _modeGeneration = generation;
                            _submittedMode = mode;
                        }
                    }
                    if (pitch.HasValue)
                    {
                        RefreshConnection();
                        lock (Gate)
                        {
                            if (generation != _generation || !BindingCurrent() || inputStillCurrent?.Invoke() == false ||
                                connection != _connection || connection != CurrentConnection() || connection.BaseStream != _stream ||
                                connection.BaseStream?.IsOpen != true || connection.ReadOnly || connection.logreadmode ||
                                connection.giveComport)
                            { return Result(GimbalRequestOutcome.Unknown, "Mount mode may have been sent; target input was retired."); }
                        }
                        connection.setMountControl(system, component, pitch.Value * 100, roll.Value * 100, yaw * 100, false);
                    }
                    return Result(GimbalRequestOutcome.Submitted, "Command sent; acceptance not confirmed.");
                }).ConfigureAwait(false);
            }
            catch (Exception error)
            {
                return Result(GimbalRequestOutcome.Unknown, "Gimbal not confirmed. Check before retrying. " + error.Message);
            }
            finally { EndRequest(request); }
        }
        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
        private static GimbalRequestResult Result(GimbalRequestOutcome outcome, string message) =>
            new GimbalRequestResult(outcome, message);
    }
}
