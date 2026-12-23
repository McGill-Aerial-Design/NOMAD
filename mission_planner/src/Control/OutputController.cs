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
        // The native request of a payload Safe uses the link now.
        private static bool _safeUsesLink;
        private static long BeginRequest(MAVLinkInterface connection, bool safe = false)
        {
            lock (Gate)
            {
                _payloadBusy = true; _safeUsesLink = safe; _requestConnection = connection;
                return ++_request;
            }
        }
        private static void EndRequest(long request)
        { lock (Gate) { if (request == _request) { _payloadBusy = _safeUsesLink = false; _requestConnection = null; } } }
        // Payload Safe requests that have not ended. While there is one, each other NOMAD request is refused as busy.
        private static int _safeRequests;
        internal static void BeginSafe() { lock (Gate) { _safeRequests++; } }
        internal static void EndSafe() { lock (Gate) { _safeRequests--; } }
        // Termination requests that have not ended. While there is one, no payload Safe takes the link.
        private static int _terminations;
        // A Safe or a termination that has not ended goes before each other NOMAD request.
        private static bool SafetyRequest => _safeRequests != 0 || _terminations != 0;
        // Mission Planner matches an ACK by command only. doCommandAsync waits 2000 ms for an ACK, then it takes the ACK as
        // lost and sends the command again. NOMAD uses the same time as the longest time that an ACK is on its way.
        private static readonly long AckWait = 2 * Stopwatch.Frequency;
        // A command whose ACK can still come. Mission Planner makes a new stream for each connection, and an ACK comes on the
        // stream of its command.
        private sealed class LateAck
        {
            internal object Stream;
            internal MAVLink.MAV_CMD Command;
            internal float Channel, Value;
            // The time before the write of a payload Safe. 0 for each other command.
            internal long SafeStart;
            // The time when NOMAD wrote or ended the command.
            internal long Time;
        }
        private static readonly List<LateAck> LateAcks = new List<LateAck>();
        private static void ExpectLateAck(object stream, MAVLink.MAV_CMD command, float channel, float value, long safeStart)
        {
            lock (Gate)
            {
                long now = Stopwatch.GetTimestamp();
                // One native request takes 8 s, and each check looks back 2 s before it. The last command that is not a Safe
                // is enough, because each one gives a doubt.
                LateAcks.RemoveAll(ack => now - ack.Time > 10 * AckWait ||
                    (safeStart == 0 && ack.SafeStart == 0 && ack.Stream == stream && ack.Command == command));
                LateAcks.Add(new LateAck { Stream = stream, Command = command, Channel = channel, Value = value,
                    SafeStart = safeStart, Time = now });
            }
        }
        // With safeAfter, the same Safe does not count if NOMAD wrote it after this time: its ACK tells the same.
        private static bool LateAckSince(object stream, MAVLink.MAV_CMD command, long time, float channel = 0, float value = 0,
            long? safeAfter = null)
        {
            lock (Gate)
            {
                return LateAcks.Any(ack => ack.Stream == stream && ack.Command == command && ack.Time > time &&
                    !(ack.SafeStart > safeAfter && ack.Channel == channel && ack.Value == value));
            }
        }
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
        // Own: the ACK is that of this command. It is false if an ACK of a different command could come in its place.
        // safeAfter: only for a payload Safe, the end of the last activation. The ACK of the same Safe after this time counts.
        private static async Task<(bool Accepted, bool Own)> CommandAsync(MAVLinkInterface connection, byte system,
            byte component, MAVLink.MAV_CMD command, float p1, float p2, float p3, float p4, bool acknowledge,
            long? safeAfter = null)
        {
            long start = Stopwatch.GetTimestamp();
            object stream = connection.BaseStream;
            bool own = false, onlyAck = false;
            try
            {
                Task<bool> Send() => connection.doCommandAsync(system, component, command, p1, p2, p3, p4, 0, 0, 0, acknowledge);
                // Without an ACK, doCommandAsync never sets giveComport.
                bool accepted = await (acknowledge ? ReleaseOnFaultAsync(connection, Send) : Send()).ConfigureAwait(false);
                own = acknowledge && !LateAckSince(stream, command, start - AckWait, p1, p2, safeAfter);
                onlyAck = own && !LateAckSince(stream, command, start - AckWait);
                return (accepted, own);
            }
            finally
            {
                // Without its own ACK in the first attempt, this command leaves an ACK on its way.
                if (!onlyAck || Stopwatch.GetTimestamp() - start >= AckWait)
                { ExpectLateAck(stream, command, p1, p2, safeAfter.HasValue ? start : 0); }
            }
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
                // An ACK that can still come stays: the operator can select the old link again in that time.
                long now = Stopwatch.GetTimestamp();
                LateAcks.RemoveAll(ack => ack.Stream != stream && now - ack.Time > AckWait);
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
                if (_payloadBusy || SafetyRequest || connection.giveComport)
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
                        if (SafetyRequest)
                        { return Result(GimbalRequestOutcome.Busy, "A payload Safe or a termination goes first; no gimbal command was sent."); }
                    }
                    if (axes.Length != 0)
                    {
                        bool dispatched = false;
                        foreach (var axis in axes)
                        {
                            RefreshConnection();
                            lock (Gate)
                            {
                                if (generation != _generation || !BindingCurrent() || inputStillCurrent?.Invoke() == false ||
                                    connection != _connection || connection != CurrentConnection() || connection.BaseStream != _stream ||
                                    connection.BaseStream?.IsOpen != true || connection.ReadOnly || connection.logreadmode || connection.giveComport)
                                { return Result(dispatched ? GimbalRequestOutcome.Unknown : GimbalRequestOutcome.NotSent,
                                    "Servo gimbal input changed; already-dispatched commands may finish."); }
                                // An axis that waits for its ACK can hold the link for 8 s. The stream without ACK takes
                                // only its write time, so it finishes and tracking goes on later.
                                if (dispatched && acknowledgeServos && SafetyRequest)
                                { return Result(GimbalRequestOutcome.Unknown,
                                    "A payload Safe or a termination goes first; the other gimbal axes were not sent."); }
                                GimbalWrites[axis.Channel] = Stopwatch.GetTimestamp();
                            }
                            axis.TryPwm(axis.Axis == "Pitch" ? pitch.Value : axis.Axis == "Roll" ? roll.Value : yaw, out int pwm);
                            dispatched = true;
                            if (!(await CommandAsync(connection, system, component, MAVLink.MAV_CMD.DO_SET_SERVO,
                                axis.Channel, pwm, 0, 0, acknowledgeServos).ConfigureAwait(false)).Accepted)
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
