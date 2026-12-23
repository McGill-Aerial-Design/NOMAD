// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;

namespace NOMAD.MissionPlanner
{
    // The input interlocks, the locks and the Safe of each payload. OutputController writes the commands and matches the ACKs.
    internal sealed class PayloadController
    {
        private sealed class State
        {
            internal int Confirmations;
            internal long FirstConfirmation;
            internal string Intent;
            internal readonly HashSet<string> NeutralInputs = new HashSet<string>();
            internal bool Known, Active;
            internal bool LastActivationBusy;
            // The last PWM that NOMAD wrote and whose outcome is not in doubt. Null when that is not known.
            internal int? TargetPwm;
            // The last PWM that NOMAD wrote, if it is not confirmed.
            internal int? SentPwm;
            internal long OutcomeTicks;
            internal string Status = "";
            // Safe requests until now. An axis and an activation compare it to see that a Safe retired them.
            internal int Safes;
            // An input control is at Safe, but it sent no Safe.
            internal bool UnsentSafe;
            // The aircraft of the Safe in progress, or null.
            internal OutputController.NativeTarget Safe;
        }
        internal static PayloadController Current { get; private set; }
        private readonly object _gate = new object();
        private NOMADConfig _config;
        internal IReadOnlyList<PayloadDefinition> Definitions { get; }
        private readonly Dictionary<string, State> _states = new Dictionary<string, State>();
        // An output without an accepted Safe after a Safe request or a command in doubt, with the reason. Only an accepted Safe
        // of the same output on the same aircraft removes it. A new connection, a different aircraft or new settings do not.
        private static readonly Dictionary<(int System, int Component, bool Relay, int Channel), string> Locks =
            new Dictionary<(int, int, bool, int), string>();
        private Task _pending = Task.CompletedTask;
        private bool _busy, _retired;
        private long _generation = -1;
        private static readonly object RepeatGate = new object();
        private static long _repeatUntil;
        private static bool _repeatPending;
        private static PayloadController _repeatOwner;
        private static string _repeatId;
        internal event Action<string> Changed;
        internal event Action<string> UnsentSafeChanged;
        internal static bool HasPendingWork
        {
            get
            {
                var owner = Current;
                if (owner != null) { lock (owner._gate) { if (owner._busy || owner.SafeOpen) { return true; } } }
                return RepeatBusy();
            }
        }

        private bool SafeOpen => _states.Values.Any(state => state.Safe != null);
        internal static bool SafeInProgress
        { get { var owner = Current; if (owner == null) { return false; } lock (owner._gate) { return owner.SafeOpen; } } }

        internal PayloadController(NOMADConfig config)
        {
            _config = config;
            Definitions = PayloadDefinition.Parse(config.ActuatorDefinitions);
            foreach (var definition in Definitions) { _states.Add(definition.Id, new State()); }
        }

        internal static void ApplyProfile(NOMADConfig config)
        {
            if (Current != null && !Current._retired && Current._config.HasSameOutputSettings(config))
            {
                lock (Current._gate)
                {
                    Current._config = config; Current.ResetInput();
                    foreach (var state in Current._states.Values) { state.UnsentSafe = false; }
                }
                return;
            }
            Shutdown();
            Current = new PayloadController(config);
        }
        internal static void Shutdown()
        {
            if (Current != null)
            {
                lock (Current._gate) { Current._retired = true; Current.ResetInput(); }
            }
            Current = null;
        }

        internal bool Owns(NOMADConfig config) => !_retired && ReferenceEquals(config, _config) && OutputController.IsCurrentProfile(config);
        internal PayloadDefinition Find(string id) => Definitions.FirstOrDefault(definition => definition.Id == id);
        internal string Status(string id)
        {
            lock (_gate) { return _states.TryGetValue(id, out var state) ? state.Status : "Output unavailable."; }
        }
        private static string Lock(PayloadDefinition definition, (int System, int Component) aircraft)
        {
            lock (Locks)
            { return Locks.TryGetValue((aircraft.System, aircraft.Component, definition.Relay, definition.Channel), out string text) ? text : null; }
        }
        // Null as text removes the lock.
        private static void SetLock(PayloadDefinition definition, OutputController.NativeTarget target, string text)
        {
            var output = ((int)target.System, (int)target.Component, definition.Relay, definition.Channel);
            lock (Locks) { if (text == null) { Locks.Remove(output); } else { Locks[output] = definition.Name + ": " + text; } }
        }
        // Why this payload is locked on the selected aircraft, or the status of its Safe. Null for each other payload.
        internal string Unconfirmed(string id)
        {
            var aircraft = OutputController.SelectedAircraft;
            lock (_gate)
            {
                return !_states.TryGetValue(id, out var state) ? null :
                    state.Safe?.System == aircraft.System && state.Safe.Component == aircraft.Component ? state.Status :
                    Lock(Find(id), aircraft);
            }
        }
        // Null after a gimbal command on the same channel.
        internal int? TargetPwm(string id)
        {
            lock (_gate)
            {
                return _states.TryGetValue(id, out var state) && state.TargetPwm.HasValue &&
                    !OutputController.GimbalWroteSince(Find(id).Channel, state.OutcomeTicks) ? state.TargetPwm : null;
            }
        }
        // Null after a Safe, a gimbal command on the same channel, or a change of the aircraft or link. NOMAD does not see
        // the commands of other sources.
        internal int? SentPwm(string id)
        {
            long generation = OutputController.Generation;
            lock (_gate)
            {
                return _states.TryGetValue(id, out var state) && state.SentPwm.HasValue && _generation == generation &&
                    !OutputController.GimbalWroteSince(Find(id).Channel, state.OutcomeTicks) ? state.SentPwm : null;
            }
        }
        // Without a lock, because an input check can call this while the output is locked.
        internal int Safes(string id) => _states.TryGetValue(id, out var state) ? Volatile.Read(ref state.Safes) : 0;
        // The status tells the operator why an axis does nothing after a Safe or a lost input.
        internal void SetAxisWaits(string id, bool waits)
        {
            const string text = " The axis does nothing until you move it to its center.";
            lock (_gate)
            {
                if (!_states.TryGetValue(id, out var state) || state.Safe != null || state.Status.EndsWith(text, StringComparison.Ordinal) == waits) { return; }
                state.Status = waits ? state.Status + text : state.Status.Substring(0, state.Status.Length - text.Length);
            }
            ShowStatus(id);
        }
        internal bool UnsentSafe(string id)
        { lock (_gate) { return _states.TryGetValue(id, out var state) && state.UnsentSafe; } }
        internal void SetUnsentSafe(string id, bool unsent)
        {
            lock (_gate)
            {
                if (!_states.TryGetValue(id, out var state) || state.UnsentSafe == unsent) { return; }
                state.UnsentSafe = unsent;
            }
            UnsentSafeChanged?.Invoke(id);
        }
        internal bool LastActivationWasBusy(string id)
        { lock (_gate) { return _states.TryGetValue(id, out var state) && state.LastActivationBusy; } }
        // Settings and the plugin exit wait here. A link that stays busy or stalls must not hold them, so the wait has a limit.
        // The Safe goes on after the limit, and Settings cannot save while it does.
        internal Task WaitForPendingAsync(int limitMs = 3000)
        { lock (_gate) { return _pending.IsCompleted ? Task.CompletedTask : Task.WhenAny(_pending, Task.Delay(limitMs)); } }
        private void ResetInput()
        {
            foreach (var state in _states.Values)
            { state.Confirmations = 0; state.Intent = null; state.NeutralInputs.Clear(); }
        }
        private void ObserveGeneration(long generation)
        {
            if (_generation == generation) { return; }
            _generation = generation;
            ResetInput();
            foreach (var state in _states.Values) { state.Known = false; state.TargetPwm = state.SentPwm = null; }
        }

        internal Task<string> ActAsync(string id, string operation, double? value = null,
            string source = "ui", string inputId = null, Func<bool> inputStillCurrent = null)
        {
            var target = OutputController.CaptureTarget(_config);
            lock (_gate)
            {
                var definition = Find(id);
                if (_retired || target == null || inputStillCurrent?.Invoke() == false || definition == null)
                { return Task.FromResult("Aircraft or input is unavailable; no command sent."); }
                ObserveGeneration(target.Generation);
                var state = _states[id];
                bool locked = Lock(definition, (target.System, target.Component)) != null;
                if ((source != "ui" && source != "hid") || (source == "ui" ? inputId != null : !InputBinding.Parse(_config.Inputs).Any(binding =>
                    binding.Id == inputId && binding.Authorizes(id, operation))))
                { return Task.FromResult("Invalid input source; no command sent."); }
                if (operation == "neutral" && source == "hid" && !value.HasValue)
                { state.NeutralInputs.Add(inputId); return Task.FromResult("Neutral input observed; no command sent."); }
                if (operation == "release_input" && source == "hid" && definition.Behavior == "ServoBidirectional")
                {
                    state.NeutralInputs.Remove(inputId);
                    if (!_busy && !state.Active && !locked) { return Task.FromResult("Input released; no command sent."); }
                    operation = "stop";
                }
                if (operation == "toggle" && (definition.Behavior == "ServoToggle" || definition.Behavior == "RelayToggle"))
                {
                    if (!state.Known) { return SetStatus(id, "Toggle state is unknown. Send Safe before using toggle."); }
                    operation = state.Active ? "safe" : "activate";
                }
                bool safe = operation == "safe" || operation == "stop";
                if ((safe && value.HasValue) || (!safe && (!definition.Operations.Contains(operation) ||
                    (operation == "position" ? !ValidPosition(value) : value.HasValue))))
                { return SetStatus(id, "Invalid payload action or position; no command sent."); }
                if (safe)
                {
                    state.LastActivationBusy = false;
                    Interlocked.Increment(ref state.Safes);
                    if (!definition.Relay)
                    {
                        GimbalController.NotifyServoInput(_config, definition.Channel, definition.Safe);
                        GimbalController.RetireStick(_config, definition.Channel);
                    }
                    // A Safe for the aircraft before a change does not hold the Safe for this aircraft.
                    if (state.Safe?.Generation == target.Generation) { return Task.FromResult(state.Status); }
                    state.Safe = target;
                    ResetInput();
                    state.Status = definition.Name + ": Safe requested. Nothing sent yet.";
                    SetLock(definition, target, "No accepted Safe on this aircraft. Check payload and use Safe.");
                    // From here, no activation of this payload writes again, and the servo gimbal waits.
                    var command = target.Open(definition.Relay ? MAVLink.MAV_CMD.DO_SET_RELAY : MAVLink.MAV_CMD.DO_SET_SERVO, true);
                    var sending = Task.Run(() => SafeAsync(definition, state, target, command));
                    _pending = _pending.IsCompleted ? sending : Task.WhenAll(_pending, sending);
                    ShowStatus(id);
                    return sending;
                }
                if (_busy || state.Safe != null || locked || RepeatBusy())
                { return SetStatus(id, "Payload busy or needs an explicit accepted Safe."); }
                if (source == "hid" && operation == "position" && !definition.Continuous)
                { return SetStatus(id, "Position input requires a nonhazardous payload without confirmations."); }
                if (!Confirmed(definition, state, operation, value, source, inputId))
                { return SetStatus(id, "Confirmation incomplete or neutral needed."); }
                if (!definition.Relay)
                {
                    int pwm = definition.ServoPwm(operation, value);
                    var axis = _config.SelectedGimbalAxes?.FirstOrDefault(item => item.Channel == definition.Channel);
                    if (axis != null && (definition.Timed || !axis.TryAngle(pwm, out _)))
                    { return SetStatus(id, "Payload output exceeds the active gimbal calibration; no command sent."); }
                    GimbalController.NotifyServoInput(_config, definition.Channel, pwm);
                }
                if (definition.Timed && !ReserveRepeat(definition.Id))
                { return SetStatus(id, "Another timed action is active."); }
                _busy = true;
                state.LastActivationBusy = false;
                var activating = ActivateAsync(definition, state, operation, value, target, inputStillCurrent, state.Safes);
                _pending = _pending.IsCompleted ? activating : Task.WhenAll(_pending, activating);
                return activating;
            }
        }

        private static bool ValidPosition(double? value) => value.HasValue && !double.IsNaN(value.Value) &&
            !double.IsInfinity(value.Value) && value >= 0 && value <= 1;
        private bool Confirmed(PayloadDefinition definition, State state, string operation, double? value, string source, string inputId)
        {
            if (definition.Confirmations == 0) { return true; }
            string intent = operation + ":" + value?.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + ":" + source + ":" + inputId;
            long now = Stopwatch.GetTimestamp();
            if (state.Intent != intent || now - state.FirstConfirmation > definition.WindowMs * (Stopwatch.Frequency / 1000.0))
            { state.Confirmations = 0; state.Intent = intent; }
            if (source == "hid" && definition.RequireNeutral && !state.NeutralInputs.Contains(inputId)) { return false; }
            state.NeutralInputs.Remove(inputId);
            if (state.Confirmations == 0) { state.FirstConfirmation = now; }
            if (++state.Confirmations < definition.Confirmations) { return false; }
            state.Confirmations = 0;
            return true;
        }

        private static bool RepeatBusy()
        {
            lock (RepeatGate) { return _repeatPending || Stopwatch.GetTimestamp() < _repeatUntil; }
        }
        private bool ReserveRepeat(string id)
        {
            lock (RepeatGate)
            {
                if (_repeatPending || Stopwatch.GetTimestamp() < _repeatUntil) { return false; }
                _repeatOwner = this;
                _repeatId = id;
                _repeatPending = true;
                return true;
            }
        }
        private void CompleteRepeat(PayloadDefinition definition, bool repeatAttempted)
        {
            lock (RepeatGate)
            {
                // An accepted Safe ended the repeat already.
                if (_repeatOwner != this || _repeatId != definition.Id || !_repeatPending) { return; }
                _repeatPending = false;
                int duration = definition.Behavior == "RelayPulse" ? definition.PulseMs : definition.HoldMs;
                _repeatUntil = repeatAttempted ? Stopwatch.GetTimestamp() + (long)(duration * (Stopwatch.Frequency / 1000.0)) : 0;
            }
        }

        private const string InDoubt = "sent, not confirmed: the ACK can be that of a different command. Check payload";
        private async Task<string> ActivateAsync(PayloadDefinition definition, State state, string operation,
            double? value, OutputController.NativeTarget target, Func<bool> current, int safes)
        {
            bool attempted = false;
            bool relayOff = false;
            bool repeatAttempted = false;
            int? written = null;
            // A Safe of this payload, new settings, the exit or a different aircraft ends the repeats of the command.
            bool Stopped() => _retired || safes != Volatile.Read(ref state.Safes) || !target.IsCurrent;
            bool StillCurrent() => !Stopped() && current?.Invoke() != false;
            Task<bool?> Send(MAVLink.MAV_CMD command, float p1, float p2, float p3 = 0, float p4 = 0) =>
                target.SendPayloadAsync(command, p1, p2, p3, p4, StillCurrent, Stopped);
            Task<string> Show(string message)
            {
                // A Safe of this payload tells the status.
                lock (_gate) { if (safes != state.Safes) { return Task.FromResult(state.Status); } }
                return SetStatus(definition.Id, message);
            }
            // Null: no certain answer.
            Task<string> Finish(bool? ack, bool locks, string message, bool sent = true)
            {
                bool same = target.IsCurrent;
                lock (_gate)
                {
                    // A Safe of this payload set the lock.
                    if (safes != state.Safes) { return Task.FromResult(state.Status); }
                    if (locks || !same) { SetLock(definition, target, message); }
                    state.Known = ack == true && same;
                    state.Active = ack != false;
                    state.TargetPwm = state.Known ? written : null;
                    state.SentPwm = ack == null && sent ? written : null;
                    state.OutcomeTicks = Stopwatch.GetTimestamp();
                }
                return Show(message);
            }
            try
            {
                if (definition.Behavior == "ServoBidirectional")
                {
                    float trim = await target.ReadParameterAsync("SERVO" + definition.Channel + "_TRIM").ConfigureAwait(false);
                    if (trim != definition.Safe)
                    { return await Show("Live SERVO" + definition.Channel + "_TRIM must equal profile safe/neutral PWM; no activation sent."); }
                }
                if (!StillCurrent()) { return await Show("Input retired; no activation sent."); }
                if (definition.Behavior == "RelayPulse")
                {
                    attempted = true;
                    bool? off = await Send(MAVLink.MAV_CMD.DO_SET_RELAY, definition.Channel, 0).ConfigureAwait(false);
                    relayOff = true;
                    if (off == false) { return await Show("Relay initialization was rejected; pulse not started."); }
                    if (off == null)
                    { return await Finish(null, true, "Relay initialization " + InDoubt + " and use Safe. Pulse not started."); }
                    lock (_gate) { if (!Stopped()) { state.Known = true; state.Active = false; } }
                }
                if (!StillCurrent()) { return await Show("Input retired; no activation sent."); }
                int pwm = definition.ServoPwm(operation, value);
                attempted = true;
                if (!definition.Relay) { written = pwm; }
                bool? ack;
                if (definition.Behavior == "RelayPulse")
                { repeatAttempted = true; ack = await Send(MAVLink.MAV_CMD.DO_REPEAT_RELAY, definition.Channel, 1, 2 * definition.PulseMs / 1000f).ConfigureAwait(false); }
                else if (definition.Behavior == "ServoBidirectional")
                { repeatAttempted = true; ack = await Send(MAVLink.MAV_CMD.DO_REPEAT_SERVO, definition.Channel, pwm, 1, 2 * definition.HoldMs / 1000f).ConfigureAwait(false); }
                else
                { ack = await Send(definition.Relay ? MAVLink.MAV_CMD.DO_SET_RELAY : MAVLink.MAV_CMD.DO_SET_SERVO,
                    definition.Channel, definition.Relay ? 1 : pwm).ConfigureAwait(false); }
                if (!target.IsCurrent) { return await Finish(ack, true, "Aircraft changed. Check payload and use Safe."); }
                // Each new position of a continuous payload replaces the one before, so doubt about one does not lock it.
                return await Finish(ack, ack == null && !definition.Continuous, ack == true ? "Command accepted." : ack == false ?
                    "Command not confirmed. Check payload." : "Command " + InDoubt + (definition.Continuous ? "." : " and use Safe."));
            }
            catch (OutputController.NativeRequestBusyException)
            {
                repeatAttempted = false;
                lock (_gate) { state.LastActivationBusy = true; }
                return await Show("Mission Planner is busy; no activation sent.");
            }
            // Nothing of this action went out, so it does not change what NOMAD knows of the payload.
            catch (OutputController.CommandNotSentException error) when (!relayOff)
            {
                repeatAttempted = false;
                return await Show(error.Message);
            }
            catch (Exception error)
            {
                string message = "Payload outcome uncertain. Check payload and use Safe. " + error.Message;
                if (attempted) { return await Finish(null, true, message, OutputController.NoAnswer(error)); }
                lock (_gate) { state.Known = false; }
                return await Show(message);
            }
            finally
            {
                if (definition.Timed) { CompleteRepeat(definition, repeatAttempted); }
                lock (_gate) { _busy = false; }
            }
        }

        // NOMAD writes a Safe at once, also on a busy link, and again until the aircraft answers. A Safe never holds the link.
        // The Safe stopped the activation of its payload before the first write, so nobody sends the activation after it.
        private async Task<string> SafeAsync(PayloadDefinition definition, State state,
            OutputController.NativeTarget target, OutputController.OutputCommand command)
        {
            bool sent = false;
            string outcome = null;
            try
            {
                while (!command.Accepted.HasValue && target.IsCurrent)
                {
                    if (!target.SafeIsNext(command))
                    {
                        await Task.Delay(OutputController.AnswerPollMs).ConfigureAwait(false);
                        continue;
                    }
                    // The write puts the target in doubt until the answer comes.
                    lock (_gate) { if (state.Safe == target) { state.TargetPwm = state.SentPwm = null; } }
                    try
                    {
                        if (!target.Write(command, () => true, definition.Channel, definition.Relay ? 0 : definition.Safe)) { continue; }
                        sent = true;
                        SafeStatus(definition, state, target, "Safe sent, not confirmed. NOMAD sends it again until the aircraft answers.");
                    }
                    // An automatic Safe has no operator who sends it again.
                    catch (Exception error)
                    {
                        sent = true;
                        SafeStatus(definition, state, target, "Safe not confirmed: the last write failed. NOMAD tries again. " + error.Message);
                    }
                }
            }
            catch (Exception error) { outcome = "Safe not confirmed. Check payload. " + error.Message; }
            finally { OutputController.NativeTarget.Close(command); }
            bool? answer = command.Accepted;
            bool accepted = answer == true, current = target.IsCurrent;
            outcome = accepted ? "Safe accepted." : answer == false ? "The aircraft rejected Safe. Check payload." :
                outcome ?? "Aircraft or link changed. Safe " + (sent ? "not confirmed" : "not sent") + ". Check payload.";
            lock (_gate)
            {
                if (accepted) { SetLock(definition, target, null); }
                // After an aircraft change, a newer Safe can own this payload. Then this result is only for its caller.
                if (state.Safe != target) { return definition.Name + ": " + outcome; }
                state.Safe = null;
                state.LastActivationBusy = false;
                state.Active = false;
                state.Known = accepted && current;
                if (!accepted) { SetLock(definition, target, outcome); }
                if (!definition.Relay && sent) { state.TargetPwm = state.Known ? definition.Safe : (int?)null; }
                state.OutcomeTicks = Stopwatch.GetTimestamp();
                if (accepted)
                {
                    lock (RepeatGate)
                    {
                        if (_repeatOwner == this && _repeatId == definition.Id)
                        { _repeatPending = false; _repeatUntil = 0; }
                    }
                }
            }
            return await SetStatus(definition.Id, definition.Name + ": " + outcome);
        }

        private void SafeStatus(PayloadDefinition definition, State state, OutputController.NativeTarget target, string message)
        {
            lock (_gate)
            {
                if (state.Safe != target) { return; }
                state.Status = definition.Name + ": " + message;
            }
            ShowStatus(definition.Id);
        }

        // A page that cannot show the status must not stop the Safe.
        private void ShowStatus(string id)
        {
            try { Changed?.Invoke(id); }
            catch (Exception error) { Log.Warn("Payload status was not shown: " + error.Message); }
        }

        // While a Safe is in progress, only the Safe tells the status of its payload.
        private Task<string> SetStatus(string id, string message)
        {
            lock (_gate)
            {
                var state = _states[id];
                if (state.Safe != null) { return Task.FromResult(state.Status); }
                state.Status = message;
            }
            Changed?.Invoke(id);
            return Task.FromResult(message);
        }
    }
}
