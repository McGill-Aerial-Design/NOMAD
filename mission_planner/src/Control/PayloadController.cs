// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;

namespace NOMAD.MissionPlanner
{
    // Only local input interlocks live here; Mission Planner owns command ACKs and retries.
    internal sealed class PayloadController
    {
        private sealed class State
        {
            internal int Confirmations;
            internal long FirstConfirmation;
            internal string Intent;
            internal readonly HashSet<string> NeutralInputs = new HashSet<string>();
            internal bool Known, Active, Recovery;
            internal bool LastActivationBusy;
            // The last PWM that NOMAD wrote and whose outcome is not in doubt. Null when that is not known.
            internal int? TargetPwm;
            // The last PWM that NOMAD wrote, if it is not confirmed.
            internal int? SentPwm;
            internal long OutcomeTicks;
            internal string Status = "";
            // The last result of a command. A refused action changes the status, but not this text.
            internal string Outcome = "";
            // Safe requests until now. An axis compares it to see that a Safe retired it.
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
        private const int SafePollMs = 50;
        // The longest time to the next normal Safe after one without an answer, and the time that a termination request keeps
        // the link free of such a Safe. A test can use a different time.
        internal static int SafeRetryMs = 10000;
        // The end of the last activation, also of an earlier controller. Mission Planner sends nothing of it again after this.
        private static long _activationEnded;
        private Task _pending = Task.CompletedTask, _activation = Task.CompletedTask;
        private bool _busy, _stopping, _stopRequested, _retired;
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
                if (owner != null) { lock (owner._gate) { if (owner._busy || owner._stopping) { return true; } } }
                return RepeatBusy();
            }
        }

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
            var old = Current;
            Shutdown();
            Current = new PayloadController(config);
            if (old != null) { Current.KeepLocks(old); }
        }
        // New settings do not move a payload, so a payload without a confirmed Safe stays locked, also on a new channel.
        private void KeepLocks(PayloadController old)
        {
            foreach (var definition in Definitions)
            {
                lock (old._gate)
                {
                    if (!old._states.TryGetValue(definition.Id, out var before) || (!before.Recovery && before.Safe == null))
                    { continue; }
                }
                var state = _states[definition.Id];
                state.Recovery = true;
                state.Status = state.Outcome = definition.Name +
                    ": No accepted Safe before the settings changed. Check payload and use Safe.";
            }
        }
        internal static void Shutdown()
        {
            if (Current != null)
            {
                lock (Current._gate) { Current._retired = true; Current._stopRequested = true; Current.ResetInput(); }
            }
            Current = null;
        }

        internal bool Owns(NOMADConfig config) => !_retired && ReferenceEquals(config, _config) && OutputController.IsCurrentProfile(config);
        internal PayloadDefinition Find(string id) => Definitions.FirstOrDefault(definition => definition.Id == id);
        internal string Status(string id)
        {
            lock (_gate) { return _states.TryGetValue(id, out var state) ? state.Status : "Output unavailable."; }
        }
        // The last result of a payload that has no accepted Safe after a Safe or a command in doubt. Null for each other payload.
        internal string Unconfirmed(string id)
        {
            lock (_gate)
            {
                return !_states.TryGetValue(id, out var state) ? null : state.Safe != null ? state.Status :
                    state.Recovery ? state.Outcome : null;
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
        { lock (_gate) { return _states.TryGetValue(id, out var state) && state.LastActivationBusy && !state.Recovery; } }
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
                if ((source != "ui" && source != "hid") || (source == "ui" ? inputId != null : !InputBinding.Parse(_config.Inputs).Any(binding =>
                    binding.Id == inputId && binding.Authorizes(id, operation))))
                { return Task.FromResult("Invalid input source; no command sent."); }
                if (operation == "neutral" && source == "hid" && !value.HasValue)
                { state.NeutralInputs.Add(inputId); return Task.FromResult("Neutral input observed; no command sent."); }
                if (operation == "release_input" && source == "hid" && definition.Behavior == "ServoBidirectional")
                {
                    state.NeutralInputs.Remove(inputId);
                    if (!_busy && !state.Active && !state.Recovery) { return Task.FromResult("Input released; no command sent."); }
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
                    _stopping = true;
                    _stopRequested = true;
                    ResetInput();
                    state.Status = definition.Name + ": Safe requested. Nothing sent yet.";
                    OutputController.BeginSafe();
                    var activation = _activation;
                    var sending = Task.Run(() => SafeAsync(definition, state, target, activation));
                    _pending = _pending.IsCompleted ? sending : Task.WhenAll(_pending, sending);
                    ShowStatus(id);
                    return sending;
                }
                if (_busy || _stopping || state.Recovery || RepeatBusy())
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
                _stopRequested = false;
                var activating = ActivateAsync(definition, state, operation, value, target, inputStillCurrent);
                _pending = _activation = activating;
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
                if (_repeatOwner != this || _repeatId != definition.Id) { return; }
                _repeatPending = false;
                int duration = definition.Behavior == "RelayPulse" ? definition.PulseMs : definition.HoldMs;
                _repeatUntil = repeatAttempted ? Stopwatch.GetTimestamp() + (long)(duration * (Stopwatch.Frequency / 1000.0)) : 0;
            }
        }

        private const string InDoubt = "sent, not confirmed: the ACK can be that of a different command. Check payload";
        private async Task<string> ActivateAsync(PayloadDefinition definition, State state, string operation,
            double? value, OutputController.NativeTarget target, Func<bool> current)
        {
            bool attempted = false;
            bool relayOff = false;
            bool repeatAttempted = false;
            int? written = null;
            bool StillCurrent() => !_retired && !_stopRequested && target.IsCurrent && current?.Invoke() != false;
            try
            {
                if (definition.Behavior == "ServoBidirectional")
                {
                    float trim = await target.ReadParameterAsync("SERVO" + definition.Channel + "_TRIM").ConfigureAwait(false);
                    if (trim != definition.Safe)
                    { return await SetStatus(definition.Id, "Live SERVO" + definition.Channel + "_TRIM must equal profile safe/neutral PWM; no activation sent."); }
                }
                if (!StillCurrent()) { return await SetStatus(definition.Id, "Input retired; no activation sent."); }
                if (definition.Behavior == "RelayPulse")
                {
                    attempted = true;
                    bool? off = await target.SendPayloadAsync(MAVLink.MAV_CMD.DO_SET_RELAY, definition.Channel, 0, current: StillCurrent).ConfigureAwait(false);
                    relayOff = true;
                    if (off == false) { return await SetStatus(definition.Id, "Relay initialization was rejected; pulse not started."); }
                    if (off == null)
                    {
                        lock (_gate) { state.Known = false; state.Recovery = true; }
                        return await SetOutcome(definition.Id, "Relay initialization " + InDoubt + " and use Safe. Pulse not started.");
                    }
                    lock (_gate)
                    {
                        state.Known = target.IsCurrent;
                        state.Active = false;
                        state.Recovery |= !state.Known;
                    }
                }
                if (!StillCurrent()) { return await SetStatus(definition.Id, "Input retired; no activation sent."); }
                int pwm = definition.ServoPwm(operation, value);
                attempted = true;
                if (!definition.Relay) { written = pwm; }
                bool? ack;
                if (definition.Behavior == "RelayPulse")
                { repeatAttempted = true; ack = await target.SendPayloadAsync(MAVLink.MAV_CMD.DO_REPEAT_RELAY, definition.Channel, 1, 2 * definition.PulseMs / 1000f, current: StillCurrent).ConfigureAwait(false); }
                else if (definition.Behavior == "ServoBidirectional")
                { repeatAttempted = true; ack = await target.SendPayloadAsync(MAVLink.MAV_CMD.DO_REPEAT_SERVO, definition.Channel, pwm, 1, 2 * definition.HoldMs / 1000f, StillCurrent).ConfigureAwait(false); }
                else
                { ack = await target.SendPayloadAsync(definition.Relay ? MAVLink.MAV_CMD.DO_SET_RELAY : MAVLink.MAV_CMD.DO_SET_SERVO,
                    definition.Channel, definition.Relay ? 1 : pwm, current: StillCurrent).ConfigureAwait(false); }
                lock (_gate)
                {
                    state.Known = ack == true && target.IsCurrent;
                    // A Safe that was written directly during this command puts the outcome in doubt.
                    state.TargetPwm = state.Known && state.Safe == null ? written : null;
                    state.SentPwm = ack == null && state.Safe == null ? written : null;
                    state.OutcomeTicks = Stopwatch.GetTimestamp();
                    state.Active = ack != false;
                    // Each new position of a continuous payload replaces the one before, so doubt about one does not lock it.
                    if (!target.IsCurrent || (ack == null && !definition.Continuous)) { state.Recovery = true; }
                }
                if (!target.IsCurrent)
                { return await SetOutcome(definition.Id, "Aircraft changed. Check payload state."); }
                return await SetOutcome(definition.Id, ack == true ? "Command accepted." : ack == false ?
                    "Command not confirmed. Check payload." : "Command " + InDoubt + (definition.Continuous ? "." : " and use Safe."));
            }
            catch (OutputController.NativeRequestBusyException)
            {
                repeatAttempted = false;
                lock (_gate) { state.LastActivationBusy = true; }
                return await SetStatus(definition.Id, "Mission Planner is busy; no activation sent.");
            }
            // Nothing of this action went out, so it does not change what NOMAD knows of the payload.
            catch (OutputController.CommandNotSentException error) when (!relayOff)
            {
                repeatAttempted = false;
                return await SetStatus(definition.Id, error.Message);
            }
            catch (Exception error)
            {
                lock (_gate)
                {
                    state.Recovery |= attempted;
                    state.Known = false;
                    if (attempted && !(error is OutputController.CommandNotSentException))
                    {
                        state.TargetPwm = null;
                        state.SentPwm = OutputController.NoAnswer(error) && state.Safe == null ? written : null;
                        state.OutcomeTicks = Stopwatch.GetTimestamp();
                    }
                }
                return await SetOutcome(definition.Id, "Payload outcome uncertain. Check payload and use Safe. " + error.Message);
            }
            finally
            {
                if (definition.Timed) { CompleteRepeat(definition, repeatAttempted); }
                lock (_gate) { _busy = false; }
                Interlocked.Exchange(ref _activationEnded, Stopwatch.GetTimestamp());
            }
        }

        // A Safe goes out at once, also on a busy link. While the link is busy, it is written directly each second. When the
        // link is free, one normal Safe with ACK and native retries always follows: Mission Planner can send a pending
        // activation again after the direct write. Only the ACK of the normal Safe unlocks the payload. If that ACK can be
        // the answer to a different command, the Safe goes out again when no such answer can come. If no ACK comes, the direct
        // writes go on also on a free link, and a normal Safe follows after the next heartbeat of the aircraft.
        private async Task<string> SafeAsync(PayloadDefinition definition, State state,
            OutputController.NativeTarget target, Task activation)
        {
            var command = definition.Relay ? MAVLink.MAV_CMD.DO_SET_RELAY : MAVLink.MAV_CMD.DO_SET_SERVO;
            float safe = definition.Relay ? 0 : definition.Safe;
            bool attempted = false, accepted = false, current = false, ackInDoubt = false;
            long? lastWrite = null;
            string outcome = null;
            // The end of the last normal Safe, if it got no answer.
            DateTime? unanswered = null;
            long unansweredTicks = 0;
            const string noAnswer = "Safe not confirmed. NOMAD sends it again until the aircraft answers.";
            // A normal Safe without an answer keeps the link for 8 s, so a termination request comes first here, and its next
            // try finds a free link.
            bool CanAnswer() => !OutputController.TerminationIn(SafeRetryMs) && (target.HeardSince(unanswered.Value) ||
                Stopwatch.GetTimestamp() - unansweredTicks >= SafeRetryMs * (Stopwatch.Frequency / 1000.0));
            // Each write puts the target in doubt until its own ACK comes.
            void ClearTarget() { lock (_gate) { if (state.Safe == target) { state.TargetPwm = state.SentPwm = null; } } }
            void WriteFailed(Exception error) => SafeStatus(definition, state, target, "Safe not confirmed: the last write failed. " +
                "NOMAD tries again each second. " + error.Message);
            try
            {
                while (outcome == null && target.IsCurrent)
                {
                    // The activation writes its own state last, so its end comes before the normal Safe.
                    bool free = activation.IsCompleted && !target.SafeMustWait;
                    // On a free link, a write now would put the next ACK in doubt again. While a different Safe uses the link,
                    // a write would put the ACK of that Safe in doubt. On a busy link, the direct writes go on, although each one
                    // extends the doubt: the normal Safe can be lost and the link can stay busy, and then no Safe would go out.
                    if (ackInDoubt && (OutputController.SafeUsesLink || (free && target.LateAckPossible(command))))
                    { await Task.Delay(SafePollMs).ConfigureAwait(false); }
                    else if (free && (!unanswered.HasValue || CanAnswer()))
                    {
                        ClearTarget();
                        SafeStatus(definition, state, target, unanswered.HasValue ? noAnswer : "Sending Safe. Not confirmed yet.");
                        try
                        {
                            bool? ack = await target.SendPayloadAsync(command, definition.Channel, safe,
                                safeAfter: Interlocked.Read(ref _activationEnded)).ConfigureAwait(false);
                            attempted = true;
                            unanswered = null;
                            ackInDoubt = !ack.HasValue;
                            accepted = ack == true;
                            if (ackInDoubt)
                            {
                                SafeStatus(definition, state, target, "Safe sent, not confirmed: the ACK can be that of a " +
                                    "different command. NOMAD sends it again after 2 s.");
                            }
                            else { outcome = accepted ? "Safe accepted." : "The aircraft rejected Safe. Check payload."; }
                        }
                        // A different request took the link first, or the aircraft changed.
                        catch (InvalidOperationException error) when (error is OutputController.NativeRequestBusyException ||
                            error is OutputController.CommandNotSentException)
                        { await Task.Delay(SafePollMs).ConfigureAwait(false); }
                        catch (Exception error)
                        {
                            attempted = true;
                            if (OutputController.NoAnswer(error))
                            {
                                ackInDoubt = false;
                                unanswered = DateTime.UtcNow;
                                unansweredTicks = Stopwatch.GetTimestamp();
                                SafeStatus(definition, state, target, noAnswer);
                            }
                            else
                            {
                                // An automatic Safe has no operator who sends it again.
                                WriteFailed(error);
                                await Task.Delay(1000).ConfigureAwait(false);
                            }
                        }
                    }
                    else if (lastWrite == null || Stopwatch.GetTimestamp() - lastWrite >= Stopwatch.Frequency)
                    {
                        lastWrite = Stopwatch.GetTimestamp();
                        attempted = true;
                        ClearTarget();
                        try
                        {
                            if (target.WriteDirect(command, definition.Channel, safe))
                            {
                                SafeStatus(definition, state, target, unanswered.HasValue ? noAnswer :
                                    "Safe sent, not confirmed: the link is busy. " +
                                    "NOMAD sends it again each second. The payload can move again until Safe is accepted.");
                            }
                        }
                        catch (Exception error) { WriteFailed(error); }
                    }
                    else { await Task.Delay(SafePollMs).ConfigureAwait(false); }
                }
                current = target.IsCurrent;
                if (!current)
                { outcome = "Aircraft or link changed. Safe " + (attempted ? "not confirmed" : "not sent") + ". Check payload."; }
            }
            catch (Exception error) { outcome = "Safe not confirmed. Check payload. " + error.Message; }
            finally { OutputController.EndSafe(); }
            lock (_gate)
            {
                // After an aircraft change, a newer Safe can own this payload. Then this result is only for its caller.
                if (state.Safe != target) { return definition.Name + ": " + outcome; }
                state.Safe = null;
                _stopping = _states.Values.Any(other => other.Safe != null);
                state.LastActivationBusy = false;
                state.Active = false;
                state.Known = accepted && current;
                state.Recovery = !state.Known;
                if (!definition.Relay && attempted) { state.TargetPwm = state.Known ? definition.Safe : (int?)null; }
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
            return await SetOutcome(definition.Id, definition.Name + ": " + outcome);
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

        private Task<string> SetOutcome(string id, string message)
        {
            lock (_gate) { _states[id].Outcome = message; }
            return SetStatus(id, message);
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
