// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;

namespace NOMAD.MissionPlanner
{
    // The input interlocks, the locks and the Safe of each payload. OutputController writes the commands and reads the reports of
    // the outputs.
    internal sealed class PayloadController
    {
        private sealed class State
        {
            internal int Confirmations;
            // LastPress: the last press or release of a confirmation.
            internal long FirstConfirmation, LastPress;
            internal string Intent;
            internal readonly HashSet<string> NeutralInputs = new HashSet<string>();
            internal bool Known, Active;
            // The input control whose last activation did not go out: the link was busy or stalled, or the input changed. An
            // axis tries it again. Null for the panel: an axis must not move the payload after a click there.
            internal volatile string Unsent;
            // The last PWM that NOMAD wrote and that the aircraft reported. Null when that is not known.
            internal int? TargetPwm;
            // The last PWM that NOMAD wrote, if it is not confirmed.
            internal int? SentPwm;
            // Activations that went out until now. A new position ends the confirmation of the one before.
            internal int Activations;
            // The aircraft and connection (generation) of the last one, and of the last Safe request.
            internal long ActivationGeneration, SafeGeneration;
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
        // An output without a confirmed Safe after a Safe request or a command in doubt, with the reason. Only a confirmed Safe
        // of the same output on the same aircraft removes it. A new connection, a different aircraft or new settings do not.
        private static readonly Dictionary<(int System, int Component, bool Relay, int Channel), string> Locks =
            new Dictionary<(int, int, bool, int), string>();
        private Task _pending = Task.CompletedTask;
        private bool _busy, _retired;
        private long _generation = -1, _planGeneration = -1;
        private static readonly object RepeatGate = new object();
        private static long _repeatUntil;
        private static bool _repeatPending;
        private static PayloadController _repeatOwner;
        private static string _repeatId;
        internal event Action<string> Changed;
        internal event Action<string> UnsentSafeChanged;
        // Settings wait for this. A Safe does not hold them: new settings end it, and its payload stays locked.
        internal static bool ActivationInProgress
        {
            get
            {
                var owner = Current;
                if (owner != null) { lock (owner._gate) { if (owner._busy) { return true; } } }
                return RepeatBusy();
            }
        }
        internal static bool HasPendingWork => ActivationInProgress || AnySafeInProgress;
        internal bool SafeInProgress(string id)
        { lock (_gate) { return _states.TryGetValue(id, out var state) && state.Safe != null; } }
        private static bool AnySafeInProgress
        {
            get
            {
                var owner = Current;
                if (owner == null) { return false; }
                lock (owner._gate) { return owner._states.Values.Any(state => state.Safe != null); }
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
            var definition = Find(id);
            if (definition == null) { return null; }
            lock (_gate)
            {
                var state = _states[id];
                return state.Safe?.System == aircraft.System && state.Safe.Component == aircraft.Component ? state.Status :
                    Lock(definition, aircraft);
            }
        }
        // Both are null after a command of the gimbal or of Mission Planner to the same output, or a change of the aircraft or
        // link. NOMAD does not see the commands of RC or a mission.
        internal int? TargetPwm(string id) => Shown(id, state => state.TargetPwm);
        internal int? SentPwm(string id) => Shown(id, state => state.SentPwm);
        private int? Shown(string id, Func<State, int?> pwm)
        {
            long generation = OutputController.Generation;
            var aircraft = OutputController.SelectedAircraft;
            lock (_gate)
            {
                return _states.TryGetValue(id, out var state) && _generation == generation &&
                    !OutputController.OtherWroteSince(aircraft, false, Find(id).Channel, state.OutcomeTicks) ? pwm(state) : null;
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
        internal bool ConfirmationOpen(string id)
        { lock (_gate) { return _states.TryGetValue(id, out var state) && state.Confirmations > 0; } }
        // Stopwatch ticks. A test can stop this clock.
        internal static Func<long> Clock = Stopwatch.GetTimestamp;
        internal bool LastActivationUnsent(string id, string inputId)
        { lock (_gate) { return _states.TryGetValue(id, out var state) && state.Unsent != null && state.Unsent == inputId; } }
        // Settings and the plugin exit wait here. A link that stays busy or stalls must not hold them, so the wait has a limit.
        // An activation goes on after the limit, and Settings cannot save while it does.
        internal Task WaitForPendingAsync(int limitMs = 3000)
        { lock (_gate) { return _pending.IsCompleted ? Task.CompletedTask : Task.WhenAny(_pending, Task.Delay(limitMs)); } }
        private void ResetInput()
        {
            foreach (var state in _states.Values)
            { state.Confirmations = 0; state.Intent = null; state.NeutralInputs.Clear(); }
        }
        private void ObserveGeneration(long generation)
        {
            // Only a different aircraft or connection. Settings that keep the outputs change only the other number, and a different
            // link in the NOMAD router changes no number: Mission Planner keeps its connection to the router.
            long plan = OutputController.PlanGeneration;
            if (_planGeneration != plan) { _planGeneration = plan; foreach (var state in _states.Values) { state.Known = false; } }
            if (_generation == generation) { return; }
            _generation = generation;
            ResetInput();
            foreach (var state in _states.Values) { state.TargetPwm = state.SentPwm = null; }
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
                { state.NeutralInputs.Add(inputId); state.LastPress = Clock(); return Task.FromResult("Neutral input observed; no command sent."); }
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
                    state.Unsent = null;
                    Interlocked.Increment(ref state.Safes); state.SafeGeneration = target.Generation;
                    // Tracking and a held stick of a servo gimbal on this output stop: they must not move the payload off its Safe.
                    if (!definition.Relay) { GimbalController.NotifyServoInput(_config, definition.Channel, definition.Safe); }
                    // A Safe for the aircraft before a change does not hold the Safe for this aircraft.
                    if (state.Safe?.Generation == target.Generation) { return Task.FromResult(state.Status); }
                    state.Safe = target;
                    ResetInput();
                    state.Status = definition.Name + ": Safe requested. Nothing sent yet.";
                    SetLock(definition, target, "No confirmed Safe on this aircraft. Check payload and use Safe.");
                    var sending = Task.Run(() => SafeAsync(definition, state, target));
                    _pending = _pending.IsCompleted ? sending : Task.WhenAll(_pending, sending);
                    ShowStatus(id);
                    return sending;
                }
                if (_busy || state.Safe != null || locked || RepeatBusy())
                {
                    // A different action came between the check of the axis and this one.
                    if (inputId != null && operation == "position" && state.Safe == null && !locked) { state.Unsent = inputId; }
                    return SetStatus(id, "Payload busy or needs an explicit confirmed Safe.");
                }
                if (source == "hid" && operation == "position" && !definition.Continuous)
                { return SetStatus(id, "Position input requires a nonhazardous payload without confirmations."); }
                // So the operator knows on the ground that the aircraft reports this output: without a report, no Safe could unlock it.
                if (definition.Hazardous && !state.Known)
                { return SetStatus(id, "Send Safe first: no Safe is confirmed on this connection. " + definition.SafeEffect); }
                if (!Confirmed(definition, state, operation, value, source, inputId, out string missing))
                { return SetStatus(id, missing); }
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
                if (state.Unsent == inputId) { state.Unsent = null; }
                var activating = ActivateAsync(definition, state, operation, value, target, inputStillCurrent, state.Safes, inputId);
                _pending = _pending.IsCompleted ? activating : Task.WhenAll(_pending, activating);
                return activating;
            }
        }

        private static bool ValidPosition(double? value) => value.HasValue && !double.IsNaN(value.Value) &&
            !double.IsInfinity(value.Value) && value >= 0 && value <= 1;
        private bool Confirmed(PayloadDefinition definition, State state, string operation, double? value, string source,
            string inputId, out string missing)
        {
            missing = null;
            if (definition.Confirmations == 0) { return true; }
            string intent = operation + ":" + value?.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + ":" + source + ":" + inputId;
            long now = Clock();
            // A double-click, a double tap or a bounce of a worn switch is one confirmation. A switch can also bounce when the
            // operator releases it after a long time, so the time starts again at the release.
            bool fast = state.Intent == intent &&
                now - state.LastPress < PayloadDefinition.PressSpacingMs * (Stopwatch.Frequency / 1000.0);
            if (state.Intent != intent || now - state.FirstConfirmation > definition.WindowMs * (Stopwatch.Frequency / 1000.0))
            { state.Confirmations = 0; state.Intent = intent; }
            if (source == "hid" && definition.RequireNeutral && !state.NeutralInputs.Contains(inputId))
            {
                missing = definition.Name + ": The last press did not count. Move the control to neutral first.";
                return false;
            }
            state.NeutralInputs.Remove(inputId);
            state.LastPress = now;
            // Without an open confirmation, the status is the result of the press before. Keep it.
            if (fast) { missing = state.Confirmations > 0 ? definition.TooFast : state.Status; return false; }
            if (state.Confirmations == 0) { state.FirstConfirmation = now; }
            if (++state.Confirmations < definition.Confirmations)
            {
                missing = definition.Name + ": Confirmation " + state.Confirmations + " of " + definition.Confirmations + ". " +
                    definition.PressAgain;
                return false;
            }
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
                // A confirmed Safe ended the repeat already.
                if (_repeatOwner != this || _repeatId != definition.Id || !_repeatPending) { return; }
                _repeatPending = false;
                _repeatUntil = repeatAttempted ? Stopwatch.GetTimestamp() + (long)(definition.TimedMs * (Stopwatch.Frequency / 1000.0)) : 0;
            }
        }

        // An activation that waits longer than this for its first write is too old to move a payload.
        private const int LateMs = 2000;
        // The checks that take locks run before a write. This is the longest time from these checks to the write.
        private const int FreshMs = 250;
        // The next position of a slider or axis goes out after an ACK, or after this time. The last one gets a confirmation.
        private const int PositionMs = 500, PositionRestMs = 300;

        // The first write of an activation: only for a current input on a free link. Nothing stops a frame after its write.
        private sealed class Admission
        {
            internal OutputController.NativeTarget Target;
            internal OutputCheck Check;
            internal Func<bool> Stopped, Current;
            // Runs in the write lock, directly before the first write.
            internal Action First;
            private readonly Stopwatch _age = Stopwatch.StartNew();
            private long _checked;

            // Runs before each write.
            internal bool GoesOn()
            {
                if (Stopped() || !Target.IsCurrent) { return false; }
                if (Check.Written != 0) { return true; }
                if (Current?.Invoke() == false) { throw new OutputController.CommandNotSentException(); }
                if (Target.NativeRequestBusy) { throw new OutputController.NativeRequestBusyException(); }
                if (_age.ElapsedMilliseconds > LateMs)
                { throw new OutputController.CommandNotSentException("The link was not free for 2 s; no new command was sent."); }
                Volatile.Write(ref _checked, _age.ElapsedMilliseconds);
                return true;
            }
            // Runs in the write lock, so it takes no lock.
            internal bool Allowed()
            {
                if (Stopped()) { return false; }
                if (Check.Written != 0) { return true; }
                if (_age.ElapsedMilliseconds - Volatile.Read(ref _checked) >= FreshMs) { return false; }
                First();
                return true;
            }
        }

        private async Task<string> ActivateAsync(PayloadDefinition definition, State state, string operation,
            double? value, OutputController.NativeTarget target, Func<bool> current, int safes, string inputId)
        {
            int pwm = definition.ServoPwm(operation, value), number = 0;
            // After a pulse, the output must be at Safe again.
            var check = definition.Behavior == "RelayPulse" ? target.Check(MAVLink.MAV_CMD.DO_REPEAT_RELAY, true, definition.Channel, 0,
                    1, 2 * definition.PulseMs / 1000f) :
                definition.Behavior == "ServoBidirectional" ? target.Check(MAVLink.MAV_CMD.DO_REPEAT_SERVO, false, definition.Channel,
                    definition.Safe, pwm, 1, 2 * definition.HoldMs / 1000f) :
                definition.Relay ? target.Check(MAVLink.MAV_CMD.DO_SET_RELAY, true, definition.Channel, 1, 1) :
                target.Check(MAVLink.MAV_CMD.DO_SET_SERVO, false, definition.Channel, pwm, pwm);
            check.PulseMs = definition.TimedMs; check.Hazardous = definition.Hazardous;
            int? written = definition.Relay ? (int?)null : check.Value;
            // A Safe of this payload, new settings, the exit or a different aircraft ends the repeats of the command. A Safe raises
            // its count before its first write, and this runs in the write lock. So no activation goes out after a Safe.
            // A newer command of the gimbal or of Mission Planner to this output also ends them. A pulse has no repeats.
            bool Stopped() => _retired || safes != Volatile.Read(ref state.Safes) || !target.IsUnchanged ||
                (check.Written != 0 && !check.Once && OtherWrote(definition, target, check));
            Task<string> Show(string message)
            {
                // A Safe of this payload tells the status.
                lock (_gate) { if (safes != state.Safes) { return Task.FromResult(state.Status); } }
                return SetStatus(definition.Id, Named(target, message));
            }
            // Null: no certain outcome.
            Task<string> Finish(bool? confirmed, bool locks, string message)
            {
                bool same = target.IsCurrent;
                lock (_gate)
                {
                    // A Safe of this payload set the lock. A newer position tells its own outcome. But one for a different
                    // aircraft tells nothing about this aircraft.
                    if (safes != state.Safes || number != state.Activations)
                    {
                        if (!same && (safes == state.Safes || state.SafeGeneration != target.Generation) &&
                            (number == state.Activations || Interlocked.Read(ref state.ActivationGeneration) != target.Generation))
                        { SetLock(definition, target, message); }
                        return Task.FromResult(state.Status);
                    }
                    if (locks || !same) { SetLock(definition, target, message); }
                    state.Known = confirmed == true && same;
                    state.Active = true;
                    state.TargetPwm = state.Known ? written : null;
                    state.SentPwm = state.Known || !same ? null : written;
                    state.OutcomeTicks = Stopwatch.GetTimestamp();
                }
                return Show(message);
            }
            // Its age starts before the read of the trim: that read can also wait for a stalled link.
            var admission = new Admission { Target = target, Check = check, Current = current, Stopped = Stopped, First = () =>
            {
                // A different source moves the payload now, so an axis does not try its old position again.
                state.Unsent = null;
                Interlocked.Exchange(ref state.ActivationGeneration, target.Generation);
                number = Interlocked.Increment(ref state.Activations);
            } };
            try
            {
                if (definition.Behavior == "ServoBidirectional")
                {
                    float trim = await target.ReadParameterAsync("SERVO" + definition.Channel + "_TRIM").ConfigureAwait(false);
                    if (trim != definition.Safe)
                    { return await Show("Live SERVO" + definition.Channel + "_TRIM must equal profile safe/neutral PWM; no activation sent."); }
                }
                if (definition.Continuous)
                {
                    if (!await target.WriteOnceAsync(check, admission.GoesOn, admission.Allowed, PositionMs).ConfigureAwait(false))
                    { return await Show("Input retired; no activation sent."); }
                    string shown = await Finish(null, false, "Position sent, not confirmed.");
                    _ = ConfirmPositionAsync(definition, target, check, () => Stopped() ||
                        number != Volatile.Read(ref state.Activations), Finish);
                    return shown;
                }
                var result = await target.SetAsync(check, false, admission.GoesOn, admission.Allowed).ConfigureAwait(false);
                if (check.Written == 0) { return await Show("Input retired; no activation sent."); }
                if (!target.IsCurrent) { return await Finish(null, true, "Aircraft changed. Check payload and use Safe."); }
                if (result == OutputController.SetResult.Stopped && OtherWrote(definition, target, check))
                {
                    return await Finish(null, true, "The gimbal or Mission Planner sent a newer command to " + check.Output +
                        ". Check payload and use Safe.");
                }
                return await FinishSet(definition, check, result, Finish);
            }
            catch (OutputController.NativeRequestBusyException)
            {
                lock (_gate) { state.Unsent = inputId; }
                return await Show("Mission Planner is busy; no activation sent.");
            }
            // Nothing of this action went out, so it does not change what NOMAD knows of the payload.
            catch (OutputController.CommandNotSentException error)
            {
                lock (_gate) { state.Unsent = inputId; }
                return await Show(error.Message);
            }
            catch (Exception error)
            {
                string message = "Payload outcome uncertain. Check payload and use Safe. " + error.Message;
                return check.Written != 0 ? await Finish(null, true, message) : await Show(message);
            }
            finally
            {
                if (definition.Timed) { CompleteRepeat(definition, check.Written != 0 && !check.Confirmed); }
                lock (_gate) { _busy = false; }
            }
        }

        private static bool OtherWrote(PayloadDefinition definition, OutputController.NativeTarget target, OutputCheck check) =>
            OutputController.OtherWroteSince((target.System, target.Component), definition.Relay, definition.Channel, check.Written);

        private static Task<string> FinishSet(PayloadDefinition definition, OutputCheck check, OutputController.SetResult result,
            Func<bool?, bool, string, Task<string>> finish)
        {
            if (result == OutputController.SetResult.Confirmed)
            {
                if (!definition.Timed) { return finish(true, false, "Command confirmed: " + check.Report); }
                return check.Accepted ? finish(true, false, "Command accepted. After it, " + check.Report) : finish(null, true,
                    "Command sent, not confirmed. After it, " + check.Report + check.Refusal + " Look at the payload and use Safe.");
            }
            // This aircraft cannot tell more, and the payload is not hazardous.
            if (check.NotReported && !definition.Hazardous) { return finish(true, false, "Command sent. " + check.Problem()); }
            return finish(null, true, "Command sent, not confirmed. " + check.Problem() +
                (definition.Timed && check.Differs ? " The payload possibly stays on." : "") + " Check payload and use Safe.");
        }

        // The last position of a slider or axis. A newer position ends this. ended takes no lock.
        private static async Task ConfirmPositionAsync(PayloadDefinition definition, OutputController.NativeTarget target,
            OutputCheck check, Func<bool> ended, Func<bool?, bool, string, Task<string>> finish)
        {
            try
            {
                await Task.Delay(PositionRestMs).ConfigureAwait(false);
                var result = await target.SetAsync(check, false, () => !ended() && target.IsCurrent, () => !ended()).ConfigureAwait(false);
                if (result != OutputController.SetResult.Stopped) { await FinishSet(definition, check, result, finish).ConfigureAwait(false); }
                // A Safe, a newer position or a newer command of another sender tells its own outcome. A change of the aircraft does not.
                else if (!target.IsCurrent)
                {
                    await finish(null, true, "Position sent, not confirmed. Aircraft, link or settings changed. Check payload and use Safe.")
                        .ConfigureAwait(false);
                }
            }
            catch (Exception error)
            {
                await finish(null, true, "Payload outcome uncertain. Check payload and use Safe. " + error.Message).ConfigureAwait(false);
            }
        }

        // NOMAD writes a Safe at once, also on a busy link, and again until the aircraft reports the output at Safe. A Safe never
        // holds the link. The Safe stopped the activation of its payload before the first write.
        private async Task<string> SafeAsync(PayloadDefinition definition, State state, OutputController.NativeTarget target)
        {
            int value = definition.Relay ? 0 : definition.Safe;
            var check = target.Check(definition.Relay ? MAVLink.MAV_CMD.DO_SET_RELAY : MAVLink.MAV_CMD.DO_SET_SERVO, definition.Relay,
                definition.Channel, value, value);
            check.PulseMs = definition.TimedMs;
            var result = OutputController.SetResult.Stopped;
            string outcome;
            try
            {
                result = await target.SetAsync(check, true, () => target.IsCurrent, null, fault =>
                {
                    lock (_gate) { if (state.Safe == target) { state.TargetPwm = state.SentPwm = null; } }
                    SafeStatus(definition, state, target, fault != null ? "Safe not confirmed: the last write failed. NOMAD tries again. " +
                        fault.Message : check.Differs ? "Safe sent, not confirmed. " + check.Problem() + " NOMAD sends it again." :
                        "Safe sent, not confirmed. NOMAD sends it again until the aircraft reports " + check.Output + ".");
                }).ConfigureAwait(false);
                outcome = result == OutputController.SetResult.Confirmed ? "Safe confirmed: " + check.Report :
                    result == OutputController.SetResult.NotConfirmed ? "Safe sent. " + check.Problem() + " Check payload." :
                    "Aircraft, link or settings changed. Safe " + (check.Written != 0 ? "not confirmed" : "not sent") + ". Check payload.";
            }
            catch (Exception error) { outcome = "Safe not confirmed. Check payload. " + error.Message; }
            bool confirmed = result == OutputController.SetResult.Confirmed;
            // This aircraft cannot tell more, and the payload is not hazardous.
            bool enough = confirmed || (result == OutputController.SetResult.NotConfirmed && check.NotReported && !definition.Hazardous);
            bool current = target.IsCurrent;
            string text = Named(target, definition.Name + ": " + outcome);
            lock (_gate)
            {
                if (enough) { SetLock(definition, target, null); }
                // After an aircraft change, a newer Safe can own this payload. Then this result is only for its caller.
                if (state.Safe != target) { return text; }
                state.Safe = null;
                state.Unsent = null;
                state.Active = false;
                state.Known = enough && current;
                if (!enough) { SetLock(definition, target, outcome); }
                if (!definition.Relay && check.Written != 0) { state.TargetPwm = state.Known ? definition.Safe : (int?)null; }
                state.OutcomeTicks = Stopwatch.GetTimestamp();
                if (enough)
                {
                    lock (RepeatGate)
                    {
                        if (_repeatOwner == this && _repeatId == definition.Id)
                        { _repeatPending = false; _repeatUntil = 0; }
                    }
                }
            }
            return await SetStatus(definition.Id, text);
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

        // The outcome can come after the operator selected a different aircraft.
        private static string Named(OutputController.NativeTarget target, string text) =>
            OutputController.SelectedAircraft == (target.System, target.Component) ? text : "Aircraft " + target.System + ": " + text;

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
