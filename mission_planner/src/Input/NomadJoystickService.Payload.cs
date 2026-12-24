// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using IMyJoystickState = MissionPlanner.Joystick.IMyJoystickState;
namespace NOMAD.MissionPlanner
{
    public sealed partial class NomadJoystickService
    {
        private readonly Dictionary<string, InputControlState> _states = new Dictionary<string, InputControlState>();
        // Availability survives conflict/neutral resets so absent devices cannot retire other controls.
        private readonly Dictionary<string, bool> _available = new Dictionary<string, bool>();
        // Since when the last movement of each axis waits for the link or a different command (Stopwatch).
        private readonly Dictionary<string, long> _waits = new Dictionary<string, long>();
        // The last position that each axis sent. An axis with no entry was not moved off its center, so it sends nothing there.
        private readonly Dictionary<string, double> _positions = new Dictionary<string, double>();
        // The payloads that go to Safe when their control is lost. The center of a control is also an input for its payloads,
        // so this includes a payload that only the panel activated.
        private readonly HashSet<(string Id, string Input)> _touched = new HashSet<(string, string)>();
        // The payloads that a control moves right now. The exit reads this copy from a different thread.
        private volatile (string Id, string Input)[] _held = new (string, string)[0];
        // The Safe requests that each axis knows.
        private readonly Dictionary<string, int> _safes = new Dictionary<string, int>();
        // The controls at a Safe position, with the Safe requests of the payload before the control came there.
        private readonly Dictionary<string, (string Id, int Safes)> _atSafe = new Dictionary<string, (string, int)>();
        // The payloads whose controls are in conflict, and those of them that got the Safe for it.
        private readonly HashSet<string> _conflicting = new HashSet<string>(), _conflictSafes = new HashSet<string>();
        private long _generation = -1, _inputRevision;
        private readonly GimbalInputState _gimbalInput = new GimbalInputState(GimbalController.EndStick);
        internal void TranslateInputs(IDictionary<string, IMyJoystickState> samples, float dt = 0.05f)
        {
            if (!OutputController.IsCurrentProfile(_config)) { ResetInputs(false); return; }
            if (_generation != OutputController.Generation) { ResetInputs(false); _generation = OutputController.Generation; }
            var bindings = InputBinding.Parse(_config.Inputs).Where(binding => binding.Enabled).ToList();
            var events = new List<(string Id, string Operation, string Input)>();
            var active = new List<(InputBinding Binding, string Action)>();
            var actions = new List<(string Action, bool? On)>();
            var axes = new List<(InputBinding Binding, InputControlState State)>();
            float pitch = 0, roll = 0;
            bool gimbalValid = true, hasGimbal = false;
            foreach (var binding in bindings)
            {
                if (!_states.TryGetValue(binding.Id, out var state)) { state = new InputControlState(); _states.Add(binding.Id, state); }
                int previous = state.Direction; bool ready = state.Ready;
                samples.TryGetValue(binding.Device, out var sample);
                bool valid = state.Sample(binding, sample);
                if (InputBinding.Gimbal(binding.Action))
                {
                    hasGimbal = true; gimbalValid &= valid;
                    if (binding.Action == "gimbal:pitch") { pitch = state.Value; } else { roll = state.Value; }
                    continue;
                }
                bool wasAvailable = _available.TryGetValue(binding.Id, out bool available) && available;
                _available[binding.Id] = valid;
                if (valid != wasAvailable || state.Changed) { Interlocked.Increment(ref _inputRevision); }
                if (!valid)
                {
                    foreach (var touched in _touched.Where(value => value.Input == binding.Id).ToArray())
                    { events.Add((touched.Id, "safe", binding.Id)); _touched.Remove(touched); }
                    _positions.Remove(binding.Id); continue;
                }
                if (binding.Continuous)
                {
                    active.Add((binding, binding.Action));
                    axes.Add((binding, state));
                    RetireAfterSafe(binding, state);
                    continue;
                }
                AddDigitalEvents(binding, state, previous, ready, events, active);
                WatchSafePosition(binding, state);
                AddNomadAction(binding, state, previous, ready, actions);
            }
            foreach (var item in actions) { NomadActions.Run?.Invoke(item.Action, item.On); }
            var conflicts = active.Where(value => InputBinding.Split(value.Action, out _, out _))
                .GroupBy(value => value.Action.Substring(0, value.Action.LastIndexOf(':')))
                .Where(group => group.Count() > 1).Select(group => group.Key).ToHashSet();
            if (!_conflicting.SetEquals(conflicts)) { Interlocked.Increment(ref _inputRevision); }
            events.RemoveAll(value => conflicts.Contains(value.Id) && value.Operation != "safe");
            foreach (string id in conflicts)
            {
                var inputs = active.Where(value => InputBinding.Split(value.Action, out var target, out _) && target == id).ToList();
                // Controls that are in conflict at the start or after a reconnection send Safe only when one of them moves.
                if (!_conflictSafes.Contains(id) && inputs.Any(input => Acts(input.Binding)))
                { events.Add((id, "safe", inputs[0].Binding.Id)); _conflictSafes.Add(id); }
                foreach (var input in inputs)
                {
                    _states[input.Binding.Id].RequireNeutral();
                    _positions.Remove(input.Binding.Id);
                }
            }
            _conflicting.Clear(); _conflicting.UnionWith(conflicts); _conflictSafes.IntersectWith(conflicts);
            foreach (var input in events)
            {
                if (input.Operation == "safe" || input.Operation == "release_input") { _touched.Remove((input.Id, input.Input)); }
                else { _touched.Add((input.Id, input.Input)); }
            }
            _ = SendPayloadEvents(events.Distinct().ToList(), Interlocked.Read(ref _inputRevision));
            ShowWaitingAxes(axes);
            ShowUnsentSafes();
            foreach (var position in axes.Where(axis => axis.State.Ready))
            {
                if (InputBinding.Split(position.Binding.Action, out var id, out _) && !conflicts.Contains(id))
                {
                    // A centered axis sends no position, but its loss sends Safe, like that of a centered switch.
                    _touched.Add((id, position.Binding.Id));
                    DrivePosition(position.Binding, position.State);
                }
            }
            _held = _touched.Where(touched => bindings.Any(binding => binding.Id == touched.Input &&
                Holds(binding, touched.Id))).ToArray();
            if (!OutputController.IsCurrentProfile(_config) || _generation != OutputController.Generation)
            { _gimbalInput.Reset(); return; }
            long gimbalBinding = GimbalController.BindingRevision;
            if (hasGimbal && _gimbalInput.CanMove(gimbalValid, roll, pitch, _generation, GimbalController.TakenRevision))
            { GimbalController.ApplyStick(roll, pitch, GimbalController.MaxRateDegSec, dt, true, _generation, gimbalBinding); }
        }
        // The operator moved this control since the start, and its payload follows it.
        private bool Acts(InputBinding binding)
        {
            var state = _states[binding.Id];
            return state.Moved || (state.Ready && (!binding.Continuous || _positions.ContainsKey(binding.Id)));
        }
        private bool Holds(InputBinding binding, string payload)
        {
            int direction = _states[binding.Id].Direction;
            string action = direction < 0 && !binding.Continuous ? binding.OtherAction : binding.Action;
            return direction != 0 && InputBinding.Split(action, out var id, out _) && id == payload;
        }
        private static void AddDigitalEvents(InputBinding binding, InputControlState state, int previous, bool ready,
            List<(string Id, string Operation, string Input)> events, List<(InputBinding Binding, string Action)> active)
        {
            if (previous != 0 && previous != state.Direction)
            {
                string released = previous < 0 ? binding.OtherAction : binding.Action;
                if (InputBinding.Split(released, out var id, out _) && PayloadController.Current?.Find(id)?.Behavior == "ServoBidirectional")
                { events.Add((id, "release_input", binding.Id)); }
            }
            if (state.Direction == 2)
            {
                if (!state.Changed) { return; }
                foreach (string action in binding.Actions)
                { if (InputBinding.Split(action, out var id, out _)) { events.Add((id, "safe", binding.Id)); } }
            }
            else if (state.Direction == 0 && state.Ready && (state.Changed || !ready))
            {
                foreach (string action in binding.Actions)
                { if (InputBinding.Split(action, out var id, out _)) { events.Add((id, "neutral", binding.Id)); } }
            }
            else if (state.Direction != 0)
            {
                string action = state.Direction < 0 ? binding.OtherAction : binding.Action;
                active.Add((binding, action));
                // Each move to a Safe position sends Safe. It needs no center, because a quick move can skip it.
                if (InputBinding.Split(action, out var id, out var operation) &&
                    (operation == "safe" ? state.Moved : state.Ready && state.Changed))
                { events.Add((id, operation, binding.Id)); }
            }
        }
        private static void AddNomadAction(InputBinding binding, InputControlState state, int previous, bool ready,
            List<(string Action, bool? On)> actions)
        {
            if (!state.Changed) { return; }
            // Stop goes first. It also works when the control skips its neutral position or the other button is down.
            bool stop = (state.Direction > 0 && binding.Action == NomadActions.StopFollowing) ||
                ((state.Direction < 0 || state.Direction == 2) && binding.OtherAction == NomadActions.StopFollowing);
            if (stop && (ready || previous != 0)) { actions.Insert(0, (NomadActions.StopFollowing, null)); return; }
            if (!state.Ready || state.Direction == 2) { return; }
            string action = state.Direction < 0 ? binding.OtherAction : binding.Action;
            bool setsPosition = binding.Source == "AxisSwitch2" && NomadActions.OnOff(action);
            if (NomadActions.Contains(action) && (state.Direction != 0 || setsPosition))
            { actions.Add((action, setsPosition ? state.Direction == 1 : (bool?)null)); }
        }
        // A Safe retires the axis of its payload like a lost input does: the axis must go to its center before it acts again.
        private void RetireAfterSafe(InputBinding binding, InputControlState state)
        {
            if (!InputBinding.Split(binding.Action, out var id, out _) || PayloadController.Current == null) { return; }
            int safes = PayloadController.Current.Safes(id);
            if (_safes.TryGetValue(binding.Id, out int known) && known != safes)
            {
                if (state.Direction != 0) { state.RequireNeutral(); }
                _positions.Remove(binding.Id);
            }
            _safes[binding.Id] = safes;
        }
        // At the start, a control can be at Safe already. It sends nothing then, because the operator did not move it.
        private void WatchSafePosition(InputBinding binding, InputControlState state)
        {
            string action = state.Direction < 0 ? binding.OtherAction : binding.Action;
            if (state.Direction == 0 || state.Direction == 2 || !InputBinding.Split(action, out var id, out var operation) ||
                operation != "safe") { _atSafe.Remove(binding.Id); return; }
            if (state.Moved || !_atSafe.ContainsKey(binding.Id))
            { _atSafe[binding.Id] = (id, PayloadController.Current?.Safes(id) ?? 0); }
        }
        private void ShowUnsentSafes()
        {
            var owner = PayloadController.Current;
            if (owner == null) { return; }
            foreach (var definition in owner.Definitions)
            {
                owner.SetUnsentSafe(definition.Id, _atSafe.Values.Any(control => control.Id == definition.Id &&
                    control.Safes == owner.Safes(definition.Id)));
            }
        }
        private static void ShowWaitingAxes(List<(InputBinding Binding, InputControlState State)> axes)
        {
            foreach (var payload in axes.GroupBy(axis => axis.Binding.Action))
            {
                if (InputBinding.Split(payload.Key, out var id, out _))
                { PayloadController.Current?.SetAxisWaits(id, payload.Any(axis => !axis.State.Ready && axis.State.Direction != 0)); }
            }
        }
        private void DrivePosition(InputBinding binding, InputControlState state)
        {
            if (_exiting) { return; }
            if (!InputBinding.Split(binding.Action, out var id, out _) || PayloadController.Current?.Find(id)?.Continuous != true) { return; }
            var owner = PayloadController.Current;
            double position = (state.Value + 1.0) / 2;
            bool moved = _positions.TryGetValue(binding.Id, out var previous);
            bool same = Math.Abs((moved ? previous : 0.5) - position) < 0.001, unsent = moved && owner.LastActivationUnsent(id, binding.Id);
            bool held = PayloadController.ActivationInProgress || owner.SafeInProgress(id) ||
                OutputController.CaptureTarget(_config)?.NativeRequestBusy == true;
            // While the link is held, the write of this position can still wait.
            if (same && !unsent) { if (!held) { _waits.Remove(binding.Id); } return; }
            // A movement that waited too long is too old to move a payload. The axis must go to its center first. The release of
            // a stick to its center has no limit, so that the payload does not stay at the old position.
            long now = Stopwatch.GetTimestamp();
            if (state.Direction == 0) { _waits.Remove(binding.Id); }
            else if (!_waits.TryGetValue(binding.Id, out long since) || !(held || unsent)) { _waits[binding.Id] = now; }
            else if (now - since > LateActionMs * (Stopwatch.Frequency / 1000.0))
            { state.RequireNeutral(); _waits.Remove(binding.Id); return; }
            if (held) { return; }
            long generation = _generation; int retired = state.Retired;
            // The count at the start of this tick: a Safe of the same sample also stops the axis.
            _safes.TryGetValue(binding.Id, out int safes);
            _positions[binding.Id] = position;
            _ = owner.ActAsync(id, "position", position, "hid", binding.Id,
                () => !_exiting && owner.Owns(_config) && generation == OutputController.Generation && retired == state.Retired &&
                    safes == owner.Safes(id));
        }
        private const int LateActionMs = 2000;
        private async Task SendPayloadEvents(List<(string Id, string Operation, string Input)> events, long revision)
        {
            var owner = PayloadController.Current; var config = _config; long generation = _generation;
            if (owner?.Owns(config) != true || generation != OutputController.Generation) { return; }
            bool Safety(string operation) => operation == "safe" || operation == "stop" || operation == "release_input";
            var safety = new List<Task<string>>();
            foreach (var input in events.Where(input => Safety(input.Operation)).GroupBy(input => input.Id)
                .Select(group => group.OrderBy(input => input.Operation == "safe" ? 0 : 1).First()))
            {
                // Admit every original-target safety action before waiting for native retries.
                safety.Add(owner.ActAsync(input.Id, input.Operation, source: "hid", inputId: input.Input,
                    inputStillCurrent: () => owner.Owns(config) && generation == OutputController.Generation));
            }
            var clock = Stopwatch.StartNew();
            await Task.WhenAll(safety).ConfigureAwait(false);
            foreach (var input in events.Where(input => !Safety(input.Operation)))
            {
                // A Safe or the action before this one can take a long time. This action is then too old to move a payload.
                if (input.Operation != "neutral" && clock.ElapsedMilliseconds > LateActionMs) { continue; }
                if (_exiting || !owner.Owns(config) || generation != OutputController.Generation || revision != Interlocked.Read(ref _inputRevision)) { return; }
                await owner.ActAsync(input.Id, input.Operation, source: "hid", inputId: input.Input,
                    inputStillCurrent: () => owner.Owns(config) && generation == OutputController.Generation && revision == Interlocked.Read(ref _inputRevision)).ConfigureAwait(false);
            }
        }
        private void ResetInputs(bool safe)
        {
            if (safe && _generation == OutputController.Generation)
            { _ = SendPayloadEvents(_touched.Select(value => (value.Id, "safe", value.Input)).ToList(), Interlocked.Read(ref _inputRevision)); }
            Interlocked.Increment(ref _inputRevision);
            _held = new (string, string)[0];
            // The exit can run while the timer still ticks, and _exiting stops each command then.
            if (!_exiting) { foreach (var state in _states.Values) { state.RequireNeutral(); } }
            _states.Clear(); _available.Clear(); _positions.Clear(); _waits.Clear(); _touched.Clear(); _conflicting.Clear(); _conflictSafes.Clear(); _safes.Clear(); _atSafe.Clear(); _gimbalInput.Reset();
        }
    }
}
