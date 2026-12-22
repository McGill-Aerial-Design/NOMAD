// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Linq;
using IMyJoystickState = MissionPlanner.Joystick.IMyJoystickState;

namespace NOMAD.MissionPlanner
{
    // One physical control in the preflight test. It passes after the pilot moves it to every end of its travel.
    internal sealed class ControlTestItem
    {
        internal string Name, Function, State = "Not moved yet";
        internal double Position; // 0 to 1
        internal bool Active, Problem, Low, High;
        internal bool Passed => Low && High;
    }

    // Shows what each ground station control does. The joystick service gives it the samples instead of acting on them.
    internal sealed class GroundInputTest
    {
        private readonly NOMADConfig _config;
        private readonly Func<bool> _armed;
        private readonly Func<string, string> _label;
        private readonly List<(InputBinding Binding, InputControlState State, ControlTestItem Item)> _controls;
        internal IEnumerable<ControlTestItem> Items => _controls.Select(control => control.Item);

        internal GroundInputTest(NOMADConfig config, Func<bool> armed, Func<string, string> label)
        {
            _config = config; _armed = armed; _label = label;
            _controls = InputBinding.Parse(config.Inputs).Where(binding => binding.Enabled).Select(binding => (binding, new InputControlState(),
                new ControlTestItem { Name = binding.Name, Function = string.Join("\n", binding.Actions.Where(action => !string.IsNullOrEmpty(action))
                    .Select(label)), State = "Device not found", Problem = true })).ToList();
        }

        // An armed aircraft always keeps its real controls.
        internal bool Suppresses(NOMADConfig config) => ReferenceEquals(config, _config) && !_armed();

        // The device of this control is missing.
        internal bool Lost(string input) => _controls.Any(control => control.Binding.Id == input && control.Item.Problem);

        internal void Observe(IDictionary<string, IMyJoystickState> samples)
        {
            foreach (var (binding, state, item) in _controls)
            {
                samples.TryGetValue(binding.Device, out var sample);
                item.Problem = !state.Sample(binding, sample);
                if (item.Problem) { item.Active = false; item.State = "Device not found"; continue; }
                bool both = binding.Paired || binding.Continuous;
                item.Active = state.Direction != 0;
                item.Position = binding.Continuous ? (state.Value + 1) / 2 : state.Direction == 2 ? 0.5 : both ? (state.Direction + 1) / 2.0 : state.Direction;
                item.Low |= binding.Source == "AxisSwitch2" ? state.Value <= -0.5f : item.Position <= 0.05; item.High |= item.Position >= 0.95;
                item.State = binding.Continuous ? state.Value.ToString("+0%;-0%;Center") : state.Direction == 0 ? "Off" :
                    state.Direction == 2 ? "Both pressed" :
                    _label(state.Direction < 0 ? binding.OtherAction : binding.Action);
            }
        }
    }
}
