// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading.Tasks;
using MissionPlanner.Utilities;

namespace NOMAD.MissionPlanner
{
    internal sealed class ParameterChange
    {
        internal string Name;
        internal float Before, After;
    }

    // Reads the parameters that Mission Planner already loaded, and writes corrections to the disarmed aircraft.
    internal sealed class ControlMappingSession : DisarmedAircraftSession
    {
        internal ControlMappingSession(NOMADConfig config) : base(config, "checking the controls") { }

        private global::MissionPlanner.MAVState State => _target.Connection.MAVlist[_target.System, _target.Component];
        internal long Generation => _target.Generation;
        internal bool Loaded => State.param.TotalReported > 0 && State.param.TotalReceived >= State.param.TotalReported;
        internal double? Read(string name) => State.param.ContainsKey(name) ? State.param[name].Value : (double?)null;
        internal bool Armed => State.cs.armed;
        // Zero when the aircraft reports that its receiver has no signal: Mission Planner keeps the last values.
        internal double Channel(int number) => State.cs.sensors_enabled.rc_receiver && !State.cs.sensors_health.rc_receiver ? 0 :
            (float)typeof(global::MissionPlanner.CurrentState).GetProperty("ch" + number + "in").GetValue(State.cs);
        internal string Mode => State.cs.mode;

        // Mission Planner keeps the old value when the answer to a write is lost. A read from the aircraft corrects it.
        internal Task RefreshAsync(string name) => ReadParameterAsync(name);

        // Mission Planner's own name for a value, such as a flight mode or a switch function.
        internal string Describe(string name, double? value)
        {
            if (value == null) { return "Not on this aircraft"; }
            string label = ParameterMetaDataRepository.GetParameterOptionsInt(name, State.cs.firmware.ToString())
                .Where(option => option.Key == value).Select(option => option.Value).FirstOrDefault();
            string number = value.Value.ToString("0.###", CultureInfo.CurrentCulture);
            return string.IsNullOrEmpty(label) ? number : label + " (" + number + ")";
        }

        // Writes in order and stops at the first problem. "sent" also gets a change that was sent but not verified.
        internal async Task<string> WriteAsync(IReadOnlyList<ParameterChange> changes, Func<bool> active, List<ParameterChange> sent)
        {
            string pending = ""; int verified = 0;
            try
            {
                foreach (var change in changes)
                {
                    pending = change.Name;
                    await RequireUnchangedAsync(change.Name, change.Before, active).ConfigureAwait(false);
                    sent.Add(change);
                    await WriteVerifiedAsync(change.Name, change.After, active).ConfigureAwait(false);
                    verified++;
                }
                return null;
            }
            catch (Exception error)
            {
                if (error is OutputController.ParameterNotSentException) { sent.RemoveAt(sent.Count - 1); }
                lock (_gate) { _requiresRead = true; }
                Log.Warn("Control mapping write stopped at " + pending + ": " + error.Message);
                return $"Stopped at {pending} after {verified} of {changes.Count} changes. {error.Message}" +
                    (sent.Count > verified ? $" {pending} can also have changed." : "");
            }
        }
    }
}
