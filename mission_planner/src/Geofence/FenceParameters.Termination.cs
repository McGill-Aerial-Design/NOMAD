// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;

namespace NOMAD.MissionPlanner
{
    internal sealed partial class FenceParameters
    {
        private TerminationController _termination;
        private string _descentLimit;
        // The termination settings that the aircraft did not give, as a text, or null.
        private string _unread;
        internal string TerminationStatus { get; private set; } = "Requires the advertised native extension.";

        internal async Task ReadTerminationAsync(TerminationController termination)
        {
            _termination = termination;
            var mav = _target.Connection.MAVlist[_target.System, _target.Component];
            string firmware = mav.cs.firmware.ToString();
            _unread = null;
            // Only the extension has this setting and the mode.
            if (termination == null || (termination.NoTermination && !mav.param.ContainsKey("AFS_TERM_RATE")))
            { TerminationStatus = "Unavailable: matching native TERMINATE extension and descent capability required."; return; }
            try
            {
                EnsureCurrentRead();
                if (!await termination.CheckConfigurationAsync().ConfigureAwait(false))
                { TerminationStatus = "Unavailable: native TERMINATE capability could not be verified."; return; }
                _descentLimit = termination.DescentLimit;
                // The check asked for each setting. Mission Planner clears its list at the end of a parameter download.
                bool Has(string name) => termination.HasSetting(name) || mav.param.ContainsKey(name);
                if (!Has(_descentLimit))
                { TerminationStatus = "Unavailable: " + _descentLimit + " not read. Read the settings again."; return; }
                // The firmware uses the limit without its sign.
                float limit = Math.Abs(await ReadParameterAsync(_descentLimit).ConfigureAwait(false));
                EnsureCurrentRead();
                if (!Finite(limit) || limit < 2)
                { TerminationStatus = "Unavailable: native descent capability is below 2 m/s or invalid."; return; }
                var settings = new List<FenceParameter>();
                var unread = new List<string>();
                foreach (string name in new[] { "AFS_TERM_ACTION", "AFS_TERM_RATE", "AFS_RC_FAIL_TIME",
                    "AFS_RC", "AFS_GEOFENCE", "AFS_ENABLE" })
                {
                    if (!Has(name)) { unread.Add(name); continue; }
                    try
                    {
                        var parameter = await ReadParameterAsync(name, firmware).ConfigureAwait(false);
                        ConstrainTermination(parameter, limit);
                        settings.Add(parameter);
                    }
                    catch (TimeoutException) { unread.Add(name); }
                }
                Parameters.AddRange(settings);
                if (unread.Count > 0)
                {
                    _unread = string.Join(", ", unread) + " not read. Read the settings again.";
                    TerminationStatus = _unread;
                    return;
                }
                TerminationStatus = $"Separate descent rate: 2–{limit} m/s ({_descentLimit}). Normal LAND/QLAND is unchanged.";
            }
            catch (Exception error) { TerminationStatus = "Termination settings unavailable: " + error.Message; }
        }

        private static void ConstrainTermination(FenceParameter parameter, float limit)
        {
            parameter.Bits.Clear();
            parameter.Options.Clear();
            parameter.Description = "Private controlled-termination extension. Review aircraft commissioning before flight.";
            switch (parameter.Name)
            {
                case "AFS_TERM_ACTION":
                    parameter.DisplayName = "Termination response";
                    parameter.Options.Add(new KeyValuePair<int, string>(44, "Controlled termination (44)"));
                    break;
                case "AFS_TERM_RATE":
                    parameter.DisplayName = "Termination descent speed";
                    parameter.Units = "m/s";
                    parameter.HasRange = true; parameter.Minimum = 2; parameter.Maximum = limit;
                    break;
                case "AFS_RC_FAIL_TIME":
                    parameter.DisplayName = "RC loss timeout";
                    parameter.Units = "s";
                    parameter.HasRange = true; parameter.Minimum = 0.1; parameter.Maximum = 4.5;
                    break;
                default:
                    parameter.DisplayName = parameter.Name == "AFS_ENABLE" ? "Advanced failsafe enabled" :
                        parameter.Name == "AFS_RC" ? "Terminate on RC loss" : "Terminate on fence breach";
                    parameter.Options.Add(new KeyValuePair<int, string>(0, "Disabled"));
                    parameter.Options.Add(new KeyValuePair<int, string>(1, "Enabled"));
                    break;
            }
        }

        private async Task<bool> CheckTerminationChangesAsync(IDictionary<string, float> changes, bool verifySettings)
        {
            if (_termination == null || _unread != null || !CanApply || !_termination.CanConfigure(_target.Generation)) { return false; }
            float? Candidate(string name) => changes.TryGetValue(name, out float value) ? value :
                Parameters.Where(p => p.Name == name).Select(p => (float?)p.Value).FirstOrDefault();
            float? action = Candidate("AFS_TERM_ACTION"), rate = Candidate("AFS_TERM_RATE");
            if (action != 44 || !rate.HasValue || !Finite(rate.Value) || rate < 2) { return false; }
            // The firmware takes each value that is not 0 as enabled, also for the two triggers.
            if (Candidate("AFS_ENABLE") is float enabled && enabled != 0)
            {
                foreach (string name in new[] { "AFS_RC", "AFS_GEOFENCE" })
                {
                    float? value = Candidate(name);
                    if (!value.HasValue || value == 0) { return false; }
                }
                float? timeout = Candidate("AFS_RC_FAIL_TIME");
                if (!timeout.HasValue || !Finite(timeout.Value) || timeout <= 0 || timeout > 4.5) { return false; }
            }
            if (verifySettings)
            {
                foreach (var parameter in Parameters.Where(p => p.Name.StartsWith("AFS_", StringComparison.Ordinal)))
                {
                    if (await ReadParameterAsync(parameter.Name).ConfigureAwait(false) != parameter.Value) { return false; }
                }
            }
            float limit = Math.Abs(await ReadParameterAsync(_descentLimit).ConfigureAwait(false));
            return CanApply && _termination.CanConfigure(_target.Generation) && Finite(limit) && limit >= rate;
        }

        private static bool Finite(float value) => !float.IsNaN(value) && !float.IsInfinity(value);
    }
}
