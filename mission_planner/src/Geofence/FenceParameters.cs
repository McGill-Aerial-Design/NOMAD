// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using MissionPlanner;
using MissionPlanner.Utilities;

namespace NOMAD.MissionPlanner
{
    internal sealed class FenceParameter
    {
        internal string Name, Units, DisplayName, Description;
        internal float Value;
        internal double Minimum, Maximum;
        internal bool HasRange;
        internal List<KeyValuePair<int, string>> Options, Bits;
        internal bool Allows(float value)
        {
            if (float.IsNaN(value) || float.IsInfinity(value)) { return false; }
            if (Name == "AFS_RC_FAIL_TIME" && value <= 0) { return false; }
            if (Options.Count > 0) { return Options.Any(option => option.Key == value); }
            if (Bits.Count > 0)
            {
                int mask = Bits.Aggregate(0, (all, bit) => all | (1 << bit.Key));
                return value >= 0 && value <= 2147483647d && value == Math.Truncate(value) && ((int)value & ~mask) == 0;
            }
            return HasRange && !double.IsNaN(Minimum) && !double.IsNaN(Maximum) &&
                !double.IsInfinity(Minimum) && !double.IsInfinity(Maximum) && value >= Minimum && value <= Maximum;
        }
    }

    // One read/confirmation session, bound to one native aircraft and a fresh disarmed heartbeat.
    internal sealed partial class FenceParameters : DisarmedAircraftSession
    {
        internal static readonly string[] Names = { "FENCE_ACTION", "FENCE_ALT_MAX", "FENCE_ALT_MIN",
            "FENCE_MARGIN", "FENCE_RADIUS", "FENCE_TYPE", "FENCE_ENABLE" };
        internal readonly List<FenceParameter> Parameters = new List<FenceParameter>();

        internal FenceParameters(NOMADConfig config) : base(config, "reading fence settings") { }

        internal async Task ReadAsync(TerminationController termination = null)
        {
            _termination = termination;
            if (termination != null) { await termination.WaitForDiscoveryAsync().ConfigureAwait(false); }
            Parameters.Clear();
            var mav = _target.Connection.MAVlist[_target.System, _target.Component];
            string firmware = mav.cs.firmware.ToString();
            foreach (string name in Names)
            {
                if (!mav.param.ContainsKey(name)) { continue; }
                Parameters.Add(await ReadParameterAsync(name, firmware).ConfigureAwait(false));
            }
        }

        private async Task<FenceParameter> ReadParameterAsync(string name, string firmware)
        {
            EnsureCurrentRead();
            float value = await ReadParameterAsync(name).ConfigureAwait(false);
            EnsureCurrentRead();
            var parameter = new FenceParameter
            {
                Name = name, Value = value,
                DisplayName = ParameterMetaDataRepository.GetParameterMetaData(name, "DisplayName", firmware),
                Description = ParameterMetaDataRepository.GetParameterMetaData(name, "Description", firmware),
                Units = ParameterMetaDataRepository.GetParameterMetaData(name, "Units", firmware),
                Options = ParameterMetaDataRepository.GetParameterOptionsInt(name, firmware),
                Bits = ParameterMetaDataRepository.GetParameterBitMaskInt(name, firmware)
                    .Where(bit => bit.Key >= 0 && bit.Key <= 30).ToList(),
            };
            parameter.HasRange = ParameterMetaDataRepository.GetParameterRange(name,
                ref parameter.Minimum, ref parameter.Maximum, firmware);
            return parameter;
        }

        internal async Task<string> ApplyAsync(IDictionary<string, float> changes, Func<bool> active)
        {
            int verified = 0;
            string pending = "none";
            bool refreshTermination = false, writing = false;
            try
            {
                if (changes.Count == 0) { return "No aircraft settings changed."; }
                if (changes.Keys.Any(name => !Parameters.Any(p => p.Name == name && p.Allows(changes[name]))))
                { return "Invalid or unsupported setting; no parameters were sent."; }
                bool termination = changes.Keys.Any(name => name.StartsWith("AFS_", StringComparison.Ordinal));
                if (termination)
                {
                    if (_unread != null) { return _unread + " No parameters were sent."; }
                    if (!await CheckTerminationChangesAsync(changes, true).ConfigureAwait(false))
                    { return "Controlled termination settings or native capability are invalid; no parameters were sent."; }
                    _termination.RetireConfiguredSupport();
                    refreshTermination = true;
                }
                float? Candidate(string name) => changes.TryGetValue(name, out float value) ? value :
                    Parameters.Where(p => p.Name == name).Select(p => (float?)p.Value).FirstOrDefault();
                if ((changes.ContainsKey("FENCE_ALT_MIN") || changes.ContainsKey("FENCE_ALT_MAX")) &&
                    Candidate("FENCE_ALT_MIN") >= Candidate("FENCE_ALT_MAX"))
                { return "Minimum altitude must be below maximum altitude; no parameters were sent."; }
                if ((changes.ContainsKey("FENCE_MARGIN") || changes.ContainsKey("FENCE_RADIUS")) &&
                    Candidate("FENCE_MARGIN") >= Candidate("FENCE_RADIUS"))
                { return "Fence margin must be below fence radius; no parameters were sent."; }
                var ordered = Parameters.Where(p => changes.ContainsKey(p.Name))
                    .OrderBy(p => p.Name.EndsWith("_ENABLE", StringComparison.Ordinal) ?
                        (changes[p.Name] == 0 ? 0 : 2) : 1).ToList();
                foreach (var parameter in ordered)
                {
                    pending = parameter.Name;
                    await RequireUnchangedAsync(parameter.Name, parameter.Value, active).ConfigureAwait(false);
                    if (parameter.Name.StartsWith("AFS_", StringComparison.Ordinal) &&
                        !await CheckTerminationChangesAsync(changes, parameter.Name == "AFS_ENABLE").ConfigureAwait(false))
                    { throw new InvalidOperationException("Native termination capability or descent limit changed."); }
                    writing = true;
                    await WriteVerifiedAsync(parameter.Name, changes[parameter.Name], active,
                        () => !parameter.Name.StartsWith("AFS_", StringComparison.Ordinal) ||
                            _termination.CanConfigure(_target.Generation)).ConfigureAwait(false);
                    writing = false;
                    parameter.Value = changes[parameter.Name];
                    verified++;
                }
                return $"Verified {verified} setting(s) by native readback. Review aircraft behavior before flight.";
            }
            catch (Exception error)
            {
                lock (_gate) { _requiresRead = true; }
                bool uncertain = writing && !(error is OutputController.ParameterNotSentException);
                // The operator changes FENCE_ENABLE, and its last known value is 0 or a write of 0 can have reached the aircraft.
                bool canBeOff = changes.TryGetValue("FENCE_ENABLE", out float enable) &&
                    ((uncertain && pending == "FENCE_ENABLE" && enable == 0) ||
                    Parameters.Any(p => p.Name == "FENCE_ENABLE" && p.Value == 0));
                return $"Stopped at {pending}; {verified} setting(s) verified. " + error.Message.TrimEnd('.') + "." +
                    (uncertain ? $" {pending} may have changed." : "") + (canBeOff ? " The fence can be off." : "") +
                    " Read again before retrying. No rollback was attempted.";
            }
            finally
            {
                if (refreshTermination) { _termination.RefreshConfiguredSupport(); }
            }
        }
    }
}
