// SPDX-License-Identifier: Apache-2.0
using System;
using System.Linq;
using System.Windows.Forms;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    public partial class NOMADSettingsForm
    {
        // Null until the operator opens a team window.
        private TeamSettings _team;

        private static bool Armed => MainV2.comPort?.BaseStream?.IsOpen == true && MainV2.comPort.MAV.cs.armed;

        private void TeamAircraft_Click(object sender, EventArgs args)
        {
            try
            {
                if (Armed) { throw new InvalidOperationException("Disarm the aircraft first. NOMAD does not use the team repository during a flight."); }
                SaveSettings();
                _team = _team ?? TeamSettings.Load();
                if (_team.ConfigurationRepository == "") { TeamRepositories(); }
                if (_team.ConfigurationRepository == "") { return; }
                var connection = MainV2.comPort;
                using (var form = new TeamAircraftForm(Profiles, _team, new TeamRepository(_team.ConfigurationRepository, true),
                    TeamParameters.Read(connection), "system " + connection?.MAV?.sysid))
                {
                    if (form.ShowDialog(this) != DialogResult.OK) { return; }
                    LoadTeamAircraft(form.Loaded, form.LoadedVersion);
                    MessageBox.Show(this, string.Join("\n", new[] { "\"" + form.Loaded.AircraftName + "\" is loaded. Review it, then click Save to use it." }
                        .Concat(form.Notes)), "Team aircraft", MessageBoxButtons.OK, MessageBoxIcon.Information);
                }
            }
            catch (Exception error)
            { MessageBox.Show(this, error.Message, "Team aircraft", MessageBoxButtons.OK, MessageBoxIcon.Warning); }
        }

        // Replaces the aircraft with the same name, or adds a new one. The other aircraft do not change.
        internal void LoadTeamAircraft(NOMADConfig config, string version)
        {
            var candidate = Profiles.Clone();
            var same = candidate.Aircraft.FirstOrDefault(item =>
                string.Equals(item.Name, config.AircraftName, StringComparison.OrdinalIgnoreCase));
            if (same == null) { candidate.Add(config); }
            else { same.Config = config.Clone(); candidate.SelectedId = same.Id; }
            candidate.Validate();
            Profiles = candidate;
            _team.SetSynced(config.AircraftName, version);
            LoadSettings();
        }

        private void TeamRepositories()
        {
            // A separate copy: Cancel must not change the addresses, and Save must not store versions that are still a draft.
            var edited = TeamSettings.Load();
            using (var form = new TeamRepositoriesForm(edited))
            {
                if (form.ShowDialog(this) == DialogResult.OK) { _team = edited; }
            }
        }

        // Call after the aircraft profiles are on disk. Until then, this computer does not have the loaded version.
        internal void SaveTeamVersions() => _team?.Save();
    }
}
