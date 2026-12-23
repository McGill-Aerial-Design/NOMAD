// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Linq;
using System.Windows.Forms;
using MissionPlanner;
using Newtonsoft.Json.Linq;

namespace NOMAD.MissionPlanner
{
    public partial class NOMADSettingsForm
    {
        // Null until the operator opens a team window.
        private TeamSettings _team;

        // Mission Planner can have more than one connection, and a connection can have more than one aircraft.
        private static void RefuseWhileArmed()
        {
            if (MainV2.Comports.Any(connection => connection.BaseStream?.IsOpen == true && connection.MAVlist.Any(aircraft => aircraft.cs.armed)))
            { throw new InvalidOperationException("Disarm each aircraft first. NOMAD does not use the team repository during a flight."); }
        }

        private void TeamAircraft_Click(object sender, EventArgs args)
        {
            Review("Team aircraft", "Team aircraft", () =>
            {
                RefuseWhileArmed();
                SaveSettings();
                _team = _team ?? TeamSettings.Load();
                if (_team.ConfigurationRepository == "") { TeamRepositories(); }
                if (_team.ConfigurationRepository == "") { return; }
                var connection = MainV2.comPort;
                using (var form = new TeamAircraftForm(Profiles, _team, new TeamRepository(_team.ConfigurationRepository, true),
                    TeamParameters.Read(connection), "system " + connection?.MAV?.sysid))
                {
                    form.BeforeSave = config => { RefuseWhileArmed(); RefuseOtherValues(config); };
                    var result = form.ShowDialog(this);
                    StoreSentVersions(form.SavedToTeam);
                    if (result != DialogResult.OK) { return; }
                    LoadTeamAircraft(form.Loaded, form.LoadedVersion);
                    MessageBox.Show(this, string.Join("\n", new[] { "\"" + form.Loaded.AircraftName + "\" is loaded. Review it, then click Save to use it." }
                        .Concat(form.Notes)), "Team aircraft", MessageBoxButtons.OK, MessageBoxIcon.Information);
                }
            });
        }

        // A second window can have old values, and a draft can still change. The team gets only what the profile file has.
        internal static void RefuseOtherValues(NOMADConfig config)
        {
            var saved = NOMADProfiles.Load().Aircraft.FirstOrDefault(item => item.Name == config.AircraftName)?.Config;
            if (NOMADProfiles.Settings(saved) != NOMADProfiles.Settings(config))
            {
                throw new InvalidOperationException("The profile file has other values for \"" + config.AircraftName +
                    "\". Click Save in Settings first. If that save is refused, restart this Mission Planner.");
            }
        }

        // An aircraft that is on disk as the team has it is not a draft, so Cancel must not forget its team version.
        internal void StoreSentVersions(IReadOnlyCollection<NOMADConfig> sent)
        {
            if (sent.Count == 0) { return; }
            var disk = NOMADProfiles.Load();
            var stored = TeamSettings.Load();
            foreach (var config in sent.Where(config => disk.Aircraft.Any(item => item.Name == config.AircraftName &&
                JToken.DeepEquals(JObject.FromObject(item.Config), JObject.FromObject(config)))))
            { stored.SetSynced(config.AircraftName, _team.SyncedVersion(config.AircraftName)); }
            stored.Save();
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
            RefuseWhileArmed();
            // A separate copy: Cancel must not change the addresses, and Save must not store versions that are still a draft.
            var edited = TeamSettings.Load();
            using (var form = new TeamRepositoriesForm(edited))
            {
                if (form.ShowDialog(this) == DialogResult.OK) { UseRepositories(edited); }
            }
        }

        // Keeps the versions of this settings session.
        internal void UseRepositories(TeamSettings edited)
        {
            if (_team == null) { _team = edited; return; }
            _team.SetConfigurationRepository(edited.ConfigurationRepository);
            _team.FlightLogRepository = edited.FlightLogRepository;
        }

        // Call after the aircraft profiles are on disk. Until then, this computer does not have the loaded version.
        internal void SaveTeamVersions() => _team?.Save();
    }
}
