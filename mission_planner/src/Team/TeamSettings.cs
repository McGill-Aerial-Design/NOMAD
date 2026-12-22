// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.IO;
using Newtonsoft.Json;

namespace NOMAD.MissionPlanner
{
    // For this computer only: not a part of an aircraft profile. An empty address turns the function off.
    internal sealed class TeamSettings
    {
        public string ConfigurationRepository { get; set; } = "";
        public string FlightLogRepository { get; set; } = "";
        // The team version that each aircraft on this computer started from. A different team version is newer.
        public Dictionary<string, string> Synced { get; set; } =
            new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase);

        internal string SyncedVersion(string aircraft) => Synced.TryGetValue(aircraft, out string version) ?
            version : null;
        internal void SetSynced(string aircraft, string version) => Synced[aircraft] = version;

        // The versions belong to one repository.
        internal void SetConfigurationRepository(string address)
        {
            address = Clean(address);
            if (address != ConfigurationRepository) { Synced.Clear(); }
            ConfigurationRepository = address;
        }

        private static string FilePath => Path.Combine(NOMADStorage.PluginsDirectory, "nomad_team.json");

        internal static TeamSettings Load()
        {
            if (!File.Exists(FilePath)) { return new TeamSettings(); }
            try
            {
                var settings = JsonConvert.DeserializeObject<TeamSettings>(File.ReadAllText(FilePath)) ??
                    throw new InvalidDataException("The file is empty.");
                settings.Validate();
                return settings;
            }
            catch (Exception error) when (error is JsonException || error is FormatException ||
                error is InvalidDataException)
            {
                throw new InvalidDataException("The team settings cannot be read. Delete " +
                    Path.GetFileName(FilePath) + " in the plugins folder of the Mission Planner data and enter the " +
                    "addresses again. " + error.Message, error);
            }
            catch (Exception error) when (error is IOException || error is UnauthorizedAccessException)
            {
                throw new IOException("The team settings cannot be read. " + ErrorText.WithoutFolders(error.Message),
                    error);
            }
        }

        internal void Save()
        {
            Validate();
            NOMADConfig.WriteAtomically(FilePath, JsonConvert.SerializeObject(this, Formatting.Indented));
        }

        private void Validate()
        {
            ConfigurationRepository = Clean(ConfigurationRepository);
            FlightLogRepository = Clean(FlightLogRepository);
            if (Synced == null) { throw new InvalidDataException("The team repository settings are not complete."); }
        }

        private static string Clean(string address) =>
            string.IsNullOrWhiteSpace(address) ? "" : TeamRepository.CheckAddress(address.Trim());
    }
}
