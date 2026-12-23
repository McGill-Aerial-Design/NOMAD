// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using Newtonsoft.Json;
using Newtonsoft.Json.Linq;

namespace NOMAD.MissionPlanner
{
    public sealed class AircraftProfile
    {
        public string Id { get; set; } = "";
        public NOMADConfig Config { get; set; } = new NOMADConfig();
        [JsonIgnore] public string Name => Config?.AircraftName ?? "";
    }

    public sealed partial class NOMADProfiles
    {
        private static readonly string DirectoryPath = NOMADStorage.PluginsDirectory;
        private string _path = Path.Combine(DirectoryPath, "nomad_aircraft_profiles.json");

        public List<AircraftProfile> Aircraft { get; set; } = new List<AircraftProfile>();
        public string SelectedId { get; set; } = "";
        [JsonIgnore] public AircraftProfile Selected => Aircraft.Single(profile =>
            string.Equals(profile.Id, SelectedId, StringComparison.OrdinalIgnoreCase));

        public NOMADProfiles() { }

        public NOMADProfiles(NOMADConfig current)
        {
            var config = (current ?? new NOMADConfig()).Clone();
            if (string.IsNullOrWhiteSpace(config.AircraftName))
            {
                config.AircraftName = "Current aircraft";
            }
            Add(config);
        }

        public static NOMADProfiles Load()
        {
            var path = Path.Combine(DirectoryPath, "nomad_aircraft_profiles.json");
            return LoadFromPaths(path, path + ".bak");
        }

        internal static NOMADProfiles LoadFromPaths(string primary, string backup)
        {
            NOMADProfiles profiles = null;
            // During a save, the primary file can be missing for a moment, and then the backup is not the right one.
            Locked(primary, LoadWaitMilliseconds, "Close the other Mission Planner window, then start again.", () =>
            {
                string source = File.Exists(primary) ? primary : File.Exists(backup) ? backup : null;
                profiles = source == null ? new NOMADProfiles(new NOMADConfig()) : ReadFile(source);
                // Without a file, a file that is there at the save is from a different window.
                if (source != null) { profiles._stored.Content = Deserialize(Text(profiles)); }
                if (source == backup) { profiles._stored.BackupTime = File.GetLastWriteTime(backup); }
            });
            profiles._path = primary;
            return profiles;
        }

        // For the start, when the notifications work.
        internal void TellBackup()
        {
            if (_stored.BackupTime == null) { return; }
            string time = _stored.BackupTime.Value.ToString("yyyy-MM-dd HH:mm");
            Log.Warn("The aircraft profile file is missing. NOMAD uses its backup of " + time + ".");
            NotificationService.Shared?.ShowFailure(MissingFile, "NOMAD uses old aircraft profiles",
                "The profile file is missing, so NOMAD uses its backup " + Path.GetFileName(_path) + ".bak of " + time +
                ". The last save is not in it, for example a new PWM limit. Check each aircraft in Settings before you fly, " +
                "then click Save.");
        }

        public NOMADProfiles Clone()
        {
            var clone = Deserialize(Text(this));
            clone._path = _path; clone._stored = _stored; clone.Refused = Refused;
            return clone;
        }

        public AircraftProfile Add(NOMADConfig config)
        {
            var copy = config.Clone();
            if (string.IsNullOrWhiteSpace(copy.AircraftName) || copy.AircraftName != copy.AircraftName.Trim())
            {
                throw new JsonSerializationException("An aircraft profile name is required.");
            }
            if (Aircraft.Any(profile =>
                string.Equals(profile.Name, copy.AircraftName, StringComparison.OrdinalIgnoreCase)))
            {
                throw new JsonSerializationException("Aircraft profile names must be unique.");
            }
            var added = new AircraftProfile { Id = Guid.NewGuid().ToString("N"), Config = copy };
            Aircraft.Add(added);
            SelectedId = added.Id;
            return added;
        }

        public void RemoveSelected()
        {
            if (Aircraft.Count <= 1)
            {
                throw new InvalidOperationException("Keep at least one aircraft profile.");
            }
            Aircraft.Remove(Selected);
            SelectedId = Aircraft[0].Id;
        }

        internal void Validate()
        {
            if (Aircraft == null || Aircraft.Count == 0)
            {
                throw new JsonSerializationException("At least one aircraft profile is required.");
            }
            var ids = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
            var names = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
            foreach (var profile in Aircraft)
            {
                if (profile == null || !Guid.TryParseExact(profile.Id, "N", out _) || !ids.Add(profile.Id))
                {
                    throw new JsonSerializationException("Aircraft profile IDs must be unique valid IDs.");
                }
                if (profile.Config == null || string.IsNullOrWhiteSpace(profile.Name) ||
                    profile.Name != profile.Name.Trim())
                {
                    throw new JsonSerializationException("Profile names must be nonempty and trimmed.");
                }
                if (!names.Add(profile.Name))
                {
                    throw new JsonSerializationException("Two aircraft have the name \"" + profile.Name +
                        "\". Give each aircraft a different name.");
                }
                CheckAircraft(profile.Name, profile.Config.Validate);
            }
            if (!ids.Contains(SelectedId))
            {
                throw new JsonSerializationException("The selected aircraft profile does not exist.");
            }
        }

        private static NOMADProfiles Deserialize(string json)
        {
            var document = NOMADConfig.ReadToken(json) as JObject ??
                throw new JsonSerializationException("Expected an aircraft profile collection.");
            if (document.Properties().Any(property =>
                    property.Name != nameof(Aircraft) && property.Name != nameof(SelectedId)) ||
                document[nameof(SelectedId)]?.Type != JTokenType.String ||
                !(document[nameof(Aircraft)] is JArray aircraft))
            {
                throw new JsonSerializationException("Profiles require an aircraft array and selected profile ID.");
            }
            foreach (var item in aircraft)
            {
                if (!(item is JObject entry) || entry[nameof(AircraftProfile.Id)]?.Type != JTokenType.String ||
                    entry.Properties().Any(property => property.Name != nameof(AircraftProfile.Id) &&
                        property.Name != nameof(AircraftProfile.Config)) ||
                    !(entry[nameof(AircraftProfile.Config)] is JObject config))
                {
                    throw new JsonSerializationException("An aircraft profile requires an ID and config object.");
                }
                CheckAircraft(config[nameof(NOMADConfig.AircraftName)]?.ToString(),
                    () => NOMADConfig.ValidateInputDocument(config));
            }
            var profiles = document.ToObject<NOMADProfiles>(JsonSerializer.Create(new JsonSerializerSettings
            {
                MissingMemberHandling = MissingMemberHandling.Error,
            }));
            if (profiles == null)
            {
                throw new JsonSerializationException("Expected aircraft profiles.");
            }
            profiles.Validate();
            return profiles;
        }

        // The operator must know which aircraft to correct. A notification shows the innermost error, so there is none.
        private static void CheckAircraft(string name, Action check)
        {
            try { check(); }
            catch (Exception error) when (IsInvalid(error))
            { throw new JsonSerializationException("Aircraft \"" + name + "\": " + error.Message); }
        }

        private static NOMADProfiles ReadFile(string path)
        {
            try { return Deserialize(File.ReadAllText(path)); }
            catch (Exception error) when (IsInvalid(error))
            { throw new JsonSerializationException("NOMAD cannot use " + Path.GetFileName(path) + ". " + error.Message); }
            catch (Exception error) when (error is IOException || error is UnauthorizedAccessException)
            { throw NOMADConfig.FileError("NOMAD cannot read " + Path.GetFileName(path) + ". ", error); }
        }

        // The checks of the links, the lens and the numbers have their own error types.
        private static bool IsInvalid(Exception error) => error is JsonException || error is FormatException ||
            error is InvalidDataException || error is ArgumentException || error is InvalidOperationException;

        internal bool CheckForConnection(NOMADProfiles active, bool connectionOpen)
        {
            if (PayloadController.HasPendingWork)
            { throw new InvalidOperationException("Wait for the payload command/repeat to finish, or send Safe, before saving settings."); }
            bool connectionChanged = !string.Equals(SelectedId, active.SelectedId, StringComparison.OrdinalIgnoreCase) ||
                !Selected.Config.HasSameRouterSettings(active.Selected.Config);
            if (connectionChanged && connectionOpen)
            {
                throw new InvalidOperationException("Disconnect Mission Planner before changing aircraft or physical links.");
            }
            return connectionChanged;
        }

        internal bool SaveForConnection(NOMADProfiles active, bool connectionOpen)
        {
            bool connectionChanged = CheckForConnection(active, connectionOpen);
            Save();
            return connectionChanged;
        }
    }
}
