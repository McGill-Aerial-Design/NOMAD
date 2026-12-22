// SPDX-License-Identifier: Apache-2.0
using System;
using System.IO;
using System.Linq;
using System.Threading;
using Newtonsoft.Json;
using Newtonsoft.Json.Linq;

namespace NOMAD.MissionPlanner
{
    // Each Mission Planner window has its own copy of all profiles, and all windows write one file. So a save changes only
    // what the operator changed in this window, and it never writes back an old value of a different window.
    public sealed partial class NOMADProfiles
    {
        private const string OtherWindow = "A different Mission Planner window changed the aircraft profiles. ";
        private const string NotSaved = "Nothing was saved. Restart this Mission Planner to load that change, then make yours again.";

        // What this window read from the file or wrote to it last. All copies of the profiles in this window share it.
        private Stored _stored = new Stored();
        private sealed class Stored
        { internal JObject Content = new JObject { [nameof(Aircraft)] = new JArray(), [nameof(SelectedId)] = "" }; }

        // The same text as in the file, so an equal value compares equal.
        private JObject Document() => (JObject)NOMADConfig.ReadToken(JsonConvert.SerializeObject(this));

        public void Save()
        {
            Validate();
            using (var writer = new Mutex(false, "Local\\NOMAD.AircraftProfiles"))
            {
                if (!Take(writer)) { throw new IOException("A different Mission Planner window saves the profiles now. Try again."); }
                try { Write(); }
                finally { writer.ReleaseMutex(); }
            }
        }

        private static bool Take(Mutex writer)
        {
            try { return writer.WaitOne(5000); }
            // The other window ended during its save. The file is complete, because a save replaces it in one step.
            catch (AbandonedMutexException) { return true; }
        }

        private void Write()
        {
            var mine = Document();
            var result = this;
            var file = File.Exists(_path) ? ReadFile(_path).Document() : null;
            if (file != null && !JToken.DeepEquals(file, _stored.Content))
            {
                Merge(_stored.Content, mine, file);
                try { result = Deserialize(file.ToString()); }
                catch (JsonException error) { throw new IOException(OtherWindow + error.Message + " " + NotSaved); }
            }
            NOMADConfig.WriteAtomically(_path, JsonConvert.SerializeObject(result, Formatting.Indented));
            _stored.Content = mine;
            if (JToken.DeepEquals(result.Document(), mine)) { return; }
            // The aircraft uses the values of this window, for example a PWM limit, until the restart.
            NotificationService.Shared?.ShowFailure("Aircraft profiles", "Different aircraft profiles in two windows",
                OtherWindow + "NOMAD saved your change and kept the other one. This window still uses its old values. " +
                "Restart this Mission Planner to use the new values.");
            Log.Warn("The file has changes of a different window. NOMAD kept them, and this window does not use them.");
        }

        // Puts into "file" what is different between "before" and "mine".
        private static void Merge(JObject before, JObject mine, JObject file)
        {
            // Each window can use a different aircraft. The file only has the one for the next start.
            if (!JToken.DeepEquals(before[nameof(SelectedId)], mine[nameof(SelectedId)]))
            { file[nameof(SelectedId)] = mine[nameof(SelectedId)]; }
            var ids = before[nameof(Aircraft)].Concat(mine[nameof(Aircraft)]).Select(Id).Distinct(StringComparer.OrdinalIgnoreCase);
            foreach (string id in ids.ToList())
            {
                JToken old = Find(before, id), now = Find(mine, id), other = Find(file, id);
                // Not changed here, or both windows made the same change, for example removed the same aircraft.
                if (JToken.DeepEquals(old, now) || JToken.DeepEquals(now, other)) { continue; }
                if (old != null && now != null && other != null) { MergeAircraft(Config(old), Config(now), Config(other)); }
                else if (JToken.DeepEquals(old, other))
                {
                    other?.Remove();
                    if (now != null) { ((JArray)file[nameof(Aircraft)]).Add(now.DeepClone()); }
                }
                else { throw Conflict((string)Config(old ?? now)[nameof(NOMADConfig.AircraftName)], "the settings"); }
            }
        }

        private static void MergeAircraft(JObject old, JObject now, JObject other)
        {
            foreach (var field in now.Properties())
            {
                if (JToken.DeepEquals(old[field.Name], field.Value) || JToken.DeepEquals(other[field.Name], field.Value)) { continue; }
                if (!JToken.DeepEquals(old[field.Name], other[field.Name]))
                { throw Conflict((string)old[nameof(NOMADConfig.AircraftName)], field.Name); }
                other[field.Name] = field.Value.DeepClone();
            }
        }

        private static IOException Conflict(string aircraft, string what) =>
            new IOException(OtherWindow + "Both windows changed " + what + " of \"" + aircraft + "\". " + NotSaved);

        private static string Id(JToken aircraft) => (string)aircraft[nameof(AircraftProfile.Id)];
        private static JObject Config(JToken aircraft) => (JObject)aircraft[nameof(AircraftProfile.Config)];
        private static JToken Find(JObject profiles, string id) => profiles[nameof(Aircraft)]
            .FirstOrDefault(aircraft => string.Equals(Id(aircraft), id, StringComparison.OrdinalIgnoreCase));
    }
}
