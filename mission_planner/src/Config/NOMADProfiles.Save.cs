// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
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
        private const string NotSaved = "Nothing was saved. Restart this Mission Planner after landing to load that change, " +
            "then make yours again.";

        // What this window read from the file or wrote to it last. All copies of the profiles in this window share it.
        private Stored _stored = new Stored();
        private sealed class Stored
        {
            // Null until this window read or wrote the file.
            internal JObject Content;
            // The differences that the operator knows already.
            internal string Told = "";
        }

        // The same text as in the file, so an equal value compares equal.
        private JObject Document() => (JObject)NOMADConfig.ReadToken(JsonConvert.SerializeObject(this));

        public void Save()
        {
            Validate();
            // debt: this name is for one Windows session; revisit when two Windows users share one custom data folder; then
            // use a lock file
            using (var writer = new Mutex(false, "Local\\NOMAD.AircraftProfiles"))
            {
                if (!Take(writer))
                {
                    throw new IOException("A different Mission Planner window saves the profiles now. Nothing was saved. " +
                        "Try again.");
                }
                try { Write(); }
                finally { writer.ReleaseMutex(); }
            }
        }

        // A click can save, so the wait is short.
        private static bool Take(Mutex writer)
        {
            try { return writer.WaitOne(500); }
            // The other window ended during its save. The file is complete, because a save replaces it in one step.
            catch (AbandonedMutexException) { return true; }
        }

        private void Write()
        {
            var mine = Document();
            var result = this;
            var file = File.Exists(_path) ? ReadFile(_path).Document() : null;
            bool changed = file != null && !JToken.DeepEquals(file, _stored.Content);
            if (changed)
            {
                if (_stored.Content == null)
                { throw new IOException(OtherWindow + "This window started when there was no profile file. " + NotSaved); }
                Merge(_stored.Content, mine, file);
                try { result = Deserialize(file.ToString()); }
                catch (JsonException error) { throw new IOException(OtherWindow + error.Message + " " + NotSaved); }
            }
            NOMADConfig.WriteAtomically(_path, JsonConvert.SerializeObject(result, Formatting.Indented));
            _stored.Content = mine;
            Tell(changed ? Differences(result.Document(), mine) : "");
        }

        // The aircraft uses the values of this window, for example a PWM limit, until the restart.
        private void Tell(string differences)
        {
            if (differences == _stored.Told) { return; }
            _stored.Told = differences;
            if (differences == "") { return; }
            NotificationService.Shared?.ShowFailure("Aircraft profiles", "This window uses old aircraft settings",
                OtherWindow + "Different: " + differences + ". Your change is saved. This window keeps its old values until " +
                "you restart this Mission Planner. Do that after landing.");
            Log.Warn("The file has changes of a different window, and this window does not use them: " + differences);
        }

        private enum Rule
        {
            // Settings that only work together, for example a payload, its button and a gimbal axis on the same servo.
            Outputs,
            Links,
            // A setting that has no effect on a different one.
            Single,
            // What this window shows now. The last save is good.
            Choice,
        }

        // The rule and the name for the operator. A new setting is an output until somebody decides.
        private static KeyValuePair<Rule, string> RuleOf(string field)
        {
            KeyValuePair<Rule, string> As(Rule rule, string text) => new KeyValuePair<Rule, string>(rule, text);
            switch (field)
            {
                case nameof(NOMADConfig.SelectedVideoInputName): return As(Rule.Choice, "selected camera");
                case nameof(NOMADConfig.GimbalArrowKeysEnabled): return As(Rule.Choice, "gimbal arrow keys");
                case nameof(NOMADConfig.RouterClientEnabled):
                case nameof(NOMADConfig.RouterLocalPort):
                case nameof(NOMADConfig.RouterLinks):
                case nameof(NOMADConfig.RouterPreferredLink):
                case nameof(NOMADConfig.LinkMonitorInterval): return As(Rule.Links, "links");
                case nameof(NOMADConfig.AircraftName): return As(Rule.Single, "aircraft name");
                case nameof(NOMADConfig.FlightControllerModel): return As(Rule.Single, "flight controller note");
                case nameof(NOMADConfig.ReceiverType): return As(Rule.Single, "receiver note");
                case nameof(NOMADConfig.AircraftFirmware): return As(Rule.Single, "firmware note");
                case nameof(NOMADConfig.Airframe): return As(Rule.Single, "airframe note");
                case nameof(NOMADConfig.AutoStartHudVideo): return As(Rule.Single, "start of the HUD video");
                case nameof(NOMADConfig.DebugMode): return As(Rule.Single, "startup diagnostics");
                case nameof(NOMADConfig.AudioAlerts): return As(Rule.Single, "audio alerts");
                case nameof(NOMADConfig.AltitudeCallouts): return As(Rule.Single, "altitude callouts");
                case nameof(NOMADConfig.ActuatorDefinitions): return As(Rule.Outputs, "payload outputs");
                case nameof(NOMADConfig.Inputs): return As(Rule.Outputs, "control inputs");
                case nameof(NOMADConfig.VideoInputs): return As(Rule.Outputs, "cameras and gimbal outputs");
                default: return As(Rule.Outputs, "gimbal control");
            }
        }

        // Puts into "file" what is different between "before" and "mine".
        private static void Merge(JObject before, JObject mine, JObject file)
        {
            // Each window can use a different aircraft. The file only has the one for the next start.
            if (!JToken.DeepEquals(before[nameof(SelectedId)], mine[nameof(SelectedId)]))
            { file[nameof(SelectedId)] = mine[nameof(SelectedId)]; }
            foreach (string id in Ids(before, mine))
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
                else
                {
                    throw new IOException(OtherWindow + "One window removed \"" + Name(old ?? now) +
                        "\" and the other changed it. " + NotSaved);
                }
            }
        }

        // Two changes in one group can each be correct and together drive the wrong output, so a group is never mixed.
        private static void MergeAircraft(JObject old, JObject now, JObject other)
        {
            foreach (var group in now.Properties().Select(property => property.Name).GroupBy(field =>
            {
                var rule = RuleOf(field).Key;
                return rule == Rule.Outputs || rule == Rule.Links ? rule.ToString() : field;
            }))
            {
                bool Same(JObject one, JObject two) => group.All(field => JToken.DeepEquals(one[field], two[field]));
                if (Same(old, now) || Same(now, other)) { continue; }
                if (RuleOf(group.First()).Key != Rule.Choice && !Same(old, other))
                {
                    var fields = group.Where(field => !JToken.DeepEquals(old[field], now[field]) ||
                        !JToken.DeepEquals(old[field], other[field]));
                    string texts = Texts(fields);
                    throw new IOException(OtherWindow + "Both windows changed settings of \"" +
                        (string)old[nameof(NOMADConfig.AircraftName)] + "\": " + texts + ". " +
                        (texts.Contains(", ") ? "These settings belong together. " : "") + NotSaved);
                }
                foreach (string field in group) { other[field] = now[field].DeepClone(); }
            }
        }

        // What the file has and this window does not use, for the operator. A choice is not an old value.
        private static string Differences(JObject file, JObject mine) => string.Join("; ", Ids(file, mine).Select(id =>
        {
            JToken theirs = Find(file, id), ours = Find(mine, id);
            if (ours == null) { return "\"" + Name(theirs) + "\" is new"; }
            if (theirs == null) { return "\"" + Name(ours) + "\" is removed"; }
            var fields = Config(ours).Properties().Select(property => property.Name).Where(field =>
                RuleOf(field).Key != Rule.Choice && !JToken.DeepEquals(Config(theirs)[field], Config(ours)[field])).ToList();
            return fields.Count == 0 ? null : Texts(fields) + " of \"" + Name(theirs) + "\"";
        }).Where(text => text != null));

        private static string Texts(IEnumerable<string> fields) =>
            string.Join(", ", fields.Select(field => RuleOf(field).Value).Distinct());

        private static List<string> Ids(JObject one, JObject two) => one[nameof(Aircraft)].Concat(two[nameof(Aircraft)])
            .Select(aircraft => (string)aircraft[nameof(AircraftProfile.Id)]).Distinct(StringComparer.OrdinalIgnoreCase).ToList();
        private static JObject Config(JToken aircraft) => (JObject)aircraft[nameof(AircraftProfile.Config)];
        private static string Name(JToken aircraft) => (string)Config(aircraft)[nameof(NOMADConfig.AircraftName)];
        private static JToken Find(JObject profiles, string id) => profiles[nameof(Aircraft)].FirstOrDefault(aircraft =>
            string.Equals((string)aircraft[nameof(AircraftProfile.Id)], id, StringComparison.OrdinalIgnoreCase));
    }
}
