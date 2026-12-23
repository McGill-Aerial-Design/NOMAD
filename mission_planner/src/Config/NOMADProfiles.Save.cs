// SPDX-License-Identifier: Apache-2.0
using System;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using System.Text;
using System.Threading;
using Newtonsoft.Json;
using Newtonsoft.Json.Linq;

namespace NOMAD.MissionPlanner
{
    // Each Mission Planner window has its own copy of all profiles, and all windows write one file. A save changes only the
    // aircraft that the operator changed in this window. Two changes of one aircraft are never mixed, because each can be
    // correct and together they can drive the wrong output.
    public sealed partial class NOMADProfiles
    {
        private const string OtherWindow = "A different Mission Planner window changed the aircraft profiles. ";
        private const string NotSaved = "Nothing was saved. Restart this Mission Planner after landing to load that change, " +
            "then make yours again.";
        private const string OldValues = "Aircraft profiles", UnsavedChoice = "Aircraft profile change";
        // A click can save, so the wait is short. A load happens on the ground.
        private const int SaveWaitMilliseconds = 500, LoadWaitMilliseconds = 5000;

        // All copies of the profiles in this window share it.
        private Stored _stored = new Stored();
        private sealed class Stored
        {
            // What this window read from the file or wrote to it last. Null until then.
            internal NOMADProfiles Content;
            // The old aircraft of this window that the operator knows already.
            internal string Told = "";
        }

        public void Save() => Save(true);

        // For what the operator changes in flight. The change works in this window in each case. If the file cannot have it
        // now, it goes into the file with the next good save.
        internal void SaveChoice(string done) => Guard.Try(UnsavedChoice, () => Save(false), (work, error) =>
            NotificationService.Shared?.ShowFailure(work, done + " Not saved",
                done + " It is not saved: " + error.GetBaseException().Message));

        private void Save(bool tellAgain)
        {
            Validate();
            Locked(_path, SaveWaitMilliseconds, "Nothing was saved. Try again.", () => Write(tellAgain));
        }

        // debt: this name is for one Windows session; revisit when two Windows users share one custom data folder; then use a
        // lock file
        private static string LockName(string path)
        {
            using (var hash = SHA256.Create())
            {
                return "Local\\NOMAD.AircraftProfiles." + BitConverter.ToString(
                    hash.ComputeHash(Encoding.UTF8.GetBytes(Path.GetFullPath(path).ToUpperInvariant())));
            }
        }

        private static void Locked(string path, int wait, string refused, Action work)
        {
            using (var file = new Mutex(false, LockName(path)))
            {
                bool taken;
                try { taken = file.WaitOne(wait); }
                // The other window ended during its save. The file is complete, because a save replaces it in one step.
                catch (AbandonedMutexException) { taken = true; }
                if (!taken)
                { throw new IOException("A different Mission Planner window saves the aircraft profiles now. " + refused); }
                try { work(); }
                finally { file.ReleaseMutex(); }
            }
        }

        private void Write(bool tellAgain)
        {
            NOMADProfiles before = _stored.Content, file = File.Exists(_path) ? ReadAtSave() : null, result = this;
            if (file != null && (before == null || Text(file) != Text(before)))
            {
                if (before == null)
                { throw new IOException(OtherWindow + "This window started when there was no profile file. " + NotSaved); }
                MergeInto(file, before);
                result = file;
            }
            NOMADConfig.WriteAtomically(_path, Text(result));
            _stored.Content = Deserialize(Text(this));
            NotificationService.Shared?.RemoveFailure(UnsavedChoice);
            if (file == null && before != null)
            {
                Log.Warn("The aircraft profile file was missing. NOMAD made it again from the profiles of this window.");
                NotificationService.Shared?.ShowFailure("Aircraft profile file", "The aircraft profile file was missing",
                    "NOMAD made it again from the profiles of this window. A later change of a different window is not in it. " +
                    "Check the aircraft profiles after landing.");
            }
            TellOldValues(result, tellAgain);
        }

        private NOMADProfiles ReadAtSave()
        {
            try { return ReadFile(_path); }
            catch (JsonException error)
            {
                throw new IOException(error.Message +
                    " Nothing was saved. Do not close this window. Export each aircraft in Settings first.");
            }
        }

        private static string Text(NOMADProfiles profiles) => JsonConvert.SerializeObject(profiles, Formatting.Indented);
        private AircraftProfile Find(string id) => Aircraft.FirstOrDefault(aircraft =>
            string.Equals(aircraft.Id, id, StringComparison.OrdinalIgnoreCase));

        // Without the selected camera and the arrow keys: the last use of an aircraft is not a change of the aircraft.
        internal static string Settings(NOMADConfig config)
        {
            if (config == null) { return ""; }
            var settings = JObject.FromObject(config);
            settings.Remove(nameof(NOMADConfig.SelectedVideoInputName));
            settings.Remove(nameof(NOMADConfig.GimbalArrowKeysEnabled));
            return settings.ToString();
        }

        // Puts what is different between "before" and this window into "file".
        private void MergeInto(NOMADProfiles file, NOMADProfiles before)
        {
            bool old = before.Aircraft.Any(item => Settings(item.Config) != Settings(file.Find(item.Id)?.Config));
            foreach (string id in before.Aircraft.Concat(Aircraft).Select(item => item.Id)
                .Distinct(StringComparer.OrdinalIgnoreCase).ToList())
            {
                AircraftProfile was = before.Find(id), now = Find(id), other = file.Find(id);
                string wasSettings = Settings(was?.Config), settings = Settings(now?.Config), others = Settings(other?.Config);
                if (settings == wasSettings || settings == others) { CopyChoices(was, now, other); continue; }
                if (wasSettings != others)
                { throw new IOException(OtherWindow + "Both windows changed \"" + (now ?? was).Name + "\". " + NotSaved); }
                // It can be a copy of an aircraft that the other window corrected.
                if (was == null && old)
                { throw new IOException(OtherWindow + "\"" + now.Name + "\" can have old values of it. " + NotSaved); }
                int place = other == null ? file.Aircraft.Count : file.Aircraft.IndexOf(other);
                if (other != null) { file.Aircraft.RemoveAt(place); }
                if (now != null) { file.Aircraft.Insert(place, now); }
            }
            // The next start uses the selection that was changed last, if the file has it.
            if (SelectedId != before.SelectedId && file.Find(SelectedId) != null || file.Find(file.SelectedId) == null)
            { file.SelectedId = (file.Find(SelectedId) ?? file.Aircraft.FirstOrDefault())?.Id; }
            try { file.Validate(); }
            catch (JsonException error) { throw new IOException(OtherWindow + error.Message + " " + NotSaved); }
        }

        private static void CopyChoices(AircraftProfile was, AircraftProfile now, AircraftProfile other)
        {
            if (was == null || now == null || other == null) { return; }
            string camera = now.Config.SelectedVideoInputName;
            if (camera != was.Config.SelectedVideoInputName && other.Config.VideoInputs.Exists(input =>
                string.Equals(input.Name, camera, StringComparison.OrdinalIgnoreCase)))
            { other.Config.SelectedVideoInputName = camera; }
            if (now.Config.GimbalArrowKeysEnabled != was.Config.GimbalArrowKeysEnabled)
            { other.Config.GimbalArrowKeysEnabled = now.Config.GimbalArrowKeysEnabled; }
        }

        // The aircraft uses the values of this window, for example a PWM limit, until the restart.
        private void TellOldValues(NOMADProfiles file, bool tellAgain)
        {
            string names = ReferenceEquals(file, this) ? "" : string.Join(", ", file.Aircraft.Concat(Aircraft)
                .Where(item => Settings(file.Find(item.Id)?.Config) != Settings(Find(item.Id)?.Config))
                .Select(item => "\"" + (file.Find(item.Id) ?? item).Name + "\"").Distinct());
            if (names == "" && _stored.Told != "") { NotificationService.Shared?.RemoveFailure(OldValues); }
            bool tell = names != "" && (tellAgain || names != _stored.Told);
            _stored.Told = names;
            if (!tell) { return; }
            Log.Warn("The file has other values than this window: " + names);
            NotificationService.Shared?.ShowFailure(OldValues, "This window uses old aircraft settings", OtherWindow +
                "New, changed or removed: " + names + ". Your change is saved. This window keeps its old values until you " +
                "restart this Mission Planner. Do that after landing.");
        }
    }
}
