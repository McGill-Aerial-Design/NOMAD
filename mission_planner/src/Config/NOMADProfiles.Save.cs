// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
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
        private const string UseSettings = "Open Settings after landing and click Save to use the present file.";
        private const string OldValues = "Aircraft profiles", UnsavedChoice = "Aircraft profile change",
            MissingFile = "Aircraft profile file";
        // A click can save, so the wait is short. A load happens on the ground.
        private const int SaveWaitMilliseconds = 500, LoadWaitMilliseconds = 5000;

        // All copies of the profiles in this window share it.
        private Stored _stored = new Stored();
        private sealed class Stored
        {
            // What this window read from the file or wrote to it last. Null until then.
            internal NOMADProfiles Content;
            // The time of the backup, when this window started from it. Until a save from Settings.
            internal DateTime? BackupTime;
            // The old aircraft of this window that the operator knows already.
            internal string Told = "";
        }
        internal const string SelectFirst = "Nothing was saved. Select an aircraft in the list first.";
        // Why a draft of Settings cannot be saved; null when it can.
        [JsonIgnore] internal string Refused { get; set; }

        public void Save() => Save(true);

        // For what the operator changes in flight. The change works in this window in each case. If the file cannot have it
        // now, it goes into the file with the next good save.
        internal void SaveChoice(string done) => Guard.Try(UnsavedChoice, () => Save(false), (work, error) =>
            NotificationService.Shared?.ShowFailure(work, done + " Not saved",
                done + " It is used now, but not saved: " + error.GetBaseException().Message));

        private void Save(bool settings)
        {
            Validate();
            if (Refused != null) { throw new IOException(Refused); }
            NOMADProfiles before = _stored.Content, file = null;
            Locked(_path, SaveWaitMilliseconds, "Nothing was saved. Try again.", () => file = Write(settings));
            Tell(file, before);
        }

        // Lock order: this lock is the last one. Its work only reads and writes files, and takes no other lock, waits for no
        // thread and shows nothing.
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
            Mutex file;
            try { file = new Mutex(false, LockName(path)); }
            catch (UnauthorizedAccessException)
            {
                throw new IOException("A Mission Planner window that runs as administrator uses the aircraft profiles. " +
                    "Close it, then try again.");
            }
            using (file)
            {
                bool taken;
                try { taken = file.WaitOne(wait); }
                // The other window ended during its save. Then the file is complete, or it is missing and there is a backup.
                catch (AbandonedMutexException) { taken = true; }
                if (!taken)
                { throw new IOException("A different Mission Planner window saves the aircraft profiles now. " + refused); }
                try { work(); }
                finally { file.ReleaseMutex(); }
            }
        }

        // Returns what the file has now; null when there was no file before.
        private NOMADProfiles Write(bool settings)
        {
            NOMADProfiles before = _stored.Content, file = File.Exists(_path) ? ReadAtSave() : null;
            // A new file from the backup would hide at the next start that the profiles are old.
            if (file == null && !settings && _stored.BackupTime != null)
            { throw new IOException("The profiles are from the backup. Open Settings after landing, check each aircraft and click Save."); }
            string wayOut = " Nothing was saved. " + (!settings ? UseSettings : "Export the aircraft if you need your entries. " +
                "Then close Settings and open it again: it shows the present file, and you must make your entries again.");
            if (file != null && before == null)
            { throw new IOException(OtherWindow + "This window started when there was no profile file." + wayOut); }
            if (file != null && Text(file) == Text(before)) { file = this; }
            else if (file != null) { MergeInto(file, before, wayOut); }
            NOMADConfig.WriteAtomically(_path, Text(file ?? this));
            _stored.Content = Deserialize(Text(this));
            return file;
        }

        private void Tell(NOMADProfiles file, NOMADProfiles before)
        {
            NotificationService.Shared?.RemoveFailure(UnsavedChoice);
            if (_stored.BackupTime != null) { NotificationService.Shared?.RemoveFailure(MissingFile); }
            else if (file == null && before != null)
            {
                Log.Warn("The aircraft profile file was missing. NOMAD made it again from the profiles of this window.");
                NotificationService.Shared?.ShowFailure(MissingFile, "The aircraft profile file was missing",
                    "NOMAD made it again from the profiles of this window. A later change of a different window is not in it. " +
                    "Check the aircraft profiles after landing. The save before the last one is in " +
                    Path.GetFileName(_path) + ".bak.");
            }
            _stored.BackupTime = null;
            TellOldValues(file ?? this);
        }

        private NOMADProfiles ReadAtSave()
        {
            try { return ReadFile(_path); }
            catch (JsonException error)
            {
                string name = Path.GetFileName(_path);
                throw new IOException(error.Message + " Nothing was saved. Do not close this window. First export each " +
                    "aircraft in Settings. Then close Mission Planner, move " + name + " and " + name + ".bak to a different " +
                    "folder, start Mission Planner and load each export in Settings.");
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
        private void MergeInto(NOMADProfiles file, NOMADProfiles before, string wayOut)
        {
            bool old = before.Aircraft.Any(item => Settings(item.Config) != Settings(file.Find(item.Id)?.Config));
            foreach (string id in before.Aircraft.Concat(Aircraft).Select(item => item.Id)
                .Distinct(StringComparer.OrdinalIgnoreCase).ToList())
            {
                AircraftProfile was = before.Find(id), now = Find(id), other = file.Find(id);
                string wasSettings = Settings(was?.Config), settings = Settings(now?.Config), others = Settings(other?.Config);
                bool changed = settings != wasSettings && settings != others;
                if (changed && wasSettings != others)
                { throw new IOException(OtherWindow + "Both windows changed \"" + (now ?? was).Name + "\"." + wayOut); }
                // It can be a copy of an aircraft that the other window corrected.
                if (changed && was == null && old)
                { throw new IOException(OtherWindow + "\"" + now.Name + "\" can have old values of it." + wayOut); }
                if (was != null && now != null && other != null) { other.Config = Merged(was.Config, now.Config, other.Config, changed); }
                else if (changed && now != null) { file.Aircraft.Add(now); }
                else if (changed) { file.Aircraft.Remove(other); }
            }
            // The next start uses the selection that was changed last, if the file has it.
            if (SelectedId != before.SelectedId && file.Find(SelectedId) != null || file.Find(file.SelectedId) == null)
            { file.SelectedId = (file.Find(SelectedId) ?? file.Aircraft.FirstOrDefault())?.Id; }
            try { file.Validate(); }
            catch (JsonException error) { throw new IOException(OtherWindow + error.Message + wayOut); }
        }

        // A camera or arrow keys that this window did not change come from the file.
        private static NOMADConfig Merged(NOMADConfig was, NOMADConfig now, NOMADConfig other, bool changed)
        {
            var result = (changed ? now : other).Clone();
            string camera = (now.SelectedVideoInputName != was.SelectedVideoInputName ? now : other).SelectedVideoInputName;
            if (result.VideoInputs.Exists(input => string.Equals(input.Name, camera, StringComparison.OrdinalIgnoreCase)))
            { result.SelectedVideoInputName = camera; }
            result.GimbalArrowKeysEnabled =
                (now.GimbalArrowKeysEnabled != was.GimbalArrowKeysEnabled ? now : other).GimbalArrowKeysEnabled;
            return result;
        }

        // For Settings: the present file with the changes in flight of this window, so a save there never uses old values. The
        // aircraft gets nothing before that save. "notice" is what the operator must know first.
        internal NOMADProfiles Draft(bool connected, out string notice)
        {
            NOMADProfiles draft = null;
            notice = "";
            try { Locked(_path, SaveWaitMilliseconds, "", () => draft = File.Exists(_path) ? ReadAtSave() : null); }
            catch (IOException error)
            {
                draft = Clone();
                draft.Refused = error.Message;
                notice = "Export only: Settings shows the values of this window and cannot save them. " + error.Message;
                return draft;
            }
            if (draft == null) { return Clone(); }
            draft._path = _path;
            draft._stored = new Stored { Content = Deserialize(Text(draft)), BackupTime = _stored.BackupTime };
            NOMADConfig now = Selected.Config, was = _stored.Content?.Find(SelectedId)?.Config ?? now;
            var lost = InFlight(was, now);
            if (draft.Find(SelectedId) is AircraftProfile other)
            {
                draft.SelectedId = other.Id;
                bool unsaved = Settings(now) != Settings(was), refused = unsaved && Settings(was) != Settings(other.Config);
                other.Config = Merged(was, now, other.Config, unsaved && !refused);
                lost = lost.Intersect(InFlight(other.Config, now));
                if (connected && Settings(now) != Settings(other.Config))
                {
                    notice = "Save changes the outputs of the connected aircraft \"" + Selected.Name +
                        "\" at once. Check its PWM limits and Safe positions first. ";
                }
            }
            else
            {
                draft.Refused = SelectFirst;
                notice = "The file does not have \"" + Selected.Name + "\", which this window uses. Select an aircraft. ";
            }
            string discarded = string.Join(", ", lost), names = Different(draft);
            if (discarded != "") { notice += "Save discards these changes of this window: " + discarded + ". "; }
            if (names != "") { notice += OtherWindow + "New, changed or removed: " + names + ". Settings shows the present file."; }
            return draft;
        }

        // What an operator can change in flight and "to" has different from "from". A camera that "from" does not have is
        // different in each part, also when its new value is empty.
        private static IEnumerable<string> InFlight(NOMADConfig from, NOMADConfig to)
        {
            if (from.SelectedVideoInputName != to.SelectedVideoInputName) { yield return "selected camera"; }
            if (from.GimbalArrowKeysEnabled != to.GimbalArrowKeysEnabled) { yield return "arrow keys"; }
            foreach (var camera in to.VideoInputs)
            {
                var old = from.VideoInputs.Find(input => input.Name == camera.Name);
                if (old?.DetectorModelProfilePath != camera.DetectorModelProfilePath)
                { yield return "detection model of " + camera.Name; }
                if (old?.CameraDelayEstimateMs != camera.CameraDelayEstimateMs) { yield return "camera delay of " + camera.Name; }
                if (old?.AirframeMask != camera.AirframeMask) { yield return "airframe mask of " + camera.Name; }
            }
        }

        private string Different(NOMADProfiles file) => ReferenceEquals(file, this) ? "" : string.Join(", ",
            file.Aircraft.Concat(Aircraft)
                .Where(item => Settings(file.Find(item.Id)?.Config) != Settings(Find(item.Id)?.Config))
                .Select(item => "\"" + (file.Find(item.Id) ?? item).Name + "\"").Distinct());

        // The aircraft uses the values of this window, for example a PWM limit, until a save from Settings.
        private void TellOldValues(NOMADProfiles file)
        {
            string known = _stored.Told;
            _stored.Told = Different(file);
            if (_stored.Told == "") { NotificationService.Shared?.RemoveFailure(OldValues); }
            else if (_stored.Told != known) { RepeatOldValues(); }
        }

        // Also at a connect: that is the last moment on the ground.
        internal void RepeatOldValues()
        {
            if (_stored.Told == "") { return; }
            Log.Warn("The file has other values than this window: " + _stored.Told);
            NotificationService.Shared?.ShowFailure(OldValues, "This window uses old aircraft settings", OtherWindow +
                "New, changed or removed: " + _stored.Told + ". " + UseSettings);
        }
    }
}
