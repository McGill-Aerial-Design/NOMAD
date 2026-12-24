// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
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
        private const string ProfileFile = "Aircraft profiles", UnsavedChoice = "Aircraft profile change";
        private const string SlowSave = "Slow aircraft profile change";
        private const string Busy = "A different Mission Planner window saves the aircraft profiles now. ";
        // A click can save, so the wait is short. A load happens on the ground.
        private const int SaveWaitMilliseconds = 500, LoadWaitMilliseconds = 5000;

        // All copies of the profiles in this window share it. Only the work in Files uses its other values, one after the
        // other, so a save that waits for the disk never mixes with a different one. A load fills them before that.
        private Stored _stored = new Stored();
        private sealed class Stored
        {
            internal readonly FileQueue Files = new FileQueue();
            // The plugin stopped. The next start reads the file, so a save that still waits must not write it or show a
            // notification.
            internal volatile bool Ended;
            internal volatile Task LastChoice = Task.CompletedTask;
            // What this window read from the file or wrote to it last. Null until then.
            internal NOMADProfiles Content;
            // The time of the backup, when this window started from it. Until a save from Settings.
            internal DateTime? BackupTime;
            // Settings shows the file. If the file is gone at Save, the operator did not see that.
            internal bool ShowsFile;
        }

        internal FileQueue Files => _stored.Files;
        private NotificationService Notices => _stored.Ended ? null : NotificationService.Shared;

        // The UI thread waits here, and the save shows notifications. So a receiver of a notification must not wait for the UI
        // thread: it uses BeginInvoke.
        public void Save() => Files.Run(() => Save(true)).GetAwaiter().GetResult();

        // For what the operator changes in flight. The change works in this window in each case. If the file cannot have it
        // now, it goes into the file with the next good save. The caller does not wait for the disk. The text is from this
        // moment: a later change has its own save.
        internal Task SaveChoice(string done)
        {
            string text = Text(this);
            var saved = Files.Run(() => Guard.Try(UnsavedChoice, () => Copy(text).Save(false), (work, error) =>
                Notices?.ShowFailure(work, done + " Not saved",
                    "It is used now, but not saved: " + error.GetBaseException().Message)));
            _stored.LastChoice = saved;
            _ = WatchSave(saved, done);
            return saved;
        }

        // A disk that hangs gives no error. One notification for all choices that wait, until the last one is saved.
        private async Task WatchSave(Task saved, string done)
        {
            bool late = await Task.WhenAny(saved, Task.Delay(5000)).ConfigureAwait(false) != saved;
            if (late && Notices?.Notifications.Any(row => row.FailedWork == SlowSave) == false)
            {
                Notices?.ShowFailure(SlowSave, done + " Not saved yet",
                    "It is used now, but not saved yet: the disk does not answer.");
            }
            await saved.ConfigureAwait(false);
            if (_stored.LastChoice.IsCompleted) { Notices?.RemoveFailure(SlowSave); }
        }

        // For the plugin stop. A save that did not start to write by then is lost, and the log says so.
        internal void EndSaves()
        {
            if (!Files.Wait(3000)) { Log.Warn("NOMAD stopped before the disk had the aircraft profiles."); }
            _stored.Ended = true;
        }

        private void Save(bool settings)
        {
            Validate();
            NOMADProfiles file = null;
            Exception noCopy = null;
            Locked(_path, SaveWaitMilliseconds, "Nothing was saved. Try again.", () => file = Write(settings, out noCopy));
            Guard.Try("Copy of the old aircraft profiles", () => { if (noCopy != null) { throw noCopy; } }, Guard.Notify);
            Notices?.RemoveFailure(UnsavedChoice);
            Tell(file, false);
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
            var clock = Stopwatch.StartNew();
            Mutex file = null;
            while (file == null)
            {
                try { file = new Mutex(false, LockName(path)); }
                // A window that runs as administrator has the lock. It has it only during a save.
                catch (UnauthorizedAccessException)
                {
                    if (clock.ElapsedMilliseconds >= wait) { throw new IOException(Busy + refused); }
                    Thread.Sleep(20);
                }
            }
            using (file)
            {
                bool taken;
                try { taken = file.WaitOne((int)Math.Max(0, wait - clock.ElapsedMilliseconds)); }
                // The other window ended during its save. Then the file is complete, or it is missing and there is a backup.
                catch (AbandonedMutexException) { taken = true; }
                if (!taken) { throw new IOException(Busy + refused); }
                try { work(); }
                finally { file.ReleaseMutex(); }
            }
        }

        // The present file; null without one.
        private static NOMADProfiles ReadPresent(string path)
        {
            NOMADProfiles file = null;
            Locked(path, SaveWaitMilliseconds, "Try again.", () => file = ReadUnlocked(path));
            return file;
        }

        // The team gets only what the profile file has.
        internal static bool FileHas(NOMADConfig config) => ReadPresent(DefaultPath)?.Aircraft.Any(item =>
            item.Name == config.AircraftName && Settings(item.Config) == Settings(config)) == true;

        private static NOMADProfiles ReadUnlocked(string path)
        {
            try { return File.Exists(path) ? ReadFile(path) : null; }
            catch (JsonException error)
            {
                string name = Path.GetFileName(path);
                throw new IOException(error.Message + " Do not close this window. On the ground, export each aircraft in Settings. " +
                    "Then close Mission Planner, move " + name + " and " + name + ".bak to a different folder and start " +
                    "Mission Planner. In Settings, for each export, click New, then load it.");
            }
        }

        // Returns what the file has now. noCopy: why the file of an older version has no copy.
        private NOMADProfiles Write(bool settings, out Exception noCopy)
        {
            noCopy = null;
            NOMADProfiles before = _stored.Content, file = ReadUnlocked(_path);
            // This save, or the next one, replaces the backup too.
            string old = file == null ? _path + ".bak" : _path;
            Exception Refused(string cause) => new IOException(!settings ? "On the ground, open Settings and click Save. " + cause :
                cause + " Nothing was saved. Close Settings, open it again and make your entries again.");
            // Two saves in flight would replace the file and its backup, and nobody checked the values of this window.
            if (file == null && before != null && (!settings || _stored.ShowsFile)) { throw Refused(Compare(null)); }
            string again = settings ? "" : "Save in Settings uses the file; make this change again after it. ";
            if (file != null && before == null)
            { throw Refused(again + OtherWindow + "This window started when there was no profile file."); }
            if (file != null && Text(file) != Text(before)) { MergeInto(file, before, cause => Refused(again + cause)); }
            else { file = this; }
            noCopy = KeepOldFile(old);
            SavedBy = file.SavedBy = NomadRelease.Version;
            // Directly before the write, because the work above can wait for the disk.
            if (_stored.Ended) { throw new IOException("NOMAD stopped before the disk could take the change."); }
            NOMADConfig.WriteAtomically(_path, Text(file));
            _stored.Content = Deserialize(Text(this));
            if (settings) { _stored.BackupTime = null; }
            return file;
        }

        // An older version refuses a file of this version, so a rollback needs the file from before the first save. The save goes
        // on without a copy.
        private Exception KeepOldFile(string path)
        {
            string temporary = null;
            try
            {
                if (!File.Exists(path) || IsOfThisVersion(File.ReadAllText(path))) { return null; }
                // With the time, because the operator can go back and update again. Each old file then has its own copy.
                string copy = Path.ChangeExtension(_path, ".before-" + NomadRelease.Version + "-" +
                    DateTime.Now.ToString("yyyyMMdd-HHmmss", CultureInfo.InvariantCulture) + ".json");
                byte[] old = File.ReadAllBytes(path);
                // To the disk before the save replaces the old file: a power loss must not leave an empty copy.
                using (var stream = new FileStream(copy + ".tmp", FileMode.CreateNew, FileAccess.Write, FileShare.None))
                { temporary = copy + ".tmp"; stream.Write(old, 0, old.Length); stream.Flush(true); }
                File.Move(temporary, copy);
                return null;
            }
            catch (Exception error) when (error is IOException || error is UnauthorizedAccessException)
            {
                if (temporary != null) { Guard.Try("Removal of a temporary file", () => File.Delete(temporary), Guard.LogOnly); }
                return NOMADConfig.FileError("The old profile file has no copy, so a rollback of NOMAD needs a new " +
                    "aircraft setup. Your change is not affected. ", error);
            }
        }

        // The version stays the same between two releases, so the text must also be what this build writes.
        private static bool IsOfThisVersion(string text)
        {
            try { var file = Deserialize(text); return file.SavedBy == NomadRelease.Version && Text(file) == text; }
            catch (Exception error) when (IsInvalid(error)) { return false; }
        }

        private static string Text(NOMADProfiles profiles) => JsonConvert.SerializeObject(profiles, Formatting.Indented);
        private AircraftProfile Find(string id) => Aircraft.FirstOrDefault(aircraft =>
            string.Equals(aircraft.Id, id, StringComparison.OrdinalIgnoreCase));

        // Without the selected camera and the arrow keys: they belong to the window and not to the aircraft.
        private static string Settings(NOMADConfig config) => config == null ? "" : Parts(config).ToString();

        private static JObject Parts(NOMADConfig config)
        {
            var settings = JObject.FromObject(config);
            settings.Remove(nameof(NOMADConfig.SelectedVideoInputName));
            settings.Remove(nameof(NOMADConfig.GimbalArrowKeysEnabled));
            return settings;
        }

        // Puts what is different between "before" and this window into "file".
        private void MergeInto(NOMADProfiles file, NOMADProfiles before, Func<string, Exception> refused)
        {
            bool old = before.Aircraft.Any(item => Settings(item.Config) != Settings(file.Find(item.Id)?.Config));
            foreach (string id in before.Aircraft.Concat(Aircraft).Select(item => item.Id)
                .Distinct(StringComparer.OrdinalIgnoreCase).ToList())
            {
                AircraftProfile was = before.Find(id), now = Find(id), other = file.Find(id);
                string wasSettings = Settings(was?.Config), settings = Settings(now?.Config), others = Settings(other?.Config);
                bool changed = settings != wasSettings && settings != others;
                if (changed && wasSettings != others)
                { throw refused(OtherWindow + "Both windows changed \"" + (now ?? was).Name + "\"."); }
                // It can be a copy of an aircraft that the other window corrected.
                if (changed && was == null && old)
                { throw refused(OtherWindow + "\"" + now.Name + "\" can have old values of it."); }
                if (was != null && now != null && other != null) { other.Config = Merged(was.Config, now.Config, other.Config, changed); }
                else if (changed && now != null) { file.Aircraft.Add(now); }
                else if (changed) { file.Aircraft.Remove(other); }
            }
            // The next start uses the selection that was changed last, if the file has it.
            if (SelectedId != before.SelectedId && file.Find(SelectedId) != null || file.Find(file.SelectedId) == null)
            { file.SelectedId = (file.Find(SelectedId) ?? file.Aircraft.FirstOrDefault())?.Id; }
            try { file.Validate(); }
            catch (JsonException error) { throw refused(OtherWindow + error.Message); }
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

        // For Settings: the present file, with the camera and the arrow keys of this window. The other changes in flight stay
        // when no other window changed the aircraft. The aircraft gets nothing before Save.
        internal async Task<SettingsDraft> Draft()
        {
            SettingsDraft draft = null;
            await Files.Run(() => draft = ReadDraft()).ConfigureAwait(false);
            return draft;
        }

        private SettingsDraft ReadDraft()
        {
            NOMADProfiles file;
            try { file = ReadPresent(_path); }
            catch (IOException error)
            {
                return new SettingsDraft { Profiles = Clone(), CanSave = false, Notice =
                    "Export only: Settings shows the values of this window and cannot save them. " + error.Message };
            }
            _stored.ShowsFile = false;
            if (file == null) { return new SettingsDraft { Profiles = Clone(), Notice = Compare(null) }; }
            file._path = _path; file._stored.Content = Deserialize(Text(file)); file._stored.ShowsFile = true;
            var other = file.Find(SelectedId);
            const string Keep = " To keep the values in use, export them first with Profile actions.";
            if (other == null)
            { return new SettingsDraft { Profiles = file, HasAircraft = false, Notice = Compare(file) + " Select an aircraft." + Keep }; }
            file.SelectedId = other.Id;
            bool same = Settings(_stored.Content?.Find(SelectedId)?.Config) == Settings(other.Config);
            other.Config = Merged(other.Config, Selected.Config, other.Config, same);
            string notice = Compare(file);
            if (notice == "") { return new SettingsDraft { Profiles = file }; }
            return new SettingsDraft
            {
                Profiles = file, Notice = notice + " Save takes the values of the file." + Keep,
                Connected = "Save changes the outputs of the connected aircraft \"" + Selected.Name +
                    "\" at once. Check its PWM limits and Safe positions first. ",
            };
        }

        // Each warning comes from this one comparison: what this window uses now for its aircraft, and what "file" has.
        // Empty without a difference.
        private string Compare(NOMADProfiles file)
        {
            if (file == null)
            {
                return _stored.Content == null ? "" : "The profile file is missing. Check each aircraft, for example its PWM " +
                    "limits: NOMAD uses " + (_stored.BackupTime == null ? "the values of this window." :
                    FormattableString.Invariant($"its backup of {_stored.BackupTime:yyyy-MM-dd HH:mm}, without the last save."));
            }
            var other = file.Find(SelectedId);
            if (other == null) { return "The profile file does not have \"" + Selected.Name + "\"."; }
            JObject now = Parts(Selected.Config), then = Parts(other.Config);
            // The payloads first: a notice that pops up has only about 90 characters.
            string parts = string.Join(", ", now.Properties().Where(item => !JToken.DeepEquals(item.Value, then[item.Name]))
                .Select(item => PartName(item.Name)).Distinct().OrderBy(part => part != "payloads"));
            return parts == "" ? "" : "The profile file has other values: " + parts + ".";
        }

        private static string PartName(string property)
        {
            switch (property)
            {
                case nameof(NOMADConfig.ActuatorDefinitions): return "payloads";
                case nameof(NOMADConfig.VideoInputs): return "cameras (also detection model, delay and airframe mask)";
                case nameof(NOMADConfig.Inputs): return "input controls";
                default: return property.StartsWith("Router") ? "links" : property.Contains("Gimbal") ? "gimbal" : "other settings";
            }
        }

        // At the start, at a connect and after Cancel in Settings. False when NOMAD could not read the file. "current" says that
        // the plugin uses these profiles also after the read. The text is from this moment: the file does not have a later
        // change yet, and that is no difference.
        internal async Task<bool> CheckFile(Func<bool> current)
        {
            bool read = false;
            string text = Text(this);
            await Files.Run(() => read = Guard.Try(ProfileFile, () =>
            {
                var file = ReadPresent(_path);
                if (current()) { Copy(text).Tell(file, true); }
            }, (work, error) =>
            { if (current()) { Show("Aircraft settings not checked", error.GetBaseException().Message, false); } })).ConfigureAwait(false);
            return read;
        }

        private void Tell(NOMADProfiles file, bool again)
        {
            string text = Compare(file);
            if (text == "") { Notices?.RemoveFailure(ProfileFile); return; }
            string action = file != null && file.Find(SelectedId) == null ? "select an aircraft." : "click Save.";
            Show("Check the aircraft settings", "\"" + Selected.Name + "\": " + text + " On the ground, open Settings and " + action, again);
        }

        private void Show(string title, string text, bool again)
        {
            var service = Notices;
            if (!again && service?.Notifications.Any(row => row.FailedWork == ProfileFile && row.Message == text) == true) { return; }
            Log.Warn(text);
            service?.ShowFailure(ProfileFile, title, text);
        }
    }

    // What Settings shows. Notice: the warning at its top. Connected: comes before it when the aircraft is connected.
    internal sealed class SettingsDraft
    {
        internal NOMADProfiles Profiles;
        internal string Notice = "", Connected = "";
        internal bool CanSave = true, HasAircraft = true;
    }
}
