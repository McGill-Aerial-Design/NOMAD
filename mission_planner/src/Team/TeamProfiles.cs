// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using System.Text;
using System.Text.RegularExpressions;
using System.Threading;
using System.Threading.Tasks;
using Newtonsoft.Json;
using Newtonsoft.Json.Linq;

namespace NOMAD.MissionPlanner
{
    // One aircraft as the team repository has it.
    internal sealed class TeamProfile
    {
        public string AircraftName { get; set; } = "";
        public string SavedBy { get; set; } = "";
        public string SavedAt { get; set; } = "";
        public string Reason { get; set; } = "";
        // Video inputs whose user name and password were left out.
        public List<string> NeedsSignIn { get; set; } = new List<string>();
        public JObject Profile { get; set; }
        // Problem: why the files of this aircraft cannot be used, else null. A new save replaces them.
        [JsonIgnore] internal string Version, Parameters, Problem;
    }

    // The team repository has a different version than the one that the operator compared.
    internal sealed class TeamVersionException : InvalidOperationException
    {
        internal TeamVersionException() :
            base("The team version changed after you opened it. Read the differences, then save again.") { }
    }

    internal static class TeamProfiles
    {
        internal const string ProfileFile = "nomad-profile.json", ParameterFile = "aircraft.param";

        // A setting that each computer has for itself. The team repository gets Marker, which passes the validation but
        // does not work, so nobody uses the value of a different computer by accident.
        private sealed class OwnSetting
        {
            internal string List, Key, Field, Marker, Note;
            internal string Unset; // What a computer without its own value gets.
            internal Func<JObject, bool> Used = item => true;
            internal bool IsOwn(JObject item) => Used(item) && !Common.Contains((string)item[Field]) &&
                (string)item[Field] != Marker;
        }

        // These are the same on each computer.
        private static readonly string[] Common = { null, "", "0.0.0.0", "127.0.0.1" };
        private static readonly OwnSetting[] OwnSettings =
        {
            new OwnSetting { List = nameof(NOMADConfig.VideoInputs), Key = nameof(VideoInputProfile.Name),
                Field = nameof(VideoInputProfile.DetectorModelProfilePath),
                Marker = @"C:\select-the-model", Unset = "", Note = "Select the detector model of video input" },
            new OwnSetting { List = nameof(NOMADConfig.VideoInputs), Key = nameof(VideoInputProfile.Name),
                Field = nameof(VideoInputProfile.CaptureDevicePath),
                Marker = @"\\?\select-the-camera", Unset = @"\\?\select-the-camera",
                    Note = "Select the camera of video input",
                Used = item => (string)item[nameof(VideoInputProfile.SourceType)] == "Camera" },
            new OwnSetting { List = nameof(NOMADConfig.RouterLinks), Key = nameof(LinkConfig.Id),
                Field = nameof(LinkConfig.Device),
                Marker = "COM?", Unset = "COM?", Note = "Enter the COM port of link",
                Used = item => (string)item[nameof(LinkConfig.Transport)] == "COM" },
            // No computer has an address of 192.0.2.x: it is only for examples (RFC 5737).
            new OwnSetting { List = nameof(NOMADConfig.RouterLinks), Key = nameof(LinkConfig.Id),
                Field = nameof(LinkConfig.BindAddress),
                Marker = "192.0.2.1", Unset = "192.0.2.1", Note = "Enter the local bind address of link",
                Used = item => (string)item[nameof(LinkConfig.Transport)] == "UDP" },
        };

        private static readonly Regex FolderRule =
            new Regex(@"^[\p{L}\p{N}](?:[\p{L}\p{N} ._()+-]{0,78}[\p{L}\p{N})+])?$");
        private static readonly Regex Reserved = new Regex(@"^(con|prn|aux|nul|com\d|lpt\d)(\..*)?$",
            RegexOptions.IgnoreCase);
        // Some cameras take the user name and the password in the path or the query.
        private static readonly Regex SecretText = new Regex(
            "pass|pas=|pwd|psw|pw=|token|secret|auth|apikey|key=|user=|username|usr=|login|[?&;][up]=",
                RegexOptions.IgnoreCase);

        internal static bool IsFolderName(string aircraft) => FolderRule.IsMatch(aircraft ?? "") &&
            !Reserved.IsMatch(aircraft);

        internal static string FolderName(string aircraft)
        {
            if (!IsFolderName(aircraft))
            {
                throw new FormatException(
                    "Use letters, numbers, spaces and . _ - ( ) + in the aircraft name " +
                    "before you save it to the team.");
            }
            return "aircraft/" + aircraft;
        }

        // Leaves out what belongs to one computer or is secret.
        internal static TeamProfile Share(NOMADConfig config)
        {
            FolderName(config.AircraftName);
            var shared = new TeamProfile { AircraftName = config.AircraftName, Profile = JObject.FromObject(config) };
            foreach (var input in Items(shared.Profile, nameof(NOMADConfig.VideoInputs)))
            {
                string name = (string)input[nameof(VideoInputProfile.Name)],
                    url = (string)input[nameof(VideoInputProfile.Url)];
                string open = WithoutSignIn(url);
                if (open != url) { shared.NeedsSignIn.Add(name); }
                if (SecretText.IsMatch(open))
                { throw new FormatException("The address of video input \"" + name +
                    "\" can contain a password. Put it before the host, as in rtsp://user:password@host."); }
                input[nameof(VideoInputProfile.Url)] = open;
            }
            foreach (var setting in OwnSettings)
            {
                foreach (var item in Items(shared.Profile, setting.List))
                {
                    if (setting.IsOwn(item)) { item[setting.Field] = setting.Marker; }
                    // A camera or a port can stay in the profile after a change to a different type.
                    else if (!setting.Used(item))
                    { item[setting.Field] = setting.Field == nameof(LinkConfig.BindAddress) ? "0.0.0.0" : ""; }
                }
            }
            return shared;
        }

        // Puts back this computer's own values. `notes` tells the operator what is still missing.
        internal static NOMADConfig ForThisComputer(TeamProfile shared, NOMADConfig local, List<string> notes)
        {
            var profile = (JObject)shared.Profile.DeepClone();
            var own = local == null ? null : JObject.FromObject(local);
            foreach (var input in Items(profile, nameof(NOMADConfig.VideoInputs)))
            {
                string name = (string)input[nameof(VideoInputProfile.Name)];
                var mine = Same(own, nameof(NOMADConfig.VideoInputs), nameof(VideoInputProfile.Name), input);
                string url = (string)input[nameof(VideoInputProfile.Url)],
                    myUrl = (string)mine?[nameof(VideoInputProfile.Url)];
                bool sameAddress = myUrl != null && myUrl != url && WithoutSignIn(myUrl) == url;
                if (sameAddress) { input[nameof(VideoInputProfile.Url)] = myUrl; }
                else if (shared.NeedsSignIn.Contains(name))
                { notes.Add("Enter the user name and password of video input \"" + name + "\"."); }
            }
            foreach (var setting in OwnSettings)
            {
                foreach (var item in Items(profile, setting.List).Where(setting.Used))
                {
                    var mine = Same(own, setting.List, setting.Key, item);
                    if (mine != null && setting.IsOwn(mine)) { item[setting.Field] = mine[setting.Field]; continue; }
                    if ((string)item[setting.Field] != setting.Marker) { continue; }
                    item[setting.Field] = setting.Unset;
                    notes.Add(setting.Note + " \"" + (string)item["Name"] + "\".");
                }
            }
            // The team shares its joystick names, because a team usually has the same type at each ground station.
            var joysticks = own == null ? new HashSet<string>() : Joysticks(own);
            notes.AddRange(Joysticks(profile).Where(name => !joysticks.Contains(name))
                .Select(name => "Connect the joystick \"" + name + "\", or select yours for its controls."));
            var config = NOMADConfig.Deserialize(profile.ToString());
            if (config.AircraftName != shared.AircraftName)
            { throw new InvalidDataException("The team profile has two different aircraft names."); }
            return config;
        }

        private static IEnumerable<JObject> Items(JObject profile, string list) =>
            (profile[list] as JArray ?? new JArray()).OfType<JObject>();

        private static JObject Same(JObject profile, string list, string key, JObject item) => profile == null ? null :
            Items(profile, list).FirstOrDefault(other =>
                string.Equals((string)other[key], (string)item[key], StringComparison.OrdinalIgnoreCase));

        private static HashSet<string> Joysticks(JObject profile) =>
            new HashSet<string>(Items(profile, nameof(NOMADConfig.Inputs))
            .Where(input => (bool?)input[nameof(InputBinding.Enabled)] == true)
            .Select(input => (string)input[nameof(InputBinding.Device)]),
            StringComparer.OrdinalIgnoreCase);

        // An @ at the start, as in udp://@:5600, is not a sign-in. Everything else up to the last @ of the host part is
        // the sign-in, also when a password contains : or @.
        internal static string WithoutSignIn(string url)
        {
            int start = (url ?? "").IndexOf("://", StringComparison.Ordinal);
            if (start < 0) { return url ?? ""; }
            start += 3;
            int end = url.IndexOfAny(new[] { '/', '?', '#' }, start);
            int at = url.LastIndexOf('@', (end < 0 ? url.Length : end) - 1);
            return at <= start ? url : url.Substring(0, start) + url.Substring(at + 1);
        }

        // One line for each value that is not the same.
        internal static List<string> Differences(JToken before, JToken after)
        {
            var lines = new List<string>();
            var old = Values(before); var now = Values(after);
            foreach (string path in old.Keys.Union(now.Keys).OrderBy(path => path, StringComparer.Ordinal))
            {
                old.TryGetValue(path, out string from); now.TryGetValue(path, out string to);
                if (from != to)
                { lines.Add(path + ": " + Short(from ?? "not there") + " → " + Short(to ?? "removed")); }
            }
            return lines;
        }

        private static Dictionary<string, string> Values(JToken token) =>
            token == null ? new Dictionary<string, string>() :
            (token as JContainer)?.DescendantsAndSelf().Where(item => item is JValue || !item.HasValues &&
                item is JContainer && !(item is JProperty))
                .ToDictionary(item => item.Path, item => item.ToString(Formatting.None));
        private static string Short(string text) => text.Length > 80 ? text.Substring(0, 77) + "..." : text;

        internal static Task<List<TeamProfile>> ListAsync(TeamRepository repository, CancellationToken token) =>
            repository.ReadAsync(folder =>
            {
                string root = Path.Combine(folder, "aircraft");
                return !Directory.Exists(root) ? new List<TeamProfile>() : Directory.GetDirectories(root)
                    .Select(directory => Read(directory)).Where(profile => profile != null)
                    .OrderBy(profile => profile.AircraftName, StringComparer.CurrentCultureIgnoreCase).ToList();
            }, token);

        // Null if the aircraft is not in the repository.
        private static TeamProfile Read(string directory)
        {
            string path = Path.Combine(directory, ProfileFile);
            if (!File.Exists(path)) { return null; }
            string text = File.ReadAllText(path), name = Path.GetFileName(directory), problem = null;
            TeamProfile profile = null;
            try
            {
                profile = JsonConvert.DeserializeObject<TeamProfile>(text,
                    new JsonSerializerSettings { DateParseHandling = DateParseHandling.None });
                if (profile?.Profile == null || profile.NeedsSignIn == null ||
                    !string.Equals(profile.AircraftName, name, StringComparison.OrdinalIgnoreCase))
                { problem = "The file is not complete, or it is for a different aircraft."; }
            }
            catch (JsonException error) { problem = error.Message; }
            // One damaged file must not stop the work with the other aircraft.
            if (problem != null)
            {
                profile = new TeamProfile
                { AircraftName = name, Problem = "The team profile of \"" + name + "\" cannot be read. " + problem };
            }
            string parameters = Path.Combine(directory, ParameterFile);
            profile.Parameters = File.Exists(parameters) ? File.ReadAllText(parameters) : null;
            using (var hash = SHA256.Create())
            {
                profile.Version = Convert.ToBase64String(
                    hash.ComputeHash(Encoding.UTF8.GetBytes(text + "\0" + profile.Parameters)));
            }
            return profile;
        }

        // `seen` is the version that the operator compared with, or null for a new aircraft. A
        // different version in the repository stops the save. Null `parameters` keeps the
        // parameter file of the team. Returns what the team has now.
        internal static async Task<TeamProfile> SaveAsync(TeamRepository repository, NOMADConfig config, string seen,
            string reason,
            string parameters, CancellationToken token)
        {
            if (string.IsNullOrWhiteSpace(reason))
            { throw new FormatException("Enter a short reason for this change."); }
            var shared = Share(config);
            shared.Reason = reason.Trim();
            shared.SavedBy = await repository.UserNameAsync(token).ConfigureAwait(false);
            shared.SavedAt = DateTime.UtcNow.ToString("yyyy-MM-dd HH:mm 'UTC'", CultureInfo.InvariantCulture);
            TeamProfile stored = null;
            bool changed = false;
            bool sent = await repository.PublishAsync(config.AircraftName + ": " + shared.Reason, root =>
            {
                // "Quad" and "quad" are the same folder on Windows, but Git needs the name that it already has.
                string all = Path.Combine(root, "aircraft");
                string folder = FolderName(
                    (Directory.Exists(all) ? Directory.GetDirectories(all).Select(Path.GetFileName) : new string[0])
                    .FirstOrDefault(name =>
                        string.Equals(name, config.AircraftName, StringComparison.OrdinalIgnoreCase))
                    ?? config.AircraftName);
                string directory = Path.Combine(root, folder.Replace('/', Path.DirectorySeparatorChar));
                var current = Directory.Exists(directory) ? Read(directory) : null;
                if (current?.Version != seen) { throw new TeamVersionException(); }
                Directory.CreateDirectory(directory);
                var written = new List<string>();
                bool newParameters = parameters != null && parameters != current?.Parameters;
                // The profile file also has the name, the date and the reason of the newest change.
                if (current == null || newParameters || !JToken.DeepEquals(current.Profile, shared.Profile) ||
                    !current.NeedsSignIn.SequenceEqual(shared.NeedsSignIn))
                {
                    File.WriteAllText(Path.Combine(directory, ProfileFile),
                        JsonConvert.SerializeObject(shared, Formatting.Indented));
                    written.Add(folder + "/" + ProfileFile);
                }
                if (newParameters)
                {
                    File.WriteAllText(Path.Combine(directory, ParameterFile), parameters);
                    written.Add(folder + "/" + ParameterFile);
                }
                stored = Read(directory);
                changed = written.Count > 0;
                return written;
            }, token).ConfigureAwait(false);
            if (changed && !sent) { throw new IOException("Git did not see the change, so the team did not get it."); }
            return stored;
        }
    }
}
