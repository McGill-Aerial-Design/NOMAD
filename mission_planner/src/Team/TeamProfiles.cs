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
        // Video inputs with a detector model that is a file of one computer.
        public List<string> NeedsModel { get; set; } = new List<string>();
        public JObject Profile { get; set; }
        [JsonIgnore] internal string Version, Parameters;
    }

    internal static class TeamProfiles
    {
        internal const string ProfileFile = "nomad-profile.json", ParameterFile = "aircraft.param";
        // In the team repository, these stand for a value that each computer has for itself. They pass the validation.
        private const string AnyPort = "COM?", AnyCamera = @"\\?\select-the-camera";
        private static readonly Regex FolderRule = new Regex(@"^[\p{L}\p{N}](?:[\p{L}\p{N} ._()+-]{0,78}[\p{L}\p{N})+])?$");
        private static readonly Regex Reserved = new Regex(@"^(con|prn|aux|nul|com\d|lpt\d)(\..*)?$", RegexOptions.IgnoreCase);
        // Some cameras take the password in the path or the query.
        private static readonly Regex SecretText = new Regex("pass|pwd|token|secret|auth|apikey", RegexOptions.IgnoreCase);

        internal static bool IsFolderName(string aircraft) => FolderRule.IsMatch(aircraft ?? "") && !Reserved.IsMatch(aircraft);

        internal static string FolderName(string aircraft)
        {
            if (!IsFolderName(aircraft))
            { throw new FormatException("Use letters, numbers, spaces and . _ - ( ) + in the aircraft name before you save it to the team."); }
            return "aircraft/" + aircraft;
        }

        // Leaves out what belongs to one computer or is secret.
        internal static TeamProfile Share(NOMADConfig config)
        {
            FolderName(config.AircraftName);
            var shared = new TeamProfile { AircraftName = config.AircraftName, Profile = JObject.FromObject(config) };
            foreach (var input in Inputs(shared.Profile))
            {
                string name = (string)input[nameof(VideoInputProfile.Name)], url = (string)input[nameof(VideoInputProfile.Url)];
                string open = WithoutSignIn(url);
                if (open != url) { shared.NeedsSignIn.Add(name); }
                if (SecretText.IsMatch(open))
                { throw new FormatException("The address of video input \"" + name + "\" can contain a password. Put it before the host, as in rtsp://user:password@host."); }
                input[nameof(VideoInputProfile.Url)] = open;
                if (!string.IsNullOrEmpty((string)input[nameof(VideoInputProfile.DetectorModelProfilePath)])) { shared.NeedsModel.Add(name); }
                input[nameof(VideoInputProfile.DetectorModelProfilePath)] = "";
                if (IsCamera(input)) { input[nameof(VideoInputProfile.CaptureDevicePath)] = AnyCamera; }
            }
            foreach (var link in SerialLinks(shared.Profile)) { link[nameof(LinkConfig.Device)] = AnyPort; }
            return shared;
        }

        // Puts back this computer's own values. `notes` tells the operator what is still missing.
        internal static NOMADConfig ForThisComputer(TeamProfile shared, NOMADConfig local, List<string> notes)
        {
            var profile = (JObject)shared.Profile.DeepClone();
            var own = local == null ? null : JObject.FromObject(local);
            foreach (var input in Inputs(profile))
            {
                string name = (string)input[nameof(VideoInputProfile.Name)];
                var mine = own == null ? null : Inputs(own).FirstOrDefault(item =>
                    string.Equals((string)item[nameof(VideoInputProfile.Name)], name, StringComparison.OrdinalIgnoreCase));
                string url = (string)input[nameof(VideoInputProfile.Url)], myUrl = (string)mine?[nameof(VideoInputProfile.Url)];
                bool sameAddress = myUrl != null && myUrl != url && WithoutSignIn(myUrl) == url;
                if (sameAddress) { input[nameof(VideoInputProfile.Url)] = myUrl; }
                else if (shared.NeedsSignIn.Contains(name)) { notes.Add("Enter the user name and password of video input \"" + name + "\"."); }
                string model = (string)mine?[nameof(VideoInputProfile.DetectorModelProfilePath)] ?? "";
                input[nameof(VideoInputProfile.DetectorModelProfilePath)] = model;
                if (model == "" && shared.NeedsModel.Contains(name)) { notes.Add("Select the detector model of video input \"" + name + "\"."); }
                if (!IsCamera(input)) { continue; }
                if (mine != null && IsCamera(mine))
                { input[nameof(VideoInputProfile.CaptureDevicePath)] = mine[nameof(VideoInputProfile.CaptureDevicePath)]; }
                else { notes.Add("Select the camera of video input \"" + name + "\"."); }
            }
            foreach (var link in SerialLinks(profile))
            {
                var mine = own == null ? null : SerialLinks(own).FirstOrDefault(item =>
                    (string)item[nameof(LinkConfig.Id)] == (string)link[nameof(LinkConfig.Id)]);
                if (mine != null) { link[nameof(LinkConfig.Device)] = mine[nameof(LinkConfig.Device)]; }
                else { notes.Add("Enter the COM port of link \"" + (string)link[nameof(LinkConfig.Name)] + "\"."); }
            }
            var config = NOMADConfig.Deserialize(profile.ToString());
            if (config.AircraftName != shared.AircraftName) { throw new InvalidDataException("The team profile has two different aircraft names."); }
            return config;
        }

        private static IEnumerable<JObject> Inputs(JObject profile) =>
            (profile[nameof(NOMADConfig.VideoInputs)] as JArray ?? new JArray()).OfType<JObject>();
        private static bool IsCamera(JObject input) => (string)input[nameof(VideoInputProfile.SourceType)] == "Camera";
        private static IEnumerable<JObject> SerialLinks(JObject profile) =>
            (profile[nameof(NOMADConfig.RouterLinks)] as JArray ?? new JArray()).OfType<JObject>()
                .Where(link => (string)link[nameof(LinkConfig.Transport)] == "COM");

        // An @ at the start, as in udp://@:5600, is not a sign-in. Everything else up to the last @ of the host part is the sign-in, also when a password contains : or @.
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
                if (from != to) { lines.Add(path + ": " + Short(from ?? "not there") + " → " + Short(to ?? "removed")); }
            }
            return lines;
        }

        private static Dictionary<string, string> Values(JToken token) => token == null ? new Dictionary<string, string>() :
            (token as JContainer)?.DescendantsAndSelf().Where(item => item is JValue || !item.HasValues && item is JContainer && !(item is JProperty))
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
            string text = File.ReadAllText(path);
            var profile = JsonConvert.DeserializeObject<TeamProfile>(text, new JsonSerializerSettings { DateParseHandling = DateParseHandling.None });
            if (profile?.Profile == null || profile.NeedsSignIn == null || profile.NeedsModel == null || !string.Equals(profile.AircraftName, Path.GetFileName(directory), StringComparison.OrdinalIgnoreCase))
            { throw new InvalidDataException("The team profile in \"" + Path.GetFileName(directory) + "\" is not complete."); }
            string parameters = Path.Combine(directory, ParameterFile);
            profile.Parameters = File.Exists(parameters) ? File.ReadAllText(parameters) : null;
            using (var hash = SHA256.Create())
            { profile.Version = Convert.ToBase64String(hash.ComputeHash(Encoding.UTF8.GetBytes(text + "\0" + profile.Parameters))); }
            return profile;
        }

        // `seen` is the version that the operator compared with, or null for a new aircraft. A different version in the
        // repository stops the save. Null `parameters` keeps the parameter file of the team. Returns the version that the team has now.
        internal static async Task<string> SaveAsync(TeamRepository repository, NOMADConfig config, string seen, string reason,
            string parameters, CancellationToken token)
        {
            if (string.IsNullOrWhiteSpace(reason)) { throw new FormatException("Enter a short reason for this change."); }
            var shared = Share(config);
            shared.Reason = reason.Trim();
            shared.SavedBy = await repository.UserNameAsync(token).ConfigureAwait(false);
            shared.SavedAt = DateTime.UtcNow.ToString("yyyy-MM-dd HH:mm 'UTC'", CultureInfo.InvariantCulture);
            string folder = FolderName(config.AircraftName);
            string version = null;
            await repository.PublishAsync(config.AircraftName + ": " + shared.Reason, root =>
            {
                string directory = Path.Combine(root, folder.Replace('/', Path.DirectorySeparatorChar));
                var current = Directory.Exists(directory) ? Read(directory) : null;
                if (current?.Version != seen) { throw new InvalidOperationException("Another person saved this aircraft. Compare again before you save."); }
                Directory.CreateDirectory(directory);
                var written = new List<string>();
                bool newParameters = parameters != null && parameters != current?.Parameters;
                // The profile file also has the name, the date and the reason of the newest change.
                if (current == null || newParameters || !JToken.DeepEquals(current.Profile, shared.Profile) ||
                    !current.NeedsSignIn.SequenceEqual(shared.NeedsSignIn) || !current.NeedsModel.SequenceEqual(shared.NeedsModel))
                {
                    File.WriteAllText(Path.Combine(directory, ProfileFile), JsonConvert.SerializeObject(shared, Formatting.Indented));
                    written.Add(folder + "/" + ProfileFile);
                }
                if (newParameters)
                {
                    File.WriteAllText(Path.Combine(directory, ParameterFile), parameters);
                    written.Add(folder + "/" + ParameterFile);
                }
                version = Read(directory).Version;
                return written;
            }, token).ConfigureAwait(false);
            return version;
        }
    }
}
