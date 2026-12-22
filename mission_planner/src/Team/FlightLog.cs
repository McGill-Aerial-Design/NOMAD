// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using Newtonsoft.Json;

namespace NOMAD.MissionPlanner
{
    // What the team gets about one flight, as flight.json.
    internal sealed class FlightRecord
    {
        public string Id { get; set; } = "";
        // From the active NOMAD profile. If the operator forgot to change the profile, SystemId
        // shows the real aircraft.
        public string AircraftName { get; set; } = "";
        public int SystemId { get; set; }
        public string NomadVersion { get; set; } = "";
        public string Firmware { get; set; } = "";
        public DateTimeOffset Start { get; set; }
        public DateTimeOffset End { get; set; }
        public int ArmedSeconds { get; set; }
        public double MaxAltitudeM { get; set; }
        public double BatteryStartV { get; set; }
        public double BatteryEndV { get; set; }
        public string EndReason { get; set; } = "";
        public List<string> Modes { get; set; } = new List<string>();
        // Empty if everything is there.
        public List<string> Missing { get; set; } = new List<string>();
    }

    internal enum FlightState { Recording, Waiting, Sent, Discarded }

    // One flight on this computer: the record, and what is still to do.
    internal sealed class FlightItem
    {
        public FlightRecord Record { get; set; } = new FlightRecord();
        public FlightState State { get; set; }
        public string Message { get; set; } = "";
        public DateTimeOffset LastFailure { get; set; }
        // When NOMAD closed the record. On a lost radio link this is later than the end of the record.
        public DateTimeOffset Closed { get; set; }
        public string TelemetryLog { get; set; } = "";
        // MAVLink system and component.
        public int Vehicle { get; set; }
        [JsonIgnore] internal string Folder;
    }

    internal static class FlightLog
    {
        internal const string ItemFile = "item.json", ProfileFile = "nomad-profile.json",
            TelemetryFile = "telemetry.tlog.zip",
            LockFile = "recording.lock";
        // GitHub refuses a file of 100 MB.
        internal const long MaxFileBytes = 95L * 1024 * 1024;
        private static readonly TimeSpan BeforeStart = TimeSpan.FromSeconds(30);
        private const int OwnPauseMs = 200, DeniedTries = 25;

        // By folder, why NOMAD cannot open a lock file. A lock that another window holds in the usual way is not here.
        internal static readonly ConcurrentDictionary<string, string> DeniedLocks =
            new ConcurrentDictionary<string, string>();
        // Longer than the time between two saves of a recorder.
        private static readonly TimeSpan RecorderPause = TimeSpan.FromMinutes(2);
        // By folder, a state that NOMAD cannot save: the old state that is in the file, the real one, and the cause.
        private static readonly ConcurrentDictionary<string, (FlightState Saved, FlightState Real, string Text)>
            _problems = new ConcurrentDictionary<string, (FlightState, FlightState, string)>();

        internal static string Root => Path.Combine(NOMADStorage.PluginsDirectory, "NOMAD", "flights");

        // One user of the flight files at a time, also if two Mission Planner windows are open: a send, or a log that
        // the operator adds. A send can take minutes.
        internal static async Task<FileStream> OwnAsync(CancellationToken token)
        {
            Directory.CreateDirectory(Root);
            int denied = 0;
            while (true)
            {
                try
                {
                    return new FileStream(Path.Combine(Root, "send.lock"), FileMode.OpenOrCreate, FileAccess.ReadWrite,
                        FileShare.None, 1, FileOptions.DeleteOnClose);
                }
                // Windows denies the access for a moment while it deletes the file. A longer denial does not end.
                catch (Exception error) when (IsInUse(error) ||
                    error is UnauthorizedAccessException && denied < DeniedTries)
                {
                    denied = error is UnauthorizedAccessException ? denied + 1 : 0;
                    await Task.Delay(OwnPauseMs, token).ConfigureAwait(false);
                }
            }
        }

        // A different program or window has the file open.
        internal static bool IsInUse(Exception error)
        {
            const int SharingViolation = 32;
            return error.GetBaseException() is IOException cause && (cause.HResult & 0xFFFF) == SharingViolation;
        }

        // unreadable: gets a text for each flight that is on this computer but not in the result.
        internal static List<FlightItem> List(ICollection<string> unreadable = null)
        {
            var items = new List<FlightItem>();
            if (!Directory.Exists(Root)) { return items; }
            foreach (string folder in Directory.GetDirectories(Root))
            {
                string name = Path.GetFileName(folder);
                try
                {
                    var item = LoadOrDamaged(folder);
                    if (item.State != FlightState.Discarded) { items.Add(item); }
                }
                // A start that failed, or a short arm that NOMAD deletes now.
                catch (Exception error) when (error is FileNotFoundException || error is DirectoryNotFoundException)
                { Log.Warn("The folder " + name + " has no flight record."); }
                catch (Exception error) when (error is IOException || error is UnauthorizedAccessException)
                {
                    Log.Error("Flight record " + name + " cannot be read", error);
                    unreadable?.Add(name + ": " + ErrorText.WithoutFolders(error.Message));
                }
            }
            return items.OrderByDescending(item => item.Record.Start).ToList();
        }

        internal static FlightItem Load(string folder)
        {
            var item = JsonConvert.DeserializeObject<FlightItem>(Read(Path.Combine(folder, ItemFile)));
            if (item?.Record == null) { throw new JsonException("The file is empty."); }
            item.Folder = folder;
            return item;
        }

        internal static FlightItem LoadOrDamaged(string folder)
        {
            try { return Load(folder); }
            catch (JsonException error)
            {
                Log.Error("Flight record " + Path.GetFileName(folder) + " is damaged", error);
                return Damaged(folder);
            }
        }

        // For example after a power loss. The telemetry log of the flight can still be good.
        private static FlightItem Damaged(string folder)
        {
            string name = Path.GetFileName(folder);
            var item = new FlightItem { Folder = folder, State = FlightState.Waiting };
            item.Record.Id = name.Substring(name.LastIndexOf('-') + 1);
            item.Closed = item.Record.Start = item.Record.End =
                DateTimeOffset.TryParseExact(name.Substring(0, Math.Min(15, name.Length)), "yyyyMMdd-HHmmss",
                    CultureInfo.InvariantCulture, DateTimeStyles.AssumeLocal, out var start)
                    ? start : Directory.GetCreationTime(folder);
            item.Record.Missing.Add("flight record: the file was damaged");
            return item;
        }

        // A reader must not stop the recorder that replaces this file.
        private static string Read(string path)
        {
            for (int attempt = 1; ; attempt++)
            {
                try
                {
                    using (var file = new FileStream(path, FileMode.Open, FileAccess.Read,
                        FileShare.ReadWrite | FileShare.Delete))
                    using (var reader = new StreamReader(file)) { return reader.ReadToEnd(); }
                }
                // While the recorder replaces the file, it is not there for a moment.
                catch (IOException) when (attempt < 5) { Thread.Sleep(20); }
            }
        }

        // A Mission Planner window on this computer records now.
        internal static bool IsRecording() =>
            LockedFolders().Any(folder => !DeniedLocks.ContainsKey(folder) || IsNew(folder));

        // A window with other rights, for example of an administrator, can hold a lock that this window cannot open.
        private static bool IsNew(string folder) => new[] { LockFile, ItemFile }.Any(name =>
            (DateTime.UtcNow - File.GetLastWriteTimeUtc(Path.Combine(folder, name))).Duration() < RecorderPause);

        internal static IEnumerable<string> LockedFolders() => !Directory.Exists(Root) ? Enumerable.Empty<string>()
            : Directory.GetDirectories(Root).Where(folder => File.Exists(Path.Combine(folder, LockFile)));

        // The recorder does not delete, because another program can use the folder for a moment.
        internal static void DeleteDiscarded()
        {
            if (!Directory.Exists(Root)) { return; }
            foreach (string folder in Directory.GetDirectories(Root))
            {
                try
                {
                    string path = Path.Combine(folder, ItemFile);
                    if (File.Exists(path) &&
                        JsonConvert.DeserializeObject<FlightItem>(Read(path))?.State == FlightState.Discarded)
                    { Directory.Delete(folder, true); }
                }
                catch (Exception error) when (error is IOException || error is UnauthorizedAccessException ||
                    error is JsonException)
                { Log.Warn("A short arm record was not deleted: " + error.Message); }
            }
        }

        internal static void Save(FlightItem item)
        {
            try
            {
                NOMADConfig.WriteAtomically(Path.Combine(item.Folder, ItemFile),
                    JsonConvert.SerializeObject(item, Formatting.Indented), keepBackup: false);
                _problems.TryRemove(item.Folder, out _);
            }
            catch (IOException error)
            {
                throw new IOException("NOMAD cannot write the flight record. " + error.GetBaseException().Message,
                    error);
            }
        }

        // item: with the old state that its file still has.
        internal static void SetProblem(FlightItem item, FlightState real, string text) =>
            _problems[item.Folder] = (item.State, real, text);

        // Null, or why the state in the file is not the real one. A different window can have saved the file since then.
        internal static string Problem(FlightItem item)
        {
            if (_problems.TryGetValue(item.Folder, out var problem) && problem.Saved == item.State)
            { return problem.Text; }
            return item.State == FlightState.Recording && DeniedLocks.TryGetValue(item.Folder, out string cause)
                ? "NOMAD cannot open the lock file. A Mission Planner window with other rights possibly records. " + cause
                : null;
        }

        // The team has this flight, but its file still says that it waits.
        internal static bool IsSent(FlightItem item) => _problems.TryGetValue(item.Folder, out var problem) &&
            problem.Saved == item.State && problem.Real == FlightState.Sent;

        internal static string TeamFolder(FlightRecord record)
        {
            // The record has the full name, so a name that is not good for a folder must not stop the log.
            string name = TeamProfiles.IsFolderName(record.AircraftName) ? record.AircraftName : "aircraft";
            return "flights/" + record.Start.ToString("yyyy'/'yyyy-MM-dd'/'HHmm", CultureInfo.InvariantCulture) + "-" +
                name + "-" + record.Id;
        }

        // Cuts this flight out of the telemetry log of the connection. Runs again after a failure.
        internal static void PrepareTelemetry(FlightItem item, CancellationToken token)
        {
            string target = Path.Combine(item.Folder, TelemetryFile);
            if (File.Exists(target)) { return; }
            string partial = target + ".tmp";
            string problem = null, log = FindLog(item.TelemetryLog);
            // Mission Planner moves its logs after a disconnect. If the log is not there, try one more time later.
            if (log == null && item.TelemetryLog != "" && item.Message == "")
            { throw new FileNotFoundException("The telemetry log is not there yet."); }
            if (log == null) { problem = "telemetry log: the file is not on this computer"; }
            else
            {
                int packets;
                using (var source = OpenLog(log))
                using (var archive = new ZipArchive(File.Create(partial), ZipArchiveMode.Create))
                using (var entry = archive.CreateEntry("telemetry.tlog", CompressionLevel.Optimal).Open())
                {
                    packets = CopyTelemetry(source, entry, (item.Record.Start - BeforeStart).UtcDateTime,
                        item.Record.End.UtcDateTime, token, out problem);
                }
                if (packets == 0)
                { problem = problem ?? "telemetry log: no data from this flight"; File.Delete(partial); }
                else if (new FileInfo(partial).Length > MaxFileBytes)
                { problem = "telemetry log: larger than 95 MB after compression"; File.Delete(partial); }
                else
                {
                    File.Move(partial, target);
                    item.Record.Missing.RemoveAll(line => line.StartsWith("telemetry log: ") && line != problem);
                }
            }
            if (problem != null && !item.Record.Missing.Contains(problem))
            { item.Record.Missing.Add(problem); Save(item); }
        }

        private static FileStream OpenLog(string path)
        {
            try { return new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.ReadWrite | FileShare.Delete); }
            catch (IOException error) when (IsInUse(error))
            { throw new IOException("A Mission Planner window still writes the telemetry log. NOMAD tries again later.",
                error); }
        }

        // After a disconnect, Mission Planner moves a log to a folder for its aircraft, below the
        // log folder. The name stays.
        private static string FindLog(string path)
        {
            if (path == "") { return null; }
            if (File.Exists(path)) { return path; }
            string folder = Path.GetDirectoryName(path);
            return Directory.Exists(folder)
                ? Directory.GetFiles(folder, Path.GetFileName(path), SearchOption.AllDirectories).FirstOrDefault()
                : null;
        }

        // A Mission Planner log is a series of: 8 byte time (microseconds, high byte first), then one MAVLink packet.
        internal static int CopyTelemetry(Stream source, Stream target, DateTime fromUtc, DateTime toUtc,
            CancellationToken token, out string problem)
        {
            var epoch = new DateTime(1970, 1, 1, 0, 0, 0, DateTimeKind.Utc);
            ulong from = (ulong)((fromUtc - epoch).TotalMilliseconds * 1000),
                to = (ulong)((toUtc - epoch).TotalMilliseconds * 1000);
            var buffer = new byte[8 + 280 + 13];
            int copied = 0;
            problem = null;
            using (var input = new BufferedStream(source, 1 << 16))
            {
                while (Fill(input, buffer, 0, 10))
                {
                    token.ThrowIfCancellationRequested();
                    int length = buffer[8] == 0xFE ? 8 + buffer[9] : buffer[8] == 0xFD ? 12 + buffer[9] : 0;
                    if (length == 0) { problem = "telemetry log: damaged after " + copied + " packets"; break; }
                    if (!Fill(input, buffer, 10, length - 2)) { break; } // Mission Planner did not finish this packet.
                    int message = buffer[8] == 0xFE ? buffer[8 + 5] :
                        buffer[8 + 7] | buffer[8 + 8] << 8 | buffer[8 + 9] << 16;
                    if (buffer[8] == 0xFD && (buffer[8 + 2] & 1) != 0)
                    {
                        if (!Fill(input, buffer, 8 + length, 13)) { break; }
                        length += 13;
                    }
                    ulong time = 0;
                    for (int index = 0; index < 8; index++) { time = time << 8 | buffer[index]; }
                    if (time < from || time > to || HoldsSecret(message, buffer)) { continue; }
                    target.Write(buffer, 0, 8 + length);
                    copied++;
                }
            }
            return copied;
        }

        // Mission Planner logs what it sends and what it gets. These messages can hold a key or a password.
        private static bool HoldsSecret(int message, byte[] entry)
        {
            switch (message)
            {
                case 5: // CHANGE_OPERATOR_CONTROL
                case 7: // AUTH_KEY
                case 256: // SETUP_SIGNING
                case 269: // VIDEO_STREAM_INFORMATION: the address can have a user name and a password.
                case 299: // WIFI_CONFIG_AP
                case 322: case 323: case 324: // PARAM_EXT: camera settings
                case 336: // CELLULAR_CONFIG: the PIN of a SIM card
                    return true;
                // PARAM_VALUE of a Wi-Fi radio
                case 22: return NameAt(entry, 8).StartsWith("WIFI_", StringComparison.OrdinalIgnoreCase);
                case 23: return NameAt(entry, 6).StartsWith("WIFI_", StringComparison.OrdinalIgnoreCase); // PARAM_SET
                default: return false;
            }
        }

        private static string NameAt(byte[] entry, int offset) =>
            System.Text.Encoding.ASCII.GetString(entry, 8 + (entry[8] == 0xFE ? 6 : 10) + offset, 16);

        private static bool Fill(Stream input, byte[] buffer, int offset, int count)
        {
            while (count > 0)
            {
                int read = input.Read(buffer, offset, count);
                if (read == 0) { return false; }
                offset += read; count -= read;
            }
            return true;
        }

        internal static void AddAircraftLog(FlightItem item, string path)
        {
            string name = Path.GetFileName(path), target = Path.Combine(item.Folder, "aircraft-log-" + name + ".zip");
            using (var archive = new ZipArchive(File.Create(target + ".tmp"), ZipArchiveMode.Create))
            { archive.CreateEntryFromFile(path, name, CompressionLevel.Optimal); }
            if (new FileInfo(target + ".tmp").Length > MaxFileBytes)
            {
                File.Delete(target + ".tmp");
                throw new IOException("This log is larger than 95 MB after compression. GitHub does not accept it.");
            }
            File.Delete(target); File.Move(target + ".tmp", target);
            item.State = FlightState.Waiting; item.Message = "";
            Save(item);
        }

        // Writes the flight into the repository copy and returns the paths.
        internal static IReadOnlyList<string> CopyTo(FlightItem item, string root)
        {
            string folder = TeamFolder(item.Record),
                directory = Path.Combine(root, folder.Replace('/', Path.DirectorySeparatorChar));
            Directory.CreateDirectory(directory);
            File.WriteAllText(Path.Combine(directory, "flight.json"),
                JsonConvert.SerializeObject(item.Record, Formatting.Indented));
            var paths = new List<string> { folder + "/flight.json" };
            foreach (string file in Directory.GetFiles(item.Folder, "*.zip")
                .Concat(Directory.GetFiles(item.Folder, ProfileFile)))
            {
                File.Copy(file, Path.Combine(directory, Path.GetFileName(file)), true);
                paths.Add(folder + "/" + Path.GetFileName(file));
            }
            return paths;
        }
    }
}
