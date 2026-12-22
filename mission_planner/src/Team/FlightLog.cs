// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Threading;
using Newtonsoft.Json;

namespace NOMAD.MissionPlanner
{
    // What the team gets about one flight, as flight.json.
    internal sealed class FlightRecord
    {
        public string Id { get; set; } = "";
        public string AircraftName { get; set; } = "";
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
        public string TelemetryLog { get; set; } = "";
        // MAVLink system and component.
        public int Vehicle { get; set; }
        // False until NOMAD sees this aircraft disarmed. Until then it can still fly, also after a restart.
        public bool Landed { get; set; }
        [JsonIgnore] internal string Folder;
    }

    internal static class FlightLog
    {
        internal const string ItemFile = "item.json", ProfileFile = "nomad-profile.json", TelemetryFile = "telemetry.tlog.zip",
            LockFile = "recording.lock";
        // GitHub refuses a file of 100 MB.
        internal const long MaxFileBytes = 95L * 1024 * 1024;
        private static readonly TimeSpan BeforeStart = TimeSpan.FromSeconds(30);

        internal static string Root => Path.Combine(NOMADStorage.PluginsDirectory, "NOMAD", "flights");

        // all: stop if a record cannot be read. That flight can still be in the air.
        internal static List<FlightItem> List(bool all = false)
        {
            var items = new List<FlightItem>();
            if (!Directory.Exists(Root)) { return items; }
            foreach (string folder in Directory.GetDirectories(Root))
            {
                string path = Path.Combine(folder, ItemFile);
                try
                {
                    var item = JsonConvert.DeserializeObject<FlightItem>(Read(path));
                    if (item?.Record == null) { throw new JsonException("The file is empty."); }
                    item.Folder = folder;
                    if (item.State != FlightState.Discarded) { items.Add(item); }
                }
                catch (FileNotFoundException) { Log.Warn("The folder " + folder + " has no flight record."); }
                catch (Exception error) when (error is JsonException || !all && (error is IOException || error is UnauthorizedAccessException))
                { Log.Error("Flight record " + folder + " cannot be read: " + error.Message); }
            }
            return items.OrderByDescending(item => item.Record.Start).ToList();
        }

        // A reader must not stop the recorder that replaces this file.
        private static string Read(string path)
        {
            for (int attempt = 1; ; attempt++)
            {
                try
                {
                    using (var file = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.ReadWrite | FileShare.Delete))
                    using (var reader = new StreamReader(file)) { return reader.ReadToEnd(); }
                }
                // While the recorder replaces the file, it is not there for a moment.
                catch (IOException) when (attempt < 5) { Thread.Sleep(20); }
            }
        }

        // A Mission Planner window on this computer records now.
        internal static bool IsRecording() => Directory.Exists(Root) &&
            Directory.GetDirectories(Root).Any(folder => File.Exists(Path.Combine(folder, LockFile)));

        // The recorder does not delete, because another program can use the folder for a moment.
        internal static void DeleteDiscarded()
        {
            if (!Directory.Exists(Root)) { return; }
            foreach (string folder in Directory.GetDirectories(Root))
            {
                try
                {
                    string path = Path.Combine(folder, ItemFile);
                    if (File.Exists(path) && JsonConvert.DeserializeObject<FlightItem>(Read(path))?.State == FlightState.Discarded)
                    { Directory.Delete(folder, true); }
                }
                catch (Exception error) when (error is IOException || error is UnauthorizedAccessException || error is JsonException)
                { Log.Warn("A short arm record was not deleted: " + error.Message); }
            }
        }

        internal static void Save(FlightItem item) =>
            NOMADConfig.WriteAtomically(Path.Combine(item.Folder, ItemFile), JsonConvert.SerializeObject(item, Formatting.Indented), keepBackup: false);

        internal static string TeamFolder(FlightRecord record)
        {
            // The record has the full name, so a name that is not good for a folder must not stop the log.
            string name = TeamProfiles.IsFolderName(record.AircraftName) ? record.AircraftName : "aircraft";
            return "flights/" + record.Start.ToString("yyyy'/'yyyy-MM-dd'/'HHmm", CultureInfo.InvariantCulture) + "-" + name + "-" + record.Id;
        }

        // Cuts this flight out of the telemetry log of the connection. Runs again after a failure.
        internal static void PrepareTelemetry(FlightItem item, CancellationToken token)
        {
            string target = Path.Combine(item.Folder, TelemetryFile);
            if (File.Exists(target)) { return; }
            string partial = target + ".tmp";
            string problem = null;
            if (!File.Exists(item.TelemetryLog)) { problem = "telemetry log: the file is not on this computer"; }
            else
            {
                int packets;
                using (var source = new FileStream(item.TelemetryLog, FileMode.Open, FileAccess.Read, FileShare.ReadWrite | FileShare.Delete))
                using (var archive = new ZipArchive(File.Create(partial), ZipArchiveMode.Create))
                using (var entry = archive.CreateEntry("telemetry.tlog", CompressionLevel.Optimal).Open())
                { packets = CopyTelemetry(source, entry, (item.Record.Start - BeforeStart).UtcDateTime, item.Record.End.UtcDateTime, token, out problem); }
                if (packets == 0) { problem = problem ?? "telemetry log: no data from this flight"; File.Delete(partial); }
                else if (new FileInfo(partial).Length > MaxFileBytes)
                { problem = "telemetry log: larger than 95 MB after compression"; File.Delete(partial); }
                else { File.Move(partial, target); }
            }
            if (problem != null && !item.Record.Missing.Contains(problem)) { item.Record.Missing.Add(problem); Save(item); }
        }

        // A Mission Planner log is a series of: 8 byte time (microseconds, high byte first), then one MAVLink packet.
        internal static int CopyTelemetry(Stream source, Stream target, DateTime fromUtc, DateTime toUtc,
            CancellationToken token, out string problem)
        {
            var epoch = new DateTime(1970, 1, 1, 0, 0, 0, DateTimeKind.Utc);
            ulong from = (ulong)((fromUtc - epoch).TotalMilliseconds * 1000), to = (ulong)((toUtc - epoch).TotalMilliseconds * 1000);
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
                    int message = buffer[8] == 0xFE ? buffer[8 + 5] : buffer[8 + 7] | buffer[8 + 8] << 8 | buffer[8 + 9] << 16;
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
                    return true;
                case 22: return NameAt(entry, 8).StartsWith("WIFI_", StringComparison.OrdinalIgnoreCase); // PARAM_VALUE of a Wi-Fi radio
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
            { File.Delete(target + ".tmp"); throw new IOException("This log is larger than 95 MB after compression. GitHub does not accept it."); }
            File.Delete(target); File.Move(target + ".tmp", target);
            item.State = FlightState.Waiting; item.Message = "";
            Save(item);
        }

        // Writes the flight into the repository copy and returns the paths.
        internal static IReadOnlyList<string> CopyTo(FlightItem item, string root)
        {
            string folder = TeamFolder(item.Record), directory = Path.Combine(root, folder.Replace('/', Path.DirectorySeparatorChar));
            Directory.CreateDirectory(directory);
            File.WriteAllText(Path.Combine(directory, "flight.json"), JsonConvert.SerializeObject(item.Record, Formatting.Indented));
            var paths = new List<string> { folder + "/flight.json" };
            foreach (string file in Directory.GetFiles(item.Folder, "*.zip").Concat(Directory.GetFiles(item.Folder, ProfileFile)))
            {
                File.Copy(file, Path.Combine(directory, Path.GetFileName(file)), true);
                paths.Add(folder + "/" + Path.GetFileName(file));
            }
            return paths;
        }
    }
}
