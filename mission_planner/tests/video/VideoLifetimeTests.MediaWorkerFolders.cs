// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Security.AccessControl;
using System.Security.Principal;
using System.Text.RegularExpressions;
using System.Threading;
using System.Threading.Tasks;
using NOMAD.MissionPlanner;

// Removal of the extracted worker folders of old versions. All folders are below the temporary folder.
internal static partial class VideoLifetimeTests
{
    private static void OldWorkerFolders()
    {
        string root = NewWorkerRoot("folders"), media = Path.Combine(root, "media");
        string outside = WorkerFolder(root, "outside"), junction = Path.Combine(media, HashName('f'));
        string current = WorkerFolder(media, HashName('0')), running = WorkerFolder(media, HashName('1'));
        string old = WorkerFolder(media, HashName('a')), empty = Path.Combine(media, HashName('b'));
        string stopped = Path.Combine(media, HashName('c').ToLowerInvariant());
        string held = WorkerFolder(media, HashName('2')), denied = WorkerFolder(media, HashName('3'));
        string otherFile = WorkerFolder(media, HashName('4')), otherFolder = WorkerFolder(media, HashName('5'));
        string otherName = WorkerFolder(media, "backup"), longName = WorkerFolder(media, HashName('6') + "6");
        Directory.CreateDirectory(empty); Directory.CreateDirectory(stopped);
        File.WriteAllText(Path.Combine(stopped, Guid.NewGuid().ToString("N") + ".tmp"), "part");
        File.WriteAllText(Path.Combine(otherFile, "operator notes.txt"), "keep");
        Directory.CreateDirectory(Path.Combine(otherFolder, "operator"));
        string program = Path.Combine(running, "NOMADMediaWorker.exe"), locked = Path.Combine(denied, "System.Memory.dll");
        File.Copy(Path.Combine(Environment.SystemDirectory, "ping.exe"), program, true);
        File.WriteAllText(program + ".config", "<configuration/>"); // Windows reads it when the program starts.
        var deny = new FileSystemAccessRule(WindowsIdentity.GetCurrent().User, FileSystemRights.WriteData,
            AccessControlType.Deny);
        Process process = null;
        FileStream hold = null;
        try
        {
            RunHidden("cmd.exe", "/c mklink /J \"" + junction + "\" \"" + outside + "\"").WaitForExit(30000);
            Check(Directory.Exists(junction) && (File.GetAttributes(junction) & FileAttributes.ReparsePoint) != 0,
                "The junction fixture is missing");
            process = RunHidden(program, "-n 120 127.0.0.1");
            hold = MediaWorkerFolders.Hold(held);
            ChangeAccess(locked, access => access.AddAccessRule(deny));

            string[] log = LogLines(() => MediaWorkerFolders.RemoveOldVersions(current));

            foreach (string gone in new[] { old, empty, stopped })
            { Check(!Directory.Exists(gone), "An old worker folder stayed: " + gone); }
            foreach (string kept in new[] { current, running, held, denied, otherFile, otherFolder, otherName, longName, outside })
            {
                Check(MediaWorkerFolders.BundleFiles.All(name => File.Exists(Path.Combine(kept, name))),
                    "The cleanup removed files from " + kept);
            }
            Check(Directory.Exists(junction), "The cleanup removed a junction");
            foreach (string used in new[] { running, held })
            { Check(LogOf(log, used).EndsWith(": stays: in use"), "No reason for a used folder: " + LogOf(log, used)); }
            foreach (string kept in new[] { denied, otherFile, otherFolder })
            { Check(LogOf(log, kept).Contains(": stays: "), "No reason for a kept folder: " + LogOf(log, kept)); }
            Check(LogOf(log, old).EndsWith(": removed") && log.Length == 8, "The cleanup must log one line for each old " +
                "folder: " + string.Join(" | ", log));
            Check(!process.HasExited, "The process in the used folder stopped");
            Check(File.Exists(Path.Combine(otherFile, "operator notes.txt")), "The cleanup removed an operator file");
        }
        finally
        {
            hold?.Dispose();
            if (process != null) { if (!process.HasExited) { process.Kill(); process.WaitForExit(5000); } process.Dispose(); }
            if (File.Exists(locked)) { ChangeAccess(locked, access => access.RemoveAccessRule(deny)); }
            // Not recursive: this removes the link and not its target.
            if (Directory.Exists(junction)) { Directory.Delete(junction); }
            DeleteFixtureDirectory(root);
        }
    }

    private static void OldVisionFolders()
    {
        string root = NewWorkerRoot("vision"), vision = Path.Combine(root, "vision");
        const string currentName = "onnxruntime-1.24.4-dml-35d9ffb1351e";
        string current = VisionFolder(vision, currentName);
        string used = VisionFolder(vision, "onnxruntime-1.24.4-dml-e7eedec6a6f2");
        string old = VisionFolder(vision, "onnxruntime-1.31.0-0c42dc4e278f");
        string foreign = VisionFolder(vision, "my-models"), otherFile = VisionFolder(vision, "vittrack-000000000000");
        File.WriteAllText(Path.Combine(otherFile, "my_model.onnx"), "keep");
        string part = Path.Combine(current, "NOMAD.VisionCrt", "msvcp140.dll." + Guid.NewGuid().ToString("N") + ".tmp");
        string fresh = Path.Combine(current, Guid.NewGuid().ToString("N") + ".tmp");
        File.WriteAllText(part, "part"); File.WriteAllText(fresh, "part");
        File.SetLastWriteTimeUtc(part, DateTime.UtcNow.AddHours(-1));
        try
        {
            string[] log;
            using (File.OpenRead(Path.Combine(used, "NOMAD.VisionCrt", "msvcp140.dll")))
            { log = LogLines(() => MediaWorkerFolders.RemoveOldVision(vision, new[] { currentName })); }
            Check(!Directory.Exists(old), "An old vision folder stayed");
            foreach (string kept in new[] { current, used, foreign, otherFile })
            {
                Check(File.Exists(Path.Combine(kept, "onnxruntime.dll")) &&
                    File.Exists(Path.Combine(kept, "NOMAD.VisionCrt", "msvcp140.dll")),
                    "The cleanup removed files from " + kept);
            }
            Check(!File.Exists(part), "The part of a killed extraction stayed on the disk");
            Check(File.Exists(fresh), "The part of a running extraction was removed");
            Check(log.Length == 4 && LogOf(log, used).EndsWith(": stays: in use") && LogOf(log, old).EndsWith(": removed") &&
                LogOf(log, current).Contains("removed 1 part") && LogOf(log, otherFile).Contains("not from NOMAD"),
                "The cleanup log is wrong: " + string.Join(" | ", log));
        }
        finally { DeleteFixtureDirectory(root); }
    }

    // Two cleanups run at the same time while a third program extracts an old version again and again.
    private static void OldWorkerFoldersRace()
    {
        string root = NewWorkerRoot("race"), media = Path.Combine(root, "media");
        string current = WorkerFolder(media, HashName('0')), starting = Path.Combine(media, HashName('1'));
        try
        {
            var old = Enumerable.Range(0, 40).Select(index => WorkerFolder(media, index.ToString("X64"))).Skip(1).ToArray();
            using (var stop = new CancellationTokenSource())
            {
                var cleaners = Enumerable.Range(0, 2).Select(_ => Task.Factory.StartNew(() =>
                {
                    do { MediaWorkerFolders.RemoveOldVersions(current); } while (!stop.Token.WaitHandle.WaitOne(1));
                }, TaskCreationOptions.LongRunning)).ToArray();
                int held = 0;
                var clock = Stopwatch.StartNew();
                try
                {
                    while (held < 30 && clock.ElapsedMilliseconds < 60000)
                    { if (HeldFolderStays(starting)) { held++; } else { Thread.Sleep(1); } }
                }
                finally { stop.Cancel(); Check(Task.WaitAll(cleaners, 60000), "The two cleanups did not end"); }
                Check(held == 30, "The race fixture held the folder only " + held + " times");
            }
            Check(old.All(folder => !Directory.Exists(folder)), "Two cleanups at the same time left an old folder");
            Check(Directory.GetFiles(current).Length == MediaWorkerFolders.BundleFiles.Length,
                "Two cleanups at the same time changed the current folder");
        }
        finally { DeleteFixtureDirectory(root); }
    }

    private static bool HeldFolderStays(string folder)
    {
        // A refused folder, hold or write is harmless: the worker start tries again. A written file must stay.
        try { Directory.CreateDirectory(folder); }
        catch (Exception error) when (MediaWorkerFolders.IsFileError(error)) { return false; }
        using (var hold = MediaWorkerFolders.Hold(folder))
        {
            if (hold == null) { return false; }
            string file = Path.Combine(folder, "NOMADMediaWorker.exe");
            try { File.WriteAllText(file, "worker"); }
            catch (Exception error) when (MediaWorkerFolders.IsFileError(error)) { return false; }
            Thread.Sleep(1);
            Check(File.Exists(file), "The cleanup removed a file from a folder that a second Mission Planner holds");
            return true;
        }
    }

    private static void OldWorkerFoldersAtStart()
    {
        string root = NewWorkerRoot("start"), media = Path.Combine(root, "media");
        string old = WorkerFolder(media, HashName('a')), other = HashName('b');
        string oldVision = VisionFolder(Path.Combine(root, "vision"), "onnxruntime-1.31.0-0c42dc4e278f");
        MediaWorkerHost.FixtureMode = true; MediaWorkerHost.FixtureDirectory = root;
        try
        {
            MediaWorkerHost.RequestStart();
            using (new MediaWorkerDetector("fixture:ok", CancellationToken.None))
            {
                var clock = Stopwatch.StartNew();
                while (Directory.Exists(old) && clock.ElapsedMilliseconds < 10000) { Thread.Sleep(20); }
                Check(!Directory.Exists(old), "The worker start did not remove the old folder");
                while (Directory.Exists(oldVision) && clock.ElapsedMilliseconds < 10000) { Thread.Sleep(20); }
                Check(!Directory.Exists(oldVision), "The worker start did not remove the old vision folder");
                Check(WorkerVisionFolders().Length == 7 && WorkerVisionFolders().All(name =>
                    Regex.IsMatch(name, MediaWorkerFolders.VisionFolderName)), "The cleanup does not know a vision folder name");
                string current = Directory.GetDirectories(media).Single();
                MediaWorkerFolders.RemoveOldVersions(Path.Combine(media, other));
                Check(MediaWorkerFolders.BundleFiles.All(name => File.Exists(Path.Combine(current, name))),
                    "Another version removed files of the running worker");
                // Between a worker crash and its restart, only the hold keeps the folder.
                MediaWorkerHost.CrashFixture();
                clock.Restart();
                while (LiveWorkersUnder(root).Count > 0 && clock.ElapsedMilliseconds < 5000) { Thread.Sleep(20); }
                MediaWorkerFolders.RemoveOldVersions(Path.Combine(media, other));
                Check(MediaWorkerFolders.BundleFiles.All(name => File.Exists(Path.Combine(current, name))),
                    "Another version removed the folder of a worker that restarts");
            }
            MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "folder fixture worker exit");
            MediaWorkerFolders.RemoveOldVersions(Path.Combine(media, other));
            Check(Directory.GetDirectories(media).Length == 0, "The folder stayed held after the worker stopped");
        }
        finally
        {
            try { MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "folder fixture cleanup"); }
            finally { MediaWorkerHost.FixtureMode = false; MediaWorkerHost.FixtureDirectory = null; }
            MediaWorkerHost.RequestStart();
            DeleteFixtureDirectory(root);
        }
    }

    // The real detector load in the worker, with a damaged model in its cache.
    private static void DamagedVisionFile()
    {
        string root = NewWorkerRoot("damaged"), message = null;
        MediaWorkerHost.FixtureMode = true; MediaWorkerHost.FixtureDirectory = root;
        try
        {
            MediaWorkerHost.RequestStart();
            using (new MediaWorkerDetector("fixture:ok", CancellationToken.None))
            {
                string runtime = WorkerVisionFolders().Single(name => name.StartsWith("onnxruntime-"));
                string model = Path.Combine(Directory.CreateDirectory(Path.Combine(root, "vision", runtime)).FullName,
                    "yolox_nano.onnx");
                File.WriteAllText(model, "damaged");
                using (new FileStream(model, FileMode.Open, FileAccess.Read, FileShare.Read))
                {
                    try { new MediaWorkerDetector("", CancellationToken.None).Dispose(); }
                    catch (InvalidOperationException error) { message = error.Message; }
                }
                Check(message != null && message.Contains("yolox_nano.onnx could not be written (Windows error 32)"),
                    "The operator text does not name the damaged file in use: " + message);
                new MediaWorkerDetector("", CancellationToken.None).Dispose();
                Check(VisionModelProfile.Hash(File.ReadAllBytes(model)) == VisionModelProfile.BuiltinHash,
                    "The worker did not replace the damaged model");
            }
        }
        finally
        {
            try { MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "damaged file fixture cleanup"); }
            finally { MediaWorkerHost.FixtureMode = false; MediaWorkerHost.FixtureDirectory = null; }
            MediaWorkerHost.RequestStart();
            DeleteFixtureDirectory(root);
        }
    }

    private static string[] WorkerVisionFolders() => CurrentMediaWorker().Control.Call(
        new MediaMessage { Operation = "vision-folders" }, CancellationToken.None).Text.Split('|');

    // The plugin log also goes to the console, from its own thread.
    private static string[] LogLines(Action action)
    {
        var console = Console.Out;
        Check(Log.Flush(5000), "The earlier log lines were not written");
        using (var text = new StringWriter())
        {
            Console.SetOut(text);
            try { action(); Check(Log.Flush(5000), "The log lines of the cleanup were not written"); }
            finally { Console.SetOut(console); }
            return text.ToString().Split(new[] { Environment.NewLine }, StringSplitOptions.RemoveEmptyEntries)
                .Where(line => line.Contains("Old files in ")).ToArray();
        }
    }

    private static string LogOf(string[] log, string folder) =>
        log.SingleOrDefault(line => line.Contains("\\" + Path.GetFileName(folder) + ":")) ?? "no line";

    private static string VisionFolder(string parent, string name)
    {
        string folder = Directory.CreateDirectory(Path.Combine(parent, name)).FullName;
        string runtime = Directory.CreateDirectory(Path.Combine(folder, "NOMAD.VisionCrt")).FullName;
        File.WriteAllText(Path.Combine(folder, "onnxruntime.dll"), "library");
        File.WriteAllText(Path.Combine(runtime, "msvcp140.dll"), "library");
        return folder;
    }

    private static string NewWorkerRoot(string name) => Directory.CreateDirectory(Path.Combine(Path.GetTempPath(),
        "NOMAD-media-" + name + "-" + Guid.NewGuid().ToString("N"))).FullName;

    private static string HashName(char digit) => new string(char.ToUpperInvariant(digit), 64);

    private static string WorkerFolder(string parent, string name)
    {
        string folder = Directory.CreateDirectory(Path.Combine(parent, name)).FullName;
        foreach (string file in MediaWorkerFolders.BundleFiles) { File.WriteAllText(Path.Combine(folder, file), file); }
        return folder;
    }

    private static void ChangeAccess(string file, Action<FileSecurity> change)
    {
        var access = File.GetAccessControl(file, AccessControlSections.Access);
        change(access);
        File.SetAccessControl(file, access);
    }

    private static Process RunHidden(string program, string arguments) => Process.Start(
        new ProcessStartInfo(program, arguments) { UseShellExecute = false, CreateNoWindow = true });
}
