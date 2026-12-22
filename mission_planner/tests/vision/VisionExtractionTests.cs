// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Security.AccessControl;
using System.Security.Principal;
using System.Threading;
using NOMAD.MissionPlanner;

// The worker embeds gzip files. Each file must unpack to its pinned bytes, or not at all.
internal static class VisionExtractionTests
{
    private const string Prefix = "NOMAD.Vision.", Model = "yolox_nano.onnx";

    internal static void Run()
    {
        string root = Path.Combine(Path.GetTempPath(), "NOMAD-extract-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(root);
        try
        {
            AllFilesMatchTheirPins(NewDirectory(root, "all"));
            DamagedResourcesAreRefused(NewDirectory(root, "damaged"));
            DamagedCacheIsReplaced(NewDirectory(root, "cache"));
            DamagedCacheInUseIsReported(NewDirectory(root, "used"));
            KilledExtractionRecovers(NewDirectory(root, "killed"));
            RuntimeFileOfAnotherProcessIsAccepted(NewDirectory(root, "runtime"));
            BlockedWritesAreReported(NewDirectory(root, "blocked"));
            BlockedWritesShareOneLimit(NewDirectory(root, "limit"));
            ALoadWaitsForAnotherLoad();
        }
        finally { Directory.Delete(root, true); }
        Console.WriteLine("PASS: vision file extraction.");
    }

    // prepare_vision.ps1 checked each file in build/vision/runtime against its pinned hash.
    private static void AllFilesMatchTheirPins(string directory)
    {
        string source = Path.GetFullPath(Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "../../vision/runtime"));
        var names = typeof(VisionRuntime).Assembly.GetManifestResourceNames()
            .Where(name => name.StartsWith(Prefix)).Select(name => name.Substring(Prefix.Length)).ToArray();
        Check(names.Length == 26, "The worker must embed 26 vision files, not " + names.Length);
        foreach (string name in names)
        {
            string pinned = Hash(Path.Combine(source, name));
            string path = VisionRuntime.Extract(directory, name, pinned, Tries());
            Check(Hash(path) == pinned, name + " differs from its pinned bytes after extraction");
        }
        Check(Directory.GetFiles(directory).Length == names.Length, "The extraction left other files");
    }

    private static void DamagedResourcesAreRefused(string directory)
    {
        byte[] packed = Packed();
        foreach (int offset in new[] { 0, packed.Length / 3, packed.Length / 2, packed.Length - 5 })
        {
            var flipped = (byte[])packed.Clone();
            flipped[offset] ^= 0x10;
            Refused(directory, flipped, "byte " + offset + " flipped");
        }
        foreach (int length in new[] { 0, 5, packed.Length / 2, packed.Length - 1000 })
        { Refused(directory, packed.Take(length).ToArray(), "truncated to " + length + " bytes"); }
        // The same call accepts the undamaged bytes.
        VisionRuntime.Extract(new MemoryStream(packed), directory, Model, VisionModelProfile.BuiltinHash,
            Tries());
    }

    private static void Refused(string directory, byte[] packed, string damage)
    {
        Exception failure = null;
        try
        {
            VisionRuntime.Extract(new MemoryStream(packed), directory, Model, VisionModelProfile.BuiltinHash,
                Tries());
        }
        catch (Exception error) { failure = error; }
        Check(failure is InvalidDataException && OperatorText(failure) == MediaWire.VisionFileDamaged(Model),
            "A resource with " + damage + " gave no clear error: " + failure);
        Check(Directory.GetFiles(directory).Length == 0, "A resource with " + damage + " left a file");
    }

    // A power loss can damage a cached file, and another version can use the same folder for another file.
    private static void DamagedCacheIsReplaced(string directory)
    {
        string path = VisionRuntime.Extract(directory, Model, VisionModelProfile.BuiltinHash, Tries());
        var good = File.ReadAllBytes(path);
        var flipped = (byte[])good.Clone(); flipped[good.Length / 2] ^= 1;
        foreach (var damaged in new[] { new byte[0], good.Take(good.Length / 2).ToArray(), flipped })
        {
            File.WriteAllBytes(path, damaged);
            if (damaged == flipped) { File.SetAttributes(path, FileAttributes.ReadOnly); }
            try { VisionRuntime.Extract(directory, Model, VisionModelProfile.BuiltinHash, Tries()); }
            finally { File.SetAttributes(path, FileAttributes.Normal); }
            Check(Hash(path) == VisionModelProfile.BuiltinHash && Directory.GetFiles(directory).Length == 1,
                "A damaged cached file of " + damaged.Length + " bytes was not replaced");
        }
    }

    private static void DamagedCacheInUseIsReported(string directory)
    {
        string path = Path.Combine(directory, Model);
        File.WriteAllText(path, "damaged");
        Exception failure = null;
        using (new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read))
        {
            try { VisionRuntime.Extract(directory, Model, VisionModelProfile.BuiltinHash, Tries()); }
            catch (Exception error) { failure = error; }
        }
        Check(failure != null && OperatorText(failure).Contains(Model + " could not be written (Windows error 32)"),
            "A damaged file in use gave no clear error: " + failure);
        Check(Directory.GetFiles(directory).Length == 1, "A refused replacement left its part");
        // The cleanup of another version or an antivirus has the file open only for a moment.
        var brief = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read);
        var release = new Thread(() => { Thread.Sleep(300); brief.Dispose(); });
        release.Start();
        try { VisionRuntime.Extract(directory, Model, VisionModelProfile.BuiltinHash, Tries()); }
        finally { release.Join(); }
        Check(Hash(path) == VisionModelProfile.BuiltinHash, "The damaged file was not replaced after a short use");
    }

    // A full disk or a denied write can stop each write of a vision load. Here, something else is in its place: a file
    // in the place of a folder, or a folder in the place of a file.
    private static void BlockedWritesAreReported(string data)
    {
        string runtime = Path.Combine(data, "vision", VisionRuntime.Folders.Single(name => name.StartsWith("onnxruntime-")));
        string crt = Path.Combine(runtime, "NOMAD.VisionCrt");
        foreach (string path in new[] { runtime, crt, Path.Combine(crt, "vcruntime140.dll"),
            Path.Combine(crt, "NOMAD.VisionCrt.manifest"), Path.Combine(runtime, "vision.manifest") })
        {
            bool folder = path == runtime || path == crt;
            Directory.CreateDirectory(Path.GetDirectoryName(path));
            if (folder) { File.WriteAllText(path, "blocked"); } else { Directory.CreateDirectory(path); }
            string text = LoadInChild(data, "runtime");
            Check(text.StartsWith("NOMAD vision file " + Path.GetFileName(path) + " could not be written (Windows error "),
                "A blocked write of " + Path.GetFileName(path) + " gave no clear error: " + text);
            // The worker stops, and all video with it, when a cancel takes more than 2 s.
            Check(path != runtime || LoadInChild(data, "canceled") == "canceled", "A cancel did not stop a blocked write");
            if (folder) { File.Delete(path); } else { Directory.Delete(path); }
        }
        Check(LoadInChild(data, "template") == "loaded", "Vision did not load after the blocked writes");
        // A folder that refuses new files gives no hold. Its good files must still work.
        var folders = Directory.GetDirectories(Path.Combine(data, "vision"));
        foreach (string folder in folders) { DenyNewFiles(folder, true); }
        try
        {
            string text = LoadInChild(data, "template");
            Check(folders.Length == 2 && text.StartsWith("loaded") && folders.All(folder => text.Split(new[]
                { Path.GetFileName(folder) + " (Windows error 5)" }, StringSplitOptions.None).Length == 2),
                "Vision without write access must load and name each folder that is not held one time: " + text);
            // The runtime is loaded one time only, so the second load of the template holds only the template folder.
            text = LoadInChild(data, "template-allowed");
            Check(text.StartsWith("loaded") && text.Contains("onnxruntime-") && !text.Contains("vittrack-"),
                "A folder that is held later must not stay in the warning: " + text);
        }
        finally { foreach (string folder in folders) { DenyNewFiles(folder, false); } }
    }

    // A second Mission Planner copies the same good file between two tries and then uses it.
    private static void RuntimeFileOfAnotherProcessIsAccepted(string directory)
    {
        string source = Path.Combine(Environment.SystemDirectory, "vcruntime140.dll");
        string target = Path.Combine(directory, "vcruntime140.dll"), good = Path.Combine(directory, "good.dll");
        File.Copy(source, good); Directory.CreateDirectory(target);
        using (new FileStream(good, FileMode.Open, FileAccess.Read, FileShare.Read | FileShare.Delete))
        {
            Exception failure = null;
            var other = new Thread(() =>
            {
                Thread.Sleep(300);
                try { Directory.Delete(target); File.Move(good, target); } catch (Exception error) { failure = error; }
            });
            other.Start();
            try { VisionRuntime.CopyRuntimeFile(source, target, Tries()); }
            finally { other.Join(); }
            Check(failure == null, "The other process did not write its file: " + failure);
        }
        Check(Hash(target) == Hash(source) && Directory.GetFiles(directory).Length == 1, "The C runtime file is wrong");
    }

    private static void DenyNewFiles(string folder, bool deny)
    {
        var rule = new FileSystemAccessRule(WindowsIdentity.GetCurrent().User, FileSystemRights.CreateFiles,
            AccessControlType.Deny);
        var access = Directory.GetAccessControl(folder, AccessControlSections.Access);
        if (deny) { access.AddAccessRule(rule); } else { access.RemoveAccessRule(rule); }
        Directory.SetAccessControl(folder, access);
    }

    // Two files of one load are blocked, each for 1.4 s from its first refused try. One load waits 2 s in all, so the
    // second one stops it.
    private static void BlockedWritesShareOneLimit(string data)
    {
        string folder = Path.Combine(data, "vision", VisionRuntime.Folders.Single(name => name.StartsWith("efficienttam-")));
        string notice = Path.Combine(folder, "EfficientTAM-LICENSE.txt"); // The last file of the load.
        Directory.CreateDirectory(Path.GetDirectoryName(folder));
        File.WriteAllText(folder, "blocked");
        string model = Path.Combine(folder, EfficientTamCore.Hashes.Keys.First()), text;
        using (var refused = RefusedTry(data))
        {
            text = LoadInChild(data, "tracker", () =>
            {
                Check(refused.WaitOne(30000), "The folder was not refused");
                Thread.Sleep(1400);
                File.Delete(folder); Directory.CreateDirectory(notice);
                Check(SpinWait.SpinUntil(() => File.Exists(model), 30000), "The load did not go on after the first block");
                refused.Reset();
                Check(refused.WaitOne(30000), "The last file was not refused");
                Thread.Sleep(1400);
                Directory.Delete(notice);
            });
        }
        Check(text.StartsWith("NOMAD vision file EfficientTAM-LICENSE.txt could not be written"),
            "Two blocked files of one load waited longer than one limit: " + text);
    }

    // The child sets this event at each refused try.
    private static EventWaitHandle RefusedTry(string data) => new EventWaitHandle(false, EventResetMode.ManualReset,
        "NOMAD-refused-" + Path.GetFileName(Path.GetDirectoryName(data)));

    // The operator can stop a load that waits for another load. Without a cancel, it waits as long as the other one.
    private static void ALoadWaitsForAnotherLoad()
    {
        foreach (var load in new Action<CancellationToken>[] { VisionRuntime.EnsureLoaded,
            VisionRuntime.EnsureOpenCvLoaded, VisionRuntime.EnsureDirectMlLoaded,
            token => VisionRuntime.EnsureTrackerModel(token), token => VisionRuntime.EnsureDepthModel(token),
            token => VisionRuntime.EnsureAirframeModel(token), token => VisionRuntime.EnsureCpuTemplateModel(token) })
        { CancelTheWait(() => VisionRuntime.EnterGate(CancellationToken.None), load); }
        // The tracker of another view builds its GPU sessions.
        object sessions = typeof(EfficientTamCore).GetField("CacheGate", BindingFlags.Static | BindingFlags.NonPublic)
            .GetValue(null);
        CancelTheWait(() => WorkerGate.Enter(sessions, CancellationToken.None),
            token => new EfficientTamCore("missing", true, token));
        // The other load is longer than the 2 s limit for refused files.
        Exception late = null;
        string folder = null;
        int touches = 0;
        var patient = new Thread(() =>
        {
            NativeProgress.Current = () => touches++;
            try { folder = VisionRuntime.EnsureTrackerModel(CancellationToken.None); }
            catch (Exception error) { late = error; }
        });
        using (VisionRuntime.EnterGate(CancellationToken.None)) { patient.Start(); Thread.Sleep(3000); }
        Check(patient.Join(60000) && late == null && Directory.GetFiles(folder, "*.onnx").Length == 4,
            "A load did not wait for the end of a long load: " + late);
        Check(touches > 10, "The watchdog would stop the worker during the wait: " + touches);
    }

    private static void CancelTheWait(Func<IDisposable> enterGate, Action<CancellationToken> load)
    {
        using (var cancel = new CancellationTokenSource())
        {
            Exception failure = null;
            var second = new Thread(() => { try { load(cancel.Token); } catch (Exception error) { failure = error; } });
            bool waited, ended;
            using (enterGate())
            {
                second.Start();
                waited = !second.Join(300);
                cancel.Cancel();
                ended = second.Join(2000); // The worker stops when a cancel takes longer.
            }
            second.Join();
            Check(waited && ended && failure is OperationCanceledException, "A cancel did not stop a load that waits " +
                "for another load: waited " + waited + ", ended " + ended + ", " + failure);
        }
    }

    // The native runtime loads one time in a process, so each load needs its own.
    private static string LoadInChild(string data, string load, Action whileItRuns = null)
    {
        var start = new ProcessStartInfo(typeof(VisionExtractionTests).Assembly.Location, "--load-vision " + load)
        { UseShellExecute = false, CreateNoWindow = true, RedirectStandardOutput = true };
        start.EnvironmentVariables["NOMAD_VISION_TEST_DATA"] = data;
        using (var child = Process.Start(start))
        {
            try
            {
                var output = child.StandardOutput.ReadToEndAsync();
                whileItRuns?.Invoke();
                Check(child.WaitForExit(60000), "The vision load did not end in 60 s");
                return output.Result.Trim();
            }
            finally { if (!child.HasExited) { child.Kill(); child.WaitForExit(5000); } }
        }
    }

    // The child of LoadInChild.
    internal static int LoadVision(string load)
    {
        try
        {
            if (load == "tracker")
            {
                var refused = RefusedTry(Environment.GetEnvironmentVariable("NOMAD_VISION_TEST_DATA"));
                AppDomain.CurrentDomain.FirstChanceException += (sender, thrown) =>
                { if (MediaWorkerFolders.IsFileError(thrown.Exception)) { refused.Set(); } };
                VisionRuntime.EnsureTrackerModel(CancellationToken.None);
            }
            else if (load == "canceled")
            { using (var cancel = new CancellationTokenSource(300)) { VisionRuntime.EnsureLoaded(cancel.Token); } }
            else if (load == "runtime") { VisionRuntime.EnsureLoaded(CancellationToken.None); }
            else
            {
                string model = VisionRuntime.EnsureCpuTemplateModel(CancellationToken.None);
                if (load == "template-allowed") { DenyNewFiles(Path.GetDirectoryName(model), false); }
                VisionRuntime.EnsureCpuTemplateModel(CancellationToken.None);
            }
            Console.WriteLine("loaded " + VisionRuntime.HoldWarning);
        }
        catch (OperationCanceledException) { Console.WriteLine("canceled"); }
        catch (Exception error) { Console.WriteLine(OperatorText(error)); }
        return 0;
    }

    // The plugin removes the vision folders that are not in VisionRuntime.Folders, so each folder must be in it.
    internal static void FoldersAreListed()
    {
        VisionRuntime.EnsureTrackerModel(CancellationToken.None);
        string cache = Path.Combine(Path.GetDirectoryName(NOMADStorage.PluginsDirectory), "vision");
        var written = Directory.GetDirectories(cache).Select(Path.GetFileName).ToArray();
        Check(written.Length >= 6 && written.All(VisionRuntime.Folders.Contains), "The cleanup would remove a folder in " +
            "use: " + string.Join(", ", written.Except(VisionRuntime.Folders)) + "; " + written.Length + " written");
        Check(VisionRuntime.Folders.Contains("efficienttam-ti512-" +
            EfficientTamCore.Hashes["encoder.onnx"].Substring(0, 12)), "The tracker folder does not name its encoder");
    }

    private static VisionRuntime.FileTries Tries() => new VisionRuntime.FileTries(CancellationToken.None);

    // The text that the operator sees: the worker sends the text of the innermost error through this filter.
    private static string OperatorText(Exception error) => MediaWire.OperatorError(error.GetBaseException().Message);

    private static void KilledExtractionRecovers(string directory)
    {
        var start = new ProcessStartInfo(typeof(VisionExtractionTests).Assembly.Location,
            "--held-extraction \"" + directory + "\"")
        { UseShellExecute = false, CreateNoWindow = true, RedirectStandardOutput = true };
        using (var child = Process.Start(start))
        {
            try
            {
                var line = child.StandardOutput.ReadLineAsync();
                Check(line.Wait(20000) && line.Result == "half", "The child did not reach half of the file");
            }
            finally { child.Kill(); Check(child.WaitForExit(5000), "The killed child did not exit"); }
        }
        var left = Directory.GetFiles(directory).Select(path => new FileInfo(path)).ToArray();
        Check(left.Length == 1 && left[0].Extension == ".tmp" && left[0].Length > 0,
            "A killed extraction must leave one part under a temporary name: " + string.Join(", ", left.Select(f => f.Name)));
        string result = VisionRuntime.Extract(directory, Model, VisionModelProfile.BuiltinHash, Tries());
        Check(Hash(result) == VisionModelProfile.BuiltinHash, "The start after a killed extraction did not recover");
    }

    // The child of KilledExtractionRecovers: unpacks half of a model, says so and waits for the kill.
    internal static int HoldExtraction(string directory)
    {
        VisionRuntime.Extract(new HeldStream(Packed()), directory, Model, VisionModelProfile.BuiltinHash, Tries());
        return 1;
    }

    private static byte[] Packed()
    {
        using (var resource = typeof(VisionRuntime).Assembly.GetManifestResourceStream(Prefix + Model))
        using (var bytes = new MemoryStream()) { resource.CopyTo(bytes); return bytes.ToArray(); }
    }

    private static string NewDirectory(string root, string name) =>
        Directory.CreateDirectory(Path.Combine(root, name)).FullName;

    private static string Hash(string path) => VisionModelProfile.Hash(File.ReadAllBytes(path));

    private static void Check(bool condition, string message) { if (!condition) { throw new Exception(message); } }

    private sealed class HeldStream : MemoryStream
    {
        internal HeldStream(byte[] bytes) : base(bytes) { }
        public override int Read(byte[] buffer, int offset, int count)
        {
            if (Position > Length / 2) { Console.WriteLine("half"); Thread.Sleep(Timeout.Infinite); }
            return base.Read(buffer, offset, count);
        }
    }
}
