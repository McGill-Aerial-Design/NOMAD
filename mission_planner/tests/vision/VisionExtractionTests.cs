// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using System.IO;
using System.Linq;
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
            DamagedCacheIsRefused(NewDirectory(root, "cache"));
            KilledExtractionRecovers(NewDirectory(root, "killed"));
            OldLeftoversAreRemoved();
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
            string path = VisionRuntime.Extract(directory, name, pinned, CancellationToken.None);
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
            CancellationToken.None);
    }

    private static void Refused(string directory, byte[] packed, string damage)
    {
        Exception failure = null;
        try
        {
            VisionRuntime.Extract(new MemoryStream(packed), directory, Model, VisionModelProfile.BuiltinHash,
                CancellationToken.None);
        }
        catch (Exception error) { failure = error; }
        Check(failure is IOException && failure.Message.StartsWith("Embedded vision asset") &&
            failure.Message.Contains(Model), "A resource with " + damage + " gave no clear error: " + failure);
        Check(Directory.GetFiles(directory).Length == 0, "A resource with " + damage + " left a file");
    }

    // A half-written file under the final name (a disk fault) must never load.
    private static void DamagedCacheIsRefused(string directory)
    {
        string path = VisionRuntime.Extract(directory, Model, VisionModelProfile.BuiltinHash, CancellationToken.None);
        using (var file = new FileStream(path, FileMode.Open)) { file.SetLength(file.Length / 2); }
        string message = null;
        try { VisionRuntime.Extract(directory, Model, VisionModelProfile.BuiltinHash, CancellationToken.None); }
        catch (IOException error) { message = error.Message; }
        Check(message != null && message.Contains("remove the damaged cache"), "A half file was accepted: " + message);
    }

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
        string result = VisionRuntime.Extract(directory, Model, VisionModelProfile.BuiltinHash, CancellationToken.None);
        Check(Hash(result) == VisionModelProfile.BuiltinHash, "The start after a killed extraction did not recover");
    }

    // The child of KilledExtractionRecovers: unpacks half of a model, says so and waits for the kill.
    internal static int HoldExtraction(string directory)
    {
        VisionRuntime.Extract(new HeldStream(Packed()), directory, Model, VisionModelProfile.BuiltinHash,
            CancellationToken.None);
        return 1;
    }

    // Each cache folder removes a part that a killed start left, but not the part of an extraction that runs now.
    private static void OldLeftoversAreRemoved()
    {
        string cache = VisionRuntime.EnsureTrackerModel(CancellationToken.None);
        string old = Path.Combine(cache, "old.tmp"), fresh = Path.Combine(cache, "fresh.tmp");
        File.WriteAllText(old, "part"); File.WriteAllText(fresh, "part");
        File.SetLastWriteTimeUtc(old, DateTime.UtcNow.AddHours(-1));
        VisionRuntime.EnsureTrackerModel(CancellationToken.None);
        Check(!File.Exists(old), "The part of a killed extraction stayed on the disk");
        Check(File.Exists(fresh), "The part of a running extraction was removed");
        File.Delete(fresh);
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
