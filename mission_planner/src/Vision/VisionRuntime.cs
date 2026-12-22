// SPDX-License-Identifier: Apache-2.0
#if MEDIA_WORKER
using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Reflection;
using System.Runtime.InteropServices;
using System.Security.Cryptography;
using System.Threading;

namespace NOMAD.MissionPlanner
{
    // Each worker operation has a time budget, and the watchdog stops the worker when an operation is over it.
    // Touch starts the budget of the operation on this thread again.
    internal static class NativeProgress
    {
        [ThreadStatic] internal static Action Current;
        internal static void Touch() { Current?.Invoke(); }
    }

    internal static class VisionRuntime
    {
        // ONNX Runtime 1.24.4 DirectML build: its CPU provider runs the detector; DirectML serves the opt-in GPU tracker.
        private const string ManagedHash = "5c3c531af36a6cb4baa01db20dcf94a0464ec36f8090aa42f35ff565b90a1ea6";
        // Native ORT files have their isolation manifest disabled (see prepare_vision.ps1 and CRuntimeContext).
        private const string NativeHash = "35d9ffb1351e4151e1b147a06750c4a66ac17ebd6d16c11be60a05d5ed8d6c9d";
        private const string ProvidersHash = "fc74b2954f44e618c60194ba788d918681fe7571132efcaa7ea39b32791d7e89";
        private const string DirectMlHash = "9c9e6d822561c6c41b90e6994b3e8857cf1d66dbfb1e0c4c799c7c89b4e92da1";
        private const string OpenCvNativeHash = "c812d49897b29c20be941c0c2aff7768e34d959611829971e6fe8021d6bace69";
        private static readonly object Gate = new object();
        private static Assembly _managed;
        private static IntPtr _native, _directMl;
        private static Assembly _openCvManaged;
        private static IntPtr _openCvNative;
        internal static string BuiltinModelPath { get; private set; }

        // Each folder name ends with the hash of one file of its set. When only another file of the set changes, the
        // folder stays the same and Extract replaces that file.
        private const string CpuTemplateFolder = "vittrack-2990f0b7cd44",
            TrackerFolder = "efficienttam-ti512-9f1322591497";
        private static readonly string RuntimeFolder = "onnxruntime-1.24.4-dml-" + NativeHash.Substring(0, 12),
            DirectMlFolder = "directml-1.15.4-" + DirectMlHash.Substring(0, 12),
            OpenCvFolder = "opencv-4.10.0-" + OpenCvNativeHash.Substring(0, 12),
            DepthFolder = "depth-anything-v2-small-" + MonocularDepth.ModelHash.Substring(0, 12),
            AirframeFolder = "airframe-segmenter-" + AirframeSegmenter.ModelHash.Substring(0, 12);
        // The plugin removes the vision folders that are not in this list (MediaWorkerFolders).
        internal static readonly string[] Folders = { CpuTemplateFolder, TrackerFolder, RuntimeFolder, DirectMlFolder,
            OpenCvFolder, DepthFolder, AirframeFolder };

        // One open file in each vision folder that this process uses, until the process ends.
        private static readonly Dictionary<string, FileStream> Holds = new Dictionary<string, FileStream>();
        // The plugin logs it. Without a hold, vision still works from the files that are in the folder.
        internal static volatile string HoldWarning;

        // Each folder that refused the hold, with its Windows error.
        private static readonly Dictionary<string, int> NotHeld = new Dictionary<string, int>();

        // Holds the folder before its first file, so that no other version removes it between two files or later.
        private static string CacheFolder(string name, FileTries tries)
        {
            string path = Path.Combine(Path.GetDirectoryName(NOMADStorage.PluginsDirectory), "vision", name);
            EnsureDirectory(path, tries);
            if (Holds.ContainsKey(name)) { return path; }
            tries.Run(name, () =>
            {
                // The cleanup of another version can remove the folder just before the hold.
                Directory.CreateDirectory(path);
                var hold = MediaWorkerFolders.Hold(path, out var failure);
                if (hold == null && !Directory.Exists(path)) { throw failure; }
                if (hold != null) { Holds[name] = hold; NotHeld.Remove(name); }
                else { NotHeld[name] = failure.HResult & 0xFFFF; }
                HoldWarning = NotHeld.Count == 0 ? null :
                    "Another NOMAD version can remove these vision folders, because they are not held: " +
                    string.Join(", ", NotHeld.Select(folder => folder.Key + " (Windows error " + folder.Value + ")"));
            });
            return path;
        }

        // One load runs at a time, so a load can wait here for all files of another load. A cancel ends the wait: the
        // worker stops when a cancel takes more than 2 s. The wait has no limit and does not use the time of the
        // operation: after an update, the files of the other load can take longer than each limit on a slow disk.
        internal static IDisposable EnterGate(CancellationToken token)
        {
            while (!Monitor.TryEnter(Gate, 50)) { token.ThrowIfCancellationRequested(); NativeProgress.Touch(); }
            return new GateHold();
        }

        private sealed class GateHold : IDisposable { public void Dispose() { Monitor.Exit(Gate); } }

        // The file steps of one load. The cleanup of another version or an antivirus can have a file open for a moment, so
        // a step tries again. All steps together wait 2 s, because a first selection has 5 s for its load. A cancel ends
        // the wait: the worker stops when a cancel takes more than 2 s.
        internal sealed class FileTries
        {
            private readonly System.Diagnostics.Stopwatch _blocked = new System.Diagnostics.Stopwatch();
            internal CancellationToken Token { get; }
            internal FileTries(CancellationToken token) { Token = token; }

            // The worker has no log and sends only the text of the innermost error, so this error has no inner one.
            internal void Run(string name, Action step)
            {
                try
                {
                    while (true)
                    {
                        Token.ThrowIfCancellationRequested();
                        try { step(); return; }
                        catch (Exception error) when (MediaWorkerFolders.IsFileError(error))
                        {
                            _blocked.Start();
                            if (_blocked.ElapsedMilliseconds > 2000)
                            { throw new InvalidOperationException(MediaWire.VisionFileNotWritten(name, error)); }
                        }
                        Token.WaitHandle.WaitOne(100);
                    }
                }
                finally { _blocked.Stop(); }
            }
        }

        internal static string EnsureCpuTemplateModel(CancellationToken token)
        {
            var tries = new FileTries(token);
            EnsureLoaded(tries);
            using (EnterGate(tries.Token))
            {
                string cache = CacheFolder(CpuTemplateFolder, tries);
                Extract(cache, "ViTTrack-LICENSE.txt", "cfc7749b96f63bd31c3c42b5c471bf756814053e847c10f3eb003417bc523d30", tries);
                return Extract(cache, "vittrack.onnx", "2990f0b7cd44d92afa48cd97db6de7be113fc1d9594fddb74e2725c10478e91d", tries);
            }
        }

        internal static string EnsureDepthModel(CancellationToken token) => EnsureModel(DepthFolder,
            "DepthAnythingV2-LICENSE.txt", "c71d239df91726fc519c6eb72d318ec65820627232b2f796219e87dcf35d0ab4",
            "depth_anything_v2_small_fp16.onnx", MonocularDepth.ModelHash, token);

        internal static string EnsureAirframeModel(CancellationToken token) => EnsureModel(AirframeFolder,
            "AirframeSegmenter-NOTICES.txt", "38cb2b411047155cf745fb81ee5c6a77e3d2b854cc04c2395a02302af6ab1e73",
            "airframe_segmenter.onnx", AirframeSegmenter.ModelHash, token);

        // A pinned model and its notice in their own cache folder, named after the model hash.
        private static string EnsureModel(string folder, string notice, string noticeHash, string model,
            string modelHash, CancellationToken token)
        {
            var tries = new FileTries(token);
            EnsureLoaded(tries);
            using (EnterGate(tries.Token))
            {
                string cache = CacheFolder(folder, tries);
                Extract(cache, notice, noticeHash, tries);
                return Extract(cache, model, modelHash, tries);
            }
        }

        static VisionRuntime() { AppDomain.CurrentDomain.AssemblyResolve += ResolveManaged; }

        internal static void EnsureLoaded(CancellationToken token) => EnsureLoaded(new FileTries(token));

        private static void EnsureLoaded(FileTries tries)
        {
            using (EnterGate(tries.Token))
            {
                tries.Token.ThrowIfCancellationRequested();
                if (_managed != null && _native != IntPtr.Zero) { return; }
                if (Environment.OSVersion.Platform != PlatformID.Win32NT || !Environment.Is64BitProcess)
                { throw new PlatformNotSupportedException("Vision requires Windows x64."); }
                string cache = CacheFolder(RuntimeFolder, tries);
                string managed = Extract(cache, "Microsoft.ML.OnnxRuntime.dll", ManagedHash, tries);
                string native = Extract(cache, "onnxruntime.dll", NativeHash, tries);
                string providers = Extract(cache, "onnxruntime_providers_shared.dll", ProvidersHash, tries);
                BuiltinModelPath = Extract(cache, "yolox_nano.onnx", VisionModelProfile.BuiltinHash, tries);
                Extract(cache, "ONNX-RUNTIME-LICENSE.txt",
                    "c250d6278f0b47a6439fb7592b08b58a55eb9f535aa49a1db63211c3f982b674", tries);
                Extract(cache, "ONNX-RUNTIME-NOTICES.txt",
                    "fb0af774b4d7cffc5b9d046f2aaeade2f37df2f80abf8033c95dfffcc77a8866", tries);
                Extract(cache, "YOLOX-LICENSE.txt",
                    "577c03d505ec80f667ebf96ebd0cc4f6825c817ca1088ee348c48aaabd51bd92", tries);
                IntPtr context = CRuntimeContext(cache, tries);
                if (!ActivateActCtx(context, out IntPtr cookie))
                { throw new InvalidOperationException("Vision runtime context could not activate."); }
                try
                {
                    _native = LoadNative(native, "onnxruntime.dll", NativeHash);
                    LoadNative(providers, "onnxruntime_providers_shared.dll", ProvidersHash);
                }
                finally { DeactivateActCtx(0, cookie); }
                var existing = AppDomain.CurrentDomain.GetAssemblies()
                    .FirstOrDefault(assembly => assembly.GetName().Name == "Microsoft.ML.OnnxRuntime");
                if (existing != null && (string.IsNullOrEmpty(existing.Location) ||
                    VisionModelProfile.Hash(File.ReadAllBytes(existing.Location)) != ManagedHash))
                { throw new InvalidOperationException("A different ONNX Runtime is already loaded."); }
                _managed = existing ?? Assembly.Load(File.ReadAllBytes(managed));
            }
        }

        // Loads the pinned DirectML redistributable by path before any DirectML session, so the provider never binds
        // the operating system's copy. Only the GPU tracker calls this; a conflict cannot disable the CPU detector.
        internal static void EnsureDirectMlLoaded(CancellationToken token)
        {
            var tries = new FileTries(token);
            EnsureLoaded(tries);
            using (EnterGate(tries.Token))
            {
                token.ThrowIfCancellationRequested();
                if (_directMl != IntPtr.Zero) { return; }
                string cache = CacheFolder(DirectMlFolder, tries);
                string native = Extract(cache, "DirectML.dll", DirectMlHash, tries);
                Extract(cache, "DirectML-LICENSE.txt",
                    "a05138e3a085ff60a44881eedfa58dccb03ecc1d7b1f6ae888418e8c2fec4b8d", tries);
                Extract(cache, "DirectML-NOTICES.txt",
                    "2c95795c13ff48a58b6ed916f37901c23d964b5d9d601af422f17ad2172e7950", tries);
                _directMl = LoadNative(native, "DirectML.dll", DirectMlHash);
            }
        }

        // Extracts the embedded, tested EfficientTAM export (and its licence) to the hash-checked vision cache.
        internal static string EnsureTrackerModel(CancellationToken token)
        {
            var tries = new FileTries(token);
            using (EnterGate(tries.Token))
            {
                string cache = CacheFolder(TrackerFolder, tries);
                foreach (var file in EfficientTamCore.Hashes) { Extract(cache, file.Key, file.Value, tries); }
                Extract(cache, "EfficientTAM-LICENSE.txt",
                    "c71d239df91726fc519c6eb72d318ec65820627232b2f796219e87dcf35d0ab4", tries);
                return cache;
            }
        }

        internal static void EnsureOpenCvLoaded(CancellationToken token)
        {
            const string managedHash = "7e591871b2eaaa045c22b7d720bde3adceab2e19d64047135ad39ade03f8c045";
            var tries = new FileTries(token);
            using (EnterGate(tries.Token))
            {
                token.ThrowIfCancellationRequested();
                if (_openCvManaged != null && _openCvNative != IntPtr.Zero) { return; }
                if (Environment.OSVersion.Platform != PlatformID.Win32NT || !Environment.Is64BitProcess)
                { throw new PlatformNotSupportedException("Visual tracking requires Windows x64."); }
                string cache = CacheFolder(OpenCvFolder, tries);
                string managed = Extract(cache, "OpenCvSharp.dll", managedHash, tries);
                string native = Extract(cache, "OpenCvSharpExtern.dll", OpenCvNativeHash, tries);
                Extract(cache, "OpenCvSharp-NOTICES.txt",
                    "d4285e08e9c5102812e64cac179f30549eec7436c5816e0c085330c205906a53", tries);
                Extract(cache, "OPENCV-IPP-EULA.rtf",
                    "37f11c79f36fb5e1b00aca31c1234a7435c2929d83e181ee802a349ca8571749", tries);
                _openCvNative = LoadNative(native, "OpenCvSharpExtern.dll", OpenCvNativeHash);
                var existing = AppDomain.CurrentDomain.GetAssemblies()
                    .FirstOrDefault(assembly => assembly.GetName().Name == "OpenCvSharp");
                if (existing != null && (string.IsNullOrEmpty(existing.Location) ||
                    VisionModelProfile.Hash(File.ReadAllBytes(existing.Location)) != managedHash))
                { throw new InvalidOperationException("A different OpenCvSharp is already loaded."); }
                _openCvManaged = existing ?? Assembly.Load(File.ReadAllBytes(managed));
            }
        }

        private static Assembly ResolveManaged(object sender, ResolveEventArgs args)
        {
            if (args.Name == _managed?.FullName) { return _managed; }
            return args.Name == _openCvManaged?.FullName ? _openCvManaged : null;
        }

        private static readonly string[] CRuntime = { "vcruntime140.dll", "vcruntime140_1.dll", "msvcp140.dll", "msvcp140_1.dll" };

        // Mission Planner's GDAL loads a 2017 Visual C++ runtime before plugins start, and Windows reuses a loaded DLL by
        // name, so ONNX Runtime (built with toolset 14.44) failed with error 1114. ORT therefore loads inside this
        // activation context, which redirects its C++ runtime to a private copy of the installed runtime. GDAL keeps
        // its own; ORT's C API shares no C++ runtime objects with either side.
        private static IntPtr CRuntimeContext(string cache, FileTries tries)
        {
            string assembly = Path.Combine(cache, "NOMAD.VisionCrt");
            EnsureDirectory(assembly, tries);
            string system = Environment.GetFolderPath(Environment.SpecialFolder.System);
            foreach (string name in CRuntime)
            {
                string source = Path.Combine(system, name), target = Path.Combine(assembly, name);
                var version = File.Exists(source) ? System.Diagnostics.FileVersionInfo.GetVersionInfo(source) : null;
                if (version == null || version.FileMajorPart != 14 || version.FileMinorPart < 44)
                {
                    throw new InvalidOperationException("Vision needs the Microsoft Visual C++ 2015-2022 " +
                        "Redistributable (x64) 14.44 or later. Install the latest version from Microsoft.");
                }
                GuardReparse(target);
                CopyRuntimeFile(source, target, tries);
            }
            const string head = "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>" +
                "<assembly xmlns=\"urn:schemas-microsoft-com:asm.v1\" manifestVersion=\"1.0\">";
            const string identity = "<assemblyIdentity type=\"win32\" name=\"NOMAD.VisionCrt\" version=\"1.0.0.0\" " +
                "processorArchitecture=\"amd64\"/>";
            WriteText(Path.Combine(assembly, "NOMAD.VisionCrt.manifest"), head + identity +
                string.Concat(CRuntime.Select(name => "<file name=\"" + name + "\"/>")) + "</assembly>", tries);
            string root = Path.Combine(cache, "vision.manifest");
            WriteText(root, head + "<assemblyIdentity type=\"win32\" name=\"NOMAD.Vision\" version=\"1.0.0.0\" " +
                "processorArchitecture=\"amd64\"/><dependency><dependentAssembly>" + identity +
                "</dependentAssembly></dependency></assembly>", tries);
            var request = new ActivationContextRequest
            {
                Size = Marshal.SizeOf(typeof(ActivationContextRequest)), Flags = 0x4, // ACTCTX_FLAG_ASSEMBLY_DIRECTORY_VALID
                Source = root, AssemblyDirectory = cache,
            };
            IntPtr context = CreateActCtx(ref request);
            if (context == new IntPtr(-1))
            {
                throw new InvalidOperationException("Vision runtime context could not be created (Windows error " +
                    Marshal.GetLastWin32Error() + ").");
            }
            return context; // Kept for the process, like the native runtime it served.
        }

        internal static void CopyRuntimeFile(string source, string target, FileTries tries)
        {
            tries.Run(Path.GetFileName(target), () =>
            {
                // In the step: a second Mission Planner can copy the same file between two tries and then use it.
                if (File.Exists(target) && new FileInfo(target).Length == new FileInfo(source).Length &&
                    System.Diagnostics.FileVersionInfo.GetVersionInfo(target).FileVersion ==
                    System.Diagnostics.FileVersionInfo.GetVersionInfo(source).FileVersion) { return; }
                string temporary = target + "." + Guid.NewGuid().ToString("N") + ".tmp";
                try { File.Copy(source, temporary); File.Copy(temporary, target, true); }
                finally { if (File.Exists(temporary)) { File.Delete(temporary); } }
            });
        }

        private static void WriteText(string path, string text, FileTries tries)
        {
            GuardReparse(path);
            tries.Run(Path.GetFileName(path), () =>
            {
                if (!File.Exists(path) || File.ReadAllText(path) != text) { File.WriteAllText(path, text); }
            });
        }

        [StructLayout(LayoutKind.Sequential, CharSet = CharSet.Unicode)]
        private struct ActivationContextRequest
        {
            internal int Size;
            internal uint Flags;
            internal string Source;
            internal ushort Architecture, Language;
            internal string AssemblyDirectory, ResourceName, ApplicationName;
            internal IntPtr Module;
        }

        private static IntPtr LoadNative(string path, string moduleName, string expectedHash)
        {
            IntPtr existing = GetModuleHandle(moduleName);
            if (existing != IntPtr.Zero)
            {
                var name = new System.Text.StringBuilder(32768);
                if (GetModuleFileName(existing, name, name.Capacity) == 0 ||
                    VisionModelProfile.Hash(File.ReadAllBytes(name.ToString())) != expectedHash)
                { throw new InvalidOperationException("A different native vision runtime is already loaded."); }
                return existing;
            }
            // LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR | LOAD_LIBRARY_SEARCH_DEFAULT_DIRS avoids current-directory lookup.
            IntPtr native = LoadLibraryEx(path, IntPtr.Zero, 0x100 | 0x1000);
            if (native == IntPtr.Zero)
            {
                int error = Marshal.GetLastWin32Error();
                throw new InvalidOperationException("Native vision runtime could not load (Windows error " + error + ").");
            }
            // The process owns this library; unloading can invalidate other managed sessions.
            return native;
        }

        internal static string Extract(string directory, string name, string expectedHash, FileTries tries)
        {
            using (var resource = typeof(VisionRuntime).Assembly.GetManifestResourceStream("NOMAD.Vision." + name))
            {
                if (resource == null) { throw new IOException("Embedded vision asset is missing: " + name); }
                return Extract(resource, directory, name, expectedHash, tries);
            }
        }

        // The final name gets only a file that passed its check. A stopped extraction leaves only a .tmp file.
        internal static string Extract(Stream packed, string directory, string name, string expectedHash,
            FileTries tries)
        {
            tries.Token.ThrowIfCancellationRequested();
            string path = Path.Combine(directory, name);
            GuardReparse(path);
            tries.Run(name, () =>
            {
                if (Matches(path, expectedHash)) { return; }
                string temporary = Path.Combine(directory, Guid.NewGuid().ToString("N") + ".tmp");
                try
                {
                    packed.Position = 0;
                    if (Unpack(packed, temporary, name, tries.Token) != expectedHash)
                    { throw new InvalidDataException(MediaWire.VisionFileDamaged(name)); }
                    tries.Token.ThrowIfCancellationRequested();
                    GuardReparse(path);
                    Replace(temporary, path, expectedHash);
                }
                finally { if (File.Exists(temporary)) { File.Delete(temporary); } }
            });
            return path;
        }

        // A cached file with a wrong hash is damaged, or it comes from a version that used the same folder.
        private static void Replace(string temporary, string path, string expectedHash)
        {
            try
            {
                if (File.Exists(path) && !Matches(path, expectedHash))
                {
                    // Windows does not delete a read-only file.
                    File.SetAttributes(path, FileAttributes.Normal); File.Delete(path);
                }
                File.Move(temporary, path);
            }
            // A second Mission Planner can write the same file first. Its good file is as good as this one.
            catch (Exception error) when (MediaWorkerFolders.IsFileError(error) && Matches(path, expectedHash)) { return; }
        }

        private static bool Matches(string path, string expectedHash) =>
            File.Exists(path) && FileHash(path) == expectedHash;

        // Writes the unpacked bytes in small parts, so that a large model is never in memory, and returns their SHA-256.
        // It does not force them to the disk: each start checks the hash and replaces a file that a power loss damaged.
        private static string Unpack(Stream packed, string path, string name, CancellationToken token)
        {
            using (var hash = SHA256.Create())
            using (var input = new GZipStream(packed, CompressionMode.Decompress, true))
            using (var output = new FileStream(path, FileMode.CreateNew, FileAccess.Write, FileShare.None))
            {
                var part = new byte[81920];
                try
                {
                    for (int count; (count = input.Read(part, 0, part.Length)) > 0;)
                    {
                        token.ThrowIfCancellationRequested();
                        hash.TransformBlock(part, 0, count, null, 0);
                        output.Write(part, 0, count);
                    }
                }
                catch (InvalidDataException) { throw new InvalidDataException(MediaWire.VisionFileDamaged(name)); }
                hash.TransformFinalBlock(part, 0, 0);
                return VisionModelProfile.Hex(hash.Hash);
            }
        }

        private static string FileHash(string path)
        {
            using (var hash = SHA256.Create())
            using (var input = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read, 81920))
            { return VisionModelProfile.Hex(hash.ComputeHash(input)); }
        }

        private static void EnsureDirectory(string path, FileTries tries)
        {
            GuardReparse(path);
            tries.Run(Path.GetFileName(path), () => Directory.CreateDirectory(path));
            GuardReparse(path);
        }

        private static void GuardReparse(string path)
        {
            string current = Path.GetFullPath(path);
            while (!string.IsNullOrEmpty(current))
            {
                if ((File.Exists(current) || Directory.Exists(current)) &&
                    (File.GetAttributes(current) & FileAttributes.ReparsePoint) != 0)
                { throw new IOException("Vision cache cannot use a reparse point."); }
                current = Path.GetDirectoryName(current);
            }
        }

        [DllImport("kernel32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
        private static extern IntPtr LoadLibraryEx(string path, IntPtr file, uint flags);
        [DllImport("kernel32.dll", CharSet = CharSet.Unicode)]
        private static extern IntPtr GetModuleHandle(string name);
        [DllImport("kernel32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
        private static extern IntPtr CreateActCtx(ref ActivationContextRequest request);
        [DllImport("kernel32.dll", SetLastError = true)]
        private static extern bool ActivateActCtx(IntPtr context, out IntPtr cookie);
        [DllImport("kernel32.dll", SetLastError = true)]
        private static extern bool DeactivateActCtx(uint flags, IntPtr cookie);
        [DllImport("kernel32.dll", CharSet = CharSet.Unicode)]
        private static extern uint GetModuleFileName(IntPtr module, System.Text.StringBuilder name, int length);
    }
}

#else
// SPDX-License-Identifier: Apache-2.0
using System.Threading;
namespace NOMAD.MissionPlanner
{
    internal static class VisionRuntime
    {
        internal static string BuiltinModelPath { get; private set; }
        internal static void EnsureLoaded(CancellationToken token) => EnsureBuiltinModel(token);
        internal static void EnsureBuiltinModel(CancellationToken token)
        {
            using (var channel = MediaWorkerHost.Open(token))
            { BuiltinModelPath = channel.Call(new MediaMessage { Operation = "builtin" }, token).Text; }
        }
    }
}
#endif
