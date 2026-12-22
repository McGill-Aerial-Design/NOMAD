// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text.RegularExpressions;

namespace NOMAD.MissionPlanner
{
    // Each plugin version extracts its media worker to its own folder of about 170 MB, named after the bundle hash.
    // The worker extracts each set of vision files to a folder named after the hash of one file.
    internal static partial class MediaWorkerFolders
    {
        internal static readonly string[] BundleFiles = { "NOMADMediaWorker.exe", "NOMADMediaWorker.exe.config",
            "Newtonsoft.Json.dll", "System.Memory.dll", "System.Buffers.dll", "System.Numerics.Vectors.dll",
            "System.Runtime.CompilerServices.Unsafe.dll" };

        // The names that VisionRuntime writes, in all versions until now.
        internal static readonly string[] VisionFiles = { "Microsoft.ML.OnnxRuntime.dll", "onnxruntime.dll",
            "onnxruntime_providers_shared.dll", "yolox_nano.onnx", "ONNX-RUNTIME-LICENSE.txt", "ONNX-RUNTIME-NOTICES.txt",
            "YOLOX-LICENSE.txt", "vision.manifest", "NOMAD.VisionCrt.manifest", "vcruntime140.dll", "vcruntime140_1.dll",
            "msvcp140.dll", "msvcp140_1.dll", "DirectML.dll", "DirectML-LICENSE.txt", "DirectML-NOTICES.txt",
            "OpenCvSharp.dll", "OpenCvSharpExtern.dll", "OpenCvSharp-NOTICES.txt", "OPENCV-IPP-EULA.rtf", "vittrack.onnx",
            "ViTTrack-LICENSE.txt", "depth_anything_v2_small_fp16.onnx", "DepthAnythingV2-LICENSE.txt",
            "airframe_segmenter.onnx", "AirframeSegmenter-NOTICES.txt", "encoder.onnx", "memory_attention.onnx",
            "decoder.onnx", "memory_encoder.onnx", "constants.bin", "EfficientTAM-LICENSE.txt" };

        internal const string VisionFolderName = "\\A(vittrack|efficienttam-ti512|depth-anything-v2-small|" +
            "airframe-segmenter|(onnxruntime|directml|opencv)-[0-9.]+(-dml)?)-[0-9a-f]{12}\\z";
        private const string RuntimeSubfolder = "NOMAD.VisionCrt";
        // An extraction takes seconds, so an older part has no owner.
        private static readonly TimeSpan PartAge = TimeSpan.FromMinutes(10);

        internal static void RemoveOldVersions(string current) => RemoveOld(Path.GetDirectoryName(current),
            new[] { Path.GetFileName(current) }, "\\A[0-9A-Fa-f]{64}\\z");

        internal static void RemoveOldVision(string parent, string[] current) =>
            RemoveOld(parent, current, VisionFolderName);

        // Logs one line at most for each folder. A folder that stays gets a new chance at the next start.
        private static void RemoveOld(string parent, string[] current, string pattern)
        {
            string name = Path.GetFileName(parent) + "\\";
            DirectoryInfo[] folders;
            if (!Directory.Exists(parent)) { return; }
            // Behind a link, each folder looks like a normal one.
            try { MediaWorkerHost.GuardPath(parent); folders = new DirectoryInfo(parent).GetDirectories(); }
            catch (Exception error) when (IsFileError(error))
            { Log.Warn("Old folders in " + name + " were not checked: " + error.Message); return; }
            foreach (var folder in folders.Where(folder => Regex.IsMatch(folder.Name, pattern) && !IsLink(folder)))
            {
                string result;
                try
                {
                    result = current.Contains(folder.Name, StringComparer.OrdinalIgnoreCase)
                        ? RemoveOldParts(folder) : RemoveUnused(folder);
                }
                catch (Exception error) when (IsFileError(error))
                { result = "stays: " + ((error.HResult & 0xFFFF) == 32 ? "in use" : error.Message); }
                if (result != null) { Log.Info("Old files in " + name + folder.Name + ": " + result); }
            }
        }

        // Opens all files first. A running worker or a held folder refuses that, so no file is deleted.
        private static string RemoveUnused(DirectoryInfo folder)
        {
            var entries = Contents(folder);
            if (entries.Any(entry => IsLink(entry) || !IsOwn(entry)))
            { return "stays: it has files that are not from NOMAD"; }
            var open = new List<FileStream>();
            try
            {
                // The hold comes first: in a held folder, this opens no file that its owner reads.
                foreach (var file in entries.OfType<FileInfo>().OrderBy(file => file.Extension != ".hold"))
                { open.Add(new FileStream(file.FullName, FileMode.Open, FileAccess.ReadWrite, FileShare.Delete)); }
                // A second Mission Planner can hold the folder since the first list. After this check it finds locked
                // or missing files, and its start tries again.
                if (Contents(folder).Count != entries.Count) { return "stays: in use"; }
                foreach (var file in entries.OfType<FileInfo>()) { file.Delete(); }
            }
            finally { foreach (var file in open) { file.Dispose(); } }
            // Not recursive: a file that another process added now keeps the folder.
            foreach (var subfolder in entries.OfType<DirectoryInfo>()) { subfolder.Delete(); }
            folder.Delete();
            return "removed";
        }

        // A killed extraction leaves its part, up to the size of the largest file, in the folder that stays in use.
        private static string RemoveOldParts(DirectoryInfo folder)
        {
            var parts = Contents(folder).OfType<FileInfo>().Where(file => file.Extension == ".tmp" && IsOwn(file) &&
                !IsLink(file) && IsOld(file.CreationTimeUtc) && IsOld(file.LastWriteTimeUtc)).ToList();
            foreach (var part in parts) { part.Delete(); }
            return parts.Count == 0 ? null : "removed " + parts.Count + " part(s) of a stopped extraction";
        }

        // A copy of a system file keeps the old write time, but its creation time is new.
        private static bool IsOld(DateTime time) => DateTime.UtcNow - time > PartAge;

        private static List<FileSystemInfo> Contents(DirectoryInfo folder)
        {
            var entries = folder.GetFileSystemInfos().ToList();
            var runtime = entries.OfType<DirectoryInfo>().FirstOrDefault(entry => IsOwn(entry) && !IsLink(entry));
            if (runtime != null) { entries.AddRange(runtime.GetFileSystemInfos()); }
            return entries;
        }

        private static bool IsLink(FileSystemInfo entry) => (entry.Attributes & FileAttributes.ReparsePoint) != 0;

        private static bool IsOwn(FileSystemInfo entry) => entry is DirectoryInfo ? entry.Name == RuntimeSubfolder :
            BundleFiles.Concat(VisionFiles).Contains(entry.Name, StringComparer.OrdinalIgnoreCase) ||
            Regex.IsMatch(entry.Name, "\\A([a-z0-9_]+\\.dll\\.)?[0-9a-f]{32}\\.(tmp|hold)\\z");
    }
}
