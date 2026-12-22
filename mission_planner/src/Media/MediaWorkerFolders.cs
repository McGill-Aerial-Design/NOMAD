// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text.RegularExpressions;

namespace NOMAD.MissionPlanner
{
    // Each plugin version extracts its media worker to its own folder of about 170 MB, named after the bundle hash.
    internal static class MediaWorkerFolders
    {
        internal static readonly string[] BundleFiles = { "NOMADMediaWorker.exe", "NOMADMediaWorker.exe.config",
            "Newtonsoft.Json.dll", "System.Memory.dll", "System.Buffers.dll", "System.Numerics.Vectors.dll",
            "System.Runtime.CompilerServices.Unsafe.dll" };

        // An open file in the folder: while this process holds it, no other Mission Planner removes the folder.
        // A full disk or a read-only folder gives no hold, but the worker can start from files that are already there.
        internal static FileStream Hold(string directory)
        {
            string path = Path.Combine(directory, Guid.NewGuid().ToString("N") + ".tmp");
            try
            {
                return new FileStream(path, FileMode.CreateNew, FileAccess.Write, FileShare.None, 1,
                    FileOptions.DeleteOnClose);
            }
            catch (Exception error) when (IsFileError(error)) { return null; }
        }

        // A folder that cannot be removed now stays for the next start. This method never throws for a file error.
        internal static void RemoveOldVersions(string current)
        {
            try
            {
                foreach (var folder in new DirectoryInfo(Path.GetDirectoryName(current)).GetDirectories())
                {
                    if (folder.Name.Equals(Path.GetFileName(current), StringComparison.OrdinalIgnoreCase)) { continue; }
                    try { if (RemoveUnused(folder)) { Log.Info("Removed an old media worker folder: " + folder.Name); } }
                    catch (Exception error) when (IsFileError(error)) { }
                }
            }
            catch (Exception error) when (IsFileError(error)) { }
        }

        internal static bool IsFileError(Exception error) => error is IOException || error is UnauthorizedAccessException;

        // Opens all files first. A running worker or a held folder refuses that, so no file is deleted.
        private static bool RemoveUnused(DirectoryInfo folder)
        {
            if (IsLink(folder) || !Regex.IsMatch(folder.Name, "\\A[0-9A-Fa-f]{64}\\z")) { return false; }
            var entries = folder.GetFileSystemInfos();
            if (entries.Any(entry => IsLink(entry) || !(entry is FileInfo) || !IsOwnFile(entry.Name))) { return false; }
            var open = new List<FileStream>();
            try
            {
                foreach (var file in entries)
                { open.Add(new FileStream(file.FullName, FileMode.Open, FileAccess.ReadWrite, FileShare.Delete)); }
                // A second Mission Planner can hold the folder since the first list. After this check it finds locked
                // or missing files, and its start tries again.
                if (folder.GetFileSystemInfos().Length != entries.Length) { return false; }
                foreach (var file in entries) { file.Delete(); }
            }
            finally { foreach (var file in open) { file.Dispose(); } }
            folder.Delete(); // Not recursive: a file that another process added now keeps the folder.
            return true;
        }

        private static bool IsLink(FileSystemInfo entry) => (entry.Attributes & FileAttributes.ReparsePoint) != 0;

        private static bool IsOwnFile(string name) => BundleFiles.Contains(name, StringComparer.OrdinalIgnoreCase) ||
            Regex.IsMatch(name, "\\A[0-9a-f]{32}\\.tmp\\z");
    }
}
