// SPDX-License-Identifier: Apache-2.0
using System;
using System.IO;

namespace NOMAD.MissionPlanner
{
    // The plugin holds its media folder and the worker holds its vision folders, so both compile this file.
    internal static partial class MediaWorkerFolders
    {
        // An open file in the folder: while this process holds it, no other Mission Planner removes the folder.
        // A full disk or a read-only folder gives no hold, but the files that are already there still work.
        internal static FileStream Hold(string directory, out Exception failure)
        {
            string path = Path.Combine(directory, Guid.NewGuid().ToString("N") + ".hold");
            failure = null;
            try
            {
                return new FileStream(path, FileMode.CreateNew, FileAccess.Write, FileShare.None, 1,
                    FileOptions.DeleteOnClose);
            }
            catch (Exception error) when (IsFileError(error)) { failure = error; return null; }
        }

        internal static bool IsFileError(Exception error) => error is IOException || error is UnauthorizedAccessException;
    }
}
