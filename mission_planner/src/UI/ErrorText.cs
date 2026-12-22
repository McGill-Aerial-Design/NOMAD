// SPDX-License-Identifier: Apache-2.0
using System;
using System.Linq;
using System.Text.RegularExpressions;

namespace NOMAD.MissionPlanner
{
    // Windows puts full paths in its error texts, and a path can have the name of the user.
    internal static class ErrorText
    {
        private static readonly Regex Folders = new Regex(
            @"(?:(?<![A-Za-z])[A-Za-z]:|\\)[\\/](?:[^\\/:*?""<>|\r\n]*[\\/])*", RegexOptions.CultureInvariant);
        private static readonly string UserFolder = Environment.GetFolderPath(Environment.SpecialFolder.UserProfile);
        private static readonly Regex User = new Regex(string.Join(@"[\\/]+", UserFolder.Split('\\', '/')
            .Select(Regex.Escape)) + @"(?!\w)", RegexOptions.IgnoreCase | RegexOptions.CultureInvariant);

        // For a notification or a window: each path keeps only its last name.
        internal static string WithoutFolders(string text) => Folders.Replace(text ?? "", "");

        // For the log: a path stays complete below the folder of the user.
        internal static string WithoutUser(string text) => UserFolder == "" ? text : User.Replace(text, "%USERPROFILE%");
    }
}
