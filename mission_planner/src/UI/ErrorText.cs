// SPDX-License-Identifier: Apache-2.0
using System;
using System.Linq;
using System.Text.RegularExpressions;

namespace NOMAD.MissionPlanner
{
    // Windows puts full paths in its error texts, and a path can have the name of the user.
    internal static class ErrorText
    {
        // A drive, a network path or a drive in WSL, then folders. An apostrophe before a letter is a part of a name; other
        // ones end the path. A folder before "/" has no space here, because a sentence can have "and/or" after a path.
        private static readonly Regex Folders = new Regex(
            @"(?:(?<![A-Za-z])[A-Za-z]:[\\/]|\\[\\/]|(?<![\w/])/(?:mnt/[a-z]|home)/)" +
            @"(?:(?:[^\\/:*?""<>|\r\n']|'(?=\w))*\\|(?:[^\\/:*?""<>|\s']|'(?=\w))*/)*", RegexOptions.CultureInvariant);
        // The folder of a user in WSL, from Linux and from Windows.
        private static readonly Regex Home = new Regex(
            @"((?<![\w/])/home/|\\\\wsl[^\\]*\\[^\\]+\\home\\)[^\\/\s:'""]+", RegexOptions.CultureInvariant);
        private static readonly Regex RandomName = new Regex("[0-9a-fA-F]{8,}", RegexOptions.CultureInvariant);
        private static readonly string UserFolder = Environment.GetFolderPath(Environment.SpecialFolder.UserProfile);
        private static readonly string[] UserNames = UserFolder.Split('\\', '/');
        private static readonly Regex User = new Regex(string.Join(@"[\\/]+", UserNames.Select(Name)) + @"(?!\w)",
            RegexOptions.IgnoreCase | RegexOptions.CultureInvariant);

        // WSL shows the drive C: as /mnt/c. Windows can give the name of the user as a short name, for example PATONE~1.
        private static string Name(string name, int index) => index == 0 && name.EndsWith(":")
            ? "(?:" + name + "|/mnt/" + name.TrimEnd(':') + ")"
            : index < UserNames.Length - 1 ? Regex.Escape(name)
            : "(?:" + Regex.Escape(name) + @"|[^\\/:*?""<>|\s~]{1,6}~\d+(?:\.\w{1,3})?)";

        // For a notification or a window: each path keeps only its last name. The folder of the user goes first, because
        // its name can have a space.
        internal static string WithoutFolders(string text) =>
            Folders.Replace(Home.Replace(UserFolder == "" ? text ?? "" : User.Replace(text ?? "", @"C:\"),
                "$1%USER%"), "");

        // For the log: a path stays complete below the folder of the user.
        internal static string WithoutUser(string text) =>
            Home.Replace(UserFolder == "" ? text : User.Replace(text, "%USERPROFILE%"), "$1%USER%");

        // To compare two causes: a temporary file has a random name, so its error has a new text each time.
        internal static string Key(string text) => RandomName.Replace(text, "");
    }
}
