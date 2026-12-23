// SPDX-License-Identifier: Apache-2.0
using System;
using System.Linq;
using System.Text.RegularExpressions;

namespace NOMAD.MissionPlanner
{
    // Windows puts full paths in its error texts, and a path can have the name of the user.
    internal static class ErrorText
    {
        private const RegexOptions AnyCase = RegexOptions.IgnoreCase | RegexOptions.CultureInvariant;
        // Windows shows a folder of WSL as \\wsl$\Ubuntu\home\pat.
        private const string Wsl = @"[\\/]{2}wsl[^\\/]*[\\/]+[^\\/]+";
        private static readonly Regex UserFolder =
            new Regex(Pattern(Environment.GetFolderPath(Environment.SpecialFolder.UserProfile)), AnyCase);
        private static readonly Regex Home =
            new Regex("(?:" + Wsl + @"|(?<![\w.]))[\\/]+home[\\/]+[^\\/\s:'""]+", AnyCase);
        private static readonly Regex QuotedFolders =
            new Regex(@"(['""])(?:[a-z]:|[\\/~]|%USERPROFILE%)[^'""\r\n]*[\\/](?=[^'""\\/]+[\\/]?\1)", AnyCase);
        private static readonly Regex RandomName = new Regex("[0-9a-fA-F]{8,}", RegexOptions.CultureInvariant);

        // WSL shows the drive C: as /mnt/c. Windows can give the name of the user as a short name, for example PATONE~1.
        private static string Pattern(string folder)
        {
            if (folder == "") { return "(?!)"; }
            var names = folder.Split('\\').Select(Regex.Escape).ToArray();
            int last = names.Length - 1;
            if (names[0].EndsWith(":")) { names[0] = "(?:" + names[0] + "|(?:" + Wsl + @")?[\\/]mnt[\\/]" + names[0].TrimEnd(':') + ")"; }
            names[last] = "(?:" + names[last] + @"|[^\\/\s~]{1,6}~\d+(?:\.\w{1,3})?)";
            return string.Join(@"[\\/]+", names) + @"(?!\w)";
        }

        internal static string WithoutUser(string text) => Home.Replace(UserFolder.Replace(text ?? "", "%USERPROFILE%"), "~");

        // For a notification or a window: a path in quotation marks, as Windows and Git write it, keeps only its last name.
        internal static string WithoutFolders(string text) => QuotedFolders.Replace(WithoutUser(text), "$1");

        // To compare two causes: a temporary file has a random name, so its error has a new text each time.
        internal static string Key(string text) => RandomName.Replace(text, "");
    }
}
