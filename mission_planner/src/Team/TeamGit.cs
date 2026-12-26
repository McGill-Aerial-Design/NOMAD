// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.ComponentModel;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using NOMAD.Simulation;

namespace NOMAD.MissionPlanner
{
    internal sealed class GitResult
    {
        internal int ExitCode;
        internal string Output = "", Error = "";
        internal bool Ok => ExitCode == 0;
    }

    // Runs the Git that is installed on this computer. Git keeps the sign-in: NOMAD never reads or stores it.
    internal static class TeamGit
    {
        private static readonly string[] Inherited = { "GIT_DIR", "GIT_WORK_TREE", "GIT_INDEX_FILE", "GIT_ASKPASS",
            "SSH_ASKPASS" };
        // Global hooks, signing prompts and line ending changes of this computer must not change a team commit.
        // A link in the repository must not send files out of the local copy.
        private static readonly string[] Common =
        { "-c", "core.hooksPath=/dev/null", "-c", "commit.gpgSign=false", "-c", "core.autocrlf=false",
            "-c", "core.longpaths=true", "-c", "core.symlinks=false", "-c", "protocol.ext.allow=never" };

        private static readonly string[] NoWindows = { "-c", "core.askPass=", "-c", "credential.interactive=never" };

        // The Git settings of this computer that reach a server but do not sign in.
        private static readonly string[] ConnectionSettings =
        { "proxy", "proxyauthmethod", "proxysslcainfo", "sslbackend", "sslcainfo", "sslcapath", "sslverify", "sslversion",
            "schannelcheckrevoke", "schannelusesslcainfo", "version" };

        // An operator who clicks a button can sign in. Background work must not open a window.
        internal static Task<GitResult> RunAsync(string directory, bool canSignIn, TimeSpan limit,
            CancellationToken token, params string[] arguments) =>
            RunAsync(directory, canSignIn, null, limit, token, arguments);

        // Git can sign in with a header, a different address or a .netrc file from the settings of this computer. This run
        // has an empty home and only the connection settings.
        internal static async Task<GitResult> RunAnonymousAsync(TimeSpan limit, CancellationToken token,
            params string[] arguments)
        {
            string home = Path.Combine(Path.GetTempPath(), "nomad-no-home-" + Guid.NewGuid().ToString("N"));
            var environment = new Dictionary<string, string> { ["HOME"] = home, ["XDG_CONFIG_HOME"] = home,
                ["GIT_CONFIG_GLOBAL"] = Path.Combine(home, "gitconfig"), ["GIT_CONFIG_NOSYSTEM"] = "1" };
            var settings = await RunAsync(Path.GetTempPath(), false, limit, token, "config", "--null", "--list")
                .ConfigureAwait(false);
            int count = 0;
            foreach (string setting in settings.Output.Split('\0'))
            {
                var parts = setting.Split(new[] { '\n' }, 2);
                if (!parts[0].StartsWith("http.", StringComparison.Ordinal) ||
                    !ConnectionSettings.Contains(parts[0].Substring(parts[0].LastIndexOf('.') + 1))) { continue; }
                // Not on the command line, because the address of a proxy can have a password.
                environment["GIT_CONFIG_KEY_" + count] = parts[0];
                environment["GIT_CONFIG_VALUE_" + count] = parts.Length > 1 ? parts[1] : "true";
                count++;
            }
            environment["GIT_CONFIG_COUNT"] = count.ToString();
            return await RunAsync(Path.GetTempPath(), false, environment, limit, token,
                new[] { "-c", "credential.helper=" }.Concat(arguments).ToArray()).ConfigureAwait(false);
        }

        private static async Task<GitResult> RunAsync(string directory, bool canSignIn,
            Dictionary<string, string> environment, TimeSpan limit, CancellationToken token, string[] arguments)
        {
            token.ThrowIfCancellationRequested();
            var start = new ProcessStartInfo("git", string.Join(" ",
                Common.Concat(canSignIn ? new string[0] : NoWindows).Concat(arguments).Select(Quote)))
            {
                UseShellExecute = false, CreateNoWindow = true, RedirectStandardOutput = true,
                RedirectStandardError = true,
                StandardOutputEncoding = Encoding.UTF8, StandardErrorEncoding = Encoding.UTF8,
                WorkingDirectory = directory,
            };
            foreach (string name in Inherited) { start.EnvironmentVariables.Remove(name); }
            start.EnvironmentVariables["GIT_TERMINAL_PROMPT"] = "0";
            start.EnvironmentVariables["GCM_INTERACTIVE"] = canSignIn ? "auto" : "never";
            start.EnvironmentVariables["LC_ALL"] = "C";
            foreach (var pair in environment ?? new Dictionary<string, string>())
            { start.EnvironmentVariables[pair.Key] = pair.Value; }
            using (var job = new OwnedProcessJob())
            using (var process = new Process { StartInfo = start })
            {
                try { process.Start(); }
                catch (Win32Exception error)
                { throw new IOException("Install Git for Windows, then start Mission Planner again.", error); }
                try { job.Attach(process); }
                catch (Win32Exception)
                {
                    // Windows refuses a process that already ended, and a short Git command can be that fast.
                    if (!process.WaitForExit(1000)) { process.Kill(); throw; }
                }
                var output = process.StandardOutput.ReadToEndAsync();
                var errors = process.StandardError.ReadToEndAsync();
                var ended = Task.Run(() => process.WaitForExit());
                if (await Task.WhenAny(ended, Task.Delay(limit, token)).ConfigureAwait(false) != ended)
                {
                    job.Dispose(); // Ends Git and its network child.
                    // Until Git is gone, it can hold files of the local copy.
                    await Task.WhenAny(Task.WhenAll(ended, output, errors), Task.Delay(5000)).ConfigureAwait(false);
                    token.ThrowIfCancellationRequested();
                    throw new TimeoutException("Git did not finish in " + (int)limit.TotalSeconds + " seconds.");
                }
                return new GitResult { ExitCode = process.ExitCode,
                    Output = (await output.ConfigureAwait(false)).Trim(),
                    Error = (await errors.ConfigureAwait(false)).Trim() };
            }
        }

        // Windows command line rules: backslashes count only before a quote.
        internal static string Quote(string argument)
        {
            if (argument.Length > 0 && argument.All(c => char.IsLetterOrDigit(c) || "-_./:=".IndexOf(c) >= 0))
            { return argument; }
            var text = new StringBuilder("\"");
            int slashes = 0;
            foreach (char c in argument)
            {
                if (c == '\\') { slashes++; continue; }
                text.Append('\\', c == '"' ? slashes * 2 + 1 : slashes).Append(c);
                slashes = 0;
            }
            return text.Append('\\', slashes * 2).Append('"').ToString();
        }
    }
}
