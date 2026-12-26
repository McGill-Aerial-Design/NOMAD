// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using System.Text;
using System.Text.RegularExpressions;
using System.Threading;
using System.Threading.Tasks;

namespace NOMAD.MissionPlanner
{
    // One private team repository. The local copy is only a cache: each operation starts from the newest team version,
    // so work that is not sent yet must stay outside of it.
    internal sealed class TeamRepository
    {
        private const int PublishAttempts = 3;
        private static readonly TimeSpan QueryLimit = TimeSpan.FromSeconds(60),
            TransferLimit = TimeSpan.FromMinutes(15);
        private readonly string _address;
        private readonly bool _canSignIn, _onlyNewFiles;
        private readonly Func<CancellationToken, Task> _requirePrivate;
        internal string Folder { get; }

        // `onlyNewFiles`: do not get the files of the team, because a log repository can be very large.
        internal TeamRepository(string address, bool canSignIn, bool onlyNewFiles = false)
            : this(CheckAddress(address), CacheFolder(address, onlyNewFiles), canSignIn, onlyNewFiles, null) { }

        // Tests give a local repository, which has no public or private state.
        internal TeamRepository(string address, string folder, bool canSignIn, bool onlyNewFiles,
            Func<CancellationToken, Task> requirePrivate)
        {
            _address = address; Folder = folder; _canSignIn = canSignIn; _onlyNewFiles = onlyNewFiles;
            _requirePrivate = requirePrivate ?? RequirePrivateAsync;
        }

        internal static string CheckAddress(string address)
        {
            if (!Uri.TryCreate(address, UriKind.Absolute, out var uri) || uri.Scheme != Uri.UriSchemeHttps ||
                uri.UserInfo != "" || uri.Query != "" || uri.Fragment != "" || uri.AbsolutePath.Trim('/').Length == 0)
            {
                throw new FormatException(
                    "Enter an address such as https://github.com/team/repository, with no user name or token.");
            }
            return uri.AbsoluteUri.TrimEnd('/');
        }

        // A copy with only new files does not show the aircraft of the team, so it must never be used for the profiles.
        private static string CacheFolder(string address, bool onlyNewFiles)
        {
            using (var hash = SHA256.Create())
            {
                var bytes = hash.ComputeHash(Encoding.UTF8.GetBytes(CheckAddress(address).ToLowerInvariant()));
                return Path.Combine(NOMADStorage.PluginsDirectory, "NOMAD", "team",
                    BitConverter.ToString(bytes, 0, 8).Replace("-", "").ToLowerInvariant() + (onlyNewFiles ? "n" : ""));
            }
        }

        // Profiles and flight positions are private. If anyone can read the repository without a sign-in, stop.
        internal async Task RequirePrivateAsync(CancellationToken token)
        {
            var anonymous = await TeamGit.RunAnonymousAsync(QueryLimit, token, "ls-remote", "--heads", "--",
                _address).ConfigureAwait(false);
            if (anonymous.Ok)
            { throw new InvalidOperationException("This repository is public. Use a private repository."); }
            if (!NeedsSignIn(anonymous.Error)) { throw new IOException(Explain(anonymous)); }
        }

        // The second text is from newer Git versions when they must not open a window.
        private static bool NeedsSignIn(string error) => error.Contains("could not read Username") ||
            error.Contains("unable to get password from user") || error.Contains("Authentication failed");

        internal async Task TestAsync(CancellationToken token)
        {
            using (Lock())
            {
                await _requirePrivate(token).ConfigureAwait(false);
                await RefreshAsync(token).ConfigureAwait(false);
                // A dry run checks the write permission and changes nothing.
                await GitAsync(QueryLimit, token, "push", "--dry-run", "origin", "HEAD").ConfigureAwait(false);
            }
        }

        // Gets the newest version and reads it while no other NOMAD window can change the local copy.
        internal async Task<T> ReadAsync<T>(Func<string, T> read, CancellationToken token)
        {
            using (Lock())
            {
                await RefreshAsync(token).ConfigureAwait(false);
                return read(Folder);
            }
        }

        // `change` writes files into the newest version and returns their paths. It runs again if another computer
        // sends first, so it must check its own conditions each time. Returns false if nothing is different.
        internal async Task<bool> PublishAsync(string message, Func<string, IReadOnlyList<string>> change,
            CancellationToken token)
        {
            using (Lock())
            {
                await _requirePrivate(token).ConfigureAwait(false);
                for (int attempt = 1; ; attempt++)
                {
                    await RefreshAsync(token).ConfigureAwait(false);
                    var paths = change(Folder);
                    if (paths.Count == 0) { return false; }
                    // A .gitignore of the team or of this computer must not stop these files.
                    var add = new[] { "add", "--force", "--sparse", "--" }.Concat(paths).ToArray();
                    await GitAsync(QueryLimit, token, add).ConfigureAwait(false);
                    var difference = await TeamGit.RunAsync(Folder, false, QueryLimit, token, "diff", "--cached",
                        "--quiet").ConfigureAwait(false);
                    if (difference.Ok) { return false; }
                    if (difference.ExitCode != 1) { throw new IOException(Explain(difference)); }
                    await GitAsync(QueryLimit, token, "commit", "--quiet", "-m", message).ConfigureAwait(false);
                    var push = await TeamGit.RunAsync(Folder, _canSignIn, TransferLimit, token, "push", "--quiet",
                        "origin", "HEAD").ConfigureAwait(false);
                    if (push.Ok) { return true; }
                    bool otherWasFirst = push.Error.Contains("fetch first") ||
                        push.Error.Contains("non-fast-forward") ||
                        push.Error.Contains("cannot lock ref");
                    if (!otherWasFirst || attempt == PublishAttempts) { throw new IOException(Explain(push)); }
                }
            }
        }

        private async Task RefreshAsync(CancellationToken token)
        {
            string git = Path.Combine(Folder, ".git");
            if (!Directory.Exists(git))
            {
                // A copy that did not finish must not look complete, so it gets its final name last.
                // Windows limits the path length.
                string partial = Folder + "-" + Guid.NewGuid().ToString("N").Substring(0, 8);
                Directory.CreateDirectory(partial);
                try { await CloneAsync(partial, token).ConfigureAwait(false); }
                catch
                {
                    // The caller shows the first error. Nothing uses a copy with this name again.
                    Guard.Try("Delete of an incomplete team copy", () => Delete(partial), Guard.LogOnly);
                    throw;
                }
                if (Directory.Exists(Folder)) { Delete(Folder); }
                Directory.Move(partial, Folder);
            }
            // The lock file of this class is held, so a Git lock here is from a run that did not finish.
            foreach (string path in Directory.GetFiles(git, "*.lock")
                .Concat(Directory.GetFiles(Path.Combine(git, "refs"), "*.lock",
                    SearchOption.AllDirectories))) { File.Delete(path); }
            var branch = (await GitAsync(QueryLimit, token, "symbolic-ref", "--short",
                "HEAD").ConfigureAwait(false)).Output;
            var fetch = await TeamGit.RunAsync(Folder, _canSignIn, TransferLimit, token,
                "fetch", "--quiet", "--depth", "1", "origin", branch).ConfigureAwait(false);
            // The team renamed its main branch. The next use makes a new copy.
            if (!fetch.Ok && fetch.Error.Contains("couldn't find remote ref")) { Delete(Folder); }
            if (!fetch.Ok) { throw new IOException(Explain(fetch)); }
            await GitAsync(TransferLimit, token, "reset", "--quiet", "--hard", "FETCH_HEAD").ConfigureAwait(false);
            await GitAsync(QueryLimit, token, "clean", "--quiet", "-ffdx").ConfigureAwait(false);
        }

        private async Task CloneAsync(string folder, CancellationToken token)
        {
            var clone = new List<string> { "clone", "--quiet", "--depth", "1", "--filter=blob:none", "--no-checkout" };
            if (_onlyNewFiles) { clone.Add("--sparse"); }
            var result = await TeamGit.RunAsync(folder, _canSignIn, TransferLimit, token,
                clone.Concat(new[] { "--", _address, "." }).ToArray()).ConfigureAwait(false);
            if (!result.Ok) { throw new IOException(Explain(result)); }
            // Git accepts a repository without a commit, but then it does not know the main branch.
            var commit = await TeamGit.RunAsync(folder, false, QueryLimit, token,
                "rev-parse", "--verify", "--quiet", "HEAD").ConfigureAwait(false);
            if (!commit.Ok)
            { throw new IOException("The team repository is empty. Add a README on its web page first."); }
        }

        // Git marks its files as read-only, and Directory.Delete stops at such a file.
        private static void Delete(string folder)
        {
            foreach (string path in Directory.GetFiles(folder, "*", SearchOption.AllDirectories))
            { File.SetAttributes(path, FileAttributes.Normal); }
            Directory.Delete(folder, true);
        }

        internal async Task<string> UserNameAsync(CancellationToken token) =>
            (await TeamGit.RunAsync(Path.GetTempPath(), false, QueryLimit, token, "config", "--get",
                "user.name").ConfigureAwait(false)).Output;

        private async Task<GitResult> GitAsync(TimeSpan limit, CancellationToken token, params string[] arguments)
        {
            var result = await TeamGit.RunAsync(Folder, _canSignIn, limit, token, arguments).ConfigureAwait(false);
            return result.Ok ? result : throw new IOException(Explain(result));
        }

        internal static string Explain(GitResult result)
        {
            string error = result.Error;
            if (error.Contains("Could not resolve host") || error.Contains("Failed to connect") ||
                error.Contains("timed out"))
            { return "The team repository cannot be reached. Check the internet connection."; }
            if (NeedsSignIn(error) || error.Contains("terminal prompts disabled"))
            { return "Git is not signed in to the team repository. Open Team repositories and click Test."; }
            if (error.Contains("Repository not found") || error.Contains("returned error: 403"))
            { return "This account cannot use the team repository. Check the address and ask for access."; }
            if (error.Contains("couldn't find remote ref"))
            { return "The main branch of the team repository changed. Try again."; }
            if (error.Contains("Please tell me who you are") || error.Contains("empty ident name"))
            { return "Git does not know your name. Set user.name and user.email in Git first."; }
            // The line of the server tells more than "failed to push some refs".
            var lines = error.Split('\n').Select(text => text.Trim()).ToList();
            var line = lines.FirstOrDefault(text => text.StartsWith("remote: error:")) ??
                lines.FirstOrDefault(text => text.Contains("[remote rejected]")) ??
                lines.FirstOrDefault(text => text.StartsWith("fatal:") || text.StartsWith("error:"));
            // The address of the repository is private.
            return "Git stopped: " + Regex.Replace(line ?? "exit " + result.ExitCode, @"\w+://[^\s'""]+", "(address)");
        }

        private FileStream Lock()
        {
            Directory.CreateDirectory(Path.GetDirectoryName(Folder));
            try
            { return new FileStream(Folder + ".lock", FileMode.OpenOrCreate, FileAccess.ReadWrite, FileShare.None); }
            catch (IOException error) when (FlightLog.IsInUse(error))
            { throw new IOException("NOMAD already uses this team repository. Try again in a moment.", error); }
        }
    }
}
