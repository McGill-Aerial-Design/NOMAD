// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Runtime.CompilerServices;
using System.Security.AccessControl;
using System.Security.Principal;
using System.Threading;
using System.Threading.Tasks;
using NOMAD.MissionPlanner;
using Wpf = System.Windows.Controls;

// A flight that was not recorded, closed or sent, and a save that did not end, must give the operator a reason.
internal static partial class TeamTests
{
    private static List<Notification> _notes;

    private static bool Told(string text)
    { lock (_notes) { return _notes.Any(note => (note.Title + ": " + note.Message).Contains(text)); } }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void ErrorReports()
    {
        var failures = new List<string>();
        foreach (var test in new Action[] { PrivateText, DamagedSettings, OneSendAtATime, DeniedSend, DeniedFolder, DeniedRecordEnd,
            HeldRecordEnd, DeniedLock, HeldRecord, SentButNotSaved, NewerStateOfOtherWindow, CanceledSend, AircraftLogAtClose, SameCauseAgain, ProblemEnds, FirstProblemIsQuiet, RowsFollowTheCauses, RowsFollowTheRecords,
            FailureAfterClose, TimedOutSave, ClosedDuringSave })
        {
            var previous = NotificationService.Shared;
            _notes = new List<Notification>(); var notes = _notes;
            NewService();
            try { test(); }
            catch (Exception error) { failures.Add(test.Method.Name + ": " + error.Message); }
            finally { NotificationService.Shared = previous; }
            lock (notes)
            {
                foreach (var note in notes.Where(note => note.Message.Contains(_work)))
                { failures.Add(test.Method.Name + ": a notification has a full path: " + note.Message); }
            }
            if (!Directory.Exists(FlightLog.Root)) { continue; }
            foreach (string folder in Directory.GetDirectories(FlightLog.Root)) { Directory.Delete(folder, true); }
        }
        Check(failures.Count == 0, "Error reports:" + Environment.NewLine + string.Join(Environment.NewLine, failures));
    }

    // A new service has no memory of earlier failures, so its 30 s limit cannot hide a repeated notification.
    private static void NewService()
    {
        var notes = _notes;
        NotificationService.Shared = new NotificationService();
        NotificationService.Shared.NotificationAdded += (sender, args) => { lock (notes) { notes.Add(args.Notification); } };
    }

    private const string Title = "NOMAD flights have a problem";

    private static int Toasts(string text)
    { lock (_notes) { return _notes.Count(note => (note.Title + ": " + note.Message).Contains(text)); } }

    private static string ReadLog()
    {
        Check(Log.Flush(30000), "The log did not finish");
        return File.ReadAllText(Path.Combine(NOMADStorage.PluginsDirectory, "NOMAD", "nomad.log"));
    }

    private static void PrivateText()
    {
        string user = Environment.GetFolderPath(Environment.SpecialFolder.UserProfile), slashes = user.Replace('\\', '/');
        string linux = "/mnt/" + char.ToLowerInvariant(user[0]) + slashes.Substring(2), parent = Path.GetDirectoryName(user);
        foreach (var (text, log, note) in new[]
        {
            ("Access to the path '" + user + @"\My files\send.lock' is denied.",
                @"Access to the path '%USERPROFILE%\My files\send.lock' is denied.", "Access to the path 'send.lock' is denied."),
            ("Move '" + slashes + "/.git/item.json' and/or its folder.", "Move '%USERPROFILE%/.git/item.json' and/or its folder.",
                "Move 'item.json' and/or its folder."),
            ("fatal: Unable to create 'D:/a b/.git/index.lock': File exists.", null, "fatal: Unable to create 'index.lock': File exists."),
            (@"It's not possible to copy 'C:\a b\one.txt' to ""\\server\c\two.txt"".", null,
                @"It's not possible to copy 'one.txt' to ""two.txt""."),
            ("Copy " + user.ToUpperInvariant() + @"\one.json to " + slashes + "/two.json", @"Copy %USERPROFILE%\one.json to %USERPROFILE%/two.json", null),
            ("wslpath: " + linux + "/run: Invalid argument", "wslpath: %USERPROFILE%/run: Invalid argument", null),
            (@"Copy \\WSL$\Ubuntu" + linux.Replace('/', '\\') + @"\run: denied", @"Copy %USERPROFILE%\run: denied", null),
            ("Read " + parent + @"\PATONE~1\four.json", @"Read %USERPROFILE%\four.json", null),
            ("Read " + user + "x", null, null),
            ("fatal: cannot open '/home/pat/run/item.json'.", "fatal: cannot open '~/run/item.json'.", "fatal: cannot open 'item.json'."),
            ("mkdir: /home/pat: denied", "mkdir: ~: denied", null),
            (@"Copy \\WSL$\Ubuntu\home\pat to \\wsl.localhost\Ubuntu\home\pat\run", @"Copy ~ to ~\run", null),
            ("Use https://github.com/home/repository and 1/2.", null, null), (null, "", null),
        })
        {
            string expected = log ?? text;
            Check(ErrorText.WithoutUser(text) == expected, "The log text is wrong: " + ErrorText.WithoutUser(text));
            Check(ErrorText.WithoutFolders(text) == (note ?? expected), "The text is wrong: " + ErrorText.WithoutFolders(text));
        }
        // An exception on the thread of the log ends the program.
        Log.Info(null); Log.Error("Private fixture", new IOException(user + @"\one.json"));
        Check(ReadLog().Contains(@"Private fixture: System.IO.IOException: %USERPROFILE%\one.json"), "The log has the name of the user");
        string git = TeamRepository.Explain(new GitResult { ExitCode = 128, Error = "fatal: unable to access 'https://github.com/team/secret/': error: 500" });
        Check(git == "Git stopped: fatal: unable to access '(address)': error: 500", "A Git error has the address of the repository: " + git);
    }

    private static void DamagedSettings()
    {
        string path = Path.Combine(NOMADStorage.PluginsDirectory, "nomad_team.json"), before = File.ReadAllText(path);
        try
        {
            File.WriteAllText(path, "{");
            try { TeamSettings.Load(); throw new InvalidOperationException("Damaged settings were read"); }
            catch (InvalidDataException error)
            { Check(error.Message.Contains("Delete nomad_team.json") && !error.Message.Contains(_work), error.Message); }
        }
        finally { File.WriteAllText(path, before); }
    }

    private static void OneSendAtATime()
    {
        var first = Wait(FlightLog.OwnAsync(CancellationToken.None));
        var second = FlightLog.OwnAsync(CancellationToken.None);
        Check(!second.IsCompleted, "Two windows used the flight files at the same time");
        first.Dispose(); Wait(second).Dispose();
    }

    // A folder with the name of the lock file: Windows denies each access, and that does not end by itself.
    private static void DeniedSend()
    {
        string remote = NewRemote(), log = LogFile("denied.tlog"), blocked = Path.Combine(FlightLog.Root, "send.lock");
        using (var logs = new FlightLogs("test", canSignIn => Computer(remote, "denied", onlyNewFiles: true)))
        {
            for (int second = 0; second <= 60; second++) { logs.Update(Sample(second, second <= 40, log: log), Aircraft()); }
            Directory.CreateDirectory(blocked);
            Closed(logs, 61); Closed(logs, 67);
            Check(FlightLog.List().Single().State == FlightState.Waiting && logs.SendProblem.Contains("send.lock") &&
                Told(Title + ": Access to the path 'send.lock'"), "A denied send was hidden: " + logs.SendProblem);
            Closed(logs, 67 + 601);
            lock (_notes) { Check(_notes.Count == 1, "One cause gave " + _notes.Count + " notifications"); }
            string text = ReadLog();
            Check(text.Contains("Flights were not sent: System.UnauthorizedAccessException") && text.Contains("   at NOMAD.MissionPlanner.FlightLog"),
                "The log does not have the full error");
            using (var form = new FlightsForm(logs))
            {
                ShowHidden(form);
                var status = Field<Wpf.TextBlock>(form, "_status");
                Until(() => status.Text.Contains("did not send the flights"), "The window hides the reason: " + status.Text);
                form.Close();
            }
            Directory.Delete(blocked);
            Closed(logs, 67 + 1300);
            Check(FlightLog.List().Single().State == FlightState.Sent && logs.SendProblem == "", "The flight was not sent later: " + logs.SendProblem);
        }
    }

    // Windows denies each new file in the folder of a flight, so NOMAD cannot save that the first send failed.
    private static void DeniedFolder()
    {
        string remote = NewRemote(), log = LogFile("folder.tlog");
        using (var logs = new FlightLogs("test", canSignIn => Computer(remote, "folder", onlyNewFiles: true)))
        {
            for (int second = 0; second <= 60; second++) { logs.Update(Sample(second, second <= 40, log: log), Aircraft()); }
            string folder = FlightLog.List().Single().Folder;
            var deny = new FileSystemAccessRule(WindowsIdentity.GetCurrent().User, FileSystemRights.CreateFiles, AccessControlType.Deny);
            var access = Directory.GetAccessControl(folder); access.AddAccessRule(deny); Directory.SetAccessControl(folder, access);
            try
            {
                Closed(logs, 61); Closed(logs, 67);
                Check(Toasts(Title) == 1 && Told("cannot save this state"), "A flight that waits forever gave " +
                    Toasts(Title) + " notifications, not 1");
                int tries = 0; logs.Changed += () => tries++;
                Closed(logs, 67 + 601);
                Check(tries > 0 && FlightLog.List().Single().State == FlightState.Waiting, "The second send did not run");
                Check(Toasts(Title) == 1, "The second send told the same cause again");
            }
            finally
            { access = Directory.GetAccessControl(folder); access.RemoveAccessRule(deny); Directory.SetAccessControl(folder, access); }
            Closed(logs, 67 + 1300);
            Check(FlightLog.List().Single().State == FlightState.Sent, "The flight was not sent later: " + FlightLog.List().Single().Message);
        }
    }

    // Mission Planner stopped during a flight.
    private static string StoppedFlight(int from)
    {
        var recorder = new FlightRecorder(); Fly(recorder, from, from + 40);
        string folder = recorder.Flight.Folder; recorder.Dispose(); return folder;
    }

    // Mission Planner stopped during two flights, and Windows denies the write of the first record.
    private static void DeniedRecordEnd()
    {
        string remote = NewRemote(), bad = StoppedFlight(0), name = Path.GetFileName(bad), file = Path.Combine(bad, FlightLog.ItemFile);
        StoppedFlight(1000);
        File.SetAttributes(file, FileAttributes.ReadOnly);
        using (var logs = new FlightLogs("test", canSignIn => Computer(remote, "end", onlyNewFiles: true)))
        {
            try
            {
                Closed(logs, 5000);
                var states = FlightLog.List().Select(item => item.State).ToArray();
                Check(states[0] == FlightState.Waiting && states[1] == FlightState.Recording, "The states are " + string.Join(", ", states));
                Check(Toasts(name) == 1 && HasRow(name), "A flight that stays \"In flight\" gave " + Toasts(name) + " notifications, not 1");
                Closed(logs, 5006);
                Check(Toasts(name) == 1, "The next send told the same record again");
                Check(ShownStates()[1].StartsWith("NOMAD cannot close this record: "), "The window hides the reason: " + ShownStates()[1]);
            }
            finally { File.SetAttributes(file, FileAttributes.Normal); }
            Closed(logs, 5700);
            Check(FlightLog.List().All(item => item.State == FlightState.Sent), "The record did not close later");
            Check(!HasRow(name), "The row of the record stays after its end was saved");
        }
    }

    // The same, but a different program reads the record. NOMAD must not take that for a window that records.
    private static void HeldRecordEnd()
    {
        string folder = StoppedFlight(0), name = Path.GetFileName(folder);
        using (var logs = new FlightLogs("test", canSignIn => null))
        {
            using (new FileStream(Path.Combine(folder, FlightLog.ItemFile), FileMode.Open, FileAccess.Read, FileShare.Read))
            {
                Closed(logs, 60);
                Check(FlightLog.List().Single().State == FlightState.Recording, "The test does not stop the save");
                Check(Toasts(name) == 1 && HasRow(name), "A record that a program holds stays \"In flight\" with no reason");
            }
            // It is too soon for a send, but the row must end.
            Closed(logs, 66);
            Check(FlightLog.List().Single().State == FlightState.Waiting && !HasRow(name), "The record did not close later, or its row stays");
        }
    }

    // The state column of the flight window, with the newest flight first.
    private static string[] ShownStates()
    {
        int count = FlightLog.List().Count;
        using (var logs = new FlightLogs("test", canSignIn => null))
        using (var form = new FlightsForm(logs))
        {
            ShowHidden(form);
            var list = Field<Wpf.DataGrid>(form, "_list");
            Until(() => list.Items.Count == count, "The window does not show the flights");
            var states = list.Items.Cast<string[]>().Select(row => row[3]).ToArray();
            form.Close();
            return states;
        }
    }

    // Two flights, from 0 s and from 100 s. The records close at 151 s.
    private static List<FlightItem> TwoFlights(FlightLogs logs, string log)
    {
        foreach (int start in new[] { 0, 100 })
        {
            for (int second = start; second <= start + 60; second++)
            { logs.Update(Sample(second, second <= start + 40, log: log), Aircraft()); }
        }
        var flights = FlightLog.List();
        Check(flights.Count == 2 && flights.All(item => item.State == FlightState.Waiting), "The test does not have two flights that wait");
        return flights;
    }

    private static void Closed(FlightLogs logs, double second)
    {
        logs.Update(new FlightSample { Now = Noon.AddSeconds(second) }, Aircraft());
        Check(logs.Sending.Wait(60000), "The send did not end");
    }

    private static bool HasRow(string text) => NotificationService.Shared.Notifications.Any(note => (note.Title + ": " + note.Message).Contains(text));

    // Windows denies the access to the lock file of a flight. First a window with other rights can record it.
    private static void DeniedLock()
    {
        string remote = NewRemote();
        using (var logs = new FlightLogs("test", canSignIn => Computer(remote, "lock", onlyNewFiles: true)))
        {
            TwoFlights(logs, LogFile("lock.tlog"));
            string folder = StoppedFlight(-1000), name = Path.GetFileName(folder);
            string file = Path.Combine(folder, FlightLog.LockFile), record = Path.Combine(folder, FlightLog.ItemFile);
            File.WriteAllText(file, ""); File.SetAttributes(file, FileAttributes.ReadOnly);
            Func<string> states = () => string.Join(" ", FlightLog.List().Select(item => item.State));
            try
            {
                Closed(logs, 161); Closed(logs, 167);
                Check(states() == "Waiting Waiting Recording", "NOMAD sent or closed a flight while a window with other rights can record: " + states());
                Check(Toasts(name) == 0 && !HasRow(name), "A window that records gave a notification");
                File.SetAttributes(file, FileAttributes.Normal);
                foreach (string path in new[] { file, record }) { File.SetLastWriteTimeUtc(path, DateTime.UtcNow.AddMinutes(-3)); }
                File.SetAttributes(file, FileAttributes.ReadOnly);
                Closed(logs, 768);
                Check(states() == "Sent Sent Recording", "An old lock file stopped the other flights, or NOMAD closed its flight: " + states());
                Check(Toasts(name) == 1 && HasRow(name), "The lock file gave " + Toasts(name) + " notifications, not 1");
            }
            finally { File.SetAttributes(file, FileAttributes.Normal); }
            Closed(logs, 1400);
            Check(states() == "Sent Sent Sent" && !HasRow(name), "The flight was not sent later, or its row stays: " + states());
        }
    }

    // The team gets the older flight, but Windows denies the write of its record.
    private static void SentButNotSaved()
    {
        const string title = "Sent. NOMAD cannot save this state";
        string remote = NewRemote(); bool offline = false;
        using (var logs = new FlightLogs("test", canSignIn => offline ? Refusing("No internet") : Computer(remote, "unsaved", onlyNewFiles: true)))
        {
            var flights = TwoFlights(logs, LogFile("unsaved.tlog"));
            string file = Path.Combine(flights[1].Folder, FlightLog.ItemFile);
            File.SetAttributes(file, FileAttributes.ReadOnly);
            try
            {
                Closed(logs, 161); Closed(logs, 167);
                Check(Files(remote).Contains(flights[1].Record.Id), "The test did not send the older flight");
                Check(FlightLog.Load(flights[0].Folder).State == FlightState.Sent, "A state that was not saved stopped the newer flight");
                string only = Path.GetFileName(flights[1].Folder) + ": " + title;
                Func<bool> alone = () => NotificationService.Shared.Notifications.Single().Message.StartsWith(only);
                Check(Toasts(title) == 1 && alone(), "The notification of a sent flight is wrong");
                Check(ShownStates()[1].StartsWith(title), "The window says that a sent flight waits: " + ShownStates()[1]);
                // The next sends need only the record of this flight.
                offline = true; Closed(logs, 768);
                Check(alone(), "Without internet, a sent flight waits again");
                offline = false;
                using (new FileStream(Path.Combine(flights[1].Folder, FlightLog.ProfileFile), FileMode.Open, FileAccess.Read, FileShare.None))
                { Closed(logs, 1400); Closed(logs, 2100); }
                Check(alone(), "With a locked file, a sent flight waits again");
                Check(Toasts(title) == 1 && HasRow(title), "The same problem gave " + Toasts(title) + " notifications, not 1");
            }
            finally { File.SetAttributes(file, FileAttributes.Normal); }
            offline = true; Closed(logs, 2800);
            Check(FlightLog.List().All(item => item.State == FlightState.Sent) && !HasRow(title), "The state was not saved later, or its row stays");
        }
    }

    // This window could not save "Sent". Then a second window adds an aircraft log, so the flight must go to the team again.
    private static void NewerStateOfOtherWindow()
    {
        string remote = NewRemote(), bin = Path.Combine(_work, "00000014.BIN");
        File.WriteAllBytes(bin, new byte[100]);
        using (var logs = new FlightLogs("test", canSignIn => Computer(remote, "newer", onlyNewFiles: true)))
        using (var other = new FlightLogs("test", canSignIn => null))
        {
            var flight = TwoFlights(logs, LogFile("newer.tlog"))[1];
            string file = Path.Combine(flight.Folder, FlightLog.ItemFile);
            File.SetAttributes(file, FileAttributes.ReadOnly);
            try { Closed(logs, 161); Closed(logs, 167); }
            finally { File.SetAttributes(file, FileAttributes.Normal); }
            // Each window is its own program with its own table. Here is one program, so the entry of the first window comes back.
            var table = (System.Collections.IDictionary)typeof(FlightLog).GetField("Unsaved",
                System.Reflection.BindingFlags.Static | System.Reflection.BindingFlags.NonPublic).GetValue(null);
            object entry = table[flight.Folder];
            Check(entry != null, "The first window saved the state");
            other.AddAircraftLogAsync(flight, bin).GetAwaiter().GetResult();
            table[flight.Folder] = entry;
            Closed(logs, 768);
            Check(Files(remote).Contains("aircraft-log-00000014.BIN") && FlightLog.Load(flight.Folder).State == FlightState.Sent,
                "The aircraft log of the second window did not go to the team");
        }
    }

    // The operator connects before a send tries the flight that failed last time. The problem is still there.
    private static void CanceledSend()
    {
        string remote = NewRemote(); bool connect = false; FlightLogs logs = null;
        using (logs = new FlightLogs("test", canSignIn =>
        {
            if (!connect) { return Refusing("Cause X"); }
            logs.Update(Sample(768, false), Aircraft());
            return Computer(remote, "canceled", onlyNewFiles: true);
        }))
        {
            TwoFlights(logs, LogFile("canceled.tlog"));
            Closed(logs, 161); Closed(logs, 167);
            Check(HasRow("Cause X"), "The first send has no problem");
            connect = true; Closed(logs, 768);
            Check(FlightLog.List().All(item => item.State == FlightState.Waiting), "The connection did not stop the send");
            Check(HasRow("Cause X"), "The row went away, but the flight still waits with its problem");
        }
    }

    // The settings change, or NOMAD closes, while an aircraft log waits for the send of a different window.
    private static void AircraftLogAtClose()
    {
        var recorder = new FlightRecorder(); Fly(recorder, 0, 40); recorder.Finish("Test");
        using (Wait(FlightLog.OwnAsync(CancellationToken.None)))
        {
            const string text = "NOMAD did not add the aircraft log, because the settings changed. Add it again.";
            foreach (bool open in new[] { true, false })
            {
                var logs = new FlightLogs("test", canSignIn => null);
                using (var form = new FlightsForm(logs))
                {
                    ShowHidden(form);
                    Until(() => Field<Wpf.DataGrid>(form, "_list").Items.Count == 1, "The window does not show the flight");
                    var add = (Task)typeof(FlightsForm).GetMethod("AddLog", Hidden).Invoke(form,
                        new object[] { FlightLog.List().Single(), Path.Combine(_work, "none.BIN") });
                    Check(!add.IsCompleted, "The aircraft log did not wait");
                    if (!open) { form.Close(); }
                    logs.Dispose();
                    Until(() => add.IsCompleted, "The aircraft log waits after the end");
                    Check(add.Status == TaskStatus.RanToCompletion && Toasts("failed") == 0, "The end is an error of the aircraft log: " + add.Status);
                    Check(open ? Field<Wpf.TextBlock>(form, "_status").Text == text : Told("Add aircraft log: " + text),
                        "The operator does not know that NOMAD did not add the log. Window open: " + open);
                    form.Close();
                }
            }
        }
    }

    private static TeamRepository Refusing(string cause) => new TeamRepository("https://no-such-host.invalid/a/b",
        Path.Combine(_work, "refusing"), false, true, token => throw new IOException(cause));

    // Mission Planner possibly still moves its log, so the first problem gives a row but no toast.
    private static void FirstProblemIsQuiet()
    {
        string remote = NewRemote();
        using (var logs = new FlightLogs("test", canSignIn => Computer(remote, "quiet", onlyNewFiles: true)))
        {
            var flights = TwoFlights(logs, LogFile("quiet.tlog"));
            using (new FileStream(Path.Combine(flights[1].Folder, FlightLog.ProfileFile), FileMode.Open, FileAccess.Read, FileShare.None))
            {
                Closed(logs, 161); Closed(logs, 167);
                Check(HasRow(FlightLog.ProfileFile) && Toasts(FlightLog.ProfileFile) == 0, "The first problem has no row, or it gave a toast");
                Closed(logs, 768);
                Check(HasRow(FlightLog.ProfileFile) && Toasts(FlightLog.ProfileFile) == 1, "The second problem gave " + Toasts(FlightLog.ProfileFile) + " toasts, not 1");
            }
        }
    }

    private static void RowsFollowTheCauses()
    {
        string remote = NewRemote(), cause = "Cause X";
        using (var logs = new FlightLogs("test", canSignIn => cause == null ? Computer(remote, "causes", onlyNewFiles: true) : Refusing(cause)))
        {
            var flights = TwoFlights(logs, LogFile("causes.tlog"));
            Closed(logs, 161); Closed(logs, 167);
            Check(HasRow("Cause X"), "The row does not have the first cause");
            cause = "Cause Y"; Closed(logs, 768);
            Check(HasRow("Cause Y") && !HasRow("Cause X"), "The row does not have the second cause only");
            cause = "Cause X"; Closed(logs, 1400);
            Check(HasRow("Cause X") && !HasRow("Cause Y"), "The first cause came back, and the row has the second one");
            Check(Toasts("Cause X") == 1, "A cause that the operator knows gave " + Toasts("Cause X") + " toasts");
            // Now each flight has its own problem, and one of the two ends.
            cause = null; string extra = Path.Combine(flights[0].Folder, "extra.zip"); File.WriteAllText(extra, "");
            var held = new FileStream(extra, FileMode.Open, FileAccess.Read, FileShare.None);
            using (new FileStream(Path.Combine(flights[1].Folder, FlightLog.ProfileFile), FileMode.Open, FileAccess.Read, FileShare.None))
            using (held)
            {
                Closed(logs, 2100);
                Check(HasRow("extra.zip") && HasRow(FlightLog.ProfileFile) && !HasRow("Cause X"), "The row does not have both causes");
                held.Dispose(); Closed(logs, 2800);
                Check(HasRow(FlightLog.ProfileFile) && !HasRow("extra.zip"), "The row has a cause that ended");
            }
            Closed(logs, 3500);
            Check(FlightLog.List().All(item => item.State == FlightState.Sent) && !HasRow(Title), "The row stays after the send");
        }
    }

    // A different program holds the records. The window is not open, so only a notification can name them.
    private static void RowsFollowTheRecords()
    {
        string remote = NewRemote();
        using (var logs = new FlightLogs("test", canSignIn => Computer(remote, "records", onlyNewFiles: true)))
        {
            var flights = TwoFlights(logs, LogFile("records.tlog"));
            string first = Path.GetFileName(flights[1].Folder), second = Path.GetFileName(flights[0].Folder);
            var held = new FileStream(Path.Combine(flights[1].Folder, FlightLog.ItemFile), FileMode.Open, FileAccess.Read, FileShare.None);
            using (new FileStream(Path.Combine(flights[0].Folder, FlightLog.ItemFile), FileMode.Open, FileAccess.Read, FileShare.None))
            using (held)
            {
                Closed(logs, 161); Closed(logs, 167);
                Check(HasRow(first) && HasRow(second), "The row does not name both records");
                held.Dispose(); Closed(logs, 768);
                Check(HasRow(second) && !HasRow(first), "The row names a record that NOMAD can read again");
                Check(FlightLog.Load(flights[1].Folder).State == FlightState.Sent, "A record that NOMAD cannot read stopped the good flight");
                Check(Toasts(second) == 1, "The same record gave " + Toasts(second) + " notifications, not 1");
            }
            Closed(logs, 1400);
            Check(FlightLog.List().All(item => item.State == FlightState.Sent) && !HasRow(second), "The row stays after the send");
        }
    }

    // The internet fails, comes back and fails again. A different program holds a file of one flight in the good send.
    private static void SameCauseAgain()
    {
        string remote = NewRemote(); bool offline = true;
        using (var logs = new FlightLogs("test", canSignIn => offline
            ? new TeamRepository("https://no-such-host.invalid/a/b", Path.Combine(_work, "again"), false, true, null)
            : Computer(remote, "again", onlyNewFiles: true)))
        {
            var flights = TwoFlights(logs, LogFile("again.tlog"));
            Closed(logs, 161); Closed(logs, 167);
            Check(Toasts("cannot be reached") == 1, "The first failure gave " + Toasts("cannot be reached") + " notifications, not 1");
            offline = false;
            using (new FileStream(Path.Combine(flights[1].Folder, FlightLog.ProfileFile), FileMode.Open, FileAccess.Read, FileShare.None))
            { Closed(logs, 768); }
            Check(FlightLog.Load(flights[0].Folder).State == FlightState.Sent && FlightLog.Load(flights[1].Folder).State == FlightState.Waiting,
                "The test does not have one sent flight and one that waits");
            offline = true; Closed(logs, 1400);
            Check(Toasts("cannot be reached") == 2, "A cause that came back gave no notification");
            Check(HasRow(Title), "The test has no notification to remove");
            offline = false; Closed(logs, 2100);
            Check(FlightLog.List().All(item => item.State == FlightState.Sent), "The flight was not sent later");
            Check(!HasRow(Title), "The notification of a flight that waits stays after the send");
        }
    }

    // The open window must remove the reason of a send that failed, also when no flight waits any more.
    private static void ProblemEnds()
    {
        string blocked = Path.Combine(FlightLog.Root, "send.lock"); Directory.CreateDirectory(blocked);
        using (var logs = new FlightLogs("test", canSignIn => null))
        {
            Closed(logs, 0); Closed(logs, 6);
            Check(logs.SendProblem != "", "The test did not stop the send");
            Directory.Delete(blocked);
            // The next send stops early, because a second window records.
            using (var other = new FlightRecorder())
            {
                Fly(other, 0, 10); Closed(logs, 607);
                Check(logs.SendProblem == "" && !HasRow("send.lock"), "The problem stays after a send that waits: " + logs.SendProblem);
            }
            Directory.Delete(FlightLog.List().Single().Folder, true); Directory.CreateDirectory(blocked);
            Closed(logs, 1208); Check(logs.SendProblem != "", "The test did not stop the send again");
            Directory.Delete(blocked);
            int changes = 0; logs.Changed += () => changes++;
            Closed(logs, 1809);
            Check(logs.SendProblem == "" && changes > 0, "The window does not know that the problem ended: " + logs.SendProblem);
        }
    }

    // A different program holds the record of a flight: the window names it, and it takes no aircraft log.
    private static void HeldRecord()
    {
        var recorder = new FlightRecorder(); Fly(recorder, 0, 40); recorder.Finish("Test");
        var flight = FlightLog.List().Single();
        string file = Path.Combine(flight.Folder, FlightLog.ItemFile), bin = Path.Combine(_work, "00000013.BIN");
        File.WriteAllBytes(bin, new byte[100]);
        using (var logs = new FlightLogs("test", canSignIn => null))
        {
            using (new FileStream(file, FileMode.Open, FileAccess.Read, FileShare.None))
            using (var form = new FlightsForm(logs))
            {
                Throws<IOException>(() => logs.AddAircraftLogAsync(flight, bin).GetAwaiter().GetResult(), "another process");
                ShowHidden(form);
                var status = Field<Wpf.TextBlock>(form, "_status");
                Until(() => status.Text.Contains("cannot read these flight records") && status.Text.Contains(Path.GetFileName(flight.Folder)),
                    "The window hides a flight: " + status.Text);
                Check(!status.Text.Contains("No flights yet") && !status.Text.Contains(_work), "The window text is wrong: " + status.Text);
                form.Close();
            }
            File.WriteAllText(file, "{");
            logs.AddAircraftLogAsync(flight, bin).GetAwaiter().GetResult();
            Check(FlightLog.Load(flight.Folder).State == FlightState.Waiting, "A damaged record does not take an aircraft log");
        }
    }

    // A large aircraft log takes minutes, and the operator closes the window before the end.
    private static void FailureAfterClose()
    {
        var work = new TaskCompletionSource<bool>();
        using (var logs = new FlightLogs("test", canSignIn => null))
        using (var form = new FlightsForm(logs))
        {
            ShowHidden(form);
            typeof(FlightsForm).GetMethod("Run", Hidden).Invoke(form,
                new object[] { "Add aircraft log", "Compressing…", (Func<Task>)(() => work.Task) });
            form.Close();
        }
        work.SetException(new IOException("This log is larger than 95 MB."));
        Until(() => Told("Add aircraft log failed: This log is larger"), "A log that was not added gave no reason");
    }

    private static TeamAircraftForm SavingForm(string name, Func<CancellationToken, Task> requirePrivate)
    {
        string remote = NewRemote();
        var repository = new TeamRepository("file:///" + remote.Replace('\\', '/'), Path.Combine(_work, name), false, false, requirePrivate);
        var form = new TeamAircraftForm(new NOMADProfiles(Aircraft()), new TeamSettings(), repository, null, "");
        ShowHidden(form);
        var save = Field<Wpf.Button>(form, "_save");
        Until(() => save.IsEnabled, "The window did not read the team repository: " + Field<Wpf.TextBlock>(form, "_status").Text);
        Field<Wpf.TextBox>(form, "_reason").Text = "Fixture"; Click(save);
        return form;
    }

    // A timeout can arrive as a cancellation, and the operator did not close the window.
    private static void TimedOutSave()
    {
        using (var form = SavingForm("timeout", token => Task.Delay(-1, new CancellationToken(true))))
        {
            var status = Field<Wpf.TextBlock>(form, "_status");
            Until(() => status.Text != "Saving…" && Field<Wpf.Button>(form, "_save").IsEnabled, "A save that timed out stays busy");
            Check(status.Text != "" && !status.Text.StartsWith("Saved"), "A save that timed out gave no reason: " + status.Text);
            form.Close();
        }
    }

    private static void ClosedDuringSave()
    {
        bool started = false;
        using (var form = SavingForm("closed", token => { Volatile.Write(ref started, true); return Task.Delay(-1, token); }))
        {
            Until(() => Volatile.Read(ref started), "The save did not start");
            form.Close();
            Until(() => Told("Save to team failed: The window closed before the end."), "The operator does not know that the save stopped");
        }
    }
}
