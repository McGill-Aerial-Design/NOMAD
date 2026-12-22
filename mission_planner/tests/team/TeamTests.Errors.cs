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
            HeldRecordEnd, DeniedLock, UnreadableRecord, SendBesideUnreadable, SentButNotSaved, SameCauseAgain, ProblemEnds, LogForHeldRecord,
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

    private static int Toasts(string text)
    { lock (_notes) { return _notes.Count(note => (note.Title + ": " + note.Message).Contains(text)); } }

    private static string ReadLog()
    {
        Check(Log.Flush(30000), "The log did not finish");
        return File.ReadAllText(Path.Combine(NOMADStorage.PluginsDirectory, "NOMAD", "nomad.log"));
    }

    private static void PrivateText()
    {
        foreach (var (text, expected) in new[]
        {
            (@"Access to the path 'C:\Users\Pat O'Neil\My files\send.lock' is denied.", "Access to the path 'send.lock' is denied."),
            ("fatal: Unable to create 'D:/Users/pat/.git/index.lock': File exists.", "fatal: Unable to create 'index.lock': File exists."),
            (@"The file \\server\users\pat\item.json is in use.", "The file item.json is in use."),
            (@"Move 'C:\Users\pat\item.json' and/or its folder.", "Move 'item.json' and/or its folder."),
            (@"Move C:\Users\pat\item.json and/or its folder.", "Move item.json and/or its folder."),
            ("wslpath: /mnt/c/Users/pat/run: Invalid argument", "wslpath: run: Invalid argument"),
            ("Use https://github.com/team/repository and 1/2.", "Use https://github.com/team/repository and 1/2."),
        }) { Check(ErrorText.WithoutFolders(text) == expected, "The text is wrong: " + ErrorText.WithoutFolders(text)); }
        string user = Environment.GetFolderPath(Environment.SpecialFolder.UserProfile);
        Check(ErrorText.WithoutFolders("Move '" + user + "/.git/item.json' and/or its folder.") == "Move 'item.json' and/or its folder.",
            "The folder of the user stays: " + ErrorText.WithoutFolders("Move '" + user + "/.git/item.json' and/or its folder."));
        string linux = "/mnt/" + char.ToLowerInvariant(user[0]) + user.Substring(2).Replace('\\', '/');
        Log.Error("Private fixture", new IOException(user.ToUpperInvariant() + @"\one.json " + user.Replace('\\', '/') +
            "/two.json " + linux + "/three.json " + Path.GetDirectoryName(user) + @"\PATONE~1\four.json"));
        string line = ReadLog().Split('\n').Single(item => item.Contains("Private fixture"));
        Check(line.Contains(@"%USERPROFILE%\one.json %USERPROFILE%/two.json %USERPROFILE%/three.json %USERPROFILE%\four.json"), "The log has the name of the user: " + line);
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
            Action<double> closed = second =>
            {
                logs.Update(new FlightSample { Now = Noon.AddSeconds(second) }, Aircraft());
                Check(logs.Sending.Wait(30000), "A send that Windows denies did not end");
            };
            for (int second = 0; second <= 60; second++) { logs.Update(Sample(second, second <= 40, log: log), Aircraft()); }
            Directory.CreateDirectory(blocked);
            closed(61); closed(67);
            Check(FlightLog.List().Single().State == FlightState.Waiting && logs.SendProblem.Contains("send.lock") &&
                Told("Flights wait on this computer: Access to the path 'send.lock'"), "A denied send was hidden: " + logs.SendProblem);
            closed(67 + 601);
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
            closed(67 + 1300);
            Check(FlightLog.List().Single().State == FlightState.Sent && logs.SendProblem == "", "The flight was not sent later: " + logs.SendProblem);
        }
    }

    // Windows denies each new file in the folder of a flight, so NOMAD cannot save that the first send failed.
    private static void DeniedFolder()
    {
        string remote = NewRemote(), log = LogFile("folder.tlog");
        using (var logs = new FlightLogs("test", canSignIn => Computer(remote, "folder", onlyNewFiles: true)))
        {
            Action<double> closed = second =>
            { logs.Update(new FlightSample { Now = Noon.AddSeconds(second) }, Aircraft()); Wait(logs.Sending.ContinueWith(task => 0)); };
            for (int second = 0; second <= 60; second++) { logs.Update(Sample(second, second <= 40, log: log), Aircraft()); }
            string folder = FlightLog.List().Single().Folder;
            var deny = new FileSystemAccessRule(WindowsIdentity.GetCurrent().User, FileSystemRights.CreateFiles, AccessControlType.Deny);
            var access = Directory.GetAccessControl(folder); access.AddAccessRule(deny); Directory.SetAccessControl(folder, access);
            try
            {
                closed(61); closed(67);
                Check(Toasts("Flights wait on this computer") == 1 && Told("cannot save the state"), "A flight that waits forever gave " +
                    Toasts("Flights wait on this computer") + " notifications, not 1");
                int tries = 0; logs.Changed += () => tries++;
                closed(67 + 601);
                Check(tries > 0 && FlightLog.List().Single().State == FlightState.Waiting, "The second send did not run");
                Check(Toasts("Flights wait on this computer") == 1, "The second send told the same cause again");
            }
            finally
            { access = Directory.GetAccessControl(folder); access.RemoveAccessRule(deny); Directory.SetAccessControl(folder, access); }
            closed(67 + 1300);
            Check(FlightLog.List().Single().State == FlightState.Sent, "The flight was not sent later: " + FlightLog.List().Single().Message);
        }
    }

    // Mission Planner stopped during two flights, and Windows denies the write of the first record.
    private static void DeniedRecordEnd()
    {
        for (int start = 0; start <= 1000; start += 1000)
        { var recorder = new FlightRecorder(); Fly(recorder, start, start + 40); recorder.Dispose(); }
        var bad = FlightLog.List().Last(); string file = Path.Combine(bad.Folder, FlightLog.ItemFile);
        File.SetAttributes(file, FileAttributes.ReadOnly);
        try
        {
            FlightRecorder.CloseUnfinished();
            var states = FlightLog.List().Select(item => item.State).ToArray();
            Check(states[0] == FlightState.Waiting && states[1] == FlightState.Recording, "The states are " + string.Join(", ", states));
            Check(Told("End of flight record " + Path.GetFileName(bad.Folder) + " failed"), "A flight that stays \"In flight\" gave no reason");
            NewService();
            FlightRecorder.CloseUnfinished();
            Check(Toasts("End of flight record") == 1, "The next send told the same record again");
            Check(ShownStates()[1].StartsWith("The flight ended, but NOMAD cannot save this."), "The window hides the reason: " + ShownStates()[1]);
        }
        finally { File.SetAttributes(file, FileAttributes.Normal); }
        FlightRecorder.CloseUnfinished();
        Check(FlightLog.List().All(item => item.State == FlightState.Waiting), "The record did not close later");
    }

    // The same, but a different program reads the record. NOMAD must not take that for a window that records.
    private static void HeldRecordEnd()
    {
        var recorder = new FlightRecorder(); Fly(recorder, 0, 40); recorder.Dispose();
        string folder = FlightLog.List().Single().Folder;
        using (new FileStream(Path.Combine(folder, FlightLog.ItemFile), FileMode.Open, FileAccess.Read, FileShare.Read))
        {
            FlightRecorder.CloseUnfinished();
            Check(FlightLog.List().Single().State == FlightState.Recording, "The test does not stop the save");
            Check(Told("End of flight record " + Path.GetFileName(folder) + " failed"), "A record that a program holds stays \"In flight\" with no reason");
        }
        FlightRecorder.CloseUnfinished();
        Check(FlightLog.List().Single().State == FlightState.Waiting, "The record did not close later");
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

    private static bool HasRow(string title) => NotificationService.Shared.Notifications.Any(note => note.Title == title);

    // A lock file without an owner that Windows does not let NOMAD open or delete.
    private static void DeniedLock()
    {
        string remote = NewRemote();
        using (var logs = new FlightLogs("test", canSignIn => Computer(remote, "lock", onlyNewFiles: true)))
        {
            string file = Path.Combine(TwoFlights(logs, LogFile("lock.tlog"))[1].Folder, FlightLog.LockFile);
            File.WriteAllText(file, ""); File.SetAttributes(file, FileAttributes.ReadOnly);
            try
            {
                Closed(logs, 161); Closed(logs, 167); Closed(logs, 768);
                Check(FlightLog.List().All(item => item.State == FlightState.Sent), "One lock file stopped all flights: " + logs.SendProblem);
                Check(Toasts("Lock of flight record") == 1, "The lock file gave " + Toasts("Lock of flight record") + " notifications, not 1");
            }
            finally { File.SetAttributes(file, FileAttributes.Normal); }
        }
    }

    // The team gets the older flight, but Windows denies the write of its record.
    private static void SentButNotSaved()
    {
        const string title = "A flight was sent, but its state was not saved";
        string remote = NewRemote();
        using (var logs = new FlightLogs("test", canSignIn => Computer(remote, "unsaved", onlyNewFiles: true)))
        {
            var flights = TwoFlights(logs, LogFile("unsaved.tlog"));
            string file = Path.Combine(flights[1].Folder, FlightLog.ItemFile);
            File.SetAttributes(file, FileAttributes.ReadOnly);
            try
            {
                Closed(logs, 161); Closed(logs, 167);
                Check(Files(remote).Contains(flights[1].Record.Id), "The test did not send the older flight");
                Check(FlightLog.Load(flights[0].Folder).State == FlightState.Sent, "A state that was not saved stopped the newer flight");
                Check(Toasts(title) == 1 && !Told("Flights wait on this computer"), "The notification of a sent flight is wrong");
                Check(ShownStates()[1].StartsWith("Sent, but its state was not saved."), "The window says that a sent flight waits: " + ShownStates()[1]);
                string commits = Git(remote, "rev-list", "--count", "main");
                Closed(logs, 768);
                Check(Toasts(title) == 1 && Git(remote, "rev-list", "--count", "main") == commits, "The next send told or sent the same flight again");
            }
            finally { File.SetAttributes(file, FileAttributes.Normal); }
            Closed(logs, 1400);
            Check(FlightLog.List().All(item => item.State == FlightState.Sent) && !HasRow(title), "The state was not saved later, or its notification stays");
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
            Check(HasRow("Flights wait on this computer"), "The test has no notification to remove");
            offline = false; Closed(logs, 2100);
            Check(FlightLog.List().All(item => item.State == FlightState.Sent), "The flight was not sent later");
            Check(!HasRow("Flights wait on this computer"), "The notification of a flight that waits stays after the send");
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
            int changes = 0; logs.Changed += () => changes++;
            Closed(logs, 607);
            Check(logs.SendProblem == "" && changes > 0, "The window does not know that the problem ended: " + logs.SendProblem);
        }
    }

    private static void LogForHeldRecord()
    {
        var recorder = new FlightRecorder(); Fly(recorder, 0, 40); recorder.Finish("Test");
        var flight = FlightLog.List().Single();
        string file = Path.Combine(flight.Folder, FlightLog.ItemFile), bin = Path.Combine(_work, "00000013.BIN");
        File.WriteAllBytes(bin, new byte[100]);
        using (var logs = new FlightLogs("test", canSignIn => null))
        {
            using (new FileStream(file, FileMode.Open, FileAccess.Read, FileShare.None))
            { Throws<IOException>(() => logs.AddAircraftLogAsync(flight, bin).GetAwaiter().GetResult(), "another process"); }
            File.WriteAllText(file, "{");
            logs.AddAircraftLogAsync(flight, bin).GetAwaiter().GetResult();
            Check(FlightLog.Load(flight.Folder).State == FlightState.Waiting, "A damaged record does not take an aircraft log");
        }
    }

    private static void UnreadableRecord()
    {
        var recorder = new FlightRecorder(); Fly(recorder, 0, 40); recorder.Finish("Test");
        string folder = FlightLog.List().Single().Folder;
        using (new FileStream(Path.Combine(folder, FlightLog.ItemFile), FileMode.Open, FileAccess.Read, FileShare.None))
        using (var logs = new FlightLogs("test", canSignIn => null))
        using (var form = new FlightsForm(logs))
        {
            ShowHidden(form);
            var status = Field<Wpf.TextBlock>(form, "_status");
            Until(() => status.Text.Contains("cannot read these flight records") && status.Text.Contains(Path.GetFileName(folder)),
                "The window hides a flight: " + status.Text);
            Check(!status.Text.Contains("No flights yet") && !status.Text.Contains(_work), "The window text is wrong: " + status.Text);
            form.Close();
        }
    }

    // A different program holds the older of two flights. The window is not open, so only a notification can name it.
    private static void SendBesideUnreadable()
    {
        string remote = NewRemote(), log = LogFile("held.tlog");
        using (var logs = new FlightLogs("test", canSignIn => Computer(remote, "held", onlyNewFiles: true)))
        {
            Action<double> closed = second =>
            { logs.Update(new FlightSample { Now = Noon.AddSeconds(second) }, Aircraft()); Wait(logs.Sending.ContinueWith(task => 0)); };
            foreach (int start in new[] { 0, 100 })
            {
                for (int second = start; second <= start + 60; second++)
                { logs.Update(Sample(second, second <= start + 40, log: log), Aircraft()); }
            }
            var flights = FlightLog.List();
            Check(flights.Count == 2 && flights.All(item => item.State == FlightState.Waiting), "The test does not have two flights that wait");
            string bad = Path.GetFileName(flights[1].Folder);
            Func<int> toasts = () => { lock (_notes) { return _notes.Count(note => note.Message.Contains(bad)); } };
            using (new FileStream(Path.Combine(flights[1].Folder, FlightLog.ItemFile), FileMode.Open, FileAccess.Read, FileShare.None))
            {
                closed(161); closed(167);
                Check(FlightLog.Load(flights[0].Folder).State == FlightState.Sent, "The good flight was not sent: " + logs.SendProblem);
                Check(toasts() == 1, "A flight that cannot be read gave " + toasts() + " notifications, not 1");
                int calls = 0; logs.Changed += () => calls++;
                var good = FlightLog.Load(flights[0].Folder); good.State = FlightState.Waiting; FlightLog.Save(good);
                closed(167 + 601);
                Check(calls > 0 && FlightLog.Load(flights[0].Folder).State == FlightState.Sent, "The second send did not run");
                Check(toasts() == 1, "The second send gave notification " + toasts() + " for the same record");
            }
            closed(167 + 1300);
            Check(FlightLog.List().All(item => item.State == FlightState.Sent), "The record was not sent after its release");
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
            Until(() => Told("Save to team stopped"), "The operator does not know that the save stopped");
        }
    }
}
