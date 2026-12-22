// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;
using NOMAD.MissionPlanner;

// An error behind a button, a timer or a queued update must reach the operator and the log, and must not escape.
internal static partial class PluginUiTests
{
    private const BindingFlags HiddenStatic = BindingFlags.Static | BindingFlags.NonPublic;

    private static void ErrorReports(string directory)
    {
        var failures = new List<string>();
        void Case(string name, Action<NotificationService, string> test)
        {
            var log = typeof(NOMADConfig).Assembly.GetType("NOMAD.MissionPlanner.Log", true);
            var path = log.GetField("_logPath", HiddenStatic);
            object previousPath = path.GetValue(null);
            var previous = NotificationService.Shared;
            string file = Path.Combine(directory, "errors-" + name.Replace(' ', '-') + ".log");
            File.WriteAllText(file, "");
            Log.Flush(5000); // The lines before this case go to the file before.
            path.SetValue(null, file);
            log.GetField("_fileFailed", HiddenStatic).SetValue(null, false);
            using var service = NotificationService.Shared = new NotificationService();
            ThreadExceptionEventHandler escaped = (sender, args) => failures.Add(name + ": escaped: " + args.Exception.Message);
            Application.ThreadException += escaped;
            try { test(service, file); }
            catch (Exception error) { failures.Add(name + ": " + error.Message); }
            finally
            {
                Log.Flush(5000);
                Application.ThreadException -= escaped;
                NotificationService.Shared = previous; path.SetValue(null, previousPath);
            }
        }
        Case("failed action", FailedAction);
        Case("failed button", FailedButton);
        Case("repeated failure", RepeatedFailure);
        Case("report for each failure", ReportForEachFailure);
        Case("report that throws", ReportThatThrows);
        Case("canceled work", CanceledWork);
        Case("closed window", ClosedWindow);
        Case("failure rows", FailureRows);
        Case("changing log", ChangingLog);
        Case("log lock", LogLock);
        Case("full log queue", FullLogQueue);
        Case("repeated click", RepeatedClick);
        Case("failure toasts", FailureToasts);
        Case("changing cause", ChangingCause);
        Case("report before log", ReportBeforeLog);
        Case("two log writers", TwoLogWriters);
        Check(failures.Count == 0, "Error reports: " + string.Join(Environment.NewLine, failures));
    }

    private static void FailedAction(NotificationService service, string log)
    {
        using var owner = new Control();
        UiAsync.Run(owner, async () => { await Task.Yield(); throw new IOException("Port is closed"); }, "Payload test");
        Pump(() => service.Notifications.Count > 0);
        var shown = service.Notifications.SingleOrDefault();
        Check(shown != null, "A failed payload action gave no notification.");
        Check(shown.Severity == NotificationSeverity.Warning && shown.Title.Contains("Payload test") &&
            shown.Message.Contains("Port is closed"), "The notification does not name the action and the cause: " +
            shown.Title + " / " + shown.Message);
        Check(ReadLog(log).Contains("   at PluginUiTests."), "The log does not have the full error.");
    }

    private static void FailedButton(NotificationService service, string log)
    {
        var click = new System.Windows.RoutedEventArgs(System.Windows.Controls.Primitives.ButtonBase.ClickEvent);
        // Without the cast, a lambda that only throws selects the async overload.
        WpfUi.Action("Sync button", (Action)(() => throw new IOException("Sync cause"))).RaiseEvent(click);
        WpfUi.Action("Async button", async () => { await Task.Yield(); throw new IOException("Async cause"); }).RaiseEvent(click);
        Pump(() => service.Notifications.Count == 2);
        foreach (string kind in new[] { "Sync", "Async" })
        {
            Check(service.Notifications.Any(item => item.Title.Contains(kind + " button") && item.Message == kind + " cause"),
                "The " + kind + " button hid its failure.");
        }
    }

    private static void RepeatedFailure(NotificationService service, string log)
    {
        using var owner = new Control();
        var handle = owner.Handle;
        void Fail() => UiAsync.RunSync(owner, () => throw new IOException("Same cause"), "Repeated refresh");
        int Reports() => ReadLog(log).Split('\n').Count(line => line.Contains("Repeated refresh"));
        int shown = 0;
        service.NotificationAdded += (sender, args) => shown++;
        for (int i = 0; i < 40; i++) { Fail(); }
        Check(shown == 1, "40 equal failures gave " + shown + " notifications, not 1.");
        Check(Reports() == 1, "40 equal failures gave " + Reports() + " log reports, not 1.");
        UiAsync.RunSync(owner, () => throw new IOException("New cause"), "Repeated refresh");
        Check(Reports() == 2, "A new cause of the same action is not in the log.");
        Check(shown == 2, "A new cause of a repeated update gave no notification.");
        AgeReports(LogLimit(), 31);
        Fail();
        Check(Reports() == 3 && ReadLog(log).Contains("(41 times)"), "The next report does not count the 39 hidden failures.");
    }

    // The log hides repeats, but a report that puts an output in a safe state must run each time.
    private static void ReportForEachFailure(NotificationService service, string log)
    {
        int reports = 0;
        for (int i = 0; i < 5; i++)
        {
            Check(!Guard.Try("Output", () => throw new IOException("Port is closed"), (name, error) => reports++),
                "Failed work was reported as complete.");
        }
        Check(reports == 5 && ReadLog(log).Split('\n').Count(line => line.Contains("Output failed")) == 1,
            "5 failures ran the report " + reports + " times, or the log does not have one entry.");
        Check(service.Notifications.Count == 0, "Guard gave a notification that the caller did not request.");
        Check(Guard.Try("Output", () => { }, Guard.LogOnly) && Guard.TryAsync("Output", () => Task.CompletedTask,
            Guard.LogOnly).Result, "Complete work was reported as failed.");
    }

    private static object HiddenField(object owner, string name) => owner is Type type
        ? type.GetField(name, HiddenStatic).GetValue(null) : owner.GetType().GetField(name, Hidden).GetValue(owner);

    private static object LogLimit() =>
        HiddenField(typeof(NOMADConfig).Assembly.GetType("NOMAD.MissionPlanner.Guard", true), "_logged");

    // Moves the last report of each failure to an earlier time; a negative value moves it to a later time.
    private static void AgeReports(object limit, int seconds)
    {
        foreach (System.Collections.IList causes in ((System.Collections.IDictionary)HiddenField(limit, "_works")).Values)
        {
            foreach (object cause in causes)
            {
                var shown = cause.GetType().GetField("ShownTicks", Hidden);
                shown.SetValue(cause, (long)shown.GetValue(cause) - seconds * Stopwatch.Frequency);
            }
        }
    }

    private static void ReportThatThrows(NotificationService service, string log)
    {
        using var owner = new Control();
        var handle = owner.Handle;
        int calls = 0;
        service.NotificationAdded += (sender, args) => { calls++; throw new InvalidOperationException("Broken subscriber"); };
        UiAsync.RunSync(owner, () => throw new IOException("First cause"), "Reported refresh");
        Check(calls == 1, "The report did not run.");
        string text = ReadLog(log);
        Check(text.Contains("First cause") && text.Contains("Broken subscriber"), "The log does not have both errors.");
    }

    private static void CanceledWork(NotificationService service, string log)
    {
        using var owner = new Control();
        var handle = owner.Handle;
        bool ended = false;
        UiAsync.RunSync(owner, () => throw new OperationCanceledException(), "Canceled refresh");
        UiAsync.Run(owner, async () =>
        {
            try { await Task.Delay(-1, new CancellationToken(true)); }
            finally { ended = true; }
        }, "Canceled request");
        Pump(() => ended);
        string text = ReadLog(log);
        Check(service.Notifications.Count == 0 && !text.Contains("ERROR"), "Canceled work was reported as an error.");
        Check(text.Contains("Canceled refresh") && text.Contains("Canceled request"), "The log does not show the canceled work.");
    }

    private static void ClosedWindow(NotificationService service, string log)
    {
        using var closed = new Control();
        closed.Dispose();
        UiAsync.Run(closed, () => throw new ObjectDisposedException("Panel"), "Closed panel");
        Check(service.Notifications.Count == 0 && ReadLog(log).Contains("Closed panel"),
            "A window that closed must give a log line and no notification.");
        UiAsync.Run(closed, () => throw new InvalidOperationException("Port is closed"), "Payload close");
        UiAsync.Run(null, () => throw new InvalidOperationException("Not saved"), "Mask save");
        Check(service.Notifications.Count == 2, "A failed command was hidden because its window closed or it has no window.");
    }

    private static void RepeatedClick(NotificationService service, string log)
    {
        var click = new System.Windows.RoutedEventArgs(System.Windows.Controls.Primitives.ButtonBase.ClickEvent);
        string cause = "Port is closed";
        int shown = 0;
        service.NotificationAdded += (sender, args) => shown++;
        var button = WpfUi.Action("Send", () => Task.FromException(new IOException(cause)));
        button.RaiseEvent(click);
        // The time of the test does not count: the first report stays in the last second.
        AgeReports(HiddenField(service, "_failures"), -60);
        for (int i = 0; i < 9; i++) { button.RaiseEvent(click); }
        Check(shown == 1, "10 quick clicks gave " + shown + " reports, not 1.");
        AgeReports(HiddenField(service, "_failures"), 62);
        button.RaiseEvent(click);
        Check(shown == 2, "A failed click after 1 s gave no report.");
        Check(service.Notifications.Count == 1 && service.Notifications[0].Title == "Send failed (11 times)",
            "Equal failed clicks must share one row with a count: " + service.Notifications[0].Title);
        cause = "Aircraft changed";
        button.RaiseEvent(click);
        Check(shown == 3 && service.Notifications[0].Message == cause, "A failed click with a new cause gave no report.");
        UiAsync.Run(null, () => Task.FromException(new IOException("First")), "Fixture command");
        UiAsync.Run(null, () => Task.FromException(new IOException("Second")), "Fixture command");
        Check(shown == 5, "A command from a click hid its new cause.");
    }

    private static void FailureToasts(NotificationService service, string log)
    {
        using var owner = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new System.Drawing.Point(-20000, -20000) };
        var handle = owner.Handle;
        var open = (System.Collections.IList)typeof(NotificationToast).GetField("_open", HiddenStatic).GetValue(null);
        NotificationToast.Attach(service, owner);
        try
        {
            service.AddNotification(NotificationSeverity.Critical, NotificationCategory.Battery, "Battery critical", "Land now");
            var battery = open[0];
            foreach (string cause in new[] { "First", "Second", "Third" })
            { UiAsync.Run(null, () => Task.FromException(new IOException(cause)), "One command"); }
            Check(open.Count == 2, "One command with three causes must have one toast: " + (open.Count - 1));
            for (int i = 0; i < 6; i++)
            { UiAsync.Run(null, () => Task.FromException(new IOException("Cause")), "Command " + i); }
            Check(open.Count == 4 && open.Contains(battery), "Failed clicks stacked without a limit or closed a battery warning.");
            foreach (string alert in new[] { "GPS lost", "EKF variance", "Link lost" })
            { service.AddNotification(NotificationSeverity.Critical, NotificationCategory.Link, alert, "Check"); }
            for (int i = 0; i < 3; i++)
            { UiAsync.Run(null, () => Task.FromException(new IOException("Cause")), "Late command " + i); }
            Check(open.Count == 5 && open.Contains(battery), "A failed click closed a flight alert, or gave more than one more toast.");
        }
        finally { NotificationToast.Detach(); }
    }

    // A message that always changes, for example one with a time, must not give a notification for each timer tick.
    private static void ChangingCause(NotificationService service, string log)
    {
        using var owner = new Control();
        var handle = owner.Handle;
        int shown = 0;
        service.NotificationAdded += (sender, args) => shown++;
        for (int i = 0; i < 40; i++)
        { UiAsync.RunSync(owner, () => throw new IOException("Late by " + i + " ms"), "Changing refresh"); }
        Check(shown == 5, "40 changing causes gave " + shown + " notifications, not 5.");
    }

    // A disk that does not answer must not delay a report that puts an output in a safe state.
    private static void ReportBeforeLog(NotificationService service, string log)
    {
        string before = null;
        Guard.Try("Output order", () => throw new IOException("Work cause"), (name, error) =>
        {
            before = ReadLog(log);
            throw new InvalidOperationException("Report cause");
        });
        Check(before == "", "The log was written before the report ran.");
        string text = ReadLog(log);
        Check(text.Contains("Work cause") && text.Contains("Report cause"), "The log does not have both errors.");
    }

    // One row for each failed work, and alerts stay when the list is full.
    private static void FailureRows(NotificationService service, string log)
    {
        using var owner = new Control();
        var handle = owner.Handle;
        int Failures() => service.Notifications.Count(item => item.Title.Contains("failed"));
        bool HasBattery() => service.Notifications.Any(item => item.Category == NotificationCategory.Battery);
        service.AddNotification(NotificationSeverity.Critical, NotificationCategory.Battery, "Battery critical", "Land now");
        foreach (string cause in new[] { "First", "Second", "Third" })
        { UiAsync.RunSync(owner, () => throw new IOException(cause), "One work"); }
        Check(Failures() == 1 && service.Notifications[0].Message == "Third", "One failed work has " + Failures() + " rows, not 1.");
        for (int i = 0; i < 120; i++) { UiAsync.RunSync(owner, () => throw new IOException("Cause"), "Work " + i); }
        Check(HasBattery() && service.Notifications.Count == 100, "Failed work pushed a battery alert off the list.");
        for (int i = 0; i < 20; i++)
        { service.AddNotification(NotificationSeverity.Warning, NotificationCategory.GPS, "GPS " + i, "Check"); }
        Check(HasBattery() && Failures() == 79, "A new alert pushed an old alert off the list before the failures.");
    }

    private static void ChangingLog(NotificationService service, string log)
    {
        void Fail(string work, string cause) => Guard.Try(work, () => throw new IOException(cause), Guard.LogOnly);
        int Entries(string work) => ReadLog(log).Split('\n').Count(line => line.Contains(work + " failed"));
        Fail("Steady log", "Same");
        for (int i = 0; i < 250; i++) { Fail("Changing log", "Late by " + i + " ms"); }
        Fail("Steady log", "Same");
        Check(Entries("Changing log") == 5, "250 changing causes gave " + Entries("Changing log") + " log entries, not 5.");
        Check(Entries("Steady log") == 1, "Changing causes cleared the memory of a different error.");
    }

    private static void LogLock(NotificationService service, string log)
    {
        using (new FileStream(log, FileMode.Open, FileAccess.Read, FileShare.None))
        {
            for (int i = 0; i < 3; i++) { Log.Info("kept " + i); }
            Log.Flush(200);
        }
        string text = ReadLog(log);
        Check(text.Split('\n').Count(line => line.Contains("kept ")) == 3 && !text.Contains("were lost"),
            "The log did not keep the lines of a short file lock: " + text);
    }

    // The queue holds 2000 lines, and the writer can hold one more.
    private static void FullLogQueue(NotificationService service, string log)
    {
        const int Lines = 2010;
        using (new FileStream(log, FileMode.Open, FileAccess.Read, FileShare.None))
        { for (int i = 0; i < Lines; i++) { Log.Info("queued " + i); } }
        string text = ReadLog(log);
        int kept = text.Split('\n').Count(line => line.Contains("queued "));
        var gaps = System.Text.RegularExpressions.Regex.Matches(text, @"(\d+) log lines were lost");
        Check(gaps.Count == 1 && kept + int.Parse(gaps[0].Groups[1].Value) == Lines && kept >= 2000,
            kept + " of " + Lines + " lines are in the log, with " + gaps.Count + " counts of lost lines, not 1.");
    }

    // Each application domain has its own Log, as each Mission Planner process has.
    private static void TwoLogWriters(NotificationService service, string log)
    {
        const int Lines = 500;
        string host = Path.GetDirectoryName(typeof(global::MissionPlanner.MainV2).Assembly.Location);
        using var start = new Barrier(2);
        bool Write(string writer)
        {
            var domain = AppDomain.CreateDomain(writer, null, AppDomain.CurrentDomain.SetupInformation);
            try
            {
                var remote = (LogWriter)domain.CreateInstanceAndUnwrap(typeof(LogWriter).Assembly.FullName, nameof(LogWriter));
                remote.Prepare(host, log);
                start.SignalAndWait();
                return remote.Write(writer, Lines);
            }
            finally { AppDomain.Unload(domain); }
        }
        Task<bool> first = Task.Run(() => Write("first")), second = Task.Run(() => Write("second"));
        Task.WaitAll(first, second);
        var lines = new HashSet<string>(File.ReadAllLines(log).Where(line => line.Length > 24).Select(line => line.Substring(24)));
        int intact = Enumerable.Range(0, Lines).Sum(i => (lines.Contains("first " + i + " end") ? 1 : 0) +
            (lines.Contains("second " + i + " end") ? 1 : 0));
        Check(first.Result && second.Result && intact == 2 * Lines, "Two writers kept " + intact + " of " + 2 * Lines + " lines.");
    }

    private static string ReadLog(string path)
    {
        Check(Log.Flush(30000), "The log did not finish.");
        return File.ReadAllText(path);
    }

    private static void Pump(Func<bool> done)
    {
        var clock = Stopwatch.StartNew();
        while (!done() && clock.ElapsedMilliseconds < 3000) { Application.DoEvents(); Thread.Sleep(5); }
    }
}

public sealed class LogWriter : MarshalByRefObject
{
    public void Prepare(string host, string log)
    {
        AppDomain.CurrentDomain.AssemblyResolve += (sender, request) =>
        {
            string path = Path.Combine(host, new AssemblyName(request.Name).Name);
            return File.Exists(path + ".dll") ? Assembly.LoadFrom(path + ".dll") :
                File.Exists(path + ".exe") ? Assembly.LoadFrom(path + ".exe") : null;
        };
        UsePath(log);
    }

    private static void UsePath(string log) =>
        typeof(Log).GetField("_logPath", BindingFlags.Static | BindingFlags.NonPublic).SetValue(null, log);

    public bool Write(string name, int lines)
    {
        for (int i = 0; i < lines; i++) { Log.Info(name + " " + i + " end"); }
        return Log.Flush(30000);
    }
}
