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
            path.SetValue(null, file);
            log.GetField("_fileFailed", HiddenStatic).SetValue(null, false);
            using var service = NotificationService.Shared = new NotificationService();
            ThreadExceptionEventHandler escaped = (sender, args) => failures.Add(name + ": escaped: " + args.Exception.Message);
            Application.ThreadException += escaped;
            try { test(service, file); }
            catch (Exception error) { failures.Add(name + ": " + error.Message); }
            finally
            {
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
        Case("log lock", LogLock);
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
        Check(File.ReadAllText(log).Contains("   at PluginUiTests."), "The log does not have the full error.");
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
        int Reports() => File.ReadAllLines(log).Count(line => line.Contains("Repeated refresh"));
        for (int i = 0; i < 40; i++) { Fail(); }
        Check(service.Notifications.Count == 1, "40 equal failures gave " + service.Notifications.Count + " notifications, not 1.");
        Check(Reports() == 1, "40 equal failures gave " + Reports() + " log reports, not 1.");
        UiAsync.RunSync(owner, () => throw new IOException("New cause"), "Repeated refresh");
        Check(Reports() == 2, "A new cause of the same action is not in the log.");
        AgeReports(31);
        Fail();
        Check(Reports() == 3 && File.ReadAllText(log).Contains("39 more"), "The next report does not count the 39 hidden failures.");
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
        Check(reports == 5 && File.ReadAllLines(log).Count(line => line.Contains("Output failed")) == 1,
            "5 failures ran the report " + reports + " times, or the log does not have one entry.");
        Check(service.Notifications.Count == 0, "Guard gave a notification that the caller did not request.");
        Check(Guard.Try("Output", () => { }, Guard.LogOnly) && Guard.TryAsync("Output", () => Task.CompletedTask,
            Guard.LogOnly).Result, "Complete work was reported as failed.");
    }

    private static void AgeReports(int seconds)
    {
        var guard = typeof(NOMADConfig).Assembly.GetType("NOMAD.MissionPlanner.Guard", true);
        var reports = (System.Collections.IDictionary)guard.GetField("_reports", HiddenStatic).GetValue(null);
        foreach (object report in reports.Values)
        {
            var logged = report.GetType().GetField("LoggedTicks", BindingFlags.Instance | BindingFlags.NonPublic);
            logged.SetValue(report, (long)logged.GetValue(report) - seconds * Stopwatch.Frequency);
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
        string text = File.ReadAllText(log);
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
        string text = File.ReadAllText(log);
        Check(service.Notifications.Count == 0 && !text.Contains("ERROR"), "Canceled work was reported as an error.");
        Check(text.Contains("Canceled refresh") && text.Contains("Canceled request"), "The log does not show the canceled work.");
    }

    private static void ClosedWindow(NotificationService service, string log)
    {
        using var closed = new Control();
        closed.Dispose();
        UiAsync.Run(closed, () => throw new ObjectDisposedException("Panel"), "Closed panel");
        Check(service.Notifications.Count == 0 && File.ReadAllText(log).Contains("Closed panel"),
            "A window that closed must give a log line and no notification.");
        UiAsync.Run(closed, () => throw new InvalidOperationException("Port is closed"), "Payload close");
        UiAsync.Run(null, () => throw new InvalidOperationException("Not saved"), "Mask save");
        Check(service.Notifications.Count == 2, "A failed command was hidden because its window closed or it has no window.");
    }

    private static void LogLock(NotificationService service, string log)
    {
        using (new FileStream(log, FileMode.Open, FileAccess.Read, FileShare.None))
        {
            Log.Info("lost 1");
            Log.Info("lost 2");
            Thread.Sleep(1100);
            Log.Info("lost 3, and a second attempt that fails");
            Pump(() => !LogState("_retrying"));
            Check(!LogState("_retrying"), "The second attempt did not end.");
        }
        Thread.Sleep(1100);
        Log.Info("after the lock");
        Pump(() => !LogState("_fileFailed"));
        Check(ReadShared(log).Contains("after the lock"), "The log stayed off after a short file lock.");
        Check(ReadShared(log).Contains("3 log lines were lost"), "The log does not show the lost lines: " + ReadShared(log));
        Log.Info("next line");
        Check(ReadShared(log).TrimEnd().EndsWith("next line") && ReadShared(log).Split('\n').Count(line => line.Contains("were lost")) == 1,
            "The log did not go back to direct writes with one count.");
    }

    private static bool LogState(string field) => (bool)typeof(NOMADConfig).Assembly.GetType("NOMAD.MissionPlanner.Log", true)
        .GetField(field, HiddenStatic).GetValue(null);

    private static string ReadShared(string path)
    {
        using var stream = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.ReadWrite);
        using var reader = new StreamReader(stream);
        return reader.ReadToEnd();
    }

    private static void Pump(Func<bool> done)
    {
        var clock = Stopwatch.StartNew();
        while (!done() && clock.ElapsedMilliseconds < 3000) { Application.DoEvents(); Thread.Sleep(5); }
    }
}
