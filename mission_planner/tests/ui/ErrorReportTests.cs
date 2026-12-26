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
        Case("many causes", ManyCauses);
        Case("two throws", TwoThrows);
        Case("wrapped cause", WrappedCause);
        Case("error text", ErrorText);
        Case("panel alerts", PanelAlerts);
        Case("rethrown causes", RethrownCauses);
        Case("wrapper place", WrapperPlace);
        Case("old causes", OldCauses);
        Case("log outage", LogOutage);
        Case("two log outages", TwoLogOutages);
        Case("console failure", ConsoleFailure);
        Case("failed flight check", FailedFlightCheck);
        Case("no satellites", NoSatellites);
        Case("first EKF report", FirstEkfReport);
        Case("EKF position losses", EkfPositionLosses);
        Case("GPS fix losses", GpsFixLosses);
        Case("small GPS fix changes", SmallFixChanges);
        Case("silent aircraft", SilentAircraft);
        Case("log playback", LogPlayback);
        Case("battery change", BatteryChange);
        Case("battery no data", BatteryNoData);
        Case("critical battery no data", CriticalBatteryNoData);
        Case("acknowledge alarm", AcknowledgeAlarm);
        Case("acknowledge one battery", AcknowledgeOneBattery);
        Case("battery never sent", BatteryNeverSent);
        Case("battery unknown", BatteryUnknown);
        Case("hidden battery", HiddenBattery);
        Case("battery without a voltage", BatteryWithoutVoltage);
        Case("GPS and EKF no data", GpsAndEkfNoData);
        Case("rangefinder and altitude", RangefinderAndAltitude);
        Case("value not stored", ValueNotStored);
        Case("short EKF loss", ShortEkfLoss);
        Case("reconnect in flight", ReconnectInFlight);
        Case("disarmed return", DisarmedReturn);
        Case("two silent aircraft", TwoSilentAircraft);
        Case("transfer after no data", TransferAfterNoData);
        Case("reconnect without parameters", ReconnectWithoutParameters);
        Case("loss voice", LossVoice);
        Case("stopped while not selected", StoppedWhileNotSelected);
        Case("fast reconnect", FastReconnect);
        Case("second radio", SecondRadio);
        Case("silent second radio", SilentSecondRadio);
        Case("changed while not selected", ChangedWhileNotSelected);
        Case("never selected", NeverSelected);
        Case("late heartbeat", LateHeartbeat);
        Case("warning then critical", WarningThenCritical);
        Case("end of a playback", EndOfPlayback);
        Case("slow ground reconnect", SlowGroundReconnect);
        Case("limits after a stop", LimitsAfterStop);
        Case("live battery in an outage", LiveBatteryInOutage);
        Case("battery of a second radio", BatteryOfSecondRadio);
        Case("good second radio", GoodSecondRadio);
        Case("delayed critical voice", DelayedCriticalVoice);
        Case("guard, critical capacity", CriticalCapacity);
        Case("guard, unknown capacity", UnknownCapacity);
        Case("slow selected radio", SlowSelectedRadio);
        Case("armed after the last voltage", ArmedAfterLastVoltage);
        Case("failure at the selection", FailureAtSelection);
        Case("second critical battery", SecondCriticalBattery);
        Case("failed port", FailedPort);
        Case("changing critical set", ChangingCriticalSet);
        Case("worst of two radios", WorstOfTwoRadios);
        Case("data after a return", DataAfterReturn);
        Case("guard, critical outages", CriticalOutages);
        Case("guard, two aircraft on one link", TwoAircraftOnOneLink);
        Case("simulation not selected", SimulationNotSelected);
        Case("guard, running simulation", RunningSimulation);
        Case("heard before the selection", HeardBeforeSelection);
        Case("new battery without the handler", NewBatteryWithoutHandler);
        Case("last voltage before a close", LastVoltageBeforeClose);
        Case("voltage without limits", VoltageWithoutLimits);
        Case("phrases of two aircraft", PhrasesOfTwoAircraft);
        Case("critical row", CriticalRow);
        Case("packet threads", PacketThreads);
        Case("monitor without voltage", MonitorWithoutVoltage);
        Case("slow transfer", SlowTransfer);
        Case("end of a transfer", EndOfTransfer);
        Case("read by name", ReadByName);
        Case("no data voice", NoDataVoice);
        Case("fast fall", FastFall);
        Case("loss with a critical battery", LossWithCriticalBattery);
        Case("armed without a fix", ArmedWithoutFix);
        Case("no heartbeat", NoHeartbeat);
        Case("lost handler", LostHandler);
        Case("return on a new link", ReturnOnNewLink);
        Case("closed rows refresh", ClosedRowsRefresh);
        Case("stop in a check", StopInCheck);
        Case("closed connection", ClosedConnection);
        Case("critical battery voice", CriticalBatteryVoice);
        Case("notice order", NoticeOrder);
        Case("EKF lost at the start", EkfLostAtStart);
        Case("power cycle", PowerCycle);
        Case("same system id", SameSystemId);
        Case("flapping EKF", FlappingEkf);
        Case("failed toast", FailedToast);
        Case("failed card", FailedCard);
        Case("failed start", FailedStart);
        Case("failed pages", FailedPages);
        Case("half a menu", HalfMenu);
        Case("stale cards", StaleCards);
        Case("failed link status", FailedLinkStatus);
        Case("busy clipboard", BusyClipboard);
        Case("router port in use", RouterPortInUse);
        Case("link status of an old router", OldLinkStatus);
        Case("decimal separators", DecimalSeparators);
        Case("HUD video failure", HudVideoFailure);
        Case("no HUD video input", NoHudVideoInput);
        Case("video selection failure", VideoSelectionFailure);
        Case("camera change with two windows", CameraChangeWithTwoWindows);
        Case("model choice in two windows", ModelChoiceInTwoWindows);
        Case("link sequences", LinkSequences);
        Case("link toasts", LinkToasts);
        Case("link rows", LinkRows);
        Case("link names", LinkNames);
        Case("link summary", LinkSummary);
        Case("battery alert text", BatteryAction);
        Case("toast texts", ToastTexts);
        Case("stop during a link status", StopDuringStatus);
        Case("deaf radio", DeafRadio);
        Case("reopened link", ReopenedLink);
        Case("heartbeats of other senders", OtherSenders);
        Case("new aircraft selection", NewAircraftSelection);
        Case("ended failure", EndedFailure);
        Case("camera off", CameraOff);
        Case("failed link window", FailedLinkWindow);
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
        UiAsync.RunSync(owner, () => throw new TimeoutException("New cause"), "Repeated refresh");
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
        foreach (object report in ((System.Collections.IDictionary)HiddenField(limit, "_reports")).Values)
        {
            var shown = report.GetType().GetField("ShownTicks", Hidden);
            shown.SetValue(report, (long)shown.GetValue(report) - seconds * Stopwatch.Frequency);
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

    // A timeout arrives as a canceled task, and the operator did not cancel it.
    private static void CanceledWork(NotificationService service, string log)
    {
        using var owner = new Control();
        var handle = owner.Handle;
        UiAsync.RunSync(owner, () => throw new OperationCanceledException(), "Canceled refresh");
        UiAsync.Run(owner, () => Task.Delay(-1, new CancellationToken(true)), "Timed out request");
        Pump(() => service.Notifications.Count == 2);
        Check(service.Notifications.Count == 2, "Canceled work gave " + service.Notifications.Count + " notifications, not 2.");
        string text = ReadLog(log);
        Check(text.Contains("ERROR — Canceled refresh failed") && text.Contains("ERROR — Timed out request failed"),
            "Canceled work is not an error in the log.");
    }

    // Each cause is a different error type, a different code or a different place.
    private static void ManyCauses(NotificationService service, string log)
    {
        using var owner = new Control();
        var handle = owner.Handle;
        int shown = 0;
        service.NotificationAdded += (sender, args) => shown++;
        var causes = new Action[]
        {
            () => throw new IOException("Text", 1), () => throw new IOException("Text", 2), () => throw new TimeoutException(),
            () => throw new FormatException(), () => throw new NotSupportedException(), () => throw new ArgumentException(),
            () => WpfUi.Host(null), () => WpfUi.OnScreen(null),
        };
        foreach (var cause in causes) { UiAsync.RunSync(owner, cause, "One refresh"); }
        int entries = ReadLog(log).Split('\n').Count(line => line.Contains("One refresh failed"));
        Check(shown == causes.Length && entries == causes.Length, causes.Length + " different causes gave " + shown +
            " notifications and " + entries + " log entries.");
    }

    // Validate throws the same type and code for each bad setting, from a different line.
    private static void TwoThrows(NotificationService service, string log)
    {
        using var owner = new Control();
        var handle = owner.Handle;
        int shown = 0;
        service.NotificationAdded += (sender, args) => shown++;
        void Fail(VideoInputProfile input) => UiAsync.RunSync(owner, () => input.Validate(), "Input check");
        int Entries() => ReadLog(log).Split('\n').Count(line => line.Contains("Input check failed"));
        for (int i = 0; i < 20; i++) { Fail(new VideoInputProfile { Name = "Camera", LatencyMs = -1 }); }
        Check(shown == 1 && Entries() == 1, "One throw in a loop gave " + shown + " notifications and " + Entries() + " log entries.");
        Fail(new VideoInputProfile { Name = "Camera", ObjectTracker = "None" });
        Check(shown == 2 && Entries() == 2 && service.Notifications[0].Message.Contains("Object tracker"),
            "Two throws of one method gave " + shown + " notifications and " + Entries() + " log entries, not 2.");
    }

    // A rethrow gives each error of a method one place, so only the text separates the causes.
    private static void RethrownCauses(NotificationService service, string log)
    {
        using var owner = new Control();
        var handle = owner.Handle;
        var titles = new List<string>();
        service.NotificationAdded += (sender, args) => { lock (titles) { titles.Add(args.Notification.Title); } };
        // The constructor catches a failed connection, closes its sockets and throws again.
        foreach (var host in new[] { System.Net.IPAddress.Any, System.Net.IPAddress.Any, System.Net.IPAddress.Loopback })
        {
            UiAsync.RunSync(owner, () => new NOMAD.Simulation.RtpBridge(host, 1, 1).Dispose(), "Relay");
        }
        var team = new[] { "Address 1 is public", "Address 2 is public", "No sign-in" };
        foreach (string text in team)
        {
            var repository = new TeamRepository("fixture", log + ".team", false, false, async token =>
            { await Task.Yield(); throw new IOException(text); });
            var test = Guard.TryAsync("Team test", () => repository.TestAsync(CancellationToken.None), Guard.Notify);
            Pump(() => test.IsCompleted);
        }
        Check(titles.Count(title => title.StartsWith("Relay")) == 2 && titles.Count(title => title.StartsWith("Team test")) == 2,
            "Two causes after a rethrow, one of them two times, gave: " + string.Join(", ", titles));
    }

    // The base exception has no stack here, so the wrapper must give the place.
    private static void WrapperPlace(NotificationService service, string log)
    {
        using var owner = new Control();
        var handle = owner.Handle;
        using var source = new NotificationService();
        int shown = 0;
        service.NotificationAdded += (sender, args) => shown++;
        source.NotificationAdded += (sender, args) => throw new InvalidOperationException("Outer", new IOException("Same"));
        source.NotificationsCleared += (sender, args) => throw new InvalidOperationException("Outer", new IOException("Same"));
        void Fail(Action work) => UiAsync.RunSync(owner, work, "Wrapped work");
        Fail(source.ClearAll);
        Fail(source.ClearAll);
        Fail(() => source.AddNotification(NotificationSeverity.Info, NotificationCategory.System, "Row", "Fixture"));
        Check(shown == 2, "One cause from two NOMAD methods gave " + shown + " notifications, not 2.");
    }

    // The key has the text of the error, so old texts must leave the memory.
    private static void OldCauses(NotificationService service, string log)
    {
        using var owner = new Control();
        var handle = owner.Handle;
        void Fail(string text) => UiAsync.RunSync(owner, () => throw new IOException(text), "Many texts");
        for (int i = 1; i <= 40; i++) { Fail(new string('a', i)); }
        Fail("a"); // A hidden repeat stays, because the next report counts it.
        var limit = HiddenField(service, "_failures");
        AgeReports(limit, 31);
        Fail("New");
        int kept = ((System.Collections.IDictionary)HiddenField(limit, "_reports")).Count;
        Check(kept == 2, kept + " causes stayed in the memory, not 2.");
        Fail("a");
        Check(service.Notifications[0].Title == "Many texts failed (3 times)", "The count lost a hidden repeat: " +
            service.Notifications[0].Title);
    }

    private static void WrappedCause(NotificationService service, string log)
    {
        UiAsync.Run(null, () => Task.FromException(new AggregateException(new IOException("Port is closed"))), "Wrapped command");
        Check(service.Notifications.Single().Message == "Port is closed",
            "The notification does not name the cause: " + service.Notifications.Single().Message);
        string text = ReadLog(log);
        Check(text.Contains("AggregateException") && text.Contains("Port is closed"), "The log does not have the full error.");
    }

    private sealed class SlowText : Exception
    {
        internal int TextThread;
        public override string ToString() { TextThread = Thread.CurrentThread.ManagedThreadId; return "Slow text"; }
    }

    private sealed class BrokenText : Exception
    {
        public override string ToString() => throw new InvalidOperationException("No text");
    }

    // The text of an error reads the disk, so the caller must not wait for it.
    private static void ErrorText(NotificationService service, string log)
    {
        var slow = new SlowText();
        Guard.Try("Slow work", () => throw slow, Guard.LogOnly);
        Check(ReadLog(log).Contains("Slow work failed: Slow text"), "The log does not have the text of the error.");
        Check(slow.TextThread != Thread.CurrentThread.ManagedThreadId, "The caller made the text of the error.");
        Guard.Try("Broken work", () => throw new BrokenText(), Guard.LogOnly);
        Check(ReadLog(log).Contains("Broken work failed: PluginUiTests+BrokenText (its text failed"),
            "An error without a text is not in the log.");
    }

    // More than 50 failed works must not push an alert out of the 50 rows of the panel.
    private static void PanelAlerts(NotificationService service, string log)
    {
        using var panel = new NotificationPanel(service);
        service.AddNotification(NotificationSeverity.Critical, NotificationCategory.Battery, "Battery critical", "Land now");
        for (int i = 0; i < 60; i++) { UiAsync.Run(null, () => Task.FromException(new IOException("Cause")), "Work " + i); }
        var rows = (System.Windows.Controls.StackPanel)HiddenField(panel, "_notificationListPanel");
        var shown = rows.Children.Cast<System.Windows.FrameworkElement>().Select(row => ((Notification)row.Tag).Title).ToArray();
        Check(shown.Length == 50 && shown[0] == "Battery critical" && shown[1] == "Work 59 failed",
            "Failed work pushed a battery alert out of the panel: " + shown.Length + " rows, first " + shown[0]);
    }

    // The folder of the log is a file here, so NOMAD cannot make it.
    private static void LogOutage(NotificationService service, string log)
    {
        string folder = log + ".folder", lost = Path.Combine(folder, "nomad.log");
        File.WriteAllText(folder, "");
        int Notices() => service.Notifications.Count(item => item.Title == "NOMAD cannot write its log");
        var logType = typeof(NOMADConfig).Assembly.GetType("NOMAD.MissionPlanner.Log", true);
        var console = Console.Out; var output = new StringWriter();
        int told = 0;
        service.NotificationAdded += (sender, args) => Interlocked.Increment(ref told);
        int Printed() => output.ToString().Split('\n').Count(line => line.Contains("waiting line"));
        logType.GetField("_logPath", HiddenStatic).SetValue(null, lost);
        Console.SetOut(output);
        try
        {
            Log.Info("waiting line");
            Pump(() => Notices() > 0, 15000);
            string message = service.Notifications[0].Message;
            Check(Notices() == 1 && message.StartsWith("nomad.log: "), "A log that cannot be written gave no notification.");
            Check(!message.Contains(Path.GetDirectoryName(folder)), "The notification has a full path: " + message);
            Check(Printed() == 1, "The console got the waiting line " + Printed() + " times, not 1.");
            int Refused() => (int)logType.GetField("_refused", HiddenStatic).GetValue(null);
            void End() => logType.GetMethod("FlushAtEnd", HiddenStatic).Invoke(null, null);
            // Each exit asks for its own try. Without that, three exits wait for three normal tries, one each second.
            var clock = Stopwatch.StartNew();
            for (int i = 0; i < 3; i++) { End(); }
            Check(clock.ElapsedMilliseconds < 1500, "The exit waited for a log that cannot be written: " + clock.ElapsedMilliseconds + " ms.");
            // A try that runs already at the exit is not the last try.
            object file = logType.GetField("_fileLock", HiddenStatic).GetValue(null);
            Task exit;
            int before, after = 0;
            lock (file)
            {
                Pump(() => (bool)logType.GetField("_trying", HiddenStatic).GetValue(null), 5000);
                before = Refused();
                exit = Task.Run(() => { End(); after = Refused(); });
                Pump(() => Signaled(logType), 5000);
            }
            Check(exit.Wait(5000) && after >= before + 2, "The exit did not get its own try: " + (after - before));
            Thread.Sleep(2500);
            Check(told == 1, "One outage of the log gave " + told + " notifications.");
            File.Delete(folder);
            End();
            Check(File.Exists(lost) && File.ReadAllText(lost).Contains("waiting line"),
                "The exit lost the queue, but the log can be written again.");
            Check(ReadLog(lost).Contains("waiting line") && Printed() == 1, "The log lost its line, or the console got it again.");
            Directory.Delete(folder, true);
            Log.Info("after the folder");
            Check(ReadLog(lost).Contains("after the folder"), "A deleted folder stopped the log.");
        }
        finally { Console.SetOut(console); }
    }

    // True after the exit asked for a try. The signal goes back, so the writer still gets it.
    private static bool Signaled(Type logType)
    {
        var signal = (AutoResetEvent)logType.GetField("_tryNow", HiddenStatic).GetValue(null);
        return signal.WaitOne(0) && signal.Set();
    }

    // Each outage has its notification, and that is a failure: it closes no flight alert and takes no row from one.
    private static void TwoLogOutages(NotificationService service, string log)
    {
        using var owner = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new System.Drawing.Point(-20000, -20000) };
        var handle = owner.Handle;
        string folder = log + ".folder";
        var open = (System.Collections.IList)typeof(NotificationToast).GetField("_open", HiddenStatic).GetValue(null);
        int told = 0;
        service.NotificationAdded += (sender, args) =>
        { if (args.Notification.Title == "NOMAD cannot write its log") { Interlocked.Increment(ref told); } };
        typeof(NOMADConfig).Assembly.GetType("NOMAD.MissionPlanner.Log", true).GetField("_logPath", HiddenStatic)
            .SetValue(null, Path.Combine(folder, "nomad.log"));
        void Outage(int number)
        {
            File.WriteAllText(folder, "");
            Log.Info("outage " + number);
            Pump(() => told == number, 10000);
            if (number == 1) { Pump(() => open.Count == 5); }
            File.Delete(folder);
        }
        NotificationToast.Attach(service, owner);
        try
        {
            foreach (string alert in new[] { "Battery critical", "GPS lost", "EKF variance", "Link lost" })
            { service.AddNotification(NotificationSeverity.Critical, NotificationCategory.Battery, alert, "Land now"); }
            for (int i = 0; i < 96; i++)
            { service.AddNotification(NotificationSeverity.Info, NotificationCategory.System, "Row " + i, "Fixture"); }
            var battery = open[0];
            Outage(1);
            bool toast = open.Contains(battery) && open.Count == 5;
            bool row = service.Notifications.Any(item => item.Title == "Battery critical");
            Check(Log.Flush(30000), "The log did not finish after the first outage.");
            Directory.Delete(folder, true);
            Outage(2);
            Check(told == 2 && toast && row, "Two outages gave " + told + " notifications; the battery warning kept its toast: " +
                toast + ", and its row: " + row);
        }
        finally { NotificationToast.Detach(); if (File.Exists(folder)) { File.Delete(folder); } }
    }

    private sealed class BrokenConsole : StringWriter
    {
        public override void WriteLine(string value) => throw new NotSupportedException("No console");
    }

    // An exception on the log thread ends the process, so this test cannot run on code without the protection.
    private static void ConsoleFailure(NotificationService service, string log)
    {
        var console = Console.Out;
        Console.SetOut(new BrokenConsole());
        try { Log.Info("without a console"); Check(ReadLog(log).Contains("without a console"), "A bad console stopped the log."); }
        finally
        {
            Console.SetOut(console);
            typeof(NOMADConfig).Assembly.GetType("NOMAD.MissionPlanner.Log", true).GetField("_consoleFailed", HiddenStatic)
                .SetValue(null, false);
        }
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
        Exception cause = new IOException("Port 5761 is closed");
        int shown = 0;
        service.NotificationAdded += (sender, args) => shown++;
        var button = WpfUi.Action("Send", () => Task.FromException(cause));
        button.RaiseEvent(click);
        // The time of the test does not count: the first report stays in the last second.
        AgeReports(HiddenField(service, "_failures"), -60);
        for (int i = 0; i < 9; i++) { button.RaiseEvent(click); }
        Check(shown == 1, "10 quick clicks gave " + shown + " reports, not 1.");
        AgeReports(HiddenField(service, "_failures"), 62);
        cause = new IOException("Port 5760 is closed");
        button.RaiseEvent(click);
        Check(shown == 2, "A failed click after 1 s gave no report.");
        Check(service.Notifications.Count == 1 && service.Notifications[0].Title == "Send failed (11 times)" &&
            service.Notifications[0].Message == cause.Message, "Equal failed clicks must share one row with a count and the newest text: " +
            service.Notifications[0].Title + " / " + service.Notifications[0].Message);
        cause = new TimeoutException("Aircraft changed");
        button.RaiseEvent(click);
        Check(shown == 3 && service.Notifications[0].Message == cause.Message, "A failed click with a new cause gave no report.");
        UiAsync.Run(null, () => Task.FromException(new IOException("First")), "Fixture command");
        UiAsync.Run(null, () => Task.FromException(new TimeoutException("Second")), "Fixture command");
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
            service.AddNotification(NotificationSeverity.Critical, NotificationCategory.Battery, "Battery critical", "New", atOnce: true);
            Check(open.Count == 1, "A repeated alert has more than one toast: " + open.Count);
            var battery = open[0];
            foreach (var cause in new Exception[] { new IOException(), new TimeoutException(), new FormatException() })
            { UiAsync.Run(null, () => Task.FromException(cause), "One command"); }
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
        Check(shown == 1, "40 texts with a changing number gave " + shown + " notifications, not 1.");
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
        foreach (var cause in new Exception[] { new IOException("First"), new TimeoutException("Second"), new FormatException("Third") })
        { UiAsync.RunSync(owner, () => throw cause, "One work"); }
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
        Check(Entries("Changing log") == 1, "250 texts with a changing number gave " + Entries("Changing log") + " log entries, not 1.");
        Check(Entries("Steady log") == 1, "Changing texts cleared the memory of a different error.");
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

    // The queue holds 2000 lines, and the writer holds the first line.
    private static void FullLogQueue(NotificationService service, string log)
    {
        const int Lines = 2010;
        using (new FileStream(log, FileMode.Open, FileAccess.Read, FileShare.None))
        {
            Log.Info("queued 0");
            Pump(() => (int)HiddenField(typeof(NOMADConfig).Assembly.GetType("NOMAD.MissionPlanner.Log", true), "_refused") > 0, 10000);
            for (int i = 1; i < Lines; i++) { Log.Info("queued " + i); }
        }
        string text = ReadLog(log);
        int kept = text.Split('\n').Count(line => line.Contains("queued "));
        var gaps = System.Text.RegularExpressions.Regex.Matches(text, @"(\d+) log lines were lost");
        Check(gaps.Count == 1 && kept + int.Parse(gaps[0].Groups[1].Value) == Lines && kept == 2001,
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

    private static void SetHidden(object owner, string name, object value) =>
        owner.GetType().GetField(name, Hidden).SetValue(owner, value);

    private static object CallHidden(object owner, string name, params object[] values) =>
        owner.GetType().GetMethod(name, Hidden).Invoke(owner, values);

    // Each read of this router fails, because it has no lock and no links.
    private static void BreakRouter(MAVLinkConnectionManager manager) => SetHidden(manager, "_router",
        System.Runtime.Serialization.FormatterServices.GetUninitializedObject(typeof(GroundLinkRouter)));

    private static bool Shows(NotificationService service, string title, string message = "") =>
        service.Notifications.Any(item => item.Title.StartsWith(title) && item.Message.Contains(message));

    // A GPS check that fails must not hide a critical battery in the same second.
    private static void FailedFlightCheck(NotificationService service, string log)
    {
        var aircraft = new Aircraft();
        SetBattery(aircraft);
        using var monitor = new Monitor(service, aircraft);
        service.NotificationAdded += (sender, args) =>
        { if (args.Notification.Category == NotificationCategory.GPS) { throw new IOException("GPS cause"); } };
        monitor.After(aircraft.Heartbeat, () => aircraft.Gps(3, 3), () => aircraft.Battery(15));
        Check(Shows(service, "BATT1 Critical", "LAND NOW"), "A failed GPS check stopped the battery check.");
        Check(Shows(service, "GPS monitoring failed", "GPS cause"), "A failed GPS check gave no notification.");
    }

    private static void NoSatellites(NotificationService service, string log)
    {
        var aircraft = new global::MissionPlanner.MAVLinkInterface { sysidcurrent = 1, compidcurrent = 1 }.MAV;
        var state = aircraft.cs;
        var cooldowns = (System.Collections.IDictionary)HiddenField(service, "_lastNotificationTime");
        int Shown(string title) => service.Notifications.Count(item => item.Title == title);
        int Alerts(int fix, int secondsAfterConnection)
        {
            SetHidden(service, "_observedTicks", Stopwatch.GetTimestamp() - secondsAfterConnection * Stopwatch.Frequency);
            state.gpsstatus = fix;
            CallHidden(service, "CheckGPSHealth", state);
            return Shown("GPS Critical");
        }
        Check(Alerts(0, 60) == 0, "An aircraft without a GPS gave a satellite alert.");
        Check(Alerts(1, 28) == 0, "A GPS that starts gave a satellite alert.");
        Check(Alerts(3, 60) == 0, "A GPS with a fix and no satellite count gave an alert.");
        Check(Alerts(0, 60) == 1, "A GPS that stopped gave no alert.");
        cooldowns.Clear();
        Check(Alerts(1, 60) == 1, "On the ground, a GPS that stays without satellites repeats its alert.");
        state.armed = true;
        Check(Alerts(1, 60) == 2 && Alerts(1, 60) == 2, "In flight, the alert must repeat after its cooldown and not before.");
        void SecondGps(int age) => aircraft.addPacket(new MAVLink.MAVLinkMessage(new MAVLink.MavlinkParse().GenerateMAVLinkPacket20(
            MAVLink.MAVLINK_MSG_ID.GPS2_RAW, new MAVLink.mavlink_gps2_raw_t { fix_type = 3 }, false, 1, 1), DateTime.UtcNow.AddSeconds(-age)));
        cooldowns.Clear(); SecondGps(0);
        Check(Alerts(1, 60) == 2 && Shown("GPS 1 No Satellites") == 1, "With a good GPS 2, the alert says that the position is unreliable.");
        cooldowns.Clear(); SecondGps(6);
        Check(Alerts(1, 60) == 3, "An old fix of GPS 2 hid the critical alert.");
        state.armed = false; state.satcount = 3;
        cooldowns.Clear();
        Check(Alerts(3, 60) == 4, "Three satellites gave no alert.");
        state.satcount = 0;
        Check(Alerts(1, 60) == 4, "The alert did not wait for its cooldown.");
        cooldowns.Clear(); // In place of a wait of 30 s.
        Check(Alerts(1, 60) == 5, "On the ground, 0 satellites a moment after 3 satellites gave no alert.");
        cooldowns.Clear();
        Check(Alerts(1, 60) == 5, "On the ground, the alert repeats after a drop from 3 satellites.");
    }

    // Most alerts come from a worker thread, so the toast opens in a queued call.
    private static void FailedToast(NotificationService service, string log)
    {
        using var owner = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new System.Drawing.Point(-20000, -20000) };
        var handle = owner.Handle;
        var open = (System.Collections.IList)typeof(NotificationToast).GetField("_open", HiddenStatic).GetValue(null);
        NotificationToast.Attach(service, owner);
        try
        {
            open.Add(null); // The next toast of a failed work reads each open toast.
            Check(Task.Run(() => service.ShowFailure("Fixture", "Fixture failed", "Cause")).Wait(2000), "The toast blocked its caller.");
            Application.DoEvents();
            Check(ReadLog(log).Contains("Show notice failed"), "The log does not have the failed toast.");
            Check(service.Notifications.Count == 1, "A failed toast gave a notification about itself.");
        }
        finally { open.Clear(); NotificationToast.Detach(); }
    }

    private static void FailedCard(NotificationService service, string log)
    {
        using var manager = new MAVLinkConnectionManager();
        using var view = new NOMADDashboardView(new NOMADConfig(), manager, CancellationToken.None);
        var links = (System.Windows.Controls.TextBlock)HiddenField(view, "_lblLinks");
        var gimbal = (System.Windows.Controls.TextBlock)HiddenField(view, "_lblGimbalCommand");
        CallHidden(view, "UpdateDataCore");
        Check(links.Text.Contains("stopped"), "The fixture has no router status: " + links.Text);
        BreakRouter(manager);
        try
        {
            gimbal.Text = "Old command";
            CallHidden(view, "UpdateDataCore");
            Check(links.Text == "Unavailable", "A card that cannot update still shows: " + links.Text);
            Check(gimbal.Text != "Old command", "A failed card stopped the next card.");
            SetHidden(manager, "_router", null);
            CallHidden(view, "UpdateDataCore");
            Check(links.Text.Contains("stopped"), "The card did not come back: " + links.Text);
        }
        finally { SetHidden(manager, "_router", null); }
    }

    private static void FailedLinkStatus(NotificationService service, string log)
    {
        using var manager = new MAVLinkConnectionManager();
        using var panel = new LinkHealthPanel(manager, new NOMADConfig());
        BreakRouter(manager);
        try
        {
            CallHidden(panel, "RefreshAll");
            string status = ((System.Windows.Controls.TextBlock)HiddenField(panel, "_status")).Text;
            Check(status.StartsWith("Link status is not updated: "), "A link panel that cannot update still shows: " + status);
        }
        finally { SetHidden(manager, "_router", null); }
    }

    [System.Runtime.InteropServices.DllImport("user32.dll")]
    private static extern bool OpenClipboard(IntPtr window);
    [System.Runtime.InteropServices.DllImport("user32.dll")]
    private static extern bool CloseClipboard();

    // The copy fails, so this test does not change the clipboard of the user.
    private static void BusyClipboard(NotificationService service, string log)
    {
        using var manager = new MAVLinkConnectionManager();
        using var panel = new LinkHealthPanel(manager, new NOMADConfig());
        using var held = new ManualResetEventSlim();
        using var release = new ManualResetEventSlim();
        var holder = new Thread(() =>
        {
            using var window = new Control();
            var handle = window.Handle;
            if (!SpinWait.SpinUntil(() => OpenClipboard(handle), 5000)) { return; }
            held.Set(); release.Wait(20000); CloseClipboard();
        }) { IsBackground = true };
        holder.SetApartmentState(ApartmentState.STA);
        holder.Start();
        try
        {
            Check(held.Wait(6000), "The fixture could not hold the clipboard.");
            var page = panel.Controls.OfType<System.Windows.Forms.Integration.ElementHost>().Single().Child;
            WpfTree(page).OfType<System.Windows.Controls.Button>().Single(button => (button.Content as string) == "Copy")
                .RaiseEvent(new System.Windows.RoutedEventArgs(System.Windows.Controls.Primitives.ButtonBase.ClickEvent));
            Check(Shows(service, "Copy failed"), "A failed copy gave no notification.");
            Check(((System.Windows.Controls.TextBlock)HiddenField(panel, "_copied")).Text == "", "A failed copy shows 'copied'.");
        }
        finally { release.Set(); holder.Join(2000); }
    }

    // The three ways to start the router: the plugin start, the first save, and a save with an old router.
    private static void RouterPortInUse(NotificationService service, string log)
    {
        using var busy = new System.Net.Sockets.UdpClient(new System.Net.IPEndPoint(System.Net.IPAddress.Loopback, 0));
        var plugin = new NOMADPlugin();
        var config = new NOMADConfig { RouterClientEnabled = true,
            RouterLocalPort = ((System.Net.IPEndPoint)busy.Client.LocalEndPoint).Port };
        config.RouterLinks.Add(new LinkConfig { Id = "radio", Transport = "COM", Device = "COM-none" });
        SetHidden(plugin, "_config", config);
        int shown = 0;
        service.NotificationAdded += (sender, args) => { if (args.Notification.Title.StartsWith("Link router failed")) { shown++; } };
        var hidden = new List<string>();
        void Expect(string step)
        {
            if (shown != 1) { hidden.Add(step); }
            shown = 0; AgeReports(HiddenField(service, "_failures"), 31);
        }
        try
        {
            CallHidden(plugin, "InitializeConnectionManager"); Expect("the plugin start");
            SetHidden(plugin, "_connectionManager", null);
            CallHidden(plugin, "ApplyRouterClientSettings", true); Expect("the first save");
            CallHidden(plugin, "ApplyRouterClientSettings", true); Expect("the next save");
            Check(hidden.Count == 0, "A used port did not give one notification for: " + string.Join(", ", hidden));
            string text = ReadLog(log);
            Check(!text.Contains("router started") && !text.Contains("router restarted"), "The log says that the router runs.");
        }
        finally { plugin.ConnectionManager?.Dispose(); NOMADMainScreen.SetStaticConfig(null); }
    }

    // The operator leaves the Link Status window open and turns the router off and on in Settings.
    private static void OldLinkStatus(NotificationService service, string log)
    {
        var plugin = new NOMADPlugin();
        var config = new NOMADConfig { RouterClientEnabled = true };
        SetHidden(plugin, "_config", config);
        using var window = new NOMADForm { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new System.Drawing.Point(-20000, -20000) };
        try
        {
            CallHidden(plugin, "UpdateConnectionManager");
            var first = plugin.ConnectionManager;
            window.Controls.Add(new LinkHealthPanel(first, config)); window.Show(); Application.DoEvents();
            CallHidden(plugin, "UpdateConnectionManager");
            Check(ReferenceEquals(plugin.ConnectionManager, first) && !window.IsDisposed, "A Save with the router on closed the window.");
            config.RouterClientEnabled = false; CallHidden(plugin, "UpdateConnectionManager");
            config.RouterClientEnabled = true; CallHidden(plugin, "UpdateConnectionManager");
            Check(!ReferenceEquals(plugin.ConnectionManager, first), "The fixture has no new router.");
            Check(window.IsDisposed, "The Link Status window of the old router is still open.");
        }
        finally { plugin.ConnectionManager?.Dispose(); }
    }

    private static void DecimalSeparators(NotificationService service, string log)
    {
        var culture = Thread.CurrentThread.CurrentCulture;
        var wrong = new List<string>();
        try
        {
            foreach (var (name, text, expected) in new (string, string, decimal?)[] { ("en-CA", "2,5", null), ("en-CA", "2.5", 2.5m),
                ("de-DE", "2.5", null), ("de-DE", "2,5", 2.5m), ("en-CA", "12,5", null), ("en-CA", "1,000", null), ("en-CA", " -4.5 ", -4.5m), ("fr-CA", "4,5", 4.5m) })
            {
                Thread.CurrentThread.CurrentCulture = System.Globalization.CultureInfo.GetCultureInfo(name);
                var box = new WpfNumberBox { Minimum = -200, Maximum = 2000, DecimalPlaces = 1, Text = text };
                decimal? value = null; string refusal = "";
                try { value = box.Value; } catch (FormatException error) { refusal = error.Message; }
                if (value != expected || (expected == null && !refusal.Contains("for decimals")))
                { wrong.Add(name + " \"" + text + "\" = " + (value?.ToString() ?? "refused: " + refusal)); }
            }
            Thread.CurrentThread.CurrentCulture = System.Globalization.CultureInfo.GetCultureInfo("de-DE");
            void Refused(string name, string separator, Action build)
            {
                try { build(); wrong.Add(name + " accepted a wrong separator"); }
                catch (Exception error) when (error is FormatException || error is ArgumentException)
                { if (!error.Message.Contains("Use \"" + separator + "\" for decimals")) { wrong.Add(name + ": " + error.Message); } }
            }
            using var link = new RouterLinkEditorForm(new NOMADConfig(), -1, "synthetic");
            ((System.Windows.Controls.TextBox)HiddenField(link, "_reconnect")).Text = "2.5";
            Refused("Reconnect interval", ",", () => link.BuildCandidate());
            ((System.Windows.Controls.TextBox)HiddenField(link, "_reconnect")).Text = "2,5";
            double reconnect = link.BuildCandidate().RouterLinks.Last().ReconnectSeconds;
            if (reconnect != 2.5) { wrong.Add("Reconnect interval \"2,5\" = " + reconnect); }
            using var input = new InputBindingEditorForm(new NOMADConfig(), -1);
            typeof(InputBindingEditorForm).GetMethod("SetSource", BindingFlags.Instance | BindingFlags.NonPublic).Invoke(input, new object[] { "Axis" });
            ((System.Windows.Controls.TextBox)HiddenField(input, "_deadzone")).Text = "0.1";
            Refused("Deadzone", ",", () =>
            {
                try { typeof(InputBindingEditorForm).GetMethod("BuildCandidate", BindingFlags.Instance | BindingFlags.NonPublic).Invoke(input, null); }
                catch (TargetInvocationException error) { throw error.InnerException; }
            });
            using var gimbal = new ServoGimbalEditorForm(new[] { new ServoGimbalAxis { Axis = "Pitch", Channel = 9 } });
            var axis = ((System.Collections.IEnumerable)HiddenField(gimbal, "_rows")).Cast<object>()
                .First(row => ((System.Windows.Controls.CheckBox)HiddenField(row, "Use")).IsChecked == true);
            ((System.Windows.Controls.TextBox)HiddenField(axis, "MinimumAngle")).Text = "-4.5";
            Refused("Gimbal angle", ",", () => gimbal.BuildCandidate());
            var number = typeof(VisionModelEditorForm).GetMethod("Number", HiddenStatic);
            Refused("NMS overlap", ",", () =>
            {
                try { number.Invoke(null, new object[] { new System.Windows.Controls.TextBox { Text = "0.5" }, "NMS overlap", .001f, .999f }); }
                catch (TargetInvocationException error) { throw error.InnerException; }
            });
        }
        finally { Thread.CurrentThread.CurrentCulture = culture; }
        Check(wrong.Count == 0, "Wrong numbers: " + string.Join("; ", wrong));
    }

    private static void NoHudVideoInput(NotificationService service, string log)
    {
        using var session = new CancellationTokenSource();
        var plugin = new NOMADPlugin();
        SetHidden(plugin, "_videoShutdown", session);
        SetHidden(plugin, "_config", new NOMADConfig());
        plugin.StartHudVideo();
        Check(service.Notifications.Count == 0, "The automatic start without a video input gave a notification.");
        plugin.ToggleHudVideo();
        Check(Shows(service, "HUD video did not start", "Settings"), "A click without a video input gave no notification.");
    }

    private static void HudVideoFailure(NotificationService service, string log)
    {
        using var session = new CancellationTokenSource();
        var plugin = new NOMADPlugin();
        SetHidden(plugin, "_videoShutdown", session);
        SetHidden(plugin, "_config", new NOMADConfig { SelectedVideoInputName = "Bad",
            VideoInputs = new List<VideoInputProfile> { new VideoInputProfile { Name = "Bad", Url = "not an address" } } });
        plugin.ToggleHudVideo();
        Check(Shows(service, "HUD video failed"), "A video input with a bad address gave no notification.");
    }

    private static void VideoSelectionFailure(NotificationService service, string log)
    {
        using var session = new CancellationTokenSource();
        using var hud = new PictureBox();
        var profiles = new NOMADProfiles(new NOMADConfig { SelectedVideoInputName = "Front", VideoInputs =
            new List<VideoInputProfile> { new VideoInputProfile { Name = "Front", Url = "rtsp://front.invalid/live" },
                new VideoInputProfile { Name = "Down", Url = "rtsp://down.invalid/live" } } });
        var config = profiles.Selected.Config;
        var plugin = new NOMADPlugin();
        SetHidden(profiles, "_path", log + ".profiles.json");
        SetHidden(plugin, "_videoShutdown", session);
        SetHidden(plugin, "_profiles", profiles);
        SetHidden(plugin, "_config", config);
        int reads = 0;
        using var video = new HudVideoPlayer(hud, frame => { },
            () => reads++ == 0 ? throw new InvalidOperationException("HUD cause") : (System.Drawing.Image)null, () => null);
        SetHidden(plugin, "_hudVideo", video);
        try
        {
            Check((bool)CallHidden(plugin, "SelectActiveVideoInput", config, "Down"), "The saved selection was refused.");
            Check(profiles.Files.Wait(10000), "The first camera still waits for its file.");
            Check(Shows(service, "HUD video failed", "HUD cause"), "A HUD that keeps the old camera gave no notification.");
            Check(HiddenField(plugin, "_hudVideo") == null, "The HUD video of the old camera did not stop.");
            // Windows refuses a write while this handle is open.
            using var held = File.Open(log + ".profiles.json", FileMode.Open, FileAccess.Read, FileShare.Read);
            Check((bool)CallHidden(plugin, "SelectActiveVideoInput", config, "Front") && config.SelectedVideoInputName == "Front",
                "A camera did not change, because the file cannot have it.");
            Check(profiles.Files.Wait(10000), "The camera still waits for its file.");
            Check(Shows(service, "Camera changed. Not saved", "It is used now, but not saved: Configuration was not saved. ") &&
                !service.Notifications.Any(item => item.Message.Contains(Path.GetDirectoryName(log))),
                "A selection that was not saved gave no cause, or gave a path.");
            var change = (Task<bool>)CallHidden(plugin, "UpdateActiveVideoInput", config, "Front",
                (Action<VideoInputProfile>)(input => input.CameraDelayEstimateMs = 50));
            Check(profiles.Files.Wait(10000), "The delay still waits for its file.");
            Check(change.IsCompleted && change.Result && config.SelectedVideoInput.CameraDelayEstimateMs == 50 &&
                Shows(service, "Camera settings changed. Not saved", "Configuration was not saved. "),
                "A measured delay did not work without the file, or gave no cause.");
            using (var player = new VideoInputPlayer(config, true, CancellationToken.None,
                () => throw new InvalidOperationException("The test plays no video."), null,
                (owner, name, update) => (Task<bool>)CallHidden(plugin, "UpdateActiveVideoInput", owner, name, update)))
            {
                var mask = new AirframeMask(); mask.Paint(0, 0, true, 0);
                SetHidden(player.Player, "_airframeDraft", mask);
                // NOMAD waits for the file of Settings: the painted mask stays.
                SetHidden(plugin, "_savingSettings", true);
                CallHidden(player, "SaveAirframeAsync");
                Check(ReferenceEquals(HiddenField(player.Player, "_airframeDraft"), mask) && config.SelectedVideoInput.AirframeMask == "" &&
                    player.Player.TrackingStatus == "Mask not used: NOMAD opens or shows Settings. Close it, then save again.",
                    "A mask that was refused is lost, or its status is wrong: " + player.Player.TrackingStatus);
                SetHidden(plugin, "_savingSettings", false);
                // Mission Planner's message loop keeps this context. Here, Windows Forms removes it after each DoEvents,
                // and the rest of the work would then run on a different thread.
                var context = SynchronizationContext.Current;
                bool install = WindowsFormsSynchronizationContext.AutoInstall;
                WindowsFormsSynchronizationContext.AutoInstall = false;
                SynchronizationContext.SetSynchronizationContext(new WindowsFormsSynchronizationContext());
                Task saved;
                try
                {
                    saved = (Task)CallHidden(player, "SaveAirframeAsync");
                    Pump(() => saved.IsCompleted);
                }
                finally
                {
                    SynchronizationContext.SetSynchronizationContext(context);
                    WindowsFormsSynchronizationContext.AutoInstall = install;
                }
                Check(saved.IsCompleted, "The mask is not at the camera after 3 s.");
                saved.GetAwaiter().GetResult();
                Check(config.SelectedVideoInput.AirframeMask == mask.Encode() && !mask.IsEmpty && !player.Player.MarkingAirframe &&
                    player.Player.TrackingStatus == "Airframe mask used for this camera",
                    "The mask did not work without the file, or its status is wrong: " + player.Player.TrackingStatus);
            }
            change = (Task<bool>)CallHidden(plugin, "UpdateActiveVideoInput", config, "Front",
                (Action<VideoInputProfile>)(input => input.Url = "not an address"));
            Pump(() => change.IsCompleted);
            Check(change.IsCompleted && !change.Result && config.SelectedVideoInput.Url == "rtsp://front.invalid/live" &&
                Shows(service, "Video input change failed"), "A wrong camera setting was used, or gave no cause.");
            Check(!(bool)HiddenField(plugin, "_savingSettings"), "A failed save blocks the settings.");
        }
        finally { GimbalController.ApplyProfile(new NOMADConfig()); }
    }

    // The other window renames, removes or damages what this window selects. The camera must change in this window each time.
    private static void CameraChangeWithTwoWindows(NotificationService service, string log)
    {
        string path = log + ".windows.json";
        NOMADProfiles Window() => NOMADProfiles.LoadFromPaths(path, path + ".bak");
        VideoInputProfile Camera(string name) => new VideoInputProfile { Name = name, Url = "rtsp://" + name + ".invalid/live" };
        var start = new NOMADProfiles(new NOMADConfig { AircraftName = "Kept", SelectedVideoInputName = "A",
            VideoInputs = new List<VideoInputProfile> { Camera("A"), Camera("B") } });
        start.Add(new NOMADConfig { AircraftName = "Removed", SelectedVideoInputName = "A",
            VideoInputs = new List<VideoInputProfile> { Camera("A"), Camera("B") } });
        SetHidden(start, "_path", path);
        start.Save();
        using var session = new CancellationTokenSource();
        var profiles = Window();
        var plugin = new NOMADPlugin();
        SetHidden(plugin, "_videoShutdown", session); SetHidden(plugin, "_profiles", profiles);
        SetHidden(plugin, "_config", profiles.Selected.Config);
        var config = profiles.Selected.Config;
        void Select(string name, bool saved, string step)
        {
            Check((bool)CallHidden(plugin, "SelectActiveVideoInput", config, name) && config.SelectedVideoInputName == name,
                step + ": the camera did not change.");
            Check(profiles.Files.Wait(10000), step + ": the camera still waits for its file.");
            Check(Shows(service, "Camera changed. Not saved") != saved, step + (saved ? ": the save failed." : ": no notice."));
        }
        try
        {
            var other = Window();
            other.Selected.Config.VideoInputs[0].Name = "Renamed"; other.Selected.Config.SelectedVideoInputName = "Renamed";
            other.Save();
            Select("B", true, "after a new name of camera A"); Select("A", true, "back to the old name of camera A");
            Check(Window().Selected.Config.SelectedVideoInputName == "B", "The file has no valid camera for the next start.");
            other = Window(); other.RemoveSelected(); other.Save();
            Select("B", true, "after the removal of the aircraft");
            Check(Window().Aircraft.Count == 1 && Window().Selected.Name == "Kept", "A camera change brought the aircraft back.");
            File.WriteAllText(path, "{");
            Select("A", false, "with a damaged file");
            File.WriteAllText(path, File.ReadAllText(path + ".bak"));
            Select("B", true, "after the repair of the file");
        }
        finally { GimbalController.ApplyProfile(new NOMADConfig()); }
    }

    // Both windows select a detection model for one camera. The second one works, and the operator knows that it is not saved.
    private static void ModelChoiceInTwoWindows(NotificationService service, string log)
    {
        string path = log + ".models.json", folder = Path.GetDirectoryName(log);
        NOMADProfiles Window() => NOMADProfiles.LoadFromPaths(path, path + ".bak");
        var start = new NOMADProfiles(new NOMADConfig { SelectedVideoInputName = "Front", VideoInputs =
            new List<VideoInputProfile> { new VideoInputProfile { Name = "Front", Url = "rtsp://front.invalid/live" } } });
        SetHidden(start, "_path", path);
        start.Save();
        using var session = new CancellationTokenSource();
        NOMADConfig Choose(NOMADProfiles profiles, string model)
        {
            var plugin = new NOMADPlugin();
            var config = profiles.Selected.Config;
            SetHidden(plugin, "_videoShutdown", session); SetHidden(plugin, "_profiles", profiles); SetHidden(plugin, "_config", config);
            var change = (Task<bool>)CallHidden(plugin, "UpdateActiveVideoInput", config, "Front",
                (Action<VideoInputProfile>)(input => input.DetectorModelProfilePath = Path.Combine(folder, model)));
            Check(profiles.Files.Wait(10000), "The model still waits for its file.");
            Check(change.IsCompleted && change.Result && config.SelectedVideoInput.DetectorModelProfilePath.EndsWith(model),
                "The model did not change: " + model);
            return config;
        }
        NOMADProfiles first = Window(), second = Window();
        Choose(first, "one.json");
        Check(service.Notifications.Count == 0, "A saved model gave a notification.");
        Choose(second, "two.json");
        Check(Shows(service, "Camera settings changed. Not saved", "Both windows changed "), "The operator does not know that the model is not saved.");
        Check(Window().Selected.Config.SelectedVideoInput.DetectorModelProfilePath.EndsWith("one.json"), "The second model is in the file.");
    }

    // Each step is one router tick: the active link, the links that hear the aircraft, and the notice.
    private static void LinkSequences(NotificationService service, string log)
    {
        var wrong = new List<string>();
        var limits = new GroundLinkRouter.RouterConfig();
        if (LinkNotices.StartTicks * limits.StatsTickMs <= limits.PreferredLinkReconnectDelaySec * 1000)
        { wrong.Add("The wait at the start ends before the router can change to the link that has the aircraft."); }
        const string None = LinkType.None, Quiet = null;
        void Sequence(string name, params (string Active, string Heard, string Notice)[] ticks)
        {
            var state = new LinkNotices.State();
            for (int i = 0; i < ticks.Length; i++)
            {
                var heard = ticks[i].Heard.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries);
                LinkNotices.Notice notice;
                (state, notice) = LinkNotices.Next(state, ticks[i].Active, heard);
                string shown = notice == null ? null : (notice.Warning ? "! " : "") + notice.Title + (notice.Text == "" ? "" : ". " + notice.Text);
                if (shown == ticks[i].Notice) { continue; }
                wrong.Add(name + ", tick " + i + ": expected '" + ticks[i].Notice + "', got '" + shown + "'.");
                return;
            }
        }
        (string, string, string)[] Wait(int count, string active, string heard) =>
            Enumerable.Repeat((active, heard, Quiet), count).ToArray();
        const string Alone = "! Aircraft not heard on radio. No other link has the aircraft.";
        Sequence("start without an aircraft", Wait(100, "radio", "").Concat(Wait(100, None, "")).ToArray());
        Sequence("loss and return", (None, "", Quiet), ("radio", "", Quiet), ("radio", "radio", "Link connected: radio"),
            ("radio", "radio", Quiet), ("radio", "", Alone), ("radio", "", Quiet), (None, "", Quiet),
            // The port opens, the router announces, the radio sends its status: the aircraft is still not heard.
            ("radio", "", Quiet), ("radio", "radio", "Link connected: radio"), ("radio", "", Alone));
        Sequence("announcement on a different link", ("radio", "radio", "Link connected: radio"), (None, "", Alone),
            ("lte", "", Quiet), ("lte", "lte", "! Link lost: radio. Active link: lte"));
        const string RadioLost = "! Link lost: radio. Active link: lte";
        // The radio is back only after it hears the aircraft for the full wait.
        var back = Wait(LinkNotices.StartTicks - 1, "lte", "radio lte").Concat(new[] { ("lte", "radio lte", "Active link: lte") });
        var loss = new[] { ("radio", "radio lte", "Link connected: radio"), ("lte", "lte", RadioLost), ("lte", "lte", Quiet) };
        Sequence("change with a loss", loss.Concat(back).Concat(new[] { ("lte", "radio lte", Quiet), ("lte", "lte", RadioLost),
            ("lte", "lte", Quiet) }).Concat(back).Concat(new[] { ("radio", "radio lte", "Active link: radio") }).ToArray());
        // A radio that comes and goes: its warning stays, without a second one.
        var flap = Wait(LinkNotices.StartTicks - 1, "lte", "radio lte").Concat(Wait(1, "lte", "lte"));
        Sequence("backup link that comes and goes", loss.Concat(flap).Concat(flap).Concat(flap).Concat(back).ToArray());
        Sequence("backup link that never had the aircraft", ("radio", "radio lte", "Link connected: radio"),
            ("radio", "radio", Quiet), ("radio", "radio lte", Quiet), ("radio", "radio", Quiet));
        Sequence("loss of the backup link and of the active link", ("radio", "radio", "Link connected: radio"),
            ("lte", "lte", "! Link lost: radio. Active link: lte"), ("lte", "", "! Aircraft not heard on lte. No other link has the aircraft."),
            ("lte", "lte", "Link connected: lte. radio still does not hear the aircraft."), ("lte", "lte", Quiet));
        Sequence("change a moment after the loss", ("radio", "radio lte", "Link connected: radio"),
            ("radio", "lte", "! Aircraft not heard on radio. lte has the aircraft."),
            ("lte", "lte", "! Link lost: radio. Active link: lte"));
        Sequence("operator keeps a deaf link", ("radio", "radio lte", "Link connected: radio"), ("lte", "radio lte", "Active link: lte"),
            ("lte", "radio", "! Aircraft not heard on lte. radio has the aircraft."),
            ("lte", "", "! Aircraft not heard on lte. No other link has the aircraft."),
            ("lte", "radio wifi", "! Aircraft not heard on lte. radio, wifi have the aircraft."));
        Sequence("active link that never heard the aircraft", Wait(LinkNotices.StartTicks - 1, "radio", "lte").Concat(new[]
            { ("radio", "lte", "! Aircraft not heard on radio. lte has the aircraft."), ("lte", "lte", "Link connected: lte") }).ToArray());
        Sequence("first heartbeat a moment later", ("radio", "lte", Quiet), ("radio", "radio lte", "Link connected: radio"));
        Check(wrong.Count == 0, string.Join(Environment.NewLine, wrong));
    }

    // A link that comes and goes: each new loss opens the toast, and each return closes it.
    private static void LinkToasts(NotificationService service, string log)
    {
        using var owner = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new System.Drawing.Point(-20000, -20000) };
        var handle = owner.Handle;
        var open = (System.Collections.IList)typeof(NotificationToast).GetField("_open", HiddenStatic).GetValue(null);
        NotificationToast.Attach(service, owner);
        try
        {
            var notices = new LinkNotices();
            for (int i = 0; i < 3; i++)
            {
                notices.Update("radio", new[] { "radio" });
                Check(open.Count == 0 && LinkRow(service) == "Info Link connected: radio. ", "After a return: " + LinkRow(service));
                for (int tick = 0; tick < 3; tick++) { notices.Update("radio", new string[0]); }
                Check(open.Count == 1, "Loss " + (i + 1) + " of the link has " + open.Count + " toasts, not 1.");
                Check(LinkRow(service).StartsWith("Warning Aircraft not heard on radio"), "The row does not show the loss: " + LinkRow(service));
            }
            var lost = open[0];
            for (int i = 0; i < 6; i++) { UiAsync.Run(null, () => Task.FromException(new IOException("Cause")), "Command " + i); }
            Check(open.Contains(lost), "Failed clicks closed the toast of a lost link.");
        }
        finally { NotificationToast.Detach(); }
    }

    // The row of a lost link has the rank of the other flight alerts.
    private static void LinkRows(NotificationService service, string log)
    {
        void Alerts(string name, int count)
        { for (int i = 0; i < count; i++) { service.AddNotification(NotificationSeverity.Warning, NotificationCategory.GPS, name + i, "Check"); } }
        bool IsLoss(Notification item) => item.Title == "Aircraft not heard on radio";
        using var panel = new NotificationPanel(service);
        var rows = (System.Windows.Controls.StackPanel)HiddenField(panel, "_notificationListPanel");
        Alerts("Old ", 60);
        var notices = new LinkNotices();
        notices.Update("radio", new[] { "radio" });
        notices.Update("radio", new string[0]);
        Alerts("New ", 10);
        int place = rows.Children.Cast<System.Windows.FrameworkElement>().ToList().FindIndex(row => IsLoss((Notification)row.Tag));
        Check(place == 10, "After 10 newer alerts, the lost link is at place " + place + " of the panel, not 10.");
        Alerts("Late ", 40);
        Check(service.Notifications.Count == 100 && service.Notifications.Any(IsLoss),
            "A full list removed the lost link before the older alerts.");
    }

    // Settings gives each link a long ID. The operator knows only the name.
    private static NOMADPlugin NamedLinks(out LinkConfig[] links, params string[] names)
    {
        links = names.Select(name => new LinkConfig { Id = "link_" + Guid.NewGuid().ToString("N"), Name = name,
            Port = FreePort(), BindAddress = "127.0.0.1" }).ToArray();
        var plugin = new NOMADPlugin();
        var config = new NOMADConfig { RouterClientEnabled = true, RouterPreferredLink = links[0].Id, RouterLocalPort = FreePort() };
        config.RouterLinks.AddRange(links);
        SetHidden(plugin, "_config", config);
        CallHidden(plugin, "InitializeConnectionManager");
        return plugin;
    }

    private static void LinkSummary(NotificationService service, string log)
    {
        var plugin = NamedLinks(out _, "ELRS", "LTE");
        try
        {
            string summary = plugin.ConnectionManager.GetStatusSummary();
            Check(summary.StartsWith("Active: ELRS | ELRS: ") && summary.Contains(" | LTE: "), "The Dashboard shows: " + summary);
        }
        finally { plugin.ConnectionManager?.Dispose(); NOMADMainScreen.SetStaticConfig(null); }
    }

    private static void LinkNames(NotificationService service, string log)
    {
        var plugin = NamedLinks(out var links, "ELRS", "LTE", "New link", "New link", "");
        LinkConfig radio = links[0], lte = links[1], first = links[2], second = links[3], unnamed = links[4];
        try
        {
            plugin.ConnectionManager.StopMonitoring(); // From here, only this test gives the status.
            SetHidden(plugin, "_linkNotices", new LinkNotices());
            void Status(string expected, string active, params string[] heard)
            {
                CallHidden(plugin, "OnLinkStatus", active, heard);
                Check(LinkRow(service) == expected, "Expected '" + expected + "', got '" + LinkRow(service) + "'.");
            }
            Status("Info Link connected: ELRS. ", radio.Id, radio.Id, lte.Id);
            Status("Warning Link lost: ELRS. Active link: LTE", lte.Id, lte.Id);
            Status("Warning Aircraft not heard on LTE. ELRS has the aircraft.", lte.Id, radio.Id);
            Status($"Warning Link lost: LTE. Active link: New link (UDP {first.Port})", first.Id, first.Id);
            Status($"Warning Link lost: New link (UDP {first.Port}). Active link: New link (UDP {second.Port})", second.Id, second.Id);
            Status($"Warning Link lost: New link (UDP {second.Port}). Active link: UDP {unnamed.Port}", unnamed.Id, unnamed.Id);
            CallHidden(plugin, "OnLinkFailover", null, new FailoverEventArgs { FromLink = radio.Id, ToLink = LinkType.None, Reason = "test" });
            Check(ReadLog(log).Contains("Link failover ELRS → none: test"), "The log does not name the links of a failover.");
        }
        finally { plugin.ConnectionManager?.Dispose(); NOMADMainScreen.SetStaticConfig(null); }
    }

    private static Notification BatteryAlert(NotificationService service)
    {
        var aircraft = new Aircraft();
        foreach (var (name, value) in new[] { ("BATT_MONITOR", 4.0), ("BATT_CAPACITY", 22000.0), ("BATT_CRT_MAH", 4400.0) })
        { aircraft.Link.MAV.param.Add(new MAVLink.MAVLinkParam(name, value, MAVLink.MAV_PARAM_TYPE.REAL32)); }
        using var monitor = new Monitor(service, aircraft);
        monitor.After(aircraft.Heartbeat, () => aircraft.Battery(44.4, usedMah: 21000));
        return service.Notifications.Single(item => item.Category == NotificationCategory.Battery);
    }

    private static void BatteryAction(NotificationService service, string log)
    {
        string message = BatteryAlert(service).Message;
        Check(message.StartsWith("LAND NOW"), "The battery alert does not start with the action: " + message);
    }

    // Each text of a toast must be readable at the real width: no text is cut, and the toast is not lower than its text.
    private static void ToastTexts(NotificationService service, string log)
    {
        using var owner = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new System.Drawing.Point(-20000, -20000) };
        var handle = owner.Handle;
        var open = (System.Collections.IList)typeof(NotificationToast).GetField("_open", HiddenStatic).GetValue(null);
        var cut = new List<string>();
        NotificationToast.Attach(service, owner);
        (int Height, bool Cut) Show(string title, string message)
        {
            NotificationToast.ShowToast(new Notification { Severity = NotificationSeverity.Critical, Title = title, Message = message });
            var toast = (Form)open[open.Count - 1];
            Application.DoEvents();
            var page = (System.Windows.FrameworkElement)toast.Controls.OfType<System.Windows.Forms.Integration.ElementHost>().Single().Child;
            page.UpdateLayout();
            bool wrong = WpfTree(page).OfType<System.Windows.Controls.TextBlock>().Where(block => block.Text != "").Any(block =>
            {
                var full = new System.Windows.Controls.TextBlock { Text = block.Text, FontFamily = block.FontFamily,
                    FontSize = block.FontSize, FontWeight = block.FontWeight, TextWrapping = System.Windows.TextWrapping.Wrap };
                full.Measure(new System.Windows.Size(block.ActualWidth, double.PositiveInfinity));
                double bottom = block.TransformToAncestor(page).Transform(new System.Windows.Point(0, block.ActualHeight)).Y;
                return full.DesiredSize.Height > block.ActualHeight + 0.5 || bottom > toast.ClientSize.Height + 0.5;
            });
            int height = toast.Height;
            toast.Close();
            return (height, wrong);
        }
        try
        {
            var battery = BatteryAlert(service);
            int small = Show("GPS Critical", "Only 3 satellites visible - position unreliable").Height;
            Check(small == 78, "A short alert has a height of " + small + ", not 78.");
            foreach (var (title, message) in new[]
            {
                (battery.Title, battery.Message),
                ("Link lost: Long range radio on the left wing (192.168.144.100:14750)", "Active link: LTE modem of the second ground computer"),
                ("Aircraft not heard on Long range radio on the left wing", "LTE modem of the second ground computer, Radio of the safety pilot have the aircraft."),
                // The longest reasons that a joystick button can get, and a path of the longest usual length.
                ("Fly follow needs GUID_TIMEOUT from 0.1 s to 30 s: it is the backstop that stops the aircraft when NOMAD or the link stops. " +
                    "Set 0.5 in the Mission Planner parameter page.", "Fly follow"),
                ("ArduPilot brakes for NOMAD's obstacle points when you fly manually only when AVOID_ENABLE includes proximity " +
                    "(bit 1, value 2). Set it in the Mission Planner parameter page.", "Fly follow"),
                ("NOMAD cannot write its log", "C:\\Users\\" + new string('x', 200) + "\\nomad.log: Access to the path is denied."),
            })
            { if (Show(title, message).Cut) { cut.Add(title); } }
            Check(cut.Count == 0, "Toasts with a cut text: " + string.Join(" | ", cut));
            int limit = Show(new string('x', 3000), new string('x', 3000)).Height;
            Check(limit <= 230, "A text without a limit makes a toast of " + limit + " pixels.");
            // Long warnings never push a critical alert off the screen, also on the smallest screen.
            var area = Screen.AllScreens.Select(screen => screen.WorkingArea).OrderBy(screen => screen.Height).First();
            owner.Location = area.Location;
            string text = new string('x', 3000);
            NotificationToast.ShowToast(new Notification { Severity = NotificationSeverity.Critical, Title = "First " + text, Message = text });
            var critical = (Form)open[0];
            for (int i = 0; i < 4; i++)
            { NotificationToast.ShowToast(new Notification { Severity = NotificationSeverity.Warning, Title = i + text, Message = text }); }
            Check(open.Contains(critical) && open.Count >= 2 && open.Cast<Form>().All(toast => area.Contains(toast.Bounds)),
                "A notification is not on the screen of " + area.Height + " pixels: " +
                string.Join(", ", open.Cast<Form>().Select(toast => toast.Bounds)));
        }
        finally { NotificationToast.Detach(); }
    }

    // A real router with two UDP links. Each link has its own sender, which is also the only peer of the link.
    private sealed class RouterFixture : IDisposable
    {
        internal readonly NOMADPlugin Plugin = new NOMADPlugin();
        internal readonly NOMADConfig Config = new NOMADConfig { RouterClientEnabled = true, RouterPreferredLink = "radio",
            RouterLocalPort = FreePort() };
        private readonly Dictionary<string, System.Net.Sockets.UdpClient> _senders = new Dictionary<string, System.Net.Sockets.UdpClient>();
        private readonly MAVLink.MavlinkParse _parse = new MAVLink.MavlinkParse();

        internal RouterFixture()
        {
            foreach (string id in new[] { "radio", "lte" })
            {
                var sender = new System.Net.Sockets.UdpClient(new System.Net.IPEndPoint(System.Net.IPAddress.Loopback, 0));
                _senders[id] = sender;
                Config.RouterLinks.Add(new LinkConfig { Id = id, Name = id, Port = FreePort(), BindAddress = "127.0.0.1",
                    RemoteHost = "127.0.0.1", RemotePort = ((System.Net.IPEndPoint)sender.Client.LocalEndPoint).Port });
            }
            SetHidden(Plugin, "_config", Config);
            CallHidden(Plugin, "InitializeConnectionManager");
            Router.Config.PreferredLinkReconnectDelaySec = 0; // In place of a wait of 10 s. The rules of the router stay.
        }

        internal GroundLinkRouter Router => (GroundLinkRouter)HiddenField(Plugin.ConnectionManager, "_router");
        internal object Link(string id) => ((System.Collections.IEnumerable)HiddenField(Router, "_links")).Cast<object>()
            .Single(link => ((LinkConfig)link.GetType().GetField("Config", Hidden | BindingFlags.Public).GetValue(link)).Id == id);
        internal object Gate => HiddenField(Router, "_gate");

        internal void Heartbeat(params string[] ids)
        {
            foreach (string id in ids)
            { Heartbeat(id, 1, 1, MAVLink.MAV_TYPE.QUADROTOR, MAVLink.MAV_AUTOPILOT.ARDUPILOTMEGA); }
        }

        internal void Heartbeat(string id, byte system, byte component, MAVLink.MAV_TYPE type, MAVLink.MAV_AUTOPILOT autopilot) =>
            Send(id, MAVLink.MAVLINK_MSG_ID.HEARTBEAT, new MAVLink.mavlink_heartbeat_t
            { type = (byte)type, autopilot = (byte)autopilot, mavlink_version = 3 }, system, component);

        // In place of a wait of 3.5 s without the aircraft.
        internal void LoseAircraft(string id)
        {
            lock (Gate)
            {
                var times = (Dictionary<int, double>)HiddenField(Link(id), "Aircraft");
                foreach (int system in times.Keys.ToList()) { times[system] -= 4; }
            }
        }

        internal void Send(string id, MAVLink.MAVLINK_MSG_ID type, object message, byte system = 255, byte component = 190)
        {
            byte[] packet = _parse.GenerateMAVLinkPacket20(type, message, false, system, component);
            _senders[id].Send(packet, packet.Length, "127.0.0.1", Config.RouterLinks.Single(link => link.Id == id).Port);
        }

        internal void Announce()
        {
            using var station = new System.Net.Sockets.UdpClient();
            byte[] packet = _parse.GenerateMAVLinkPacket20(MAVLink.MAVLINK_MSG_ID.HEARTBEAT, new MAVLink.mavlink_heartbeat_t { type = 6 });
            station.Send(packet, packet.Length, "127.0.0.1", Config.RouterLocalPort);
        }

        public void Dispose()
        {
            Plugin.ConnectionManager?.Dispose();
            foreach (var sender in _senders.Values) { sender.Dispose(); }
            NOMADMainScreen.SetStaticConfig(null);
        }
    }

    private static string LinkRow(NotificationService service) =>
        string.Join(" | ", service.Notifications.Select(item => item.Severity + " " + item.Title + ". " + item.Message));

    // The radio loses the aircraft, but the ground radio still sends its status.
    private static void DeafRadio(NotificationService service, string log)
    {
        using var router = new RouterFixture();
        void Status() => router.Send("radio", MAVLink.MAVLINK_MSG_ID.RADIO_STATUS, new MAVLink.mavlink_radio_status_t { rssi = 100 });
        Pump(() => { router.Heartbeat("radio", "lte"); return false; }, 1000);
        Pump(() => { Status(); router.Heartbeat("lte"); return false; }, 300); // The last heartbeat of the radio arrives.
        Check(router.Router.ActiveLink == "radio", "The fixture does not use the radio: " + router.Router.ActiveLink);
        router.LoseAircraft("radio");
        Pump(() =>
        {
            Status(); router.Heartbeat("lte");
            return router.Router.ActiveLink == "lte" && LinkRow(service).Contains("Active link: lte");
        }, 12000);
        Check(LinkRow(service) == "Warning Link lost: radio. Active link: lte",
            "A radio that lost the aircraft shows: " + LinkRow(service));
        CallHidden(router.Plugin, "ApplyRouterClientSettings", true);
        Check(service.Notifications.Count == 0, "The notice of the old router stayed after a restart.");
    }

    // LTE brings only the heartbeats of a sender that is not the aircraft. The router stays on the radio until LTE has the aircraft.
    private static void OtherSenders(NotificationService service, string log)
    {
        void Sender(string name, byte system, byte component, MAVLink.MAV_TYPE type)
        {
            using var router = new RouterFixture();
            void Other()
            {
                router.Send("radio", MAVLink.MAVLINK_MSG_ID.RADIO_STATUS, new MAVLink.mavlink_radio_status_t { rssi = 100 });
                router.Heartbeat("lte", system, component, type, MAVLink.MAV_AUTOPILOT.INVALID);
            }
            Pump(() => { router.Heartbeat("radio"); Other(); return false; }, 1000);
            Pump(() => { Other(); return false; }, 300); // The last heartbeat of the radio arrives.
            Check(LinkRow(service).StartsWith("Info Link connected: radio"), "The fixture does not use the radio: " + LinkRow(service));
            router.LoseAircraft("radio");
            var rows = new HashSet<string>();
            Pump(() => { Other(); rows.Add(LinkRow(service)); return false; }, 1500); // About six ticks.
            Check(router.Router.ActiveLink == "radio", "The router left the radio for a link with only a " + name + ".");
            Check(LinkRow(service) == "Warning Aircraft not heard on radio. No other link has the aircraft.",
                "With only a " + name + " on lte, the row shows: " + LinkRow(service));
            Check(!rows.Any(row => row.Contains("lte has the aircraft")), "A " + name + " counts as the aircraft: " + string.Join(" | ", rows));
            Pump(() => { router.Heartbeat("lte"); return LinkRow(service).Contains("Active link: lte"); }, 3000);
            Check(LinkRow(service) == "Warning Link lost: radio. Active link: lte",
                "The aircraft came on lte, but the row shows: " + LinkRow(service));
        }
        Sender("ground station", 255, 190, MAVLink.MAV_TYPE.GCS);
        Sender("companion computer", 1, 191, MAVLink.MAV_TYPE.ONBOARD_CONTROLLER);
        Sender("gimbal", 1, 154, MAVLink.MAV_TYPE.GIMBAL);
    }

    // Each link has a different aircraft. The operator selects the other one, so no link lost the aircraft.
    private static void NewAircraftSelection(NotificationService service, string log)
    {
        using var router = new RouterFixture();
        int selected = 1;
        router.Plugin.ConnectionManager.SelectedAircraft = () => selected;
        var rows = new HashSet<string>();
        bool Beat(string link)
        {
            router.Heartbeat("radio");
            router.Heartbeat("lte", 2, 1, MAVLink.MAV_TYPE.QUADROTOR, MAVLink.MAV_AUTOPILOT.ARDUPILOTMEGA);
            rows.Add(LinkRow(service));
            return router.Router.ActiveLink == link && LinkRow(service).StartsWith("Info Link connected: " + link);
        }
        Pump(() => { router.Heartbeat("radio"); return LinkRow(service).StartsWith("Info"); }, 5000);
        Pump(() => { Beat("radio"); return false; }, 1000);
        Check(LinkRow(service).StartsWith("Info Link connected: radio"), "The fixture does not use the radio: " + LinkRow(service));
        selected = 2;
        Pump(() => Beat("lte"), 5000);
        Check(LinkRow(service).StartsWith("Info Link connected: lte"), "The new selection shows: " + LinkRow(service));
        Check(!rows.Any(row => row.Contains("Warning")), "A new selection gave a warning: " + string.Join(" | ", rows));
        // No link hears aircraft 1 now. The operator selects it again and must get a warning.
        void Other() => router.Heartbeat("lte", 2, 1, MAVLink.MAV_TYPE.QUADROTOR, MAVLink.MAV_AUTOPILOT.ARDUPILOTMEGA);
        Pump(() => { Other(); return false; }, 4500);
        selected = 1;
        Pump(() => { Other(); return LinkRow(service).StartsWith("Warning"); }, 15000);
        Check(LinkRow(service).StartsWith("Warning Aircraft not heard"),
            "A selected aircraft that no link hears gives no warning: " + LinkRow(service));
    }

    // The operator stops or restarts the router while its status is on the way to the notices.
    private static void StopDuringStatus(NotificationService service, string log)
    {
        using var router = new RouterFixture();
        var manager = router.Plugin.ConnectionManager;
        Pump(() => { router.Heartbeat("radio"); return LinkRow(service).StartsWith("Info"); }, 5000);
        Check(LinkRow(service).StartsWith("Info Link connected: radio"), "The fixture does not use the radio: " + LinkRow(service));
        Task stop = null;
        Action first = () =>
        {
            if (stop != null) { return; }
            stop = Task.Run(() => manager.StopMonitoring()); // It waits for this thread after it clears the router.
            SpinWait.SpinUntil(() => HiddenField(manager, "_router") == null, 3000);
        };
        var status = typeof(MAVLinkConnectionManager).GetField("StatusUpdated", Hidden);
        var notices = (Delegate)status.GetValue(manager);
        var values = notices.GetType().GetMethod("Invoke").GetParameters()
            .Select(value => System.Linq.Expressions.Expression.Parameter(value.ParameterType)).ToArray();
        var call = System.Linq.Expressions.Expression.Invoke(System.Linq.Expressions.Expression.Constant(first));
        status.SetValue(manager, Delegate.Combine(
            System.Linq.Expressions.Expression.Lambda(notices.GetType(), call, values).Compile(), notices));
        Pump(() => { router.Heartbeat("radio"); return stop?.IsCompleted == true; }, 5000);
        Check(stop?.IsCompleted == true && HiddenField(manager, "_router") == null, "The fixture did not stop the router.");
        Check(LinkRow(service).StartsWith("Info Link connected: radio"), "A stop of the router shows: " + LinkRow(service));
    }

    // After a loss, the port opens again and Mission Planner announces itself, but no aircraft answers.
    private static void ReopenedLink(NotificationService service, string log)
    {
        using var router = new RouterFixture();
        Pump(() => { router.Announce(); return false; }, 1000);
        Check(service.Notifications.Count == 0, "A router start without an aircraft shows: " + LinkRow(service));
        Pump(() => { router.Heartbeat("radio"); return LinkRow(service).StartsWith("Info"); }, 5000);
        Pump(() => LinkRow(service).StartsWith("Warning"), 8000);
        Check(LinkRow(service).StartsWith("Warning"), "The loss of the only link shows: " + LinkRow(service));
        string lost = LinkRow(service);
        Pump(() => router.Router.ActiveLink == LinkType.None, 3000);
        lock (router.Gate) { ((IDisposable)router.Link("radio")).Dispose(); }
        Pump(() => { router.Announce(); return router.Router.ActiveLink == "radio"; }, 6000);
        Check(router.Router.ActiveLink == "radio", "The fixture did not announce on the link that opened again.");
        Pump(() => false, 1000); // About four ticks.
        Check(LinkRow(service) == lost, "A silent link that opened again changed the warning to: " + LinkRow(service));
        Pump(() => { router.Heartbeat("radio"); return LinkRow(service).StartsWith("Info"); }, 5000);
        Check(LinkRow(service).StartsWith("Info Link connected: radio"), "The aircraft came back, but the row shows: " + LinkRow(service));
    }

    private static int FreePort()
    {
        using var probe = new System.Net.Sockets.UdpClient(new System.Net.IPEndPoint(System.Net.IPAddress.Loopback, 0));
        return ((System.Net.IPEndPoint)probe.Client.LocalEndPoint).Port;
    }

    // A warning that ended must not stay on the screen.
    private static void EndedFailure(NotificationService service, string log)
    {
        using var owner = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new System.Drawing.Point(-20000, -20000) };
        var handle = owner.Handle;
        var open = (System.Collections.IList)typeof(NotificationToast).GetField("_open", HiddenStatic).GetValue(null);
        NotificationToast.Attach(service, owner);
        try
        {
            service.ShowFailure("Link", "No active link", "radio unavailable");
            Check(open.Count == 1, "The fixture has no toast.");
            service.ShowFailure("Link", "Link connected: radio", "", NotificationSeverity.Info);
            Check(open.Count == 0, "The toast of a failure that ended stayed open.");
        }
        finally { NotificationToast.Detach(); }
    }

    // The camera fails on its own thread, after Start returned.
    private static void CameraOff(NotificationService service, string log)
    {
        using var hud = new PictureBox();
        int shown = 0;
        service.NotificationAdded += (sender, args) => shown++;
        var plugin = new NOMADPlugin();
        using var tools = new ToolStripMenuItem("Tools");
        CallHidden(plugin, "AddHudVideoItem", tools);
        string Item() { CallHidden(tools, "OnDropDownShow", EventArgs.Empty); return tools.DropDownItems[0].Text; }
        for (int i = 0; i < 3; i++)
        {
            using var release = new ManualResetEventSlim();
            using var video = new HudVideoPlayer(hud, frame => { }, () => null,
                () => { release.Wait(5000); throw new IOException("Camera is off"); });
            SetHidden(plugin, "_hudVideo", video);
            video.Start("fixture");
            Check(video.IsActive && Item() == "Stop HUD Video", "The menu does not show that the HUD video runs.");
            release.Set();
            Pump(() => !video.IsActive);
            Check(!video.IsActive && Item() == "Start HUD Video", "The menu does not show that the HUD video stopped.");
        }
        Check(Shows(service, "HUD video failed", "Camera is off"), "A camera that is off gave no notification.");
        Check(shown == 1, "A camera that fails three times in a short time gave " + shown + " notifications, not 1.");
    }

    // Without these parts NOMAD looks as if it is not installed, so the operator must get the cause.
    private static void FailedStart(NotificationService service, string log)
    {
        var plugin = new NOMADPlugin();
        // A host without its windows: each part below fails in the host.
        var host = System.Runtime.Serialization.FormatterServices.GetUninitializedObject(
            typeof(MissionPlanner.Plugin.PluginHost));
        typeof(MissionPlanner.Plugin.Plugin).GetProperty("Host").GetSetMethod(true).Invoke(plugin, new[] { host });
        var missing = new List<string>();
        foreach (var part in new[] { ("AddMainMenuItems", "NOMAD menu failed"),
            ("AddFlightDataMenuItems", "NOMAD items of the map menu failed"),
            ("AttachFlightDataPins", "Geo snapshot pins on the map failed") })
        {
            try { CallHidden(plugin, part.Item1); }
            catch (Exception error) { missing.Add(part.Item1 + " stops the start: " + error.GetBaseException().Message); continue; }
            if (!Shows(service, part.Item2)) { missing.Add(part.Item1 + " gave no notification"); }
        }
        Check(missing.Count == 0, string.Join("; ", missing));
        Check(ReadLog(log).Contains("BuildMainMenu"), "The log does not have the full error of the menu.");
    }

    // An error in the middle must not leave a part of a menu, or "fly to here" without its check. The parts are independent.
    private static void HalfMenu(NotificationService service, string log)
    {
        var instance = global::MissionPlanner.MainV2.instance; var view = global::MissionPlanner.MainV2.View;
        using var strip = new MenuStrip();
        using var mapMenu = new ContextMenuStrip();
        using var map = new MissionPlanner.Controls.myGMAP();
        using var session = new CancellationTokenSource();
        strip.Items.Add("HELP"); mapMenu.Items.Add("Fly To Here");
        // The types of Mission Planner without their constructors, which start Mission Planner.
        T Raw<T>() => (T)System.Runtime.Serialization.FormatterServices.GetUninitializedObject(typeof(T));
        var main = Raw<global::MissionPlanner.MainV2>(); var flightData = Raw<global::MissionPlanner.GCSViews.FlightData>();
        GC.SuppressFinalize(main); GC.SuppressFinalize(flightData);
        typeof(Form).GetConstructor(Type.EmptyTypes).Invoke(main, null);
        main.MainMenuStrip = strip; flightData.contextMenuStripMap = mapMenu; flightData.gMapControl1 = map;
        main.FlightData = flightData;
        var plugin = new NOMADPlugin();
        typeof(MissionPlanner.Plugin.Plugin).GetProperty("Host").GetSetMethod(true)
            .Invoke(plugin, new object[] { new MissionPlanner.Plugin.PluginHost() });
        global::MissionPlanner.MainV2.instance = main;
        try
        {
            CallHidden(plugin, "AddMainMenuItems"); // Without a configuration, the menu fails in the middle.
            Check(Shows(service, "NOMAD menu failed") && strip.Items.Count == 1, "A part of the NOMAD menu stays: " + strip.Items.Count);

            mapMenu.ItemAdded += (sender, args) =>
            { if (args.Item.Text.StartsWith("NOMAD: fly")) { throw new InvalidOperationException("Item cause"); } };
            CallHidden(plugin, "AddFlightDataMenuItems");
            Check(Shows(service, "NOMAD items of the map menu failed", "Item cause") && mapMenu.Items.Count == 1,
                "A part of the map menu stays: " + string.Join("; ", mapMenu.Items.Cast<ToolStripItem>().Select(item => item.Text)));

            SetHidden(plugin, "_videoShutdown", session); SetHidden(plugin, "_config", new NOMADConfig());
            global::MissionPlanner.MainV2.View = Raw<MissionPlanner.Controls.MainSwitcher>(); // Without its list of pages.
            Check(plugin.Loaded() && Shows(service, "NOMAD page registration failed") &&
                map.Overlays.Any(layer => layer.Id == FlightDataPins.OverlayId), "A failed page also removed the map pins.");
        }
        finally
        {
            FlightDataPins.Detach(); NOMADMainScreen.SetStaticConfig(null);
            global::MissionPlanner.MainV2.instance = instance; global::MissionPlanner.MainV2.View = view;
        }
    }

    private sealed class BrokenPage : UserControl { public BrokenPage() { throw new InvalidOperationException("Page cause"); } }

    private static void FailedPages(NotificationService service, string log)
    {
        var previous = global::MissionPlanner.MainV2.View;
        using var root = new UserControl();
        using var session = new CancellationTokenSource();
        var switcher = new MissionPlanner.Controls.MainSwitcher(root);
        switcher.screens.Add(new MissionPlanner.Controls.MainSwitcher.Screen("NOMAD", typeof(BrokenPage), false));
        global::MissionPlanner.MainV2.View = switcher;
        try
        {
            var plugin = new NOMADPlugin();
            SetHidden(plugin, "_videoShutdown", session);
            CallHidden(plugin, "ShowMainScreen");
            Check(Shows(service, "NOMAD page failed", "Page cause"), "A NOMAD page that did not open gave no notification.");
        }
        finally { global::MissionPlanner.MainV2.View = previous; NOMADMainScreen.SetStaticConfig(null); }
    }

    private static void FailedLinkWindow(NotificationService service, string log)
    {
        using var session = new CancellationTokenSource();
        using var manager = new MAVLinkConnectionManager();
        var plugin = new NOMADPlugin();
        SetHidden(plugin, "_videoShutdown", session);
        SetHidden(plugin, "_connectionManager", manager);
        CallHidden(plugin, "ShowLinkHealthPanel"); // Without a configuration, the panel cannot open.
        Check(Shows(service, "Link status window failed"), "A window that did not open gave no notification.");
    }

    private static string ReadLog(string path)
    {
        Check(Log.Flush(30000), "The log did not finish.");
        return File.ReadAllText(path);
    }

    private static void Pump(Func<bool> done, int milliseconds = 3000)
    {
        var clock = Stopwatch.StartNew();
        while (!done() && clock.ElapsedMilliseconds < milliseconds) { Application.DoEvents(); Thread.Sleep(5); }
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
