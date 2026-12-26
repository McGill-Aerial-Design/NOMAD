// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Threading;
using System.Windows.Forms;
using MissionPlanner;
using MissionPlanner.Controls;
using MissionPlanner.Utilities;
using Newtonsoft.Json.Linq;
using NOMAD.MissionPlanner;

internal static partial class PluginUiTests
{
    private const BindingFlags Hidden = BindingFlags.Instance | BindingFlags.NonPublic;
    [DllImport("user32.dll")]
    private static extern IntPtr GetForegroundWindow();
    [DllImport("user32.dll")]
    private static extern IntPtr GetDesktopWindow();
    [DllImport("user32.dll")]
    private static extern uint GetWindowThreadProcessId(IntPtr window, out uint process);

    [STAThread]
    private static int Main(string[] args)
    {
        AppDomain.CurrentDomain.AssemblyResolve += (sender, request) =>
        {
            string name = new AssemblyName(request.Name).Name;
            string path = Path.Combine(args[0], name == "MissionPlanner" ? name + ".exe" : name + ".dll");
            return File.Exists(path) ? Assembly.LoadFrom(path) : null;
        };
        using var finished = new ManualResetEventSlim();
        var main = Thread.CurrentThread;
        new Thread(() => Watchdog(main, finished)) { IsBackground = true }.Start();
        try { Run(args[1]); return 0; }
        catch (Exception error) { Console.Error.WriteLine(error); return 1; }
        finally { finished.Set(); }
    }

    // The gate takes seconds; a blocked UI thread must fail with its stack instead of hanging the build.
    private static void Watchdog(Thread main, ManualResetEventSlim finished)
    {
        if (finished.Wait(TimeSpan.FromSeconds(120))) { return; }
        string stack;
#pragma warning disable 618 // Suspend is the only way to read another thread's stack on .NET Framework.
        try
        {
            main.Suspend();
            try { stack = new System.Diagnostics.StackTrace(main, false).ToString(); }
            finally { main.Resume(); }
        }
#pragma warning restore 618
        catch (Exception error) { stack = "unavailable: " + error.Message; }
        Console.Error.WriteLine("UI gate exceeded 120 s; UI thread stack:" + Environment.NewLine + stack);
        Environment.Exit(1);
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Run(string directory)
    {
        Settings.CustomUserDataDirectory = directory;
        Settings.AppConfigName = "NOMAD-UI-Tests";
        Settings.FileName = Path.Combine(directory, "host.xml");
        int selections = 0;
        NOMADMainScreen.SetVideoInputSelection((config, name) => { selections++; return true; });
        var cachedSelection = NOMADMainScreen.SelectVideoInput;
        NOMADMainScreen.SetVideoInputSelection(null);
        Check(!cachedSelection(new NOMADConfig(), "retired") && selections == 0,
            "A cached video selector invoked the retired plugin callback.");
        // Off-screen captures need no GPU; a busy desktop GPU blocked the 3D map capture without end. CI is software.
        System.Windows.Media.RenderOptions.ProcessRenderMode = System.Windows.Interop.RenderMode.SoftwareOnly;
        ForegroundCheck();
        Gesture();
        Menu();
        NotificationRows();
        NotificationClockAndLayout(directory);
        ToastAttachmentLifetime();
        ToastFocus();
        QueuedUiUpdates();
        ErrorReports(directory);
        FlightDataMenuLifetime();
        SameScreen();
        SameViewNavigation(directory);
        VideoSourceCalibration(directory);
        ModelCatalogNavigation(directory);
        MapViewerRender(directory);
        MapViewerAsyncRefresh();
        TextWithoutAccessKeys();
        PayloadConfirmationWindow();
        var padded = new System.Windows.Controls.Grid { Margin = new System.Windows.Thickness(12) };
        using (var bridge = WpfUi.Host(padded))
        { Check(padded.Margin == new System.Windows.Thickness(12), "The native bridge removed the WPF page padding."); }
        ThemeContrast();
        ArmTable();
        Check(!System.Windows.Input.KeyboardNavigation.GetIsTabStop(new JoystickPad(0)), "Tab stops at the pad, which has no function for a key.");
        ArmAcrossLinks();
        ArmWithoutScreen();
        ArmWithPlugin();
        OwnSimulation(directory);
        HeaderOnScreen();
        LongMenu();
        FieldLabels();
        Theme(directory);
        SettingsWarning(directory);
        SettingsInputPause();
        GimbalScreenAxes();
        GimbalPreferenceFailure(directory);
        HeldArrowKeyMovesNoControl();
        GimbalSelectedModeAtOpen();
        RefusedGimbalClickNotifies();
        TerminationInstructionFits();
        InputEditorInterpretation(directory);
        InputEditorFault(directory);
        InputEditorEscape(directory);
        using (var form = new InactiveRenderForm { ClientSize = new Size(300, 120), StartPosition = FormStartPosition.Manual,
            Location = new Point(-2000, -2000), ShowInTaskbar = false })
        using (var controller = new TerminationController(new NOMADConfig()))
        using (var widget = new TerminationWidget(controller, CancellationToken.None))
        {
            Check(widget.Visibility == System.Windows.Visibility.Collapsed,
                "The termination card showed without an aircraft that has the firmware.");
            Check(!widget.Contains(Point.Empty), "A termination card without a host window accepted the cursor.");
            form.Controls.Add(WpfUi.Host(widget));
            Check(!widget.IsForeground(), "An inactive owned form was eligible for termination keys.");
            widget.SampleState(false, true, true, 0);
            Check(widget.PendingReview.IsCompleted, "An ineligible widget began a review.");
            form.Show(); Application.DoEvents();
            Check(widget.Visibility == System.Windows.Visibility.Collapsed,
                "The hosted termination card showed without the firmware.");
            typeof(TerminationController).GetField("_installed", Hidden).SetValue(controller, true);
            var appear = System.Diagnostics.Stopwatch.StartNew();
            while (widget.Visibility != System.Windows.Visibility.Visible && appear.ElapsedMilliseconds < 5000)
            { Application.DoEvents(); Thread.Sleep(10); }
            Check(widget.Visibility == System.Windows.Visibility.Visible,
                "The hosted termination card did not show itself when the firmware was found.");
            widget.UpdateLayout();
            Check(!widget.IsForeground(), "An inactive shown form was eligible for termination keys.");
            var inside = widget.PointToScreen(new System.Windows.Point(widget.ActualWidth / 2, widget.ActualHeight / 2));
            var outside = widget.PointToScreen(new System.Windows.Point(widget.ActualWidth + 4, widget.ActualHeight / 2));
            Check(widget.Contains(new Point((int)inside.X, (int)inside.Y)) &&
                !widget.Contains(new Point((int)outside.X, (int)outside.Y)),
                "The termination hover test did not follow the card bounds.");
            var sampler = (System.Windows.Forms.Timer)typeof(TerminationWidget).GetField("_timer", Hidden).GetValue(widget);
            Check(sampler.Enabled, "A hosted termination card does not sample the Shift keys.");
            widget.Dispose();
            Check(!sampler.Enabled, "A disposed termination card still samples the Shift keys.");
        }
        int interactionSamples = 0;
        using (var widget = new TerminationWidget(null, CancellationToken.None,
            canInteract: () => { interactionSamples++; return false; }))
        {
            typeof(TerminationWidget).GetMethod("Sample", Hidden).Invoke(widget, new object[] { null, EventArgs.Empty });
            Check(interactionSamples == 1 && widget.PendingReview.IsCompleted,
                "Native timer bypassed the widget interaction predicate");
        }
        Console.WriteLine("PASS native menu/navigation, actual host theme, gesture and inactive-widget checks");
    }

    private static void Check(bool condition, string message)
    { if (!condition) { throw new InvalidOperationException(message); } }

    private static void QueuedUiUpdates()
    {
        using var owner = new Control();
        var run = typeof(NOMADConfig).Assembly.GetType("NOMAD.MissionPlanner.UiAsync", true).GetMethod("RunSync");
        bool premature = false;
        var earlyWorker = new Thread(() => run.Invoke(null,
            new object[] { owner, (Action)(() => premature = true), "before handle" }));
        earlyWorker.IsBackground = true;
        earlyWorker.Start();
        Check(earlyWorker.Join(2000), "Pre-handle UI callback blocked its worker.");
        Check(!premature && !owner.IsHandleCreated, "UI callback ran on a worker before its owner had a handle.");
        var handle = owner.Handle;
        int unhandled = 0;
        bool completed = false;
        Exception workerError = null;
        ThreadExceptionEventHandler onError = (sender, args) => unhandled++;
        Application.ThreadException += onError;
        try
        {
            var worker = new Thread(() =>
            {
                try
                {
                    run.Invoke(null, new object[] { owner, (Action)(() => throw new Exception("fixture")), "throw" });
                    run.Invoke(null, new object[] { owner, (Action)(() => completed = true), "complete" });
                }
                catch (Exception error) { workerError = error; }
            });
            worker.IsBackground = true;
            worker.Start();
            Check(worker.Join(2000), "UI worker blocked while queueing updates.");
            Check(workerError == null, "Queueing a UI update failed: " + workerError);
            var deadline = System.Diagnostics.Stopwatch.StartNew();
            while (!completed && deadline.ElapsedMilliseconds < 2000) { Application.DoEvents(); Thread.Sleep(1); }
            Check(completed && unhandled == 0, "Queued UI error escaped the guard or prevented the next update.");
            run.Invoke(null, new object[] { owner, (Action)(() => completed = false), "retire" });
            owner.Dispose();
            run.Invoke(null, new object[] { owner, (Action)(() => completed = true), "disposed" });
            Check(!completed, "Disposed owner accepted a UI update.");
        }
        finally { Application.ThreadException -= onError; }
    }

    private static void NotificationRows()
    {
        using var service = new NotificationService();
        using var panel = new NotificationPanel(service);
        service.AddNotification(NotificationSeverity.Info, NotificationCategory.System, "Before host", "Fixture");
        var list = (System.Windows.Controls.StackPanel)typeof(NotificationPanel).GetField("_notificationListPanel", Hidden).GetValue(panel);
        Check(list.Children.Count == 1 && ReferenceEquals(((System.Windows.FrameworkElement)list.Children[0]).Tag, service.Notifications[0]),
            "An unhosted panel did not load the current notification snapshot.");
        var old = (System.Windows.FrameworkElement)list.Children[0];
        panel.RefreshNotificationList();
        Check(old.Parent == null && list.Children.Count == 1, "Notification refresh retained an attached obsolete row.");
        var older = service.Notifications[0];
        older.Timestamp = DateTime.Now.AddMinutes(-1);
        service.AddNotification(NotificationSeverity.Critical, NotificationCategory.System, "Newest", "Fixture");
        var newest = service.Notifications[0];
        newest.Timestamp = older.Timestamp.AddHours(-1);
        panel.RefreshNotificationList();
        panel.Measure(new System.Windows.Size(700, 400)); panel.Arrange(new System.Windows.Rect(0, 0, 700, 400));
        list.UpdateLayout();
        var newestRow = list.Children.Cast<System.Windows.FrameworkElement>().Single(row => ReferenceEquals(row.Tag, newest));
        var olderRow = list.Children.Cast<System.Windows.FrameworkElement>().Single(row => ReferenceEquals(row.Tag, older));
        Check(list.Children.IndexOf(newestRow) < list.Children.IndexOf(olderRow),
            "Newest notification was below the older row.");
        for (int index = 0; index < 55; index++)
        { service.AddNotification(NotificationSeverity.Info, NotificationCategory.System, "Row " + index, "Fixture"); }
        Check(list.Children.Count == 50, "Notification rows exceeded their visible bound.");
        var rows = list.Children.Cast<System.Windows.FrameworkElement>().ToArray();
        var worker = new Thread(() =>
            service.AddNotification(NotificationSeverity.Warning, NotificationCategory.System, "Queued", "Fixture"));
        worker.IsBackground = true;
        worker.Start();
        Check(worker.Join(2000), "Notification publisher blocked the UI.");
        service.ClearAll();
        Application.DoEvents();
        Check(list.Children.Count == 0 && rows.All(row => row.Parent == null),
            "A queued notification returned after Clear or removed rows stayed attached.");
    }

    private static void NotificationClockAndLayout(string directory)
    {
        using var service = new NotificationService();
        service.AddNotification(NotificationSeverity.Warning, NotificationCategory.System, "Clock", "First warning");
        var cooldowns = (System.Collections.IDictionary)typeof(NotificationService)
            .GetField("_lastNotificationTime", Hidden).GetValue(service);
        Check(cooldowns["System_Clock"] is long, "Warning cooldown does not use a monotonic clock");
        cooldowns["System_Clock"] = System.Diagnostics.Stopwatch.GetTimestamp() - 29 * System.Diagnostics.Stopwatch.Frequency;
        service.AddNotification(NotificationSeverity.Warning, NotificationCategory.System, "Clock", "Too soon");
        Check(service.Notifications.Count == 1, "Warning cooldown admitted an early repeat");
        cooldowns["System_Clock"] = System.Diagnostics.Stopwatch.GetTimestamp() - 31 * System.Diagnostics.Stopwatch.Frequency;
        service.AddNotification(NotificationSeverity.Warning, NotificationCategory.System, "Clock", "Elapsed repeat");
        Check(service.Notifications.Count == 2, "Elapsed warning cooldown still suppressed a repeat");
        service.ClearAll();
        const string title = "Battery warning: review the aircraft before continuing";
        const string message = "Battery voltage is below the configured warning level. Check the aircraft's voltage " +
            "and remaining capacity, then follow the operator procedure. Keep the full warning visible while resizing this window.";
        service.AddNotification(NotificationSeverity.Warning, NotificationCategory.Battery, title, message);
        using var panel = new NotificationPanel(service);
        Capture(panel, directory, "notifications-narrow.png", new Size(380, 520));
        var list = (System.Windows.Controls.StackPanel)typeof(NotificationPanel).GetField("_notificationListPanel", Hidden).GetValue(panel);
        var row = (System.Windows.FrameworkElement)list.Children[0];
        var body = WpfTree(row).OfType<System.Windows.Controls.TextBlock>().SingleOrDefault(label => label.Text == message);
        Check(body != null, "Notification permanently truncated its message");
        Check(body.ActualHeight >= body.DesiredSize.Height &&
            body.TransformToAncestor(row).TransformBounds(new System.Windows.Rect(body.RenderSize)).Bottom <= row.ActualHeight,
            "Narrow notification clipped its wrapped message");
        double narrowHeight = row.ActualHeight;
        Capture(panel, directory, "notifications-wide.png", new Size(760, 460));
        Check(row.ActualHeight < narrowHeight && body.ActualHeight >= body.DesiredSize.Height,
            "Notification did not reflow after widening the window");
    }

    private static void ToastAttachmentLifetime()
    {
        using var owner = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new Point(-20000, -20000) };
        using var first = new NotificationService();
        using var second = new NotificationService();
        var handle = owner.Handle;
        var open = (System.Collections.IList)typeof(NotificationToast)
            .GetField("_open", BindingFlags.Static | BindingFlags.NonPublic).GetValue(null);
        try
        {
            foreach (bool sameService in new[] { false, true })
            {
                NotificationToast.Attach(first, owner);
                var worker = new Thread(() => first.AddNotification(NotificationSeverity.Warning,
                    NotificationCategory.System, "Retired " + sameService, "Fixture")) { IsBackground = true };
                worker.Start();
                Check(worker.Join(2000), "Toast publisher blocked while queueing a callback");
                var current = sameService ? first : second;
                NotificationToast.Attach(current, owner);
                Application.DoEvents();
                Check(open.Count == 0, "A queued warning crossed notification attachments");
                current.AddNotification(NotificationSeverity.Warning, NotificationCategory.System,
                    "Current " + sameService, "Fixture");
                Check(open.Count == 1, "Current attachment stopped displaying warnings");
                var toast = (Form)open[0];
                NotificationToast.Detach();
                Check(open.Count == 0 && toast.IsDisposed, "Detaching retained its toast or form resources");
            }
        }
        finally { NotificationToast.Detach(); }
    }

    [DllImport("user32.dll")]
    private static extern IntPtr SetActiveWindow(IntPtr window);
    [DllImport("user32.dll")]
    private static extern int GetWindowLong(IntPtr window, int index);

    [DllImport("user32.dll")]
    private static extern int GetWindowThreadProcessId(IntPtr window, out int process);

    private static bool OwnForeground()
    {
        GetWindowThreadProcessId(GetForegroundWindow(), out int process);
        return process == System.Diagnostics.Process.GetCurrentProcess().Id;
    }

    // A different program or a locked session can take the focus at any time. So the test fails when a toast has the focus,
    // and looks for the focus of the text box only while this program is in the foreground.
    private static void ToastFocus()
    {
        using var owner = new QuietForm { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new Point(-20000, -20000) };
        var typing = new TextBox();
        owner.Controls.Add(typing);
        using var service = new NotificationService();
        var open = (System.Collections.IList)typeof(NotificationToast)
            .GetField("_open", BindingFlags.Static | BindingFlags.NonPublic).GetValue(null);
        void Alert(NotificationSeverity severity, string title) =>
            service.AddNotification(severity, NotificationCategory.Battery, title, "Fixture");
        void Focused(string step)
        {
            // Only a lasting loss counts: the foreground can change between the two reads.
            bool Kept() => !open.Cast<Form>().Any(toast => toast.ContainsFocus) && (typing.Focused || !OwnForeground());
            var clock = System.Diagnostics.Stopwatch.StartNew();
            do { Application.DoEvents(); }
            while (!Kept() && clock.ElapsedMilliseconds < 1000);
            Check(Kept(), step + " took the keyboard focus from Mission Planner.");
        }
        System.Windows.Forms.Timer DismissTimer(Form toast) =>
            (System.Windows.Forms.Timer)toast.GetType().GetField("_dismissTimer", Hidden).GetValue(toast);
        try
        {
            owner.Show();
            typing.Focus();
            Focused("The fixture");
            NotificationToast.Attach(service, owner);
            foreach (var severity in new[] { NotificationSeverity.Warning, NotificationSeverity.Critical })
            {
                Alert(severity, "Focus " + severity);
                var toast = (Form)open[0];
                DismissTimer(toast).Stop();
                Focused("A " + severity + " toast");
                const int ExtendedStyle = -20, TopMost = 8;
                Check((GetWindowLong(toast.Handle, ExtendedStyle) & TopMost) != 0, "A toast is not above other windows.");
                DismissTimer(toast).Interval = 1; DismissTimer(toast).Start();
                var clock = System.Diagnostics.Stopwatch.StartNew();
                while (open.Count > 0 && clock.ElapsedMilliseconds < 5000) { Application.DoEvents(); Thread.Sleep(5); }
                Application.DoEvents(); // After a stall, the timer is due and this loop has ended.
                Check(open.Count == 0, "The timer did not close the toast.");
                Focused("The end of a " + severity + " toast");
            }
            for (int i = 0; i < 5; i++)
            {
                Alert(NotificationSeverity.Warning, "Row " + i);
                DismissTimer((Form)open[open.Count - 1]).Stop();
                Focused("Toast " + i);
            }
            Check(open.Count == 4, "Five alerts gave " + open.Count + " toasts, not 4.");
            // A click makes the toast active and closes it. The focus must go back, and not to the next toast.
            var clicked = (Form)open[3];
            SetActiveWindow(clicked.Handle);
            Check(!typing.Focused, "The fixture did not make the toast active.");
            var body = (System.Windows.UIElement)clicked.Controls.OfType<System.Windows.Forms.Integration.ElementHost>().Single().Child;
            body.RaiseEvent(new System.Windows.Input.MouseButtonEventArgs(System.Windows.Input.Mouse.PrimaryDevice, 0,
                System.Windows.Input.MouseButton.Left) { RoutedEvent = System.Windows.UIElement.MouseLeftButtonUpEvent });
            Check(open.Count == 3 && clicked.IsDisposed, "A click did not close the toast.");
            Focused("The end of a clicked toast");
            NotificationToast.Detach();
            Check(open.Count == 0, "Detaching kept a toast.");
            Focused("Detaching the toasts");
        }
        finally { NotificationToast.Detach(); }
    }

    private static void FlightDataMenuLifetime()
    {
        using var menu = new ContextMenuStrip();
        var hostItem = menu.Items.Add("Host action");
        var plugin = new NOMADPlugin();
        var owned = new[] { new ToolStripMenuItem("NOMAD fixture"), new ToolStripMenuItem("NOMAD fixture 2") };
        int disposed = 0;
        foreach (var item in owned) { item.Disposed += (sender, args) => disposed++; }
        menu.Items.AddRange(owned);
        typeof(NOMADPlugin).GetField("_flightDataMenuItems", Hidden).SetValue(plugin, owned);
        var stop = typeof(NOMADPlugin).GetMethod("StopCustomControls", Hidden);
        stop.Invoke(plugin, null);
        stop.Invoke(plugin, null);
        Check(menu.Items.Count == 1 && ReferenceEquals(menu.Items[0], hostItem) &&
            disposed == 2 && !hostItem.IsDisposed,
            $"Plugin cleanup retained menus or removed a host item: count={menu.Items.Count}, " +
            $"owned disposed={disposed}, host disposed={hostItem.IsDisposed}.");
    }

    // The timer of the editor runs 20 times in a second, so an error must end Listen and give its cause one time.
    private static void InputEditorFault(string directory)
    {
        using var editor = new InputBindingEditorForm(new NOMADConfig(), -1);
        FieldInfo Field(string name) => typeof(InputBindingEditorForm).GetField(name, Hidden);
        var pending = new InputListenState(System.Diagnostics.Stopwatch.GetTimestamp());
        Field("_listen").SetValue(editor, pending);
        object button = Field("_listenButton").GetValue(editor);
        Field("_listenButton").SetValue(editor, null);
        string cause = null;
        try { typeof(InputBindingEditorForm).GetMethod("PollListen", Hidden).Invoke(editor, new object[] { editor, EventArgs.Empty }); }
        catch (TargetInvocationException error) { cause = error.InnerException.Message; }
        finally { Field("_listenButton").SetValue(editor, button); }
        string status = ((System.Windows.Controls.TextBlock)Field("_status").GetValue(editor)).Text;
        Check(cause == null && !pending.Active && Field("_listen").GetValue(editor) == null &&
            status.StartsWith("Listening failed: ", StringComparison.Ordinal),
            "An error of Listen left the editor: " + cause + " / " + status);

        // A value that the operator typed wrong is not an error of NOMAD: only the editor shows it.
        var logPath = typeof(NOMADConfig).Assembly.GetType("NOMAD.MissionPlanner.Log", true)
            .GetField("_logPath", BindingFlags.Static | BindingFlags.NonPublic);
        object previous = logPath.GetValue(null);
        string log = Path.Combine(directory, "input-editor.log");
        File.WriteAllText(log, ""); Log.Flush(5000); logPath.SetValue(null, log);
        try
        {
            typeof(InputBindingEditorForm).GetMethod("SetSource", Hidden).Invoke(editor, new object[] { "Axis" });
            ((System.Windows.Controls.TextBox)Field("_deadzone").GetValue(editor)).Text = "wide";
            var parts = WpfTree(editor.Controls.OfType<System.Windows.Forms.Integration.ElementHost>().Single().Child).ToList();
            parts.OfType<System.Windows.Controls.Button>().Single(item => Equals(item.Content, "Use control"))
                .RaiseEvent(new System.Windows.RoutedEventArgs(System.Windows.Controls.Primitives.ButtonBase.ClickEvent));
            Check(Log.Flush(30000), "The log of the editor did not finish.");
            string logged = File.ReadAllText(log);
            Check(parts.OfType<System.Windows.Controls.TextBlock>().Any(item => item.Text == "Enter a deadzone from 0 to 0.5. " +
                    WpfNumberBox.DecimalHint(System.Globalization.CultureInfo.CurrentCulture)) &&
                !logged.Contains("ERROR"), "A wrong deadzone is not in the editor, or it is an error in the log: " + logged);
        }
        finally { Log.Flush(5000); logPath.SetValue(null, previous); }
    }

    // Escape closes an open list and keeps the editor with its changes. The next Escape closes the editor.
    private static void InputEditorEscape(string directory)
    {
        using var editor = new InputBindingEditorForm(new NOMADConfig(), -1)
        { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual, Location = new Point(-20000, -20000) };
        editor.Show(); Application.DoEvents();
        var source = (System.Windows.Controls.ComboBox)typeof(InputBindingEditorForm).GetField("_source", Hidden).GetValue(editor);
        void Escape()
        {
            var key = new System.Windows.Input.KeyEventArgs(System.Windows.Input.Keyboard.PrimaryDevice,
                System.Windows.PresentationSource.FromVisual(source), 0, System.Windows.Input.Key.Escape)
            { RoutedEvent = System.Windows.Input.Keyboard.PreviewKeyDownEvent };
            source.RaiseEvent(key);
            if (key.Handled) { return; }
            key.RoutedEvent = System.Windows.Input.Keyboard.KeyDownEvent; source.RaiseEvent(key);
        }
        source.IsDropDownOpen = true;
        Check(source.IsDropDownOpen, "The list did not open.");
        Escape();
        Check(!source.IsDropDownOpen && editor.Visible, "Escape for an open list: list open " + source.IsDropDownOpen +
            ", editor open " + editor.Visible);
        Escape();
        Check(!editor.Visible && editor.DialogResult == DialogResult.Cancel, "Escape did not close the editor.");
    }

    private static void InputEditorInterpretation(string directory)
    {
        foreach (string source in InputBinding.Sources)
        {
            var config = new NOMADConfig { ActuatorDefinitions = JArray.Parse("[{\"id\":\"payload\",\"name\":\"Example payload\",\"behavior\":\"ServoToggle\",\"channel\":1,\"safe_pwm\":1000}]") };
            config.Inputs.Add(JObject.FromObject(new InputBinding { Id = "stable", Name = "Named control", Device = "missing device",
                Source = source, Action = source == "Axis" ? "gimbal:pitch" : "payload:safe" }));
            using var editor = new InputBindingEditorForm(config, 0);
            var sourceChoice = (System.Windows.Controls.ComboBox)typeof(InputBindingEditorForm).GetField("_source", Hidden).GetValue(editor);
            var selected = (KeyValuePair<string, string>)sourceChoice.SelectedItem;
            Check(selected.Key == source && selected.Value == InputBindingEditorForm.SourceLabel(source), "Friendly source label changed persisted source identity.");
            var candidate = (JArray)typeof(InputBindingEditorForm).GetMethod("BuildCandidate", Hidden).Invoke(editor, null);
            Check(candidate[0]["Id"].Value<string>() == "stable" && candidate[0]["Source"].Value<string>() == source,
                "Input editor roundtrip changed source or stable identity.");
            var actions = (System.Windows.Controls.ComboBox)typeof(InputBindingEditorForm).GetField("_action", Hidden).GetValue(editor);
            Check(actions.Items.Cast<KeyValuePair<string, string>>().Any(item => item.Key == "nomad:detect") == (source != "Axis"),
                "NOMAD actions must be offered for buttons and switches only: " + source);
            var device = (System.Windows.Controls.ComboBox)typeof(InputBindingEditorForm).GetField("_device", Hidden).GetValue(editor);
            Check(((KeyValuePair<string, string>)device.SelectedItem).Value.StartsWith("Unavailable:"), "Missing device was not visibly unavailable.");
            var axisDetection = new InputListenState(System.Diagnostics.Stopwatch.GetTimestamp());
            typeof(InputListenState).GetProperty("Axis", Hidden).SetValue(axisDetection, "Y");
            typeof(InputBindingEditorForm).GetMethod("ApplyDetection", Hidden).Invoke(editor, new object[] { axisDetection, source == "ButtonPair" });
            string interpreted = ((KeyValuePair<string, string>)sourceChoice.SelectedItem).Key;
            Check(interpreted == (source == "Button" ? "Axis" : source), "Listen changed an explicit switch interpretation or a paired endpoint.");
            var listenField = typeof(InputBindingEditorForm).GetField("_listen", Hidden);
            var pending = new InputListenState(System.Diagnostics.Stopwatch.GetTimestamp()); listenField.SetValue(editor, pending);
            sourceChoice.SelectedItem = InputBindingEditorForm.SourceChoices[interpreted == "Button" ? 2 : 0];
            Check(!pending.Active && listenField.GetValue(editor) == null &&
                !((System.Windows.Controls.Button)typeof(InputBindingEditorForm).GetField("_stopListen", Hidden).GetValue(editor)).IsEnabled,
                "Changing input type did not cancel and clean up Listen.");
            pending = new InputListenState(System.Diagnostics.Stopwatch.GetTimestamp()); listenField.SetValue(editor, pending);
            device.Items.Add(new KeyValuePair<string, string>("another missing", "Unavailable: another missing"));
            device.SelectedIndex = device.Items.Count - 1;
            Check(!pending.Active && listenField.GetValue(editor) == null, "Changing device did not retire Listen.");
            typeof(InputBindingEditorForm).GetMethod("SetSource", Hidden).Invoke(editor, new object[] { source });
            typeof(InputBindingEditorForm).GetMethod("UpdateSource", Hidden).Invoke(editor,
                new object[] { source == "Axis" ? "gimbal:pitch" : "payload:safe", "" });
            Capture(editor, directory, "input-" + source + ".png", editor.Size);
            Check(WpfVisualTree(sourceChoice).OfType<System.Windows.Controls.TextBlock>()
                .Any(text => text.Text == InputBindingEditorForm.SourceLabel(source)),
                "Input selector displayed its persisted object instead of the friendly source label.");
            editor.Scale(new SizeF(1.5f, 1.5f));
            Capture(editor, directory, "input-" + source + "-150.png", editor.Size);
        }
    }

    private static void SettingsInputPause()
    {
        var assembly = typeof(NOMADConfig).Assembly;
        var output = assembly.GetType("NOMAD.MissionPlanner.OutputController", true);
        var config = new NOMADConfig { AircraftName = "Pause fixture", GimbalArrowKeysEnabled = true };
        var profiles = new NOMADProfiles(config);
        config = profiles.Selected.Config;
        output.GetMethod("Initialize", BindingFlags.Static | BindingFlags.NonPublic).Invoke(null, new object[] { config });
        var filterType = assembly.GetType("NOMAD.MissionPlanner.GimbalArrowKeyFilter", true);
        var filter = (IDisposable)Activator.CreateInstance(filterType, new object[] { profiles });
        var pluginType = assembly.GetType("NOMAD.MissionPlanner.NOMADPlugin", true);
        var plugin = System.Runtime.Serialization.FormatterServices.GetUninitializedObject(pluginType);
        pluginType.GetField("_gimbalArrowKeyFilter", Hidden).SetValue(plugin, filter);
        pluginType.GetField("_joystickService", Hidden).SetValue(plugin, new NomadJoystickService(config));
        KnownGimbalAngles();
        pluginType.GetMethod("PauseCustomInputs", Hidden).Invoke(plugin, null);
        using var list = new ComboBox(); list.Items.AddRange(new object[] { "First", "Second" }); list.SelectedIndex = 0;
        var down = Message.Create(list.Handle, 0x0100, (IntPtr)Keys.Down, IntPtr.Zero);
        Check(!Application.FilterMessage(ref down), "Settings pause still intercepted list navigation.");
        list.SelectedIndex = 1;
        Check(GimbalController.TargetPitchDeg == 0 && GimbalController.TargetRollDeg == 0 && config.GimbalArrowKeysEnabled,
            "Settings list navigation moved gimbal or changed saved arrow preference.");
        output.GetMethod("Shutdown", BindingFlags.Static | BindingFlags.NonPublic).Invoke(null, null);
    }

    // NOMAD knows the angles, as after Center. Sends nothing.
    private static void KnownGimbalAngles() =>
        GimbalController.Record(GimbalController.BindingRevision, new GimbalDispatch(null, 0, 0, 0));

    private static void GimbalScreenAxes()
    {
        var config = new NOMADConfig { AircraftName = "Screen-axis fixture", GimbalMountMode = (int)MountMode.RcTargeting,
            JoystickGimbalHorizontalAxis = "Roll", JoystickGimbalVerticalAxis = "Yaw",
            JoystickGimbalHorizontalInverted = true };
        // An aircraft whose link drops each packet: a target that was not sent does not stay on the screen.
        var previous = MainV2.comPort;
        var port = new MAVLinkInterface { sysidcurrent = 1, compidcurrent = 1 };
        typeof(MAVLinkInterface).GetField("_baseStream", Hidden).SetValue(port, new MemoryLink());
        MainV2.comPort = port;
        OutputController.Initialize(config); GimbalController.ApplyProfile(config);
        var type = typeof(GimbalJoystickWindow);
        using var window = (Form)type.GetConstructor(Hidden, null, new[] { typeof(NOMADConfig) }, null)
            .Invoke(new object[] { config });
        // An activating Show() takes the operator's focus and hands it to another window on close.
        using var host = new InactiveRenderForm { ClientSize = window.Size, StartPosition = FormStartPosition.Manual,
            Location = new Point(-20000, -20000), ShowInTaskbar = false };
        window.TopLevel = false; window.FormBorderStyle = FormBorderStyle.None;
        host.Controls.Add(window);
        try
        {
            IntPtr foreground = GetForegroundWindow();
            host.Show(); window.Show(); Application.DoEvents();
            IntPtr after = GetForegroundWindow();
            Check(KeptForeground(foreground, after), "Gimbal screen fixture took foreground focus: " + Describe(after));
            ((System.Windows.Forms.Timer)type.GetField("_streamTimer", Hidden).GetValue(window)).Stop();
            // A change of camera applies the profile again.
            ((System.Windows.Controls.Slider)type.GetField("_trkRate", Hidden).GetValue(window)).Value = 10;
            GimbalController.ApplyProfile(config);
            Check(GimbalController.MaxRateDegSec == 10, "A change of camera set the gimbal rate of the window from 10 to " +
                GimbalController.MaxRateDegSec + " deg/s.");
            GimbalController.MaxRateDegSec = 60;
            var pad = (System.Windows.FrameworkElement)type.GetField("_pad", Hidden).GetValue(window);
            Check((string)pad.GetType().GetProperty("HorizontalLabel", Hidden).GetValue(pad) == "Roll" &&
                (string)pad.GetType().GetProperty("VerticalLabel", Hidden).GetValue(pad) == "Yaw" &&
                (bool)pad.GetType().GetProperty("HorizontalInverted", Hidden).GetValue(pad),
                "Gimbal screen pad labels did not reflect the aircraft axis mapping.");
            var tick = type.GetMethod("OnStreamTick", Hidden);
            tick.Invoke(window, new object[] { null, EventArgs.Empty });
            type.GetField("_stickX", Hidden).SetValue(window, .5f);
            type.GetField("_stickY", Hidden).SetValue(window, .25f);
            tick.Invoke(window, new object[] { null, EventArgs.Empty });
            string status = ((System.Windows.Controls.TextBlock)type.GetField("_lblStatus", Hidden).GetValue(window)).Text;
            string Text(string field) => ((System.Windows.Controls.TextBlock)type.GetField(field, Hidden).GetValue(window)).Text;
            Check(float.IsNaN(GimbalController.TargetRollDeg) && status.Contains("MAVLink Tgt"),
                "The pad changed the angles in RC mode, or gave no reason: '" + status + "'.");
            Check(GimbalController.SetModeAsync(MountMode.MavlinkTargeting).Wait(2000), "The mode request did not end.");
            tick.Invoke(window, new object[] { null, EventArgs.Empty });
            Check(GimbalController.LastSubmittedPose == null && Text("_lblPitch") == "Pitch: —" && Text("_lblYaw") == "Yaw: —" &&
                Text("_lblTarget") == GimbalController.UnknownAngle && Text("_lblStatus") == GimbalController.UnknownAngle,
                "The pad moved from an angle that NOMAD did not send, or the window does not show that it is not known: '" +
                Text("_lblPitch") + "', '" + Text("_lblTarget") + "', '" + Text("_lblStatus") + "'.");
            Check(GimbalController.RequestScreenTargetAsync(0, 0, 0).Wait(2000), "Center did not end.");
            tick.Invoke(window, new object[] { null, EventArgs.Empty });
            Check(SpinWait.SpinUntil(() => GimbalController.LastSubmittedPose?.Roll < 0, 2000), "The pad sent no target: " +
                GimbalController.LastCommandStatus);
            Check(Math.Abs(GimbalController.TargetRollDeg + 1.5f) < .001f &&
                Math.Abs(GimbalController.TargetYawDeg - .75f) < .001f && GimbalController.TargetPitchDeg == 0,
                "Gimbal screen pad did not apply the selected axes/inversion or moved its unselected axis.");
            Check(((System.Windows.Controls.TextBlock)type.GetField("_lblYaw", Hidden).GetValue(window)).Text.Contains(.75f.ToString("0.0")),
                "Gimbal screen omitted its updated yaw target readout.");
            // A payload Safe took a gimbal output while the pad is held.
            var inflight = typeof(GimbalController).GetField("_inflight", BindingFlags.Static | BindingFlags.NonPublic);
            void Idle() => Check(SpinWait.SpinUntil(() => (int)inflight.GetValue(null) == 0, 5000), "The pad command did not end.");
            Idle();
            GimbalController.EndInput();
            float roll = GimbalController.TargetRollDeg;
            tick.Invoke(window, new object[] { null, EventArgs.Empty });
            Check(GimbalController.TargetRollDeg == roll, "The held pad moved the gimbal again after a payload took it.");
            type.GetField("_stickX", Hidden).SetValue(window, 0f); type.GetField("_stickY", Hidden).SetValue(window, 0f);
            tick.Invoke(window, new object[] { null, EventArgs.Empty });
            type.GetField("_stickX", Hidden).SetValue(window, .5f);
            tick.Invoke(window, new object[] { null, EventArgs.Empty });
            Idle();
            Check(GimbalController.TargetRollDeg < roll, "The pad does not move the gimbal after its center.");
            // The first sample cannot go out while the test holds the output lock, so the next one waits.
            object gate = typeof(OutputController).GetField("Gate", BindingFlags.Static | BindingFlags.NonPublic).GetValue(null);
            var waiting = typeof(GimbalController).GetField("_waiting", BindingFlags.Static | BindingFlags.NonPublic);
            long now = System.Diagnostics.Stopwatch.GetTimestamp();
            GimbalController.Ticks = () => now;
            foreach (string end in new[] { "release of the pad", "close of the window" })
            {
                Idle();
                lock (gate)
                {
                    type.GetField("_stickX", Hidden).SetValue(window, 0f);
                    tick.Invoke(window, new object[] { null, EventArgs.Empty });
                    type.GetField("_stickX", Hidden).SetValue(window, .5f);
                    tick.Invoke(window, new object[] { null, EventArgs.Empty });
                    tick.Invoke(window, new object[] { null, EventArgs.Empty });
                    Check(waiting.GetValue(null) != null, "No pad movement waits before the " + end + ".");
                    if (end.StartsWith("close")) { window.Close(); }
                    else
                    {
                        type.GetField("_stickX", Hidden).SetValue(window, 0f);
                        tick.Invoke(window, new object[] { null, EventArgs.Empty });
                    }
                    Check(waiting.GetValue(null) == null, "A pad movement still waits after the " + end + ".");
                }
            }
        }
        finally
        {
            GimbalController.Ticks = System.Diagnostics.Stopwatch.GetTimestamp;
            window.Close(); OutputController.Shutdown(); MainV2.comPort = previous;
        }
    }

    [DllImport("user32.dll")]
    private static extern IntPtr SendMessage(IntPtr window, int message, IntPtr word, IntPtr value);

    [DllImport("user32.dll")]
    private static extern bool SetKeyboardState(byte[] keys);

    private static bool PumpUntil(Func<bool> done, int milliseconds)
    {
        var clock = System.Diagnostics.Stopwatch.StartNew();
        while (!done())
        {
            if (clock.ElapsedMilliseconds >= milliseconds) { return false; }
            Application.DoEvents(); System.Threading.Thread.Sleep(20);
        }
        return true;
    }

    // While the arrow keys move the gimbal, the control with the focus must not get them, also when a key is held.
    private static void HeldArrowKeyMovesNoControl()
    {
        var profiles = new NOMADProfiles(new NOMADConfig { AircraftName = "Held key fixture", GimbalArrowKeysEnabled = true });
        OutputController.Initialize(profiles.Selected.Config);
        GimbalController.ApplyProfile(profiles.Selected.Config);
        var names = new object[] { "One", "Two", "Three", "Four" };
        using var host = new InactiveRenderForm { ClientSize = new Size(300, 500), StartPosition = FormStartPosition.Manual,
            Location = new Point(-20000, -20000), ShowInTaskbar = false };
        var bar = new TrackBar { Maximum = 100, Value = 50, Top = 0 };
        var combo = new ComboBox { DropDownStyle = ComboBoxStyle.DropDownList, Top = 60 };
        combo.Items.AddRange(names); combo.SelectedIndex = 0;
        var list = new ListBox { Top = 100, Height = 80 };
        list.Items.AddRange(names); list.SelectedIndex = 0;
        var number = new NumericUpDown { Maximum = 100, Value = 50, Top = 200 };
        var slider = new System.Windows.Controls.Slider { Maximum = 100, Value = 50 };
        var wpfCombo = new System.Windows.Controls.ComboBox { ItemsSource = names, SelectedIndex = 0 };
        var wpfList = new System.Windows.Controls.ListBox { ItemsSource = names, SelectedIndex = 0 };
        var panel = new System.Windows.Controls.StackPanel();
        panel.Children.Add(slider); panel.Children.Add(wpfCombo); panel.Children.Add(wpfList);
        var element = new System.Windows.Forms.Integration.ElementHost { Child = panel, Bounds = new Rectangle(0, 240, 280, 240) };
        host.Controls.AddRange(new Control[] { bar, combo, list, number, element });
        try
        {
            IntPtr foreground = GetForegroundWindow();
            host.Show(); Application.DoEvents();
            wpfList.UpdateLayout();
            IntPtr Wpf(System.Windows.UIElement target)
            {
                element.Focus(); target.Focus();
                return ((System.Windows.Interop.HwndSource)System.Windows.PresentationSource.FromVisual(target)).Handle;
            }
            var moved = new List<string>();
            foreach (var item in new (string Name, Keys Key, Func<IntPtr> Focus, Func<double> Value)[]
            {
                ("slider", Keys.Right, () => bar.Handle, () => bar.Value),
                ("combo box", Keys.Down, () => combo.Handle, () => combo.SelectedIndex),
                ("list", Keys.Down, () => list.Handle, () => list.SelectedIndex),
                ("number box", Keys.Up, () => number.Controls[1].Handle, () => (double)number.Value),
                ("WPF slider", Keys.Right, () => Wpf(slider), () => slider.Value),
                ("WPF combo box", Keys.Down, () => Wpf(wpfCombo), () => wpfCombo.SelectedIndex),
                ("WPF list", Keys.Down, () => Wpf((System.Windows.UIElement)wpfList.ItemContainerGenerator.ContainerFromIndex(
                    wpfList.SelectedIndex)), () => wpfList.SelectedIndex),
            })
            {
                // An extended key that is held: bits 24 and 30.
                void Repeat()
                {
                    IntPtr target = item.Focus();
                    Application.DoEvents();
                    // Shift, Ctrl or Alt of the real keyboard would change the key. The next message pump reads them again, so
                    // the message goes to the filters and the control without a pump.
                    var keyboard = new byte[256];
                    SetKeyboardState(keyboard);
                    var message = Message.Create(target, 0x0100, (IntPtr)item.Key, (IntPtr)(1L | 1L << 24 | 1L << 30));
                    if (!Application.FilterMessage(ref message)) { SendMessage(target, message.Msg, message.WParam, message.LParam); }
                    Application.DoEvents();
                }
                double before = item.Value();
                Repeat();
                Check(item.Value() != before, "The fixture key does not move the " + item.Name + ".");
                before = item.Value();
                using (new GimbalArrowKeyFilter(profiles)) { Repeat(); Repeat(); }
                if (item.Value() != before) { moved.Add(item.Name + " from " + before + " to " + item.Value()); }
            }
            Check(moved.Count == 0, "A held arrow key of the gimbal also moved: " + string.Join(", ", moved) + ".");
            IntPtr after = GetForegroundWindow();
            Check(KeptForeground(foreground, after), "The held key fixture took the foreground focus: " + Describe(after));
        }
        finally { host.Close(); OutputController.Shutdown(); }
    }

    private static void GimbalPreferenceFailure(string directory)
    {
        string blocker = Path.Combine(directory, "profile-parent-blocker");
        File.WriteAllText(blocker, "Owned save-failure fixture");
        var profiles = new NOMADProfiles(new NOMADConfig { AircraftName = "Preference failure fixture" });
        typeof(NOMADProfiles).GetField("_path", Hidden).SetValue(profiles, Path.Combine(blocker, "profiles.json"));
        OutputController.Initialize(profiles.Selected.Config);
        GimbalController.ApplyProfile(profiles.Selected.Config);
        KnownGimbalAngles();
        using var filter = new GimbalArrowKeyFilter(profiles);
        using var service = new NotificationService();
        var previous = NotificationService.Shared;
        NotificationService.Shared = service;
        using var window = (Form)typeof(GimbalJoystickWindow).GetConstructor(Hidden, null,
            new[] { typeof(NOMADConfig) }, null).Invoke(new object[] { profiles.Selected.Config });
        try
        {
            var checkbox = (System.Windows.Controls.CheckBox)typeof(GimbalJoystickWindow).GetField("_chkArrowKeys", Hidden).GetValue(window);
            checkbox.IsChecked = true; Check(profiles.Files.Wait(10000), "The arrow keys still wait for their file.");
            Check(checkbox.IsChecked == true && GimbalArrowKeyFilter.Enabled && profiles.Selected.Config.GimbalArrowKeysEnabled &&
                service.Notifications.Count == 1 && service.Notifications[0].Severity == NotificationSeverity.Warning &&
                service.Notifications[0].Message.StartsWith("It is used now, but not saved: "),
                "A failed save refused the arrow keys, or hid its warning.");
            Capture(window, directory, "gimbal-save-failure.png", window.Size);
            using var notifications = new NotificationPanel(service);
            Capture(notifications, directory, "gimbal-save-warning.png", new Size(450, 260));
            string validPath = Path.Combine(directory, "keyboard-profile.json");
            typeof(NOMADProfiles).GetField("_path", Hidden).SetValue(profiles, validPath);
            bool saving = true;
            filter.CanSave = () => !saving;
            checkbox.IsChecked = false;
            Check(checkbox.IsChecked == true && GimbalArrowKeyFilter.Enabled && profiles.Selected.Config.GimbalArrowKeysEnabled &&
                !File.Exists(validPath), "A concurrent save admitted a keyboard preference or changed its UI state.");
            saving = false;
            checkbox.IsChecked = false; Check(profiles.Files.Wait(10000), "The arrow keys still wait for their file.");
            Check(checkbox.IsChecked == false && !GimbalArrowKeyFilter.Enabled &&
                !NOMADProfiles.LoadFromPaths(validPath, validPath + ".bak").Selected.Config.GimbalArrowKeysEnabled,
                "Keyboard preference could not be retried after the other save completed.");
            Check(!service.Notifications.Any(item => item.Title.StartsWith("Arrow keys changed.")),
                "The warning stayed after the save.");
            Capture(window, directory, "gimbal-save-recovered.png", window.Size);
            // The rate goes into the file by itself, also when the window closes before the save.
            float Saved() => NOMADProfiles.LoadFromPaths(validPath, validPath + ".bak").Selected.Config.JoystickGimbalMaxRateDegSec;
            var rate = (System.Windows.Controls.Slider)typeof(GimbalJoystickWindow).GetField("_trkRate", Hidden).GetValue(window);
            float first = Saved();
            GimbalController.MaxRateDegSec = 33.3f;
            Check(rate.Value == 33 && !PumpUntil(() => Saved() != first, 1200) && GimbalController.MaxRateDegSec == 33.3f,
                "The slider changed or saved a rate that came from the profile: " + GimbalController.MaxRateDegSec + ", " + Saved());
            GimbalController.MaxRateDegSec = first;
            saving = true;
            rate.Value = 31; rate.Value = 32;
            window.Close();
            PumpUntil(() => false, 1200);
            Check(Saved() == first, "The rate was saved during another save.");
            saving = false;
            Check(PumpUntil(() => Saved() == 32, 5000), "The file has the gimbal rate " + Saved() + " deg/s, not 32.");
            Check(!service.Notifications.Any(item => item.Title.StartsWith("Gimbal rate")), "The save of the rate gave a notification.");

            void Stop() => typeof(NOMADPlugin).GetMethod("StopCustomControls", Hidden).Invoke(new NOMADPlugin(), null);
            rate.Value = 34;
            Stop();
            Check(PumpUntil(() => Saved() == 34, 5000), "The end of the plugin lost the gimbal rate: " + Saved());
            saving = true; rate.Value = 35;
            Stop();
            saving = false;
            Check(!PumpUntil(() => Saved() != 34, 1200), "A stopped plugin saved the gimbal rate " + Saved());
        }
        finally { window.Close(); OutputController.Shutdown(); NotificationService.Shared = previous; }
    }

    // Two refused clicks in one second: each one shows, and the list keeps the last one.
    private static void RefusedGimbalClickNotifies()
    {
        var config = new NOMADConfig { AircraftName = "Refused gimbal fixture" };
        OutputController.Initialize(config); GimbalController.ApplyProfile(config);
        var handler = (Action<string>)Delegate.CreateDelegate(typeof(Action<string>),
            typeof(NOMADPlugin).GetMethod("OnGimbalRefused", BindingFlags.Static | BindingFlags.NonPublic));
        var previous = NotificationService.Shared;
        using var service = new NotificationService();
        NotificationService.Shared = service;
        GimbalController.InputRefused += handler;
        int shown = 0;
        service.NotificationAdded += (sender, args) => shown++;
        try
        {
            for (int click = 0; click < 2; click++)
            { Check(!GimbalController.SetModeAsync(MountMode.Neutral).GetAwaiter().GetResult().Submitted, "The fixture sent a mode."); }
            Check(shown == 2 && service.Notifications.Count == 1 && service.Notifications[0].Message.StartsWith("Select a live"),
                "Two refused gimbal clicks showed " + shown + " notifications.");
        }
        finally
        {
            GimbalController.InputRefused -= handler;
            NotificationService.Shared = previous; OutputController.Shutdown();
        }
    }

    // The window must name the mount mode that is selected when it opens.
    private static void GimbalSelectedModeAtOpen()
    {
        foreach (var (mode, name) in new[] { (MountMode.Retract, "RETRACT"), (MountMode.Neutral, "NEUTRAL"),
            (MountMode.RcTargeting, "RC"), (MountMode.MavlinkTargeting, "MAVLINK") })
        {
            var config = new NOMADConfig { AircraftName = "Mount mode fixture", GimbalMountMode = (int)mode };
            OutputController.Initialize(config); GimbalController.ApplyProfile(config);
            var type = typeof(GimbalJoystickWindow);
            using var window = (Form)type.GetConstructor(Hidden, null, new[] { typeof(NOMADConfig) }, null)
                .Invoke(new object[] { config });
            try
            {
                ((System.Windows.Forms.Timer)type.GetField("_streamTimer", Hidden).GetValue(window)).Stop();
                string shown = ((System.Windows.Controls.TextBlock)type.GetField("_lblMode", Hidden).GetValue(window)).Text;
                Check(shown == "Selected mode: " + name,
                    "Gimbal window opened in mode " + mode + " but shows '" + shown + "'.");
                // Without an aircraft nothing is sent, so the mode stays and the window gives the reason.
                var other = (System.Windows.Controls.Button)type.GetField(
                    mode == MountMode.Neutral ? "_btnRetract" : "_btnNeutral", Hidden).GetValue(window);
                other.RaiseEvent(new System.Windows.RoutedEventArgs(System.Windows.Controls.Primitives.ButtonBase.ClickEvent));
                type.GetMethod("OnStreamTick", Hidden).Invoke(window, new object[] { null, EventArgs.Empty });
                shown = ((System.Windows.Controls.TextBlock)type.GetField("_lblMode", Hidden).GetValue(window)).Text;
                string reason = ((System.Windows.Controls.TextBlock)type.GetField("_lblStatus", Hidden).GetValue(window)).Text;
                Check(shown == "Selected mode: " + name && reason.StartsWith("Select a live"),
                    "A refused mode click shows '" + shown + "' and the reason '" + reason + "'.");
            }
            finally { window.Close(); OutputController.Shutdown(); }
        }
    }

    // The Dashboard card must show the full instruction at the minimum pop-out window size (900 x 600).
    // Mission Planner is not DPI aware, so Windows can give it a smaller layout size at a high scale.
    private static void TerminationInstructionFits()
    {
        const string instruction = "Hover · press/release both Shifts to review";
        var config = new NOMADConfig { AircraftName = "Termination layout fixture" };
        using var controller = new TerminationController(config);
        typeof(TerminationController).GetField("_installed", Hidden).SetValue(controller, true);
        var previous = NotificationService.Shared;
        using var service = new NotificationService();
        NotificationService.Shared = service;
        NOMADMainScreen.SetTerminationController(controller);
        try
        {
            using var host = new InactiveRenderForm
            {
                FormBorderStyle = FormBorderStyle.None, StartPosition = FormStartPosition.Manual,
                Location = new Point(-20000, -20000), ShowInTaskbar = false,
            };
            using var screen = new NOMADMainScreen(config) { Dock = DockStyle.Fill };
            host.Controls.Add(screen);
            host.Show(); Application.DoEvents();
            typeof(NOMADMainScreen).GetMethod("ShowView", Hidden).Invoke(screen, new object[] { "Dashboard" });
            Application.DoEvents();
            var view = typeof(NOMADMainScreen).GetField("_dashboardView", Hidden).GetValue(screen);
            var widget = (TerminationWidget)typeof(NOMADDashboardView).GetField("_terminationWidget", Hidden).GetValue(view);
            // The sample timer and the Dashboard refresh must not replace the text under test. The timer starts again when the
            // card goes to a different place of the page.
            var timer = (System.Windows.Forms.Timer)typeof(TerminationWidget).GetField("_timer", Hidden).GetValue(widget);
            timer.Stop();
            var status = (System.Windows.Controls.TextBlock)typeof(TerminationWidget).GetField("_status", Hidden).GetValue(widget);
            foreach (string words in new[] { instruction, "Release both Shift keys to review.", "Checking support…", "Review open · heartbeat 100 s old",
                "Request ended · read the result",
                "Observed · reboot required", "Supported · only while armed", "Unavailable · check support", "Not ready · NOMAD tries again",
                "AFS_RC_FAIL_TIME and 5 more not read · press/release both Shifts to review",
                "Refused in vertical flight · Q_WP_SPD_DN is 1.5, below AFS_TERM_RATE 2.2. Both Shifts to review",
                "Refused in vertical flight by Q_WP_SPD_DN · 6 not read. Both Shifts to review",
                "Unavailable · the aircraft gives more than one TERMINATE mode, or an invalid one",
                "Heartbeat 100 s old · Refused in vertical flight by Q_WP_SPD_DN · 6 not read. Both Shifts to review",
                "TERMINATE sent (10 times), not confirmed. A command was refused. Heartbeat 10 s old, NOMAD waits.",
                "TERMINATE sent (10 times), not confirmed. A command was refused. NOMAD reads the state again.",
                "TERMINATE not sent yet. The link does not take data. Heartbeat 100 s old.",
                "TERMINATE possibly sent, not confirmed. A command was refused. Heartbeat 10 s old. NOMAD tries again." })
            foreach (int scale in new[] { 100, 125, 150, 200 })
            {
                host.ClientSize = new Size(900 * 100 / scale, 600 * 100 / scale);
                host.PerformLayout(); Application.DoEvents(); timer.Stop();
                status.Text = words;
                widget.UpdateLayout(); Application.DoEvents(); widget.UpdateLayout();
                var root = (System.Windows.Media.Visual)System.Windows.PresentationSource.FromVisual(widget).RootVisual;
                var full = status.TransformToAncestor(root).TransformBounds(new System.Windows.Rect(status.RenderSize));
                var shown = VisibleBounds(status, root);
                Check(full.Height > 0 && full.Height - shown.Height < 1 && full.Width - shown.Width < 1,
                    $"The termination text '{words}' is cut at {scale} %: shows {shown.Width:0} x {shown.Height:0} of " +
                    $"{full.Width:0} x {full.Height:0}.");
            }
            // The button must not cover the title at any width: the card changes its place between two of them.
            var title = Texts(widget).Single(block => block.Text == "Terminate");
            for (int width = 400; width <= 1400; width += 20)
            {
                host.ClientSize = new Size(width, 600);
                host.PerformLayout(); Application.DoEvents(); timer.Stop(); widget.UpdateLayout();
                var root = (System.Windows.Media.Visual)System.Windows.PresentationSource.FromVisual(widget).RootVisual;
                var shown = VisibleBounds(title, root);
                Check(title.ActualWidth > 0 && title.ActualWidth - shown.Width < 1,
                    $"The title of the termination card is cut in a window of {width}: shows {shown.Width:0} of {title.ActualWidth:0}.");
            }
            // A text change must not take the card away from the cursor: that cancels the gesture.
            host.ClientSize = new Size(900, 600);
            host.PerformLayout(); Application.DoEvents(); timer.Stop();
            status.Text = instruction;
            host.PerformLayout(); Application.DoEvents(); widget.UpdateLayout();
            double hovered = widget.ActualHeight;
            widget.SampleState(true, false, false, 0);
            Application.DoEvents(); widget.UpdateLayout();
            Check(status.Text != instruction && widget.ActualHeight >= hovered,
                $"The termination card shrank under the cursor: {hovered:0} to {widget.ActualHeight:0}.");
            widget.SampleState(false, false, false, 50);
            Application.DoEvents(); widget.UpdateLayout();
            Check(widget.ActualHeight < hovered, "The card kept its height after the cursor left.");
            DashboardCardsFit(host, view, widget);
        }
        finally { NOMADMainScreen.SetTerminationController(null); NotificationService.Shared = previous; }
    }

    // The cards that lose a line of text in a window of 1180 x 760. The page does not scroll, so the operator cannot see that line.
    // The Dashboard has no space for the cards in "expected": a new layout must make these lists empty.
    private static void DashboardCardsFit(Form host, object view, TerminationWidget widget)
    {
        const string expected = "short 100: none; short 125: none; " +
            "short 150: none; short 200: video, notifications; " +
            "long 100: none; long 125: none; " +
            "long 150: video, notifications; long 200: links, video, notifications";
        // The link texts of the render states "warning" and "long".
        string Links(string end) => $"Active: lte | {Name("Telemetry radio", end)}: Poor | {Name("LTE modem", end)}: Fair | " +
            $"{Name("Wi-Fi bridge", end)}: Disconnected";
        string Name(string name, string end) => end == "" ? name : (name + ": " + end).Substring(0, 78);
        object Part(string name) => typeof(NOMADDashboardView).GetField(name, Hidden).GetValue(view);
        System.Windows.Controls.TextBlock Label(string name) => (System.Windows.Controls.TextBlock)Part(name);
        var cards = new (string Name, System.Windows.FrameworkElement Part)[] { ("termination", widget),
            ("flight mode", Label("_lblFlightMode")), ("GPS", Label("_lblGpsFix")), ("battery", Label("_lblBattery")),
            ("links", Label("_lblLinks")), ("gimbal", Label("_lblGimbalCommand")),
            ("video", (System.Windows.FrameworkElement)Part("_videoHost")),
            ("notifications", (System.Windows.FrameworkElement)Part("_notificationPanel")) };
        var results = new List<string>();
        foreach (var (text, end) in new[] { ("short", ""), ("long", "Long-range survey quadplane with a dual stabilised payload bay, field kit B") })
        foreach (int scale in new[] { 100, 125, 150, 200 })
        {
            host.ClientSize = new Size(1180 * 100 / scale, 760 * 100 / scale);
            host.PerformLayout(); Application.DoEvents();
            // The longest texts of the render states. The update of the page must not replace them before the check.
            Label("_lblFlightMode").Text = "AVOID_ADSB · ARMED"; Label("_lblGpsFix").Text = "RTK Fixed (21 sats)";
            Label("_lblBattery").Text = "24.4V · 12000 mAh"; Label("_lblLinks").Text = Links(end);
            widget.UpdateLayout(); Label("_lblLinks").UpdateLayout();
            var root = (System.Windows.Media.Visual)System.Windows.PresentationSource.FromVisual(widget).RootVisual;
            var cut = cards.Where(card => Texts(card.Part).Any(line => line.ActualHeight - VisibleBounds(line, root).Height >= 1))
                .Select(card => card.Name).ToList();
            results.Add($"{text} {scale}: " + (cut.Count == 0 ? "none" : string.Join(", ", cut)));
        }
        string shown = string.Join("; ", results);
        Check(shown == expected, "The cards that do not fit in the Dashboard changed: " + shown);
    }

    // The part of an element that the layout clips of its ancestors leave visible.
    private static System.Windows.Rect VisibleBounds(System.Windows.FrameworkElement element,
        System.Windows.Media.Visual root)
    {
        var visible = element.TransformToAncestor(root).TransformBounds(new System.Windows.Rect(element.RenderSize));
        for (System.Windows.DependencyObject node = element; node != null && node != root;
            node = System.Windows.Media.VisualTreeHelper.GetParent(node))
        {
            if (!(node is System.Windows.FrameworkElement item)) { continue; }
            var clip = System.Windows.Controls.Primitives.LayoutInformation.GetLayoutClip(item)?.Bounds;
            if (clip.HasValue) { visible.Intersect(item.TransformToAncestor(root).TransformBounds(clip.Value)); }
        }
        visible.Intersect(new System.Windows.Rect(((System.Windows.FrameworkElement)root).RenderSize));
        return visible.IsEmpty ? new System.Windows.Rect(0, 0, 0, 0) : visible;
    }

    // Each type of control that can show text of a profile, a file or an aircraft. An underscore must stay in the text and
    // make no access key, because WPF clicks the control when that key is pressed, also without Alt.
    private static void TextWithoutAccessKeys()
    {
        const string text = "Text_1";
        var tip = new System.Windows.Controls.ToolTip { Content = text };
        var menu = new System.Windows.Controls.ContextMenu();
        menu.Items.Add(new System.Windows.Controls.MenuItem { Header = text });
        var grid = new System.Windows.Controls.DataGrid { AutoGenerateColumns = false, CanUserAddRows = false };
        grid.Columns.Add(new System.Windows.Controls.DataGridTextColumn { Header = text,
            Binding = new System.Windows.Data.Binding("Label") });
        var rows = new System.Collections.ObjectModel.ObservableCollection<VisionClassRow>
        { new VisionClassRow { Id = 0, Label = text } };
        var tabs = new System.Windows.Controls.TabControl();
        tabs.Items.Add(new System.Windows.Controls.TabItem { Header = text });
        var list = new System.Windows.Controls.ListBox(); list.Items.Add(text);
        var combo = new System.Windows.Controls.ComboBox(); combo.Items.Add(text); combo.SelectedIndex = 0;
        var controls = new System.Windows.FrameworkElement[]
        {
            WpfUi.Action(text, () => { }), new System.Windows.Controls.CheckBox { Content = text },
            new System.Windows.Controls.RadioButton { Content = text }, new System.Windows.Controls.Label { Content = text },
            new System.Windows.Controls.Primitives.ToggleButton { Content = text },
            new System.Windows.Controls.GroupBox { Header = text }, new System.Windows.Controls.Expander { Header = text },
            tabs, list, combo, grid, new VisionClassPicker(rows, new int[0]),
        };
        var stack = new System.Windows.Controls.StackPanel { ToolTip = tip, ContextMenu = menu };
        foreach (var control in controls) { stack.Children.Add(control); }
        var wrong = new List<string>();
        void Shown(System.Windows.DependencyObject root, string name)
        {
            var parts = WpfVisualTree(root).ToArray();
            if (parts.OfType<System.Windows.Controls.AccessText>().Any()) { wrong.Add(name + " made an access key"); }
            else if (!parts.OfType<System.Windows.Controls.TextBlock>().Any(part => part.Text.Contains(text)))
            { wrong.Add(name + " does not show the text"); }
        }
        Form Host(System.Windows.FrameworkElement content)
        {
            var form = new InactiveRenderForm { ClientSize = new Size(600, 900), StartPosition = FormStartPosition.Manual,
                Location = new Point(-2000, -2000), ShowInTaskbar = false };
            form.Controls.Add(WpfUi.Host(content)); form.Show(); Application.DoEvents(); content.UpdateLayout();
            return form;
        }
        using (Host(stack))
        {
            foreach (var control in controls) { Shown(control, control.GetType().Name); }
            tip.PlacementTarget = stack; tip.IsOpen = true; Application.DoEvents(); Shown(tip, "ToolTip"); tip.IsOpen = false;
            menu.PlacementTarget = stack; menu.IsOpen = true; Application.DoEvents(); Shown(menu, "MenuItem"); menu.IsOpen = false;
        }
        using (var player = new EmbeddedVideoPlayer(new VideoInputProfile { Name = "Camera", Url = "udp://@:5600" }, true,
            CancellationToken.None, () => throw new InvalidOperationException("The history must not start the video.")))
        using (Host(player))
        {
            var type = typeof(EmbeddedVideoPlayer);
            type.GetField("_trackingStatus", Hidden).SetValue(player, text);
            type.GetMethod("RecordTrackingEvent", Hidden).Invoke(player, new object[] { "selected" });
            type.GetMethod("ShowTrackingHistory", Hidden).Invoke(player, new object[] { player, EventArgs.Empty });
            Application.DoEvents();
            Shown((System.Windows.DependencyObject)type.GetField("_trackingHistoryMenu", Hidden).GetValue(player), "Tracking history");
        }
        Check(wrong.Count == 0, "Text with an underscore: " + string.Join(", ", wrong));
    }

    // Clicks in the double-click time are one confirmation, so a shorter window can never have all the confirmations.
    private static void PayloadConfirmationWindow()
    {
        int needed = 3 * SystemInformation.DoubleClickTime;
        foreach (int window in new[] { needed - 1, needed })
        {
            var definitions = new JArray(new JObject { ["id"] = "box", ["name"] = "Box", ["behavior"] = "ServoToggle", ["channel"] = 9,
                ["safe_pwm"] = 1000, ["confirmation_count"] = 3, ["confirmation_window_ms"] = window });
            string error = "";
            using (var editor = new PayloadEditorForm(definitions, 0, null))
            { try { editor.BuildCandidate(); } catch (ArgumentException refused) { error = refused.Message; } }
            Check(window < needed ? error.Contains("at least " + needed + " ms") : error == "",
                "Confirmation window of " + window + " ms: " + error);
        }
    }

    private static void Gesture()
    {
        var gesture = new TerminationGesture();
        Check(!gesture.Update(true, true, true, 0), "Held Shift on entry activated review.");
        Check(!gesture.Update(true, false, true, 10), "A partial release rearmed review.");
        Check(!gesture.Update(true, false, false, 20), "Release activated review.");
        Check(!gesture.Update(true, true, false, 30), "One Shift activated review.");
        Check(gesture.Update(true, true, true, 780), "Inclusive 750 ms chord boundary was rejected.");
        Check(!gesture.Update(true, true, true, 790), "Held chord repeated review.");
        gesture.Update(true, false, false, 800);
        gesture.Update(true, false, true, 810);
        Check(!gesture.Update(true, true, true, 1561), "Expired chord activated review.");
        Check(!gesture.Update(true, true, true, 1570), "Expired held chord rearmed review.");
        gesture.Update(true, false, false, 1600);
        gesture.Update(true, true, false, 1610);
        Check(!gesture.Update(false, true, false, 1620), "Ineligible state activated review.");
        Check(!gesture.Update(true, true, true, 1630), "Focus reentry inherited pressed keys.");
        gesture.Update(true, false, false, 1640);
        Check(gesture.Update(true, true, true, 1650), "Fresh simultaneous edges did not activate review.");
    }

    private static void Mouse(NOMADMenuItem item, string method, MouseButtons button)
    {
        typeof(NOMADMenuItem).GetMethod(method, Hidden).Invoke(item,
            new object[] { new MouseEventArgs(button, 1, 2, 2, 0) });
    }

    private static void Menu()
    {
        using var form = new Form();
        using var strip = new MenuStrip();
        using var context = new ContextMenuStrip();
        form.Controls.Add(strip);
        strip.ContextMenuStrip = context;
        bool current = false;
        int opened = 0, dropdowns = 0;
        using var item = new NOMADMenuItem(strip, () => current, () => { current = true; opened++; });
        strip.Items.Add(item);
        item.DropDownItems.Add("Settings");
        item.DropDown.Opening += (sender, args) => { dropdowns++; args.Cancel = true; };
        var handle = strip.Handle;
        Mouse(item, "OnMouseDown", MouseButtons.Left);
        Mouse(item, "OnMouseUp", MouseButtons.Left);
        Check(opened == 1 && dropdowns == 0, "Outside left-click did not navigate without a dropdown.");
        Mouse(item, "OnMouseDown", MouseButtons.Left);
        Mouse(item, "OnMouseUp", MouseButtons.Left);
        Check(opened == 1 && dropdowns == 1, "Current-screen left-click navigated or lost its dropdown.");
        current = false;
        Mouse(item, "OnMouseDown", MouseButtons.Right);
        Mouse(item, "OnMouseUp", MouseButtons.Right);
        Check(opened == 1 && dropdowns == 2 && !current, "Right-click navigated or lost its dropdown.");
        Point over = strip.PointToScreen(new Point(item.Bounds.Left + 2, item.Bounds.Top + 2));
        Check(item.SuppressHostContext(strip, over), "Native host context was not suppressed over NOMAD.");
        Check(!item.SuppressHostContext(form, over) &&
            !item.SuppressHostContext(strip, strip.PointToScreen(new Point(strip.Width + 2, 2))),
            "Context suppression escaped NOMAD's bounds/source control.");
        WeakReference disposed = DisposedMenu(strip);
        GC.Collect(); GC.WaitForPendingFinalizers(); GC.Collect();
        Check(!disposed.IsAlive, "Host menu subscriptions retained a disposed NOMAD menu.");
        Check(ReferenceEquals(strip.ContextMenuStrip, context), "NOMAD replaced the host context menu.");
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static WeakReference DisposedMenu(MenuStrip strip)
    {
        var item = new NOMADMenuItem(strip, () => false, () => { });
        var weak = new WeakReference(item);
        strip.Items.Add(item);
        strip.Items.Remove(item);
        item.Dispose();
        return weak;
    }

    private static void SameScreen()
    {
        var previous = MainV2.View;
        using var root = new UserControl();
        using var current = new System.Windows.Forms.MyUserControl();
        using var session = new CancellationTokenSource();
        var switcher = new MainSwitcher(root);
        var screen = new MainSwitcher.Screen("NOMAD", typeof(NOMADMainScreen), false) { Control = current };
        switcher.screens.Add(screen);
        switcher.current = screen;
        MainV2.View = switcher;
        try
        {
            var plugin = new NOMADPlugin();
            typeof(NOMADPlugin).GetField("_videoShutdown", Hidden).SetValue(plugin, session);
            typeof(NOMADPlugin).GetMethod("ShowMainScreen", Hidden).Invoke(plugin, null);
            Check(ReferenceEquals(switcher.current.Control, current) && !current.IsDisposed,
                "Central navigation guard recreated the current nonpersistent screen.");
        }
        finally { MainV2.View = previous; }
    }

    private static IEnumerable<Control> Tree(Control root)
    {
        yield return root;
        foreach (Control child in root.Controls)
        { foreach (Control nested in Tree(child)) { yield return nested; } }
    }

    private static IEnumerable<System.Windows.DependencyObject> WpfTree(System.Windows.DependencyObject root)
    {
        yield return root;
        foreach (object item in System.Windows.LogicalTreeHelper.GetChildren(root))
        {
            if (item is System.Windows.DependencyObject child)
            { foreach (var nested in WpfTree(child)) { yield return nested; } }
        }
    }

    private static IEnumerable<System.Windows.DependencyObject> WpfVisualTree(System.Windows.DependencyObject root)
    {
        yield return root;
        for (int index = 0; index < System.Windows.Media.VisualTreeHelper.GetChildrenCount(root); index++)
        {
            foreach (var nested in WpfVisualTree(System.Windows.Media.VisualTreeHelper.GetChild(root, index)))
            { yield return nested; }
        }
    }

    private static void SameViewNavigation(string directory)
    {
        var config = new NOMADConfig { AircraftName = "Navigation fixture" };
        config.VideoInputs.Add(new VideoInputProfile { Name = "Example camera", Url = "rtsp://camera.invalid/live" });
        config.SelectedVideoInputName = "Example camera";
        using var screen = new NOMADMainScreen(config);
        var show = typeof(NOMADMainScreen).GetMethod("ShowView", Hidden);
        show.Invoke(screen, new object[] { "Video" });
        var view = (NOMADVideoView)typeof(NOMADMainScreen).GetField("_videoView", Hidden).GetValue(screen);
        var player = ((VideoInputPlayer)typeof(NOMADVideoView).GetField("_videoHost", Hidden).GetValue(view)).Player;
        string status = player.TrackingStatus;
        int removals = 0;
        view.Parent.ControlRemoved += (sender, args) => { if (ReferenceEquals(args.Control, view)) { removals++; } };
        show.Invoke(screen, new object[] { "Video" });
        Check(removals == 0 && player.TrackingStatus == status,
            "Selecting the current Video page detached it or interrupted its tracking state.");
        Capture(screen, directory, "video-navigation.png", new Size(1180, 760));
        screen.Scale(new SizeF(1.5f, 1.5f));
        Capture(screen, directory, "video-navigation-150.png", new Size(1380, 980));
        show.Invoke(screen, new object[] { "Links" });
        Check(removals == 1 && player.TrackingStatus != status,
            "Leaving Video did not retire its tracking state.");
    }

    private static void VideoSourceCalibration(string directory)
    {
        var config = new NOMADConfig { AircraftName = "Example Copter" };
        config.VideoInputs.Add(new VideoInputProfile { Name = "Example camera", Url = "rtsp://camera.invalid/live",
            TrackingCalibrated = true });
        config.SelectedVideoInputName = "Example camera";
        using var settings = new NOMADSettingsForm(new NOMADProfiles(config));
        var tabs = (System.Windows.Controls.TabControl)typeof(NOMADSettingsForm).GetField("_tabControl", Hidden).GetValue(settings);
        var video = tabs.Items.Cast<System.Windows.Controls.TabItem>().Single(page => (string)page.Header == "Video");
        tabs.SelectedItem = video;
        ((System.Windows.Controls.TextBox)typeof(NOMADSettingsForm).GetField("_txtVideoUrl", Hidden).GetValue(settings)).Text =
            "rtsp://replacement-camera.invalid/live";
        var calibrated = (System.Windows.Controls.CheckBox)typeof(NOMADSettingsForm).GetField("_chkTrackingCalibrated", Hidden).GetValue(settings);
        Check(calibrated.IsChecked != true, "Changed network source still displays a calibration confirmation.");
        Capture(settings, directory, "camera-source-changed.png", settings.Size);
        calibrated.BringIntoView();
        Capture(settings, directory, "camera-calibration-review.png", settings.Size);
        settings.Scale(new SizeF(1.5f, 1.5f));
        calibrated.BringIntoView();
        Capture(settings, directory, "camera-calibration-review-150.png", settings.Size);
    }

    // The longest warning must be on the screen without a scroll, also in the smallest room: 1180 x 760 at 200 %.
    private static void SettingsWarning(string directory)
    {
        string path = Path.Combine(directory, "settings-warning.json");
        NOMADProfiles Window() => NOMADProfiles.LoadFromPaths(path, path + ".bak");
        VideoInputProfile Camera(string name) => new VideoInputProfile { Name = name, Url = "rtsp://camera.invalid/live" };
        var start = new NOMADProfiles(new NOMADConfig { AircraftName = "Example Copter", SelectedVideoInputName = "Front camera",
            VideoInputs = new List<VideoInputProfile> { Camera("Front camera"), Camera("Rear camera") } });
        string first = start.SelectedId;
        start.Add(new NOMADConfig { AircraftName = "Example Plane" }); start.SelectedId = first;
        typeof(NOMADProfiles).GetField("_path", Hidden).SetValue(start, path);
        start.Save();
        NOMADProfiles window = Window(), other = Window();
        foreach (var aircraft in other.Aircraft)
        {
            aircraft.Config.GimbalMountMode = 3; aircraft.Config.RouterLocalPort = 14700; aircraft.Config.AudioAlerts = false;
            aircraft.Config.VideoInputs.Clear(); aircraft.Config.SelectedVideoInputName = "";
            aircraft.Config.ActuatorDefinitions = Newtonsoft.Json.Linq.JArray.Parse("[{\"id\":\"drop\",\"name\":\"Drop\"," +
                "\"behavior\":\"RelayToggle\",\"channel\":0,\"safe_pwm\":1000}]");
        }
        other.Save();
        var draft = window.Draft().Result;
        draft.Notice = draft.Connected + draft.Notice; // As for a connected aircraft: the longest warning.
        using (var settings = new NOMADSettingsForm(draft, window.Selected.Config))
        {
            Capture(settings, directory, "settings-warning.png", new Size(1180, 760));
            settings.MinimumSize = Size.Empty;
            Capture(settings, directory, "settings-warning-small.png", new Size(590, 380));
            var root = (System.Windows.FrameworkElement)((System.Windows.Forms.Integration.ElementHost)settings.Controls[0]).Child;
            var image = new System.Windows.Media.Imaging.RenderTargetBitmap(1180, 760, 192, 192, System.Windows.Media.PixelFormats.Pbgra32);
            image.Render(root);
            var png = new System.Windows.Media.Imaging.PngBitmapEncoder();
            png.Frames.Add(System.Windows.Media.Imaging.BitmapFrame.Create(image));
            using (var stream = File.Create(Path.Combine(directory, "settings-warning-200.png"))) { png.Save(stream); }
            var text = ((System.Windows.Controls.Panel)root).Children.OfType<System.Windows.Controls.TextBlock>()
                .Single(block => block.Text.StartsWith("WARNING: "));
            var place = text.TransformToAncestor(root).TransformBounds(new System.Windows.Rect(text.RenderSize));
            Check(text.Text == "WARNING: " + draft.Notice && text.Text.Contains("payloads") && text.Text.Contains("cameras") && text.ActualHeight > 0 && place.Top >= 0 && place.Left >= 0 &&
                place.Bottom <= 380 && place.Right <= 590, "The warning is not on the screen: " + place + " " + text.Text);
        }
        // The file cannot be read: only an export is possible, also after a different selection.
        File.WriteAllText(path, "{");
        using (var settings = new NOMADSettingsForm(window.Draft().Result, window.Selected.Config))
        {
            object Part(string name) => typeof(NOMADSettingsForm).GetField(name, Hidden).GetValue(settings);
            ((System.Windows.Controls.ComboBox)Part("_cmbAircraft")).SelectedIndex = 1;
            Check(settings.Config.AircraftName == "Example Plane" && ((System.Windows.Controls.Button)Part("_actions")).IsEnabled &&
                !((System.Windows.Controls.Button)Part("_save")).IsEnabled, "Settings can save over a file that it cannot read.");
        }
    }

    // The 3D map with the real scan path: a field of flat ground and two poles, flown north past them. Each frame
    // is the ground disparity the pose predicts, with the poles drawn in and the sky at a small, noisy disparity.
    // The map must hold the poles as confirmed columns, the ground flat, and no sky.
    private static void MapViewerRender(string directory)
    {
        var calibration = new VideoInputProfile { Name = "Map test", TrackingCalibrated = true, HorizontalFovDeg = 80 };
        var image = new Size(640, 360);
        const int Columns = MediaWorkerDepth.Columns, Rows = MediaWorkerDepth.Rows;
        var map = new ObstacleMemory();
        var ground = new GroundGrid();
        var epoch = new object();
        var random = new Random(5);
        var poles = new[] { new[] { -6.0, 40.0 }, new[] { 8.0, 55.0 } };
        GroundCameraEstimate camera = null;
        // The viewer reads the Stopwatch clock: the last scan is now.
        double start = System.Diagnostics.Stopwatch.GetTimestamp() /
            (double)System.Diagnostics.Stopwatch.Frequency - 29 * .2;
        for (int frame = 0; frame < 30; frame++)
        {
            double north = frame * .5;
            camera = new GroundCameraEstimate(epoch, 45 + north / 6378137.0 * 180 / Math.PI, 0, 115, 100, -15, 0, 0, 1,
                "test", 0, 45, 0);
            double focal = image.Width / (2 * Math.Tan(calibration.HorizontalFovDeg * Math.PI / 360));
            var grid = new float[Columns * Rows];
            for (int index = 0; index < grid.Length; index++)
            {
                double x = (index % Columns + .5) * image.Width / Columns, y = (index / Columns + .5) * image.Height / Rows;
                GroundProjection.Rotate(camera, 1, (x - image.Width / 2.0) / focal, (y - image.Height / 2.0) / focal,
                    out double n, out double e, out double d);
                double depth = d / Math.Sqrt(n * n + e * e + d * d) > Math.Sin(5 * Math.PI / 180) ? 15 / d : 1e9;
                foreach (var pole in poles)
                {
                    // A 3 m-wide pole from the ground to 20 m up.
                    double along = (pole[1] - north) / n, side = e * along - pole[0];
                    if (n > 0 && along < depth && Math.Abs(side) < 1.5 && d * along > -5 && d * along < 15)
                    { depth = along; }
                }
                grid[index] = depth > 1e8 ? (float)(.1 + random.NextDouble() * .004) : (float)(2 / depth + .1);
            }
            Check(DepthObstacles.Scan(grid, Columns, Rows, image, calibration, camera, 0, out var scan) == null,
                "Synthetic depth frame " + frame + " was refused.");
            Check(map.Integrate(camera, scan, start + frame * .2), "Synthetic depth frame " + frame + " was not integrated.");
            ground.Integrate(camera, scan);
        }
        var cells = map.Obstacles(start + 29 * .2);
        Check(cells.Count > 0 && cells.All(cell => poles.Any(pole =>
            Math.Abs(cell[0] - pole[0]) < 2 && Math.Abs(cell[1] - pole[1]) < 2)),
            "Confirmed cells must sit at the poles only; " + cells.Count + " cells, first at " +
            (cells.Count == 0 ? "none" : cells[0][0].ToString("0") + " m east, " + cells[0][1].ToString("0") + " m north"));
        Check(ground.Count > 100 && ground.Tiles().All(tile => tile[2] == 0), "Ground tiles must lie flat at HOME level.");

        ObstacleMemory.TryLocal(camera, out double east0, out double north0, out double up0);
        var pose = new MapPose(east0, north0, up0, 0, 0, camera.PitchDegrees, calibration.HorizontalFovDeg);
        var shown = pose;
        using (var viewer = new MapViewer(map, ground, () => shown))
        {
            for (int step = 15; step >= 0; step -= 3)
            {
                shown = new MapPose(pose.East, pose.North - step, pose.Up, 0, 0, pose.CameraPitch, pose.HorizontalFov);
                viewer.RefreshView();
            }
            Pump(() => !viewer.IsBuilding, 5000);
            Check(!viewer.IsBuilding, "The 3D map orbit build did not finish.");
            var trailLayer = (System.Windows.Media.Media3D.ModelVisual3D)typeof(MapViewer).GetField("_trailLayer", Hidden)
                .GetValue(viewer);
            Check(trailLayer.Content is System.Windows.Media.Media3D.GeometryModel3D,
                "The flight path must draw a trail line.");
            Capture(viewer, directory, "map-orbit.png", new Size(1000, 700));
        }
        using (var viewer = new MapViewer(map, ground, () => pose))
        {
            ((System.Windows.Controls.ComboBox)typeof(MapViewer).GetField("_mode", Hidden).GetValue(viewer)).SelectedIndex = 1;
            viewer.RefreshView();
            Pump(() => !viewer.IsBuilding, 5000);
            Check(!viewer.IsBuilding, "The 3D map camera-view build did not finish.");
            Capture(viewer, directory, "map-camera-view.png", new Size(1000, 700));
        }
    }

    // A full 3D map (20,000 confirmed cells) must not hold the UI thread during refresh, and Clear during a build
    // must leave an empty map and matching status after the stale build finishes.
    private static void MapViewerAsyncRefresh()
    {
        var map = new ObstacleMemory();
        var ground = new GroundGrid();
        var epoch = new object();
        int total = MapViewer.MaximumShownCells;
        double[] north = new double[total], east = new double[total], down = new double[total];
        bool[] hits = new bool[total];
        for (int i = 0; i < total; i++)
        { north[i] = 10.5 + i / 200; east[i] = -99.5 + i % 200; down[i] = 10 - i % 15; hits[i] = true; }
        var scan = new DepthObstacleScan(new ushort[DepthObstacleScan.Sectors], double.PositiveInfinity, 0, 0,
            north, east, down) { Hits = hits, Ground = hits };
        var empty = new DepthObstacleScan(new ushort[DepthObstacleScan.Sectors], double.PositiveInfinity, 0, 0,
            Array.Empty<double>(), Array.Empty<double>(), Array.Empty<double>()) { Hits = Array.Empty<bool>() };
        GroundCameraEstimate Camera(double heading) =>
            new GroundCameraEstimate(epoch, 45, 0, 110, 100, -10, 0, heading, 1, "test", 0, 45, 0);
        // One empty scan establishes heading so the 3 full scans turn fast enough to skip ray clearing.
        double now = System.Diagnostics.Stopwatch.GetTimestamp() / (double)System.Diagnostics.Stopwatch.Frequency;
        map.Integrate(Camera(0), empty, now - .8);
        for (int step = 0; step < ObstacleMemory.ConfirmScans; step++)
        { Check(map.Integrate(Camera((step + 1) * 90), scan, now - .6 + step * .2), "Full map scan was refused."); }
        ground.Integrate(Camera(0), scan);
        double checkNow = System.Diagnostics.Stopwatch.GetTimestamp() / (double)System.Diagnostics.Stopwatch.Frequency;
        Check(map.Obstacles(checkNow).Count == total, "Full map must hold " + total + " confirmed cells, had " +
            map.Obstacles(checkNow).Count);

        var pose = new MapPose(0, 0, 10, 0, 0, -10, 80);
        using var viewer = new MapViewer(map, ground, () => pose);
        var cellsLayer = (System.Windows.Media.Media3D.ModelVisual3D)HiddenField(viewer, "_cells");
        var groundLayer = (System.Windows.Media.Media3D.ModelVisual3D)HiddenField(viewer, "_groundLayer");
        var trailLayer = (System.Windows.Media.Media3D.ModelVisual3D)HiddenField(viewer, "_trailLayer");
        var status = (System.Windows.Controls.TextBlock)HiddenField(viewer, "_status");

        var clock = System.Diagnostics.Stopwatch.StartNew();
        viewer.RefreshView();
        clock.Stop();
        Check(clock.ElapsedMilliseconds <= 100,
            "Refreshing a 20,000-cell 3D map held the UI thread for " + clock.ElapsedMilliseconds + " ms.");
        Pump(() => !viewer.IsBuilding, 10000);
        var builtCells = cellsLayer.Content as System.Windows.Media.Media3D.Model3DGroup;
        Check(!viewer.IsBuilding && builtCells != null && builtCells.Children.Count > 0 && groundLayer.Content != null,
            "The 20,000-cell 3D map build did not populate its layers.");
        Check(status.Text.StartsWith(total + " confirmed cells"),
            "The 3D map status did not match the built cells: " + status.Text);

        // Click Clear before pumping the UI loop so Clear always runs while the build is in flight.
        viewer.RefreshView();
        Check(viewer.IsBuilding, "RefreshView did not start an asynchronous 3D map build.");
        WpfTree(viewer.Controls.OfType<System.Windows.Forms.Integration.ElementHost>().Single().Child)
            .OfType<System.Windows.Controls.Button>().Single(button => Equals(button.Content, "Clear"))
            .RaiseEvent(new System.Windows.RoutedEventArgs(System.Windows.Controls.Primitives.ButtonBase.ClickEvent));
        Pump(() => !viewer.IsBuilding, 10000);
        Check(!viewer.IsBuilding && cellsLayer.Content == null && groundLayer.Content == null &&
            trailLayer.Content == null, "Clear during a build left content on the 3D map.");
        Check(status.Text.StartsWith("0 confirmed cells (last " + ObstacleMemory.MemorySeconds +
            " s), 0 older (grey), 0 ground tiles, 0 scans."),
            "The status after Clear did not match the empty 3D map: " + status.Text);
    }

    private static void ModelCatalogNavigation(string directory)
    {
        // Mission Planner's message loop gives the UI thread this context; the WPF player builds no control to add it.
        SynchronizationContext.SetSynchronizationContext(new WindowsFormsSynchronizationContext());
        var config = new NOMADConfig();
        config.VideoInputs.Add(new VideoInputProfile { Name = "Camera A", Url = "rtsp://camera-a.invalid/live" });
        config.VideoInputs.Add(new VideoInputProfile { Name = "Camera B", Url = "rtsp://camera-b.invalid/live" });
        config.SelectedVideoInputName = "Camera A";
        using var host = new VideoInputPlayer(config, true, CancellationToken.None,
            () => throw new InvalidOperationException("A stopped render must not start capture."),
            (owner, name) => { owner.SelectedVideoInputName = name; return true; },
            (owner, name, path) => System.Threading.Tasks.Task.FromResult(false));
        config.SelectedVideoInputName = "Camera B";
        host.RefreshInput();
        var models = (System.Windows.Controls.ComboBox)typeof(VideoInputPlayer).GetField("_models", Hidden).GetValue(host);
        var deadline = System.Diagnostics.Stopwatch.StartNew();
        while (models.SelectedItem == null && deadline.ElapsedMilliseconds < 2000)
        { Application.DoEvents(); Thread.Sleep(1); }
        Check(models.IsEnabled && models.SelectedItem != null, "Camera switch left model selection unavailable.");
        host.Player.VideoControls.MoreButton.RaiseEvent(new System.Windows.RoutedEventArgs(System.Windows.Controls.Button.ClickEvent));
        // The sheet is a popup window that Capture cannot see: render it on its own.
        var sheet = (System.Windows.FrameworkElement)host.Player.VisionOptions.Child;
        sheet.Measure(new System.Windows.Size(double.PositiveInfinity, double.PositiveInfinity));
        sheet.Arrange(new System.Windows.Rect(sheet.DesiredSize));
        var image = new System.Windows.Media.Imaging.RenderTargetBitmap((int)Math.Ceiling(sheet.DesiredSize.Width),
            (int)Math.Ceiling(sheet.DesiredSize.Height), 96, 96, System.Windows.Media.PixelFormats.Pbgra32);
        image.Render(sheet);
        var png = new System.Windows.Media.Imaging.PngBitmapEncoder();
        png.Frames.Add(System.Windows.Media.Imaging.BitmapFrame.Create(image));
        using (var file = File.Create(Path.Combine(directory, "video-options-sheet.png"))) { png.Save(file); }
        host.Player.VisionOptions.IsOpen = false;
        Capture(host, directory, "model-catalog-camera-switch.png", new Size(900, 600));
        Capture(host, directory, "model-catalog-camera-switch-narrow.png", new Size(380, 600));
    }

    private static void RetainsTheme(Control root)
    {
        var colors = new Dictionary<Control, Tuple<Color, Color>>();
        foreach (var control in Tree(root))
        { colors[control] = Tuple.Create(control.BackColor, control.ForeColor); }
        ThemeManager.ApplyThemeTo(root);
        foreach (var entry in colors)
        { Check(entry.Key.BackColor == entry.Value.Item1 && entry.Key.ForeColor == entry.Value.Item2,
            root.GetType().Name + " lost its NOMAD palette under actual host theming."); }
    }

    private static void UsesWpfBody(Control root)
    {
        foreach (var control in Tree(root))
        {
            Check(!(control is ButtonBase || control is Label || control is TextBoxBase ||
                control is ListControl || control is NumericUpDown || control is TabControl || control is DataGridView),
                root.GetType().Name + " retained a WinForms widget: " + control.GetType().Name);
        }
        Check(Tree(root).OfType<System.Windows.Forms.Integration.ElementHost>().Any(),
            root.GetType().Name + " does not host its WPF body");
    }

    // Windows can give the focus back to this form, as to the Mission Planner window; InactiveRenderForm refuses it.
    private sealed class QuietForm : Form
    {
        protected override bool ShowWithoutActivation => true;
    }

    private sealed class InactiveRenderForm : Form
    {
        protected override bool ShowWithoutActivation => true;
        protected override CreateParams CreateParams
        {
            get { var value = base.CreateParams; value.ExStyle |= 0x08000000; return value; }
        }
    }

    // The fixture must never take the operator's focus. Another process may change the foreground at any
    // time (CI agent, desktop use); only a new foreground window owned by this process is the fixture's doing.
    private static bool KeptForeground(IntPtr before, IntPtr after) =>
        after == before || WindowProcess(after) != (uint)System.Diagnostics.Process.GetCurrentProcess().Id;

    private static uint WindowProcess(IntPtr window)
    {
        GetWindowThreadProcessId(window, out uint process);
        return process;
    }

    private static string Describe(IntPtr window) => "window 0x" + window.ToString("X") + " of process " +
        WindowProcess(window) + " (test process " + System.Diagnostics.Process.GetCurrentProcess().Id + ")";

    // ponytail: judges real windows without moving the operator's focus; a live foreground steal needs luck.
    private static void ForegroundCheck()
    {
        IntPtr unrelated = GetDesktopWindow();
        Check(WindowProcess(unrelated) != 0 &&
            WindowProcess(unrelated) != (uint)System.Diagnostics.Process.GetCurrentProcess().Id,
            "The desktop window fixture is not owned by another process: " + Describe(unrelated));
        using var own = new InactiveRenderForm();
        Check(KeptForeground(IntPtr.Zero, unrelated),
            "Another process taking the foreground was blamed on the render fixture.");
        Check(!KeptForeground(unrelated, own.Handle),
            "The render fixture's own window took the foreground and the check passed.");
        Check(KeptForeground(own.Handle, own.Handle), "An unchanged foreground failed the fixture check.");
    }

    private static void Capture(Control control, string directory, string name, Size size)
    {
        using var host = new InactiveRenderForm
        {
            ClientSize = size, StartPosition = FormStartPosition.Manual,
            Location = new Point(-20000, -20000), ShowInTaskbar = false,
        };
        if (control is Form dialog) { dialog.TopLevel = false; dialog.FormBorderStyle = FormBorderStyle.None; }
        control.Dock = DockStyle.Fill;
        host.Controls.Add(control);
        try
        {
            IntPtr foreground = GetForegroundWindow();
            host.Show();
            control.Show();
            host.PerformLayout();
            Application.DoEvents();
            IntPtr after = GetForegroundWindow();
            Check(KeptForeground(foreground, after), "Owned render fixture took foreground focus: " + Describe(after));
            using var image = NOMAD.Testing.ControlRender.Capture(control);
            image.Save(Path.Combine(directory, name));
        }
        finally { control.Hide(); host.Controls.Remove(control); }
    }

    // WPF content renders inside a temporary host, then leaves it for the next capture.
    private static void Capture(System.Windows.FrameworkElement element, string directory, string name, Size size)
    {
        using var host = WpfUi.Host(element);
        try { Capture(host, directory, name, size); }
        finally { host.Child = null; }
    }

    // WCAG 2.2: 4.5:1 for text, 3:1 for the edge of a control, a shape and large text.
    private static void ThemeContrast()
    {
        double Light(Color color)
        {
            double Part(byte value) { double c = value / 255.0; return c <= .04045 ? c / 12.92 : Math.Pow((c + .055) / 1.055, 2.4); }
            return .2126 * Part(color.R) + .7152 * Part(color.G) + .0722 * Part(color.B);
        }
        double Ratio(Color a, Color b) => (Math.Max(Light(a), Light(b)) + .05) / (Math.Min(Light(a), Light(b)) + .05);
        Check(Math.Abs(Ratio(Color.Black, Color.White) - 21) < .01, "The contrast formula is wrong.");
        void Needs(double least, string name, Color ink, params Color[] surfaces)
        {
            foreach (var surface in surfaces)
            { Check(Ratio(ink, surface) >= least, $"{name} has {Ratio(ink, surface):0.00}:1 on {surface}, and needs {least}:1."); }
        }
        var all = new[] { NOMADTheme.SIDEBAR_BG, NOMADTheme.BG_DARK, NOMADTheme.CARD_BG, NOMADTheme.INPUT_BG, NOMADTheme.HOVER_BG };
        var fixedSurfaces = all.Take(4).ToArray();
        Needs(4.5, "Text", NOMADTheme.TEXT_PRIMARY, all);
        // The operator reads this text outdoors.
        Needs(7, "Secondary text", NOMADTheme.TEXT_SECONDARY, all);
        Needs(4.5, "Critical", NOMADTheme.ERROR, all);
        Needs(4.5, "Warning", NOMADTheme.WARNING, all);
        Needs(4.5, "Confirmed", NOMADTheme.SUCCESS, all);
        Needs(4.5, "Working", NOMADTheme.INFO, all);
        Needs(4.5, "Text of the main action", NOMADTheme.MAIN_TEXT, NOMADTheme.TEXT_PRIMARY, NOMADTheme.MAIN_HOVER, NOMADTheme.TEXT_SECONDARY);
        Needs(4.5, "White on the brand color", Color.White, NOMADTheme.BRAND);
        Needs(3, "The mark in a warning or critical shape", NOMADTheme.BG_DARK, NOMADTheme.WARNING, NOMADTheme.ERROR);
        Needs(3, "The edge of a control", NOMADTheme.CONTROL_EDGE, fixedSurfaces);
        Needs(3, "The brand mark", NOMADTheme.BRAND, NOMADTheme.SIDEBAR_BG);
        // The text of a disabled control has the same limit as other text. Its weak edge and its fill show that it is disabled.
        Needs(4.5, "Disabled text", NOMADTheme.TEXT_DISABLED, fixedSurfaces);
        Console.WriteLine("Disabled text: " + string.Join(", ", new[] { "sidebar", "page", "card", "field" }.Select((name, index) =>
            name + $" {Ratio(NOMADTheme.TEXT_DISABLED, fixedSurfaces[index]):0.00}:1")) +
            $". Edge on a card: disabled {Ratio(NOMADTheme.CARD_BORDER, NOMADTheme.CARD_BG):0.00}:1, " +
            $"enabled {Ratio(NOMADTheme.CONTROL_EDGE, NOMADTheme.CARD_BG):0.00}:1.");
        Check(Ratio(NOMADTheme.TEXT_PRIMARY, NOMADTheme.TEXT_DISABLED) > 1.8, "Disabled text looks like the text of an enabled control.");
        Check(Ratio(NOMADTheme.CONTROL_EDGE, NOMADTheme.CARD_BORDER) > 2, "The edge of a disabled control looks like an enabled one.");
        DisabledLook(Ratio);
        Check(Ratio(NOMADTheme.HOVER_BG, NOMADTheme.BUTTON_BG) > 1.1, "The pointer does not change a button.");
    }

    // A disabled button or field must show it with its edge and fill, because its text is readable.
    private static void DisabledLook(Func<Color, Color, double> ratio)
    {
        var controls = new System.Windows.Controls.Control[] { new System.Windows.Controls.Button { Content = "Example" },
            new System.Windows.Controls.Button { Content = "Selected", Background = WpfTheme.Accent },
            new System.Windows.Controls.TextBox { Text = "Example" }, new System.Windows.Controls.ComboBox(),
            new System.Windows.Controls.ListBox { ItemsSource = new[] { "Example" } } };
        var root = new System.Windows.Controls.StackPanel();
        foreach (var control in controls) { root.Children.Add(control); }
        using var window = new InactiveRenderForm { ClientSize = new Size(300, 200), StartPosition = FormStartPosition.Manual,
            Location = new Point(-2000, -2000), ShowInTaskbar = false };
        window.Controls.Add(WpfUi.Host(root)); window.Show(); Application.DoEvents();
        // The color of each edge and fill that the template draws.
        string Look(System.Windows.DependencyObject part) => string.Concat(Enumerable.Range(0, System.Windows.Media.VisualTreeHelper.GetChildrenCount(part))
            .Select(index => System.Windows.Media.VisualTreeHelper.GetChild(part, index))
            .Select(child => (child is System.Windows.Controls.Border border ? border.BorderBrush + "/" + border.Background + " " : "") + Look(child)));
        // The layer for the pointer has no opacity at this time.
        IEnumerable<System.Windows.Media.Color> Fills(System.Windows.DependencyObject part) => Enumerable
            .Range(0, System.Windows.Media.VisualTreeHelper.GetChildrenCount(part))
            .Select(index => System.Windows.Media.VisualTreeHelper.GetChild(part, index)).SelectMany(child => Fills(child).Concat(
                child is System.Windows.Controls.Border { Opacity: > 0, Visibility: System.Windows.Visibility.Visible, Background: System.Windows.Media.SolidColorBrush { Color: { A: 255 } } fill } ?
                    new[] { fill.Color } : new System.Windows.Media.Color[0]));
        foreach (var control in controls)
        {
            string enabled = Look(control);
            control.IsEnabled = false; Application.DoEvents();
            Check(Look(control) != enabled, "A disabled " + control.GetType().Name + " has the edge and fill of an enabled one.");
            foreach (var fill in Fills(control))
            {
                Check(ratio(NOMADTheme.TEXT_DISABLED, Color.FromArgb(fill.R, fill.G, fill.B)) >= 4.5,
                    "The text of a disabled " + control.GetType().Name + " is not readable on its fill " + fill + ".");
            }
        }
    }

    // An open connection with synthetic heartbeats. Nothing reads or writes its stream.
    private sealed class SyntheticLink : IDisposable
    {
        private readonly Func<MAVLinkInterface> _current = OutputController.CurrentConnection;
        private readonly System.Net.Sockets.TcpListener _stream = new System.Net.Sockets.TcpListener(System.Net.IPAddress.Loopback, 0);
        private readonly System.Net.Sockets.TcpClient _client;
        private readonly MAVLink.MavlinkParse _encoder = new MAVLink.MavlinkParse();
        internal readonly MAVLinkInterface Port;

        internal SyntheticLink(byte selected)
        {
            ArmReader.Memory.Clear();
            _stream.Start();
            _client = new System.Net.Sockets.TcpClient("127.0.0.1", ((System.Net.IPEndPoint)_stream.LocalEndpoint).Port);
            Port = new MAVLinkInterface { BaseStream = new global::MissionPlanner.Comms.TcpSerial { autoReconnect = false, client = _client } };
            Port.sysidcurrent = selected; Port.compidcurrent = 1;
            OutputController.CurrentConnection = () => Port;
        }

        // As the reader of Mission Planner: first its list, then NOMAD.
        internal void Heartbeat(byte system, bool armed, MAVLink.MAV_AUTOPILOT autopilot = MAVLink.MAV_AUTOPILOT.ARDUPILOTMEGA)
        {
            var packet = _encoder.GenerateMAVLinkPacket20(MAVLink.MAVLINK_MSG_ID.HEARTBEAT, new MAVLink.mavlink_heartbeat_t
                { autopilot = (byte)autopilot, base_mode = (byte)(armed ? MAVLink.MAV_MODE_FLAG.SAFETY_ARMED : 0) }, false, system, 1);
            var mav = Port.MAVlist[system, 1];
            // Mission Planner lists an aircraft after its first heartbeat.
            if (!Port.MAVlist.Contains(system, 1, false)) { Port.MAVlist[system, 1] = mav; }
            var message = new MAVLink.MAVLinkMessage(packet, DateTime.UtcNow);
            mav.addPacket(message);
            ArmReader.Receive(Port, message);
        }

        // A packet through the event of Mission Planner, as on a real link.
        internal void Raise(byte system, bool armed)
        {
            var packet = _encoder.GenerateMAVLinkPacket20(MAVLink.MAVLINK_MSG_ID.HEARTBEAT, new MAVLink.mavlink_heartbeat_t
                { autopilot = (byte)MAVLink.MAV_AUTOPILOT.ARDUPILOTMEGA,
                    base_mode = (byte)(armed ? MAVLink.MAV_MODE_FLAG.SAFETY_ARMED : 0) }, false, system, 1);
            ((EventHandler<MAVLink.MAVLinkMessage>)HiddenField(Port, "_OnPacketReceived"))?.Invoke(Port,
                new MAVLink.MAVLinkMessage(packet, DateTime.UtcNow));
        }

        // The answer to the question for the number of the autopilot board.
        internal void Version(byte system, byte uid)
        {
            var packet = _encoder.GenerateMAVLinkPacket20(MAVLink.MAVLINK_MSG_ID.AUTOPILOT_VERSION, new MAVLink.mavlink_autopilot_version_t
                { flight_custom_version = new byte[8], middleware_custom_version = new byte[8], os_custom_version = new byte[8],
                    uid2 = Enumerable.Repeat(uid, 18).ToArray() }, false, system, 1);
            Port.MAVlist[system, 1].addPacket(new MAVLink.MAVLinkMessage(packet, DateTime.UtcNow));
        }

        internal void Close() => Port.BaseStream.Close();

        public void Dispose() { OutputController.CurrentConnection = _current; _client.Dispose(); _stream.Stop(); }
    }

    // The table of all states. Each character is one heartbeat each second: A is armed, D is disarmed, "." is silence. The second
    // line of heartbeats comes 0.4 s after the first one. The result is the header 0.9 s after the last character.
    // "End" is "no signal" or "disconnected". "Idle" is no state: "Unknown" on an open link, else "None".
    private static void ArmTable()
    {
        const string on = "Armed", off = "Disarmed", two = "Two aircraft use id 1. Give each aircraft its own id.";
        const string lost = "its signal was lost";
        var table = new (string First, string Second, string Kind, string Own)[]
        {
            // One aircraft on one stream.
            ("", "", "", "Idle"),
            ("AA", "", "", on),
            ("DD", "", "", off),
            ("DD....", "", "", "Idle"),
            ("AA....", "", "", "System 1 was armed 4 s ago, End"),
            // It disarms. ARMED can stay for some seconds, because that is the safe direction.
            ("AAD", "", "", on),
            ("AADDDD", "", "", off),
            // Some heartbeats are lost, and then more.
            ("AA..DDDDD", "", "", off),
            ("AA....AADDDD", "", "", off),
            // It lands and disarms without a link, or it is a different aircraft. A later flight does not end this.
            ("AA....DDDD", "", "", "Disarmed + System 1 was armed 8 s ago, " + lost),
            ("AA....DDAADDDDD", "", "", "Disarmed + System 1 was armed 13 s ago, " + lost),
            // Motor tests with 1 s and 2 s between the motors, and a pilot who arms again at once.
            ("DDAADAAD", "", "", on),
            ("DDAADAADAADDDDD", "", "", off),
            ("DDAADDAADDAADDDDD", "", "", off),
            ("DADADDDDD", "", "", off),

            // Two aircraft with one id on two streams, or one aircraft on two links.
            ("AAAA", "DDDD", "other stream", on + " + " + two),
            ("A.....", "DDDDDD", "other stream", "Disarmed + System 1 was armed 5 s ago, " + lost),
            ("AADDDDDD", "AADDDDDD", "other stream", off),
            // The second link is late. This is the picture of two aircraft only if it occurs two times. The number proves one aircraft.
            ("DDAAA", "DDDAA", "other stream", on),
            ("DADADAA", "DDADADA", "other stream", on + " + " + two),
            ("DADADAA", "DDADADA", "same uid", on),
            // The selected link is silent, and a different link has a disarmed aircraft with the same id.
            ("DD....", "DDDDDD", "other stream, first selected", "Idle"),
            ("AA....", "DDDDDD", "other stream, first selected", "System 1 was armed 4 s ago, End"),
            ("DD....", "DDDDDD", "same uid, first selected", off),
            ("AAA......", "AAAADDDDD", "other stream", "Disarmed + System 1 was armed 6 s ago, " + lost),
            ("AAA......", "AAAADDDDD", "same uid", off),
            ("AA....", "......DDDD", "other stream", "Disarmed + System 1 was armed 8 s ago, " + lost),
            ("AA....", "......DDDD", "same uid", off),

            // A router gives two aircraft with one id on one stream. One heartbeat after the other is not a disarm.
            ("AAAAAA", "DDDDDD", "one stream", on + " + " + two),
            ("AAAA.....", "DDDDDDDDD", "one stream", on + " + " + two),
            ("AAAA............", "DDDDDDDDDDDDDDDD", "one stream", "Disarmed + System 1 was armed 12 s ago, " + lost),
            // The second one flies on alone, and it disarms much later. The other one can still be armed.
            ("AAAAAAAAAAAAAAAAAAAADDDDDDD", "DDD", "one stream", "Disarmed + System 1 was armed 7 s ago, " + lost),

            // A companion computer has the id of its aircraft, but it does not know more about it.
            ("AAAA", "DDDD", "companion", on),
            ("DDDD", "AAAA", "companion", on),
            ("", "DDDD", "companion", "Idle"),
            ("", "AAAA", "companion", on),
            ("DDDDDD", "DD....", "companion", off),
            ("DD....", "DDDDDD", "companion", "Idle"),
            ("AA....", "DDDDDD", "companion", "System 1 was armed 4 s ago, End"),
            ("DDDDDD", "AA....", "companion", "Disarmed + System 1 was armed 4 s ago, " + lost),

            // A simulated aircraft says nothing about a real one.
            ("DDDD", "AAAA", "simulation", off),
            ("AA....", "DDDDDD", "simulation", "System 1 was armed 4 s ago, End"),
        };
        object a = new object(), b = new object();
        var none = new object[0]; var one = new[] { a }; var both = new[] { a, b };
        TimeSpan At(double second) => TimeSpan.FromHours(1) + TimeSpan.FromSeconds(second);
        object stream = a;
        void View(ArmMemory memory, int selected, object[] open, double at, string words, string reason)
        {
            // Without a connection, nothing shows that the aircraft is disarmed now.
            if (open.Length == 0 && selected == 1 && words.StartsWith(off))
            { words = words == off ? "None" : words.Substring(words.IndexOf(" + ") + 3).Replace(lost, "End"); }
            var view = memory.View(selected, open.Length > 0 ? stream : null, open, At(at));
            string shown = (view.Words ?? view.State.ToString()) + (view.OtherWords == "" ? "" : " + " + view.OtherWords);
            words = words.Replace("End", open.Length > 0 ? "no signal" : "disconnected").Replace("Idle", open.Length > 0 ? "Unknown" : "None");
            Check(shown == words, $"{reason}, selected={selected}, open={open.Length}: '{shown}' in place of '{words}'");
        }
        foreach (var row in table)
        {
            var memory = new ArmMemory();
            stream = row.Kind == "other stream" || row.Kind == "same uid" ? b : a;
            int length = Math.Max(row.First.Length, row.Second.Length);
            for (int second = 0; second < length; second++)
            {
                char Beat(string line) => second < line.Length ? line[second] : '.';
                string uid = row.Kind.StartsWith("same uid") ? "0123AB" : "";
                if (Beat(row.First) != '.') { memory.Hear(a, 1, 1, Beat(row.First) == 'A', false, uid, At(second)); }
                if (Beat(row.Second) != '.')
                {
                    memory.Hear(row.Kind == "one stream" || row.Kind == "companion" ? a : b, 1, row.Kind == "companion" ? 2 : 1,
                        Beat(row.Second) == 'A', row.Kind == "simulation", uid, At(second + .4));
                }
            }
            // The same facts when a different system is selected: only a warning, or that system 1 is armed.
            string extra = row.Own.Contains(" + ") ? row.Own.Substring(row.Own.IndexOf(" + ") + 3) : "";
            string other = row.Own.StartsWith(on) ? (extra == "" ? "" : extra + " · ") + "ARMED: system 1" :
                row.Own.StartsWith("System") ? row.Own : extra;
            // For a system that is not selected, a disarmed one on each stream counts.
            if (row.Kind == "other stream, first selected") { other = other.Replace("End", lost); }
            foreach (var open in new[] { both, none })
            {
                View(memory, 1, open, length - .1, row.Own, $"'{row.First}' and '{row.Second}' {row.Kind}");
                View(memory, 2, open, length - .1, "Idle" + (other == "" ? "" : " + " + other), $"'{row.First}' and '{row.Second}' {row.Kind}");
            }
        }

        stream = a;
        var life = new ArmMemory(); life.Hear(a, 1, 1, true, false, "", At(0));
        View(life, 1, none, 125, "System 1 was armed 2 min ago, disconnected", "two minutes after the link closed");
        View(life, 1, none, 30 * 60 - 1, "System 1 was armed 29 min ago, disconnected", "just before the limit");
        View(life, 1, none, 30 * 60 + 1, "None", "after the limit");
        // Two aircraft on one stream have one uid there, so it proves nothing.
        life = new ArmMemory();
        for (int second = 0; second < 4; second++)
        { life.Hear(a, 1, 1, true, false, "0123AB", At(second)); life.Hear(a, 1, 1, false, false, "0123AB", At(second + .5)); }
        for (int second = 4; second < 20; second++) { life.Hear(b, 1, 1, false, false, "0123AB", At(second)); }
        stream = b;
        View(life, 1, both, 20, "Disarmed + System 1 was armed 17 s ago, its signal was lost", "the uid of one of two aircraft");
        // Armed Y shows only one time between the heartbeats of X on stream a. The disarmed X on stream b does not prove that Y is.
        life = new ArmMemory(); stream = b;
        foreach (var (second, armed) in new[] { (0.0, true), (.4, false), (1.0, true), (1.4, false) })
        { life.Hear(a, 1, 1, armed, false, "0123AB", At(second)); }
        for (int second = 0; second < 12; second++) { life.Hear(b, 1, 1, false, false, "0123AB", At(second + .6)); }
        View(life, 1, both, 12, "Disarmed + System 1 was armed 11 s ago, its signal was lost", "one return of an armed aircraft");
        // Y is armed on stream a and goes. X comes there, and X is also on stream b.
        life = new ArmMemory(); object numberY = new object(), numberX = new object();
        for (int second = 0; second < 3; second++) { life.Hear(a, 1, 1, true, false, "0456CD", At(second), numberY); }
        for (int second = 10; second < 20; second++)
        { life.Hear(a, 1, 1, false, false, "0123AB", At(second), numberX); life.Hear(b, 1, 1, false, false, "0123AB", At(second + .4)); }
        View(life, 1, both, 20, "Disarmed + System 1 was armed 18 s ago, its signal was lost", "the number of the aircraft that came later");
        // The proof stays after a silence of stream b, which forgets its number.
        life = new ArmMemory(); life.Hear(a, 1, 1, true, false, "0123AB", At(0));
        foreach (int second in new[] { 60, 61, 62, 70, 71 })
        { life.Hear(b, 1, 1, false, false, second == 60 ? "" : "0123AB", At(second), second == 60 ? null : numberX); }
        View(life, 1, both, 71, "Disarmed", "a proof before a silence");
        // Y goes, and the operator connects to X. Mission Planner still has the number of Y for the first heartbeats.
        life = new ArmMemory();
        for (int second = 0; second < 3; second++) { life.Hear(a, 1, 1, true, false, "0456CD", At(second), numberY); }
        for (int second = 10; second < 20; second++)
        { life.Hear(b, 1, 1, false, false, second < 15 ? "0456CD" : "0123AB", At(second), second < 15 ? numberY : numberX); }
        View(life, 1, new[] { b }, 20, "Disarmed + System 1 was armed 18 s ago, its signal was lost", "the number of the connection before");
        // Aircraft X is on both streams. It arms and is silent, and then a different aircraft comes on stream a. Mission Planner still
        // has the uid of X there, until a new answer comes.
        foreach (bool answered in new[] { false, true })
        {
            object first = new object(), next = answered ? new object() : first; stream = a;
            life = new ArmMemory();
            for (int second = 0; second < 3; second++)
            { life.Hear(a, 1, 1, false, false, second == 0 ? "" : "0123AB", At(second), second == 0 ? null : first); life.Hear(b, 1, 1, false, false, "0123AB", At(second)); }
            for (int second = 3; second < 9; second++) { life.Hear(b, 1, 1, true, false, "0123AB", At(second)); }
            for (int second = 20; second < 25; second++)
            { life.Hear(a, 1, 1, false, false, "0123AB", At(second), second < 22 ? first : next); }
            View(life, 1, both, 24.5, answered ? "Disarmed" : "Disarmed + System 1 was armed 16 s ago, its signal was lost",
                "a stream after a silence, with a new answer = " + answered);
        }
        // The same, and X arms on stream a and goes too. X can prove only its own disarm.
        life = new ArmMemory(); stream = b;
        for (int second = 0; second < 3; second++) { life.Hear(a, 1, 1, true, false, "0456CD", At(second), numberY); }
        for (int second = 10; second < 14; second++)
        { life.Hear(a, 1, 1, second > 11, false, second == 10 ? "0456CD" : "0123AB", At(second), second == 10 ? numberY : numberX); }
        for (int second = 20; second < 28; second++)
        { life.Hear(a, 1, 1, false, false, "0123AB", At(second), numberX); life.Hear(b, 1, 1, false, false, "0123AB", At(second + .4)); }
        View(life, 1, both, 28, "Disarmed + System 1 was armed 15 s ago, its signal was lost", "two lost aircraft on one stream");
        // X is on both streams with one number. Armed Y takes stream a before it is silent, and Mission Planner keeps the number.
        life = new ArmMemory();
        for (int second = 0; second < 9; second++)
        { life.Hear(a, 1, 1, second > 1, false, "0123AB", At(second), numberX); life.Hear(b, 1, 1, false, false, "0123AB", At(second + .4), numberY); }
        View(life, 1, both, 8.5, on + " + " + two, "one number, but armed and disarmed for 4 s");
        // X arms and disarms on stream b. This is still not the disarm of Y.
        for (int second = 9; second < 40; second++) { life.Hear(b, 1, 1, second == 12, false, "0123AB", At(second + .4), numberY); }
        View(life, 1, both, 40, "Disarmed + System 1 was armed 32 s ago, its signal was lost", "a stream that was disarmed before");
        // The same, and stream b gets the number of X only after Y is gone.
        life = new ArmMemory();
        for (int second = 0; second < 17; second++)
        {
            if (second < 5) { life.Hear(a, 1, 1, second > 0, false, "0123AB", At(second), numberX); }
            life.Hear(b, 1, 1, second == 6, false, second < 5 ? "" : "0123AB", At(second + .4), second < 5 ? null : numberY);
        }
        View(life, 1, both, 16.5, "Disarmed + System 1 was armed 12 s ago, its signal was lost", "a number that came later");
        // The same, and one heartbeat of X comes on stream a while Y is there.
        life = new ArmMemory();
        foreach (var (second, armed) in new[] { (0.0, false), (1.0, true), (2.0, true), (3.0, true), (3.8, false), (4.8, true), (5.8, true), (6.8, true) })
        {
            life.Hear(a, 1, 1, armed, false, "0123AB", At(second), numberX);
            life.Hear(b, 1, 1, false, false, "0123AB", At(second + .1), numberY);
        }
        for (int second = 8; second < 21; second++) { life.Hear(b, 1, 1, second == 8, false, "0123AB", At(second), numberY); }
        View(life, 1, both, 20.5, "Disarmed + System 1 was armed 13 s ago, its signal was lost", "one heartbeat of the other aircraft");
        // The same, and the disarm of X on stream b comes in a gap of 3.2 s of Y.
        void HearBoth(params (double Second, char Stream, bool Armed)[] beats)
        {
            life = new ArmMemory();
            foreach (var (second, on1, armed) in beats)
            { life.Hear(on1 == 'a' ? a : b, 1, 1, armed, false, "0123AB", At(second), on1 == 'a' ? numberX : numberY); }
        }
        HearBoth((2, 'a', false), (2, 'b', false), (4, 'a', true), (4, 'b', true), (6, 'b', true), (7, 'a', true), (8, 'b', false),
            (10.1, 'b', false), (10.2, 'a', true), (11.2, 'a', true), (11.3, 'b', false), (12, 'b', true), (13, 'b', false),
            (14, 'b', false), (15, 'b', false), (16, 'b', false), (17, 'b', false), (18, 'b', false));
        View(life, 1, both, 18, "Disarmed + System 1 was armed 6 s ago, its signal was lost", "a disarm in a gap of the other aircraft");
        // One aircraft on two links that are up to 2.5 s late: it disarms for 4 s between two flights.
        HearBoth((1, 'a', true), (1, 'b', true), (4, 'a', true), (4, 'b', true), (5, 'b', true), (6, 'b', false), (7.5, 'a', true),
            (7.6, 'a', false), (8, 'b', false), (9, 'a', false), (9.5, 'a', false), (10, 'a', true), (10.5, 'b', false),
            (11, 'a', true), (11.5, 'b', true), (12, 'a', true), (12.5, 'b', true), (13, 'a', true), (13.5, 'b', true),
            (14, 'a', true), (14.5, 'b', true), (15, 'a', false), (15.5, 'b', true), (16, 'a', false), (16.5, 'b', true),
            (17, 'a', false), (17.5, 'b', false), (18, 'a', false), (18.5, 'b', false), (19, 'a', false), (19.5, 'b', false),
            (20, 'a', false), (20.5, 'b', false), (21, 'a', false), (21.5, 'b', false));
        stream = a; View(life, 1, both, 22, "Disarmed", "two flights on two late links"); stream = b;
        // Two simulated aircraft with one number say nothing about the real one.
        life = new ArmMemory(); object simulator = new object(); life.Simulation(simulator);
        for (int beat = 0; beat < 5; beat++) { life.Hear(simulator, 1, 1, beat % 2 == 0, true, "", At(beat * .2)); }
        life.Hear(a, 1, 1, true, false, "0123AB", At(20), numberX);
        for (int second = 24; second < 31; second++) { life.Hear(b, 1, 1, false, false, "0123AB", At(second), numberY); }
        View(life, 1, both, 30, "Disarmed", "two simulated aircraft before");
        // Y is armed on stream b and goes. The link that had Y long before connects to X, and it still has the number of Y.
        life = new ArmMemory(); object again = new object();
        life.Hear(a, 1, 1, false, false, "0456CD", At(0), numberY); life.Hear(b, 1, 1, true, false, "0456CD", At(1810), numberX);
        View(life, 1, new[] { b }, 1810.5, "Armed", "a link that closed 30 minutes ago");
        for (int second = 1820; second < 1825; second++) { life.Hear(again, 1, 1, false, false, "0456CD", At(second), numberY); }
        stream = again;
        View(life, 1, new[] { again, b }, 1824.5, "Disarmed + System 1 was armed 14 s ago, its signal was lost", "an old number after 30 minutes");
        stream = b;
        // One aircraft: the number of the second link was there before NOMAD heard it. An earlier motor test does not change the proof.
        life = new ArmMemory();
        foreach (var (second, armed) in new[] { (0.0, true), (.4, false), (1.4, true), (2.4, false), (3.4, false), (4.4, false), (5.4, false) })
        { life.Hear(a, 1, 1, armed, false, "0123AB", At(second), numberX); }
        for (int second = 6; second < 9; second++) { life.Hear(a, 1, 1, true, false, "0123AB", At(second), numberX); }
        for (int second = 12; second < 15; second++) { life.Hear(b, 1, 1, false, false, "0123AB", At(second), numberY); }
        View(life, 1, both, 15, "Disarmed + System 1 was armed 13 s ago, its signal was lost", "the lost aircraft of the motor test");
        life = new ArmMemory();
        foreach (var (second, armed) in new[] { (0.0, true), (.4, false), (1.4, true), (2.4, true), (3.4, true), (4.4, true), (5.4, false),
            (6.4, false), (7.4, false), (8.4, false), (9.4, true), (10.4, true) })
        { life.Hear(a, 1, 1, armed, false, "0123AB", At(second), numberX); }
        for (int second = 14; second < 17; second++) { life.Hear(b, 1, 1, false, false, "0123AB", At(second), numberY); }
        View(life, 1, both, 17, "Disarmed", "a proof after a motor test");
        // The link delivers a heartbeat from before the arming last, and then it is silent.
        life = new ArmMemory(); life.Hear(a, 1, 1, true, false, "", At(1)); life.Hear(a, 1, 1, false, false, "", At(3.9));
        stream = a; View(life, 1, one, 6, "Armed", "a late heartbeat is not a disarm"); stream = b;
        for (int second = 8; second < 12; second++) { life.Hear(b, 1, 1, false, false, "", At(second)); }
        View(life, 1, both, 12, "Disarmed + System 1 was armed 11 s ago, its signal was lost", "heartbeats in the wrong order");
        stream = a;
        // The slow link delivers a heartbeat from before the arming.
        life = new ArmMemory(); life.Hear(b, 1, 1, false, false, "0123AB", At(0)); life.Hear(a, 1, 1, true, false, "0123AB", At(1));
        life.Hear(b, 1, 1, false, false, "0123AB", At(2));
        View(life, 1, both, 10, "System 1 was armed 9 s ago, no signal", "a late heartbeat of the slow link");
        // A link delivers the late heartbeats of one aircraft together: this is not two aircraft.
        life = new ArmMemory(); int late = 0;
        foreach (bool armed in new[] { true, false, true, true, false, false }) { life.Hear(a, 1, 1, armed, false, "", At(late++ * .01)); }
        View(life, 1, both, 1, "Armed", "late heartbeats together");
        life = new ArmMemory(); life.Hear(b, 2, 1, true, false, "", At(0)); life.Hear(a, 1, 1, false, false, "", At(10));
        life.Hear(b, 3, 1, true, false, "", At(10));
        View(life, 1, both, 10, "Disarmed + ARMED: system 3 · System 2 was armed 10 s ago, no signal", "one other is armed and one is silent");
        life.Hear(b, 2, 1, true, false, "", At(11)); View(life, 1, both, 11, "Disarmed + ARMED: systems 2, 3", "the silent one came back");
        // A simulation shows its state when there is nothing to say about a real aircraft, and it ends with its connection.
        life = new ArmMemory(); life.Simulation(b); life.Hear(a, 1, 1, false, false, "", At(0)); life.Hear(b, 1, 1, true, false, "", At(8));
        View(life, 1, both, 8, "Armed", "only the simulation has a signal");
        View(life, 1, both, 20, "System 1 was armed 12 s ago, no signal", "the simulation is silent on an open link");
        View(life, 1, one, 20, "Unknown", "the simulation ended");
    }

    // A slow computer can add seconds to a time. ArmTable checks the exact times.
    private static string WithoutSeconds(string text) => System.Text.RegularExpressions.Regex.Replace(text, @"\d+ s ago", "N s ago");

    // The same through the packets and links of Mission Planner, and the header.
    private static void ArmAcrossLinks()
    {
        var comports = global::MissionPlanner.MainV2.Comports;
        var header = new PageHeader();
        string Header() { header.Show("Dashboard"); return WithoutSeconds(string.Join(" | ", new[] { header.Arm, header.Others }
            .Where(badge => badge.Visibility == System.Windows.Visibility.Visible).Select(badge => badge.Words.Text))); }
        // An aircraft that was armed some seconds before.
        void WasArmed(SyntheticLink link, bool simulated = false) => ArmReader.Memory.Hear(link.Port.BaseStream, 1, 1, true, simulated, "",
            ArmReader.Time - TimeSpan.FromSeconds(10));
        using (var link = new SyntheticLink(1))
        {
            var live = OutputController.CurrentConnection;
            OutputController.CurrentConnection = () => null;
            Check(Header() == "No aircraft", "There is no connection, and the header says: " + Header());
            OutputController.CurrentConnection = live;
            // Mission Planner has "disarmed" here before the aircraft says anything.
            Check(Header() == "Arm state not known", "No heartbeat arrived, and the header says: " + Header());
            link.Heartbeat(1, true, MAVLink.MAV_AUTOPILOT.INVALID);
            Check(Header() == "Arm state not known", "A ground station looks like an aircraft: " + Header());
            link.Heartbeat(1, false); Check(Header() == "DISARMED", "A new heartbeat is disarmed, and the header says: " + Header());
            Check(header.Arm.Background == System.Windows.Media.Brushes.Transparent, "DISARMED is a filled badge.");
            link.Heartbeat(1, true); Check(Header() == "ARMED", "A new heartbeat is armed, and the header says: " + Header());
            Check(header.Arm.Background == WpfTheme.Text, "ARMED is not a filled badge.");
            // Mission Planner keeps only the last heartbeat of the two.
            // They must come in 1.5 s, so a slow computer needs more than one try.
            for (int index = 0; index < 20 && !Header().Contains("Two aircraft"); index++)
            { link.Heartbeat(1, false); link.Heartbeat(1, true); link.Heartbeat(1, false); }
            Check(Header() == "ARMED | Two aircraft use id 1. Give each aircraft its own id.", "Two aircraft are on one link: " + Header());
            Check((string)header.Others.ToolTip == "Two aircraft use id 1. Give each aircraft its own id.", "The tooltip does not have all words.");
            ArmReader.Memory.Clear(); WasArmed(link); link.Close();
            Check(Header() == "System 1 was armed N s ago, disconnected", "The link of an armed aircraft closed: " + Header());
            Check(header.Arm.Background == System.Windows.Media.Brushes.Transparent, "An old ARMED is still a filled badge.");
        }
        using (var second = new SyntheticLink(1))
        using (var first = new SyntheticLink(1))
        {
            comports.Add(second.Port);
            try
            {
                // The operator connected to a different aircraft. Mission Planner uses its link object again, with a new stream.
                // The number of the autopilot proves that it is the same aircraft. A number of only zeros is no number.
                foreach (var (old, present, expected) in new[] { ((byte)0, (byte)0, true), ((byte)5, (byte)6, true), ((byte)5, (byte)5, false) })
                {
                    using var link = new SyntheticLink(1); using var next = new SyntheticLink(1);
                    OutputController.CurrentConnection = () => link.Port;
                    link.Heartbeat(1, false); link.Version(1, old); link.Heartbeat(1, false); WasArmed(link);
                    link.Close(); link.Port.MAVlist.Clear(); link.Port.BaseStream = next.Port.BaseStream;
                    link.Heartbeat(1, false); link.Version(1, present); link.Heartbeat(1, false); string words = Header();
                    Check(words == "DISARMED" + (expected ? " | System 1 was armed N s ago, its signal was lost" : ""),
                        "After a new connection, with the numbers " + old + " and " + present + ", the header says: " + words);
                }
                // Mission Planner forgets a second link that closes.
                ArmReader.Memory.Clear(); second.Heartbeat(7, true); first.Heartbeat(1, false); comports.Remove(second.Port);
                Check(Header() == "DISARMED | ARMED: system 7", "An armed aircraft on a link that is gone: " + Header());
            }
            finally { comports.Remove(second.Port); }
        }
        // The parameters tell a simulation from a real aircraft. Without them, it counts as real.
        foreach (bool parameters in new[] { true, false })
        {
            using var link = new SyntheticLink(1);
            link.Heartbeat(1, false);
            if (parameters) { link.Port.MAVlist[1, 1].param.Add(new MAVLink.MAVLinkParam("SIM_SPEEDUP", 1, MAVLink.MAV_PARAM_TYPE.REAL32)); }
            link.Heartbeat(1, true); link.Close();
            string expected = parameters ? "No aircraft" : "ARMED";
            Check(Header() == expected, "With the parameters of a simulation = " + parameters + ", the header says: " + Header());
        }
        // A log playback is not an aircraft. A loaded log on an open link is not a playback.
        using (var link = new SyntheticLink(1))
        {
            link.Port.logreadmode = true; link.Heartbeat(1, true);
            Check(Header() == "No aircraft", "A log playback looks like an aircraft: " + Header());
            link.Port.logreadmode = false; link.Port.logplaybackfile = new BinaryReader(new MemoryStream()); link.Heartbeat(1, true);
            Check(Header() == "ARMED", "A loaded log hides an armed aircraft: " + Header());
        }
        // The state from before must not stay when the read fails.
        using (var link = new SyntheticLink(1))
        {
            link.Heartbeat(1, true); Header(); bool thrown = false;
            OutputController.CurrentConnection = () => throw new InvalidOperationException("example");
            try { header.Show("Dashboard"); } catch (InvalidOperationException) { thrown = true; }
            Check(thrown && header.Arm.Words.Text == "Arm state not known", "After a failed read, the header says: " + header.Arm.Words.Text);
        }
    }

    // The simulator that NOMAD starts. Its link has no parameters, so NOMAD must know before the first heartbeat that its aircraft
    // is a simulation. Then nothing stays when the connection closes, also when Mission Planner closes it.
    private static void OwnSimulation(string directory)
    {
        var listener = new System.Net.Sockets.TcpListener(System.Net.IPAddress.Loopback, 0); listener.Start();
        var before = OutputController.CurrentConnection;
        var current = new MAVLinkInterface { BaseStream = new global::MissionPlanner.Comms.TcpSerial { autoReconnect = false } };
        var links = new List<MAVLinkInterface> { current };
        var owner = new NativeSimulationConnection(() => current, () => links, value => current = value,
            action => { action(); return System.Threading.Tasks.Task.CompletedTask; });
        ArmReader.Memory.Clear(); OutputController.CurrentConnection = () => null;
        try
        {
            // The peer never answers, so the connection stays at its start.
            var connect = owner.ConnectAsync(new SimulationEndpoint { Host = System.Net.IPAddress.Loopback, SystemId = 1,
                MavlinkPort = ((System.Net.IPEndPoint)listener.LocalEndpoint).Port }, directory, CancellationToken.None);
            MAVLinkInterface Link()
            {
                object owned = typeof(NativeSimulationConnection).GetField("_owned", Hidden).GetValue(owner);
                return (MAVLinkInterface)owned?.GetType().GetField("Link", Hidden).GetValue(owned);
            }
            var clock = System.Diagnostics.Stopwatch.StartNew();
            while (Link()?.logfile == null && clock.ElapsedMilliseconds < 10000) { Thread.Sleep(10); }
            Check(Link()?.logfile != null, "The connection to the simulator did not start: " + connect.Status + " " + connect.Exception);
            ArmReader.Memory.Hear(Link().BaseStream, 1, 1, true, false, "", ArmReader.Time);
            var view = ArmReader.Read();
            Check(view.State == ArmState.None && view.OtherWords == "", "A simulation of NOMAD that has no connection is an aircraft: " +
                view.State + ", " + view.OtherWords);
            owner.CloseOwned();
            // Mission Planner gives up its handshake after 30 s, and nothing here needs that end.
            _ = connect.ContinueWith(ended => ended.Exception, System.Threading.Tasks.TaskScheduler.Default);
        }
        finally { OutputController.CurrentConnection = before; owner.CloseOwned(); listener.Stop(); foreach (var link in links) { link.Dispose(); } }
    }

    // The plugin connects the memory to the packets of each link when it starts, and removes it when it ends.
    private static void ArmWithPlugin()
    {
        using var link = new SyntheticLink(1);
        LinkPackets.Watch(link.Port);
        ArmState State() => ArmReader.Read().State;
        link.Raise(1, true); Check(State() == ArmState.Unknown, "A packet came to the arm state without the plugin: " + State());
        NOMADPlugin.WatchConnection();
        try { link.Raise(1, true); Check(State() == ArmState.Armed, "The plugin does not read the packets of a link: " + State()); }
        finally { typeof(NOMADPlugin).GetMethod("StopCustomControls", Hidden).Invoke(new NOMADPlugin(), null); }
        ArmReader.Memory.Clear();
        link.Raise(1, true); Check(State() == ArmState.Unknown, "The arm state still reads packets after the plugin ended: " + State());
    }

    // Mission Planner disposes the NOMAD screen when the operator goes to a different page. The memory does not need it.
    private static void ArmWithoutScreen()
    {
        using var link = new SyntheticLink(1);
        using var service = new NotificationService();
        var previous = NotificationService.Shared;
        NotificationService.Shared = service;
        try
        {
            NOMADMainScreen Screen()
            {
                var screen = new NOMADMainScreen(new NOMADConfig());
                screen.Activate(); return screen;
            }
            link.Heartbeat(1, false); Screen().Dispose();
            link.Heartbeat(1, true); link.Port.MAVlist.Clear(); link.Close();
            using var again = Screen();
            var header = (PageHeader)typeof(NOMADMainScreen).GetField("_pageHeader", Hidden).GetValue(again);
            // The heartbeat can still be new.
            Check(header.Arm.Words.Text == "ARMED" || WithoutSeconds(header.Arm.Words.Text) == "System 1 was armed N s ago, disconnected",
                "The aircraft armed and lost its link while the screen was closed, and the header says: " + header.Arm.Words.Text);
            again.Deactivate();
        }
        finally { NotificationService.Shared = previous; }
    }

    // The header on the real screen: which aircraft it talks about, and how fast it follows that aircraft.
    private static void HeaderOnScreen()
    {
        using var link = new SyntheticLink(2);
        using var service = new NotificationService();
        var previous = NotificationService.Shared;
        NotificationService.Shared = service;
        try
        {
            using var host = new InactiveRenderForm { ClientSize = new Size(1180, 760), StartPosition = FormStartPosition.Manual,
                Location = new Point(-20000, -20000), ShowInTaskbar = false };
            // The slowest monitor interval that the settings accept.
            using var screen = new NOMADMainScreen(new NOMADConfig { AircraftName = "Survey Copter", LinkMonitorInterval = 5000 })
                { Dock = DockStyle.Fill };
            host.Controls.Add(screen); host.Show(); screen.Activate();
            var bar = (Control)typeof(NOMADMainScreen).GetField("_pageHeaderHost", Hidden).GetValue(screen);
            string Header() => string.Join(" | ", Texts(((System.Windows.Forms.Integration.ElementHost)bar).Child).Select(block => block.Text));
            // The aircraft sends its heartbeat each 0.1 s, so a busy computer does not make it look silent.
            void Expect(bool armed, int seconds, string words, string reason)
            {
                var clock = System.Diagnostics.Stopwatch.StartNew();
                do { link.Heartbeat(2, armed); Application.DoEvents(); Thread.Sleep(100); }
                while (Header() != words && clock.ElapsedMilliseconds < seconds * 1000);
                Check(Header() == words, $"{reason}, and after {seconds} s the header says '{Header()}'.");
            }
            // The name of the NOMAD profile would look like the live aircraft.
            Expect(false, 2, "Dashboard | DISARMED | System 2", "The selected aircraft is disarmed");
            Expect(true, 2, "Dashboard | ARMED | System 2", "The aircraft armed");
            Expect(false, 6, "Dashboard | DISARMED | System 2", "The aircraft disarmed");
            Check(!bar.TabStop, "Tab stops at the header, which has no control.");
            screen.Deactivate();
        }
        finally { NotificationService.Shared = previous; }
    }

    private static IEnumerable<System.Windows.Controls.TextBlock> Texts(System.Windows.DependencyObject part)
    {
        if (part is System.Windows.UIElement element && element.Visibility != System.Windows.Visibility.Visible) { yield break; }
        if (part is System.Windows.Controls.TextBlock text && text.Text != "") { yield return text; }
        for (int index = 0; index < System.Windows.Media.VisualTreeHelper.GetChildrenCount(part); index++)
        { foreach (var below in Texts(System.Windows.Media.VisualTreeHelper.GetChild(part, index))) { yield return below; } }
    }

    // The oldest tracking events are at the end of a menu that is higher than the screen.
    private static void LongMenu()
    {
        var menu = new System.Windows.Controls.ContextMenu();
        menu.Resources.MergedDictionaries.Add(WpfTheme.Resources());
        for (int item = 1; item <= 32; item++) { menu.Items.Add(new System.Windows.Controls.MenuItem { Header = "Event " + item }); }
        void Place() { menu.Measure(new System.Windows.Size(300, 400)); menu.Arrange(new System.Windows.Rect(0, 0, 300, 400)); menu.UpdateLayout(); }
        Place();
        for (int item = 0; item < 32; item++) { ((System.Windows.FrameworkElement)menu.Items[item]).BringIntoView(); }
        Application.DoEvents(); Place();
        var last = (System.Windows.FrameworkElement)menu.Items[31];
        var place = last.TransformToAncestor(menu).TransformBounds(new System.Windows.Rect(last.RenderSize));
        Check(place.Height > 0 && place.Bottom <= 400, $"The last event of a long menu is at {place.Bottom:0} of 400, and nothing scrolls to it.");
    }

    // A form that sets no name gets it from the text beside the field.
    private static void FieldLabels()
    {
        string Name(System.Windows.FrameworkElement field) =>
            System.Windows.Automation.Peers.UIElementAutomationPeer.CreatePeerForElement(field).GetName();
        var beside = new System.Windows.Controls.TextBox();
        var line = new System.Windows.Controls.WrapPanel { Children = { beside } };
        var row = new System.Windows.Controls.Grid { Children = { new System.Windows.Controls.TextBlock { Text = "Deadzone" }, line } };
        var own = new System.Windows.Controls.TextBox();
        System.Windows.Automation.AutomationProperties.SetName(own, "Own name");
        var alone = new System.Windows.Controls.TextBox();
        var root = new System.Windows.Controls.StackPanel { Children = { row, new System.Windows.Controls.TextBlock { Text = "Other" }, own,
            WpfUi.Section("Group"), alone } };
        using var window = new InactiveRenderForm { ClientSize = new Size(400, 300), StartPosition = FormStartPosition.Manual,
            Location = new Point(-2000, -2000), ShowInTaskbar = false };
        window.Controls.Add(WpfUi.Host(root)); window.Show(); Application.DoEvents();
        // The tooltip window is transparent, so nothing shows on the desktop.
        var tip = new System.Windows.Controls.ToolTip { Content = "Tip", PlacementTarget = beside, Opacity = 0, IsOpen = true };
        Application.DoEvents();
        Check(tip.Template?.FindName("Tip", tip) != null, "A tooltip does not have the NOMAD style.");
        tip.IsOpen = false;
        Check(Name(beside) == "Deadzone", "A field did not get the label beside it: " + Name(beside));
        Check(Name(own) == "Own name", "A label replaced the name of a field: " + Name(own));
        Check(Name(alone) == "", "A heading became the name of a field: " + Name(alone));
    }

    private static void Theme(string directory)
    {
        var config = new NOMADConfig { AircraftName = "Synthetic UI" };
        using var service = new NotificationService();
        var previous = NotificationService.Shared;
        NotificationService.Shared = service;
        try
        {
            int simulationOwners = 0;
            NOMADMainScreen.SetSimulationFactory(() => { simulationOwners++; return null; });
            using var screen = new NOMADMainScreen(config);
            Check(simulationOwners == 0, "Constructing the normal screen created a simulation owner.");
            var simulationButton = (System.Windows.Controls.Button)typeof(NOMADMainScreen).GetField("_btnSimulation", Hidden).GetValue(screen);
            Check((string)simulationButton.Content == "Testing & simulation",
                "Simulation navigation lost its label or treated the ampersand as a shortcut.");
            using var settings = new NOMADSettingsForm(new NOMADProfiles(config));
            using var payload = new PayloadEditorForm(new JArray(), -1, "synthetic");
            using var router = new RouterLinkEditorForm(config, -1, "synthetic");
            using var input = new InputBindingEditorForm(config, -1);
            using var payloadControls = new ActuatorControlPanel(config);
            var payloadStatus = (System.Windows.Controls.TextBlock)typeof(ActuatorControlPanel).GetField("_status", Hidden).GetValue(payloadControls);
            Check(string.IsNullOrEmpty(payloadStatus.Text) && payloadStatus.Visibility == System.Windows.Visibility.Collapsed,
                "Idle payload controls displayed boilerplate instead of action status.");
            using var form = new NOMADForm { BackColor = NOMADTheme.BG_DARK };
            using var simulationSession = new SimulationSession();
            using var simulation = new NOMADSimulationView(simulationSession, CancellationToken.None, detectOnOpen: false);
            form.Controls.Add(WpfUi.Host(WpfUi.Action("Save", () => { })));
            foreach (var root in new Control[] { screen, settings, payload, router, input, form, simulation })
            { RetainsTheme(root); UsesWpfBody(root); }
            typeof(NOMADMainScreen).GetMethod("ShowView", Hidden).Invoke(screen, new object[] { "Dashboard" });
            Capture(screen, directory, "dashboard.png", new Size(1180, 760));
            Capture(settings, directory, "settings.png", settings.Size);
            Capture(input, directory, "input-editor.png", input.Size);
            simulation.CreateControl(); Pump(() => HiddenField(simulation, "_wait") == null);
            Capture(simulation, directory, "simulation.png", new Size(1180, 760));
            Check(!simulationSession.Status.Active, "An inactive simulation render launched a simulator.");
            config.VideoInputs.Add(new VideoInputProfile { Name = "Example receiver", Url = "rtsp://camera.invalid/live" });
            config.VideoInputs.Add(new VideoInputProfile { Name = "Alternate receiver", Url = "rtsp://alternate.invalid/live" });
            config.SelectedVideoInputName = "Example receiver";
            using var player = new VideoInputPlayer(config, true, CancellationToken.None,
                () => throw new InvalidOperationException("A stopped render must not start a pipeline."), (owner, name) => false);
            Capture(player, directory, "video-selector.png", new Size(800, 500));
            var videoSession = (VideoSession)typeof(EmbeddedVideoPlayer).GetField("_session", Hidden).GetValue(player.Player);
            var visionStatus = (System.Windows.Controls.TextBlock)typeof(EmbeddedVideoPlayer).GetField("_lblVisionStatus", Hidden).GetValue(player.Player);
            foreach (var prerequisite in new[] { ("gpu", MediaWire.NvidiaUnavailable), ("runtime", MediaWire.VisualCppRequired) })
            {
                typeof(VideoSession).GetField("_trackerError", Hidden).SetValue(videoSession, prerequisite.Item2);
                typeof(EmbeddedVideoPlayer).GetMethod("UpdateVisionStatus", Hidden).Invoke(player.Player, null);
                Check(visionStatus.Text == prerequisite.Item2, "Vision status hid its actionable prerequisite");
                Capture(player, directory, "vision-" + prerequisite.Item1 + ".png", new Size(800, 500));
                Capture(player, directory, "vision-" + prerequisite.Item1 + "-narrow.png", new Size(380, 500));
                Check(visionStatus.ActualHeight >= visionStatus.DesiredSize.Height,
                    "Vision prerequisite was clipped in a narrow viewport");
            }
            foreach (var name in new[] { "GimbalJoystickWindow", "NotificationToast+ToastForm" })
            {
                var type = typeof(NOMADConfig).Assembly.GetType("NOMAD.MissionPlanner." + name, true);
                Check(Attribute.IsDefined(type, typeof(PreventThemingAttribute)), name + " has no host theme opt-out.");
            }
            Check((string)((System.Windows.Controls.CheckBox)typeof(NOMADSettingsForm).GetField("_chkRouterClientEnabled", Hidden)
                .GetValue(settings)).Content == "Enable", "Router checkbox is not labelled Enable.");
            using var host = new Form { BackColor = Color.Magenta };
            ThemeManager.ApplyThemeTo(host);
            Check(host.BackColor != Color.Magenta, "NOMAD disabled host theming globally.");
        }
        finally { NOMADMainScreen.SetSimulationFactory(null); NotificationService.Shared = previous; }
    }
}
