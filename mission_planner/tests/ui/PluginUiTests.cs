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
        var padded = new System.Windows.Controls.Grid { Margin = new System.Windows.Thickness(12) };
        using (var bridge = WpfUi.Host(padded))
        { Check(padded.Margin == new System.Windows.Thickness(12), "The native bridge removed the WPF page padding."); }
        ThemeContrast();
        ArmTable();
        Check(!System.Windows.Input.KeyboardNavigation.GetIsTabStop(new JoystickPad(0)), "Tab stops at the pad, which has no function for a key.");
        ArmAcrossLinks();
        OwnSimulation();
        ArmWithoutScreen();
        HeaderArmState();
        HeaderOnScreen();
        LongMenu();
        FieldLabels();
        Theme(directory);
        SettingsInputPause();
        GimbalScreenAxes();
        GimbalPreferenceFailure(directory);
        GimbalSelectedModeAtOpen();
        TerminationInstructionFits();
        InputEditorInterpretation(directory);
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
        GimbalController.SetTargetAngles(0, 0);
        pluginType.GetMethod("PauseCustomInputs", Hidden).Invoke(plugin, null);
        using var list = new ComboBox(); list.Items.AddRange(new object[] { "First", "Second" }); list.SelectedIndex = 0;
        var down = Message.Create(list.Handle, 0x0100, (IntPtr)Keys.Down, IntPtr.Zero);
        Check(!Application.FilterMessage(ref down), "Settings pause still intercepted list navigation.");
        list.SelectedIndex = 1;
        Check(GimbalController.TargetPitchDeg == 0 && GimbalController.TargetRollDeg == 0 && config.GimbalArrowKeysEnabled,
            "Settings list navigation moved gimbal or changed saved arrow preference.");
        output.GetMethod("Shutdown", BindingFlags.Static | BindingFlags.NonPublic).Invoke(null, null);
    }

    private static void GimbalScreenAxes()
    {
        var config = new NOMADConfig { AircraftName = "Screen-axis fixture", GimbalMountMode = (int)MountMode.RcTargeting,
            JoystickGimbalHorizontalAxis = "Roll", JoystickGimbalVerticalAxis = "Yaw",
            JoystickGimbalHorizontalInverted = true };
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
            Check(Math.Abs(GimbalController.TargetRollDeg + 1.5f) < .001f &&
                Math.Abs(GimbalController.TargetYawDeg - .75f) < .001f && GimbalController.TargetPitchDeg == 0,
                "Gimbal screen pad did not apply the selected axes/inversion or moved its unselected axis.");
            Check(((System.Windows.Controls.TextBlock)type.GetField("_lblYaw", Hidden).GetValue(window)).Text.Contains(.75f.ToString("0.0")),
                "Gimbal screen omitted its updated yaw target readout.");
        }
        finally { window.Close(); OutputController.Shutdown(); }
    }

    private static void GimbalPreferenceFailure(string directory)
    {
        string blocker = Path.Combine(directory, "profile-parent-blocker");
        File.WriteAllText(blocker, "Owned save-failure fixture");
        var profiles = new NOMADProfiles(new NOMADConfig { AircraftName = "Preference failure fixture" });
        typeof(NOMADProfiles).GetField("_path", Hidden).SetValue(profiles, Path.Combine(blocker, "profiles.json"));
        OutputController.Initialize(profiles.Selected.Config);
        GimbalController.ApplyProfile(profiles.Selected.Config);
        GimbalController.SetTargetAngles(0, 0);
        using var filter = new GimbalArrowKeyFilter(profiles);
        using var service = new NotificationService();
        var previous = NotificationService.Shared;
        NotificationService.Shared = service;
        using var window = (Form)typeof(GimbalJoystickWindow).GetConstructor(Hidden, null,
            new[] { typeof(NOMADConfig) }, null).Invoke(new object[] { profiles.Selected.Config });
        try
        {
            var checkbox = (System.Windows.Controls.CheckBox)typeof(GimbalJoystickWindow).GetField("_chkArrowKeys", Hidden).GetValue(window);
            checkbox.IsChecked = true;
            Check(checkbox.IsChecked != true && !GimbalArrowKeyFilter.Enabled && !profiles.Selected.Config.GimbalArrowKeysEnabled &&
                service.Notifications.Count == 1 && service.Notifications[0].Severity == NotificationSeverity.Warning,
                "Failed keyboard-preference save escaped the UI, retained a false checkbox, or hid its warning.");
            Capture(window, directory, "gimbal-save-failure.png", window.Size);
            using var notifications = new NotificationPanel(service);
            Capture(notifications, directory, "gimbal-save-warning.png", new Size(450, 260));
            string validPath = Path.Combine(directory, "keyboard-profile.json");
            typeof(NOMADProfiles).GetField("_path", Hidden).SetValue(profiles, validPath);
            bool saving = true;
            filter.CanSave = () => !saving;
            checkbox.IsChecked = true;
            Check(checkbox.IsChecked != true && !GimbalArrowKeyFilter.Enabled && !profiles.Selected.Config.GimbalArrowKeysEnabled &&
                !File.Exists(validPath), "A concurrent save admitted a keyboard preference or changed its UI state.");
            saving = false;
            checkbox.IsChecked = true;
            Check(checkbox.IsChecked == true && GimbalArrowKeyFilter.Enabled &&
                NOMADProfiles.LoadFromPaths(validPath, validPath + ".bak").Selected.Config.GimbalArrowKeysEnabled,
                "Keyboard preference could not be retried after the other save completed.");
            Capture(window, directory, "gimbal-save-recovered.png", window.Size);
        }
        finally { window.Close(); OutputController.Shutdown(); NotificationService.Shared = previous; }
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
            foreach (string words in new[] { instruction, "Release both Shift keys to review.", "Checking support…", "Request pending",
                "Observed · reboot required", "Supported · only while armed", "Unavailable · check support" })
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
        }
        finally { NOMADMainScreen.SetTerminationController(null); NotificationService.Shared = previous; }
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
        var viewer = new MapViewer(map, ground, () => shown);
        for (int step = 15; step >= 0; step -= 3)
        {
            shown = new MapPose(pose.East, pose.North - step, pose.Up, 0, 0, pose.CameraPitch, pose.HorizontalFov);
            viewer.RefreshView();
        }
        var trailLayer = (System.Windows.Media.Media3D.ModelVisual3D)typeof(MapViewer).GetField("_trailLayer", Hidden)
            .GetValue(viewer);
        Check(trailLayer.Content is System.Windows.Media.Media3D.GeometryModel3D,
            "The flight path must draw a trail line.");
        Capture(viewer, directory, "map-orbit.png", new Size(1000, 700));
        viewer = new MapViewer(map, ground, () => pose);
        ((System.Windows.Controls.ComboBox)typeof(MapViewer).GetField("_mode", Hidden).GetValue(viewer)).SelectedIndex = 1;
        viewer.RefreshView();
        Capture(viewer, directory, "map-camera-view.png", new Size(1000, 700));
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
        Needs(4.5, "Secondary text", NOMADTheme.TEXT_SECONDARY, all);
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

        internal void Heartbeat(byte system, bool armed, double age = 0,
            MAVLink.MAV_AUTOPILOT autopilot = MAVLink.MAV_AUTOPILOT.ARDUPILOTMEGA)
        {
            var packet = _encoder.GenerateMAVLinkPacket20(MAVLink.MAVLINK_MSG_ID.HEARTBEAT, new MAVLink.mavlink_heartbeat_t
                { autopilot = (byte)autopilot, base_mode = (byte)(armed ? MAVLink.MAV_MODE_FLAG.SAFETY_ARMED : 0) }, false, system, 1);
            var mav = Port.MAVlist[system, 1];
            // Mission Planner lists an aircraft after its first heartbeat.
            if (!Port.MAVlist.Contains(system, 1, false)) { Port.MAVlist[system, 1] = mav; }
            mav.addPacket(new MAVLink.MAVLinkMessage(packet, DateTime.UtcNow.AddSeconds(-age)));
        }

        internal void Close() => Port.BaseStream.Close();

        public void Dispose() { OutputController.CurrentConnection = _current; _client.Dispose(); _stream.Stop(); }
    }

    // The table of all states. The first source is autopilot 1 of system 1 on one stream. The second one is autopilot 1 on a
    // different stream, or autopilot 2 on the same stream. FA and FD: it is fresh, and armed or disarmed. OA and OD: it is silent.
    // A number is the age in seconds; without it, a fresh one is 1 s old and a silent one is 10 s old. "<5": it was armed 5 s ago.
    // "-" is no source. The times are given, so nothing waits. Equal ages cannot show that the newest one decides.
    // "End" is "no signal" or "disconnected". "Idle" is no state: "Unknown" on an open link, else "None".
    private static void ArmTable()
    {
        const string old = "System 1 was armed 10 s ago", older = "System 1 was armed 20 s ago", link = " on another link";
        const string on = "Armed", off = "Disarmed", armed = "ARMED: system 1";
        // "Own": system 1 is selected. "Other": system 2 is selected, and it is silent.
        var table = new (string First, string Second, int Autopilot, string Own, string Other)[]
        {
            ("-", "-", 1, "Idle", ""),
            ("FA", "-", 1, on, armed),
            ("FD", "-", 1, off, ""),
            ("OA", "-", 1, old + ", End", old + ", End"),
            ("OD", "-", 1, "Idle", ""),
            // Two aircraft with one id, or one aircraft on two links. One that is armed is sufficient.
            ("FA", "FA", 1, on, armed),
            ("FA", "FD", 1, on, armed),
            ("FA3", "FD", 1, on, armed),
            ("FA", "FD3", 1, on, armed),
            ("FA", "OA", 1, on, armed),
            ("FA", "OD", 1, on, armed),
            ("FD", "FD", 1, off, ""),
            ("FD", "OD", 1, off, ""),
            // The silent one was armed. It can be a different aircraft, so DISARMED does not stand alone.
            ("FD", "OA", 1, off + " + " + old + link, old + link),
            ("FD", "OA20", 1, off + " + " + older + link, older + link),
            ("FD<15", "OA", 1, off + " + " + old + link, old + link),
            // The same aircraft disarmed later on its second link.
            ("FD<5", "OA", 1, off, ""),
            ("OD<15", "OA20", 1, "Idle", ""),
            // Nothing is fresh.
            ("OA", "OA20", 1, old + ", End", old + ", End"),
            ("OA", "OD20", 1, old + ", End", old + ", End"),
            ("OA20", "-", 1, older + ", End", older + ", End"),
            ("OA20", "OD", 1, older + ", End", older + ", End"),
            ("OD", "OD20", 1, "Idle", ""),
            // A second autopilot on the same aircraft, for example a companion computer, says nothing about the first one.
            ("FA", "FD", 2, on, armed),
            ("FD", "FA", 2, on, armed),
            ("FD", "FD", 2, off, ""),
            ("OA", "FD", 2, old + ", End", old + ", End"),
            ("OA", "FD<5", 2, old + ", End", old + ", End"),
            ("OA20", "OD", 2, older + ", End", older + ", End"),
            ("OD", "FD", 2, off, ""),
        };
        var wall = new DateTime(2026, 1, 1, 12, 0, 0, DateTimeKind.Utc);
        TimeSpan Clock(double second) => TimeSpan.FromHours(1) + TimeSpan.FromSeconds(second);
        object a = new object(), b = new object();
        var none = new object[0]; var one = new[] { a }; var both = new[] { a, b };
        // At "at", NOMAD reads a heartbeat of that time.
        void Hear(ArmMemory memory, object stream, int system, bool isArmed, double at, int autopilot = 1, bool simulated = false, object of = null) =>
            memory.Hear(new ArmHeartbeat { Link = of ?? stream, Stream = stream, System = system, Component = autopilot, Armed = isArmed,
                Received = wall.AddSeconds(at), Simulated = simulated }, wall.AddSeconds(at), Clock(at));
        void View(ArmMemory memory, int selected, object[] open, double at, string words, string reason)
        {
            memory.Clean(open, Clock(at));
            var view = memory.View(selected, open.Length > 0, open, Clock(at));
            string shown = (view.Words ?? view.State.ToString()) + (view.OtherWords == "" ? "" : " + " + view.OtherWords);
            words = words.Replace("End", open.Length > 0 ? "no signal" : "disconnected").Replace("Idle", open.Length > 0 ? "Unknown" : "None");
            Check(shown == words, $"{reason}, selected={selected}, open={open.Length}: '{shown}' in place of '{words}'");
        }
        foreach (var row in table)
        {
            foreach (bool turned in new[] { false, true })
            {
                var memory = new ArmMemory();
                void Source(string text, object stream, int autopilot)
                {
                    if (text == "-") { return; }
                    var parts = text.Split('<');
                    if (parts.Length > 1) { Hear(memory, stream, 1, true, -int.Parse(parts[1]), autopilot); }
                    int age = parts[0].Length > 2 ? int.Parse(parts[0].Substring(2)) : text[0] == 'F' ? 1 : 10;
                    Hear(memory, stream, 1, text[1] == 'A', -age, autopilot);
                }
                if (!turned) { Source(row.First, a, 1); }
                Source(row.Second, row.Autopilot == 1 ? b : a, row.Autopilot);
                if (turned) { Source(row.First, a, 1); }
                string reason = $"{row.First} and {row.Second} of autopilot {row.Autopilot}, turned={turned}";
                foreach (var open in new[] { both, none })
                {
                    View(memory, 1, open, 0, row.Own, reason);
                    View(memory, 2, open, 0, "Idle" + (row.Other == "" ? "" : " + " + row.Other), reason);
                }
            }
        }

        var life = new ArmMemory(); Hear(life, a, 1, true, 0);
        View(life, 1, none, 125, "System 1 was armed 2 min ago, disconnected", "two minutes after the link closed");
        View(life, 1, none, 30 * 60 - 1, "System 1 was armed 29 min ago, disconnected", "just before the limit");
        View(life, 1, none, 30 * 60 + 1, "None", "after the limit");
        life = new ArmMemory(); Hear(life, a, 1, true, 0); Hear(life, b, 1, true, 200); Hear(life, b, 1, false, 201);
        View(life, 1, new[] { b }, 202, "Disarmed", "the same aircraft came back armed on a new link, and then disarmed");

        // Mission Planner uses its link object again. The heartbeats of the old connection are there until it clears them.
        object again = new object();
        life = new ArmMemory(); Hear(life, a, 1, true, 0); Hear(life, again, 1, true, 0, of: a);
        View(life, 1, new[] { again }, 8, "System 1 was armed 8 s ago, no signal", "a new connection before its first heartbeat");
        View(life, 2, new[] { again }, 8, "Unknown + System 1 was armed 8 s ago, disconnected", "the old connection is not the new one");
        Hear(life, again, 1, false, 9, of: a);
        View(life, 1, new[] { again }, 10, "Disarmed + System 1 was armed 10 s ago on another link", "a different aircraft on a new connection");

        // A router gives two aircraft of one id on one stream.
        life = new ArmMemory();
        for (int second = 0; second <= 6; second++) { Hear(life, a, 1, true, second); Hear(life, a, 1, false, second + .5); }
        View(life, 1, one, 6.9, "Armed", "two aircraft on one stream, and the last heartbeat is from the disarmed one");
        for (int second = 7; second <= 20; second++) { Hear(life, a, 1, false, second + .5); }
        View(life, 1, one, 21, "Disarmed + System 1 was armed 15 s ago, two aircraft use this id", "the armed one of the two went silent");
        life = new ArmMemory(); Hear(life, a, 1, true, 0); Hear(life, a, 1, false, 1); Hear(life, a, 1, true, 2); Hear(life, a, 1, false, 3);
        View(life, 1, one, 3, "Disarmed", "a pilot armed two times in some seconds");

        life = new ArmMemory(); Hear(life, b, 2, true, -10); Hear(life, a, 1, false, 0); Hear(life, b, 3, true, 0);
        View(life, 1, both, 0, "Disarmed + ARMED: system 3 · System 2 was armed 10 s ago, no signal", "one other is armed and one is silent");
        Hear(life, b, 2, true, 1); View(life, 1, both, 1, "Disarmed + ARMED: systems 2, 3", "the silent one came back");

        life = new ArmMemory(); Hear(life, a, 1, true, 0); Hear(life, a, 1, false, -1);
        View(life, 1, one, 0, "Armed", "a slower thread gave the heartbeat before the last one");
        // The clock of the computer goes one hour forward, and then two hours back. The heartbeats have its time.
        life = new ArmMemory(); Hear(life, a, 1, true, 0);
        foreach (var (hour, second, state) in new[] { (1, 1, true), (-1, 2, true), (-1, 3, false) })
        {
            var time = wall.AddHours(hour).AddSeconds(second);
            life.Hear(new ArmHeartbeat { Link = a, Stream = a, System = 1, Component = 1, Armed = state, Received = time }, time, Clock(second));
            View(life, 1, one, second, state ? "Armed" : "Disarmed", "the clock of the computer changed by hours: " + hour);
        }

        life = new ArmMemory(); Hear(life, a, 1, true, 0, simulated: true);
        View(life, 1, one, 12, "System 1 was armed 12 s ago, no signal", "a simulation is silent on an open link");
        View(life, 1, none, 12, "None", "the simulation ended");
        View(life, 1, one, 13, "Unknown", "a new connection after a simulation that ended");
        life = new ArmMemory(); Hear(life, b, 1, true, -10); Hear(life, a, 1, true, 0); life.Forget(a); Hear(life, a, 1, true, 0);
        View(life, 1, none, 0, "System 1 was armed 10 s ago, disconnected", "NOMAD closed the connection of its own simulation");
    }

    // A slow computer can add seconds to a time. ArmTable checks the exact times.
    private static string WithoutSeconds(string text) => System.Text.RegularExpressions.Regex.Replace(text, @"\d+ s ago", "N s ago");

    // The same through the header and the links of Mission Planner.
    private static void ArmAcrossLinks()
    {
        var comports = global::MissionPlanner.MainV2.Comports;
        var header = new PageHeader();
        string Header() { header.Show("Dashboard"); return WithoutSeconds(string.Join(" | ", new[] { header.Arm, header.Others }
            .Where(badge => badge.Visibility == System.Windows.Visibility.Visible).Select(badge => badge.Words.Text))); }
        using (var link = new SyntheticLink(1))
        {
            link.Heartbeat(1, true, 10); link.Close();
            string shown = Header();
            Check(shown == "System 1 was armed N s ago, disconnected", "The link closed while the aircraft was armed, and the header says: " + shown);
        }
        using (var second = new SyntheticLink(1))
        using (var first = new SyntheticLink(1))
        {
            comports.Add(second.Port);
            try
            {
                second.Heartbeat(1, true, 10); first.Heartbeat(1, false);
                Check(Header() == "DISARMED | System 1 was armed N s ago on another link",
                    "An aircraft that can be a different one was armed, and the header says: " + Header());
                ArmReader.Memory.Clear(); second.Heartbeat(1, true, 10); Header(); first.Heartbeat(1, true, 5); Header(); first.Heartbeat(1, false);
                Check(Header() == "DISARMED", "The aircraft disarmed on its second link, but the header says: " + Header());
                // Two aircraft have the factory id. The order of their heartbeats must not change the state.
                ArmReader.Memory.Clear(); second.Heartbeat(1, true, 1); first.Heartbeat(1, false); string one = Header();
                ArmReader.Memory.Clear(); first.Heartbeat(1, false, 1); second.Heartbeat(1, true); string other = Header();
                Check(one == "ARMED" && other == "ARMED", "One of two aircraft with the same id is armed, but the header says: " + one + ", " + other);
                // Mission Planner forgets a second link that closes.
                ArmReader.Memory.Clear(); second.Port.MAVlist.Clear();
                second.Heartbeat(7, true); Header(); second.Close(); comports.Remove(second.Port); first.Heartbeat(1, false);
                Check(Header() == "DISARMED | ARMED: system 7", "An armed aircraft disappears with its link: " + Header());
                Check((string)header.Others.ToolTip == "ARMED: system 7", "The tooltip does not have the words of the other aircraft.");
            }
            finally { comports.Remove(second.Port); }
        }
        // The operator connects to a different aircraft with the same id. Mission Planner uses its link object again.
        using (var next = new SyntheticLink(1))
        using (var link = new SyntheticLink(1))
        {
            link.Heartbeat(1, true, 10); Header(); link.Close();
            link.Port.BaseStream = next.Port.BaseStream; string before = Header();
            link.Port.MAVlist.Clear(); link.Heartbeat(1, false); string after = Header();
            link.Port.BaseStream = null;
            Check(before == "System 1 was armed N s ago, no signal" && after == "DISARMED | System 1 was armed N s ago on another link",
                "After a new connection, the header says: " + before + ", and then: " + after);
        }
        // The parameters tell a simulation from a real aircraft. Without them, it counts as real.
        foreach (bool parameters in new[] { true, false })
        {
            using var link = new SyntheticLink(1);
            link.Heartbeat(1, true, 10);
            if (parameters) { link.Port.MAV.param.Add(new MAVLink.MAVLinkParam("SIM_SPEEDUP", 1, MAVLink.MAV_PARAM_TYPE.REAL32)); }
            Check(Header() == "System 1 was armed N s ago, no signal", "A silent aircraft on an open link: " + Header());
            link.Close();
            string expected = parameters ? "No aircraft" : "System 1 was armed N s ago, disconnected";
            Check(Header() == expected, "With the parameters of a simulation = " + parameters + ", the header says: " + Header());
        }
        using (var playback = new SyntheticLink(1))
        {
            playback.Heartbeat(1, true); playback.Port.logreadmode = true;
            Check(Header() == "No aircraft", "A log playback looks like an aircraft: " + Header());
        }
        // The operator loads a log while the aircraft is connected. Mission Planner continues to read the link.
        using (var loaded = new SyntheticLink(1))
        {
            loaded.Port.logplaybackfile = new BinaryReader(new MemoryStream()); loaded.Heartbeat(1, true);
            Check(Header() == "ARMED", "A loaded log hides an armed aircraft: " + Header());
            ArmReader.Memory.Clear(); loaded.Close();
            Check(Header() == "No aircraft", "A loaded log without a connection looks like an aircraft: " + Header());
        }
        // The state from before must not stay when the read fails.
        using (var failing = new SyntheticLink(1))
        {
            failing.Heartbeat(1, true); Header(); bool thrown = false;
            OutputController.CurrentConnection = () => throw new InvalidOperationException("example");
            try { header.Show("Dashboard"); } catch (InvalidOperationException) { thrown = true; }
            Check(thrown && header.Arm.Words.Text == "Arm state not known", "After a failed read, the header says: " + header.Arm.Words.Text);
        }
    }

    // The simulator that NOMAD started. Its link has no parameters, so only the owner knows that it was a simulation.
    private static void OwnSimulation()
    {
        using var link = new SyntheticLink(1);
        var links = new List<MAVLinkInterface> { link.Port }; var current = link.Port;
        OutputController.CurrentConnection = () => current;
        var owner = new NativeSimulationConnection(() => current, () => links, value => current = value,
            action => { action(); return System.Threading.Tasks.Task.CompletedTask; });
        object owned = Activator.CreateInstance(typeof(NativeSimulationConnection).GetNestedType("Owned", Hidden), true);
        void Set(string name, object value) => owned.GetType().GetField(name, Hidden).SetValue(owned, value);
        var stream = (global::MissionPlanner.Comms.TcpSerial)link.Port.BaseStream;
        Set("Link", link.Port); Set("Stream", stream); Set("Client", stream.client); Set("Registered", true);
        typeof(NativeSimulationConnection).GetField("_owned", Hidden).SetValue(owner, owned);
        link.Heartbeat(1, true); Check(ArmReader.Read().State == ArmState.Armed, "The simulated aircraft is not armed.");
        owner.CloseOwned();
        var view = ArmReader.Read();
        Check(current != link.Port && view.State == ArmState.None && view.OtherWords == "", "A simulation that NOMAD closed is still an aircraft: " +
            view.State + ", " + view.OtherWords);
    }

    // Mission Planner disposes the NOMAD screen when the operator goes to a different page. The plugin continues to listen.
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
            var plugin = new NOMADPlugin();
            link.Heartbeat(1, false); Screen().Dispose();
            link.Heartbeat(1, true); plugin.Loop();
            // A new connection that fails has cleared the list of aircraft first.
            link.Port.MAVlist.Clear(); link.Close(); plugin.Loop();
            // The heartbeat is still fresh, so the new screen shows ARMED for some seconds.
            using var again = Screen();
            var header = (PageHeader)typeof(NOMADMainScreen).GetField("_pageHeader", Hidden).GetValue(again);
            Check(header.Arm.Words.Text == "ARMED" || WithoutSeconds(header.Arm.Words.Text) == "System 1 was armed N s ago, disconnected",
                "The aircraft armed and lost its link while the screen was closed, and the header says: " + header.Arm.Words.Text);
            again.Deactivate();
        }
        finally { NotificationService.Shared = previous; }
    }

    // The header on each page. An old arm state must never look like the present one.
    private static void HeaderArmState()
    {
        using var link = new SyntheticLink(1);
        var header = new PageHeader();
        void Expect(string words, string reason)
        {
            header.Show("Dashboard", "Quadcopter");
            Check(WithoutSeconds(header.Arm.Words.Text) == words, $"The header says '{header.Arm.Words.Text}' in place of '{words}': {reason}");
        }
        var live = OutputController.CurrentConnection;
        OutputController.CurrentConnection = () => null;
        Expect("No aircraft", "there is no connection");
        OutputController.CurrentConnection = live;
        // Mission Planner has "disarmed" here before the aircraft says anything.
        Expect("Arm state not known", "no heartbeat arrived");
        link.Heartbeat(1, false); Expect("DISARMED", "a new heartbeat says so");
        Check(header.Arm.Background == System.Windows.Media.Brushes.Transparent, "DISARMED is a filled badge.");
        link.Heartbeat(1, true); Expect("ARMED", "a new heartbeat says so");
        Check(header.Arm.Background == WpfTheme.Text, "ARMED is not a filled badge.");
        link.Port.MAV.cs.armed = true;
        ArmReader.Memory.Clear();
        link.Heartbeat(1, true, 4); Expect("System 1 was armed N s ago, no signal", "the last heartbeat is 4 s old");
        Check(header.Arm.Background == System.Windows.Media.Brushes.Transparent, "An old ARMED is still a filled badge.");
        link.Heartbeat(1, false, 4); Expect("Arm state not known", "the last heartbeat is 4 s old");
        ArmReader.Memory.Clear();
        link.Heartbeat(1, true, 0, MAVLink.MAV_AUTOPILOT.INVALID); Expect("Arm state not known", "a ground station is not an aircraft");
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
            host.Controls.Add(screen); host.Show();
            var bar = (Control)typeof(NOMADMainScreen).GetField("_pageHeaderHost", Hidden).GetValue(screen);
            string Header() => string.Join(" | ", Texts(((System.Windows.Forms.Integration.ElementHost)bar).Child));
            // A busy computer can need seconds to make the screen, and a heartbeat is new for 3.5 s.
            link.Heartbeat(1, true); link.Heartbeat(2, false); screen.Activate(); Application.DoEvents();
            Check(!Header().Contains("Survey Copter"), "The NOMAD profile looks like the live aircraft: " + Header());
            var parts = (PageHeader)typeof(NOMADMainScreen).GetField("_pageHeader", Hidden).GetValue(screen);
            Check(parts.Subject.Text == "System 2" && parts.Arm.Words.Text == "DISARMED", "The header does not name the selected system: " + Header());
            Check(Header().Contains("ARMED: system 1"), "The header does not show a different armed aircraft: " + Header());
            ArmReader.Memory.Clear(); link.Heartbeat(2, false); link.Heartbeat(1, true, 10); screen.Activate();
            Check(WithoutSeconds(Header()).Contains("System 1 was armed N s ago, no signal"), "An armed aircraft that goes silent disappears: " + Header());
            link.Heartbeat(1, false); link.Heartbeat(2, false); screen.Activate();
            Check(!Header().Contains("System 1"), "A disarmed aircraft that is not selected takes attention: " + Header());
            screen.Deactivate(); link.Heartbeat(2, true); screen.Activate();
            Check(Header().Contains("| ARMED"), "The old arm state stays after a return to the screen: " + Header());
            link.Heartbeat(2, false);
            var clock = System.Diagnostics.Stopwatch.StartNew();
            while (Header().Contains("| ARMED") && clock.ElapsedMilliseconds < 1000) { Application.DoEvents(); Thread.Sleep(10); }
            Check(Header().Contains("DISARMED"), "The arm state is more than 1 s old: " + Header());
            Check(!bar.TabStop, "Tab stops at the header, which has no control.");
            screen.Deactivate();
        }
        finally { NotificationService.Shared = previous; }
    }

    private static IEnumerable<string> Texts(System.Windows.DependencyObject part)
    {
        if (part is System.Windows.UIElement element && element.Visibility != System.Windows.Visibility.Visible) { yield break; }
        if (part is System.Windows.Controls.TextBlock text && text.Text != "") { yield return text.Text; }
        for (int index = 0; index < System.Windows.Media.VisualTreeHelper.GetChildrenCount(part); index++)
        { foreach (string below in Texts(System.Windows.Media.VisualTreeHelper.GetChild(part, index))) { yield return below; } }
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
