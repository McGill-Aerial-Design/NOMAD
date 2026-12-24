// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;
using MissionPlanner;
using MissionPlanner.Utilities;
using Newtonsoft.Json.Linq;
using NOMAD.MissionPlanner;
using ButtonBase = System.Windows.Controls.Primitives.ButtonBase;
using DependencyObject = System.Windows.DependencyObject;
using WpfButton = System.Windows.Controls.Button;
using WpfText = System.Windows.Controls.TextBox;

// The pages and their states. State goes into the objects that the views read: the Mission Planner connection, the
// profile, the router statistics, the notification service and the video pipeline. No text is written to a view.
internal static class UiStates
{
    private const BindingFlags Hidden = BindingFlags.Instance | BindingFlags.Static | BindingFlags.Public |
        BindingFlags.NonPublic;
    private const string Long = "Long-range survey quadplane with a dual stabilised payload bay, field kit B";

    internal static readonly Dictionary<string, string> Excluded = new Dictionary<string, string>
    {
        ["NOMADForm"] = "Base window without content. Its uses (editors, settings, map) are rendered.",
        ["NOMADViewBase"] = "Abstract page background. Every page that derives from it is rendered.",
        ["NOMADMenuItem"] = "One item in Mission Planner's own menu strip. It needs the host main window.",
    };

    internal static readonly object[] Unavailable =
    {
        Missing("video", "fullscreen", "It opens a top-level window on the operator's screen. It holds the same toolbar, " +
            "status line and video as this page."),
        Missing("video", "tracking, detection and depth overlays", "They need samples from the media worker process."),
        Missing("simulation", "running with video", "The page starts the real media worker for a run with a video URL."),
        Missing("fence", "staged in Plan", "It needs Mission Planner's FlightPlanner and a modal confirmation."),
        Missing("gimbal", "warning and error", "The window has no such state: it shows the mode, targets and axes only."),
        Missing("input-editor", "ready and listening", "They need a connected physical controller."),
        Missing("settings", "validation error", "Save shows it in a modal message box, not in the window."),
        Missing("vision-models", "error", "Errors show in a modal message box, not in the window."),
        Missing("all", "open lists, tooltips and message boxes", "They are separate windows on the operator's screen."),
        Missing("all", "hover, pressed and keyboard focus", "They need real input in an active window. The theme page shows them " +
            "for each kind of control."),
    };
    private static object Missing(string page, string state, string reason) => new { page, state, reason };

    internal static void RenderAll(string repository)
    {
        try
        {
            Theme(); Dashboard(); Fence(); ControlMappingPage(); Video(); Links(); Simulation(repository);
            Settings(); Editors(); Gimbal(); Actuators(); Termination(); Team(); Toasts(); Map();
        }
        finally { PayloadController.Shutdown(); OutputController.Shutdown(); }
    }

    // ---- Shared state ----

    private static NOMADConfig Config(bool longNames = false)
    {
        string Name(string text) => longNames ? (text + ": " + Long).Substring(0, 78) : text;
        var config = new NOMADConfig
        {
            AircraftName = longNames ? Long : "Survey Copter 2", FlightControllerModel = Name("Cube Orange+"),
            ReceiverType = Name("ELRS 900 MHz"), AircraftFirmware = "ArduCopter 4.6", Airframe = Name("X8 octocopter"),
            RouterClientEnabled = true, RouterPreferredLink = "radio",
        };
        config.RouterLinks.Add(new LinkConfig { Id = "radio", Name = Name("Telemetry radio"), Transport = "COM",
            Device = "COM7", BaudRate = 57600, Priority = 30 });
        config.RouterLinks.Add(new LinkConfig { Id = "lte", Name = Name("LTE modem"), Transport = "TCP", Port = 5760,
            RemoteHost = (longNames ? "ground-station-relay-with-a-long-name" : "relay") + ".example.invalid", Priority = 20 });
        config.RouterLinks.Add(new LinkConfig { Id = "wifi", Name = Name("Wi-Fi bridge"), Port = 14750, Priority = 10 });
        config.VideoInputs.Add(new VideoInputProfile { Name = Name("Gimbal camera"), TrackingCalibrated = true,
            HorizontalFovDeg = 80, Url = "rtsp://camera.invalid/live" +
            (longNames ? "/channel-1/high-quality-main-stream-with-a-long-path" : "") });
        config.VideoInputs.Add(new VideoInputProfile { Name = Name("Nose FPV camera"), Url = "udp://127.0.0.1:5600" });
        config.SelectedVideoInputName = config.VideoInputs[0].Name;
        config.ActuatorDefinitions = new JArray(
            Payload("release", Name("Cargo release"), "ServoToggle", 9, true),
            Payload("light", Name("Search light"), "ServoPosition", 10, false),
            Payload("winch", Name("Winch"), "ServoBidirectional", 11, false),
            Payload("camera", Name("Camera power"), "RelayToggle", 1, false),
            Payload("shutter", Name("Shutter"), "RelayPulse", 2, false));
        void Input(int button, string name, string source, string action, string other = "") =>
            config.Inputs.Add(JObject.FromObject(new InputBinding { Id = "input" + button, Name = Name(name),
                Enabled = true, Device = "Example USB controller", Source = source, Axis = "X", Button = button,
                OtherButton = button + 1, Action = action, OtherAction = other }));
        Input(1, "Gimbal pitch", "Axis", "gimbal:pitch");
        Input(3, "Winch up / down", "ButtonPair", "winch:positive", "winch:negative");
        Input(5, "Release", "Button", "release:activate");
        return config;
    }

    private static JObject Payload(string id, string name, string behavior, int channel, bool hazardous) =>
        JObject.FromObject(new PayloadDefinition
        {
            Id = id, Name = name, Behavior = behavior, Channel = channel, Hazardous = hazardous,
            RequireNeutral = hazardous, Confirmations = hazardous ? 3 : 0,
            Safe = behavior == "ServoBidirectional" ? 1500 : 1000,
        });

    // The native connection that the views read. Its stream is an in-memory object: nothing leaves the process.
    private static MAVState Aircraft(NOMADConfig config, bool connected)
    {
        // A new controller for each state: no target survives from the state before.
        PayloadController.Shutdown(); OutputController.Shutdown(); ArmReader.Memory.Clear();
        var port = new MAVLinkInterface();
        if (connected)
        {
            Set(port, "_baseStream", new MemoryLink());
            port.sysidcurrent = 1; port.compidcurrent = 1;
        }
        MainV2.comPort = port;
        _beating = connected ? port.MAV : null; Beat();
        OutputController.Initialize(config);
        GimbalController.ApplyProfile(config);
        PayloadController.ApplyProfile(config);
        RenderPluginUi.Check(!connected || (port.MAV.cs.connected && OutputController.CaptureTarget(config) != null),
            "The synthetic aircraft connection is not live.");
        return port.MAV;
    }

    // The aircraft that sends heartbeats. The page header shows an arm state only from a new one, so they continue while the
    // images are taken.
    private static volatile MAVState _beating;
    private static readonly System.Threading.Timer Beats = new System.Threading.Timer(state => Beat(), null, 500, 500);

    private static void Beat(double age = 0)
    {
        var mav = _beating;
        if (mav == null) { return; }
        var heartbeat = new MAVLink.mavlink_heartbeat_t { autopilot = (byte)MAVLink.MAV_AUTOPILOT.ARDUPILOTMEGA,
            type = (byte)mav.aptype, base_mode = (byte)(mav.cs.armed ? MAVLink.MAV_MODE_FLAG.SAFETY_ARMED : 0),
            custom_mode = (uint)ControlMapping.Buttons.Select(button => button.For(MappedAircraft.QuadPlane))
                .FirstOrDefault(mode => mode.Name == mav.cs.mode).Number };
        byte[] packet = new MAVLink.MavlinkParse().GenerateMAVLinkPacket20(MAVLink.MAVLINK_MSG_ID.HEARTBEAT, heartbeat, false, 1, 1);
        mav.addPacket(new MAVLink.MAVLinkMessage(packet, DateTime.UtcNow.AddSeconds(-age)));
        var link = MainV2.comPort;
        if (link?.BaseStream != null)
        { ArmReader.Memory.Hear(link.BaseStream, 1, 1, mav.cs.armed, false, "", ArmReader.Time - TimeSpan.FromSeconds(age)); }
        mav.lastvalidpacket = DateTime.UtcNow.AddSeconds(-age);
    }

    private static MAVState Telemetry(NOMADConfig config, string mode, bool armed, int gps, int satellites, double volts,
        double usedMah)
    {
        var mav = Aircraft(config, true);
        mav.cs.mode = mode; mav.cs.armed = armed; Beat();
        mav.cs.gpsstatus = gps; mav.cs.satcount = satellites;
        mav.cs.battery_voltage = volts; mav.cs.battery_usedmah = usedMah;
        foreach (var (name, value) in new[] { ("BATT_MONITOR", 4.0), ("BATT_LOW_VOLT", 21.6), ("BATT_CRT_VOLT", 20.4),
            ("BATT_CAPACITY", 16000), ("BATT_LOW_MAH", 3200), ("BATT_CRT_MAH", 1600), ("AFS_ENABLE", 1),
            ("AFS_TERM_ACTION", 44), ("AFS_TERM_RATE", 2) })
        { mav.param.Add(new MAVLink.MAVLinkParam(name, value, MAVLink.MAV_PARAM_TYPE.REAL32)); }
        // The cards show a value as live only while its message is new. These messages stay new while the images are taken.
        var messages = new AircraftMessages((MainV2.comPort, 1, 1), Stopwatch.GetTimestamp);
        foreach (uint message in new[] { (uint)MAVLink.MAVLINK_MSG_ID.HEARTBEAT, (uint)MAVLink.MAVLINK_MSG_ID.GPS_RAW_INT,
            AircraftMessages.BatteryKey(1) })
        { ((IDictionary)Get(messages, "_ticks"))[message] = Stopwatch.GetTimestamp() + 3600 * Stopwatch.Frequency; }
        if (NotificationService.Shared != null) { Set(NotificationService.Shared, "_messages", messages); }
        return mav;
    }

    // A router that is configured but not started, so it opens no port. Its own grading sets the health.
    private static MAVLinkConnectionManager Router(NOMADConfig config, string active,
        params (double Age, double Loss, double Rate)[] links)
    {
        var settings = new MAVLinkConnectionManager.ConnectionConfig { Links = config.RouterLinks,
            RouterLocalPort = config.RouterLocalPort, PreferredLink = config.RouterPreferredLink };
        var manager = new MAVLinkConnectionManager(settings);
        if (links.Length == 0) { return manager; }
        var router = new GroundLinkRouter(MAVLinkConnectionManager.BuildRouterConfig(settings));
        var physical = ((IEnumerable)Get(router, "_links")).Cast<object>().ToList();
        for (int index = 0; index < links.Length; index++)
        {
            var (age, loss, rate) = links[index];
            var stats = physical[index] is object link ? (LinkSourceStats)Get(link, "Stats") : null;
            stats.IsOpen = stats.IsConnected = stats.IsHeard = age < 10;
            stats.LatencyMs = 20 + loss * 9; stats.PacketLossPercent = loss; stats.DataRateBps = rate;
            stats.FramesReceived = 48210; stats.FramesForwarded = 47980; stats.FramesDuplicate = 230;
            stats.HeartbeatCount = 912;
            stats.LastPacketTime = stats.LastHeartbeatTime = DateTime.UtcNow.AddSeconds(-age);
            if (index == 0) { stats.Rssi = 188; stats.RemRssi = 176; }
            Call(router, "ClassifyHealth", stats, age, age);
        }
        Set(router, "_running", true);
        Set(router, "<ActiveLink>k__BackingField", active);
        Set(manager, "_router", router);
        return manager;
    }

    private static MAVLinkConnectionManager HealthyRouter(NOMADConfig config) =>
        Router(config, "radio", (.4, .3, 4200), (.6, 1.5, 9800), (1.8, 7, 3100));
    private static MAVLinkConnectionManager WarningRouter(NOMADConfig config) =>
        Router(config, "lte", (4.6, 62, 60), (2.8, 27, 900), (60, 0, 0));
    private static MAVLinkConnectionManager ErrorRouter(NOMADConfig config) =>
        Router(config, "radio", (7, 88, 2), (60, 0, 0), (60, 0, 0));

    private static void Notify(NotificationSeverity severity, NotificationCategory category, string title, string message) =>
        NotificationService.Shared.AddNotification(severity, category, title, message);

    // The controller state that native discovery leaves for one live aircraft. No request is sent.
    private static TerminationController Terminator(NOMADConfig config, MAVState mav, bool armed, uint observed = 0)
    {
        var controller = new TerminationController(new NOMADConfig());
        Set(controller, "_config", config);
        Set(controller, "_target", OutputController.CaptureTarget(config));
        Set(controller, "_mav", mav);
        // Two minutes ahead: the heartbeat stays fresh while the images are taken.
        Set(controller, "_heartbeat", Stopwatch.GetTimestamp() + 120 * Stopwatch.Frequency);
        Set(controller, "_selectable", true); Set(controller, "_installed", true);
        Set(controller, "_armed", armed);
        var settings = (Dictionary<string, float>)Get(controller, "_settings");
        foreach (var item in new[] { ("AFS_ENABLE", 1f), ("AFS_TERM_ACTION", 44f), ("AFS_TERM_RATE", 2f), ("AFS_RC", 1f), ("AFS_GEOFENCE", 1f),
            ("AFS_RC_FAIL_TIME", 4f), ("WP_SPD_DN", 3f), ("Q_WP_SPD_DN", 3f), ("AHRS_OPTIONS", 2f) }) { settings[item.Item1] = item.Item2; }
        Set(controller, "_mode", (uint?)44); Set(controller, "_observedMode", (uint?)observed);
        return controller;
    }

    // The aircraft was armed when it went silent.
    private static void WasArmed(int system, double seconds) => ArmReader.Memory.Hear(MainV2.comPort, system, 1, true, false, "",
        ArmReader.Time - TimeSpan.FromSeconds(seconds));

    // ---- Theme ----

    // Each kind of control in each state, from the shared styles and helpers. WPF keeps hover, press and focus in read-only
    // properties: the sheet sets them through their keys, so no input and no active window is necessary.
    private static void Theme()
    {
        RenderPluginUi.Dialog("theme", "controls", () =>
        {
            var page = new System.Windows.Controls.StackPanel { Margin = new System.Windows.Thickness(24), Background = WpfTheme.Background };
            var header = new PageHeader { Margin = new System.Windows.Thickness(0, 0, 0, 12) };
            header.Title.Text = "Theme"; header.Subject.Text = "System 2"; header.Arm.Show(ArmState.Disarmed);
            header.Others.Show(ArmState.Armed, "ARMED: system 1");
            var body = page.Children; body.Add(header);
            var marks = new System.Windows.Controls.WrapPanel { Margin = new System.Windows.Thickness(0, 0, 0, 12) };
            foreach (StateLevel level in Enum.GetValues(typeof(StateLevel)))
            {
                marks.Children.Add(new StateMark(16) { Level = level, Margin = new System.Windows.Thickness(0, 2, 8, 0) });
                marks.Children.Add(new System.Windows.Controls.TextBlock { Text = level.ToString(), Margin = new System.Windows.Thickness(0, 0, 24, 0) });
            }
            body.Add(marks);
            var badges = new System.Windows.Controls.WrapPanel { Margin = new System.Windows.Thickness(0, 0, 0, 12) };
            foreach (var state in new[] { ArmState.None, ArmState.Unknown, ArmState.Disarmed, ArmState.Armed })
            { var badge = new ArmBadge { Margin = new System.Windows.Thickness(0, 0, 24, 0) }; badge.Show(state); badges.Children.Add(badge); }
            var old = new ArmBadge(); old.Show(ArmState.Unknown, "System 1 was armed 12 s ago, disconnected"); badges.Children.Add(old);
            var conflict = new ArmBadge(); conflict.Show(ArmState.Conflict, "Two aircraft use id 1. Give each aircraft its own id."); badges.Children.Add(conflict);
            body.Add(badges);
            body.Add(States(state => new WpfButton { Content = state }));
            body.Add(States(state => new WpfButton { Content = "Selected", Background = WpfTheme.Accent }));
            body.Add(States(state => new WpfText { Text = state, Width = 100 }));
            body.Add(States(state => new System.Windows.Controls.ComboBox { ItemsSource = new[] { state }, SelectedIndex = 0, Width = 100 }));
            body.Add(States(state => new System.Windows.Controls.CheckBox { Content = state, IsChecked = state != "Normal", Width = 100 }));
            body.Add(States(state => new System.Windows.Controls.Slider { Value = 4, Width = 100, Margin = new System.Windows.Thickness(0, 0, 8, 0) }, "Example"));
            var tabs = new System.Windows.Controls.TabControl();
            foreach (string name in new[] { "Selected", "Normal", "Hover", "Focus", "Disabled" })
            { tabs.Items.Add(InState(new System.Windows.Controls.TabItem { Header = name, Content = new System.Windows.Controls.TextBlock { Text = "Content of the tab" } }, name)); }
            body.Add(tabs);
            var list = new System.Windows.Controls.ListBox { SelectedIndex = 1, Width = 220, HorizontalAlignment = System.Windows.HorizontalAlignment.Left };
            System.Windows.Automation.AutomationProperties.SetName(list, "List");
            foreach (string name in new[] { "Normal", "Selected", "Hover", "Focus", "Disabled" })
            { list.Items.Add(InState(new System.Windows.Controls.ListBoxItem { Content = name }, name)); }
            body.Add(list);
            // The items of an open combo box. Its list is in a window of its own, which the sheet cannot draw.
            var open = new System.Windows.Controls.StackPanel { Background = WpfTheme.Card, Width = 220, Margin = new System.Windows.Thickness(0, 8, 0, 8),
                HorizontalAlignment = System.Windows.HorizontalAlignment.Left };
            foreach (string name in new[] { "Normal", "Selected", "Hover", "Focus", "Disabled" })
            { open.Children.Add(InState(new System.Windows.Controls.ComboBoxItem { Content = name, IsSelected = name == "Selected" }, name)); }
            body.Add(open);
            body.Add(new System.Windows.Controls.ProgressBar { Maximum = 1, Value = .4 });
            body.Add(new System.Windows.Controls.Expander { Header = "Expander", IsExpanded = true, Content = "Content" });
            var panel = new Panel { Size = new Size(760, 900) };
            panel.Controls.Add(WpfUi.Host(page));
            return panel;
        });
        RenderPluginUi.Popup("theme-tooltip", "open", new System.Windows.Controls.ToolTip { Style = (System.Windows.Style)WpfTheme.Resources()[typeof(System.Windows.Controls.ToolTip)],
            Content = "A tooltip wraps a long text. It has the same type and edge as the other parts." });
    }

    private static System.Windows.Controls.WrapPanel States(Func<string, System.Windows.Controls.Control> create, string name = null)
    {
        var line = new System.Windows.Controls.WrapPanel();
        foreach (string state in new[] { "Normal", "Hover", "Pressed", "Focus", "Disabled" })
        {
            var item = create(state);
            if (state == "Pressed" && !(item is WpfButton)) { continue; }
            InState(item, state);
            System.Windows.Automation.AutomationProperties.SetName(item, name ?? state);
            line.Children.Add(item);
        }
        return line;
    }

    private static T InState<T>(T item, string state) where T : System.Windows.Controls.Control
    {
        void Force(string key) => item.SetValue((System.Windows.DependencyPropertyKey)
            Member(item, key, type => type.GetField(key, Hidden)).GetValue(null), true);
        // The mouse and the arrow keys both highlight an item of a combo box.
        bool choice = item is System.Windows.Controls.ComboBoxItem;
        if (choice && (state == "Hover" || state == "Focus")) { Force("IsHighlightedPropertyKey"); }
        else if (state == "Hover") { Force("IsMouseOverPropertyKey"); }
        if (state == "Pressed") { Force("IsPressedPropertyKey"); }
        if (state == "Focus") { Force(item is System.Windows.Controls.ComboBox ? "IsKeyboardFocusWithinPropertyKey" : "IsKeyboardFocusedPropertyKey"); }
        if (state == "Disabled") { item.IsEnabled = false; }
        return item;
    }

    // ---- Main screen ----

    private static NOMADMainScreen Screen(NOMADConfig config, MAVLinkConnectionManager links, string view, string field,
        Control content)
    {
        var screen = new NOMADMainScreen(config, links);
        Set(screen, field, content);
        Call(screen, "ShowView", view);
        return screen;
    }

    private static void Dashboard()
    {
        void Shot(string state, NOMADConfig config, Func<MAVLinkConnectionManager> links, FakePipeline.Mode video,
            Func<TerminationController> prepare)
        {
            RenderPluginUi.Page("dashboard", state, () =>
            {
                NotificationService.Shared = new NotificationService();
                NOMADMainScreen.SetTerminationController(prepare());
                var manager = links();
                return Screen(config, manager, "Dashboard", "_dashboardView", new NOMADDashboardView(config, manager,
                    CancellationToken.None, () => new FakePipeline(video)));
            }, control => { RenderPluginUi.Pump(200); ((NOMADDashboardView)Get(control, "_dashboardView")).UpdateData(); });
            NOMADMainScreen.SetTerminationController(null);
        }
        NOMADMainScreen.SetVideoInputSelection((owner, name) => true);
        NOMADMainScreen.SetVideoInputUpdate((owner, name, change) => Task.FromResult(true));
        var plain = new NOMADConfig();
        var saved = Config();
        var wide = Config(true);
        Shot("first-run", plain, () => null, FakePipeline.Mode.Fails, () => { Aircraft(plain, false); return null; });
        Shot("disconnected", saved, () => Router(saved, ""), FakePipeline.Mode.Fails,
            () => { Aircraft(saved, false); return new TerminationController(saved); });
        Shot("healthy", saved, () => HealthyRouter(saved), FakePipeline.Mode.Streams, () =>
        {
            Notify(NotificationSeverity.Info, NotificationCategory.System, "Mission uploaded", "24 waypoints verified.");
            Notify(NotificationSeverity.Info, NotificationCategory.Link, "Link restored", "LTE modem is available again.");
            return Terminator(saved, Telemetry(saved, "Loiter", false, 6, 21, 25.1, 900), false);
        });
        Shot("warning", saved, () => WarningRouter(saved), FakePipeline.Mode.Freezes, () =>
        {
            Notify(NotificationSeverity.Warning, NotificationCategory.Battery, "Battery 1 low",
                "21.4V <= low voltage 21.6V. Plan the return.");
            Notify(NotificationSeverity.Warning, NotificationCategory.Link, "Failover",
                "Telemetry radio is poor. LTE modem is active.");
            Notify(NotificationSeverity.Warning, NotificationCategory.GPS, "GPS degraded", "2D fix with 6 satellites.");
            return Terminator(saved, Telemetry(saved, "Auto", true, 2, 6, 21.4, 13100), true);
        });
        Shot("error", saved, () => ErrorRouter(saved), FakePipeline.Mode.Fails, () =>
        {
            Notify(NotificationSeverity.Critical, NotificationCategory.Battery, "Battery 1 critical",
                "20.1V <= critical voltage 20.4V. Land now.");
            Notify(NotificationSeverity.Critical, NotificationCategory.EKF, "EKF variance",
                "Position estimate is not reliable.");
            Notify(NotificationSeverity.Critical, NotificationCategory.Link, "All links lost", "No heartbeat for 7 s.");
            return Terminator(saved, Telemetry(saved, "RTL", true, 0, 0, 20.1, 15200), true, 44);
        });
        Shot("long", wide, () => WarningRouter(wide), FakePipeline.Mode.Streams, () =>
        {
            for (int index = 1; index <= 12; index++)
            {
                Notify((NotificationSeverity)(index % 3), NotificationCategory.OpticalFlow, "Notification " + index + ": " +
                    Long, "The message explains the cause, the effect on the flight and the next step. " + Long + ".");
            }
            return Terminator(wide, Telemetry(wide, "AVOID_ADSB", true, 6, 21, 24.4, 4000), true);
        });
        // Mission Planner closed the link of an armed aircraft. A second aircraft on that link was armed too.
        RenderPluginUi.Page("dashboard", "link-closed", () =>
        {
            NotificationService.Shared = new NotificationService();
            Telemetry(saved, "RTL", true, 6, 20, 24, 3000); _beating = null; ArmReader.Memory.Clear();
            WasArmed(1, 12); WasArmed(2, 240);
            MainV2.comPort.MAVlist.Clear(); Set(MainV2.comPort, "_baseStream", null);
            var manager = ErrorRouter(saved);
            // The warning of the router for the same event.
            var notices = new LinkNotices();
            for (int tick = 0; tick < 2; tick++) { notices.Update("radio", new[] { "radio" }); }
            for (int tick = 0; tick <= LinkNotices.StartTicks; tick++) { notices.Update("radio", new string[0]); }
            RenderPluginUi.Check(NotificationService.Shared.Notifications.Any(item => item.Title == "Aircraft not heard on radio"),
                "The router did not warn about the lost link.");
            return Screen(saved, manager, "Dashboard", "_dashboardView", new NOMADDashboardView(saved, manager,
                CancellationToken.None, () => new FakePipeline(FakePipeline.Mode.Fails)));
        }, control => { Call(control, "ShowPageHeader"); ((NOMADDashboardView)Get(control, "_dashboardView")).UpdateData(); });
        // The smallest pop-out window, with each text of the termination card. A different aircraft is armed.
        foreach (var (state, armed, observed, words) in new (string, bool, uint, string)[] { ("ready", true, 0, null), ("two-aircraft", true, 0, null), ("disarmed", false, 0, null),
            ("observed", true, 44, null), ("release-keys", true, 0, "Release both Shift keys to review."), ("checking", true, 0, "Checking support…"),
            ("review", true, 0, "Review open · heartbeat 60 s old"), ("unavailable", true, 0, "Unavailable · check support") })
        {
            RenderPluginUi.Dialog("dashboard-small", state, () =>
            {
                NotificationService.Shared = new NotificationService();
                var mav = Telemetry(saved, "QLOITER", armed, 6, 20, 24, 3000);
                NOMADMainScreen.SetTerminationController(Terminator(saved, mav, armed, observed));
                ArmReader.Memory.Hear(MainV2.comPort.BaseStream, 2, 1, true, false, "", ArmReader.Time);
                if (state == "two-aircraft")
                { foreach (bool other in new[] { true, false, true }) { ArmReader.Memory.Hear(MainV2.comPort.BaseStream, 1, 1, other, false, "", ArmReader.Time); } }
                var manager = HealthyRouter(saved);
                return Screen(saved, manager, "Dashboard", "_dashboardView", new NOMADDashboardView(saved, manager,
                    CancellationToken.None, () => new FakePipeline(FakePipeline.Mode.Streams)));
            }, control =>
            {
                Call(control, "ShowPageHeader"); ((NOMADDashboardView)Get(control, "_dashboardView")).UpdateData();
                var widget = Get(Get(control, "_dashboardView"), "_terminationWidget");
                // The sampler of the keys would replace the text.
                ((System.Windows.Forms.Timer)Get(widget, "_timer")).Stop();
                if (words != null) { ((System.Windows.Controls.TextBlock)Get(widget, "_status")).Text = words; }
            }, new Size(900, 600));
            NOMADMainScreen.SetTerminationController(null);
        }
    }

    private static void Fence()
    {
        const string Field = "45.50170, -73.56730\n45.50260, -73.56510\n45.50120, -73.56390\n45.50030, -73.56620";
        void Shot(string state, NOMADConfig config, string coordinates, Action<NativeFenceSetupView> prepare)
        {
            RenderPluginUi.Page("fence", state, () =>
            {
                Aircraft(config, state != "first-run" && state != "disconnected");
                var view = new NativeFenceSetupView(CancellationToken.None, new FenceSetupInput { Coordinates = coordinates },
                    config);
                prepare?.Invoke(view);
                return Screen(config, null, "Boundaries", "_boundaryView", view);
            });
        }
        var saved = Config();
        Shot("first-run", new NOMADConfig(), "", null);
        Shot("disconnected", saved, Field, view => Call(view, "ReadSettings", saved));
        Shot("healthy", saved, Field, view => AddFenceParameters(view, 1, ""));
        Shot("error", saved, "45.50170, -73.56730\nnorth gate, -73.56510",
            view => { AddFenceParameters(view, 9999, ""); Call(view, "Stage"); });
        Shot("long", Config(true), string.Join("\n", Enumerable.Range(0, 60).Select(row => $"45.{50170 + row}, north {Long}")),
            view => { AddFenceParameters(view, 1, ". " + Long); Call(view, "Stage"); });
    }

    // The metadata shape of ArduPilot's fence and AFS parameters. An unlisted value makes its editor read only.
    private static void AddFenceParameters(NativeFenceSetupView view, float action, string suffix)
    {
        void Add(string name, string title, float value, string units, double maximum, string[] options = null,
            string[] bits = null)
        {
            List<KeyValuePair<int, string>> Choices(string[] names) => (names ?? new string[0])
                .Select((choice, index) => new KeyValuePair<int, string>(index, choice)).ToList();
            Call(view, "AddParameter", new FenceParameter { Name = name, DisplayName = title + suffix, Description = title,
                Value = value, Units = units, Minimum = 0, Maximum = maximum, HasRange = maximum > 0,
                Options = Choices(options), Bits = Choices(bits) });
        }
        Add("FENCE_ACTION", "Fence Action", action, "", 0,
            new[] { "Report only", "RTL or Land", "Always Land", "SmartRTL", "Brake" });
        Add("FENCE_ALT_MAX", "Fence Maximum Altitude", 120, "m", 1000);
        Add("FENCE_MARGIN", "Fence Margin", 5, "m", 10);
        Add("FENCE_RADIUS", "Circular Fence Radius", 300, "m", 10000);
        Add("FENCE_TYPE", "Fence Type", 7, "", 0, null,
            new[] { "Max altitude", "Circle centered on Home", "Inclusion/exclusion polygons" });
        Add("AFS_TERM_ACTION", "Terminate action", 44, "", 0);
        Add("AFS_TERM_RATE", "Terminate rate", 2, "Hz", 50);
    }

    // The value of each mode button, from docs/control-mapping.md.
    private static readonly int[] ModePulses = { 1158, 1293, 1428, 1563, 1698, 1833 };

    // The parameters that Mission Planner loaded give the comparison. The preflight test reads the channel values.
    private static void ControlMappingPage()
    {
        void Shot(string state, NOMADConfig config, Dictionary<string, double> changes, Action<NOMADControlsView, MAVState> act = null,
            string mode = "QLOITER")
        {
            NOMADControlsView view = null;
            MAVState mav = null;
            RenderPluginUi.Page("controls", state, () =>
            {
                mav = Aircraft(config, changes != null);
                if (changes != null) { LoadMapping(mav, changes); mav.cs.mode = mode; NameSwitchFunction(); }
                view = new NOMADControlsView(config, CancellationToken.None);
                var session = Get(view, "_session");
                if (session != null)
                {
                    // A disarmed heartbeat that stays fresh while the images are taken.
                    typeof(DisarmedAircraftSession).GetField("_heartbeat", Hidden)
                        .SetValue(session, Stopwatch.GetTimestamp() + 120 * Stopwatch.Frequency);
                    typeof(DisarmedAircraftSession).GetField("_armed", Hidden).SetValue(session, false);
                    view.UpdateData();
                }
                return Screen(config, null, "Controls", "_controlsView", view);
            }, control => { act?.Invoke(view, mav); act = null; });
        }
        // The sticks and the switches. Channel 8 has the mode buttons.
        void Move(NOMADControlsView view, int channels, params int[] pulses)
        {
            foreach (int pulse in pulses)
            {
                foreach (int channel in Enumerable.Range(1, channels).Where(channel => channel != ControlMapping.ModeChannel)) { Pulse(channel, pulse); }
                Call(view, "ObserveTest");
            }
        }
        void Pulse(int channel, int pulse) => typeof(CurrentState).GetProperty("ch" + channel + "in").SetValue(MainV2.comPort.MAV.cs, pulse);
        // The aircraft changes to the mode of the button and reports it, as the header then shows.
        void Press(NOMADControlsView view, params int[] buttons)
        {
            foreach (int button in buttons)
            {
                Pulse(ControlMapping.ModeChannel, ModePulses[button - 1]); Call(view, "ObserveTest");
                MainV2.comPort.MAV.cs.mode = ControlMapping.Buttons[button - 1].For(MappedAircraft.QuadPlane).Name;
                Thread.Sleep(20); Beat(); Call(view, "ObserveTest");
            }
        }
        // The ground station device answers, and its controls are at rest.
        void Joystick(NOMADControlsView view, bool passed)
        {
            foreach (var item in ((GroundInputTest)Get(view, "_ground")).Items)
            {
                // A button has no center: its position is 0 when it is off.
                item.Problem = false; item.Low = item.High = passed; item.State = "Off"; item.Position = item.Name == "Release" ? 0 : 0.5;
            }
            Call(view, "ObserveTest");
        }
        // The test starts with the transmitter at rest and the button of QLOITER on.
        void Start(NOMADControlsView view, int channels)
        {
            foreach (int channel in Enumerable.Range(1, channels)) { Pulse(channel, channel <= 4 ? 1500 : 1000); }
            Pulse(3, 1000); Pulse(ControlMapping.ModeChannel, ModePulses[1]);
            view.StartTest();
        }
        // Each control goes through its full travel.
        void Pass(NOMADControlsView view)
        {
            Start(view, 16); Move(view, 16, 1000, 2000, 1500); Press(view, 1, 2, 3, 4, 5, 6, 2); Joystick(view, true);
        }
        // A test in the middle: the sticks and two mode buttons are done, and channels 9 to 12 have no signal.
        void Middle(NOMADControlsView view)
        {
            Start(view, 8); Move(view, 4, 1000, 2000, 1500); Press(view, 1, 2); Pulse(1, 1800); Call(view, "ObserveTest");
        }
        // The state that a correction leaves in the page. The in-memory aircraft cannot answer a parameter write.
        void Result(NOMADControlsView view, StateLevel level, string text, Dictionary<string, float> before, params ParameterChange[] changes)
        {
            var originals = (Dictionary<string, float>)Get(view, "Originals"); originals.Clear();
            foreach (var item in before) { originals[item.Key] = item.Value; }
            Set(view, "_corrected", ((ControlMappingSession)Get(view, "_session")).Connection);
            Set(view, "_restart", level == StateLevel.Normal); Set(view, "_started", (double?)Stopwatch.GetTimestamp() / Stopwatch.Frequency - 600);
            Set(view, "_problem", level == StateLevel.Normal ? null : text); Set(view, "_changes", changes.ToList());
            Call(view, "ShowResult", level, text);
            view.UpdateData();
        }
        ParameterChange Change(string name, float before, float after) => new ParameterChange { Name = name, Before = before, After = after };
        // The aircraft goes silent: its last heartbeat is old.
        void Silence(NOMADControlsView view)
        {
            Beat(10); _beating = null;
            long then = Stopwatch.GetTimestamp() - 10 * Stopwatch.Frequency;
            typeof(DisarmedAircraftSession).GetField("_heartbeat", Hidden).SetValue(Get(view, "_session"), then); Set(view, "_sessionStart", then);
        }
        // The profile fits the aircraft of these states.
        NOMADConfig QuadPlane() { var config = Config(); config.AircraftName = "Survey QuadPlane 2"; return config; }
        var saved = QuadPlane();
        var standard = new Dictionary<string, double>();
        var different = new Dictionary<string, double> { ["FLTMODE1"] = 17, ["Q_RTL_MODE"] = 0, ["RC5_OPTION"] = 0,
            ["RC7_OPTION"] = 153, ["RC10_OPTION"] = 28 };
        Shot("disconnected", saved, null);
        Shot("reading", saved, standard, (view, mav) => { mav.param.TotalReported = 900; view.UpdateData(); });
        Shot("reading-start", saved, standard, (view, mav) => { mav.param.TotalReported = 0; view.UpdateData(); });
        foreach (var (state, type) in new[] { ("no-standard", MAVLink.MAV_TYPE.GROUND_ROVER), ("type-unknown", MAVLink.MAV_TYPE.GENERIC) })
        {
            Shot(state, saved, standard, (view, mav) =>
            {
                mav.param.Clear(); LoadParameters(mav, new Dictionary<string, double> { ["FENCE_TYPE"] = 7 });
                mav.aptype = type; Beat(); view.UpdateData();
            });
        }
        Shot("healthy", saved, standard);
        Shot("different", saved, different);
        // The keyboard focus is on the main button.
        Shot("different-focus", saved, different, (view, mav) => InState((WpfButton)Get(view, "_fix"), "Focus"));
        Shot("choice", saved, new Dictionary<string, double> { ["RC10_OPTION"] = 28 }, (view, mav) => RenderPluginUi.Check(
            ((System.Windows.Controls.Grid)Get(view, "_rows")).Children.OfType<System.Windows.Controls.TextBlock>()
                .Any(cell => cell.Text.StartsWith("Relay1")), "The page shows the number of a function, and not its name."));
        Shot("armed", saved, different, (view, mav) =>
        {
            mav.cs.armed = true; Beat();
            typeof(DisarmedAircraftSession).GetField("_armed", Hidden).SetValue(Get(view, "_session"), true);
            view.UpdateData();
        });
        var fixes = new[] { Change("FLTMODE1", 17, 11), Change("Q_RTL_MODE", 0, 1), Change("RC5_OPTION", 0, 153), Change("RC7_OPTION", 153, 0) };
        // The aircraft during a correction: it has the new value of the first settings.
        Dictionary<string, double> Fixed(int count) => different.ToDictionary(item => item.Key, item =>
            fixes.Take(count).Where(change => change.Name == item.Key).Select(change => (double)change.After).DefaultIfEmpty(item.Value).First());
        Shot("writing", saved, Fixed(1), (view, mav) =>
        {
            Set(view, "_busy", true); Set(view, "_writing", fixes.ToList()); Set(view, "_sent", fixes.Take(2).ToList());
            Call(view, "ShowDifferences"); Call(view, "ShowState");
        });
        Shot("fixed", saved, new Dictionary<string, double> { ["RC7_OPTION"] = 0 }, (view, mav) => Result(view, StateLevel.Normal,
            "4 settings are fixed and verified.", fixes.ToDictionary(change => change.Name, change => change.Before), fixes));
        // The aircraft sends no clock, so NOMAD cannot see its restart.
        Shot("fixed-no-clock", saved, new Dictionary<string, double> { ["RC7_OPTION"] = 0 }, (view, mav) =>
        {
            Result(view, StateLevel.Normal, "4 settings are fixed and verified.", fixes.ToDictionary(change => change.Name, change => change.Before), fixes);
            Set(view, "_started", null); view.UpdateData();
        });
        Shot("fixed-manual", saved, Fixed(4), (view, mav) => Result(view, StateLevel.Normal, "4 settings are fixed and verified.",
            fixes.ToDictionary(change => change.Name, change => change.Before), fixes));
        Shot("fix-stopped", saved, Fixed(1), (view, mav) =>
        {
            Set(view, "_unconfirmed", "Q_RTL_MODE");
            Result(view, StateLevel.Critical, "RTL landing: NOMAD could not confirm the new value.",
                fixes.Take(2).ToDictionary(change => change.Name, change => change.Before), fixes);
        });
        Shot("undo-stopped", saved, Fixed(2), (view, mav) =>
        {
            Set(view, "_unconfirmed", "RC7_OPTION"); Set(view, "_undid", true);
            Result(view, StateLevel.Critical, "Channel 7: NOMAD could not confirm the new value.",
                fixes.ToDictionary(change => change.Name, change => change.Before),
                fixes.Reverse().Select(change => Change(change.Name, change.After, change.Before)).ToArray());
        });
        typeof(NOMADControlsView).GetField("_unconfirmed", Hidden).SetValue(null, null);
        Shot("test-start", saved, standard, (view, mav) => { Start(view, 12); Joystick(view, false); });
        Shot("test", saved, standard, (view, mav) => Middle(view));
        // The aircraft gets a press, but it does not change its mode in the time limit.
        Shot("test-mode-refused", saved, standard, (view, mav) =>
        {
            Start(view, 12); Joystick(view, false); Pulse(ControlMapping.ModeChannel, ModePulses[2]); Call(view, "ObserveTest");
            RenderPluginUi.Pump((int)TransmitterTest.ModeLimit.TotalMilliseconds + 700); Call(view, "ObserveTest");
        });
        Shot("test-armed", saved, standard, (view, mav) => { Start(view, 12); Move(view, 12, 1000, 1500); Pulse(5, 2000); mav.cs.armed = true;
            Beat(); Call(view, "ObserveTest"); });
        Shot("test-complete", saved, standard, (view, mav) => Pass(view));
        Shot("test-passed", saved, standard, (view, mav) => { Pass(view); view.Answer(true); });
        // A switch of the ground station keeps its position after the test.
        NOMADConfig Switched(string action)
        {
            var config = QuadPlane();
            config.Inputs.Add(JObject.FromObject(new InputBinding { Id = "light", Name = "Camera switch", Enabled = true,
                Device = "Example USB controller", Source = "AxisSwitch2", Axis = "Y", Action = action }));
            return config;
        }
        Shot("test-passed-switch", Switched("camera:activate"), standard, (view, mav) => { Pass(view); view.Answer(true); });
        // The profile has no payload with this name.
        Shot("test-no-function", Switched("lamp:activate"), standard, (view, mav) => { Pass(view); view.Answer(true); });
        Shot("test-wrong", saved, standard, (view, mav) => { Pass(view); Pulse(9, 2000); Call(view, "ObserveTest"); view.Answer(false); });
        Shot("test-stopped", saved, standard, (view, mav) => { Middle(view); view.StopTest(""); });
        Shot("test-link-lost", saved, standard, (view, mav) => { Middle(view); Silence(view); Call(view, "ObserveTest"); });
        Shot("test-ground", saved, null, (view, mav) => view.StartTest());
        Shot("long", Config(true), new Dictionary<string, double> { ["FLTMODE1"] = 17 }, (view, mav) =>
            { Start(view, 8); Move(view, 4, 1000, 2000, 1500); }, "Unknown");
        // The question before a write, from the same method as on the page.
        foreach (var (action, changes) in new[] { ("Fix", fixes), ("Undo", fixes.Select(change => Change(change.Name, change.After, change.Before)).ToArray()) })
        {
            RenderPluginUi.Dialog("controls-question", action.ToLowerInvariant(), () =>
            {
                LoadMapping(Aircraft(saved, true), different);
                using (var view = new NOMADControlsView(saved, CancellationToken.None))
                {
                    return (System.Windows.Forms.Form)view.GetType().GetMethod("Question", Hidden).Invoke(view, new object[] { changes.ToList(), action });
                }
            });
        }
    }

    // Mission Planner gets the name of a switch function from its parameter files. A download at its start clears them.
    // The render has one name in memory, so an image does not depend on the files of this computer.
    private static void NameSwitchFunction()
    {
        var names = (IDictionary)typeof(ParameterMetaDataRepositoryAPMpdef).GetField("_parameterMetaDataXML", Hidden).GetValue(null);
        names["ArduPlane"] = System.Xml.Linq.XDocument.Parse("<paramfile><vehicles><parameters name=\"ArduPlane\">" +
            "<param name=\"ArduPlane:RC10_OPTION\"><values><value code=\"28\">Relay1 On/Off</value></values></param>" +
            "</parameters></vehicles></paramfile>");
        // The first read puts the name in the cache of Mission Planner, which keeps it when the files are cleared.
        RenderPluginUi.Check(ParameterMetaDataRepository.GetParameterOptionsInt("RC10_OPTION", "ArduPlane").Count == 1,
            "The synthetic switch function has no name.");
    }

    private static void LoadMapping(MAVState mav, Dictionary<string, double> changes)
    {
        var values = new Dictionary<string, double> { ["Q_ENABLE"] = 1, ["FLTMODE_CH"] = ControlMapping.ModeChannel };
        for (int index = 0; index < ControlMapping.Sticks.Length; index++)
        { values[ControlMapping.Sticks[index].Parameter] = index + 1; values["RC" + (index + 1) + "_REVERSED"] = 0; }
        for (int index = 0; index < ControlMapping.Buttons.Length; index++)
        { values["FLTMODE" + (index + 1)] = ControlMapping.Buttons[index].For(MappedAircraft.QuadPlane).Number; }
        foreach (var item in ControlMapping.QuadPlane) { values[item.Parameter] = item.Value; }
        foreach (var item in ControlMapping.Switches) { values["RC" + item.Channel + "_OPTION"] = item.Option; }
        foreach (var item in changes) { values[item.Key] = item.Value; }
        LoadParameters(mav, values);
    }

    private static void LoadParameters(MAVState mav, Dictionary<string, double> values)
    {
        foreach (var item in values)
        { mav.param.Add(new MAVLink.MAVLinkParam(item.Key, item.Value, MAVLink.MAV_PARAM_TYPE.REAL32)); }
        mav.param.TotalReported = values.Count;
    }

    private static void Video()
    {
        void Shot(string page, string state, NOMADConfig config, bool connected, FakePipeline.Mode mode,
            Action<NOMADVideoView, EmbeddedVideoPlayer> act)
        {
            NOMADVideoView view = null;
            RenderPluginUi.Page(page, state, () =>
            {
                Aircraft(config, connected);
                view = new NOMADVideoView(config, CancellationToken.None, () => new FakePipeline(mode));
                WithoutTracker((VideoInputPlayer)Get(view, "_videoHost"));
                return Screen(config, null, "Video", "_videoView", view);
            }, control =>
            {
                act?.Invoke(view, ((VideoInputPlayer)Get(view, "_videoHost")).Player);
                act = null;
                RenderPluginUi.Pump(mode == FakePipeline.Mode.Streams ? 250 : 700);
            });
        }
        void Play(EmbeddedVideoPlayer player)
        {
            player.StartStream();
            RenderPluginUi.Pump(3000, () => Get(player, "_displayFrame") != null);
            RenderPluginUi.Check(Get(player, "_displayFrame") != null, "The synthetic video did not start.");
        }
        var saved = Config();
        var streams = FakePipeline.Mode.Streams;
        Shot("video", "first-run", new NOMADConfig(), false, streams, null);
        Shot("video", "disconnected", saved, false, streams, (view, player) => Click(view, "Safe"));
        Shot("video", "healthy", saved, true, streams, (view, player) =>
        {
            // What an acknowledged command leaves in the payload controller.
            var states = (IDictionary)Get(PayloadController.Current, "_states");
            foreach (var (id, pwm) in new[] { ("release", 1000), ("light", 1620), ("winch", 1500) })
            {
                Set(states[id], "TargetPwm", (int?)pwm); Set(states[id], "Known", true);
                ((Action<string>)Get(PayloadController.Current, "Changed"))(id);
            }
            Play(player);
        });
        Shot("video", "warning", saved, true, FakePipeline.Mode.Freezes, (view, player) =>
        {
            Play(player);
            Set(Get(player, "_session"), "_trackerError", MediaWire.NvidiaUnavailable);
        });
        Shot("video", "error", saved, false, FakePipeline.Mode.Fails,
            (view, player) => { player.StartStream(); Click(view, "Safe"); });
        Shot("video", "long", Config(true), false, streams, (view, player) => { Play(player); Click(view, "Safe"); });
        Shot("video-airframe", "marking", saved, true, streams,
            (view, player) => { Play(player); Click(view, "Mark airframe", player.VideoControls.OptionsRow.Child); });
        Shot("video-geo", "open", saved, true, streams,
            (view, player) => { Play(player); Click(view, "Geo snapshots", player.VideoControls.OptionsRow.Child); });

        Aircraft(saved, true);
        using (var player = new VideoInputPlayer(saved, true, CancellationToken.None, () => new FakePipeline(streams),
            (owner, name) => true, (owner, name, change) => Task.FromResult(true)))
        {
            WithoutTracker(player);
            var controls = player.Player.VideoControls;
            RenderPluginUi.Pump(3000, () => controls.ModelSelector.SelectedItem != null);
            RenderPluginUi.Check(controls.ModelSelector.SelectedItem != null, "The model selector stayed empty.");
            RenderPluginUi.Popup("video-options", "open", (System.Windows.FrameworkElement)controls.OptionsRow.Child);
            Call(player.Player, "FlyFollowTip");
            RenderPluginUi.Popup("video-preflight", "blocked", controls.PreflightCard);
            EmbeddedVideoPlayer.ShowPreflight(controls, FollowPreflight.Check(new FollowPreflightInput
            {
                Tracking = true, Calibrated = true, DepthOn = true, DepthScanSeconds = .08, Connected = true,
                ArduCopter = true, Armed = true, Mode = FollowPreflight.CopterGuided, ProximityType = 2, AvoidEnable = 7,
                GuidedTimeout = .5,
            }));
            RenderPluginUi.Popup("video-preflight", "ready", controls.PreflightCard);
        }
    }

    // The default tracker factory starts the media worker process with the first frame.
    private static void WithoutTracker(VideoInputPlayer player)
    { if (player.Player != null) { Set(Get(player.Player, "_session"), "_createTracker", null); } }

    private static void Links()
    {
        void Shot(string state, NOMADConfig config, MAVLinkConnectionManager manager, string failover)
        {
            RenderPluginUi.Page("links", state, () =>
            {
                var view = new NOMADLinksView(manager, config);
                if (manager?.IsRouterAvailable == true) { FillGraphs(manager, Get(view, "_linkPanel")); }
                return Screen(config, manager, "Links", "_linksView", view);
            }, control =>
            {
                if (failover == null) { return; }
                var router = Get(manager, "_router");
                Call(manager, "OnFailover", router, new FailoverEventArgs { FromLink = "radio", ToLink = "lte",
                    Reason = failover, Timestamp = DateTime.UtcNow });
                Call(manager, "OnLogMessage", router, "wifi open: " + failover);
                failover = null;
            });
            manager?.Dispose();
        }
        var saved = Config();
        var wide = Config(true);
        Shot("first-run", new NOMADConfig(), null, null);
        Shot("disconnected", saved, Router(saved, ""), null);
        Shot("healthy", saved, HealthyRouter(saved), null);
        Shot("warning", saved, WarningRouter(saved), "heartbeat late");
        Shot("error", saved, ErrorRouter(saved), "No heartbeat from any link");
        var manual = WarningRouter(wide);
        RenderPluginUi.Check(manual.SwitchToLink("lte"), "The manual link override was refused.");
        Shot("long", wide, manual, "The active link lost its heartbeat for longer than the limit. " + Long);
    }

    // The rate history that the panel's refresh timer collects in about a minute.
    private static void FillGraphs(MAVLinkConnectionManager manager, object panel)
    {
        var links = ((IEnumerable)Get(Get(manager, "_router"), "_links")).Cast<object>()
            .Select(link => (LinkSourceStats)Get(link, "Stats")).ToList();
        var rates = links.Select(link => link.DataRateBps).ToList();
        for (int sample = 80; sample >= 0; sample--)
        {
            for (int index = 0; index < links.Count; index++)
            { links[index].DataRateBps = rates[index] * (1 + (sample == 0 ? 0 : .3 * Math.Sin(sample * .4 + index))); }
            Call(panel, "RefreshAll");
        }
    }

    private static void Simulation(string repository)
    {
        void Shot(string state, SimulationPreferences preferences, SimulationSession session,
            Action<NOMADSimulationView> prepare = null)
        {
            // The page reads its settings one time, but this preparation runs for each size.
            bool read = false;
            RenderPluginUi.Page("simulation", state, () =>
            {
                preferences.Save();
                var config = Config();
                Aircraft(config, false);
                var view = new NOMADSimulationView(session, CancellationToken.None, false, () => config.SelectedVideoInput);
                return Screen(config, null, "Simulation", "_simulationView", view);
            }, control =>
            {
                var view = (NOMADSimulationView)Get(control, "_simulationView");
                if (!read)
                {
                    RenderPluginUi.Pump(5000, () => Get(view, "_wait") == null);
                    RenderPluginUi.Check(Get(view, "_wait") == null, "The simulation page did not read its settings.");
                    read = true;
                }
                prepare?.Invoke(view);
                view.UpdateData();
            });
        }
        SimulationSession Session(string phase, string message, bool active)
        {
            var session = new SimulationSession(new StoppedSimulation(), null);
            if (active)
            {
                var run = Activator.CreateInstance(typeof(SimulationSession).GetNestedType("Run", Hidden), true);
                Set(run, "Name", "copter");
                Set(session, "_run", run);
            }
            if (phase != null) { Set(session, "_phase", phase); Set(session, "_message", message); }
            return session;
        }
        string tools = Path.Combine(repository, "scripts", "simulation");
        SimulationPreferences Ready(string workspace = "/home/pilot/nomad-sim") => new SimulationPreferences
        {
            ToolsDirectory = tools, Distribution = "Ubuntu-24.04", Workspace = workspace,
            ScenarioPath = Path.Combine(tools, "scenarios", "copter.json"),
        };
        // An installed plugin has no source folder. The harness runs inside one, so the page finds it: clear it again.
        Shot("first-run", new SimulationPreferences(), Session(null, null, false),
            view => { ((WpfText)Get(view, "_tools")).Text = ""; ((System.Windows.Controls.ComboBox)Get(view, "_scenarios")).Items.Clear(); });
        Shot("disconnected", Ready(), null);
        Shot("healthy", Ready(), Session("Running", "Simulator started. Connect when you are ready.", true));
        Shot("warning", Ready(), Session(null, null, false), view => Set(view, "_wait", "Finding WSL and the simulator folder…"));
        Shot("error", Ready(), Session("Cleanup failed",
            "Linux reported incomplete simulator cleanup. Inspect session.json.", false));
        Shot("long", Ready("/home/pilot/" + Long.Replace(",", "").Replace(' ', '-') + "/simulator-workspace"),
            Session("Failed", "The launcher stopped before the readiness record. " + Long + ". " + string.Join(" ",
                Enumerable.Repeat("The Linux log contains the first error and the process exit code.", 4)), false));
    }

    // ---- Settings and editors ----

    private static void Settings()
    {
        foreach (string state in new[] { "first-run", "healthy", "long" })
        {
            foreach (string tab in new[] { "Aircraft", "Links", "Video", "Payloads", "Inputs", "Preferences" })
            {
                var config = state == "first-run" ? new NOMADConfig() : Config(state == "long");
                RenderPluginUi.Dialog("settings-" + tab.ToLowerInvariant(), state, () => SettingsTab(config, tab));
            }
        }
        var camera = Config();
        camera.VideoInputs[0].SourceType = "Camera"; camera.VideoInputs[0].CaptureDevicePath = @"\\?\example-capture-card";
        RenderPluginUi.Dialog("settings-video", "error", () =>
        {
            var form = SettingsTab(camera, "Video");
            Set(form, "_getVideoDevices",
                (Func<VideoCaptureDevice[]>)(() => throw new InvalidOperationException("Driver not ready.")));
            Call(form, "RefreshVideoDevices");
            return form;
        });
        using (var form = SettingsTab(Config(), "Aircraft"))
        {
            RenderPluginUi.Popup("settings-profile-menu", "open", RenderPluginUi.Hosts(form).SelectMany(host =>
                Logical(host.Child)).OfType<WpfButton>().Single(button => button.ContextMenu != null).ContextMenu);
        }
    }

    private static NOMADSettingsForm SettingsTab(NOMADConfig config, string tab)
    {
        Aircraft(config, false);
        var form = new NOMADSettingsForm(new NOMADProfiles(config));
        var tabs = (System.Windows.Controls.TabControl)Get(form, "_tabControl");
        tabs.SelectedItem = tabs.Items.Cast<System.Windows.Controls.TabItem>().Single(item => (string)item.Header == tab);
        return form;
    }

    private static void Editors()
    {
        var saved = Config();
        var wide = Config(true);
        Aircraft(saved, false);
        // The save button with an invalid field shows the editor's own error line.
        void Reject(Control editor, string save, object owner, string field, string value, string error = "_error")
        {
            ((WpfText)Get(owner, field)).Text = value;
            Click(editor, save);
            RenderPluginUi.Check(((System.Windows.Controls.TextBlock)Get(editor, error)).Text.Length > 0,
                editor.GetType().Name + " accepted the invalid fixture.");
        }
        void Payload(string state, NOMADConfig config, int index, Action<Control> act = null) => RenderPluginUi.Dialog(
            "payload-editor", state, () => new PayloadEditorForm(config.ActuatorDefinitions, index, "new"), act);
        Payload("first-run", new NOMADConfig(), -1);
        Payload("healthy", saved, 0);
        Payload("position", saved, 1);
        Payload("bidirectional", saved, 2);
        Payload("relay", saved, 4);
        Payload("error", saved, 0, editor => Reject(editor, "Use payload", editor, "_channel", "99"));
        Payload("long", wide, 0);

        void Link(string state, NOMADConfig config, int index, Action<Control> act = null) => RenderPluginUi.Dialog(
            "link-editor", state, () => new RouterLinkEditorForm(config, index, "new"), act);
        Link("first-run", new NOMADConfig(), -1);
        Link("healthy", saved, 0);
        Link("tcp", saved, 1);
        Link("error", saved, 2, editor => Reject(editor, "Use link", editor, "_port", "99999"));
        Link("long", wide, 1);

        void Input(string state, NOMADConfig config, int index, Action<Control> act = null) => RenderPluginUi.Dialog(
            "input-editor", state, () => new InputBindingEditorForm(config, index), act);
        Input("first-run", new NOMADConfig(), -1);
        Input("axis", saved, 0);
        Input("button-pair", saved, 1);
        Input("error", saved, 0, editor => Reject(editor, "Use control", editor, "_deadzone", "9", "_status"));
        Input("long", wide, 1);

        void Outputs(string state, List<ServoGimbalAxis> axes, Action<Control> act = null) =>
            RenderPluginUi.Dialog("gimbal-outputs", state, () => new ServoGimbalEditorForm(axes), act);
        Outputs("first-run", new List<ServoGimbalAxis>());
        Outputs("healthy", Axes());
        Outputs("error", Axes(), editor => Reject(editor, "Use gimbal",
            ((IEnumerable)Get(editor, "_rows")).Cast<object>().First(), "Channel", "ninety"));

        VisionModelProfile Model(string name, string path)
        {
            var profile = VisionModelProfile.Builtin();
            profile.Name = name; profile.Model = path;
            return profile;
        }
        var custom = Model("Site people and vehicles", @"C:\Models\site.onnx");
        var extended = Model(Long, @"C:\Models\" + Long + @"\weights-with-a-long-file-name.onnx");
        RenderPluginUi.Dialog("vision-model-editor", "builtin",
            () => new VisionModelEditorForm(VisionModelProfile.Builtin(), true));
        RenderPluginUi.Dialog("vision-model-editor", "healthy", () => new VisionModelEditorForm(custom));
        RenderPluginUi.Dialog("vision-model-editor", "long", () => new VisionModelEditorForm(extended));
        void Models(string state) => RenderPluginUi.Dialog("vision-models", state, () => new VisionModelsForm(), form =>
        {
            var list = (System.Windows.Controls.ListBox)Get(form, "_models");
            RenderPluginUi.Pump(5000, () => list.Items.Count > 0);
            RenderPluginUi.Check(list.Items.Count > 0, "The model list stayed empty.");
        });
        Models("first-run");
        new VisionModelCatalog().Save(custom);
        new VisionModelCatalog().Save(extended);
        Models("long");
    }

    private static List<ServoGimbalAxis> Axes() => new List<ServoGimbalAxis>
    { new ServoGimbalAxis { Axis = "Pitch", Channel = 7 }, new ServoGimbalAxis { Axis = "Yaw", Channel = 8, Reversed = true } };

    // ---- Windows and widgets ----

    private static void Gimbal()
    {
        void Shot(string state, NOMADConfig config, bool connected, float pitch = 0, float yaw = 0)
        {
            RenderPluginUi.Dialog("gimbal", state, () =>
            {
                Aircraft(config, connected);
                GimbalController.Record(GimbalController.BindingRevision, new GimbalDispatch(null, pitch, 0, yaw));
                return (Form)Activator.CreateInstance(typeof(GimbalJoystickWindow), Hidden, null, new object[] { config },
                    null);
            }, null, new Size(340, 520), new Size(300, 470));
        }
        var retracted = Config();
        retracted.GimbalMountMode = (int)MountMode.Retract;
        var servo = Config(true);
        servo.SelectedVideoInput.ServoGimbalAxes = Axes();
        Shot("disconnected", Config(), false);
        Shot("healthy", Config(), true, -35, 20);
        Shot("retracted", retracted, true);
        Shot("servo-long", servo, false);
    }

    private static void Actuators()
    {
        void Shot(string state, NOMADConfig config, bool connected, bool act)
        {
            RenderPluginUi.Dialog("actuators", state,
                () => { Aircraft(config, connected); return new ActuatorControlPanel(config); },
                control => { if (act) { Click(control, "Safe"); } }, new Size(300, 620));
        }
        var single = new NOMADConfig
        { ActuatorDefinitions = new JArray(Payload("release", "Cargo release", "ServoToggle", 9, true)) };
        Shot("single", single, true, false);
        Shot("healthy", Config(), true, false);
        Shot("error", Config(), false, true);
        Shot("long", Config(true), false, true);
    }

    private static void Termination()
    {
        var config = Config();
        void Shot(string state, Func<TerminationController> controller, bool release = false) =>
            RenderPluginUi.Dialog("termination", state, () =>
            {
                var widget = new TerminationWidget(controller(), CancellationToken.None, () => false);
                var panel = new Panel { Size = new Size(320, 84) };
                panel.Controls.Add(WpfUi.Host(widget));
                panel.Disposed += (sender, args) => widget.Dispose();
                if (release)
                {
                    // The gesture sampler would clear this step: the harness never has the focus.
                    ((System.Windows.Forms.Timer)Get(widget, "_timer")).Interval = int.MaxValue;
                    Set(widget, "_waitingForRelease", true);
                    widget.RefreshStatus();
                }
                return panel;
            });
        TerminationController Live(bool armed, uint observed = 0) =>
            Terminator(config, Telemetry(config, "Auto", true, 6, 20, 24, 3000), armed, observed);
        // For an aircraft that answered without termination, the card is hidden: there is nothing to draw.
        Shot("not-ready", () => { var controller = Live(true); Set(controller, "_mode", null); return controller; });
        Shot("setting-not-read", () => { var controller = Live(true); ((Dictionary<string, float>)Get(controller, "_settings")).Remove("AFS_RC"); return controller; });
        Shot("disarmed", () => Live(false));
        Shot("ready", () => Live(true));
        Shot("release-keys", () => Live(true), true);
        Shot("observed", () => Live(true, 44));
    }

    // The team repository is a folder that does not exist, so no window uses the network.
    private static void Team()
    {
        string missing = Path.Combine(Path.GetTempPath(), "nomad-ui-render-no-repository");
        void Aircraft(string state, NOMADConfig config, params TeamProfile[] team) => RenderPluginUi.Dialog("team-aircraft", state,
            () => new TeamAircraftForm(new NOMADProfiles(config), new TeamSettings(),
                new TeamRepository(missing, missing + "-copy", false, false, null), "RC5_OPTION,153\n", "system 1"), form =>
            {
                RenderPluginUi.Pump(20000, () => !(bool)Get(form, "_busy"));
                RenderPluginUi.Check(!(bool)Get(form, "_busy"), "The team window did not finish its read.");
                if (team.Length > 0) { ((TeamAircraftForm)form).ShowTeam(team.ToList()); }
            });
        TeamProfile Saved(NOMADConfig config, string reason)
        {
            var profile = TeamProfiles.Share(config);
            profile.SavedAt = "2027-02-14 16:05"; profile.SavedBy = "Example Member"; profile.Reason = reason; profile.Version = "example";
            return profile;
        }
        var mine = Config(); var theirs = Config();
        theirs.VideoInputs[0].LatencyMs = 250; theirs.RouterPreferredLink = "lte";
        Aircraft("error", mine);
        Aircraft("healthy", mine, Saved(theirs, "Lower video delay after the range test"));
        // A name with other characters cannot be saved to the team.
        var wide = Config(true); wide.AircraftName = "Long range survey QuadPlane with the spare wing (2027)";
        Aircraft("long", wide, Saved(wide, Long + ". " + Long));

        RenderPluginUi.Dialog("team-repositories", "first-run", () => new TeamRepositoriesForm(new TeamSettings()));
        RenderPluginUi.Dialog("team-repositories", "healthy", () => new TeamRepositoriesForm(new TeamSettings
        { FlightLogRepository = "https://example.invalid/team/flights" }));

        void Flights(string state, params FlightItem[] flights) => RenderPluginUi.Dialog("flights", state, () =>
        {
            foreach (var flight in flights)
            {
                flight.Folder = Path.Combine(FlightLog.Root, flight.Record.Start.ToString("yyyyMMdd-HHmmss") + "-" + flight.Record.Id);
                Directory.CreateDirectory(flight.Folder); FlightLog.Save(flight);
            }
            return new FlightsForm(new FlightLogs("https://example.invalid/team/flights"));
        }, form =>
        {
            var list = (System.Windows.Controls.DataGrid)Get(form, "_list");
            RenderPluginUi.Pump(5000, () => list.Items.Count >= flights.Length);
            RenderPluginUi.Check(list.Items.Count >= flights.Length, "The flight list stayed empty.");
        });
        FlightItem Flight(string id, int day, FlightState state, string name, string message = "") => new FlightItem
        {
            State = state, Message = message, Record = new FlightRecord { Id = id, AircraftName = name, ArmedSeconds = 754,
                Start = new DateTimeOffset(2027, 2, day, 15, 30, 0, TimeSpan.Zero), End = new DateTimeOffset(2027, 2, day, 15, 43, 0, TimeSpan.Zero) },
        };
        Flights("first-run");
        Flights("healthy", Flight("a1", 12, FlightState.Sent, "Survey Copter 2"), Flight("a2", 13, FlightState.Waiting, "Survey Copter 2"));
        Flights("long", Flight("a3", 14, FlightState.Waiting, Long, "The team repository cannot be reached. Check the internet connection."));
    }

    private static void Toasts()
    {
        void Shot(string state, NotificationSeverity severity, string title, string message) => RenderPluginUi.Dialog(
            "toast", state, () => (Form)Activator.CreateInstance(typeof(NotificationToast).GetNestedType("ToastForm", Hidden),
            new Notification { Severity = severity, Category = NotificationCategory.Battery, Title = title, Message = message }));
        Shot("warning", NotificationSeverity.Warning, "Battery 1 low", "21.4V <= low voltage 21.6V. Plan the return.");
        Shot("settings-blocked", NotificationSeverity.Warning, "Settings did not open", "Stop fly to here first. Then open Settings.");
        Shot("link-lost", NotificationSeverity.Warning, "Aircraft not heard on radio", "No other link has the aircraft.");
        Shot("critical", NotificationSeverity.Critical, "All links lost", "No heartbeat for 7 s.");
        Shot("long", NotificationSeverity.Critical, "Battery 1 critical on " + Long, "20.1V <= critical voltage 20.4V. " +
            "The message explains the cause, the effect on the flight and the next step for the operator. Land now.");
    }

    // The real scan path fills the map: level ground and two poles, flown north past them.
    private static void Map()
    {
        var map = new ObstacleMemory();
        var ground = new GroundGrid();
        void WaitForMap(Control control)
        {
            var viewer = (MapViewer)control;
            viewer.RefreshView();
            RenderPluginUi.Pump(5000, () => !viewer.IsBuilding);
            RenderPluginUi.Check(!viewer.IsBuilding, "The 3D map build did not finish.");
        }
        RenderPluginUi.Dialog("map", "first-run", () => new MapViewer(map, ground, () => null), WaitForMap);
        const int Columns = MediaWorkerDepth.Columns, Rows = MediaWorkerDepth.Rows;
        var lens = new VideoInputProfile { Name = "Map", TrackingCalibrated = true, HorizontalFovDeg = 80 };
        var image = new Size(640, 360);
        double focal = image.Width / (2 * Math.Tan(40 * Math.PI / 180));
        double start = Stopwatch.GetTimestamp() / (double)Stopwatch.Frequency - 6;
        var epoch = new object();
        GroundCameraEstimate camera = null;
        for (int frame = 0; frame < 30; frame++)
        {
            double flown = frame * .5;
            camera = new GroundCameraEstimate(epoch, 45 + flown / 6378137.0 * 180 / Math.PI, 0, 115, 100, -15, 0, 0, 1,
                "render", 0, 45, 0);
            var grid = new float[Columns * Rows];
            for (int index = 0; index < grid.Length; index++)
            {
                double x = (index % Columns + .5) * image.Width / Columns, y = (index / Columns + .5) * image.Height / Rows;
                GroundProjection.Rotate(camera, 1, (x - image.Width / 2.0) / focal, (y - image.Height / 2.0) / focal,
                    out double north, out double east, out double down);
                double depth = down / Math.Sqrt(north * north + east * east + down * down) > .09 ? 15 / down : 1e9;
                foreach (var (side, ahead) in new[] { (-6.0, 40.0), (8.0, 55.0) })
                {
                    double along = (ahead - flown) / north;
                    if (north > 0 && along < depth && Math.Abs(east * along - side) < 1.5 && down * along > -5 &&
                        down * along < 15) { depth = along; }
                }
                grid[index] = depth > 1e8 ? .1f : (float)(2 / depth + .1);
            }
            RenderPluginUi.Check(DepthObstacles.Scan(grid, Columns, Rows, image, lens, camera, 0, out var scan) == null &&
                map.Integrate(camera, scan, start + frame * .2), "The synthetic map scan was refused.");
            ground.Integrate(camera, scan);
        }
        ObstacleMemory.TryLocal(camera, out double e, out double n, out double u);
        void Shot(string state, int mode) => RenderPluginUi.Dialog("map", state,
            () => new MapViewer(map, ground, () => new MapPose(e, n, u, 0, 0, camera.PitchDegrees, 80)), control =>
            {
                ((System.Windows.Controls.ComboBox)Get(control, "_mode")).SelectedIndex = mode;
                WaitForMap(control);
            });
        Shot("healthy", 0);
        Shot("camera-view", 1);
    }

    // ---- Access to private state ----

    private static void Click(Control root, string name, DependencyObject inside = null)
    {
        var parts = inside != null ? Logical(inside) : RenderPluginUi.Hosts(root).SelectMany(host => Logical(host.Child));
        var button = parts.OfType<WpfButton>().FirstOrDefault(item => item.Content as string == name);
        RenderPluginUi.Check(button != null, "No button '" + name + "' in " + root.GetType().Name + ".");
        button.RaiseEvent(new System.Windows.RoutedEventArgs(ButtonBase.ClickEvent));
    }

    private static IEnumerable<DependencyObject> Logical(DependencyObject root) => new[] { root }.Concat(
        System.Windows.LogicalTreeHelper.GetChildren(root).OfType<DependencyObject>().SelectMany(Logical));

    private static T Member<T>(object owner, string name, Func<Type, T> find) where T : class
    {
        for (var type = owner.GetType(); type != null; type = type.BaseType)
        { if (find(type) is T member) { return member; } }
        throw new MissingMemberException(owner.GetType().Name, name);
    }

    private static object Get(object owner, string field) =>
        Member(owner, field, type => type.GetField(field, Hidden)).GetValue(owner);
    private static void Set(object owner, string field, object value) =>
        Member(owner, field, type => type.GetField(field, Hidden)).SetValue(owner, value);
    private static object Call(object owner, string method, params object[] arguments) =>
        Member(owner, method, type => type.GetMethod(method, Hidden)).Invoke(owner, arguments);
}
