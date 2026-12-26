// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Diagnostics;
using System.IO;
using System.Reflection;
using System.Windows.Forms;
using NOMAD.MissionPlanner;
using Wpf = System.Windows.Controls;
using System.Windows.Forms.Integration;

internal static class RouterStatusUiTests
{
    private const BindingFlags PrivateInstance = BindingFlags.Instance | BindingFlags.NonPublic;
    private static int _checks;
    private static int _failures;

    [STAThread]
    private static int Main(string[] args)
    {
        if (args.Length != 1)
        {
            Console.Error.WriteLine("Pass the Mission Planner reference directory.");
            return 2;
        }
        AppDomain.CurrentDomain.AssemblyResolve += (sender, request) =>
        {
            string name = new AssemblyName(request.Name).Name;
            string path = Path.Combine(args[0], name == "MissionPlanner" ? name + ".exe" : name + ".dll");
            return File.Exists(path) ? Assembly.LoadFrom(path) : null;
        };
        Run("dashboard router summary", DashboardSummary);
        Run("link panel subscription and bounded log lifetime", LinkPanelLifetime);
        Run("link panel log uses one clock", LinkPanelLogClock);
        Run("Links view availability", LinksViewAvailability);
        Run("settings save preserves router and unload session", SettingsRouterLifetime);
        Run("aircraft profile retires cached views", AircraftProfileRetiresCachedViews);
        Run("host theme opt-out and session-owned Settings", SidebarThemeAndSettings);
        Run("native Fence input survives screen navigation", FenceInputSurvivesNavigation);
        Console.WriteLine($"Router status UI checks: {_checks}; failures: {_failures}");
        return _failures == 0 ? 0 : 1;
    }

    private static void Run(string name, Action test)
    {
        int before = _failures;
        try { test(); }
        catch (Exception ex)
        {
            _failures++;
            Console.WriteLine($"FAIL: {name} raised {ex.GetBaseException().GetType().Name}");
        }
        Console.WriteLine((_failures == before ? "PASS: " : "FAIL: ") + name);
    }

    private static void Check(bool condition, string message)
    {
        _checks++;
        if (!condition)
        {
            _failures++;
            Console.WriteLine("FAIL: " + message);
        }
    }

    private static void SettingsRouterLifetime()
    {
        var plugin = (NOMADPlugin)System.Runtime.Serialization.FormatterServices.GetUninitializedObject(typeof(NOMADPlugin));
        var type = typeof(NOMADPlugin);
        using (var session = new System.Threading.CancellationTokenSource())
        using (var replacement = new System.Threading.CancellationTokenSource())
        using (var manager = new MAVLinkConnectionManager(new MAVLinkConnectionManager.ConnectionConfig
        {
            RouterLocalPort = 33200, Links = new List<LinkConfig>
            { new LinkConfig { Id = "primary", Port = 33201, BindAddress = "127.0.0.1" } }
        }))
        {
            type.GetField("_videoShutdown", PrivateInstance).SetValue(plugin, session);
            var active = type.GetMethod("IsActiveSession", PrivateInstance);
            Check((bool)active.Invoke(plugin, new object[] { session }), "current plugin session permits settings");
            manager.StartMonitoring();
            type.GetField("_connectionManager", PrivateInstance).SetValue(plugin, manager);
            type.GetField("_config", PrivateInstance).SetValue(plugin, new NOMADConfig());
            var routerField = typeof(MAVLinkConnectionManager).GetField("_router", PrivateInstance);
            object original = routerField.GetValue(manager);
            type.GetMethod("ApplyRouterClientSettings", PrivateInstance).Invoke(plugin, new object[] { false });
            Check(manager.IsMonitoring && ReferenceEquals(original, routerField.GetValue(manager)),
                "unchanged router settings Save preserves the active router and endpoints");
            type.GetField("_videoShutdown", PrivateInstance).SetValue(plugin, replacement);
            Check(!(bool)active.Invoke(plugin, new object[] { session }), "dialog from an earlier session cannot apply");
            replacement.Cancel();
            Check(!(bool)active.Invoke(plugin, new object[] { replacement }), "cancelled session cannot apply");
            foreach (string action in new[] { "ShowSettings", "ShowMainScreen", "ShowPopOutWindow", "ShowLinkHealthPanel" })
            {
                type.GetMethod(action, PrivateInstance).Invoke(plugin, null);
            }
            Check(ReferenceEquals(manager, type.GetField("_connectionManager", PrivateInstance).GetValue(plugin)),
                "stale menu callbacks cannot recreate plugin owners");
        }
        NOMADMainScreen.SetStaticConfig(null);
    }

    // The router stamps a failover in UTC. The log must show it in local time, as for the other lines.
    private static void LinkPanelLogClock()
    {
        const string radio = "link_0123456789abcdef0123456789abcdef";
        using var manager = new MAVLinkConnectionManager(new MAVLinkConnectionManager.ConnectionConfig
        { Links = new List<LinkConfig> { new LinkConfig { Id = radio, Name = "Radio", Port = 14550 } } });
        using var panel = new LinkHealthPanel(manager, new NOMADConfig());
        var handle = panel.Handle;
        var log = (Wpf.ListBox)typeof(LinkHealthPanel).GetField("_log", PrivateInstance).GetValue(panel);
        var failover = (EventHandler<FailoverEventArgs>)typeof(MAVLinkConnectionManager)
            .GetField("FailoverOccurred", PrivateInstance).GetValue(manager);
        var utc = new DateTime(2026, 6, 15, 12, 0, 0, DateTimeKind.Utc);
        failover(manager, new FailoverEventArgs { FromLink = radio, ToLink = LinkType.None, Reason = "poor", Timestamp = utc });
        string expected = "[" + utc.ToLocalTime().ToString("HH:mm:ss") + "] Radio → none   poor";
        if (utc.ToLocalTime().Hour == utc.Hour)
        { Console.WriteLine("NOT PROVEN: this computer uses UTC, so the log clock check cannot find a UTC line."); }
        Check(log.Items.Count == 1 && log.Items[0].ToString() == expected,
            "Failover line must be '" + expected + "' but is '" + log.Items[0] + "'.");
    }

    private static void LinkPanelLifetime()
    {
        using var manager = new MAVLinkConnectionManager();
        var events = new[] { "LinkStatusChanged", "FailoverOccurred", "ActiveLinkChanged", "LogMessage" };
        using (var panel = new LinkHealthPanel(manager, new NOMADConfig()))
        {
            var handle = panel.Handle;
            var log = (Wpf.ListBox)typeof(LinkHealthPanel).GetField("_log", PrivateInstance).GetValue(panel);
            var handler = (EventHandler<string>)typeof(MAVLinkConnectionManager)
                .GetField("LogMessage", PrivateInstance).GetValue(manager);
            for (int index = 0; index < 205; ++index) { handler(manager, "event " + index); }
            Check(log.Items.Count == 200 && log.Items[0].ToString().EndsWith("event 5") &&
                log.Items[199].ToString().EndsWith("event 204"), "Router log did not retain only the last 200 messages.");
            foreach (string name in events)
            {
                var subscribers = (Delegate)typeof(MAVLinkConnectionManager).GetField(name, PrivateInstance).GetValue(manager);
                Check(subscribers?.GetInvocationList().Length == 1, "Missing or duplicate panel subscription: " + name);
            }
        }
        foreach (string name in events)
        {
            Check(typeof(MAVLinkConnectionManager).GetField(name, PrivateInstance).GetValue(manager) == null,
                "Disposed link panel retained its router subscription: " + name);
        }
    }

    private static void DashboardSummary()
    {
        using (var manager = new MAVLinkConnectionManager())
        using (var view = new NOMADDashboardView(new NOMADConfig(), manager, System.Threading.CancellationToken.None))
        {
            typeof(NOMADDashboardView).GetMethod("UpdateLinksCard", PrivateInstance).Invoke(view, null);
            var label = (Wpf.TextBlock)typeof(NOMADDashboardView).GetField("_lblLinks", PrivateInstance).GetValue(view);
            Check(label.Text.Contains("stopped"), "dashboard reports an unconfigured router as stopped");
        }
    }

    private static void LinksViewAvailability()
    {
        CheckLinksView(null, new NOMADConfig { RouterClientEnabled = false }, true, "disabled client");
        CheckLinksView(null, new NOMADConfig { RouterClientEnabled = true }, false, "missing enabled client");
        using (var manager = new MAVLinkConnectionManager())
        {
            using (var view = new NOMADLinksView(manager, null))
            {
                string text = ReadControlText(view);
                Check(text.Contains("Link status did not open: ") && !text.Contains("Router unavailable"),
                    "A link panel that did not open gives a false reason: " + text);
            }
            CheckLinksView(manager, new NOMADConfig { RouterClientEnabled = false }, true, "disabled retained client");
        }
    }

    private static void CheckLinksView(MAVLinkConnectionManager manager, NOMADConfig config, bool disabled, string name)
    {
        using (var view = new NOMADLinksView(manager, config))
        {
            string text = ReadControlText(view).ToLowerInvariant();
            Check(text.Contains(disabled ? "disabled" : "unavailable"), name + " reports its actual state");
            Check(!text.Contains(disabled ? "unavailable" : "disabled"), name + " avoids a false alternative state");
            Check(view.Controls.Count == 1 && !(view.Controls[0] is LinkHealthPanel), name + " shows guidance");
        }
    }

    private static string ReadControlText(Control parent)
    {
        var text = new List<string> { parent.Text };
        if (parent is ElementHost host) { text.Add(ReadWpfText(host.Child)); }
        foreach (Control child in parent.Controls) { text.Add(ReadControlText(child)); }
        return string.Join("\n", text);
    }

    private static string ReadWpfText(System.Windows.DependencyObject element)
    {
        if (element == null) return "";
        var text = new List<string>();
        if (element is Wpf.TextBlock label) text.Add(label.Text);
        foreach (object child in System.Windows.LogicalTreeHelper.GetChildren(element))
            if (child is System.Windows.DependencyObject dependency) text.Add(ReadWpfText(dependency));
        return string.Join("\n", text);
    }

    private static T WpfNamed<T>(Control parent, string name) where T : System.Windows.FrameworkElement
    {
        foreach (Control child in parent.Controls)
        {
            if (child is ElementHost host)
            {
                var found = FindWpf<T>(host.Child, name);
                if (found != null) return found;
            }
            var nested = WpfNamed<T>(child, name);
            if (nested != null) return nested;
        }
        return null;
    }

    private static T FindWpf<T>(System.Windows.DependencyObject parent, string name) where T : System.Windows.FrameworkElement
    {
        if (parent is T match && match.Name == name) return match;
        foreach (object child in System.Windows.LogicalTreeHelper.GetChildren(parent))
            if (child is System.Windows.DependencyObject dependency)
            { var found = FindWpf<T>(dependency, name); if (found != null) return found; }
        return null;
    }

    private static void AircraftProfileRetiresCachedViews()
    {
        var previousService = NotificationService.Shared;
        using var service = new NotificationService();
        NotificationService.Shared = service;
        var alpha = new NOMADConfig { AircraftName = "Alpha UI", RouterClientEnabled = false };
        var beta = new NOMADConfig
        {
            AircraftName = "Beta UI", RouterClientEnabled = false,
            VideoInputs = new System.Collections.Generic.List<VideoInputProfile>
                { new VideoInputProfile { Name = "Beta video", Url = "rtsp://profile-beta.invalid/stream" } },
            SelectedVideoInputName = "Beta video",
        };
        NOMADMainScreen.SetStaticConfig(alpha, null);
        try
        {
            using var screen = new NOMADMainScreen(alpha);
            var type = typeof(NOMADMainScreen);
            var show = type.GetMethod("ShowView", PrivateInstance);
            show.Invoke(screen, new object[] { "Video" });
            var oldVideo = (Control)type.GetField("_videoView", PrivateInstance).GetValue(screen);
            show.Invoke(screen, new object[] { "Links" });
            var oldLinks = (Control)type.GetField("_linksView", PrivateInstance).GetValue(screen);
            NOMADMainScreen.SetStaticConfig(beta, null);
            type.GetMethod("RefreshConfiguration", PrivateInstance).Invoke(screen, null);
            Check(oldVideo.IsDisposed && oldLinks.IsDisposed,
                "changing aircraft disposes cached video and router controls");
            var label = WpfNamed<Wpf.TextBlock>(screen, "ActiveAircraft");
            var dashboard = type.GetField("_dashboardView", PrivateInstance).GetValue(screen);
            Check(label != null && label.Text == "Profile: Beta UI" &&
                ReferenceEquals(typeof(NOMADDashboardView).GetField("_config", PrivateInstance)
                    .GetValue(dashboard), beta),
                "the active aircraft label and recreated dashboard use the newly saved configuration");
            show.Invoke(screen, new object[] { "Links" });
            var links = type.GetField("_linksView", PrivateInstance).GetValue(screen);
            Check(ReferenceEquals(typeof(NOMADLinksView).GetField("_config", PrivateInstance).GetValue(links), beta),
                "reopening a cached section uses the newly selected aircraft endpoints");
        }
        finally
        {
            NOMADMainScreen.SetStaticConfig(null);
            NotificationService.Shared = previousService;
        }
    }

    private static void SidebarThemeAndSettings()
    {
        using var session = new System.Threading.CancellationTokenSource();
        var type = typeof(NOMADMainScreen);
        var setSession = type.GetMethod("SetVideoShutdown", BindingFlags.Static | BindingFlags.NonPublic);
        int opened = 0;
        setSession.Invoke(null, new object[] { session.Token, (Action)(() => opened++) });
        var config = new NOMADConfig { AircraftName = "Synthetic UI" };
        NOMADMainScreen.SetStaticConfig(config, null);
        try
        {
            using var screen = new NOMADMainScreen(config);
            type.GetMethod("ShowView", PrivateInstance).Invoke(screen, new object[] { "Links" });
            var handle = screen.Handle;
            global::MissionPlanner.Utilities.ThemeManager.ApplyThemeTo(screen);
            Application.DoEvents();
            var selected = (Wpf.Button)type.GetField("_btnLinks", PrivateInstance).GetValue(screen);
            var dashboard = (Wpf.Button)type.GetField("_btnDashboard", PrivateInstance).GetValue(screen);
            Check(ReferenceEquals(selected.Background, WpfTheme.Input) && ReferenceEquals(selected.BorderBrush, WpfTheme.Text) &&
                ReferenceEquals(selected.Foreground, WpfTheme.Text) && !ReferenceEquals(dashboard.Background, WpfTheme.Input) &&
                !ReferenceEquals(dashboard.BorderBrush, WpfTheme.Text),
                "host theme opt-out preserves the selected sidebar button");
            var settings = WpfNamed<Wpf.Button>(screen, "OpenSettings");
            settings.RaiseEvent(new System.Windows.RoutedEventArgs(Wpf.Button.ClickEvent));
            Check(opened == 1, "sidebar Settings uses the current plugin callback");
            session.Cancel();
            settings.RaiseEvent(new System.Windows.RoutedEventArgs(Wpf.Button.ClickEvent));
            Check(opened == 1, "a retired plugin session cannot reopen Settings");
            var plugin = new NOMADPlugin();
            // reflection does not fill optional parameters: final=false is the ordinary (non-unload) shutdown
            typeof(NOMADPlugin).GetMethod("ShutdownVideo", PrivateInstance).Invoke(plugin, new object[] { false });
            Check(type.GetField("_showSettings", BindingFlags.Static | BindingFlags.NonPublic).GetValue(null) == null,
                "plugin shutdown releases the Settings callback");
            settings.RaiseEvent(new System.Windows.RoutedEventArgs(Wpf.Button.ClickEvent));
            Check(opened == 1, "a cached sidebar cannot reopen Settings after plugin shutdown");
        }
        finally
        {
            setSession.Invoke(null, new object[] { System.Threading.CancellationToken.None, null });
            NOMADMainScreen.SetStaticConfig(null);
        }
    }

    private static void FenceInputSurvivesNavigation()
    {
        var previousService = NotificationService.Shared;
        using var service = new NotificationService();
        NotificationService.Shared = service;
        var screenType = typeof(NOMADMainScreen);
        var inputType = screenType.Assembly.GetType("NOMAD.MissionPlanner.FenceSetupInput", true);
        var input = Activator.CreateInstance(inputType, true);
        var setInput = screenType.GetMethod("SetFenceSetupInput", BindingFlags.Static | BindingFlags.NonPublic);
        setInput.Invoke(null, new[] { input });
        var config = new NOMADConfig { AircraftName = "Synthetic fence navigation" };
        NOMADMainScreen.SetStaticConfig(config);
        var show = screenType.GetMethod("ShowView", PrivateInstance);
        const string coordinates = "1,1\r\n1,2\r\n2,1";
        try
        {
            using (var first = new NOMADMainScreen(config))
            {
                show.Invoke(first, new object[] { "Boundaries" });
                var view = (Control)screenType.GetField("_boundaryView", PrivateInstance).GetValue(first);
                WpfNamed<Wpf.TextBox>(view, "FenceCoordinates").Text = coordinates;
                ((Wpf.ComboBox)view.GetType().GetField("_order", PrivateInstance).GetValue(view)).SelectedIndex = 1;
            }
            using (var second = new NOMADMainScreen(config))
            {
                show.Invoke(second, new object[] { "Boundaries" });
                var view = (Control)screenType.GetField("_boundaryView", PrivateInstance).GetValue(second);
                Check(WpfNamed<Wpf.TextBox>(view, "FenceCoordinates").Text == coordinates &&
                    ((Wpf.ComboBox)view.GetType().GetField("_order", PrivateInstance).GetValue(view)).SelectedIndex == 1,
                    "disposing and recreating the NOMAD screen preserves session-owned coordinates/order");
            }
        }
        finally
        {
            setInput.Invoke(null, new object[] { null });
            NOMADMainScreen.SetStaticConfig(null);
            NotificationService.Shared = previousService;
        }
    }
}
