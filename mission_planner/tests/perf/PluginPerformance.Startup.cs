// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Runtime.CompilerServices;
using System.Runtime.Serialization;
using System.Windows.Forms;
using MissionPlanner;
using MissionPlanner.Controls;
using MissionPlanner.GCSViews;
using MissionPlanner.Plugin;
using Newtonsoft.Json.Linq;
using NOMAD.MissionPlanner;

internal static partial class PluginPerformance
{
    internal const BindingFlags Hidden = BindingFlags.Instance | BindingFlags.Static | BindingFlags.NonPublic;

    // The part of Mission Planner that NOMAD touches at startup: a real menu bar, map menu, map, HUD and screen
    // switcher on a shown off-screen window. MainV2 and FlightData are Mission Planner's own types, but only the base
    // Form constructor runs on MainV2 and none on FlightData: their own constructors start Mission Planner.
    internal sealed class FakeHost : IDisposable
    {
        internal const string Excluded = "MainV2 and FlightData constructors do not run. Not included: Mission Planner's " +
            "own load, theming and paint, the spoken welcome (a background thread), an aircraft connection, the router, " +
            "joysticks, and the disk read of a DLL that is not in the Windows file cache.";
        internal readonly Form Window = new InactiveForm { ClientSize = new Size(1600, 900), ShowInTaskbar = false,
            StartPosition = FormStartPosition.Manual, Location = new Point(-20000, -20000) };
        internal readonly MenuStrip Menu = new MenuStrip();
        internal readonly ContextMenuStrip MapMenu = new ContextMenuStrip();
        internal readonly PluginHost Host = new PluginHost();

        internal FakeHost()
        {
            // MainV2's constructor logs this, so Mission Planner and not NOMAD pays for the start of the JSON library.
            MissionPlanner.Utilities.Extensions.ToJSON(Process.GetCurrentProcess().Modules);
            foreach (string page in new[] { "DATA", "PLAN", "SETUP", "CONFIG", "SIMULATION", "HELP", "CONNECT" })
            { Menu.Items.Add(page); }
            MapMenu.Items.Add("Fly To Here");
            var pages = new UserControl { Dock = DockStyle.Fill };
            Window.Controls.Add(pages); Window.Controls.Add(Menu); Window.MainMenuStrip = Menu;
            Window.Show();
            var main = (MainV2)FormatterServices.GetUninitializedObject(typeof(MainV2));
            var flightData = (FlightData)FormatterServices.GetUninitializedObject(typeof(FlightData));
            GC.SuppressFinalize(main); GC.SuppressFinalize(flightData);
            typeof(Form).GetConstructor(Type.EmptyTypes).Invoke(main, null);
            main.MainMenuStrip = Menu;
            flightData.contextMenuStripMap = MapMenu;
            flightData.gMapControl1 = new myGMAP();
            FlightData.myhud = new HUD();
            main.FlightData = flightData;
            MainV2.instance = main;
            MainV2.View = new MainSwitcher(pages);
        }

        // Mission Planner's PluginLoader: LoadFile, GetTypes, one instance, Host, Init and later Loaded, all on the UI
        // thread of MainV2.OnLoad.
        [MethodImpl(MethodImplOptions.NoInlining)]
        internal NOMADPlugin CreatePlugin()
        {
            // The welcome is one queue entry for a background thread; the fixture must not talk on every run.
            typeof(AudioAlerts).GetField("_welcomePlayed", Hidden).SetValue(null, true);
            var plugin = new NOMADPlugin();
            typeof(Plugin).GetProperty("Host").GetSetMethod(true).Invoke(plugin, new object[] { Host });
            return plugin;
        }

        // Init catches its own menu errors and logs them, so look at what the host got and at the log.
        [MethodImpl(MethodImplOptions.NoInlining)]
        internal void CheckStarted()
        {
            Check(Menu.Items.Cast<ToolStripItem>().Any(item => item.Text == "NOMAD"), "Init did not add the NOMAD menu");
            Check(MapMenu.Items.Count == 6, "Init did not add its 5 map menu items: " + MapMenu.Items.Count);
            Check(MainV2.View.screens.Any(screen => screen.Name == "NOMAD"), "Loaded did not register the NOMAD screen");
            Check(FlightDataMap().Overlays.Any(layer => layer.Id == "NOMAD pins"), "Loaded did not add its map pins");
            Check(Log.Flush(5000), "The NOMAD log was not written in 5 s");
            string log = Path.Combine(NOMADStorage.PluginsDirectory, "NOMAD", "nomad.log");
            string error = File.Exists(log) ? File.ReadLines(log).FirstOrDefault(line => line.Contains("ERROR")) : null;
            Check(error == null, "NOMAD logged an error: " + error);
        }

        // A window that is still open when Main returns can get a paint message after its controls are gone.
        public void Dispose() => Window.Dispose();

        private static myGMAP FlightDataMap() => MainV2.instance.FlightData.gMapControl1;
    }

    private sealed class InactiveForm : Form { protected override bool ShowWithoutActivation => true; }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void MeasureStartup(JObject result)
    {
        using (var host = new FakeHost())
        {
            result["load_file_ms"] = Time(() => LoadPlugin());
            result["get_types_ms"] = Time(() => _plugin.GetTypes());
            StartPlugin(host, result);
        }
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void StartPlugin(FakeHost host, JObject result)
    {
        NOMADPlugin plugin = null;
        result["construct_ms"] = Time(() => plugin = host.CreatePlugin());
        bool started = false, loaded = false;
        double init = Time(() => started = plugin.Init()), load = Time(() => loaded = plugin.Loaded());
        result["init_ms"] = init; result["loaded_ms"] = load; result["init_and_loaded_ms"] = init + load;
        Check(started && loaded, "Init returned " + started + " and Loaded returned " + loaded);
        host.CheckStarted();
        Check((bool)typeof(NOMADPlugin).GetProperty("_hudVideoStarted", Hidden).GetValue(plugin),
            "Loaded did not start the HUD video");
        plugin.Exit();
        MediaWorkerHost.ShutdownCompletion.Wait(10000);
    }

    // The statements of Init and Loaded in their order, timed one group at a time in a process of their own (the first
    // caller pays the JIT). This list is a copy: the parent reports init_and_loaded_ms minus total_ms as unexplained_ms,
    // which grows when Init gets a step that is not here.
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void MeasureStartupSteps(JObject result)
    {
        using (var host = new FakeHost()) { LoadPlugin().GetTypes(); RunStartupSteps(host, result); }
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void RunStartupSteps(FakeHost host, JObject result)
    {
        var plugin = host.CreatePlugin();
        double total = 0;
        void Step(string name, Action action) { double ms = Time(action); total += ms; result[name + "_ms"] = ms; }
        void Set(string field, object value) => typeof(NOMADPlugin).GetField(field, Hidden).SetValue(plugin, value);
        void Call(string method, params object[] arguments) =>
            typeof(NOMADPlugin).GetMethod(method, Hidden).Invoke(plugin, arguments);
        NOMADConfig config = null; NOMADProfiles profiles = null;
        Step("shared_state", () =>
        {
            Call("ShutdownVideo", false);
            MediaWorkerHost.RequestStart();
            var input = new FenceSetupInput(); Set("_fenceSetupInput", input);
            NOMADMainScreen.SetFenceSetupInput(input);
            var shutdown = new System.Threading.CancellationTokenSource(); Set("_videoShutdown", shutdown);
            NOMADMainScreen.SetVideoShutdown(shutdown.Token, () => { });
            Call("WarnIfUntestedMissionPlannerVersion");
        });
        Step("read_profiles", () =>
        {
            profiles = NOMADProfiles.Load(); config = profiles.Selected.Config;
            Set("_profiles", profiles); Set("_config", config);
        });
        Step("controllers", () =>
        {
            GimbalController.ApplyProfile(config); OutputController.Initialize(config);
            var termination = new TerminationController(config); Set("_termination", termination);
            NOMADMainScreen.SetTerminationController(termination); PayloadController.ApplyProfile(config);
        });
        Step("notifications", () =>
        {
            var service = new NotificationService(); Set("_notificationService", service);
            NotificationService.Shared = service; service.StartMonitoring();
            NotificationToast.Attach(service, host.Host.MainForm);
        });
        Step("audio_keep_warm", () => AudioAlerts.ApplyConfig(config));
        Step("keyboard_and_joystick", () =>
        {
            Set("_gimbalArrowKeyFilter", new GimbalArrowKeyFilter(profiles));
            var joystick = new NomadJoystickService(config); Set("_joystickService", joystick); joystick.NeedsToRun();
        });
        Step("map_menu", () => Call("AddFlightDataMenuItems"));
        Step("main_menu", () => Call("AddMainMenuItems"));
        Step("flight_logs", () => Call("ApplyFlightLogSettings"));
        Step("register_screen", () => Call("RegisterNomadScreen"));
        Step("map_pins", () => Call("AttachFlightDataPins"));
        Step("start_hud_video", () => plugin.StartHudVideo());
        result["total_ms"] = total;
        host.CheckStarted();
        plugin.Exit();
        MediaWorkerHost.ShutdownCompletion.Wait(10000);
    }
}
