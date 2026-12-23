// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Reflection;
using System.Threading;
using System.Windows.Forms;
using NOMAD.MissionPlanner;

// Video that must play again: after an error, after a selection, after a closed window and after a Save.
internal static partial class VideoLifetimeTests
{
    // The Dashboard video: the first camera refuses the start.
    private static void FailedDashboard(Action<VideoInputPlayer, FakeVideoPipeline> test)
    {
        var next = new FakeVideoPipeline();
        var sources = new Queue<FakeVideoPipeline>(new[] { new FakeVideoPipeline { FailStartup = true }, next });
        using (var preview = new VideoInputPlayer(TwoInputs(), false, CancellationToken.None, () => sources.Dequeue(),
            (owner, name) => { owner.SelectedVideoInputName = name; return true; }))
        using (var host = WpfUi.Host(preview))
        {
            Check(host.Handle != IntPtr.Zero, "The Dashboard has no window.");
            WaitUi(() => GetField<VideoSession>(preview.Player, "_session").Error != null &&
                !GetField<bool>(preview.Player, "_playbackRequested"), "the error of the first camera");
            Check(sources.Count == 1, "The first camera did not start.");
            test(preview, next);
        }
        CheckClean(next);
    }

    private static void DashboardSelectionAfterError() => FailedDashboard((preview, next) =>
    {
        GetField<System.Windows.Controls.ComboBox>(preview, "_selector").SelectedItem = "Alternate";
        WaitUi(() => next.ReadEntered.IsSet, "the selected camera after an error");
        Check(next.Pipeline.Contains("alternate.invalid"), "The Dashboard plays a different camera: " + next.Pipeline);
    });

    private static void DashboardShowsErrorAndClickPlays() => FailedDashboard((preview, next) =>
    {
        int lit = 0;
        using (var image = RenderVideo(preview.Player, "RenderVideo", new Size(400, 200)))
        {
            for (int y = 0; y < image.Height; y++)
            for (int x = 0; x < image.Width; x++) { if (image.GetPixel(x, y).GetBrightness() > .3) { lit++; } }
        }
        Check(lit > 100, "The Dashboard is black after an error and shows no text. Bright pixels: " + lit);
        var click = new System.Windows.Input.MouseButtonEventArgs(System.Windows.Input.Mouse.PrimaryDevice, 0,
            System.Windows.Input.MouseButton.Left) { RoutedEvent = System.Windows.UIElement.MouseLeftButtonUpEvent };
        GetField<System.Windows.UIElement>(preview.Player, "_surface").RaiseEvent(click);
        WaitUi(() => next.ReadEntered.IsSet, "the camera after a click on the picture");
    });

    // Two windows play one source. The first one changes the receiver settings; the other one leaves 0.3 s later.
    private static void NewSettingsWaitForTheOldWindow()
    {
        const string key = "restart-old-window";
        var old = new ExclusiveCameraPipeline();
        var sources = new Queue<ExclusiveCameraPipeline>(new[] { old, new ExclusiveCameraPipeline() });
        using (var first = new VideoSession(() => sources.Dequeue()))
        using (var second = new VideoSession(() => sources.Dequeue()))
        {
            first.Start("old settings", key);
            AwaitCapture(() => first.State == VideoState.Streaming, "the first window");
            second.Start("old settings", key);
            AwaitCapture(() => second.State == VideoState.Streaming, "the second window");
            first.Stop();
            Wait(first.Completion, "the stop of the first window");
            first.Start("new settings", key);
            Thread.Sleep(300);
            Check(first.State == VideoState.Starting && old.Disposals == 0,
                "The first window must wait for the old receiver: " + first.State + " " + first.Error);
            second.Stop();
            AwaitCapture(() => first.State == VideoState.Streaming, "the new settings after the old window left");
            Check(old.Disposals == 1 && sources.Count == 0, "The old receiver is open together with the new one.");
        }
    }

    // The other window keeps the old settings: the refusal must come, and must not stop that window.
    private static void NewSettingsAreRefusedWhileAWindowStays()
    {
        const string key = "restart-real-conflict";
        var sources = new Queue<ExclusiveCameraPipeline>(new[] { new ExclusiveCameraPipeline() });
        using (var stays = new VideoSession(() => sources.Dequeue()))
        using (var other = new VideoSession(() => sources.Dequeue()))
        {
            stays.Start("old settings", key);
            AwaitCapture(() => stays.State == VideoState.Streaming, "the window that stays");
            other.Start("new settings", key);
            WaitUi(() => other.State == VideoState.Stopped, "the refusal");
            Check(other.Error?.Contains("different receiver settings") == true, "The refusal does not tell why: " + other.Error);
            Check(stays.State == VideoState.Streaming, "The refusal stopped the other window: " + stays.Error);
        }
    }

    // A screen that is not visible has no running timer, but its video must follow a selection and a Save at once.
    private static void HiddenScreenFollowsVideoInput()
    {
        var profiles = new NOMADProfiles(TwoInputs());
        var config = profiles.Selected.Config;
        SetField(profiles, "_path", System.IO.Path.Combine(AppDomain.CurrentDomain.BaseDirectory,
            "restart-" + Guid.NewGuid().ToString("N") + ".json"));
        var plugin = new NOMADPlugin();
        using var shutdown = new CancellationTokenSource();
        SetField(plugin, "_profiles", profiles);
        SetField(plugin, "_config", config);
        SetField(plugin, "_videoShutdown", shutdown);
        NOMADMainScreen.SetStaticConfig(config);
        try
        {
            using var screen = new NOMADMainScreen(config);
            typeof(NOMADMainScreen).GetMethod("ShowView", Private).Invoke(screen, new object[] { "Dashboard" });
            var dashboard = GetField<Control>(screen, "_dashboardView");
            var player = GetField<VideoInputPlayer>(dashboard, "_videoHost").Player;
            Check((bool)typeof(NOMADPlugin).GetMethod("SelectActiveVideoInput", Private)
                .Invoke(plugin, new object[] { config, "Alternate" }), "The selection was refused.");
            Check(GetField<VideoInputProfile>(player, "_input").Name == "Alternate",
                "A hidden NOMAD screen keeps the old camera after a selection.");
            NOMADMainScreen.SetStaticConfig(TwoInputs());
            Check(dashboard.IsDisposed && player.IsDisposed, "A hidden NOMAD screen keeps the old video after a Save.");
        }
        finally { NOMADMainScreen.SetStaticConfig(null); }
    }

    private static void ClosedPopOutReleasesVideo()
    {
        using var shutdown = new CancellationTokenSource();
        var plugin = new NOMADPlugin();
        SetField(plugin, "_videoShutdown", shutdown);
        SetField(plugin, "_config", new NOMADConfig());
        var show = typeof(NOMADPlugin).GetMethod("ShowPopOutWindow", Private);
        try
        {
            show.Invoke(plugin, null);
            var form = GetField<Form>(plugin, "_popOutForm");
            var dashboard = GetField<Control>(form.Controls[0], "_dashboardView");
            Check(form.Visible && !dashboard.IsDisposed, "The pop-out window did not open.");
            var area = Screen.PrimaryScreen.WorkingArea;
            form.Bounds = new Rectangle(area.X + 30, area.Y + 40, 950, 650);
            var place = form.Bounds;
            form.Close();
            Check(dashboard.IsDisposed, "A closed pop-out window keeps its video.");
            show.Invoke(plugin, null);
            form = GetField<Form>(plugin, "_popOutForm");
            Check(form.Visible && form.Bounds == place, "The pop-out window opened at " + form.Bounds + ", not at " + place);
        }
        finally
        {
            GetField<Form>(plugin, "_popOutForm")?.Dispose();
            NOMADMainScreen.SetStaticConfig(null);
        }
    }

    private static void SettingsSaveKeepsHudVideo()
    {
        var hudField = typeof(MissionPlanner.MainV2).Assembly.GetType("MissionPlanner.GCSViews.FlightData", true)
            .GetField("myhud", BindingFlags.Static | BindingFlags.Public | BindingFlags.NonPublic);
        object previous = hudField.GetValue(null);
        foreach (bool playing in new[] { true, false })
        {
            using var flight = new FlyingCommand(true);
            using var screen = (Control)Activator.CreateInstance(hudField.FieldType);
            hudField.SetValue(null, screen);
            var config = GetField<NOMADProfiles>(flight.Plugin, "_profiles").Selected.Config;
            config.VideoInputs = TwoInputs().VideoInputs;
            config.SelectedVideoInputName = "Synthetic";
            var fake = new FakeVideoPipeline();
            using var hud = new PictureBox();
            using var video = new HudVideoPlayer(hud, frame => hud.Image = frame, () => hud.Image, () => fake);
            try
            {
                if (playing)
                {
                    SetField(flight.Plugin, "_hudVideo", video);
                    video.Start("before the Save");
                    Wait(fake.ReadEntered, "HUD video before the Save");
                }
                Check(OpenSettings(flight, form => form.DialogResult = DialogResult.OK) == 1, "Settings did not open.");
                Check(!ReferenceEquals(GetField<NOMADConfig>(flight.Plugin, "_config"), config), "The Save was not applied.");
                var after = GetField<HudVideoPlayer>(flight.Plugin, "_hudVideo");
                Check(!ReferenceEquals(after, video) && (after?.IsActive == true) == playing,
                    playing ? "The Save stopped the HUD video." : "The Save started a HUD video that was off.");
            }
            finally { flight.Plugin.StopHudVideo(); hudField.SetValue(null, previous); }
        }
    }
}
