// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Linq;
using System.Reflection;
using System.Threading;
using System.Windows.Forms;
using NOMAD.MissionPlanner;

// Video that must play again: after an error, after a selection, after a closed window and after a Save.
internal static partial class VideoLifetimeTests
{
    // Two inputs that no other case plays.
    private static NOMADConfig OwnInputs()
    {
        var config = TwoInputs();
        foreach (var input in config.VideoInputs) { input.Url = OwnAddress(); }
        return config;
    }

    // The Dashboard video: the first camera refuses the start.
    private static void FailedDashboard(Action<VideoInputPlayer, FakeVideoPipeline> test)
    {
        var next = new FakeVideoPipeline();
        var sources = new Queue<FakeVideoPipeline>(new[] { new FakeVideoPipeline { FailStartup = true }, next });
        using (var preview = new VideoInputPlayer(OwnInputs(), false, CancellationToken.None, () => sources.Dequeue(),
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
        var input = GetField<VideoInputProfile>(preview.Player, "_input");
        Check(input.Name == "Alternate" && next.Pipeline == VideoPipeline.Build(input),
            "The Dashboard plays a different camera: " + next.Pipeline);
    });

    private static void DashboardShowsErrorAndClickPlays() => FailedDashboard((preview, next) =>
    {
        string text = PictureText(preview.Player);
        Check(text == "Error:injectedpartialstartupfailureClicktoplayagain.", "The Dashboard after an error shows: " + text);
        ClickPicture(preview.Player);
        WaitUi(() => next.ReadEntered.IsSet, "the camera after a click on the picture");
    });

    // The text on the picture, without its spaces: a line break can take the place of a space.
    private static string PictureText(EmbeddedVideoPlayer player)
    {
        var surface = new VideoSurface(player);
        surface.Measure(new System.Windows.Size(600, 300));
        surface.Arrange(new System.Windows.Rect(0, 0, 600, 300));
        var visual = new System.Windows.Media.DrawingVisual();
        using (var graphics = visual.RenderOpen()) { player.RenderVideo(surface, graphics); }
        IEnumerable<char> Read(System.Windows.Media.Drawing drawing) =>
            drawing is System.Windows.Media.DrawingGroup group ? group.Children.SelectMany(Read) :
            drawing is System.Windows.Media.GlyphRunDrawing glyphs ? glyphs.GlyphRun.Characters : Enumerable.Empty<char>();
        var all = System.Windows.Media.VisualTreeHelper.GetDrawing(visual);
        return all == null ? "" : new string(Read(all).Where(letter => !char.IsWhiteSpace(letter)).ToArray());
    }

    private static void ClickPicture(EmbeddedVideoPlayer player) =>
        GetField<System.Windows.UIElement>(player, "_surface").RaiseEvent(new System.Windows.Input.MouseButtonEventArgs(
            System.Windows.Input.Mouse.PrimaryDevice, 0, System.Windows.Input.MouseButton.Left)
            { RoutedEvent = System.Windows.UIElement.MouseLeftButtonUpEvent });

    // The Dashboard video on a camera that starts. next: the camera of the second start.
    private static void PlayingDashboard(Action<EmbeddedVideoPlayer, FakeVideoPipeline, FakeVideoPipeline> test)
    {
        var first = new FakeVideoPipeline();
        var next = new FakeVideoPipeline();
        var sources = new Queue<FakeVideoPipeline>(new[] { first, next });
        using (var player = new EmbeddedVideoPlayer(OwnInputs().SelectedVideoInput, false, CancellationToken.None,
            () => sources.Dequeue()))
        using (var host = WpfUi.Host(player))
        {
            Check(host.Handle != IntPtr.Zero, "The Dashboard has no window.");
            WaitUi(() => first.ReadEntered.IsSet, "the first camera");
            test(player, first, next);
        }
        CheckClean(first);
    }

    private static void ClickPlaysAfterAViewFailure() => PlayingDashboard((player, first, next) =>
    {
        Action fail = () => throw new InvalidOperationException("Injected view failure");
        typeof(EmbeddedVideoPlayer).GetMethod("Guarded", Private).Invoke(player, new object[] { fail });
        ClickPicture(player);
        WaitUi(() => next.ReadEntered.IsSet, "the camera after a view failure and a click");
        typeof(EmbeddedVideoPlayer).GetMethod("Guarded", Private).Invoke(player, new object[] { fail });
        string text = PictureText(player);
        Check(text == "Videounavailable;restartvideoClicktoplayagain.", "The Dashboard after a view failure shows: " + text);
    });

    private static void DashboardShowsAFrozenCamera() => PlayingDashboard((player, camera, next) =>
    {
        // New frames until one is on the screen, also on a slow computer.
        WaitUi(() =>
        {
            if (camera.Frames.Count == 0) { camera.Frames.Add(SolidVideoImage(Color.Navy)); }
            return player.DisplayedVideoFrame?.Fresh == true && PictureText(player) == "";
        }, "a live picture without a text");
        WaitUi(() => PictureText(player) == "Videostale;waitingforframes", "the text on a picture that stands still");
    });

    // How long new receiver settings wait for a window with the old ones. The old source has no such field.
    private static void WithOldReceiverLimit(int milliseconds, Action test)
    {
        var field = typeof(SharedVideoCapture).GetField("_oldReceiverMilliseconds", BindingFlags.Static | BindingFlags.NonPublic);
        object previous = field?.GetValue(null);
        field?.SetValue(null, milliseconds);
        try { test(); }
        finally { field?.SetValue(null, previous); }
    }

    // Two windows play one source. The first one changes the receiver settings; the other one leaves 0.3 s later.
    private static void NewSettingsWaitForTheOldWindow() => WithOldReceiverLimit(60000, () =>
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
    });

    // The last window with the old settings leaves in time, but its receiver needs longer than the limit to close.
    private static void NewSettingsWaitForASlowClose() => WithOldReceiverLimit(2000, () =>
    {
        const string key = "restart-slow-close";
        var old = new ExclusiveCameraPipeline();
        var sources = new Queue<ExclusiveCameraPipeline>(new[] { old, new ExclusiveCameraPipeline() });
        using (var leaves = new VideoSession(() => sources.Dequeue()))
        using (var next = new VideoSession(() => sources.Dequeue()))
        {
            leaves.Start("old settings", key);
            AwaitCapture(() => leaves.State == VideoState.Streaming, "the window that leaves");
            old.ReleaseDispose.Reset();
            try
            {
                next.Start("new settings", key);
                Thread.Sleep(100);
                leaves.Stop();
                Wait(old.DisposeEntered, "the close of the old receiver");
                Thread.Sleep(2500);
                Check(next.State == VideoState.Starting, "The window must wait for a receiver that closes: " + next.State +
                    " " + next.Error);
            }
            finally { old.ReleaseDispose.Set(); }
            AwaitCapture(() => next.State == VideoState.Streaming, "the new settings after the slow close");
            Check(old.Disposals == 1 && sources.Count == 0, "The old receiver is open together with the new one.");
        }
    });

    // The other window keeps the old settings: the refusal must come, and must not stop that window.
    private static void NewSettingsAreRefusedWhileAWindowStays() => WithOldReceiverLimit(1000, () =>
    {
        const string key = "restart-real-conflict";
        var sources = new Queue<ExclusiveCameraPipeline>(new[] { new ExclusiveCameraPipeline() });
        using (var stays = new VideoSession(() => sources.Dequeue()))
        using (var other = new VideoSession(() => sources.Dequeue()))
        {
            stays.Start("old settings", key);
            AwaitCapture(() => stays.State == VideoState.Streaming, "the window that stays");
            var clock = Stopwatch.StartNew();
            other.Start("new settings", key);
            WaitUi(() => other.State == VideoState.Stopped, "the refusal");
            Check(clock.ElapsedMilliseconds >= 1000, "The refusal did not give the other window its time: " +
                clock.ElapsedMilliseconds + " ms, " + other.Error);
            Check(other.Error == "Another video window still plays this source with different receiver settings.",
                "The refusal does not tell why: " + other.Error);
            Check(stays.State == VideoState.Streaming, "The refusal stopped the other window: " + stays.Error);
        }
    });

    // A screen that is not visible has no running timer, but its video must follow a selection and a Save at once.
    private static void HiddenScreenFollowsVideoInput()
    {
        var profiles = new NOMADProfiles(OwnInputs());
        var config = profiles.Selected.Config;
        string file = System.IO.Path.Combine(AppDomain.CurrentDomain.BaseDirectory,
            "restart-" + Guid.NewGuid().ToString("N") + ".json");
        SetField(profiles, "_path", file);
        var plugin = new NOMADPlugin();
        using var shutdown = new CancellationTokenSource();
        SetField(plugin, "_profiles", profiles);
        SetField(plugin, "_config", config);
        SetField(plugin, "_videoShutdown", shutdown);
        NOMADMainScreen.SetStaticConfig(config);
        // As the start of the plugin. After the plugin exit of an earlier case, a new window gets no video.
        NOMADMainScreen.SetVideoShutdown(shutdown.Token);
        try
        {
            using var screen = new NOMADMainScreen(config);
            typeof(NOMADMainScreen).GetMethod("ShowView", Private).Invoke(screen, new object[] { "Dashboard" });
            var dashboard = GetField<Control>(screen, "_dashboardView");
            var player = GetField<VideoInputPlayer>(dashboard, "_videoHost").Player;
            Check(!player.IsDisposed, "The Dashboard has no video before the selection.");
            Check((bool)typeof(NOMADPlugin).GetMethod("SelectActiveVideoInput", Private)
                .Invoke(plugin, new object[] { config, "Alternate" }), "The selection was refused.");
            Check(GetField<VideoInputProfile>(player, "_input").Name == "Alternate",
                "A hidden NOMAD screen keeps the old camera after a selection.");
            NOMADMainScreen.SetStaticConfig(OwnInputs());
            Check(dashboard.IsDisposed && player.IsDisposed, "A hidden NOMAD screen keeps the old video after a Save.");
        }
        finally
        {
            NOMADMainScreen.SetStaticConfig(null); NOMADMainScreen.SetVideoShutdown(CancellationToken.None);
            System.IO.File.Delete(file);
        }
    }

    private static void ClosedPopOutReleasesVideo()
    {
        using var shutdown = new CancellationTokenSource();
        var plugin = new NOMADPlugin();
        SetField(plugin, "_videoShutdown", shutdown);
        NOMADMainScreen.SetVideoShutdown(shutdown.Token);
        var config = OwnInputs();
        var input = config.SelectedVideoInput;
        SetField(plugin, "_config", config);
        // This window plays the same source, so the pop-out window joins its receiver and opens no real one.
        string key = VideoPipeline.ShareKey(input);
        var camera = new ExclusiveCameraPipeline();
        using var other = new VideoSession(() => camera);
        other.Start(VideoPipeline.Build(input), key);
        AwaitCapture(() => other.State == VideoState.Streaming, "the other window");
        var show = typeof(NOMADPlugin).GetMethod("ShowPopOutWindow", Private);
        try
        {
            show.Invoke(plugin, null);
            var form = GetField<Form>(plugin, "_popOutForm");
            var dashboard = GetField<Control>(form.Controls[0], "_dashboardView");
            Check(form.Visible && !dashboard.IsDisposed, "The pop-out window did not open.");
            AwaitCapture(() => CaptureSubscribers(key) == 2, "the video of the pop-out window");
            typeof(NOMADMainScreen).GetMethod("ShowView", Private).Invoke(form.Controls[0], new object[] { "Video" });
            var page = GetField<Control>(form.Controls[0], "_videoView");
            var area = Screen.PrimaryScreen.WorkingArea;
            form.Bounds = new Rectangle(area.X + 30, area.Y + 40, 950, 650);
            var place = form.Bounds;
            form.Close();
            Check(dashboard.IsDisposed && page.IsDisposed, "A closed pop-out window keeps its video.");
            AwaitCapture(() => CaptureSubscribers(key) == 1, "the closed pop-out window to leave the receiver");
            Check(other.State == VideoState.Streaming, "The close stopped the other window: " + other.Error);
            show.Invoke(plugin, null);
            form = GetField<Form>(plugin, "_popOutForm");
            Check(form.Visible && form.Bounds == place, "The pop-out window opened at " + form.Bounds + ", not at " + place);
        }
        finally
        {
            GetField<Form>(plugin, "_popOutForm")?.Dispose();
            NOMADMainScreen.SetStaticConfig(null); NOMADMainScreen.SetVideoShutdown(CancellationToken.None);
        }
    }

    // The close of the pop-out window disposes its player. The aircraft gets the hold, and the operator sees the result
    // although the window with the status bar is gone.
    private static void ClosedWindowShowsTheCommandEnd() => WithNotices(service =>
    {
        foreach (bool fault in new[] { false, true })
        {
            ForBoth(flight =>
            {
                flight.Fly(false); flight.ReadAll();
                if (fault) { flight.Link.Fault = new TimeoutException("Injected write timeout"); }
                flight.Player.Dispose();
                WaitUi(() => flight.Follow.PendingSends == 0, "the end of the hold");
                if (!fault) { flight.ReadAll(); flight.CheckHold(1, "The close of the window"); }
                else { Check(flight.Status.Contains("; no hold sent: the write failed"), "A failed hold: " + flight.Status); }
                Notification notice = null;
                WaitUi(() => (notice = service.Notifications.FirstOrDefault(item => item.Title == "NOMAD command ended" &&
                    item.Message == flight.Status)) != null,
                    "the notification of the end of " + flight.Name + ": " + flight.Status);
                Check(notice.Severity == NotificationSeverity.Info,
                    "The end of " + flight.Name + " has the severity " + notice.Severity + ": " + notice.Message);
                // The aircraft can fly on: the flight command itself alerts, also without its window.
                if (!fault) { return; }
                WaitUi(() => service.Notifications.Any(item => item.Severity == NotificationSeverity.Critical &&
                    item.Title == "Take over by radio if it flies on" && item.Message == flight.Status),
                    "the red alert of " + flight.Name + ": " + flight.Status);
            });
        }
    });

    private static void WithNotices(Action<NotificationService> test)
    {
        var previous = NotificationService.Shared;
        using var service = new NotificationService();
        NotificationService.Shared = service;
        try { test(service); }
        finally { NotificationService.Shared = previous; }
    }

    // The thread of the windows also sends the setpoints. Only the plugin stop waits for the geo snapshot files.
    private static void ClosedWindowDoesNotWaitForTheDisk() => WithNotices(service =>
    {
        var queue = typeof(EmbeddedVideoPlayer).GetMethod("QueueGeoWrite", Private);
        using var disk = new ManualResetEventSlim();
        Action slow = () => { Wait(disk, "the slow disk"); throw new System.IO.IOException("Injected full disk"); };
        var closed = new EmbeddedVideoPlayer(OwnInputs().SelectedVideoInput, true, CancellationToken.None,
            () => new FakeVideoPipeline());
        queue.Invoke(closed, new object[] { slow, null });
        var clock = Stopwatch.StartNew();
        closed.Dispose();
        long took = clock.ElapsedMilliseconds;
        disk.Set();
        Check(took < 2500, "The close of a window waited " + took + " ms for a slow disk.");
        WaitUi(() => service.Notifications.Any(item => item.Message == "Injected full disk"),
            "the notification of a failed write after the close");
        using var shutdown = new CancellationTokenSource();
        bool written = false;
        Action write = () => { Thread.Sleep(300); written = true; };
        var stopped = new EmbeddedVideoPlayer(OwnInputs().SelectedVideoInput, true, shutdown.Token,
            () => new FakeVideoPipeline());
        queue.Invoke(stopped, new object[] { write, null });
        shutdown.Cancel();
        Check(stopped.IsDisposed && written, "The plugin stop did not wait for the geo snapshot files.");
    });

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
            // After the Save, a real receiver starts, so the address has no host and opens no port.
            foreach (var input in config.VideoInputs) { input.Url = "rtsp://save-" + playing + ".invalid/" + input.Name; }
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
