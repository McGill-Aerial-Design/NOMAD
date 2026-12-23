// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Runtime.CompilerServices;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;

using NOMAD.MissionPlanner;
using Label = System.Windows.Controls.TextBlock;
using Button = System.Windows.Controls.Button;

internal static partial class VideoLifetimeTests
{
    [System.Runtime.InteropServices.DllImport("user32.dll")]
    private static extern IntPtr GetThreadDpiAwarenessContext();
    [System.Runtime.InteropServices.DllImport("user32.dll")]
    private static extern bool AreDpiAwarenessContextsEqual(IntPtr first, IntPtr second);

    private static void WpfVideoActions()
    {
        IntPtr hostDpi = GetThreadDpiAwarenessContext();
        var pipeline = new FakeVideoPipeline();
        using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new Point(-2000, -2000), ClientSize = new Size(900, 600) })
        using (var player = new EmbeddedVideoPlayer(new VideoInputProfile { Name = "WPF actions", Url = "udp://@:5600" },
            true, CancellationToken.None, () => pipeline, createTracker: (token, mode) => new FakeVisualTracker()))
        {
            form.Controls.Add(WpfUi.Host(player)); form.Show(); Application.DoEvents();
            Check(AreDpiAwarenessContextsEqual(hostDpi, GetThreadDpiAwarenessContext()),
                "Loading the WPF player changed the Mission Planner host's DPI mode");
            var play = FindVideoButton(player, "Play");
            Check(play.Focusable && System.Windows.Input.KeyboardNavigation.GetIsTabStop(play),
                "The WPF playback action is absent from keyboard navigation");
            ClickVideoButton(play);
            Wait(pipeline.ReadEntered, "WPF Play reaches the existing video owner");
            pipeline.Frames.Add(new Bitmap(12, 8));
            WaitUi(() => { Tick(player); return player.DisplayedVideoFrame?.Image.Width == 12; }, "WPF playback frame");
            Check(pipeline.Starts == 1 && player.SubmittedTrackingCommands == 0,
                "WPF Play started duplicate capture or moved the gimbal");
            ClickVideoButton(FindVideoButton(player, "Stop"));
            WaitUi(() => { Tick(player); return player.DisplayedVideoFrame == null; }, "WPF Stop releases displayed pixels");
            CheckClean(pipeline);
            ClickVideoButton(FindVideoButton(player, "Full screen"));
            Check(WpfUi.OwnerForm(player.VideoControls) == GetField<Form>(player, "_fullscreenForm"),
                "The WPF controls remained in the hidden original viewport");
            var source = System.Windows.PresentationSource.FromVisual(player.VideoControls);
            player.VideoControls.RaiseEvent(new System.Windows.Input.KeyEventArgs(
                System.Windows.Input.Keyboard.PrimaryDevice, source, Environment.TickCount, System.Windows.Input.Key.Escape)
                { RoutedEvent = System.Windows.Input.Keyboard.PreviewKeyDownEvent });
            Check(GetField<Form>(player, "_fullscreenForm") == null && WpfUi.OwnerForm(player.VideoControls) == form,
                "Escape from a WPF control did not restore the embedded video page");
            // The toolbar must grow with the airframe bar, or its wrapped hint pushes the buttons off.
            form.ClientSize = new Size(480, 600); Application.DoEvents();
            var controls = player.VideoControls;
            controls.AirframeHint.Text = string.Join(" ", Enumerable.Repeat("Learning the airframe mask.", 12));
            controls.AirframeBar.Visibility = System.Windows.Visibility.Visible;
            WaitUi(() =>
            {
                controls.UpdateLayout();
                var button = controls.AirframeCancelButton;
                double bottom = button.TranslatePoint(new System.Windows.Point(0, button.ActualHeight), controls).Y;
                return button.ActualHeight > 0 && bottom <= controls.ActualHeight + .5;
            }, "toolbar host grows to show the wrapped airframe bar");
        }

    }

    private static void PlaybackControlsAttached()
    {
        using (var player = new EmbeddedVideoPlayer(
            new VideoInputProfile { Name = "Test input", Url = "rtsp://video.invalid/stream" }, true,
            CancellationToken.None, () => new FakeVideoPipeline()))
        {
            Check(FindVideoButton(player, "Fly with keyboard and mouse") == null &&
                typeof(EmbeddedVideoPlayer).GetField("_flyButton", BindingFlags.Instance | BindingFlags.NonPublic) == null,
                "Removed flight control is present in the player");
            Check(FindVideoButton(player, "Stop") == null, "Stopped player shows a separate Stop control");
            foreach (var label in new[] { "Play", "Full screen", "Take snapshot" })
            {
                var button = FindVideoButton(player, label);
                Check(button != null && button.Parent != null && button.Visibility == System.Windows.Visibility.Visible,
                    $"Playback control {label} is not visible in the player");
                Check(!string.IsNullOrWhiteSpace(button.ToolTip as string),
                    $"Playback control {label} has no explanatory tooltip");
            }
            Check(!player.VisionOptions.IsOpen, "Occasional video tools clutter the default toolbar");
            var footer = GetField<VideoStatusView>(player, "_statusView");
            var root = GetField<System.Windows.Controls.DockPanel>(player, "_root");
            for (int index = 0; index < 2; index++)
            {
                player.ToggleFullscreen();
                var fullscreen = GetField<Form>(player, "_fullscreenForm");
                Check(WpfUi.OwnerForm(player.VideoControls) == fullscreen && WpfUi.OwnerForm(footer) == fullscreen &&
                    System.Windows.PresentationSource.FromVisual(GetField<Label>(player, "_lblStatus")) != null &&
                    System.Windows.PresentationSource.FromVisual(GetField<Label>(player, "_lblVisionStatus")) != null &&
                    GetField<Button>(player, "_trackButton").IsVisible,
                    "Fullscreen hid playback, tracking controls or live warnings");
                if (index == 0) { player.ToggleFullscreen(); }
                else { fullscreen.Close(); }
                Check(ReferenceEquals(player.Child, root) && root.Children.Contains(player.VideoControls) &&
                    root.Children.Contains(footer) && GetField<Form>(player, "_fullscreenForm") == null,
                    "Leaving fullscreen lost the player controls");
            }
            player.Measure(new System.Windows.Size(380, 600));
            player.Arrange(new System.Windows.Rect(0, 0, 380, 600));
            player.UpdateLayout();
            Check(player.VideoControls.ActualHeight > 45 && player.VideoControls.ActualHeight < 600,
                "Narrow video toolbar failed to wrap its controls into available width");
            player.ToggleFullscreen();
            var closing = GetField<Form>(player, "_fullscreenForm");
            player.Dispose();
            Check(closing.IsDisposed && ReferenceEquals(player.Child, root) && root.Children.Contains(footer),
                "Disposing an actively fullscreen player leaked its window or lost its toolbar or footer");
            Check(System.Windows.Application.Current == null,
                "The plugin created a WPF Application instead of using the host message loop");
        }
    }

    private static void VideoStatusFooterLayout()
    {
        using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new Point(-2000, -2000), ClientSize = new Size(1600, 700) })
        using (var player = new EmbeddedVideoPlayer(new VideoInputProfile { Name = "Footer", Url = "udp://@:5600" },
            true, CancellationToken.None, () => throw new InvalidOperationException("A layout test must not start video.")))
        {
            form.Controls.Add(WpfUi.Host(player)); form.Show(); Application.DoEvents();
            var playback = GetField<Label>(player, "_lblStatus");
            var tracking = GetField<Label>(player, "_lblVisionStatus");
            var view = GetField<VideoStatusView>(player, "_statusView");
            Check(playback.Parent == tracking.Parent && GetField<System.Windows.Controls.DockPanel>(player, "_root")
                .Children.Contains(view) && System.Windows.Controls.DockPanel.GetDock(view) == System.Windows.Controls.Dock.Bottom,
                "Playback and tracking do not share one bottom footer");
            Check(playback.Text == "Ready - Click Play" && tracking.Text.Contains("calibration"),
                "The idle footer lost playback readiness or tracking calibration guidance");
            double normalFont = playback.FontSize;
            string trackingGuidance = tracking.Text;
            foreach (int width in new[] { 1600, 800, 380 })
            {
                form.ClientSize = new Size(width, 700);
                foreach (bool warning in new[] { false, true })
                {
                    playback.Text = warning ? "Error: Media worker stopped (a depth, detection or tracking " +
                        "call took longer than its time budget). Start the video again." : "Ready - Click Play";
                    tracking.Text = warning ? MediaWire.VisualCppRequired : trackingGuidance;
                    playback.FontSize = tracking.FontSize = warning ? 24 : normalFont;
                    Application.DoEvents(); player.UpdateLayout();
                    var footer = Bounds(view, player);
                    var video = Bounds(GetField<VideoSurface>(player, "_surface"), player);
                    Check(Math.Abs(footer.Bottom - player.ActualHeight) < .5 && video.Bottom <= footer.Top + .5 &&
                        footer.Top >= Bounds(player.VideoControls, player).Bottom - .5,
                        "The status footer overlaps video or controls at width " + width);
                    var playbackBounds = playback.TransformToAncestor(view).TransformBounds(new System.Windows.Rect(playback.RenderSize));
                    var trackingBounds = tracking.TransformToAncestor(view).TransformBounds(new System.Windows.Rect(tracking.RenderSize));
                    Check(playback.Visibility == System.Windows.Visibility.Visible && tracking.Visibility == System.Windows.Visibility.Visible &&
                        !playbackBounds.IntersectsWith(trackingBounds),
                        "Status messages overlap or disappear at width " + width);
                    foreach (var label in new[] { playback, tracking })
                    {
                        var bounds = label.TransformToAncestor(view).TransformBounds(new System.Windows.Rect(label.RenderSize));
                        Check(new System.Windows.Rect(view.RenderSize).Contains(bounds) && label.ActualHeight >= label.DesiredSize.Height,
                            System.Windows.Automation.AutomationProperties.GetName(label) + " is clipped at width " + width);
                    }
                }
            }
        }
    }

    // Occasional tools open in an overlay sheet, so the video never moves when they open.
    private static void VideoOptionsSheet()
    {
        using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new Point(-2000, -2000), ClientSize = new Size(900, 600) })
        using (var player = new EmbeddedVideoPlayer(new VideoInputProfile { Name = "Sheet", Url = "udp://@:5600" },
            true, CancellationToken.None, () => new FakeVideoPipeline()))
        {
            form.Controls.Add(WpfUi.Host(player)); form.Show(); form.Activate(); Application.DoEvents();
            var video = GetField<VideoSurface>(player, "_surface");
            player.UpdateLayout();
            var before = Bounds(video, player);
            var more = FindVideoButton(player, "Video options");
            ClickVideoButton(more); Application.DoEvents();
            Check(player.VisionOptions.IsOpen, "More did not open the video options sheet");
            player.UpdateLayout();
            Check(Bounds(video, player) == before, "Opening the video options moved or resized the video");
            ClickVideoButton(more); Application.DoEvents();
            Check(!player.VisionOptions.IsOpen, "More did not close the video options sheet");
            foreach (var label in new[] { "Take snapshot", "Measure camera delay", "Tracking history", "Depth overlay" })
            { Check(FindVideoButton(player, label) != null, label + " is missing from the sheet"); }
        }
    }

    private static void VideoToggleButtonSizing()
    {
        using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new Point(-2000, -2000), ClientSize = new Size(900, 600) })
        using (var player = new EmbeddedVideoPlayer(new VideoInputProfile { Name = "Sizing", Url = "udp://@:5600" },
            true, CancellationToken.None, () => new FakeVideoPipeline()))
        {
            form.Controls.Add(WpfUi.Host(player)); form.Show(); Application.DoEvents();
            var button = GetField<Button>(player, "_detectButton");
            button.FontSize = 24;
            button.Content = "Detect on";
            player.UpdateLayout();
            Check(button.ActualWidth >= button.DesiredSize.Width - button.Margin.Left - button.Margin.Right &&
                button.ActualHeight >= button.DesiredSize.Height - button.Margin.Top - button.Margin.Bottom,
                "Detect on clipped or wrapped at enlarged font size");
            var tracking = GetField<Button>(player, "_trackButton");
            tracking.FontSize = 24;
            player.UpdateLayout();
            var fixedSize = tracking.RenderSize;
            foreach (string caption in new[] { "Start tracking", "Stop tracking", "Start tracking" })
            {
                player.VideoControls.TrackCaption.Text = caption;
                player.VideoControls.UpdateLayout();
                Check(tracking.RenderSize == fixedSize && player.VideoControls.TrackCaption.ActualWidth <= tracking.ActualWidth &&
                    player.VideoControls.TrackCaption.ActualHeight <= tracking.ActualHeight,
                    "Tracking toggle resized or clipped when its state changed");
            }
        }
    }

    private static void TrackingFailureFeedback()
    {
        using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new Point(-2000, -2000), Size = new Size(800, 600) })
        {
            var pipeline = new FakeVideoPipeline();
            using (var player = new EmbeddedVideoPlayer(new VideoInputProfile { Name = "Feedback", Url = OwnAddress(),
                TrackingCalibrated = true }, true, CancellationToken.None, () => pipeline,
                createTracker: (token, mode) => new FakeVisualTracker()))
            {
                form.Controls.Add(WpfUi.Host(player)); form.Show(); player.StartStream();
                Wait(pipeline.ReadEntered, "tracking refusal video");
                PlayerVisionFrame(player, pipeline, Color.Blue);
                Check(player.SelectRegion(new RectangleF(20, 20, 20, 20)), "Feedback target selection failed");
                PlayerVisionFrame(player, pipeline, Color.Blue);
                SentAngles(0);
                Check(!player.StartTracking(), "Tracking started without aircraft telemetry");
                var status = GetField<Label>(player, "_lblVisionStatus");
                Check(status.Text.Contains("fresh aircraft attitude and heartbeat"),
                    "Tracking refusal was hidden behind a generic target status");
                PlayerVisionFrame(player, pipeline, Color.Blue);
                Check(status.Text.Contains("fresh aircraft attitude and heartbeat"),
                    "The next visual sample erased the actionable tracking refusal");
            }
            CheckClean(pipeline);
        }
    }

    private static void StaleVideoDisplay()
    {
        var fake = new FakeVideoPipeline();
        using (var player = new EmbeddedVideoPlayer(new VideoInputProfile { Name = "Stall", Url = OwnAddress() },
            true, CancellationToken.None, () => fake, createTracker: (token, mode) => new FakeVisualTracker()))
        {
            player.StartStream(); Wait(fake.ReadEntered, "stalled player startup");
            fake.Frames.Add(new Bitmap(2, 2));
            WaitUi(() => { Tick(player); return player.DisplayedVideoFrame != null; }, "initial player image");
            var image = player.DisplayedVideoFrame.Image;
            var status = GetField<Label>(player, "_lblStatus");
            Check(status.Foreground == WpfTheme.Success, "Fresh player frame was not shown as streaming");
            WaitUi(() => { Tick(player); return status.Text.Contains("stale"); }, "stale player warning");
            Tick(player);
            Check(status.Foreground == WpfTheme.Warning && ReferenceEquals(player.DisplayedVideoFrame.Image, image),
                "Silent player stayed healthy or discarded its last frame context");
            fake.Frames.Add(new Bitmap(3, 3));
            WaitUi(() => { Tick(player); return player.DisplayedVideoFrame.Image.Width == 3; }, "fresh player recovery");
            Check(status.Foreground == WpfTheme.Success && fake.Starts == 1,
                "Fresh player frame did not restore streaming without a restart");
            CheckDisposed(image);
        }
        CheckClean(fake);

        fake = new FakeVideoPipeline();
        using (var hud = new PictureBox())
        using (var foreign = new Bitmap(4, 4))
        {
            int clears = 0;
            using (var video = new HudVideoPlayer(hud, frame =>
                { if (frame == null) { clears++; } hud.Image = frame; }, () => hud.Image, () => fake))
            {
                video.Start("fake"); Wait(fake.ReadEntered, "stalled HUD startup");
                fake.Frames.Add(new Bitmap(2, 2));
                WaitUi(() => { Tick(video); return hud.Image != null; }, "initial HUD image");
                var image = hud.Image;
                WaitUi(() => { Tick(video); return hud.Image == null; }, "stale HUD clearing");
                Tick(video);
                Check(clears == 1 && video.IsActive, "Silent HUD repeatedly cleared or stopped capture");
                CheckDisposed((Bitmap)image);
                fake.Frames.Add(new Bitmap(3, 3));
                WaitUi(() => { Tick(video); return hud.Image != null; }, "fresh HUD recovery");
                Check(hud.Image.Width == 3 && fake.Starts == 1, "HUD did not recover without restarting capture");
                image = hud.Image;
                hud.Image = foreign;
                WaitUi(() =>
                {
                    Tick(video);
                    return GetField<VideoFrame>(video, "_displayedVideoFrame") == null;
                }, "foreign HUD ownership after silence");
                Check(ReferenceEquals(hud.Image, foreign) && clears == 1, "Stale HUD cleared another owner's image");
                CheckDisposed((Bitmap)image);
            }
        }
        CheckClean(fake);
    }

    private static void SnapshotFilesAndFailure()
    {
        string directory = Path.Combine(Path.GetTempPath(), "NOMAD-Snapshot-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(directory);
        try
        {
            using (var player = new EmbeddedVideoPlayer(
                new VideoInputProfile { Name = "Snapshot", Url = "udp://@:5600" }, true,
                CancellationToken.None, () => throw new InvalidOperationException("Snapshot test must not start video.")))
            {
                var source = new Bitmap(2, 2);
                SetField(player, "_displayedVideoFrame", new VideoFrame(source, null, 1, 1, System.Diagnostics.Stopwatch.GetTimestamp(),
                    DateTime.UtcNow, ""));
                source.SetPixel(0, 0, Color.Red);
                string first = SaveSnapshot(player, directory);
                source.SetPixel(0, 0, Color.Blue);
                string second = SaveSnapshot(player, directory);
                Check(first != null && second != null && first != second && Directory.GetFiles(directory).Length == 2,
                    "Repeated snapshots reused a filename or did not create two files");
                using (var red = new Bitmap(first))
                using (var blue = new Bitmap(second))
                {
                    Check(red.RawFormat.Guid == System.Drawing.Imaging.ImageFormat.Png.Guid &&
                        blue.RawFormat.Guid == System.Drawing.Imaging.ImageFormat.Png.Guid &&
                        red.GetPixel(0, 0).ToArgb() == Color.Red.ToArgb() &&
                        blue.GetPixel(0, 0).ToArgb() == Color.Blue.ToArgb(),
                        "Snapshot files did not preserve each capture as a PNG");
                }
                bool rejected = false;
                try { EmbeddedVideoPlayer.WriteSnapshot(source, first); }
                catch (IOException) { rejected = true; }
                using (var unchanged = new Bitmap(first))
                {
                    Check(rejected && unchanged.GetPixel(0, 0).ToArgb() == Color.Red.ToArgb(),
                        "A snapshot collision overwrote or removed an existing capture");
                }
                Check(SaveSnapshot(player, first) == null && GetField<Label>(player, "_lblStatus").Foreground == WpfTheme.Error &&
                    GetField<Label>(player, "_lblStatus").Text.Contains("could not be saved") &&
                    source.GetPixel(0, 0).ToArgb() == Color.Blue.ToArgb() && Directory.GetFiles(directory).Length == 2,
                    "A failed snapshot escaped, claimed success, changed files or disposed the displayed source");
                string previousDirectory = Environment.CurrentDirectory;
                try
                {
                    Environment.CurrentDirectory = directory;
                    Check(SaveSnapshot(player, "") == null && SaveSnapshot(player, ".") == null &&
                        GetField<Label>(player, "_lblStatus").Foreground == WpfTheme.Error &&
                        Directory.GetFiles(directory).Length == 2,
                        "An unavailable Desktop or relative destination wrote to the host working directory");
                }
                finally { Environment.CurrentDirectory = previousDirectory; }
            }
        }
        finally { Directory.Delete(directory, true); }
    }

    private static void DisabledButtonsKeepContrast()
    {
        int clicks = 0;
        foreach (var alignment in new[] { System.Windows.HorizontalAlignment.Left,
            System.Windows.HorizontalAlignment.Center, System.Windows.HorizontalAlignment.Right })
        {
            var button = WpfUi.Action("Track", () => clicks++);
            button.Resources.MergedDictionaries.Add(WpfTheme.Resources());
            button.HorizontalContentAlignment = alignment; button.IsEnabled = false;
            button.Margin = new System.Windows.Thickness(); button.Width = 180; button.Height = 32;
            button.Measure(new System.Windows.Size(180, 32));
            button.Arrange(new System.Windows.Rect(0, 0, 180, 32)); button.UpdateLayout();
            var image = new System.Windows.Media.Imaging.RenderTargetBitmap(180, 32, 96, 96,
                System.Windows.Media.PixelFormats.Pbgra32);
            image.Render(button);
            var pixels = new byte[180 * 32 * 4]; image.CopyPixels(pixels, 180 * 4, 0);
            int count = 0, totalX = 0;
            for (int y = 0; y < 32; y++)
            for (int x = 0; x < 180; x++)
            {
                int offset = (y * 180 + x) * 4;
                if (pixels[offset] >= 140 && pixels[offset + 1] >= 140 && pixels[offset + 2] >= 140)
                { count++; totalX += x; }
            }
            Check(count > 10, "Disabled button text disappeared into the dark theme");
            double center = totalX / (double)count;
            Check(alignment == System.Windows.HorizontalAlignment.Left ? center < 60 :
                alignment == System.Windows.HorizontalAlignment.Right ? center > 120 : center > 65 && center < 115,
                "Disabled themed button ignored text alignment");
            bool refused = false;
            try
            {
                var peer = new System.Windows.Automation.Peers.ButtonAutomationPeer(button);
                ((System.Windows.Automation.Provider.IInvokeProvider)peer.GetPattern(
                    System.Windows.Automation.Peers.PatternInterface.Invoke)).Invoke();
            }
            catch (System.Windows.Automation.ElementNotEnabledException) { refused = true; }
            Check(refused, "Disabled WPF action remained available to accessibility input");
        }
        Check(clicks == 0, "Readable disabled button became actionable");
    }

    private static Button FindVideoButton(EmbeddedVideoPlayer player, string label)
    {
        // Logical trees exist before layout; the More sheet is a popup whose tree exists while it is closed.
        foreach (var item in LogicalTree(player.VideoControls).Concat(LogicalTree(player.VisionOptions.Child)))
        {
            if (item is Button button && System.Windows.Automation.AutomationProperties.GetName(button) == label)
            { return button; }
        }
        return null;
    }

    private static System.Collections.Generic.IEnumerable<System.Windows.DependencyObject> LogicalTree(
        System.Windows.DependencyObject root)
    {
        yield return root;
        foreach (var child in System.Windows.LogicalTreeHelper.GetChildren(root).OfType<System.Windows.DependencyObject>())
        { foreach (var item in LogicalTree(child)) { yield return item; } }
    }

    private static System.Collections.Generic.IEnumerable<System.Windows.DependencyObject> WpfTree(System.Windows.DependencyObject root)
    {
        yield return root;
        for (int index = 0; index < System.Windows.Media.VisualTreeHelper.GetChildrenCount(root); index++)
        {
            foreach (var child in WpfTree(System.Windows.Media.VisualTreeHelper.GetChild(root, index)))
            { yield return child; }
        }
    }

    private static void ClickVideoButton(Button button)
    {
        Check(button != null && button.IsEnabled, "The requested WPF action is unavailable");
        var peer = new System.Windows.Automation.Peers.ButtonAutomationPeer(button);
        var invoke = (System.Windows.Automation.Provider.IInvokeProvider)
            peer.GetPattern(System.Windows.Automation.Peers.PatternInterface.Invoke);
        invoke.Invoke();
        button.Dispatcher.Invoke(System.Windows.Threading.DispatcherPriority.ApplicationIdle, new Action(() => { }));
    }

    // Draws one player paint method (for example PaintOverlays) on a detached surface of the given size.
    private static Bitmap RenderVideo(EmbeddedVideoPlayer player, string method, Size size)
    {
        var surface = new VideoSurface(player);
        surface.Measure(new System.Windows.Size(size.Width, size.Height));
        surface.Arrange(new System.Windows.Rect(0, 0, size.Width, size.Height));
        var visual = new System.Windows.Media.DrawingVisual();
        using (var graphics = visual.RenderOpen())
        {
            typeof(EmbeddedVideoPlayer).GetMethod(method, BindingFlags.Instance | BindingFlags.NonPublic |
                BindingFlags.Public).Invoke(player, new object[] { surface, graphics });
        }
        var target = new System.Windows.Media.Imaging.RenderTargetBitmap(size.Width, size.Height, 96, 96,
            System.Windows.Media.PixelFormats.Pbgra32);
        target.Render(visual);
        var bitmap = new Bitmap(size.Width, size.Height, System.Drawing.Imaging.PixelFormat.Format32bppPArgb);
        var bits = bitmap.LockBits(new Rectangle(Point.Empty, size), System.Drawing.Imaging.ImageLockMode.WriteOnly,
            System.Drawing.Imaging.PixelFormat.Format32bppPArgb);
        try { target.CopyPixels(System.Windows.Int32Rect.Empty, bits.Scan0, bits.Stride * size.Height, bits.Stride); }
        finally { bitmap.UnlockBits(bits); }
        return bitmap;
    }

    private static System.Windows.Rect Bounds(System.Windows.FrameworkElement element, System.Windows.Media.Visual ancestor) =>
        element.TransformToAncestor(ancestor).TransformBounds(new System.Windows.Rect(element.RenderSize));

    private static T GetField<T>(object owner, string name)
    {
        return (T)owner.GetType().GetField(name, BindingFlags.Instance | BindingFlags.NonPublic).GetValue(owner);
    }

    private static void SetField(object owner, string name, object value)
    {
        owner.GetType().GetField(name, BindingFlags.Instance | BindingFlags.NonPublic).SetValue(owner, value);
    }

    private static void Tick(object owner)
    {
        owner.GetType().GetMethod("OnFrameTick", BindingFlags.Instance | BindingFlags.NonPublic)
            .Invoke(owner, new object[] { null, EventArgs.Empty });
    }

    private static void ViewReopenAndShutdown()
    {
        using (var shutdown = new CancellationTokenSource())
        {
            var first = new FakeVideoPipeline();
            var config = VideoConfig();
            config.VideoInputs.Add(new VideoInputProfile { Name = "Replacement", Url = "rtsp://replacement.invalid/live" });
            var oldView = new NOMADVideoView(config, shutdown.Token, () => first);
            var oldPlayer = GetField<VideoInputPlayer>(oldView, "_videoHost").Player;
            oldPlayer.StartStream();
            Wait(first.ReadEntered, "first view stream");
            var oldSession = GetField<VideoSession>(oldPlayer, "_session");
            long oldGeneration = oldSession.Generation;
            oldView.Dispose();
            CheckClean(first);
            Check(!GetField<System.Windows.Forms.Timer>(oldPlayer, "_frameTimer").Enabled, "Old timer remains enabled");
            var second = new FakeVideoPipeline();
            config.SelectedVideoInputName = "Replacement";
            using (var view = new NOMADVideoView(config, shutdown.Token, () => second))
            {
                var player = GetField<VideoInputPlayer>(view, "_videoHost").Player;
                player.StartStream();
                Wait(second.ReadEntered, "reopened stream");
                Check(second.Pipeline.Contains("replacement.invalid/live"), "Reopened video retained the previous selected source.");
                var stale = new Bitmap(1, 1);
                oldSession.PublishFrame(oldGeneration, stale);
                CheckDisposed(stale);
                shutdown.Cancel();
                CheckClean(first);
                CheckClean(second);
                Check(!GetField<System.Windows.Forms.Timer>(player, "_frameTimer").Enabled, "Shutdown retained timer");
                player.StartStream();
                Check(second.Starts == 1, "Shutdown view restarted");
            }
        }
    }

    // Reports the UI-thread cost of showing one 1920x1080 frame: the frame tick plus the WPF layout and render pass
    // it queues. WPF rasterizes on its render thread, which this does not measure.
    private static void FrameDisplayCost()
    {
        var fake = new FakeVideoPipeline();
        using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new Point(-2000, -2000), ClientSize = new Size(1280, 720) })
        using (var player = new EmbeddedVideoPlayer(new VideoInputProfile { Name = "Cost", Url = "udp://@:5600" },
            false, CancellationToken.None, () => fake))
        {
            form.Controls.Add(WpfUi.Host(player)); form.Show(); Wait(fake.ReadEntered, "display cost video");
            var session = GetField<VideoSession>(player, "_session");
            WaitStreaming(session);
            var clock = new System.Diagnostics.Stopwatch();
            int renders = 0;
            EventHandler counted = (sender, args) => renders++;
            System.Windows.Media.CompositionTarget.Rendering += counted;
            for (int index = 0; index < 70; index++)
            {
                session.PublishFrame(session.Generation,
                    new Bitmap(1920, 1080, System.Drawing.Imaging.PixelFormat.Format32bppArgb));
                if (index == 10) { clock.Reset(); }
                // The tick, then the WPF layout and render pass that it queued on this thread.
                clock.Start(); Tick(player);
                player.Dispatcher.Invoke(new Action(() => { }), System.Windows.Threading.DispatcherPriority.Render);
                clock.Stop();
            }
            System.Windows.Media.CompositionTarget.Rendering -= counted;
            var surface = GetField<VideoSurface>(player, "_surface");
            Check(player.DisplayedVideoFrame?.Image.Width == 1920, "Display cost frames were not shown");
            Console.WriteLine("Frame display cost 1920x1080: " +
                (clock.Elapsed.TotalMilliseconds / 60).ToString("0.00") + " ms per frame (UI thread), render passes " +
                renders + ", viewport " + surface.Viewport);
        }
        CheckClean(fake);
    }

    // The shared receiver starts to read before its viewers change to Streaming, and a session drops a frame that comes
    // before that. ReadEntered alone does not show that PublishFrame is accepted.
    private static void WaitStreaming(VideoSession session) =>
        Check(SpinWait.SpinUntil(() => session.State == VideoState.Streaming, TimeSpan.FromSeconds(10)),
            "The session did not start to stream: " + session.State);

    // Frame pixels fill the image rectangle and not the letterbox; a same-size frame reuses the bitmap; Stop clears.
    private static void FramePixelsReachSurface()
    {
        var fake = new FakeVideoPipeline();
        // A real tracker starts the media worker, and Stop then waits for that start. This case does not track.
        using (var player = new EmbeddedVideoPlayer(new VideoInputProfile { Name = "Pixels", Url = OwnAddress() },
            true, CancellationToken.None, () => fake, createTracker: (token, mode) => new FakeVisualTracker()))
        {
            player.StartStream(); Wait(fake.ReadEntered, "pixel video");
            var session = GetField<VideoSession>(player, "_session");
            WaitStreaming(session);
            var size = new Size(200, 100);
            Func<Color, bool> shows = color =>
            {
                session.PublishFrame(session.Generation, SolidVideoImage(color)); Tick(player);
                using (var image = RenderVideo(player, "RenderVideo", size))
                {
                    var inside = image.GetPixel(120, 70);
                    var letterbox = image.GetPixel(5, 50);
                    return inside.R == color.R && inside.G == color.G && inside.B == color.B &&
                        letterbox.R + letterbox.G + letterbox.B == 0;
                }
            };
            Check(shows(Color.Red), "The first frame did not fill only its image rectangle");
            var bitmap = GetField<object>(player, "_frameBitmap");
            Check(shows(Color.Blue) && ReferenceEquals(bitmap, GetField<object>(player, "_frameBitmap")),
                "A same-size frame was not shown in the reused display bitmap");
            player.StopStream();
            using (var image = RenderVideo(player, "RenderVideo", size))
            {
                var inside = image.GetPixel(120, 70);
                Check(inside.R + inside.G + inside.B == 0, "Stopped video still showed its last frame");
            }
        }
        CheckClean(fake);
    }

    private static void HandleRecreation()
    {
        var fake = new FakeVideoPipeline();
        using (var player = new EmbeddedVideoPlayer(
            new VideoInputProfile { Name = "Test input", Url = "rtsp://video.invalid/stream" }, false, CancellationToken.None, () => fake))
        {
            var host = WpfUi.Host(player);
            var handle = host.Handle;
            Wait(fake.ReadEntered, "automatic start");
            host.GetType().GetMethod("RecreateHandle", BindingFlags.Instance | BindingFlags.NonPublic)
                .Invoke(host, null);
            Check(fake.Starts == 1, "Handle recreation started a duplicate pipeline");
            var session = GetField<VideoSession>(player, "_session");
            WaitStreaming(session);
            var frame = new Bitmap(2, 2);
            session.PublishFrame(session.Generation, frame);
            Tick(player);
            Check(ReferenceEquals(GetField<Bitmap>(player, "_displayFrame"), frame), "Frame was not displayed");
            player.Dispose();
            CheckDisposed(frame);
            CheckClean(fake);
            Check(handle != IntPtr.Zero, "Test did not create a host handle");
            host.Dispose();
        }
    }

    private static void HudAndPluginShutdown()
    {
        var first = new FakeVideoPipeline();
        using (var hud = new PictureBox())
        using (var video = new HudVideoPlayer(hud, frame => hud.Image = frame, () => hud.Image, () => first))
        {
            video.Start("fake");
            video.Start("duplicate");
            Wait(first.ReadEntered, "HUD stream");
            Check(first.Starts == 1, "HUD duplicated startup");
            hud.Dispose();
            CheckClean(first);
            Check(!GetField<System.Windows.Forms.Timer>(video, "_timer").Enabled, "Disposed HUD retained timer");
        }
        CheckPluginExit();
    }

    private static void CheckPluginExit()
    {
        var fake = new FakeVideoPipeline();
        using (var shutdown = new CancellationTokenSource())
        using (var hud = new PictureBox())
        using (var video = new HudVideoPlayer(hud, frame => hud.Image = frame, () => hud.Image, () => fake))
        {
            var plugin = new NOMADPlugin();
            SetField(plugin, "_videoShutdown", shutdown);
            SetField(plugin, "_hudVideo", video);
            var menu = new ToolStripMenuItem("video");
            bool menuDisposed = false;
            menu.Disposed += (sender, e) => menuDisposed = true;
            var handler = (EventHandler)Delegate.CreateDelegate(typeof(EventHandler), plugin,
                "OnHudVideoMenuClicked");
            menu.Click += handler;
            SetField(plugin, "_hudVideoMenuItem", menu);
            video.Start("fake");
            Wait(fake.ReadEntered, "plugin HUD stream");
            var session = GetField<VideoSession>(video, "_session");
            var frame = new Bitmap(2, 2);
            session.PublishFrame(session.Generation, frame);
            Tick(video);
            Check(ReferenceEquals(hud.Image, frame), "HUD did not display owned frame");
            plugin.Exit();
            plugin.Exit();
            Check(!AudioAlerts.Enabled && !AudioAlerts.SpeechEnabled && !AudioAlerts.AltitudeCalloutsEnabled,
                "Plugin exit retained audio admission");
            Check(shutdown.IsCancellationRequested, "Plugin exit did not propagate shutdown");
            CheckClean(fake);
            Check(hud.Image == null, "Plugin exit retained HUD image");
            CheckDisposed(frame);
            Check(!video.IsActive, "Plugin exit left HUD running");
            Check(menuDisposed, "Plugin exit retained its video menu subscription");
        }
        MediaWorkerHost.RequestStart();
    }

    private static void DisposedSubscriptions()
    {
        using (var shutdown = new CancellationTokenSource())
        using (var hud = new PictureBox())
        {
            var view = CreateDisposedView(shutdown.Token);
            var video = CreateDisposedHudVideo(hud);
            WaitUi(() =>
            {
                GC.Collect(); GC.WaitForPendingFinalizers(); GC.Collect();
                return !view.IsAlive && !video.IsAlive;
            }, "disposed view continuations and subscriptions to release");
            Check(!view.IsAlive, "Shutdown subscription retained disposed video view");
            Check(!video.IsAlive, "HUD subscription retained disposed video owner");
            GC.KeepAlive(hud);
            GC.KeepAlive(shutdown);
        }
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static WeakReference CreateDisposedView(CancellationToken token)
    {
        var view = new NOMADVideoView(VideoConfig(), token, () => new FakeVideoPipeline());
        var weak = new WeakReference(GetField<VideoInputPlayer>(view, "_videoHost").Player);
        view.Dispose();
        return weak;
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static WeakReference CreateDisposedHudVideo(PictureBox hud)
    {
        var video = new HudVideoPlayer(hud, frame => hud.Image = frame, () => hud.Image, () => new FakeVideoPipeline());
        var weak = new WeakReference(video);
        video.Dispose();
        return weak;
    }

    private static void BackgroundShutdown()
    {
        var fake = new FakeVideoPipeline();
        using (var shutdown = new CancellationTokenSource())
        using (var player = new EmbeddedVideoPlayer(
            new VideoInputProfile { Name = "Test input", Url = "rtsp://video.invalid/stream" }, true, shutdown.Token, () => fake))
        {
            player.StartStream();
            Wait(fake.ReadEntered, "background shutdown stream");
            Wait(Task.Run(() => shutdown.Cancel()), "background cancellation without UI pumping");
            CheckClean(fake);
            Application.DoEvents();
            Check(player.IsDisposed, "UI did not release the shutdown view");
        }
    }

    private static void AlreadyCancelledShutdown()
    {
        foreach (bool disposeSource in new[] { false, true })
        {
            using (var shutdown = new CancellationTokenSource())
            {
                var token = shutdown.Token;
                shutdown.Cancel();
                if (disposeSource)
                {
                    shutdown.Dispose();
                }
                CheckCancelledView(token);
            }
        }
    }

    private static void CheckCancelledView(CancellationToken token)
    {
        int creates = 0;
        using (var player = new EmbeddedVideoPlayer(
            new VideoInputProfile { Name = "Test input", Url = "rtsp://video.invalid/stream" }, true, token, () =>
        {
            ++creates;
            return new FakeVideoPipeline();
        }))
        {
            player.StartStream();
            Check(creates == 0, "Cancelled plugin token allowed pipeline creation");
            Check(player.IsDisposed, "Cancelled plugin token retained view resources");
        }
    }
}
