// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Threading;
using System.Windows.Forms;
using NOMAD.MissionPlanner;

internal static partial class VideoLifetimeTests
{
    private static void TrackingSampleDisplayIndependence()
    {
        using (var peer = new TrackingPeer())
        using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new Point(-2000, -2000), Size = new Size(800, 600) })
        {
            var pipeline = new FakeVideoPipeline();
            var profile = new VideoInputProfile { Name = "Independent samples", Url = OwnAddress(),
                TrackingCalibrated = true };
            using (var player = new EmbeddedVideoPlayer(profile, true, CancellationToken.None, () => pipeline,
                peer.Config, createTracker: (token, mode) => new FakeVisualTracker()))
            {
                form.Controls.Add(WpfUi.Host(player)); form.Show(); player.StartStream();
                Wait(pipeline.ReadEntered, "independent sample source");
                SettleWindow(peer, player, pipeline);
                Check(player.SelectRegion(new RectangleF(40, 30, 20, 20)), "Independent sample selection failed");
                PlayerVisionFrame(player, pipeline, Color.Blue);
                var selected = player.DisplayedVideoFrame;
                CheckTrackingOutlineVisibility(player, true);
                var sample = new VideoTrackingSample(selected.Image.Size, selected.Sequence + 1, selected.Generation,
                    Stopwatch.GetTimestamp(), DateTime.UtcNow, selected.Region, selected.Motion);
                var session = GetField<VideoSession>(player, "_session");
                session.PublishVideoFrame(selected.Generation, new VideoFrame(SolidVideoImage(Color.Green),
                    Array.Empty<VideoDetection>(), selected.Sequence + 100, selected.Generation,
                    Stopwatch.GetTimestamp(), DateTime.UtcNow, ""));
                Tick(player);
                Check(player.RegionReady && player.DisplayedVideoFrame.Region == null && player.StartTracking(),
                    "New plain display pixels invalidated a verified tracking sample");
                CheckTrackingOutlineVisibility(player, true);
                typeof(EmbeddedVideoPlayer).GetMethod("UpdateVisionSample",
                    System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic)
                    .Invoke(player, new object[] { sample });
                Check(player.RegionReady && player.IsTracking &&
                    GetField<long>(player, "_latestSequence") == sample.Sequence,
                    "A newer tracking sample was compared with the newer display sequence");
                player.StopTracking();
                var wrongRevision = new VideoRegionResult(sample.Region.Revision + 1, VisualTrackingMode.Object,
                    new VisualTrackingResult(VisualTrackingState.Verified, "Wrong selection", sample.Region.Bounds,
                        sample.Region.AimPoint));
                foreach (var invalid in new[]
                {
                    new VideoTrackingSample(sample.ImageSize, sample.Sequence, sample.Generation,
                        Stopwatch.GetTimestamp() - Stopwatch.Frequency, DateTime.UtcNow, sample.Region),
                    new VideoTrackingSample(sample.ImageSize, sample.Sequence, sample.Generation - 1,
                        Stopwatch.GetTimestamp(), DateTime.UtcNow, sample.Region),
                    new VideoTrackingSample(new Size(200, 160), sample.Sequence, sample.Generation,
                        Stopwatch.GetTimestamp(), DateTime.UtcNow, sample.Region),
                    new VideoTrackingSample(sample.ImageSize, sample.Sequence, sample.Generation,
                        Stopwatch.GetTimestamp(), DateTime.UtcNow, wrongRevision),
                })
                {
                    SetField(player, "_latestTrackingSample", invalid);
                    CheckTrackingOutlineVisibility(player, false);
                }
                session.PublishVideoFrame(sample.Generation, new VideoFrame(SolidVideoImage(Color.Green),
                    Array.Empty<VideoDetection>(), sample.Sequence + 200, sample.Generation,
                    Stopwatch.GetTimestamp(), DateTime.UtcNow, "", sample.Region));
                Tick(player);
                CheckTrackingOutlineVisibility(player, true);
                var searching = new VideoRegionResult(sample.Region.Revision, VisualTrackingMode.Object,
                    new VisualTrackingResult(VisualTrackingState.Searching, "Searching"));
                session.PublishTrackingSample(sample.Generation, new VideoTrackingSample(sample.ImageSize,
                    sample.Sequence + 201, sample.Generation, Stopwatch.GetTimestamp(), DateTime.UtcNow, searching));
                Tick(player);
                Check(player.DisplayedVideoFrame.Region.Found && !player.RegionReady,
                    "A late Searching sample did not retire the displayed frame's older verified result");
                CheckTrackingOutlineVisibility(player, false);
                player.StopStream();
                CheckTrackingOutlineVisibility(player, false);
            }
        }
    }

    // A press keeps the target; fly follow blocks reselection; a double-click never selects; a drag selects.
    private static void SelectionKeepsTargetUntilRelease()
    {
        using (var peer = new TrackingPeer())
        using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new Point(-2000, -2000), Size = new Size(800, 600) })
        {
            foreach (var (name, value) in new[] { ("PRX1_TYPE", 2.0), ("AVOID_ENABLE", 2.0), ("GUID_TIMEOUT", .5) })
            { peer.Connection.MAV.param[name] = new MAVLink.MAVLinkParam(name, value, MAVLink.MAV_PARAM_TYPE.REAL32, null); }
            var pipeline = new FakeVideoPipeline();
            var profile = new VideoInputProfile { Name = "Selection flow", Url = OwnAddress(), TrackingCalibrated = true };
            using (var player = new EmbeddedVideoPlayer(profile, true, CancellationToken.None, () => pipeline,
                peer.Config, createTracker: (token, mode) => new FakeVisualTracker()))
            {
                form.Controls.Add(WpfUi.Host(player)); form.Show(); player.StartStream();
                Wait(pipeline.ReadEntered, "selection flow source");
                PlayerVisionFrame(player, pipeline, Color.Blue);
                Check(player.SelectRegion(new RectangleF(40, 30, 20, 20)), "Selection flow: first selection failed");
                PlayerVisionFrame(player, pipeline, Color.Blue);
                // The surface is the image size, so a surface point is an image pixel.
                var surface = new VideoSurface(player);
                surface.Measure(new System.Windows.Size(100, 80));
                surface.Arrange(new System.Windows.Rect(0, 0, 100, 80));
                var left = System.Windows.Input.MouseButton.Left;
                long Revision() => GetField<long>(player, "_regionRevision");
                long first = Revision();

                var follow = GetField<TargetFollowController>(player, "_flightFollow");
                peer.ReadyToFly();
                Check(follow.Start() == null, "Selection flow: fly follow did not start: " + follow.Status);
                SetField(player, "_flyFollowRevision", first);
                player.SelectionDown(surface, left, new Point(10, 10), 1);
                Check(follow.Active && player.SelectedRegion.HasValue,
                    "A press during fly follow stopped it or cleared the target: " + player.TrackingStatus);
                player.SelectionUp(surface, left, new Point(60, 60));
                var visionStatus = GetField<System.Windows.Controls.TextBlock>(player, "_lblVisionStatus");
                Check(follow.Active && Revision() == first && visionStatus.Text.Contains("Stop fly follow"),
                    "A drag during fly follow changed the target or gave no hint: " + visionStatus.Text);
                Check(ReferenceEquals(visionStatus.Foreground, WpfTheme.Warning) &&
                    ReferenceEquals(player.VideoControls.FlyFollowButton.Foreground, WpfTheme.Info),
                    "The hint is not in the warning colour or fly follow is not in the active colour");
                follow.Stop("test");
                Tick(player);
                Check(!visionStatus.Text.Contains("Stop fly follow"), "The fly follow hint stayed after fly follow " +
                    "stopped: " + visionStatus.Text);

                void WaitDoubleClickTime()
                {
                    var waited = Stopwatch.StartNew();
                    while (waited.ElapsedMilliseconds < SystemInformation.DoubleClickTime + 300)
                    { PlayerVisionFrame(player, pipeline, Color.Blue); Application.DoEvents(); Thread.Sleep(50); }
                }
                player.SelectionDown(surface, left, new Point(10, 10), 1);
                player.SelectionUp(surface, left, new Point(10, 10));
                WaitDoubleClickTime();
                long clicked = Revision();
                Check(clicked != first, "A single click did not select: " + player.TrackingStatus);
                PlayerVisionFrame(player, pipeline, Color.Blue);
                player.SelectionDown(surface, left, new Point(70, 50), 1);
                player.SelectionUp(surface, left, new Point(70, 50));
                player.SelectionDown(surface, left, new Point(70, 50), 2);
                player.SelectionUp(surface, left, new Point(70, 50));
                WaitDoubleClickTime();
                Check(Revision() == clicked && player.SelectedRegion.HasValue,
                    "A double-click selected a new target: " + player.TrackingStatus);

                PlayerVisionFrame(player, pipeline, Color.Blue);
                first = Revision();
                player.SelectionDown(surface, left, new Point(10, 10), 1);
                player.SelectionUp(surface, left, new Point(40, 40));
                Check(Revision() != first, "A drag without fly follow did not select: " + player.TrackingStatus);
                player.StopStream();
            }
        }
    }

    // A newer tracking sample gates the box; its geometry comes from the displayed frame's own result.
    private static void TrackingBoxMatchesDisplayedFrame()
    {
        using (var peer = new TrackingPeer())
        using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new Point(-2000, -2000), Size = new Size(800, 600) })
        {
            var pipeline = new FakeVideoPipeline();
            var profile = new VideoInputProfile { Name = "Box frame", Url = OwnAddress(), TrackingCalibrated = true };
            using (var player = new EmbeddedVideoPlayer(profile, true, CancellationToken.None, () => pipeline,
                peer.Config, createTracker: (token, mode) => new FakeVisualTracker()))
            {
                form.Controls.Add(WpfUi.Host(player)); form.Show(); player.StartStream();
                Wait(pipeline.ReadEntered, "box frame source");
                PlayerVisionFrame(player, pipeline, Color.Blue);
                Check(player.SelectRegion(new RectangleF(40, 30, 20, 20)), "Box frame selection failed");
                PlayerVisionFrame(player, pipeline, Color.Blue);
                var shown = player.DisplayedVideoFrame;
                Check(player.RegionReady && shown.Region != null, "Box frame: no verified region");
                var size = shown.Image.Size;
                VideoRegionResult At(RectangleF bounds) => new VideoRegionResult(shown.Region.Revision,
                    VisualTrackingMode.Object, new VisualTrackingResult(VisualTrackingState.Verified, "Box", bounds,
                        new PointF(bounds.X + bounds.Width / 2, bounds.Y + bounds.Height / 2)));
                var session = GetField<VideoSession>(player, "_session");
                session.PublishVideoFrame(shown.Generation, new VideoFrame(SolidVideoImage(Color.Black),
                    Array.Empty<VideoDetection>(), shown.Sequence + 100, shown.Generation, Stopwatch.GetTimestamp(),
                    DateTime.UtcNow, "", At(new RectangleF(5, 5, 20, 20))));
                Tick(player);
                SetField(player, "_latestTrackingSample", new VideoTrackingSample(size, shown.Sequence + 101,
                    shown.Generation, Stopwatch.GetTimestamp(), DateTime.UtcNow, At(new RectangleF(70, 50, 20, 20))));
                using (var bitmap = RenderVideo(player, "PaintOverlays", new Size(100, 80)))
                {
                    bool Yellow(int x0, int y0, int x1, int y1)
                    {
                        for (int y = y0; y < y1; y++)
                        for (int x = x0; x < x1; x++)
                        {
                            var color = bitmap.GetPixel(x, y);
                            if (color.R > 200 && color.G > 200 && color.B < 80) { return true; }
                        }
                        return false;
                    }
                    Check(Yellow(0, 0, 30, 30) && !Yellow(65, 45, 100, 80), "The tracking box was not drawn from " +
                        "the displayed frame's own region: frame at left " + Yellow(0, 0, 30, 30) + ", newer sample " +
                        "at right " + Yellow(65, 45, 100, 80));
                }
                player.StopStream();
            }
        }
    }

    // The depth tint is drawn only for a depth frame within 150 ms of the shown image.
    private static void DepthTintMatchesShownFrame()
    {
        using (var peer = new TrackingPeer())
        using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new Point(-2000, -2000), Size = new Size(800, 600) })
        {
            var pipeline = new FakeVideoPipeline();
            var profile = new VideoInputProfile { Name = "Depth tint", Url = OwnAddress(), TrackingCalibrated = true };
            using (var player = new EmbeddedVideoPlayer(profile, true, CancellationToken.None, () => pipeline,
                peer.Config, createTracker: (token, mode) => new FakeVisualTracker()))
            {
                form.Controls.Add(WpfUi.Host(player)); form.Show(); player.StartStream();
                Wait(pipeline.ReadEntered, "depth tint source");
                PlayerVisionFrame(player, pipeline, Color.Blue);
                var frame = player.DisplayedVideoFrame;
                // With Depth off and no selection: the overlay button is off, and Track says what blocks it.
                var track = GetField<System.Windows.Controls.Button>(player, "_trackButton");
                Check(!player.VideoControls.DepthMapButton.IsEnabled && !track.IsEnabled &&
                    (track.ToolTip as string ?? "").StartsWith("Click or drag on the video"),
                    "Disabled controls do not state why: depth overlay enabled " +
                    player.VideoControls.DepthMapButton.IsEnabled + ", Track tooltip " + track.ToolTip);
                using (var first = new NOMADForm())
                using (var second = new NOMADForm())
                { Check(ReferenceEquals(first.Font, second.Font), "Each NOMAD form made its own font"); }
                var grid = new float[MediaWorkerDepth.Columns * MediaWorkerDepth.Rows];
                for (int index = 0; index < grid.Length; index++) { grid[index] = index; }
                SetField(player, "_showDepthMap", true);
                bool Tinted(double olderSeconds)
                {
                    SetField(player, "_lastDepth", new VideoDepthSample(grid, null, frame.Image.Size, frame.Generation,
                        frame.ReceivedTicks - (long)(olderSeconds * Stopwatch.Frequency), null));
                    using (var bitmap = RenderVideo(player, "PaintDepthMap", new Size(100, 80)))
                    { return bitmap.GetPixel(50, 40).A > 0; }
                }
                Check(Tinted(0), "A depth frame of the shown image drew no tint");
                Check(!Tinted(.6), "A depth frame 0.6 s older than the shown image drew a tint");

                // Depth frames that always come too late: the status line and the button say why there is no tint.
                SetField(GetField<VideoSession>(player, "_session"), "_depthEnabled", true);
                void Call(string method, params object[] arguments) =>
                    typeof(EmbeddedVideoPlayer).GetMethod(method, Private).Invoke(player, arguments);
                (string Line, string Tip) DepthFrames(int count, double olderSeconds)
                {
                    for (int index = 0; index < count; index++)
                    {
                        Call("ApplyDepth", new VideoDepthSample(grid, null, frame.Image.Size, frame.Generation,
                            frame.ReceivedTicks - (long)(olderSeconds * Stopwatch.Frequency), null));
                    }
                    Call("UpdateVisionStatus");
                    return (GetField<System.Windows.Controls.TextBlock>(player, "_lblVisionStatus").Text,
                        (string)player.VideoControls.DepthMapButton.ToolTip);
                }
                const string slow = "Depth is 600 ms behind the video: too slow to show the overlay";
                var once = DepthFrames(2, .6);
                Check(!once.Line.Contains("too slow") && !once.Tip.Contains("too slow"),
                    "Two late depth frames already read as slow depth: " + once);
                var late = DepthFrames(1, .6);
                Check(late.Line.StartsWith(slow) && late.Tip.StartsWith(slow),
                    "Nothing says why there is no depth tint: " + late);
                var inTime = DepthFrames(1, .1);
                Check(!inTime.Line.Contains("too slow") && !inTime.Tip.Contains("too slow"),
                    "Depth comes in time again, and the text says: " + inTime);
                DepthFrames(3, .6);
                SetField(player, "_showDepthMap", false);
                var hidden = DepthFrames(0, 0);
                Check(!hidden.Line.Contains("too slow"), "The text stays after the overlay is hidden: " + hidden);
                SetField(GetField<VideoSession>(player, "_session"), "_depthEnabled", false);

                // The snapshot result stays readable over the next frames.
                string folder = System.IO.Path.Combine(System.IO.Path.GetTempPath(), "NOMAD-snapshot-" + Guid.NewGuid());
                System.IO.Directory.CreateDirectory(folder);
                try
                {
                    Check(SaveSnapshot(player, folder) != null, "The snapshot was not saved");
                    PlayerVisionFrame(player, pipeline, Color.Blue);
                    string status = GetField<System.Windows.Controls.TextBlock>(player, "_lblStatus").Text;
                    Check(status.StartsWith("Saved: "), "The next frame replaced the snapshot result: " + status);
                }
                finally { System.IO.Directory.Delete(folder, true); }
                player.StopStream();
            }
        }
    }

    // Overlay labels sit on a plate inside the image area, also for an anchor at the area's top or right edge.
    private static void OverlayLabelsStayInsideImage()
    {
        var area = new RectangleF(40, 20, 200, 150);
        var draw = typeof(EmbeddedVideoPlayer).GetMethod("DrawLabel",
            System.Reflection.BindingFlags.Static | System.Reflection.BindingFlags.NonPublic);
        var visual = new System.Windows.Media.DrawingVisual();
        using (var graphics = visual.RenderOpen())
        {
            foreach (var (x, y) in new[] { (area.Left, area.Top), (area.Right, area.Top + 40), (area.Left - 30, 0f) })
            {
                var plate = (System.Windows.Rect)draw.Invoke(null, new object[] { new VideoSurface(null), graphics,
                    "person 0.91 · tracked", System.Windows.Media.Brushes.Yellow, (double)x, (double)y, 0.0, 1.0, area });
                Check(plate.Top >= area.Top && plate.Left >= area.Left && plate.Right <= area.Right &&
                    plate.Bottom <= area.Bottom && plate.Width > 20, "An overlay label left the image area: " + plate);
            }
        }
        foreach (var (status, badge) in new[] { ("Following", "FOLLOWING"), ("Following: target 30 m", "FOLLOWING"),
            ("Following prediction: target hidden 1.0 of 4 s", "PREDICTING"),
            ("Follow holding: target not measured.", "HOLDING: target not measured"),
            ("Follow starting: waiting 2.1 s for ArduPilot to clear NOMAD's points",
                "STARTING: waiting 2.1 s for ArduPilot to clear NOMAD's points"),
            ("Holding position, yaw only: target is 12 m away, inside the 30 m standoff.", "HOLDING: inside standoff") })
        {
            Check(EmbeddedVideoPlayer.FollowBadge(status) == badge, "Fly follow badge for '" + status + "' is " +
                EmbeddedVideoPlayer.FollowBadge(status));
        }
        foreach (var (status, shown) in new[] { ("Follow holding: target not measured.", "Fly follow holding: target " +
            "not measured."), ("Follow stopped: x", "Fly follow stopped: x"), ("Fly follow stopped: y", "Fly follow " +
            "stopped: y"), ("Following: target 30 m", "Following: target 30 m") })
        {
            Check(EmbeddedVideoPlayer.FlyFollowText(status) == shown, "Fly follow status '" + status + "' shows as " +
                EmbeddedVideoPlayer.FlyFollowText(status));
        }
    }

    private static void CheckTrackingOutlineVisibility(EmbeddedVideoPlayer player, bool expected)
    {
        foreach (var size in new[] { new Size(100, 80), new Size(320, 240) })
        using (var bitmap = player.DisplayedVideoFrame == null ? new Bitmap(size.Width, size.Height)
            : RenderVideo(player, "PaintOverlays", size))
        {
            bool yellow = false;
            for (int y = 0; y < bitmap.Height && !yellow; y++)
            for (int x = 0; x < bitmap.Width && !yellow; x++)
            {
                var color = bitmap.GetPixel(x, y);
                yellow = color.R > 200 && color.G > 200 && color.B < 80;
            }
            Check(yellow == expected, "Tracking outline visibility did not match the latest verified sample: " + size +
                "; expected=" + expected + "; displayed region=" + player.DisplayedVideoFrame?.Region?.State);
        }
    }

    private sealed class FakeVisualTracker : IVisualTracker
    {
        internal volatile bool Found = true;
        internal volatile VisualTrackingState State = VisualTrackingState.Verified;
        internal PointF? AimPoint;
        internal VisualFrameContext LastContext;
        internal bool HoldUpdates;
        internal volatile int DelayMs;
        internal volatile Exception InitializeFault, UpdateFault, DisposeFault;
        internal readonly ManualResetEventSlim Disposing = new ManualResetEventSlim();
        internal volatile ManualResetEventSlim DisposeGate;
        internal readonly ManualResetEventSlim Entered = new ManualResetEventSlim();
        internal readonly ManualResetEventSlim Release = new ManualResetEventSlim();
        internal Bitmap InitializedImage;
        internal Color InitialColor;
        internal int Initializations, Updates, Disposals;
        private RectangleF _bounds;
        private readonly int _thread = Thread.CurrentThread.ManagedThreadId;
        public void Initialize(Bitmap frame, RectangleF bounds, CancellationToken token, VisualFrameContext context = default)
        {
            Check(Thread.CurrentThread.ManagedThreadId == _thread, "Tracker initialized outside its owner worker");
            token.ThrowIfCancellationRequested();
            if (InitializeFault != null) { throw InitializeFault; }
            Initializations++; InitializedImage = frame; InitialColor = frame.GetPixel(0, 0); _bounds = bounds;
        }
        public VisualTrackingResult Update(Bitmap frame, CancellationToken token, VisualFrameContext context = default)
        {
            Check(Thread.CurrentThread.ManagedThreadId == _thread, "Tracker updated outside its owner worker");
            Updates++; Entered.Set();
            if (HoldUpdates) { Wait(Release, "native visual update release"); }
            if (DelayMs > 0) { Thread.Sleep(DelayMs); }
            token.ThrowIfCancellationRequested();
            if (UpdateFault != null) { throw UpdateFault; }
            LastContext = context;
            var state = Found ? State : VisualTrackingState.Lost;
            return new VisualTrackingResult(state, state.ToString(),
                state == VisualTrackingState.Verified ? _bounds : (RectangleF?)null,
                state == VisualTrackingState.Verified ? AimPoint ?? new PointF(_bounds.X + _bounds.Width / 2,
                    _bounds.Y + _bounds.Height / 2) : (PointF?)null);
        }
        public void Dispose()
        {
            Check(Thread.CurrentThread.ManagedThreadId == _thread, "Tracker disposed outside its owner worker");
            Disposals++; Disposing.Set();
            if (DisposeGate != null) { Wait(DisposeGate, "tracker release"); }
            if (DisposeFault != null) { throw DisposeFault; }
        }
    }

    private const string TrackerFault = "Tracking stopped: the tracker failed. Select the target again.";
    private const string Refusal = "Cannot separate the selected object; drag a tighter outline around it.";

    // Each failure of the tracker, its release and the result handler names itself.
    private static void TrackerFailures()
    {
        var wrong = new List<string>();
        void Session(Action<FakeVisualTracker> prepare, Action<VideoSession, Func<VideoRegionResult>> test)
        {
            var pipeline = new FakeVideoPipeline();
            using (var session = new VideoSession(() => pipeline, createTracker: (token, mode) =>
                { var tracker = new FakeVisualTracker(); prepare?.Invoke(tracker); return tracker; }))
            {
                session.Start("fake");
                Check(SpinWait.SpinUntil(() => session.TrackerReady, 30000), "Tracker warmup did not complete");
                // Selects a region in one frame, and waits for its result in the next one. A selection is valid for 0.5 s, so
                // a slow computer needs more tries. The limit only ends a test that hangs.
                VideoRegionResult Select()
                {
                    var clock = Stopwatch.StartNew();
                    while (clock.ElapsedMilliseconds < 30000)
                    {
                        long revision;
                        pipeline.Frames.Add(SolidVideoImage(Color.Red));
                        using (var source = NextVideoFrame(session))
                        { revision = session.RequestRegion(source, new RectangleF(20, 20, 20, 20)); }
                        if (revision == 0) { continue; }
                        pipeline.Frames.Add(SolidVideoImage(Color.Blue));
                        VideoRegionResult region = null;
                        SpinWait.SpinUntil(() => (region = session.TakeTrackingSample()?.Region)?.Revision == revision ||
                            clock.ElapsedMilliseconds >= 30000);
                        if (region?.Status?.StartsWith("Selection expired") != true) { return region; }
                    }
                    return null;
                }
                test(session, Select);
            }
            CheckClean(pipeline);
        }
        void Status(string name, Action<FakeVisualTracker> prepare, string expected) => Session(prepare, (session, select) =>
        {
            string status = select()?.Status;
            if (status != expected || session.TrackerError != expected)
            { wrong.Add(name + " shows: " + status + " / " + session.TrackerError); }
        });
        Status("A refused region", tracker => tracker.InitializeFault = new SelectionRefusedException(Refusal), "Selection failed: " + Refusal);
        Status("A tracker that fails at its start", tracker => tracker.InitializeFault = new ArgumentException("GDI"), TrackerFault);
        Status("A tracker that fails on a frame", tracker => tracker.UpdateFault = new InvalidOperationException("GPU"), TrackerFault);
        bool healthy = false;
        Session(tracker =>
        {
            if (healthy) { return; }
            tracker.Found = false; tracker.DisposeFault = new System.IO.IOException("Release cause.");
        }, (session, select) =>
        {
            select();
            SpinWait.SpinUntil(() => session.TrackerError != null, 30000);
            healthy = true;
            if (session.TrackerError != "Tracking stopped: Release cause. Video continues.")
            { wrong.Add("A tracker that was not released shows: " + session.TrackerError); }
            Check(select()?.Found == true && session.TrackerError == null, "The next selection kept the old error: " + session.TrackerError);
        });
        var previous = NotificationService.Shared;
        using (var service = NotificationService.Shared = new NotificationService())
        {
            try
            {
                healthy = false;
                // The next target clears the text of the status bar, so a failed tracker needs a notification too.
                bool Shown(string title) => System.Linq.Enumerable.Any(service.Notifications, item => item.Title.StartsWith(title));
                Session(tracker => tracker.InitializeFault = new SelectionRefusedException(Refusal), (session, select) =>
                {
                    select();
                    if (Shown("Tracking failed")) { wrong.Add("A refused region gave a notification"); }
                });
                Session(tracker => tracker.UpdateFault = healthy ? null : new InvalidOperationException("New GPU cause"), (session, select) =>
                {
                    healthy = false; select();
                    healthy = true; select();
                    SpinWait.SpinUntil(() => Shown("Tracking failed"), 30000);
                    if (session.TrackerError != null || !Shown("Tracking failed"))
                    { wrong.Add("After the next target, nothing shows the failed tracker"); }
                });
                Session(null, (session, select) =>
                {
                    session.ResultPublished = () => throw new InvalidOperationException("Handler cause");
                    Check(select()?.Found == true && session.TrackerError == null, "A failed result handler stopped tracking");
                    SpinWait.SpinUntil(() => Shown("Video result"), 30000);
                    if (!System.Linq.Enumerable.Any(service.Notifications, item => item.Title.Contains("Video result") &&
                        item.Message == "Handler cause")) { wrong.Add("A failed result handler gave no notification"); }
                });
            }
            finally { NotificationService.Shared = previous; }
        }
        // The worker ends during the load of a tracker: the generic error of the call does not replace the real cause.
        foreach (bool handled in new[] { true, false })
        {
            var pipeline = new FakeVideoPipeline(); VideoSession session = null;
            using (session = new VideoSession(() => pipeline, createTracker: (token, mode) =>
            {
                if (handled) { typeof(VideoSession).GetMethod("OnMediaWorkerFailed", Private).Invoke(session, null); }
                throw new MediaWorkerException();
            }))
            {
                session.Start("fake");
                SpinWait.SpinUntil(() => session.AnalysisError != null && !session.TrackerLoading, 30000);
                string text = session.AnalysisError + " / " + session.TargetFault;
                if (!text.StartsWith(handled ? "Media worker stopped (" : "NOMAD media worker stopped;") ||
                    (handled && text.Contains("tracking was retired")))
                { wrong.Add("After the end of the worker in a load: " + text); }
            }
        }
        Check(wrong.Count == 0, string.Join(Environment.NewLine, wrong));
    }

    // The display lane refuses a detection that is larger than its image.
    private sealed class OversizeDetector : IVideoDetector
    {
        internal readonly ManualResetEventSlim Release = new ManualResetEventSlim();
        public string Identity => "oversize detector";
        public IReadOnlyList<VideoDetection> Detect(Bitmap frame, CancellationToken token) =>
            new[] { new VideoDetection(2, "car", .8f, new RectangleF(0, 0, frame.Width + 10, frame.Height)) };
        public void Dispose() => Release.Wait();
    }

    // An error of the display lane ends the stream with its cause, not with a picture that stands still. Fly follow gets the
    // cause at once: here the detector holds the end of the stream.
    private static void DisplayFailure()
    {
        var pipeline = new FakeVideoPipeline(); var detector = new OversizeDetector();
        using (var session = new VideoSession(() => pipeline, (path, token) => detector))
        {
            session.ConfigureDetection(true, ""); session.Start("fake");
            var clock = Stopwatch.StartNew();
            string fault;
            try
            {
                while ((fault = session.TargetFault) == null && clock.ElapsedMilliseconds < 15000)
                { pipeline.Frames.Add(SolidVideoImage(Color.Red)); Thread.Sleep(50); }
            }
            // The stream cannot end before this, so an earlier fault did not wait for the end.
            finally { detector.Release.Set(); }
            Check(fault != null, "Fly follow did not get the cause before the end of the stream");
            Wait(session.Completion, "the end of the stream");
            Check(session.State == VideoState.Stopped && session.Error == "Detection exceeds its image." &&
                session.TargetFault == "Tracking stopped: the video failed: Detection exceeds its image.",
                "A failed picture left the stream " + session.State + " with: " + session.Error + " / " + session.TargetFault);
        }
        CheckClean(pipeline);
    }

    // Depth that cannot get a media worker gives the reason of the last end, not the text for a bad model.
    private static void DepthWithoutWorker()
    {
        string cause = MediaWorkerHost.LastFailure;
        try
        {
            MediaWorkerHost.LastFailure = "a test cause";
            using (var session = new VideoSession(() => new FakeVideoPipeline()))
            {
                var type = typeof(VideoSession).GetNestedType("DepthWorker", System.Reflection.BindingFlags.NonPublic);
                object depth = Activator.CreateInstance(type, Private, null, new object[] { session, CancellationToken.None }, null);
                SetField(depth, "_revision", GetField<long>(session, "_depthRevision"));
                type.GetMethod("Fail", Private).Invoke(depth, new object[] { new MediaWorkerException() });
                Check(session.DepthStatus == "Depth off: the media worker stopped (a test cause)." &&
                    session.AnalysisError == session.DepthStatus, "Depth shows: " + session.DepthStatus);
            }
        }
        finally { MediaWorkerHost.LastFailure = cause; }
    }

    // What the operator reads in the status bar, and why fly follow stopped.
    private static void TrackerFailureInPlayer()
    {
        var wrong = new List<string>();
        var setpoints = new System.Collections.Concurrent.ConcurrentQueue<MAVLink.mavlink_set_position_target_local_ned_t>();
        using (var peer = new TrackingPeer())
        using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new Point(-2000, -2000), Size = new Size(800, 600) })
        {
            foreach (var (name, value) in new[] { ("PRX1_TYPE", 2.0), ("AVOID_ENABLE", 2.0), ("GUID_TIMEOUT", .5) })
            { peer.Connection.MAV.param[name] = new MAVLink.MAVLinkParam(name, value, MAVLink.MAV_PARAM_TYPE.REAL32, null); }
            // "prepare" gets each new tracker: a slow computer can need more than one selection.
            void Player(Action<FakeVisualTracker> prepare,
                Action<EmbeddedVideoPlayer, FakeVideoPipeline, List<FakeVisualTracker>, Func<string>> test)
            {
                var pipeline = new FakeVideoPipeline(); var trackers = new List<FakeVisualTracker>();
                var profile = new VideoInputProfile { Name = "Tracker failure", Url = OwnAddress(), TrackingCalibrated = true };
                using (var player = new EmbeddedVideoPlayer(profile, true, CancellationToken.None, () => pipeline, peer.Config,
                    createTracker: (token, mode) =>
                    { var tracker = new FakeVisualTracker(); prepare?.Invoke(tracker); trackers.Add(tracker); return tracker; }))
                {
                    form.Controls.Clear(); form.Controls.Add(WpfUi.Host(player)); form.Show(); player.StartStream();
                    Wait(pipeline.ReadEntered, "tracker failure source");
                    test(player, pipeline, trackers, () => GetField<System.Windows.Controls.TextBlock>(player, "_lblVisionStatus").Text);
                    player.StopStream();
                }
            }
            // A selection and its frame are valid for 0.5 s. The limit only ends a test that hangs.
            void Select(EmbeddedVideoPlayer player, FakeVideoPipeline pipeline, Func<bool> done)
            {
                var clock = Stopwatch.StartNew();
                while (clock.ElapsedMilliseconds < 30000)
                {
                    PlayerVisionFrame(player, pipeline, Color.Blue);
                    if (!player.SelectRegion(new RectangleF(40, 30, 20, 20))) { continue; }
                    PlayerVisionFrame(player, pipeline, Color.Blue);
                    if (done()) { return; }
                }
                Check(false, "The fixture got no selection: " + player.TrackingStatus);
            }
            const string depthOff = "Depth off: test cause.";
            foreach (var (fault, depth, expected) in new[] { ((Exception)new InvalidOperationException("GPU"), false, TrackerFault),
                (new SelectionRefusedException(Refusal), false, "Selection failed: " + Refusal),
                (new SelectionRefusedException(Refusal), true, "Selection failed: " + Refusal + " " + depthOff) })
            {
                bool healthy = false;
                Player(tracker => { if (!healthy) { tracker.InitializeFault = fault; } }, (player, pipeline, trackers, bar) =>
                {
                    var session = GetField<VideoSession>(player, "_session");
                    if (depth) { typeof(VideoSession).GetMethod("SetDepthError", Private).Invoke(session, new object[] { depthOff }); }
                    Select(player, pipeline, () => session.TrackerError != null);
                    WaitUi(() => { Tick(player); return !player.SelectedRegion.HasValue; }, "failed selection");
                    if (bar() != expected) { wrong.Add("After " + fault.GetType().Name + ", the bar shows: " + bar()); }
                    if (depth)
                    {
                        string tip = GetField<System.Windows.Controls.TextBlock>(player, "_lblVisionStatus").ToolTip as string;
                        if (tip == null || tip.IndexOf(depthOff) < 0 || tip.IndexOf(depthOff) != tip.LastIndexOf(depthOff))
                        { wrong.Add("The tooltip does not have the depth error one time: " + tip); }
                        return;
                    }
                    healthy = true;
                    // The tracker that is loaded now can be an unhealthy one.
                    Select(player, pipeline, () => player.RegionReady);
                    Check(bar().StartsWith("Target selected"), "The next target kept the old error: " + bar());
                });
            }
            peer.Observer = (packet, ticks) =>
            {
                if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.SET_POSITION_TARGET_LOCAL_NED)
                { setpoints.Enqueue(packet.ToStructure<MAVLink.mavlink_set_position_target_local_ned_t>()); }
            };
            TargetFollowController Fly(EmbeddedVideoPlayer player, FakeVideoPipeline pipeline)
            {
                Select(player, pipeline, () => player.RegionReady);
                var follow = GetField<TargetFollowController>(player, "_flightFollow");
                peer.ReadyToFly();
                Check(follow.Start() == null, "Fly follow did not start: " + follow.Status);
                SetField(player, "_flyFollowRevision", GetField<long>(player, "_regionRevision"));
                return follow;
            }
            void Held(TargetFollowController follow, string way)
            {
                peer.Until(() => !setpoints.IsEmpty && follow.Status.EndsWith("; zero-velocity setpoint written to the link."),
                    "the hold after " + way + ": " + follow.Status);
                while (setpoints.TryDequeue(out var sent))
                {
                    if (sent.vx != 0 || sent.vy != 0 || sent.vz != 0 || sent.target_system != 201)
                    { wrong.Add("After " + way + ", a setpoint moves the aircraft: " + sent.vx + ", " + sent.vy); }
                }
            }
            Player(null, (player, pipeline, trackers, bar) =>
            {
                var follow = Fly(player, pipeline);
                var tracker = trackers[trackers.Count - 1];
                using (var gate = new ManualResetEventSlim())
                {
                    tracker.DisposeGate = gate; tracker.UpdateFault = new InvalidOperationException("GPU");
                    try
                    {
                        pipeline.Frames.Add(SolidVideoImage(Color.Blue));
                        Wait(tracker.Disposing, "release of the failed tracker");
                        Tick(player); // The view runs while the tracker is not released.
                        if (follow.Active || !follow.Status.StartsWith("Fly follow stopped: the tracker failed"))
                        { wrong.Add("Fly follow says: " + follow.Status); }
                        if (!bar().Contains("the tracker failed")) { wrong.Add("During the release, the bar shows: " + bar()); }
                    }
                    finally { gate.Set(); }
                }
                PlayerVisionFrame(player, pipeline, Color.Blue);
                if (!bar().Contains("the tracker failed")) { wrong.Add("After the release, the bar shows: " + bar()); }
                // The bar shows the end of fly follow first; this is the text of the tracker itself.
                if (player.TrackingStatus != TrackerFault) { wrong.Add("The tracking status is: " + player.TrackingStatus); }
                Held(follow, "a failed tracker");
            });
        }
        Check(wrong.Count == 0, string.Join(Environment.NewLine, wrong));
    }

    private static Bitmap SolidVideoImage(Color color)
    {
        var image = new Bitmap(100, 80);
        using (var graphics = Graphics.FromImage(image)) { graphics.Clear(color); }
        return image;
    }

    private static void PlayerVisionFrame(EmbeddedVideoPlayer player, FakeVideoPipeline pipeline, Color color)
    {
        long previous = player.DisplayedVideoFrame?.Sequence ?? -1;
        bool selected = player.SelectedRegion.HasValue;
        pipeline.Frames.Add(SolidVideoImage(color));
        var deadline = Stopwatch.StartNew();
        while (deadline.Elapsed < TimeSpan.FromSeconds(5))
        {
            Tick(player);
            if (player.DisplayedVideoFrame?.Sequence > previous && (!selected || !player.SelectedRegion.HasValue ||
                GetField<long>(player, "_latestSequence") >= player.DisplayedVideoFrame.Sequence)) { return; }
            Thread.Sleep(5);
        }
        throw new InvalidOperationException("Timed out waiting for player's processed visual frame: " + player.TrackingStatus);
    }

    private static void GenericVisualWorker()
    {
        AreaAfterObjectLoadFailure();
        SlowTrackerModeReselection();
        var pipeline = new FakeVideoPipeline();
        var trackers = new List<FakeVisualTracker>();
        using (var session = new VideoSession(() => pipeline, createTracker: (token, mode) =>
            { var tracker = new FakeVisualTracker(); trackers.Add(tracker); return tracker; }))
        {
            session.Start("fake"); Wait(pipeline.ReadEntered, "visual warmup");
            Check(SpinWait.SpinUntil(() => session.TrackerReady, TimeSpan.FromSeconds(5)), "Tracker warmup did not complete");
            Check(session.TrackerReady && trackers.Count == 1, "Visual runtime was not warmed before selectable frames");
            pipeline.Frames.Add(SolidVideoImage(Color.Red));
            using (var source = NextVideoFrame(session))
            {
                long first = session.RequestRegion(source, new RectangleF(10, 10, 20, 20));
                var retired = GetField<VideoFrame>(GetField<object>(session, "_pendingSelection"), "Frame");
                long selected = session.RequestRegion(source, new RectangleF(30, 20, 20, 20));
                Check(first != 0 && selected > first, "Selection did not replace its single pending request");
                bool released = false;
                try { retired.Retain(); } catch (ObjectDisposedException) { released = true; }
                Check(released && source.Image.GetPixel(0, 0).ToArgb() == Color.Red.ToArgb(),
                    "Replacing selection retained its lease or disposed the displayed source");
                pipeline.Frames.Add(SolidVideoImage(Color.Blue));
                using (var current = NextVideoFrame(session))
                {
                    Check(trackers.Count == 1, "First selection discarded the warmed visual tracker");
                    var tracker = trackers[trackers.Count - 1];
                    Check(current.Region.Found && current.Region.Revision == selected && current.Region.Bounds.Value.X == 30 &&
                        tracker.InitialColor.ToArgb() == Color.Red.ToArgb() && !ReferenceEquals(tracker.InitializedImage, source.Image),
                        "Selection initialized against a newer image or published mismatching target results");
                    CheckDisposed(tracker.InitializedImage);
                    Check(source.Image.GetPixel(0, 0).ToArgb() == Color.Red.ToArgb(),
                        "Initializing selection disposed pixels still owned by the source envelope");
                    tracker.Found = false;
                }
                pipeline.Frames.Add(SolidVideoImage(Color.Blue));
                using (var lost = NextVideoFrame(session))
                { Check(lost.Region != null && !lost.Region.Found && !session.IsRegionCurrent(selected), "Loss retained visual admission"); }
                pipeline.Frames.Add(SolidVideoImage(Color.Red));
                using (var later = NextVideoFrame(session))
                { Check(later.Region != null && !later.Region.Found, "Lost marker was dropped or target silently reacquired"); }
            }
        }
        CheckClean(pipeline);
        // A tracker that cannot load reports its own cause (e.g. GPU unavailable), not a generic message.
        pipeline = new FakeVideoPipeline();
        using (var session = new VideoSession(() => pipeline, createTracker: (token, mode) =>
            throw new InvalidOperationException("GPU Object tracker could not load: No NVIDIA DirectX 12 adapter found.")))
        {
            session.Start("fake"); Wait(pipeline.ReadEntered, "failed tracker warmup");
            Check(SpinWait.SpinUntil(() => session.TrackerError != null, TimeSpan.FromSeconds(5)),
                "Failed tracker warmup did not publish an error");
            Check(!session.TrackerReady && session.TrackerError != null &&
                session.TrackerError.Contains("No NVIDIA DirectX 12 adapter found.") &&
                session.TrackerError.Contains("Video continues."),
                "A tracker load failure hid its cause from the operator: " + session.TrackerError);
        }
        CheckClean(pipeline);
        pipeline = new FakeVideoPipeline();
        FakeVisualTracker active = null;
        using (var session = new VideoSession(() => pipeline,
            createTracker: (token, mode) => active = new FakeVisualTracker { HoldUpdates = true }))
        {
            session.Start("fake"); Wait(pipeline.ReadEntered, "held visual source");
            pipeline.Frames.Add(SolidVideoImage(Color.Red));
            using (var source = NextVideoFrame(session))
            {
                long selected = session.RequestRegion(source, new RectangleF(20, 20, 20, 20));
                pipeline.Frames.Add(SolidVideoImage(Color.Blue));
                Check(SpinWait.SpinUntil(() => active.Updates > 0, TimeSpan.FromSeconds(5)),
                    "Selected native update did not begin");
                Wait(active.Entered, "held native visual update");
                session.RetireRegion();
                Check(!session.IsRegionCurrent(selected), "Stop retained visual admission during native update");
                active.Release.Set();
                using (var late = NextVideoFrame(session))
                { Check(late.Region == null, "Late native visual result escaped its retired selection revision"); }
                AwaitCapture(() => active.Disposals == 1, "retired native visual update cleanup");
                Check(active.Disposals == 1, "Retired native visual tracker was not disposed by its worker");
                var pending = GetField<object>(session, "_pendingSelection");
                Check(pending == null, "Stop retained its pending image clone");
            }
        }
        CheckClean(pipeline);
        Check(VideoGeometry.TryImageRegion(new Point(10, 20), new Point(90, 90), new Size(100, 80),
            new Size(100, 100), out var drag) && drag.X == 10 && drag.Y == 10 && drag.Width == 80 && drag.Height == 70,
            "Drag region did not use the same zoom/letterbox mapping as clicks");
        var scaled = VideoGeometry.DefaultRegion(new PointF(1000, 1000), new Size(4000, 3000));
        Check(scaled.Width == 400 && scaled.Height == 400, "Click region became too small after tracker downscale");
    }

    private static void SlowTrackerModeReselection()
    {
        var pipeline = new FakeVideoPipeline();
        using var entered = new ManualResetEventSlim();
        using var release = new ManualResetEventSlim();
        int areaLoads = 0;
        using (var session = new VideoSession(() => pipeline, createTracker: (token, mode) =>
        {
            if (mode == VisualTrackingMode.Area)
            { Interlocked.Increment(ref areaLoads); entered.Set(); Wait(release, "slow Area constructor release"); }
            return new FakeVisualTracker();
        }))
        {
            session.Start("fake"); Wait(pipeline.ReadEntered, "slow mode source");
            AwaitCapture(() => session.TrackerReady, "slow mode warmup");
            pipeline.Frames.Add(SolidVideoImage(Color.Red));
            using (var source = NextVideoFrame(session))
            {
                Check(session.RequestRegion(source, new RectangleF(10, 10, 20, 20), VisualTrackingMode.Area) != 0,
                    "Alternate mode selection was refused");
                pipeline.Frames.Add(SolidVideoImage(Color.Blue));
                Wait(entered, "slow Area constructor");
                try { Thread.Sleep(600); } finally { release.Set(); }
                VideoTrackingSample expired = null;
                AwaitCapture(() =>
                { expired = session.TakeTrackingSample() ?? expired; return expired?.Region?.State == VisualTrackingState.Lost; },
                    "expired selection after slow mode construction");
            }
            using (var expired = session.TakeFrame()) { }
            pipeline.Frames.Add(SolidVideoImage(Color.Green));
            using (var fresh = NextVideoFrame(session))
            {
                Check(session.RequestRegion(fresh, new RectangleF(10, 10, 20, 20), VisualTrackingMode.Area) != 0,
                    "Fresh reselection was refused after mode construction");
                pipeline.Frames.Add(SolidVideoImage(Color.Blue));
                using (var verified = NextVideoFrame(session))
                { Check(verified.Region?.Found == true && areaLoads == 1,
                    "Fresh reselection reloaded the ready alternate-mode tracker or failed to verify"); }
            }
        }
        CheckClean(pipeline);
    }

    private static void AreaAfterObjectLoadFailure()
    {
        foreach (string initialMode in new[] { "Area", "Object" })
        {
            var pipeline = new FakeVideoPipeline();
            int objectLoads = 0, areaLoads = 0;
            using (var session = new VideoSession(() => pipeline, createTracker: (token, mode) =>
            {
                if (mode == VisualTrackingMode.Object)
                { Interlocked.Increment(ref objectLoads); throw new InvalidOperationException("GPU unavailable"); }
                Interlocked.Increment(ref areaLoads); return new FakeVisualTracker();
            }, trackingProfile: new VideoInputProfile { TrackingMode = initialMode, ObjectTracker = "GPU" }))
            {
                session.Start("fake"); Wait(pipeline.ReadEntered, "mode-specific tracker warmup");
                Check(SpinWait.SpinUntil(() => session.TrackerReady || session.TrackerError != null,
                    TimeSpan.FromSeconds(5)), "Mode warmup did not complete");
                Check(initialMode == "Area" ? objectLoads == 0 && areaLoads == 1 :
                    objectLoads == 1 && !session.TrackerReady, "Warmup ignored the configured tracking mode");
                pipeline.Frames.Add(SolidVideoImage(Color.Red));
                using (var source = NextVideoFrame(session))
                {
                    var bounds = new RectangleF(20, 20, 20, 20);
                    if (initialMode == "Object")
                    { Check(session.RequestRegion(source, bounds) == 0, "Failed GPU Object silently fell back"); }
                    long selected = session.RequestRegion(source, bounds, VisualTrackingMode.Area);
                    Check(selected != 0, "Failed Object warmup blocked Area selection");
                    pipeline.Frames.Add(SolidVideoImage(Color.Blue));
                    using (var area = NextVideoFrame(session))
                    {
                        Check(area.Region?.Found == true && area.Region.Mode == VisualTrackingMode.Area &&
                            session.TrackerReady && session.TrackerError == null,
                            "Area did not verify independently or clear the failed Object error");
                        Check(session.RequestRegion(area, bounds, VisualTrackingMode.Object) != 0,
                            "Operator could not explicitly select Object again");
                        pipeline.Frames.Add(SolidVideoImage(Color.Green));
                        using (var failed = NextVideoFrame(session))
                        { Check(failed.Region?.Found == false && !session.TrackerReady &&
                            session.TrackerError?.Contains("GPU unavailable") == true,
                            "Switching back to unavailable Object hid failure or substituted Area"); }
                    }
                }
            }
            CheckClean(pipeline);
        }
    }

    private static void PendingRegionInitialization()
    {
        using var form = new Form { ShowInTaskbar = false, Location = new Point(-2000, -2000),
            StartPosition = FormStartPosition.Manual, Size = new Size(800, 600) };
        var pipeline = new FakeVideoPipeline();
        FakeVisualTracker tracker = null;
        using var player = new EmbeddedVideoPlayer(new VideoInputProfile { Name = "Slow selection", Url = OwnAddress() },
            true, CancellationToken.None, () => pipeline,
            createTracker: (token, mode) => tracker = new FakeVisualTracker { HoldUpdates = true });
        form.Controls.Add(WpfUi.Host(player)); form.Show();
        player.StartStream(); Wait(pipeline.ReadEntered, "slow selection source");
        PlayerVisionFrame(player, pipeline, Color.Blue);
        Check(player.SelectRegion(new RectangleF(10, 10, 20, 20)), "Slow selection rejected fresh pixels");
        long previous = player.DisplayedVideoFrame.Sequence;
        pipeline.Frames.Add(SolidVideoImage(Color.Blue));
        Check(SpinWait.SpinUntil(() => tracker.Updates > 0, TimeSpan.FromSeconds(5)), "Slow update did not begin");
        Wait(tracker.Entered, "slow selection initialization/update");
        try
        {
            for (int i = 0; i < 7; i++) { Thread.Sleep(90); Tick(player); }
            Check(player.SelectedRegion.HasValue && !player.RegionReady && player.SubmittedTrackingCommands == 0,
                "Pending initialization expired with the old displayed image or admitted gimbal commands");
        }
        finally { tracker.HoldUpdates = false; tracker.Release.Set(); }
        var wait = Stopwatch.StartNew();
        while (player.DisplayedVideoFrame.Sequence == previous && wait.ElapsedMilliseconds < 5000)
        { Tick(player); Thread.Sleep(5); }
        Check(player.SelectedRegion.HasValue && !player.RegionReady && !player.StartTracking(),
            "Stale first result established readiness or destroyed pending initialization");
        PlayerVisionFrame(player, pipeline, Color.Blue);
        Check(player.RegionReady && player.SelectedRegion.HasValue && player.SubmittedTrackingCommands == 0,
            "Fresh post-initialization result did not establish selection without moving the gimbal");
        for (int i = 0; i < 7; i++) { Thread.Sleep(90); Tick(player); }
        Check(player.SelectedRegion.HasValue && !player.RegionReady && !player.IsTracking,
            "Stale video must retain identity without visual/control admission");

        PlayerVisionFrame(player, pipeline, Color.Blue);
        var previousTracker = tracker;
        Check(player.SelectRegion(new RectangleF(10, 10, 20, 20)), "Timeout selection rejected fresh pixels");
        pipeline.Frames.Add(SolidVideoImage(Color.Blue));
        Check(SpinWait.SpinUntil(() => tracker != previousTracker && tracker.Updates > 0, TimeSpan.FromSeconds(5)),
            "Timeout initialization did not begin");
        try
        {
            for (int i = 0; i < 24; i++) { Thread.Sleep(90); Tick(player); }
            Check(!player.SelectedRegion.HasValue && !player.RegionReady && player.SubmittedTrackingCommands == 0,
                "Pending initialization exceeded its bounded wait or admitted commands");
        }
        finally { tracker.HoldUpdates = false; tracker.Release.Set(); }
        PlayerVisionFrame(player, pipeline, Color.Blue);
        Check(!player.SelectedRegion.HasValue && !player.RegionReady, "Late result revived an expired selection");
    }
}
