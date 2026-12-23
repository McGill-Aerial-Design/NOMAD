// SPDX-License-Identifier: Apache-2.0
using System;
using System.Linq;
using System.Diagnostics;
using System.Drawing;
using System.Reflection;
using System.IO;
using System.Threading;
using System.Windows.Forms;
using NOMAD.MissionPlanner;

internal static partial class VideoLifetimeTests
{
    private sealed class WrongHintVisualTracker : IVisualTracker
    {
        private readonly IVisualTracker _tracker;
        internal WrongHintVisualTracker(CancellationToken token, VisualTrackingMode mode)
        { _tracker = VisualTrackerFactory.Create(token, mode); }
        public void Initialize(Bitmap frame, RectangleF bounds, CancellationToken token, VisualFrameContext context = default)
        { _tracker.Initialize(frame, bounds, token, context); }
        public VisualTrackingResult Update(Bitmap frame, CancellationToken token, VisualFrameContext context = default) =>
            _tracker.Update(frame, token, new VisualFrameContext(new PointF(-1000, -1000), context.Discontinuous));
        public void Dispose() => _tracker.Dispose();
    }

    private static void PersistentWrongPriorStillCommands()
    {
        using (var peer = new TrackingPeer())
        using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new Point(-2000, -2000), Size = new Size(800, 600) })
        using (var surface = AreaSurfaceImage())
        {
            var pipeline = new FakeVideoPipeline();
            var profile = new VideoInputProfile { Name = "Wrong area hint", Url = OwnAddress(), TrackingMode = "Area",
                TrackingCalibrated = true, TrackingMaxRateDegSec = 60 };
            using (var player = new EmbeddedVideoPlayer(profile, true, CancellationToken.None, () => pipeline,
                peer.Config, createTracker: (token, mode) => new WrongHintVisualTracker(token, mode)))
            {
                form.Controls.Add(WpfUi.Host(player)); form.Show(); player.StartStream(); Wait(pipeline.ReadEntered, "real Area source");
                WaitTrackerReady(player);
                PlayerSurfaceFrame(player, pipeline, surface);
                Check(player.SelectRegion(new RectangleF(280, 170, 180, 140)), "Native Area selection failed");
                var initialization = Stopwatch.StartNew();
                for (int index = 0; !player.RegionReady && initialization.Elapsed < TimeSpan.FromSeconds(5); index++)
                {
                    PlayerSurfaceFrame(player, pipeline, surface);
                    Console.WriteLine("  Native Area initialization " + index + ": " +
                        player.DisplayedVideoFrame.Region?.State + ", " + player.TrackingStatus);
                }
                peer.Heartbeat(4); peer.Attitude(0); peer.Receive(30);
                // Arming needs a verified sample under 0.5 s old. The real tracker runs at below-normal priority, so
                // on a loaded host the last sample of the loop above can already be stale: show frames until one is fresh.
                var arming = Stopwatch.StartNew();
                while (!(player.RegionReady && LatestSampleAge(player) < .5) && arming.Elapsed < TimeSpan.FromSeconds(5))
                { peer.Pump(20); PlayerSurfaceFrame(player, pipeline, surface); }
                double sampleAge = LatestSampleAge(player);
                Check(player.RegionReady && player.SubmittedTrackingCommands == 0 && player.StartTracking(),
                    "Native Area fixture failed to verify and explicitly arm: " + player.TrackingStatus + "; ready=" +
                    player.RegionReady + ", sample age=" + sampleAge + " s, commands=" + player.SubmittedTrackingCommands);
                int commands = player.SubmittedTrackingCommands;
                for (int index = 0; index < 8; index++)
                {
                    Thread.Sleep(80); peer.Pump(20); PlayerSurfaceFrame(player, pipeline, surface); peer.Pump(20);
                    // A frame shown before its analysis has no region; that is timing, not a pause.
                    Check(player.DisplayedVideoFrame.Region?.Found != false && player.IsTracking && player.RegionReady,
                        "A persistent wrong prior caused Media to pause an always-unique native Area");
                }
                peer.Until(() => player.SubmittedTrackingCommands > commands, "native command despite persistent wrong prior");
                Check(peer.MountTargets > 0 && player.CommandedYawDeg > 0 && player.CommandedYawDeg <= 90,
                    "Soft-prior tracking never delivered a fresh bounded native target");
            }
        }
    }

    // A real tracker runs in the production media worker. Run alone, the case starts that worker cold, which
    // can take up to the 120 s cold preparation deadline; a selection made before the tracker is ready is refused.
    private static void WaitTrackerReady(EmbeddedVideoPlayer player)
    {
        var session = GetField<VideoSession>(player, "_session");
        var clock = Stopwatch.StartNew();
        while (!session.TrackerReady && session.TrackerError == null && clock.Elapsed < TimeSpan.FromSeconds(120))
        { Tick(player); Thread.Sleep(5); }
        if (!session.TrackerReady)
        {
            throw new InvalidOperationException("The real tracker was not ready after " + clock.ElapsedMilliseconds +
                " ms: " + session.TrackerError + "; worker " + MediaWorkerHost.DiagnosticStatus);
        }
    }

    private static double LatestSampleAge(EmbeddedVideoPlayer player) =>
        GetField<VideoTrackingSample>(player, "_latestTrackingSample")?.AgeSeconds ?? double.PositiveInfinity;

    private static Bitmap AreaSurfaceImage()
    {
        var bitmap = new Bitmap(640, 480);
        var random = new Random(173);
        using (var graphics = Graphics.FromImage(bitmap))
        {
            graphics.Clear(Color.FromArgb(90, 105, 80));
            for (int index = 0; index < 2200; index++)
            {
                int x = random.Next(640), y = random.Next(480), size = random.Next(3, 13);
                using (var brush = new SolidBrush(Color.FromArgb(random.Next(256), random.Next(256), random.Next(256))))
                { graphics.FillRectangle(brush, x, y, size, random.Next(3, 13)); }
            }
        }
        return bitmap;
    }

    private static void PlayerSurfaceFrame(EmbeddedVideoPlayer player, FakeVideoPipeline pipeline, Bitmap surface)
    {
        long previous = player.DisplayedVideoFrame?.Sequence ?? -1;
        pipeline.Frames.Add((Bitmap)surface.Clone());
        var deadline = Stopwatch.StartNew();
        while (deadline.Elapsed < TimeSpan.FromSeconds(5))
        {
            Tick(player);
            if (player.DisplayedVideoFrame?.Sequence > previous) { return; }
            Thread.Sleep(5);
        }
        throw new InvalidOperationException("Timed out waiting for real Area frame: " + player.TrackingStatus);
    }

    private static void AreaRuntimeRecovery()
    { RetainedTrackingRuntime(VisualTrackingMode.Area); }

    private static void ObjectRuntimeRecovery()
    { RetainedTrackingRuntime(VisualTrackingMode.Object); }

    private static void RetainedTrackingRuntime(VisualTrackingMode trackingMode)
    {
        var previous = NotificationService.Shared;
        var alerts = new System.Collections.Concurrent.ConcurrentQueue<string>();
        using (var service = new NotificationService())
        {
            service.NotificationAdded += (sender, args) => alerts.Enqueue(args.Notification.Message);
            NotificationService.Shared = service;
            try { RetainedTrackingRuntime(trackingMode, alerts); }
            finally { NotificationService.Shared = previous; }
        }
    }

    // alerts: the notifications of NOMAD, one for each end of the tracking that the operator did not make.
    private static void RetainedTrackingRuntime(VisualTrackingMode trackingMode,
        System.Collections.Concurrent.ConcurrentQueue<string> alerts)
    {
        const string locked = "Region locked; click Start tracking to move the gimbal";
        var ends = new System.Collections.Generic.List<string>();
        string Ended(string cause) => "Gimbal tracking stopped: " + cause + ". Click Start tracking.";
        string screen = Ended("the screen of NOMAD stood still"), video = Ended("the video stood still");
        using (var peer = new TrackingPeer())
        using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new Point(-2000, -2000), Size = new Size(800, 600) })
        {
            var pipeline = new FakeVideoPipeline();
            FakeVisualTracker visual = null;
            var profile = new VideoInputProfile { Name = "Retained runtime", Url = OwnAddress(), TrackingMode = trackingMode.ToString(),
                TrackingCalibrated = true, TrackingMaxRateDegSec = 60 };
            using (var player = new EmbeddedVideoPlayer(profile, true, CancellationToken.None, () => pipeline,
                peer.Config, createTracker: (token, mode) => visual = new FakeVisualTracker { AimPoint = new PointF(50, 40) }))
            {
                form.Controls.Add(WpfUi.Host(player)); form.Show(); player.StartStream(); Wait(pipeline.ReadEntered, "area source");
                var session = GetField<VideoSession>(player, "_session");
                SettleWindow(peer, player, pipeline);
                Check(player.TrackingMode == trackingMode &&
                    player.VideoControls.ClearButton.IsVisible, "Area default or explicit Clear was missing");
                Check(player.SelectRegion(new RectangleF(70, 50, 20, 20)), "Area fixture could not select");
                PlayerVisionFrame(player, pipeline, Color.Blue);
                var toggle = player.VideoControls.TrackButton;
                double toggleWidth = toggle.ActualWidth;
                Check(WpfTree(player.VideoControls).OfType<System.Windows.Controls.Button>().Count(item => item.Name == "TrackButton") == 1,
                    "Tracking controls did not collapse to one toggle");
                ClickVideoButton(toggle);
                Check(player.IsTracking && player.VideoControls.TrackCaption.Text == "Stop tracking" && toggle.ActualWidth == toggleWidth,
                    "Verified Area toggle did not start without resizing");
                int commands = player.SubmittedTrackingCommands;
                peer.Pump(110); PlayerVisionFrame(player, pipeline, Color.Blue); peer.Pump(20);
                Check(player.SubmittedTrackingCommands == commands,
                    "Bounding-box center overrode the independently supplied canonical point");
                SetField(player, "_trackingUnappliedYawChange", 20f);
                visual.State = VisualTrackingState.Searching;
                pipeline.Frames.Add(SolidVideoImage(Color.Blue));
                using (var dropped = NextVideoFrame(session))
                { Check(dropped.Region.State == VisualTrackingState.Searching, "No authoritative dropped Searching sample"); }
                Tick(player);
                Check(player.IsTracking && !player.RegionReady && player.SelectedRegion.HasValue &&
                    GetField<float>(player, "_trackingUnappliedYawChange") == 0 && visual.Disposals == 0,
                    "Searching dropped the reference/intent or retained heading debt: tracking=" + player.IsTracking +
                    ", ready=" + player.RegionReady + ", selected=" + player.SelectedRegion.HasValue + ", debt=" +
                    GetField<float>(player, "_trackingUnappliedYawChange") + ", disposals=" + visual.Disposals +
                    ", status=" + player.TrackingStatus + ", sample age=" + LatestSampleAge(player) + " s, events=" +
                    string.Join("; ", GetField<System.Collections.Generic.Queue<TrackingTransition>>(player, "_trackingEvents")
                        .Select(item => item.Transition + ":" + item.Reason)));
                peer.Attitude((float)(60 * Math.PI / 180)); peer.Receive(30);
                foreach (var state in new[] { VisualTrackingState.Outside, VisualTrackingState.Searching })
                { visual.State = state; PlayerVisionFrame(player, pipeline, Color.Blue); }
                Check(player.SubmittedTrackingCommands == commands && !player.RegionReady,
                    "Unverified area emitted a native request");
                var visionGate = GetField<object>(player, "_visionGate");
                var previousConnection = OutputController.CurrentConnection;
                int nativeBoundaryReads = 0;
                OutputController.CurrentConnection = () =>
                {
                    Check(!Monitor.IsEntered(visionGate), "Native output boundary entered while the vision lock was held");
                    Interlocked.Increment(ref nativeBoundaryReads);
                    return previousConnection();
                };
                try
                {
                    visual.State = VisualTrackingState.Verified;
                    // Resume takes the heading of now as its baseline, so the 60-degree turn must have arrived.
                    peer.Refresh();
                    PlayerVisionFrame(player, pipeline, Color.Blue);
                    Check(player.IsTracking && player.RegionReady && player.SubmittedTrackingCommands == commands,
                        "Resume replayed yaw or moved on its baseline sample: commands before=" + commands + "; " +
                        ArmingState(player, peer));
                    Thread.Sleep(110); PlayerVisionFrame(player, pipeline, Color.Blue); peer.Pump(20);
                    Check(player.SubmittedTrackingCommands == commands,
                        "Aircraft yaw accumulated during pause was replayed after recovery");
                    visual.AimPoint = new PointF(70, 40);
                    Thread.Sleep(110); PlayerVisionFrame(player, pipeline, Color.Blue);
                    peer.Until(() => player.SubmittedTrackingCommands > commands, "fresh canonical Area command");
                    Check(nativeBoundaryReads > 0 && player.CommandedYawDeg > 0 && player.CommandedYawDeg <= 12,
                        "Recovery did not cross the native boundary with a new bounded command");
                }
                finally { OutputController.CurrentConnection = previousConnection; }
                ClickVideoButton(toggle); commands = player.SubmittedTrackingCommands;
                Check(player.VideoControls.TrackCaption.Text == "Start tracking" && toggle.ActualWidth == toggleWidth,
                    "Tracking toggle did not stop without resizing");
                Check(player.SelectedRegion.HasValue && !player.IsTracking && visual.Disposals == 0,
                    "Stop erased Area memory or left tracking intent armed");
                visual.State = VisualTrackingState.Searching; PlayerVisionFrame(player, pipeline, Color.Blue);
                visual.State = VisualTrackingState.Verified; PlayerVisionFrame(player, pipeline, Color.Blue);
                Check(!player.IsTracking && player.SubmittedTrackingCommands == commands,
                    "An explicit Stop automatically regained steering");
                Check(player.TrackingStatus == locked, "The status after Stop: " + player.TrackingStatus);
                peer.Heartbeat(4); peer.Receive();
                Check(player.StartTracking(), "Explicit re-arm failed");
                GimbalController.ApplyStick(1, 0, .05f, false); SentAngles(0);
                visual.State = VisualTrackingState.Searching; PlayerVisionFrame(player, pipeline, Color.Blue);
                visual.State = VisualTrackingState.Verified; PlayerVisionFrame(player, pipeline, Color.Blue);
                Check(!player.IsTracking && player.SelectedRegion.HasValue && player.SubmittedTrackingCommands == commands,
                    "Manual input erased memory or automatically regained steering");
                Check(player.TrackingStatus == locked, "The status after a manual input: " + player.TrackingStatus);
                Check(player.StartTracking(), "Claim fixture could not re-arm");
                var clock = Stopwatch.StartNew();
                GimbalController.ClaimTracking(); Tick(player);
                Check(!player.IsTracking && player.SelectedRegion.HasValue,
                    "A newer tracking owner did not disarm the old reference's command intent");
                // With a stop of 0.5 s, NOMAD names the stop.
                ends.Add(player.TrackingStatus);
                Check(ends[0] == Ended("tracking started in another video view") ||
                    (ends[0] == screen && clock.ElapsedMilliseconds >= 500), "The status after a new owner: " + ends[0]);
                // Tracking runs and the video stops. When the computer also stops, the step starts again.
                clock.Restart();
                do
                {
                    PlayerVisionFrame(player, pipeline, Color.Blue);
                    Check(player.StartTracking(), "Silent-video fixture could not re-arm: " + player.TrackingStatus);
                    peer.Until(() => !player.IsTracking, "the end of the tracking without video");
                    ends.Add(player.TrackingStatus);
                }
                while (ends.Last() == screen && clock.ElapsedMilliseconds < 30000);
                Check(ends.Last() == video, "The status without video: " + ends.Last());
                PlayerVisionFrame(player, pipeline, Color.Blue);
                Check(player.StartTracking(), "Stale-input fixture could not re-arm");
                Thread.Sleep(550); Tick(player);
                Check(!player.IsTracking && player.SelectedRegion.HasValue && !player.RegionReady,
                    "Stale video left automatic recovery armed or erased independent Area memory");
                ends.Add(player.TrackingStatus);
                peer.Heartbeat(4); peer.Attitude(0); peer.Receive();
                PlayerVisionFrame(player, pipeline, Color.Blue);
                Check(!player.IsTracking && player.RegionReady && player.SubmittedTrackingCommands == commands &&
                    visual.LastContext.Discontinuous,
                    "Fresh pixels after stale input automatically regained control: tracking=" + player.IsTracking +
                    ", ready=" + player.RegionReady + ", commands=" + player.SubmittedTrackingCommands + "/" + commands +
                    ", discontinuous=" + visual.LastContext.Discontinuous + ", selected=" + player.SelectedRegion.HasValue +
                    ", status=" + player.TrackingStatus + ", sample=" + GetField<VideoTrackingSample>(player,
                        "_latestTrackingSample")?.AgeSeconds + ", display=" + player.DisplayedVideoFrame?.AgeSeconds +
                    ", current=" + session.IsRegionCurrent(GetField<long>(player, "_regionRevision")));
                var bar = GetField<System.Windows.Controls.TextBlock>(player, "_lblVisionStatus");
                Check(player.TrackingStatus == screen && bar.Text == screen && ReferenceEquals(bar.Foreground, WpfTheme.Warning),
                    "The reason is gone after the next frame: " + player.TrackingStatus + "; bar: " + bar.Text);
                Check(player.StartTracking(), "UI-gap fixture could not explicitly arm");
                Check(player.TrackingStatus == "Tracking selected region" && !bar.Text.Contains("stopped"),
                    "The old reason stays after Start tracking: " + player.TrackingStatus + "; bar: " + bar.Text);
                peer.Pump(550, dispatchUi: false);
                visual.State = VisualTrackingState.Searching;
                pipeline.Frames.Add(SolidVideoImage(Color.Blue));
                var ready = Stopwatch.StartNew();
                bool pending = false;
                while (!pending && ready.ElapsedMilliseconds < 3000)
                {
                    lock (GetField<object>(session, "_gate"))
                    { pending = GetField<VideoFrame>(session, "_pendingFrame") != null; }
                    if (!pending) { peer.Pump(2, dispatchUi: false); }
                }
                Check(pending, "Fresh gap frame was not decoded while UI dispatch was held");
                Tick(player);
                Check(!player.IsTracking && player.SelectedRegion.HasValue && !player.RegionReady,
                    "A fresh Searching frame hid the stale interval and retained armed intent");
                visual.State = VisualTrackingState.Verified;
                for (int index = 0; index < 3; index++)
                { PlayerVisionFrame(player, pipeline, Color.Blue); }
                Check(!player.IsTracking && player.SubmittedTrackingCommands == commands,
                    "UI-gap visual recovery automatically rearmed steering");
                Check(player.TrackingStatus == screen, "The status after a UI gap: " + player.TrackingStatus);
                ends.Add(screen);
                // The alerts of Stop and of the manual input would be here too.
                peer.Until(() => alerts.Count >= ends.Count, "an alert for each end that NOMAD made");
                Check(alerts.SequenceEqual(ends), "The alerts are not the ends that NOMAD made: " +
                    string.Join(" | ", alerts) + "; expected " + string.Join(" | ", ends));
                player.SetTrackingMode(trackingMode == VisualTrackingMode.Area ? VisualTrackingMode.Object : VisualTrackingMode.Area);
                Check(!player.SelectedRegion.HasValue && player.VideoControls.ClearButton.IsVisible,
                    "Mode replacement retained the previous Area reference");
                player.SetTrackingMode(trackingMode);
                PlayerVisionFrame(player, pipeline, Color.Blue);
                Check(player.SelectRegion(new RectangleF(30, 20, 20, 20)), "Clear fixture selection failed");
                PlayerVisionFrame(player, pipeline, Color.Blue);
                ClickVideoButton(player.VideoControls.ClearButton);
                Check(!player.SelectedRegion.HasValue && !session.HasRegion(GetField<long>(player, "_regionRevision")),
                    "Explicit Clear kept an Area reference alive");
                PlayerVisionFrame(player, pipeline, Color.Blue);
                Check(player.SelectRegion(new RectangleF(30, 20, 20, 20)), "Source fixture selection failed");
                PlayerVisionFrame(player, pipeline, Color.Blue);
                OutputController.Initialize(new NOMADConfig { AircraftName = "Retired area binding" }); Tick(player);
                Check(!player.SelectedRegion.HasValue && !player.IsTracking,
                    "An aircraft/profile generation change retained visual Area memory");
                player.UpdateInput(profile.Copy());
                Check(!player.SelectedRegion.HasValue && !player.IsTracking && player.DisplayedVideoFrame == null,
                    "Source/profile replacement retained Area memory or commands");
            }
        }
    }

    // A reported aircraft turn reaches the Object tracker as the image shift of a static point at the target.
    private static void ObjectCameraTurnShift()
    {
        using (var peer = new TrackingPeer())
        using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new Point(-2000, -2000), Size = new Size(800, 600) })
        {
            var profile = new VideoInputProfile { Name = "Camera turn", Url = OwnAddress(), TrackingMode = "Object",
                TrackingCalibrated = true, TrackingMaxRateDegSec = 60 };
            UseServoGimbal(peer, profile);
            SentAngles(-45);
            var command = GimbalController.RequestTrackingTargetAsync(-45, 0, OutputController.Generation,
                GimbalController.ManualRevision, () => true);
            peer.Until(() => command.IsCompleted, "turn pose"); Check(command.Result.Submitted, "No turn pose");
            peer.Pump(3100); peer.Attitude(0); peer.Receive();
            var pipeline = new FakeVideoPipeline(); FakeVisualTracker visual = null;
            using (var player = new EmbeddedVideoPlayer(profile, true, CancellationToken.None, () => pipeline,
                peer.Config, createTracker: (token, mode) => visual = new FakeVisualTracker { AimPoint = new PointF(50, 40) }))
            {
                form.Controls.Add(WpfUi.Host(player)); form.Show();
                player.StartStream(); Wait(pipeline.ReadEntered, "turn source");
                PlayerVisionFrame(player, pipeline, Color.Black);
                Check(player.SelectRegion(new RectangleF(40, 30, 20, 20)), "Turn selection failed");
                // A loaded host can miss one frame's pose; the shift then spans the gap from the last pose.
                for (int frame = 0; frame < 10 && (frame < 2 || !visual.LastContext.SearchHint.HasValue); frame++)
                { peer.Attitude(0); peer.Receive(); PlayerVisionFrame(player, pipeline, Color.Black); }
                Check(visual.LastContext.SearchHint.HasValue && Distance(visual.LastContext.SearchHint.Value, PointF.Empty) < .01,
                    "A still camera gave no zero shift or a nonzero one: " + visual.LastContext.SearchHint);
                for (int frame = 0; frame < 10 && (frame < 1 || !visual.LastContext.SearchHint.HasValue); frame++)
                { peer.Attitude((float)(10 * Math.PI / 180)); peer.Receive(); PlayerVisionFrame(player, pipeline, Color.Black); }
                var shift = visual.LastContext.SearchHint;
                double focal = player.DisplayedVideoFrame.Image.Width / 2.0;
                // Camera 45 degrees down: a 10-degree right turn moves the scene left by about 0.12 focal lengths.
                Check(shift.HasValue && shift.Value.X < -.08 * focal && shift.Value.X > -.2 * focal &&
                    !player.DisplayedVideoFrame.Region.GroundSearchHint.HasValue,
                    "A right camera turn did not shift the search left, or the shift became a ground hint: " + shift);
                // The same right turn made by the gimbal pan, once the servo demand has had time to arrive.
                var pan = GimbalController.RequestTrackingTargetAsync(-45, 10, OutputController.Generation,
                    GimbalController.ManualRevision, () => true);
                peer.Until(() => pan.IsCompleted, "pan pose"); Check(pan.Result.Submitted, "No pan pose");
                peer.Pump(600);
                for (int frame = 0; frame < 10 && (frame < 1 || !visual.LastContext.SearchHint.HasValue ||
                    Math.Abs(visual.LastContext.SearchHint.Value.X) < 1); frame++)
                { peer.Attitude((float)(10 * Math.PI / 180)); peer.Receive(); PlayerVisionFrame(player, pipeline, Color.Black); }
                shift = visual.LastContext.SearchHint;
                Check(shift.HasValue && shift.Value.X < -.08 * focal && shift.Value.X > -.2 * focal,
                    "A right gimbal pan did not shift the search left: " + shift);
            }
        }
    }

    private static void GroundHintAndHeadingFrame()
    {
        using (var peer = new TrackingPeer())
        using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new Point(-2000, -2000), Size = new Size(800, 600) })
        {
            var profile = new VideoInputProfile { Name = "Ground estimate", Url = OwnAddress(), TrackingMode = "Area",
                TrackingCalibrated = true, GroundPredictionEnabled = true, TrackingMaxRateDegSec = 60 };
            UseServoGimbal(peer, profile);
            SentAngles(-45);
            var command = GimbalController.RequestTrackingTargetAsync(-45, 0, OutputController.Generation,
                GimbalController.ManualRevision, () => true);
            peer.Until(() => command.IsCompleted, "ground frame pose"); Check(command.Result.Submitted, "No ground pose");
            // From an unknown start the pose holds after a full 180-degree travel at 60 deg/s.
            peer.Pump(3100); peer.Position(45, 0, 200, 100);
            var pipeline = new FakeVideoPipeline(); FakeVisualTracker visual = null;
            using (var player = new EmbeddedVideoPlayer(profile, true, CancellationToken.None, () => pipeline,
                peer.Config, createTracker: (token, mode) => visual = new FakeVisualTracker { AimPoint = new PointF(50, 40) }))
            {
                form.Controls.Add(WpfUi.Host(player)); form.Show();
                player.StartStream(); Wait(pipeline.ReadEntered, "ground-frame source");
                // Motion samples must be near the frame time; a cold first player can outlast the samples sent above.
                peer.Position(45, 0, 200, 100);
                PlayerVisionFrame(player, pipeline, Color.Black);
                Check(player.SelectRegion(new RectangleF(40, 30, 20, 20)), "Ground-frame selection failed");
                peer.Pump(20); PlayerVisionFrame(player, pipeline, Color.Black);
                var verified = player.DisplayedVideoFrame;
                Check(verified.Motion?.IsCurrent == true && verified.Motion.Camera != null &&
                    GroundProjection.TryCreateAnchor(profile, verified.Image.Size, verified.Region.AimPoint.Value,
                        verified.Motion.Camera, 0, out var expectedAnchor), "Verified frame lacked its native ground snapshot");
                // Build the expectation from the same captured sample before advancing native position.
                GroundProjection.TryCreateAnchor(profile, verified.Image.Size, verified.Region.AimPoint.Value,
                    verified.Motion.Camera, 0, out expectedAnchor);
                peer.Position(45.00001, 0, 200, 100);
                visual.State = VisualTrackingState.Searching;
                PlayerVisionFrame(player, pipeline, Color.Black);
                var searching = player.DisplayedVideoFrame;
                Check(searching.Region.GroundSearchHint.HasValue && searching.Motion.IsCurrent &&
                    GroundProjection.TryProjectAnchor(profile, searching.Image.Size, expectedAnchor,
                        searching.Motion.Camera, out var expected), "A retained area lacked its optional current search hint");
                GroundProjection.TryProjectAnchor(profile, searching.Image.Size, expectedAnchor, searching.Motion.Camera, out expected);
                Check(Distance(searching.Region.GroundSearchHint.Value, expected) < .01 &&
                    visual.LastContext.SearchHint == searching.Region.GroundSearchHint &&
                    !player.RegionReady && player.SubmittedTrackingCommands == 0,
                    "Ground hint used another frame's pose or became visual/control authority");
                CheckSearchingObservation(player);
                // A cold first save can take longer than the 0.5 s motion freshness; the checks below need a current frame.
                peer.Pump(20); PlayerVisionFrame(player, pipeline, Color.Black);
                CheckGroundHintVisibility(player, true);
                long revision = GetField<long>(player, "_regionRevision");
                try
                {
                    SetField(player, "_regionRevision", revision + 1);
                    CheckGroundHintVisibility(player, false);
                }
                finally { SetField(player, "_regionRevision", revision); }
                CheckHeadingViewportRendering(player);
                Thread.Sleep(550);
                CheckHeadingViewportRendering(player, false);
                peer.Heartbeat(4);
                peer.Position(45.00001, 0, 200, 101);
                PlayerVisionFrame(player, pipeline, Color.Black);
                Check(!player.DisplayedVideoFrame.Region.GroundSearchHint.HasValue && player.SelectedRegion.HasValue,
                    "An epoch change reused its old ground anchor or erased independent visual Area memory");
                visual.State = VisualTrackingState.Verified; PlayerVisionFrame(player, pipeline, Color.Black);
                visual.State = VisualTrackingState.Searching; PlayerVisionFrame(player, pipeline, Color.Black);
                CheckGroundHintVisibility(player, true);
                RejectInconsistentGroundPrior(player, pipeline, peer, visual);
                Check(player.SelectRegion(new RectangleF(40, 30, 20, 20)), "New ground-prior selection failed");
                PlayerVisionFrame(player, pipeline, Color.Black); PlayerVisionFrame(player, pipeline, Color.Black);
                CheckGroundHintVisibility(player, true);
                ClickVideoButton(player.VideoControls.ClearButton);
                CheckGroundHintVisibility(player, false);
                player.SetTrackingMode(VisualTrackingMode.Object);
                CheckGroundHintVisibility(player, false);
            }
        }
    }

    private static void RejectInconsistentGroundPrior(EmbeddedVideoPlayer player, FakeVideoPipeline pipeline,
        TrackingPeer peer, FakeVisualTracker visual)
    {
        peer.Position(45.00001, .01, 200, 101);
        peer.Until(() => peer.Connection.MAV.getPacketLast((uint)MAVLink.MAVLINK_MSG_ID.GLOBAL_POSITION_INT)
            .ToStructure<MAVLink.mavlink_global_position_int_t>().lon == 100000, "inconsistent native position arrival");
        visual.State = VisualTrackingState.Verified;
        PlayerVisionFrame(player, pipeline, Color.Black);
        var frame = player.DisplayedVideoFrame;
        float radius = VisualFrameContext.PriorSearchRadius(frame.Image.Size, new RectangleF(40, 30, 20, 20));
        Check(visual.LastContext.SearchHint.HasValue &&
            Math.Abs(visual.LastContext.SearchHint.Value.X - frame.Region.AimPoint.Value.X) > radius,
            "Ground fixture did not disagree beyond its qualified image-scaled neighborhood");
        Check(frame.Region.Found && player.RegionReady && !frame.Region.GroundSearchHint.HasValue,
            "A contradictory ground estimate replaced visual identity or remained available");
        for (int index = 0; index < 3; index++)
        {
            PlayerVisionFrame(player, pipeline, Color.Black);
            Check(player.DisplayedVideoFrame.Region.Found && !visual.LastContext.SearchHint.HasValue &&
                !player.DisplayedVideoFrame.Region.GroundSearchHint.HasValue,
                "A disabled ground anchor was reseeded to fake agreement within the same selection");
        }
    }

    private static void CheckGroundHintVisibility(EmbeddedVideoPlayer player, bool expected)
    {
        using (var bitmap = RenderVideo(player, "PaintMotionEstimates", GetField<VideoSurface>(player, "_surface").Viewport))
        {
            bool amber = false;
            for (int y = 0; y < bitmap.Height && !amber; y++)
            for (int x = 0; x < bitmap.Width && !amber; x++)
            {
                var color = bitmap.GetPixel(x, y);
                amber = color.R > 170 && color.G > 90 && color.G < 200 && color.B < 90;
            }
            Check(amber == expected, "Estimated hint paint ignored its current selection/mode/revision binding");
        }
    }

    private static void CheckSearchingObservation(EmbeddedVideoPlayer player)
    {
        string directory = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "owned-area-observation-" + Guid.NewGuid().ToString("N"));
        player.ObservationDirectory = directory;
        try
        {
            string path = WaitUi(player.SaveObservationAsync(), "ground observation write");
            Check(path != null, "Current Searching frame could not be saved");
            var metadata = Newtonsoft.Json.Linq.JObject.Parse(File.ReadAllText(Path.ChangeExtension(path, ".json")));
            var selected = metadata["SelectedTarget"];
            Check((string)selected["Mode"] == "Area" && (string)selected["State"] == "Searching" &&
                !(bool)selected["Found"] && (bool)selected["ReferenceRetained"] &&
                selected["Box"].Type == Newtonsoft.Json.Linq.JTokenType.Null &&
                selected["CanonicalAimPoint"].Type == Newtonsoft.Json.Linq.JTokenType.Null &&
                (string)selected["Tracker"] == "OpenCV ORB planar reference" && !(bool)metadata["TargetPosition"]["Available"],
                "Searching memory/estimated prior was exported as a current verified target or metric position");
        }
        finally { if (Directory.Exists(directory)) { Directory.Delete(directory, true); } }
    }

    private static void CheckHeadingViewportRendering(EmbeddedVideoPlayer player, bool expectedMarker = true)
    {
        var surface = GetField<VideoSurface>(player, "_surface");
        typeof(EmbeddedVideoPlayer).GetMethod("MotionEstimateDetail", BindingFlags.NonPublic |
            BindingFlags.Instance).Invoke(player, null);
        Check(!string.IsNullOrEmpty(System.Windows.Automation.AutomationProperties.GetHelpText(surface)),
            "Video hover obscured the feed or removed accessible motion details");
        // The live viewport and a fullscreen-sized one: the marker follows each viewport's centre.
        foreach (var size in new[] { surface.Viewport, new Size(320, 240) })
        using (var bitmap = RenderVideo(player, "PaintOverlays", size))
        {
            bool marker = false;
            for (int y = size.Height / 2 - 38; y < size.Height / 2 - 31; y++)
            for (int x = size.Width / 2 - 3; x <= size.Width / 2 + 3; x++)
            { var color = bitmap.GetPixel(x, y); marker |= color.B > 180 && color.G > 90 && color.R < 90; }
            Check(marker == expectedMarker, "Current/stale heading marker did not match its viewport binding: " +
                size + ", heading=" + player.DisplayedVideoFrame.Motion.Heading?.RelativeDegrees +
                ", current=" + player.DisplayedVideoFrame.Motion.IsCurrent);
        }
    }
}
