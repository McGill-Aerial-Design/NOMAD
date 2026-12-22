// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Linq;
using System.Threading;
using System.Windows.Forms;
using NOMAD.MissionPlanner;

internal static partial class VideoLifetimeTests
{
    // One 1280 x 720 frame with every video overlay on, from a camera 10 m above HOME, 10 degrees down, facing
    // north: tracked box with its detector label, two other detections, the planned path, a near (red) pole 20 m
    // ahead and an older far (amber) pole, the fly follow badge, the depth tint, the airframe mask, the heading
    // marker, the crosshair and the area hint.
    private sealed class OverlayScene : IDisposable
    {
        internal const int Width = 1280, Height = 720;
        internal readonly TrackingPeer Peer = new TrackingPeer();
        internal readonly FakeVideoPipeline Pipeline = new FakeVideoPipeline();
        internal readonly EmbeddedVideoPlayer Player;
        internal readonly object Epoch = new object();
        private readonly Form _form;
        private readonly long _revision;
        private readonly VideoSession _session;

        internal OverlayScene()
        {
            _form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
                Location = new Point(-2000, -2000), Size = new Size(800, 600) };
            var profile = new VideoInputProfile { Name = "Overlay set", Url = "udp://@:5600", TrackingCalibrated = true,
                HorizontalFovDeg = 90 };
            Player = new EmbeddedVideoPlayer(profile, true, CancellationToken.None, () => Pipeline, Peer.Config,
                createTracker: (token, mode) => new FakeVisualTracker());
            _form.Controls.Add(WpfUi.Host(Player)); _form.Show(); Player.StartStream();
            Wait(Pipeline.ReadEntered, "overlay set source");
            PlayerVisionFrame(Player, Pipeline, Color.Blue);
            Check(Player.SelectRegion(new RectangleF(40, 30, 20, 20)), "Overlay set: selection failed");
            PlayerVisionFrame(Player, Pipeline, Color.Blue);
            Check(Player.RegionReady, "Overlay set: the selection was not verified");
            _session = GetField<VideoSession>(Player, "_session");
            _revision = GetField<long>(Player, "_regionRevision");
            SetField(Player, "_selectedLabel", "person");
            SetField(Player, "_trackingMode", VisualTrackingMode.Area);
            SetField(Player, "_showDepthMap", true);
            SetField(Player, "_airframeDraft", CornerMask());
            FillMap(GetField<ObstacleMemory>(Player, "_map"), Epoch, false);
        }

        internal static GroundCameraEstimate Camera(object epoch) => MapCamera(epoch, 0);

        // Propeller tips in both top corners of the image.
        private AirframeMask CornerMask()
        {
            var mask = new AirframeMask();
            var view = new AirframeView(new Size(Width, Height), Lens, Camera(Epoch), new BodyAttitude(0, 0, 0));
            foreach (double side in new[] { 0.0, 1.0 })
            {
                for (double x = 0; x < .16; x += .02)
                {
                    for (double y = 0; y < .2 - x; y += .02)
                    {
                        view.Direction(Math.Abs(side - x), y, out double azimuth, out double elevation);
                        mask.Paint(azimuth, elevation, true, view.Pointing);
                    }
                }
            }
            return mask;
        }

        internal static readonly VideoInputProfile Lens =
            new VideoInputProfile { TrackingCalibrated = true, HorizontalFovDeg = 90 };

        // A near pole 20 m north (it bounds the path) confirmed now, and a far pole 16 m north, 9 m west confirmed
        // 8 s ago. full adds 100,000 confirmed cells far away, as after a long flight.
        internal static void FillMap(ObstacleMemory map, object epoch, bool full)
        {
            double now = Stopwatch.GetTimestamp() / (double)Stopwatch.Frequency;
            int heading = 0;
            void Scan(IList<double[]> points, double seconds)
            {
                // Scans that turn 90 degrees in 0.2 s add hits and never clear a cell.
                heading = (heading + 90) % 360;
                map.Integrate(MapCamera(epoch, heading), PointScan(points), seconds);
            }
            List<double[]> Pole(double north, double east)
            {
                var points = new List<double[]>();
                for (double down = -3; down <= 2; down += .5) { points.Add(new[] { north, east, down }); }
                return points;
            }
            map.Clear();
            double time = now - 9;
            if (full)
            {
                // Patches of 32 x 24 cells, 100 m and more north; each confirmed by 3 scans 0.06 s apart.
                int patches = ObstacleMemory.MaximumCells / 768 - 1;
                time = now - 9.9 - patches * 3 * .06;
                for (int patch = 0; patch < patches; patch++)
                {
                    var points = new List<double[]>();
                    for (int cell = 0; cell < 768; cell++)
                    { points.Add(new[] { 100.5 + patch / 12 * 30 + cell / 32, -399.5 + patch % 12 * 40 + cell % 32, 0 }); }
                    for (int scan = 0; scan < 3; scan++) { time += .06; Scan(points, time); }
                }
                // The fill takes time: the poles are aged from the time after it.
                now = Stopwatch.GetTimestamp() / (double)Stopwatch.Frequency;
                time = now - 9;
            }
            for (int scan = 0; scan < 3; scan++) { Scan(Pole(16.2, -8.8), time + scan * .2); }
            for (int scan = 0; scan < 3; scan++) { Scan(Pole(20.2, .2), now - .6 + scan * .2); }
        }

        // Shows one frame of this scene and sets the fly follow status. The frame is new, so it is fresh.
        internal void Show(Bitmap image, string followStatus)
        {
            long now = Stopwatch.GetTimestamp();
            var camera = Camera(Epoch);
            var motion = new VideoMotionSnapshot(Epoch, new VideoHeadingEstimate(25, "test", now), _ => true, camera,
                body: new BodyAttitude(0, 0, 0), orientation: camera);
            var target = new RectangleF(676, 380, 52, 82);
            var region = new VideoRegionResult(_revision, VisualTrackingMode.Area,
                new VisualTrackingResult(VisualTrackingState.Verified, "Overlay", target,
                    new PointF(target.X + target.Width / 2, target.Y + target.Height / 2)), new PointF(420, 520));
            var detections = new[]
            {
                new VideoDetection(0, "person", .91f, new RectangleF(672, 376, 58, 88)),
                new VideoDetection(0, "person", .62f, new RectangleF(980, 420, 40, 70)),
                new VideoDetection(2, "car", .55f, new RectangleF(180, 430, 120, 60)),
            };
            var frame = new VideoFrame(image, detections, 1000, _session.Generation, now, DateTime.UtcNow, "test",
                region, _session.DetectionRevision, motion);
            GetField<VideoFrame>(Player, "_displayedVideoFrame")?.Dispose();
            SetField(Player, "_displayedVideoFrame", frame);
            SetField(Player, "_displayFrame", frame.Image);
            typeof(EmbeddedVideoPlayer).GetMethod("ShowPixels", System.Reflection.BindingFlags.Instance |
                System.Reflection.BindingFlags.NonPublic).Invoke(Player, new object[] { frame.Image });
            SetField(Player, "_latestTrackingSample", new VideoTrackingSample(frame));
            SetField(_session, "_detectionEnabled", true);
            var grid = new float[MediaWorkerDepth.Columns * MediaWorkerDepth.Rows];
            for (int index = 0; index < grid.Length; index++) { grid[index] = index / MediaWorkerDepth.Columns; }
            SetField(Player, "_lastDepth", new VideoDepthSample(grid, null, image.Size, frame.Generation, now, motion));
            var follow = GetField<TargetFollowController>(Player, "_flightFollow");
            SetField(follow, "_command", new FlightCommand(OutputController.CaptureTarget(Peer.Config), "fly follow",
                "Fly follow stopped: ", .5, new LatestSender(), null, null));
            SetField(follow, "_status", followStatus);
            SetField(follow, "<Route>k__BackingField", new FollowRoute(Epoch, 0, 0, new List<double[]>
            { new[] { 0.0, 0.0 }, new[] { 12.0, 3.0 }, new[] { 30.0, 3.0 } }, now));
        }

        // Keeps the shown frame, its tracking and depth samples and the route fresh without a new frame: the state a
        // repaint without a new frame sees.
        internal void Refresh()
        {
            long now = Stopwatch.GetTimestamp();
            foreach (var owner in new object[] { GetField<VideoFrame>(Player, "_displayedVideoFrame"),
                GetField<VideoTrackingSample>(Player, "_latestTrackingSample"),
                GetField<VideoDepthSample>(Player, "_lastDepth") })
            { SetField(owner, "<ReceivedTicks>k__BackingField", now); }
            SetField(GetField<TargetFollowController>(Player, "_flightFollow").Route, "<Ticks>k__BackingField", now);
        }

        public void Dispose()
        {
            var follow = GetField<TargetFollowController>(Player, "_flightFollow");
            SetField(follow, "_command", null);
            SetField(_session, "_detectionEnabled", false);
            Player.StopStream();
            Player.Dispose();
            _form.Dispose();
            Peer.Dispose();
            CheckClean(Pipeline);
        }
    }

    // A bright sky over a field, or a dark forest, with a person-sized target where the path ends.
    private static Bitmap OverlayFrame(bool dark)
    {
        var image = new Bitmap(OverlayScene.Width, OverlayScene.Height);
        using (var graphics = Graphics.FromImage(image))
        {
            var horizon = new Rectangle(0, 0, image.Width, 250);
            var ground = new Rectangle(0, 250, image.Width, image.Height - 250);
            using (var sky = new System.Drawing.Drawing2D.LinearGradientBrush(horizon,
                dark ? Color.FromArgb(40, 52, 48) : Color.FromArgb(205, 225, 245),
                dark ? Color.FromArgb(28, 38, 30) : Color.FromArgb(250, 250, 248), 90f))
            { graphics.FillRectangle(sky, horizon); }
            using (var field = new System.Drawing.Drawing2D.LinearGradientBrush(ground,
                dark ? Color.FromArgb(22, 30, 20) : Color.FromArgb(150, 170, 110),
                dark ? Color.FromArgb(36, 44, 28) : Color.FromArgb(110, 130, 80), 90f))
            { graphics.FillRectangle(field, ground); }
            var random = new Random(7);
            using (var trunk = new SolidBrush(dark ? Color.FromArgb(18, 22, 16) : Color.FromArgb(70, 80, 60)))
            {
                for (int tree = 0; tree < (dark ? 40 : 8); tree++)
                {
                    int x = random.Next(image.Width), width = random.Next(8, 30), top = random.Next(60, 220);
                    graphics.FillRectangle(trunk, x, top, width, 260 - top + random.Next(0, 80));
                }
            }
            using (var person = new SolidBrush(dark ? Color.FromArgb(90, 80, 70) : Color.FromArgb(60, 50, 45)))
            { graphics.FillEllipse(person, 694, 380, 16, 16); graphics.FillRectangle(person, 690, 396, 24, 62); }
        }
        return image;
    }

    // Renders the whole overlay set on both scenes, in a 16:9 and a 4:3 control, with each fly follow badge.
    // NOMAD_OVERLAY_PNG names a folder for the PNGs. Each render must show the near pole as a red column and the
    // badge at the top centre of the image.
    private static void OverlaySetRender()
    {
        string folder = Environment.GetEnvironmentVariable("NOMAD_OVERLAY_PNG");
        if (!string.IsNullOrEmpty(folder)) { System.IO.Directory.CreateDirectory(folder); }
        using (var scene = new OverlayScene())
        {
            foreach (var (badge, status) in new[] { ("following", "Following: target 30 m"),
                ("holding", "Follow holding: target not measured."),
                ("predicting", "Following prediction: target hidden 1.0 of 4 s") })
            foreach (bool dark in new[] { false, true })
            foreach (var control in new[] { new Size(1280, 720), new Size(960, 720) })
            {
                scene.Show(OverlayFrame(dark), status);
                string name = (dark ? "forest" : "sky") + "-" + (control.Width == 1280 ? "16x9" : "4x3") + "-" + badge;
                using (var bitmap = RenderVideo(scene.Player, "RenderVideo", control))
                {
                    float scale = control.Width / 1280f, top = (control.Height - 720 * scale) / 2;
                    int red = 0;
                    for (int y = (int)(top + 250 * scale); y < (int)(top + 400 * scale); y++)
                    for (int x = (int)(620 * scale); x < (int)(680 * scale); x++)
                    {
                        var color = bitmap.GetPixel(x, y);
                        if (color.R > 150 && color.G < 100 && color.B < 100) { red++; }
                    }
                    if (!string.IsNullOrEmpty(folder))
                    {
                        bitmap.Save(System.IO.Path.Combine(folder, "overlay-" + name + ".png"),
                            System.Drawing.Imaging.ImageFormat.Png);
                    }
                    Check(red > 20, name + ": the near pole is not a red column (" + red + " red pixels)");
                }
            }
            // The badge is at the top centre of the image, clear of the propellers in the top corners: those pixels
            // change when fly follow stops.
            Bitmap TopCentre(bool following)
            {
                scene.Show(OverlayFrame(false), "Following: target 30 m");
                if (!following) { SetField(GetField<TargetFollowController>(scene.Player, "_flightFollow"), "_command", null); }
                using (var full = RenderVideo(scene.Player, "RenderVideo", new Size(1280, 720)))
                { return full.Clone(new Rectangle(540, 0, 200, 40), full.PixelFormat); }
            }
            using (var active = TopCentre(true))
            {
                using (var stopped = TopCentre(false))
                {
                    int changed = 0;
                    for (int y = 0; y < 40; y++)
                    for (int x = 0; x < 200; x++) { if (active.GetPixel(x, y) != stopped.GetPixel(x, y)) { changed++; } }
                    Check(changed > 200, "The fly follow badge is not at the top centre of the image: " + changed +
                        " pixels changed");
                }
            }
        }
    }

    // UI-thread cost of one repaint of the whole overlay set over a full obstacle memory, with no new frame: the
    // case a repaint without a new frame pays. Reports p50, p95 and bytes allocated per paint.
    private static void OverlayPaintCost()
    {
        using (var scene = new OverlayScene())
        {
            var map = GetField<ObstacleMemory>(scene.Player, "_map");
            OverlayScene.FillMap(map, scene.Epoch, true);
            scene.Show(OverlayFrame(true), "Following: target 30 m");
            var surface = new VideoSurface(scene.Player);
            surface.Measure(new System.Windows.Size(1280, 720));
            surface.Arrange(new System.Windows.Rect(0, 0, 1280, 720));
            // First with the airframe mask being marked (a draft), then with the same mask saved in the profile.
            foreach (bool saved in new[] { false, true })
            {
                if (saved)
                {
                    GetField<VideoInputProfile>(scene.Player, "_input").AirframeMask =
                        GetField<AirframeMask>(scene.Player, "_airframeDraft").Encode();
                    SetField(scene.Player, "_airframeDraft", null);
                }
                var times = new List<double>();
                long bytes = 0;
                for (int paint = 0; paint < 60; paint++)
                {
                    scene.Refresh();
                    var visual = new System.Windows.Media.DrawingVisual();
                    long allocated = GC.GetAllocatedBytesForCurrentThread();
                    var clock = Stopwatch.StartNew();
                    using (var graphics = visual.RenderOpen()) { scene.Player.RenderVideo(surface, graphics); }
                    clock.Stop();
                    if (paint < 10) { continue; }
                    bytes += GC.GetAllocatedBytesForCurrentThread() - allocated;
                    times.Add(clock.Elapsed.TotalMilliseconds);
                }
                times.Sort();
                // The timed paints drew the overlays: the frame is still fresh and the near pole is red.
                scene.Refresh();
                Check(scene.Player.DisplayedVideoFrame.Fresh, "The cost frame went stale");
                using (var bitmap = RenderVideo(scene.Player, "RenderVideo", new Size(1280, 720)))
                {
                    int red = 0;
                    for (int y = 250; y < 400; y++)
                    for (int x = 620; x < 680; x++)
                    { var color = bitmap.GetPixel(x, y); if (color.R > 150 && color.G < 100 && color.B < 100) { red++; } }
                    Check(red > 20, "The cost paint drew no near pole: " + red + " red pixels");
                    // The airframe mask covers the top left corner, from the draft and from the kept saved image.
                    var corner = bitmap.GetPixel(20, 20);
                    Check(corner.R > 80 && corner.R > corner.G + 40, "No airframe mask in the top left corner, " +
                        (saved ? "saved" : "draft") + ": " + corner);
                }
                Console.WriteLine("Overlay paint cost, " + map.Mapped(Stopwatch.GetTimestamp() /
                    (double)Stopwatch.Frequency).Count + " mapped cells: p50 " + times[times.Count / 2].ToString("0.00") +
                    " ms, p95 " + times[(int)(times.Count * .95)].ToString("0.00") + " ms, " + bytes / times.Count +
                    " bytes per paint, airframe mask " + (saved ? "saved" : "draft"));
            }
        }
    }
}
