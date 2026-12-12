// SPDX-License-Identifier: Apache-2.0
using System;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Threading;
using System.Windows.Forms;
using NOMAD.MissionPlanner;
using Newtonsoft.Json.Linq;

internal static partial class VideoLifetimeTests
{
    private static readonly VideoInputProfile GeoCalibration =
        new VideoInputProfile { TrackingCalibrated = true, HorizontalFovDeg = 100 };
    private static readonly Size GeoImage = new Size(1920, 1080);

    // A camera 25 m above flat ground (HOME at 100 m, ground at HOME level).
    private static GroundCameraEstimate GeoCamera(object epoch, double latitude, double longitude, double pitch,
        double roll, double heading, double ground = 0) =>
        new GroundCameraEstimate(epoch, latitude, longitude, 125 + ground, 100, pitch, roll, heading, 1, "test",
            ground, groundSource: "downward rangefinder");

    private static void GroundProjectionTargetHeight()
    {
        var epoch = new object();
        var pixels = new[] { new PointF(960, 540), new PointF(100, 80), new PointF(1820, 1000), new PointF(300, 900),
            new PointF(1700, 150) };
        foreach (double pitch in new[] { -90.0, -87 })
        {
            foreach (double roll in new[] { -5.0, 0, 5 })
            {
                for (double heading = 0; heading < 360; heading += 30)
                {
                    var camera = GeoCamera(epoch, 45, -75, pitch, roll, heading, 3);
                    foreach (double target in new[] { 0.0, 1 })
                    {
                        foreach (var pixel in pixels)
                        {
                            Check(GroundProjection.TryProjectLocal(GeoCalibration, GeoImage, pixel, camera, target,
                                out double north, out double east, out var anchor) &&
                                GroundProjection.TryProject(GeoCalibration, GeoImage, camera, north, east, 25 - target,
                                out var back) && Distance(pixel, back) < .01,
                                "Pixel to ground to pixel failed at pitch " + pitch + ", roll " + roll + ", heading " +
                                heading + ", target " + target + ", pixel " + pixel);
                            GroundProjection.TryCreateAnchor(GeoCalibration, GeoImage, pixel, camera, 3 + target,
                                out var expected);
                            Check(anchor.Latitude == expected.Latitude && anchor.Longitude == expected.Longitude &&
                                anchor.AltitudeMslMeters == 103 + target, "The local anchor differs from TryCreateAnchor");
                        }
                    }
                }
            }
        }
        var nadir = GeoCamera(epoch, 45, -75, -90, 0, 0);
        Check(GroundProjection.TryProjectLocal(GeoCalibration, GeoImage, new PointF(960, 540), nadir, 0,
            out double n0, out double e0, out _) && Math.Abs(n0) < 1e-9 && Math.Abs(e0) < 1e-9,
            "The image centre at nadir is not the point below the camera");

        // A raised surface 1 m above the ground, 10 m from the point below the camera: projected to the ground it
        // reads 25/24 too far (4.2 %); projected to its own height it is exact.
        Check(GroundProjection.TryProject(GeoCalibration, GeoImage, nadir, 8, 6, 24, out var raised),
            "The raised surface is not in the image");
        GroundProjection.TryProjectLocal(GeoCalibration, GeoImage, raised, nadir, 0, out double gn, out double ge, out _);
        Check(Math.Abs(Math.Sqrt(gn * gn + ge * ge) - 10 * 25 / 24.0) < 1e-6,
            "Ground projection of the raised surface lost its expected radial error: " + Math.Sqrt(gn * gn + ge * ge));
        Check(GroundProjection.TryProjectLocal(GeoCalibration, GeoImage, raised, nadir, 1, out double tn, out double te,
            out _) && Math.Abs(tn - 8) < 1e-6 && Math.Abs(te - 6) < 1e-6,
            "A 1 m target height did not remove the radial error: " + tn + ", " + te);

        var uncalibrated = new VideoInputProfile { TrackingCalibrated = false, HorizontalFovDeg = 100 };
        Check(!GroundProjection.TryProjectLocal(uncalibrated, GeoImage, new PointF(960, 540), nadir, 0, out _, out _,
            out _), "An uncalibrated camera projected a pixel");
        Check(!GroundProjection.TryProjectLocal(GeoCalibration, GeoImage, new PointF(960, 540),
            GeoCamera(epoch, 45, -75, -1, 0, 0), 0, out _, out _, out _), "A shallow ray was projected");
        foreach (double target in new[] { 24.5, double.NaN, -200 })
        {
            Check(!GroundProjection.TryProjectLocal(GeoCalibration, GeoImage, new PointF(960, 540), nadir, target,
                out _, out _, out _), "Target height " + target + " was accepted");
        }
        Check(!GroundProjection.TryProjectLocal(GeoCalibration, GeoImage, new PointF(960, 540), null, 0, out _, out _,
            out _), "A missing camera pose was accepted");
    }

    // Latitude and longitude of a point north and east of another (flat earth, as GeoMath.Offset).
    private static void GeoAt(double latitude, double longitude, double north, double east, out double toLatitude,
        out double toLongitude)
    {
        toLatitude = latitude + north / 6378137 * 180 / Math.PI;
        toLongitude = longitude + east / (6378137 * Math.Cos(latitude * Math.PI / 180)) * 180 / Math.PI;
    }

    // A camera whose true pose sees the objects; the snapshot gets its reported pose (with GNSS and heading error).
    private static PointF GeoTruePixel(GroundCameraEstimate truth, double cameraNorth, double cameraEast,
        double north, double east)
    {
        Check(GroundProjection.TryProject(GeoCalibration, GeoImage, truth, north - cameraNorth, east - cameraEast, 25,
            out var pixel), "A test object is outside the true camera view");
        return pixel;
    }

    private static void GeoSnapshotMarksAndGhosts()
    {
        var epoch = new object();
        const double latitude = 45, longitude = -75;
        var objects = new[] { new LocalPoint(2, 3), new LocalPoint(-4, 6), new LocalPoint(5, -7),
            new LocalPoint(10, 12), new LocalPoint(60, 60), new LocalPoint(63, 68) };
        var set = new GeoSnapshotSet();
        var cameraA = GeoCamera(epoch, latitude, longitude, -90, 0, 0);
        var a = set.Add(cameraA, GeoImage, 1, DateTime.UtcNow, 0, "steady", new string[0]);
        foreach (var item in objects.Take(3))
        {
            Check(set.Mark(a, GeoCalibration, GeoTruePixel(cameraA, 0, 0, item.North, item.East)) == null,
                "A mark in the first frame was refused");
        }
        Check(set.Entities().Select(entity => entity.Number).SequenceEqual(new[] { 1, 2, 3 }) &&
            a.Marks.All(mark => !mark.Linked), "First-frame marks must be new objects 1 to 3");
        Check(set.Mark(a, GeoCalibration, a.Marks[0].Pixel) != null && a.Marks.Count == 3,
            "A second click on a mark added a mark");

        // Frame B: the camera is 6 m east, but its GNSS reads 1.5 m north of the truth and its heading 2° high.
        var trueB = GeoCamera(epoch, latitude, longitude, -90, 0, 30);
        GeoAt(latitude, longitude, 1.5, 6, out double readLatitude, out double readLongitude);
        var b = set.Add(GeoCamera(epoch, readLatitude, readLongitude, -90, 0, 32), GeoImage, 2, DateTime.UtcNow, 0,
            "steady", new string[0]);
        var ghosts = set.Ghosts(b, GeoCalibration);
        Check(ghosts.Select(ghost => ghost.Number).SequenceEqual(new[] { 1, 2, 3 }), "Frame B must show 3 ghosts");
        foreach (var ghost in ghosts)
        {
            var truth = GeoTruePixel(trueB, 0, 6, objects[ghost.Number - 1].North, objects[ghost.Number - 1].East);
            double ring = ghost.Ring.Max(point => Distance(point, ghost.Pixel));
            Check(ghost.Ring.Length == 48 && Distance(ghost.Pixel, truth) < ring,
                "Ghost " + ghost.Number + " is " + Distance(ghost.Pixel, truth) + " px from the object, outside its " +
                ring + " px ring");
        }
        Check(set.Mark(b, GeoCalibration, GeoTruePixel(trueB, 0, 6, objects[0].North, objects[0].East)) == null &&
            b.Marks[0].Number == 1 && b.Marks[0].Linked, "A click on a ghost did not link to its object");
        Check(set.Mark(b, GeoCalibration, GeoTruePixel(trueB, 0, 6, objects[3].North, objects[3].East)) == null &&
            b.Marks[1].Number == 4 && !b.Marks[1].Linked, "A click away from the ghosts did not add a new object");
        Check(set.Ghosts(b, GeoCalibration).Select(ghost => ghost.Number).SequenceEqual(new[] { 2, 3 }),
            "A marked object still shows as a ghost");
        var first = set.Entities()[0];
        var nearer = Distance(a.Marks[0].Pixel, new PointF(960, 540)) <= Distance(b.Marks[0].Pixel, new PointF(960, 540))
            ? a : b;
        Check(ReferenceEquals(first.Snapshot, nearer), "Object 1 does not take its position from the frame where its " +
            "mark is nearest the image centre");

        // Frame C: GNSS 5 m east and heading 10° high. Two objects marked only here keep their true distance.
        var trueC = GeoCamera(epoch, latitude, longitude, -90, 0, 0);
        GeoAt(latitude, longitude, 61, 69, out readLatitude, out readLongitude);
        var c = set.Add(GeoCamera(epoch, readLatitude, readLongitude, -90, 0, 10), GeoImage, 3, DateTime.UtcNow, 0,
            "steady", new string[0]);
        foreach (var item in objects.Skip(4))
        { Check(set.Mark(c, GeoCalibration, GeoTruePixel(trueC, 61, 64, item.North, item.East)) == null, "Frame C mark"); }
        var entities = set.Entities();
        double measured = GeoCluster.Distance(entities[4].Position, entities[5].Position);
        double expected = GeoCluster.Distance(objects[4], objects[5]);
        Check(entities.Count == 6 && Math.Abs(measured - expected) < 1e-4,
            "The distance of two objects in one frame changed with GNSS and heading error: " + measured + " m, not " +
            expected);

        var report = set.Groups(entities);
        var pins = set.MapPins(entities, report);
        Check(pins.Count(pin => pin.RadiusMeters == 0) == 6 &&
            pins.Count(pin => pin.RadiusMeters > 0) == report.Connected.Count(group => group.RadiusMeters > 0) &&
            pins[0].Label == "#1" && Math.Abs(pins[0].Latitude - entities[0].Mark.Latitude) < 1e-12,
            "The map pins do not match the objects and groups");
        Check(set.Unmark(b, b.Marks[1].Pixel) && set.Entities().Count == 5 && !set.Unmark(b, new PointF(5, 5)),
            "Removing a mark failed or removed a mark that was not there");

        Check(GeoSnapshotSet.Hover(.3, 2, cameraA, null, out var issues) ==
            "Hover 0.3 m/s, 2.0°/s; ground: downward rangefinder; mount: autopilot report" && issues.Count == 0,
            "A steady hover reported a problem");
        GeoSnapshotSet.Hover(1.2, 8, null, "no recent aircraft position", out issues);
        Check(issues.SequenceEqual(new[] { "moving 1.2 m/s", "turning 8.0°/s",
            "no camera pose (no recent aircraft position)" }), "Hover problems: " + string.Join(", ", issues));
        var homeLevel = new GroundCameraEstimate(epoch, 45, 0, 125, 100, -90, 0, 0, 1,
            "Estimated NOMAD servo gimbal command / body angles", 0, groundSource: "HOME level");
        Check(GeoSnapshotSet.Hover(double.NaN, double.NaN, homeLevel, null, out issues).EndsWith("mount: NOMAD command") &&
            issues.SequenceEqual(new[] { "no ground speed", "no turn rate", "ground height is HOME level, not measured" }),
            "Unmeasured hover inputs were not reported: " + string.Join(", ", issues));
    }

    // A live player: freeze, mark by mouse and by call, Space, save, then a profile change clears and saves.
    private static void GeoSnapshotsInPlayer()
    {
        string directory = Path.Combine(Path.GetTempPath(), "NOMAD-Geo-" + Guid.NewGuid().ToString("N"));
        try
        {
            using (var peer = new TrackingPeer())
            using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
                Location = new Point(-2000, -2000), Size = new Size(800, 600) })
            {
                var profile = new VideoInputProfile { Name = "Geo", Url = "udp://@:5600", TrackingCalibrated = true,
                    TrackingMaxRateDegSec = 60 };
                UseServoGimbal(peer, profile);
                GimbalController.SetTargetAngles(-45, 0);
                var command = GimbalController.RequestTrackingTargetAsync(-45, 0, OutputController.Generation,
                    GimbalController.ManualRevision, () => true);
                peer.Until(() => command.IsCompleted, "geo frame pose"); Check(command.Result.Submitted, "No pose");
                peer.Pump(3100); peer.MotionPosition(45, 0, 200, 100); peer.Pump(20);
                var pipeline = new FakeVideoPipeline();
                using (var player = new EmbeddedVideoPlayer(profile, true, CancellationToken.None, () => pipeline,
                    peer.Config, createTracker: (token, mode) => new FakeVisualTracker()))
                {
                    player.GeoDirectory = directory;
                    form.Controls.Add(WpfUi.Host(player)); form.Show();
                    player.StartStream(); Wait(pipeline.ReadEntered, "geo source");
                    ClickVideoButton(FindVideoButton(player, "Geo snapshots"));
                    Check(player.VideoControls.GeoBar.Visibility == System.Windows.Visibility.Visible,
                        "Geo snapshots did not open its bar");
                    Check(player.FreezeGeoSnapshot() == "Play live video before you freeze a frame.",
                        "A freeze without a frame was not refused");
                    peer.MotionPosition(45, 0, 200, 100); peer.Pump(20);
                    PlayerVisionFrame(player, pipeline, Color.Black);
                    player.VideoControls.GeoTargetHeight.Text = "high";
                    Check(player.FreezeGeoSnapshot() == "Enter a target height from -5 to 50 m.", "A bad height was used");
                    player.VideoControls.GeoTargetHeight.Text = "0";
                    Check(player.FreezeGeoSnapshot() == null && player.GeoShown?.Number == 1 &&
                        player.GeoShown.Camera.PitchDegrees < -40, "The first freeze failed: " +
                        player.DisplayedVideoFrame.Motion?.CameraGap);
                    Check(player.AddGeoMark(new PointF(30, 40)) == null && player.AddGeoMark(new PointF(70, 40)) == null,
                        "Marks on the frozen frame were refused");
                    // A right click on a mark removes it and a left click adds one: no target selection, no command.
                    var surface = GetField<VideoSurface>(player, "_surface");
                    player.UpdateLayout();
                    var area = VideoGeometry.ImageRectangle(player.GeoShown.Image, surface.Viewport);
                    Point View(float x, float y) => new Point((int)Math.Round(area.X + x * area.Width / 100),
                        (int)Math.Round(area.Y + y * area.Height / 80));
                    player.SelectionDown(surface, System.Windows.Input.MouseButton.Right, View(70, 40), 1);
                    Check(player.GeoShown.Marks.Count == 1, "A right click did not remove the mark");
                    player.SelectionDown(surface, System.Windows.Input.MouseButton.Left, View(50, 20), 1);
                    player.SelectionUp(surface, System.Windows.Input.MouseButton.Left, View(50, 20));
                    Check(player.GeoShown.Marks.Count == 2 && !player.SelectedRegion.HasValue &&
                        player.SubmittedTrackingCommands == 0, "A left click selected a target instead of a mark");
                    // The frozen black frame shows its marks: a ring around mark 1 at image (30, 40), 5x scale.
                    using (var image = RenderVideo(player, "RenderVideo", new Size(500, 400)))
                    {
                        bool ring = false;
                        for (int x = 140; x <= 160 && !ring; x++)
                        {
                            for (int y = 190; y <= 210 && !ring; y++)
                            { var color = image.GetPixel(x, y); ring = color.R + color.G + color.B > 150; }
                        }
                        Check(ring, "The frozen frame does not show mark 1");
                    }
                    int circles = player.GeoReport.Connected.Count(group => group.RadiusMeters > 0);
                    Check(player.GeoPins.Count == 2 + circles, "The map pins do not follow the marks");
                    // Space freezes the next live frame; the first snapshot keeps its marks.
                    peer.MotionPosition(45, 0, 200, 100); peer.Pump(20);
                    PlayerVisionFrame(player, pipeline, Color.Black);
                    var source = System.Windows.PresentationSource.FromVisual(player.VideoControls);
                    player.VideoControls.RaiseEvent(new System.Windows.Input.KeyEventArgs(
                        System.Windows.Input.Keyboard.PrimaryDevice, source, Environment.TickCount,
                        System.Windows.Input.Key.Space) { RoutedEvent = System.Windows.Input.Keyboard.PreviewKeyDownEvent });
                    Check(player.GeoSnapshots.Snapshots.Count == 2 && player.GeoShown.Number == 2 &&
                        player.GeoSnapshots.Snapshots[0].Marks.Count == 2, "Space did not freeze a second frame");
                    Check(player.ExportGeo() == null, "Save refused");
                    WaitUi(player.GeoWrites, "geo snapshot files");
                    string folder = player.GeoFolder;
                    foreach (string name in new[] { "snapshot_1.png", "snapshot_1.json", "snapshot_2.png",
                        "snapshot_2.json" })
                    { Check(File.Exists(Path.Combine(folder, name)), name + " was not written"); }
                    var json = JObject.Parse(File.ReadAllText(Path.Combine(folder, "snapshot_1.json")));
                    Check((int)json["Snapshot"] == 1 && ((JArray)json["Marks"]).Count == 2 &&
                        Math.Abs((double)json["Pose"]["LatitudeDeg"] - 45) < 1e-6 &&
                        (string)json["Pose"]["GroundSource"] != null && json["Groups"]["Groups"] != null,
                        "The snapshot JSON lacks its pose, marks or groups");
                    // A new mark after Save, then a profile change: the snapshots are saved and cleared.
                    player.ShowGeoLive();
                    Check(player.AddGeoMark(new PointF(50, 50)) == "Freeze a frame first.", "A live frame took a mark");
                    peer.MotionPosition(45, 0, 200, 100); peer.Pump(20);
                    PlayerVisionFrame(player, pipeline, Color.Black);
                    Check(player.FreezeGeoSnapshot() == null, "The third freeze failed");
                    OutputController.UpdateSettings(peer.Config);
                    Tick(player);
                    Check(player.GeoSnapshots.Snapshots.Count == 0 && player.GeoShown == null &&
                        player.GeoPins.Count == 0 && player.TrackingStatus.Contains("profile changed"),
                        "A profile change did not clear the geo snapshots: " + player.TrackingStatus);
                    WaitUi(player.GeoWrites, "geo snapshot files after the clear");
                    Check(File.Exists(Path.Combine(folder, "snapshot_3.json")),
                        "The clear did not save the unsaved snapshot");
                }
            }
        }
        finally { if (Directory.Exists(directory)) { Directory.Delete(directory, true); } }
    }
}
