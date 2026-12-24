// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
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

    // Ghosts at their own height, only inside the image, and linked by ground distance, not by ring pixels.
    private static void GeoGhostsOnGround()
    {
        var epoch = new object();
        const double latitude = 45, longitude = -75;
        var set = new GeoSnapshotSet();
        var a = set.Add(GeoCamera(epoch, latitude, longitude, -90, 0, 0), GeoImage, 1, DateTime.UtcNow, 0, "", new string[0]);
        Check(set.Mark(a, GeoCalibration, GeoTruePixel(a.Camera, 0, 0, 5, 4)) == null, "Mark of object 1");

        // Frame B: same place, ground 3 m higher below the camera. Object 1 stays at its own height, 28 m below.
        var b = set.Add(GeoCamera(epoch, latitude, longitude, -90, 0, 0, 3), GeoImage, 2, DateTime.UtcNow, 0, "",
            new string[0]);
        var ghost = set.Ghosts(b, GeoCalibration).Single();
        Check(GroundProjection.TryProject(GeoCalibration, GeoImage, b.Camera, 5, 4, 28, out var truth) &&
            Distance(ghost.Pixel, truth) < .05, "The ghost did not project at its own height: " +
            Distance(ghost.Pixel, truth) + " px from the object");

        // Frame C: 100 m east. Object 1 is far outside the image: no ghost.
        GeoAt(latitude, longitude, 0, 100, out double eastLatitude, out double eastLongitude);
        var c = set.Add(GeoCamera(epoch, eastLatitude, eastLongitude, -90, 0, 0), GeoImage, 3, DateTime.UtcNow, 0, "",
            new string[0]);
        Check(set.Ghosts(c, GeoCalibration).Count == 0, "A ghost outside the image was shown");

        // Frame F at the first camera, target height 5 m: a click on the ghost of object 1 links on the ghost's own
        // plane (the click on the 5 m plane is 1 m from it, not 2 m).
        var f = set.Add(GeoCamera(epoch, latitude, longitude, -90, 0, 0), GeoImage, 6, DateTime.UtcNow, 5, "",
            new string[0]);
        var ghostOne = set.Ghosts(f, GeoCalibration).Single(item => item.Number == 1);
        Check(set.Mark(f, GeoCalibration, ghostOne.Pixel) == null && f.Marks.Single().Number == 1 && f.Marks[0].Linked,
            "A click on a ghost from another target height did not link to it");
        set.Unmark(f, ghostOne.Pixel);

        // Object 2 marked 20 m north at nadir; frame D looks at it from the origin at 35° down.
        GeoAt(latitude, longitude, 20, 0, out double northLatitude, out double northLongitude);
        var e = set.Add(GeoCamera(epoch, northLatitude, northLongitude, -90, 0, 0), GeoImage, 4, DateTime.UtcNow, 0, "",
            new string[0]);
        Check(set.Mark(e, GeoCalibration, GeoTruePixel(e.Camera, 20, 0, 30, 2)) == null, "Mark of object 2");
        var d = set.Add(GeoCamera(epoch, latitude, longitude, -35, 0, 0), GeoImage, 5, DateTime.UtcNow, 0, "",
            new string[0]);
        var ring = set.Ghosts(d, GeoCalibration).Single(item => item.Number == 2);
        double ringPixels = ring.Ring.Max(point => Distance(point, ring.Pixel));
        // A point 2.8 m from the object on the ground but nearer than the ring in pixels (the far side of an
        // oblique ring is short).
        PointF far = PointF.Empty;
        for (double angle = 0; angle < 360 && far.IsEmpty; angle += 15)
        {
            double north = ring.North + 2.8 * Math.Cos(angle * Math.PI / 180);
            double east = ring.East + 2.8 * Math.Sin(angle * Math.PI / 180);
            if (GroundProjection.TryProject(GeoCalibration, GeoImage, d.Camera, north, east, 25, out var pixel) &&
                Distance(pixel, ring.Pixel) < ringPixels) { far = pixel; }
        }
        Check(!far.IsEmpty, "No test point is 2.8 m away and inside the ring in pixels");
        Check(set.Mark(d, GeoCalibration, far) == null && d.Marks.Single().Number == 3 && !d.Marks[0].Linked,
            "A click 2.8 m from a ghost on the ground linked to it");
        Check(GroundProjection.TryProject(GeoCalibration, GeoImage, d.Camera, ring.North + 1, ring.East, 25,
            out var near) && set.Mark(d, GeoCalibration, near) == null && d.Marks[1].Number == 2 && d.Marks[1].Linked,
            "A click 1 m from a ghost on the ground did not link to it");
    }

    // Marked objects on a live frame from a moved, oblique pose; a click picks the nearest ring; labels and Done.
    private static void GeoLiveMarkersAndPick()
    {
        var epoch = new object();
        const double latitude = 45, longitude = -75;
        var set = new GeoSnapshotSet();
        var a = set.Add(GeoCamera(epoch, latitude, longitude, -90, 0, 0), GeoImage, 1, DateTime.UtcNow, 0, "",
            new string[0]);
        var objects = new[] { new LocalPoint(5, 4), new LocalPoint(8, 4) };
        foreach (var item in objects)
        { Check(set.Mark(a, GeoCalibration, GeoTruePixel(a.Camera, 0, 0, item.North, item.East)) == null, "Mark"); }

        // The live camera is 40 m south and 3 m west, 30° down, heading 20° and rolled 2°.
        GeoAt(latitude, longitude, -40, -3, out double liveLatitude, out double liveLongitude);
        var live = GeoCamera(epoch, liveLatitude, liveLongitude, -30, 2, 20);
        var markers = GeoSnapshotSet.LiveMarkers(set.Entities(), live, GeoImage, GeoCalibration);
        Check(markers.Count == 2, "The live frame must show both objects: " + markers.Count);
        PointF Live(double north, double east)
        {
            Check(GroundProjection.TryProject(GeoCalibration, GeoImage, live, north + 40, east + 3, 25, out var pixel),
                "A test point is outside the live view");
            return pixel;
        }
        for (int index = 0; index < 2; index++)
        {
            var truth = Live(objects[index].North, objects[index].East);
            Check(markers[index].Number == index + 1 && Distance(markers[index].Pixel, truth) < .5 &&
                markers[index].Ring.Length == 48, "Live marker " + (index + 1) + " is " +
                Distance(markers[index].Pixel, truth) + " px from the object");
        }
        Check(GeoSnapshotSet.Pick(markers, live, GeoImage, GeoCalibration, Live(6, 4))?.Number == 1 &&
            GeoSnapshotSet.Pick(markers, live, GeoImage, GeoCalibration, Live(7.2, 4))?.Number == 2 &&
            GeoSnapshotSet.Pick(markers, live, GeoImage, GeoCalibration, Live(5, 7.5)) == null,
            "A click did not pick the nearest ring, or picked an object 3.5 m away");
        GeoAt(latitude, longitude, 200, 0, out double farLatitude, out double farLongitude);
        var far = GeoCamera(epoch, farLatitude, farLongitude, -90, 0, 0);
        Check(GeoSnapshotSet.LiveMarkers(set.Entities(), far, GeoImage, GeoCalibration).Count == 0,
            "Objects outside the live image were shown");
        // 400 m away the ray is 3.6° below the horizon: no ground point, so a click picks by its centre pixel.
        GeoAt(latitude, longitude, -400, 4, out double distantLatitude, out double distantLongitude);
        var distant = GeoCamera(epoch, distantLatitude, distantLongitude, -10, 0, 0);
        var small = GeoSnapshotSet.LiveMarkers(set.Entities(), distant, GeoImage, GeoCalibration);
        Check(small.Count == 2, "The distant objects are not in the view: " + small.Count);
        var dot = small[0].Pixel;
        Check(GeoSnapshotSet.Pick(small, distant, GeoImage, GeoCalibration, new PointF(dot.X - 3, dot.Y - 10)) != null &&
            GeoSnapshotSet.Pick(small, distant, GeoImage, GeoCalibration, new PointF(dot.X, dot.Y - 40)) == null,
            "A click on a far marker's centre did not pick it, or a click 40 px away did");

        Check(set.SetLabel(1, "  doe  ") == null && set.Label(1) == "doe" && set.Name(1) == "#1 doe" &&
            set.SetLabel(1, "abcdefghijklmnopq") != null && set.Label(1) == "doe" &&
            set.SetLabel(1, "abcdefghijklmnop") == null && set.SetLabel(9, "x") != null &&
            set.SetLabel(1, "a\tb") != null && set.SetLabel(1, "a\nb") != null,
            "Labels must be trimmed, one line, at most 16 characters and only for marked objects");
        set.SetDone(2, true);
        var pins = set.MapPins(set.Entities(), set.Groups(set.Entities()));
        Check(set.Done(2) && !set.Done(1) && pins[1].Done && !pins[0].Done && pins[0].Label == "#1 abcdefghijklmnop",
            "Done and labels do not reach the map pins");
    }

    // A live player: freeze, mark by mouse and by call, Space, save, then a profile change clears and saves.
    private static void GeoSnapshotsInPlayer()
    {
        string directory = Path.Combine(Path.GetTempPath(), "NOMAD-Geo-" + Guid.NewGuid().ToString("N"));
        string lastFolder = null;
        EmbeddedVideoPlayer closed = null;
        try
        {
            using (var peer = new TrackingPeer())
            using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
                Location = new Point(-2000, -2000), Size = new Size(800, 600) })
            {
                var profile = new VideoInputProfile { Name = "Geo", Url = OwnAddress(), TrackingCalibrated = true,
                    TrackingMaxRateDegSec = 60 };
                UseServoGimbal(peer, profile);
                SentAngles(-45);
                var command = GimbalController.RequestTrackingTargetAsync(-45, 0, OutputController.Generation,
                    GimbalController.ManualRevision, () => true);
                peer.Until(() => command.IsCompleted, "geo frame pose"); Check(command.Result.Submitted, "No pose");
                peer.Pump(3100); peer.Position(45, 0, 200, 100);
                var pipeline = new FakeVideoPipeline();
                using (var player = new EmbeddedVideoPlayer(profile, true, CancellationToken.None, () => pipeline,
                    peer.Config, createTracker: (token, mode) => new FakeVisualTracker()))
                {
                    // NOMAD refuses a frame that is over 0.5 s old. When the computer stops for that long, the step gets a
                    // new frame. A step that fails without a stop is not tried again.
                    void OnNewFrame(Func<bool> step, double altitude = 200, double home = 100)
                    {
                        var total = Stopwatch.StartNew();
                        var turn = new Stopwatch();
                        do
                        {
                            turn.Restart();
                            peer.Position(45, 0, altitude, home); PlayerVisionFrame(player, pipeline, Color.Black);
                        }
                        while (!step() && turn.ElapsedMilliseconds > 500 && total.ElapsedMilliseconds < 30000);
                    }
                    player.GeoDirectory = directory;
                    form.Controls.Add(WpfUi.Host(player)); form.Show();
                    player.StartStream(); Wait(pipeline.ReadEntered, "geo source");
                    ClickVideoButton(FindVideoButton(player, "Geo snapshots"));
                    Check(player.VideoControls.GeoBar.Visibility == System.Windows.Visibility.Visible,
                        "Geo snapshots did not open its bar");
                    Check(player.FreezeGeoSnapshot() == "Play live video before you freeze a frame.",
                        "A freeze without a frame was not refused");
                    const string badHeight = "Enter a target height from -5 to 50 m.";
                    string refusal = null;
                    bool Freeze() => (refusal = player.FreezeGeoSnapshot()) == null;
                    player.VideoControls.GeoTargetHeight.Text = "high";
                    OnNewFrame(() => !Freeze() && refusal == badHeight);
                    Check(refusal == badHeight, "A bad height was not refused: " + refusal);
                    // 40 m above HOME level ground: a 45 m target height is above the camera.
                    const string tooLow = "The camera must be at least 1 m above the target height.";
                    player.VideoControls.GeoTargetHeight.Text = "45";
                    OnNewFrame(() => !Freeze() && refusal == tooLow, 140);
                    Check(refusal == tooLow &&
                        player.GeoSnapshots.Snapshots.Count == 0, "A target height above the camera was used: " + refusal +
                        " Camera altitude " + player.DisplayedVideoFrame.Motion?.Camera?.AltitudeMslMeters + " m");
                    player.VideoControls.GeoTargetHeight.Text = "0";
                    OnNewFrame(Freeze);
                    Check(refusal == null && player.GeoShown?.Number == 1 &&
                        player.GeoShown.Camera.PitchDegrees < -40, "The first freeze failed: " + refusal + " " +
                        player.DisplayedVideoFrame.Motion?.CameraGap);
                    PlayerVisionFrame(player, pipeline, Color.Red);
                    CheckSnapshot(player, directory, player.GeoShown.ReceivedUtc, Color.Black);
                    Check(player.AddGeoMark(new PointF(30, 40)) == null && player.AddGeoMark(new PointF(70, 40)) == null,
                        "Marks on the frozen frame were refused");
                    // A right click on a mark removes it and a left click adds one: no target selection, no command.
                    var surface = GetField<VideoSurface>(player, "_surface");
                    player.UpdateLayout();
                    var area = VideoGeometry.ImageRectangle(player.GeoShown.Image, surface.Viewport);
                    Point View(float x, float y) => new Point((int)Math.Round(area.X + x * area.Width / 100),
                        (int)Math.Round(area.Y + y * area.Height / 80));
                    // The pick distance is 16 view pixels: a right click 30 view pixels away keeps the mark.
                    Check(area.Width > 200, "The test view is too small: " + area.Width);
                    player.SelectionDown(surface, System.Windows.Input.MouseButton.Right,
                        View(70 + 30f * 100 / area.Width, 40), 1);
                    Check(player.GeoShown.Marks.Count == 2, "A right click 30 view pixels from a mark removed it");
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
                    var source = System.Windows.PresentationSource.FromVisual(player.VideoControls);
                    OnNewFrame(() =>
                    {
                        player.VideoControls.RaiseEvent(new System.Windows.Input.KeyEventArgs(
                            System.Windows.Input.Keyboard.PrimaryDevice, source, Environment.TickCount,
                            System.Windows.Input.Key.Space)
                        { RoutedEvent = System.Windows.Input.Keyboard.PreviewKeyDownEvent });
                        return player.GeoSnapshots.Snapshots.Count == 2;
                    });
                    Check(player.GeoSnapshots.Snapshots.Count == 2 && player.GeoShown.Number == 2 &&
                        player.GeoSnapshots.Snapshots[0].Marks.Count == 2, "Space did not freeze a second frame");
                    Check(player.ExportGeo() == null && player.VideoControls.GeoHint.Text.StartsWith("Saving in "),
                        "Save refused, or it said saved before the write: " + player.VideoControls.GeoHint.Text);
                    WaitUi(player.GeoWrites, "geo snapshot files");
                    WaitUi(() => player.VideoControls.GeoHint.Text.StartsWith("Saved in "), "the saved hint");
                    string folder = player.GeoFolder;
                    foreach (string name in new[] { "snapshot_1.png", "snapshot_1.json", "snapshot_2.png",
                        "snapshot_2.json" })
                    { Check(File.Exists(Path.Combine(folder, name)), name + " was not written"); }
                    var json = JObject.Parse(File.ReadAllText(Path.Combine(folder, "snapshot_1.json")));
                    Check((int)json["Snapshot"] == 1 && ((JArray)json["Marks"]).Count == 2 &&
                        Math.Abs((double)json["Pose"]["LatitudeDeg"] - 45) < 1e-6 &&
                        (string)json["Pose"]["GroundSource"] != null && json["Groups"]["Groups"] != null,
                        "The snapshot JSON lacks its pose, marks or groups");
                    // A failed save says so, keeps the earlier file and stays unsaved (the clear below saves it).
                    string second = Path.Combine(folder, "snapshot_2.json");
                    Check(player.AddGeoMark(new PointF(50, 60)) == null, "A mark on frame 2 was refused");
                    File.SetAttributes(second, FileAttributes.ReadOnly);
                    try
                    {
                        Check(player.ExportGeo() == null, "The second save was refused");
                        WaitUi(() => player.VideoControls.GeoHint.Text.Contains("could not be saved"),
                            "the failed save hint");
                    }
                    finally { File.SetAttributes(second, FileAttributes.Normal); }
                    Check(((JArray)JObject.Parse(File.ReadAllText(second))["Marks"]).Count == 0 &&
                        !File.Exists(second + ".tmp"), "A failed save changed the earlier file or left a temporary file");
                    // A new mark after Save, then a profile change: the snapshots are saved and cleared.
                    player.ShowGeoLive();
                    Check(player.AddGeoMark(new PointF(50, 50)) == "Freeze a frame first.", "A live frame took a mark");
                    // Marks on the live video: the pose is that of the frozen frames, so each marker is on its mark.
                    var objects = player.GeoSnapshots.Entities();
                    OnNewFrame(() => player.GeoLiveGap == null && player.GeoLiveMarkers.Count == objects.Count);
                    Check(player.GeoLiveGap == null && player.GeoLiveMarkers.Count == objects.Count,
                        "The live video does not show every object: " + player.GeoLiveGap);
                    var one = objects[0];
                    var other = objects[1];
                    var clickTimer = new Func<System.Windows.Threading.DispatcherTimer>(() =>
                        GetField<System.Windows.Threading.DispatcherTimer>(player, "_clickTimer"));
                    // The hint of the failed save was two lines, so the video is now higher. That layout can still wait.
                    player.UpdateLayout();
                    area = VideoGeometry.ImageRectangle(player.DisplayedVideoFrame.Image.Size, surface.Viewport);
                    // A click outside the markers arms a pending target click; a click on a marker drops it.
                    bool waited = false;
                    OnNewFrame(() =>
                    {
                        clickTimer()?.Stop();
                        player.SelectionDown(surface, System.Windows.Input.MouseButton.Left, View(2, 2), 1);
                        player.SelectionUp(surface, System.Windows.Input.MouseButton.Left, View(2, 2));
                        waited = clickTimer()?.IsEnabled == true;
                        player.SelectionDown(surface, System.Windows.Input.MouseButton.Left,
                            View(one.Mark.Pixel.X, one.Mark.Pixel.Y), 1);
                        return waited && player.GeoSelected == one.Number;
                    });
                    Check(waited, "A click outside the markers did not wait as a target click");
                    Check(player.GeoSelected == one.Number && GetField<VideoSurface>(player, "_dragSurface") == null &&
                        !clickTimer().IsEnabled &&
                        player.VideoControls.GeoObjectEditor.Visibility == System.Windows.Visibility.Visible,
                        "A click on a live marker did not select its object or kept the pending target click");
                    // With the keys in the label box, a click on a marker gives them back to the video (Space).
                    // The editor row made the video shorter: map image points to the new view.
                    player.UpdateLayout();
                    area = VideoGeometry.ImageRectangle(player.DisplayedVideoFrame.Image.Size, surface.Viewport);
                    bool typing = false;
                    OnNewFrame(() =>
                    {
                        player.VideoControls.GeoLabel.Focus();
                        typing = player.VideoControls.GeoLabel.IsKeyboardFocused;
                        player.SelectionDown(surface, System.Windows.Input.MouseButton.Left,
                            View(one.Mark.Pixel.X, one.Mark.Pixel.Y), 1);
                        return typing && surface.IsKeyboardFocused;
                    });
                    Check(typing && surface.IsKeyboardFocused, "A click on a marker left the keys in the label box: " +
                        "label " + typing + ", video " + surface.IsKeyboardFocused);
                    // A double click is fullscreen, and airframe marking paints: neither selects a marker.
                    player.SelectionDown(surface, System.Windows.Input.MouseButton.Left,
                        View(other.Mark.Pixel.X, other.Mark.Pixel.Y), 2);
                    WaitUi(() => GetField<Form>(player, "_fullscreenForm") != null, "fullscreen from a double click");
                    player.ToggleFullscreen();
                    player.UpdateLayout();
                    area = VideoGeometry.ImageRectangle(player.DisplayedVideoFrame.Image.Size, surface.Viewport);
                    string gap = null;
                    OnNewFrame(() =>
                    {
                        gap = player.GeoLiveGap; player.BeginAirframeMarking();
                        return gap == null && player.MarkingAirframe;
                    });
                    Check(gap == null, "The live markers did not return: " + gap);
                    Check(player.MarkingAirframe, "Airframe marking did not start: " + player.TrackingStatus);
                    player.SelectionDown(surface, System.Windows.Input.MouseButton.Left,
                        View(other.Mark.Pixel.X, other.Mark.Pixel.Y), 1);
                    player.SelectionUp(surface, System.Windows.Input.MouseButton.Left,
                        View(other.Mark.Pixel.X, other.Mark.Pixel.Y));
                    player.CancelAirframeMarking();
                    Check(player.GeoSelected == one.Number, "A double click or an airframe stroke selected a marker");
                    // The label and Done apply by themselves: a refused label does not block Done.
                    player.VideoControls.GeoLabel.Text = "  doe ";
                    player.VideoControls.GeoLabel.Text = "abcdefghijklmnopq";
                    player.VideoControls.GeoDone.IsChecked = true;
                    Check(player.GeoSnapshots.Label(one.Number) == "doe" && player.GeoSnapshots.Done(one.Number) &&
                        player.GeoPins.Any(pin => pin.Label == "#" + one.Number + " doe" && pin.Done),
                        "The label editor did not set the label and Done, or took a long label");
                    player.VideoControls.GeoLabel.Text = "doe";
                    // Outside every marker ring, a click starts target selection as before.
                    bool Drag()
                    {
                        player.SelectionDown(surface, System.Windows.Input.MouseButton.Left, View(2, 2), 1);
                        return GetField<VideoSurface>(player, "_dragSurface") != null;
                    }
                    // The markers must be there, so that only the old frame hides them.
                    OnNewFrame(() => Drag() && player.GeoLiveGap == null);
                    Check(GetField<VideoSurface>(player, "_dragSurface") != null,
                        "A click outside the markers did not start target selection");
                    player.SelectionUp(surface, System.Windows.Input.MouseButton.Left, View(2, 2));
                    GetField<System.Windows.Threading.DispatcherTimer>(player, "_clickTimer").Stop();
                    // A stale frame hides the markers and says why.
                    WaitUi(() => { Tick(player); return player.GeoLiveMarkers.Count == 0; }, "markers on a stale frame");
                    Check(player.GeoLiveGap == "the video frame is stale", "Stale markers: " + player.GeoLiveGap);
                    player.BeginAirframeMarking();
                    Check(!player.MarkingAirframe, "Airframe marking started on a stale frame");
                    // A click on the live video, then a freeze before the click selects: nothing is selected.
                    OnNewFrame(() =>
                    {
                        clickTimer().Stop();
                        player.SelectionDown(surface, System.Windows.Input.MouseButton.Left, View(50, 40), 1);
                        player.SelectionUp(surface, System.Windows.Input.MouseButton.Left, View(50, 40));
                        waited = clickTimer().IsEnabled;
                        return Freeze() && waited;
                    });
                    Check(waited && refusal == null && !clickTimer().IsEnabled,
                        "The third freeze failed or kept the pending target click: " + refusal);
                    typeof(EmbeddedVideoPlayer).GetMethod("SelectPendingClick", System.Reflection.BindingFlags.Instance |
                        System.Reflection.BindingFlags.NonPublic).Invoke(player, null);
                    Check(!player.SelectedRegion.HasValue && player.SubmittedTrackingCommands == 0,
                        "A click before the freeze selected a target behind the frozen frame");
                    OutputController.UpdateSettings(peer.Config);
                    Tick(player);
                    Check(player.GeoSnapshots.Snapshots.Count == 0 && player.GeoShown == null &&
                        player.GeoPins.Count == 0 && player.TrackingStatus.Contains("profile changed"),
                        "A profile change did not clear the geo snapshots: " + player.TrackingStatus);
                    WaitUi(player.GeoWrites, "geo snapshot files after the clear");
                    string ownFile = Path.Combine(folder, "snapshot_" + one.Snapshot.Number + ".json");
                    var labelled = ((JArray)JObject.Parse(File.ReadAllText(ownFile))["Marks"])
                        .Single(mark => (int)mark["Object"] == one.Number);
                    Check((string)labelled["Label"] == "doe" && (bool)labelled["Done"],
                        "The label and Done are not saved");
                    Check(File.Exists(Path.Combine(folder, "snapshot_3.json")) &&
                        ((JArray)JObject.Parse(File.ReadAllText(second))["Marks"]).Count == 1,
                        "The clear did not save the unsaved snapshots");

                    // A HOME change between two freezes starts a new set. The profile change dropped the gimbal
                    // command: send it again and let it settle.
                    command = GimbalController.RequestTrackingTargetAsync(-45, 0, OutputController.Generation,
                        GimbalController.ManualRevision, () => true);
                    peer.Until(() => command.IsCompleted, "geo frame pose again");
                    Check(command.Result.Submitted, "No pose after the profile change");
                    peer.Pump(3100);
                    // A drag started on the live video ends at the freeze.
                    bool dragged = false;
                    OnNewFrame(() => { dragged = Drag(); return Freeze() && dragged; });
                    Check(dragged, "No drag started");
                    Check(refusal == null && GetField<VideoSurface>(player, "_dragSurface") == null &&
                        !surface.IsMouseCaptured, "The freeze before the HOME change failed or kept the drag: " +
                        refusal);
                    // The next frame after a HOME change clears the set on the UI timer, before any freeze.
                    OnNewFrame(() => player.GeoSnapshots.Snapshots.Count == 0, home: 101);
                    Check(player.GeoSnapshots.Snapshots.Count == 0 && player.TrackingStatus.Contains("HOME"),
                        "A HOME change did not clear the set: " + player.TrackingStatus);
                    OnNewFrame(Freeze, home: 101);
                    Check(refusal == null && player.GeoSnapshots.Snapshots.Count == 1,
                        "The freeze after the HOME change failed: " + refusal);
                    WaitUi(player.GeoWrites, "the save of the cleared set");
                    WaitUi(() => { Application.DoEvents(); return true; }, "UI messages");
                    Check(player.VideoControls.GeoHint.Text.StartsWith("Frozen frame 1 of 1"),
                        "The save of the cleared set replaced the hint of the new set: " +
                        player.VideoControls.GeoHint.Text);
                    string homeFolder = player.GeoFolder;

                    // The stream ends by itself: the snapshots are saved and cleared.
                    pipeline.Frames.CompleteAdding();
                    WaitUi(() => { Tick(player); return player.GeoSnapshots.Snapshots.Count == 0; }, "the stream end");
                    WaitUi(player.GeoWrites, "geo snapshot files after the stream end");
                    WaitUi(() => player.VideoControls.GeoHint.Text.StartsWith(
                        "Geo snapshots cleared: the video stopped. Saved in "), "the stream end hint");
                    Check(player.GeoPins.Count == 0, "The stream end left map pins");
                    Check(File.Exists(Path.Combine(homeFolder, "snapshot_1.json")), "The stream end did not save");

                    // After a restart, a snapshot open when the player closes is saved before it goes.
                    pipeline = new FakeVideoPipeline();
                    player.StartStream(); Wait(pipeline.ReadEntered, "geo source after the restart");
                    OnNewFrame(Freeze, home: 101);
                    Check(refusal == null, "The freeze after the restart failed: " + refusal);
                    lastFolder = player.GeoFolder;
                    closed = player;
                }
                WaitUi(closed.GeoWrites, "the save after the close");
                Check(File.Exists(Path.Combine(lastFolder, "snapshot_1.json")), "The close did not save the snapshot");
            }
        }
        finally { if (Directory.Exists(directory)) { Directory.Delete(directory, true); } }
    }

    private static void GeoSnapshotLostPicture()
    {
        string directory = Path.Combine(Path.GetTempPath(), "NOMAD-Geo-" + Guid.NewGuid().ToString("N"));
        // A file with the name of the folder: no picture can be written.
        File.WriteAllText(directory, "");
        try
        {
            using (var peer = new TrackingPeer())
            using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
                Location = new Point(-2000, -2000), Size = new Size(800, 600) })
            {
                var profile = new VideoInputProfile { Name = "Geo", Url = "udp://@:5600", TrackingCalibrated = true,
                    TrackingMaxRateDegSec = 60 };
                UseServoGimbal(peer, profile);
                SentAngles(-45);
                var command = GimbalController.RequestTrackingTargetAsync(-45, 0, OutputController.Generation,
                    GimbalController.ManualRevision, () => true);
                peer.Until(() => command.IsCompleted, "geo frame pose"); Check(command.Result.Submitted, "No pose");
                peer.Pump(3100); peer.Position(45, 0, 200, 100);
                var pipeline = new FakeVideoPipeline();
                using (var player = new EmbeddedVideoPlayer(profile, true, CancellationToken.None, () => pipeline,
                    peer.Config, createTracker: (token, mode) => new FakeVisualTracker()))
                {
                    player.GeoDirectory = directory;
                    form.Controls.Add(WpfUi.Host(player)); form.Show();
                    player.StartStream(); Wait(pipeline.ReadEntered, "geo source");
                    player.BeginGeo(); player.VideoControls.GeoTargetHeight.Text = "0";
                    peer.Position(45, 0, 200, 100); PlayerVisionFrame(player, pipeline, Color.Black);
                    string refusal = player.FreezeGeoSnapshot();
                    Check(refusal == null, "The freeze was refused: " + refusal);
                    WaitUi(() => player.GeoWrites.IsCompleted, "the first picture");
                    File.Delete(directory);
                    peer.Position(45, 0, 200, 100); PlayerVisionFrame(player, pipeline, Color.Black);
                    refusal = player.FreezeGeoSnapshot();
                    Check(refusal == null, "The second freeze was refused: " + refusal);
                    Check(player.ExportGeo() == null, "Save was refused");
                    WaitUi(() => player.GeoWrites.IsCompleted &&
                        !player.VideoControls.GeoHint.Text.StartsWith("Saving in "), "the result of Save");
                    string hint = player.VideoControls.GeoHint.Text, folder = player.GeoFolder;
                    Check(!File.Exists(Path.Combine(folder, "snapshot_1.png")) &&
                        File.Exists(Path.Combine(folder, "snapshot_2.png")) &&
                        File.Exists(Path.Combine(folder, "snapshot_1.json")), "The fixture did not lose only picture 1");
                    Check(hint.StartsWith("Picture missing for snapshot 1. ") && GetField<bool>(player, "_geoUnsaved"),
                        "Save hides a lost picture: " + hint);
                    // An antivirus has a saved file open for a moment.
                    using (new FileStream(Path.Combine(folder, "snapshot_2.json"), FileMode.Open, FileAccess.Read, FileShare.Read))
                    {
                        Check(player.ExportGeo() == null, "The second Save was refused");
                        peer.Pump(300); Check(!player.GeoWrites.IsCompleted, "Save did not wait for the file of a different program");
                    }
                    WaitUi(() => player.GeoWrites.IsCompleted &&
                        !player.VideoControls.GeoHint.Text.StartsWith("Saving in "), "the result of the second Save");
                    hint = player.VideoControls.GeoHint.Text;
                    Check(hint.StartsWith("Picture missing for snapshot 1. "), "A file that was open for 0.3 s stopped Save: " + hint);
                }
            }
        }
        finally
        {
            if (File.Exists(directory)) { File.Delete(directory); }
            if (Directory.Exists(directory)) { DeleteFixtureDirectory(directory); }
        }
    }
}
