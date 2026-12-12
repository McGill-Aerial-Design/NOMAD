// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Threading;
using System.Windows.Forms;
using NOMAD.MissionPlanner;
using Newtonsoft.Json.Linq;

internal static partial class VideoLifetimeTests
{
    private static string Task1Text(int total, params int[] sizes)
    {
        string refusal = Task1Survey.ReportText(total, sizes, out string text);
        return refusal == null ? text : "refused: " + refusal;
    }

    // The CONOPS example form, the sum check and the file name.
    private static void Task1ReportRules()
    {
        var cases = new[]
        {
            Tuple.Create(Task1Text(0), "0 deer total."),
            Tuple.Create(Task1Text(1, 1), "1 deer total in 1 cluster of 1."),
            Tuple.Create(Task1Text(3, 3), "3 deer total in 1 cluster of 3."),
            Tuple.Create(Task1Text(4, 1, 3), "4 deer total in clusters of 3 and 1."),
            Tuple.Create(Task1Text(8, 2, 2, 3, 1), "8 deer total in clusters of 3, 2, 2, and 1."),
            Tuple.Create(Task1Text(12, 1, 1, 1, 2, 3, 4), "12 deer total in clusters of 4, 3, 2, 1, 1, and 1."),
        };
        foreach (var item in cases) { Check(item.Item1 == item.Item2, "Report text: " + item.Item1 + " / " + item.Item2); }
        Check(Task1Text(5, 2, 2) == "refused: The clusters hold 4 deer, not the total of 5." &&
            Task1Text(0, 1).StartsWith("refused: ") && Task1Text(2, 2, 0).StartsWith("refused: ") &&
            Task1Survey.ReportText(0, null, out string none) != null && none == null,
            "A report whose clusters do not sum to the total, or with an empty cluster, was accepted");

        Check(Task1Survey.ReportFileName("  Team Nomad ", out string name) == null && name == "Team Nomad_task1_survey.txt",
            "The report file name: " + name);
        foreach (string team in new[] { null, "", "   ", "a/b", "a\\b", "a:b", "a*b", "a?b", "a\"b", "a<b", "a>b",
            "a|b", "a\tb" })
        {
            Check(Task1Survey.ReportFileName(team, out name) != null && name == null,
                "A team name that a file name cannot hold was accepted: [" + team + "]");
        }
    }

    // Stage 1: sightings 15 m apart or closer share a herd, and the link chains.
    private static void Task1HerdChaining()
    {
        const double latitude = 50.1, longitude = -110.74;
        Task1Survey Survey(params double[] east)
        {
            var survey = new Task1Survey();
            foreach (double value in east)
            {
                GeoAt(latitude, longitude, 0, value, out double toLatitude, out double toLongitude);
                Check(survey.AddSighting(toLatitude, toLongitude) == null, "A sighting was refused");
            }
            return survey;
        }
        string Sizes(Task1Survey survey) => string.Join(",", survey.Herds().Select(herd => herd.Sightings));
        Check(Sizes(Survey(0, 15, 30)) == "3", "Sightings 15 m apart must chain into one herd: " + Sizes(Survey(0, 15, 30)));
        Check(Sizes(Survey(0, 15.01)) == "1,1", "Sightings 15.01 m apart must be two herds");
        Check(Sizes(Survey(0, 40, 2, 52, 100)) == "2,2,1", "Herds of 0/2, 40/52 and 100 m: " +
            Sizes(Survey(0, 40, 2, 52, 100)));
        var pair = Survey(0, 10).Herds().Single();
        GeoMath.Offset(latitude, longitude, pair.Latitude, pair.Longitude, out double north, out double east);
        Check(Math.Abs(north) < 1e-6 && Math.Abs(east - 5) < 1e-6 && Math.Abs(pair.RadiusMeters - 5) < 1e-6,
            "The herd centre of two sightings 10 m apart is not their midpoint: " + north + ", " + east);
        Check(new Task1Survey().Herds().Count == 0, "An empty survey has herds");
        var refused = new Task1Survey();
        Check(refused.AddSighting(double.NaN, 0) != null && refused.AddSighting(91, 0) != null &&
            refused.AddSighting(0, 181) != null && refused.Sightings.Count == 0, "An invalid sighting was accepted");
    }

    // A survey of the SITL site deer: one nadir snapshot per group, with GNSS and heading error, and one Stage 1
    // sighting per deer.
    private static void Task1SiteSurvey()
    {
        string file = Path.GetFullPath(Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "..", "..", "..", "..",
            "scripts", "simulation", "task1-site.json"));
        var site = JObject.Parse(File.ReadAllText(file));
        double latitude = (double)site["origin_lat_lon"][0], longitude = (double)site["origin_lat_lon"][1];
        // Gazebo x is east and y is north.
        var groups = ((JArray)site["deer_groups_xy_m"]).Select(group => group.Select(point =>
            new LocalPoint((double)point[1], (double)point[0])).ToArray()).ToArray();
        var deer = groups.SelectMany(group => group).ToArray();
        // The expected answer from the file alone: brute-force 10 m connected parts.
        var expected = GeoCluster.ConnectedGroups(deer).Select(group => group.Members.Count)
            .OrderByDescending(size => size).ToArray();
        Check(deer.Length == 12 && expected.SequenceEqual(new[] { 4, 3, 2, 1, 1, 1 }),
            "The site file no longer holds 12 deer in groups of 4, 3, 2, 1, 1 and 1: " + string.Join(",", expected));

        var epoch = new object();
        var set = new GeoSnapshotSet();
        var survey = new Task1Survey();
        for (int index = 0; index < groups.Length; index++)
        {
            double centreNorth = groups[index].Average(point => point.North);
            double centreEast = groups[index].Average(point => point.East);
            double heading = index * 55;
            GeoAt(latitude, longitude, centreNorth, centreEast, out double trueLatitude, out double trueLongitude);
            var truth = GeoCamera(epoch, trueLatitude, trueLongitude, -90, 0, heading);
            // The reported pose: GNSS 1.2 m north and 0.8 m west of the truth, heading 3° high.
            GeoAt(latitude, longitude, centreNorth + 1.2, centreEast - .8, out double readLatitude,
                out double readLongitude);
            var snapshot = set.Add(GeoCamera(epoch, readLatitude, readLongitude, -90, 0, heading + 3), GeoImage,
                index + 1, DateTime.UtcNow, 0, "steady", new string[0]);
            foreach (var point in groups[index])
            {
                Check(set.Mark(snapshot, GeoCalibration, GeoTruePixel(truth, centreNorth, centreEast, point.North,
                    point.East)) == null, "A site deer mark was refused");
                GeoAt(latitude, longitude, point.North, point.East, out double deerLatitude, out double deerLongitude);
                Check(survey.AddSighting(deerLatitude, deerLongitude) == null, "A site sighting was refused");
            }
        }
        var entities = set.Entities();
        var report = set.Groups(entities);
        var sizes = report.Connected.Select(group => group.Members.Count).ToArray();
        Check(Task1Survey.ReportText(entities.Count, sizes, out string text) == null &&
            text == "12 deer total in clusters of 4, 3, 2, 1, 1, and 1.", "The site report: " + text);
        Check(sizes.OrderByDescending(size => size).SequenceEqual(expected), "The site clusters differ from the file");
        // Deer 1 and 4 of the first group are 9.90 m apart in one frame: linked, with one near-link warning.
        Check(report.Warnings.Count == 1 && report.Warnings[0].StartsWith("Points 1 and 4 are 9.90 m apart (linked)"),
            "The site warnings: " + string.Join(" / ", report.Warnings));
        var herds = survey.Herds();
        Check(herds.Select(herd => herd.Sightings).OrderByDescending(size => size).SequenceEqual(expected),
            "The site sightings do not make 6 herds of 4, 3, 2, 1, 1 and 1");
    }

    // A live player: Stage 1 clicks add sightings and herd pins without a target or a command; the report saves;
    // a profile change clears the sightings.
    private static void Task1SightingsInPlayer()
    {
        string directory = Path.Combine(Path.GetTempPath(), "NOMAD-Task1-" + Guid.NewGuid().ToString("N"));
        var pinsField = typeof(FlightDataPins).GetField("_pins", System.Reflection.BindingFlags.NonPublic |
            System.Reflection.BindingFlags.Static);
        Func<IReadOnlyList<MapPin>> pins = () => (IReadOnlyList<MapPin>)pinsField.GetValue(null);
        try
        {
            using (var peer = new TrackingPeer())
            using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
                Location = new Point(-2000, -2000), Size = new Size(800, 600) })
            {
                var profile = new VideoInputProfile { Name = "Task1", Url = "udp://@:5600", TrackingCalibrated = true,
                    TrackingMaxRateDegSec = 60 };
                UseServoGimbal(peer, profile);
                GimbalController.SetTargetAngles(-45, 0);
                var command = GimbalController.RequestTrackingTargetAsync(-45, 0, OutputController.Generation,
                    GimbalController.ManualRevision, () => true);
                peer.Until(() => command.IsCompleted, "task 1 frame pose"); Check(command.Result.Submitted, "No pose");
                peer.Pump(3100); peer.MotionPosition(45, 0, 200, 100); peer.Pump(20);
                var pipeline = new FakeVideoPipeline();
                using (var player = new EmbeddedVideoPlayer(profile, true, CancellationToken.None, () => pipeline,
                    peer.Config, createTracker: (token, mode) => new FakeVisualTracker()))
                {
                    player.GeoDirectory = directory;
                    player.Task1Directory = directory;
                    var config = new NOMADConfig { TeamName = "a/b" };
                    var panel = new Task1Panel(config, () => player);
                    form.Controls.Add(WpfUi.Host(player)); form.Show();
                    player.StartStream(); Wait(pipeline.ReadEntered, "task 1 source");
                    peer.MotionPosition(45, 0, 200, 100); peer.Pump(20);
                    PlayerVisionFrame(player, pipeline, Color.Black);
                    player.SetTask1Stage1(true);
                    Check(player.VideoControls.GeoBar.Visibility == System.Windows.Visibility.Visible,
                        "Stage 1 did not open the geo snapshot bar");
                    var surface = GetField<VideoSurface>(player, "_surface");
                    player.UpdateLayout();
                    var area = VideoGeometry.ImageRectangle(player.DisplayedVideoFrame.Image.Size, surface.Viewport);
                    Point View(float x, float y) => new Point((int)Math.Round(area.X + x * area.Width / 100),
                        (int)Math.Round(area.Y + y * area.Height / 80));
                    player.SelectionDown(surface, System.Windows.Input.MouseButton.Left, View(50, 40), 1);
                    player.SelectionUp(surface, System.Windows.Input.MouseButton.Left, View(50, 40));
                    Check(player.Task1.Sightings.Count == 1 && GetField<VideoSurface>(player, "_dragSurface") == null &&
                        !player.SelectedRegion.HasValue && player.SubmittedTrackingCommands == 0,
                        "A Stage 1 click did not add a sighting, or it started target selection: " +
                        player.VideoControls.GeoHint.Text);
                    Check(player.AddTask1Sighting(new PointF(52, 40)) == null && player.Task1.Herds().Count == 1 &&
                        pins().Count(pin => pin.Label == "Herd 1: 2") == 1, "Two near sightings are not one herd pin");
                    // The report: a bad team name is refused; an empty survey is "0 deer total.".
                    panel.Refresh();
                    panel.Save();
                    Check(panel.StatusText == "The team name has a character that a file name cannot hold." &&
                        !Directory.Exists(directory), "A bad team name was saved: " + panel.StatusText);
                    config.TeamName = "Nomad";
                    string path = Path.Combine(directory, "Nomad_task1_survey.txt");
                    panel.Save();
                    Check(panel.StatusText.StartsWith("Saved " + path) && File.ReadAllText(path) == "0 deer total.",
                        "The empty report was not saved: " + panel.StatusText);
                    // Stage 2: freeze and mark two deer. The geo pins and the herd pin go to the map together.
                    player.SetTask1Stage1(false);
                    peer.MotionPosition(45, 0, 200, 100); peer.Pump(20);
                    PlayerVisionFrame(player, pipeline, Color.Black);
                    Check(player.FreezeGeoSnapshot() == null && player.AddGeoMark(new PointF(30, 40)) == null &&
                        player.AddGeoMark(new PointF(70, 40)) == null, "The Stage 2 marks were refused");
                    panel.Refresh();
                    Check(player.Task1ReportText(out string text) == null && text.StartsWith("2 deer total in ") &&
                        panel.PreviewText == text, "The Stage 2 report: " + text + " / " + panel.PreviewText);
                    Check(pins().Count == player.GeoPins.Count + 1, "The herd pin and the geo pins are not shown together");
                    panel.Save();
                    Check(File.ReadAllText(path) == text && !File.Exists(path + ".tmp"), "The report file: " +
                        File.ReadAllText(path));
                    // A failed write says so and keeps the earlier file.
                    Check(player.AddGeoMark(new PointF(50, 70)) == null, "A third mark was refused");
                    File.SetAttributes(path, FileAttributes.ReadOnly);
                    try
                    {
                        panel.Save();
                        Check(panel.StatusText.StartsWith("The report could not be saved in ") &&
                            File.ReadAllText(path) == text, "A failed save: " + panel.StatusText);
                    }
                    finally { File.SetAttributes(path, FileAttributes.Normal); }
                    // A profile change clears the sightings and the herd pin with the snapshots.
                    OutputController.UpdateSettings(peer.Config);
                    Tick(player);
                    Check(player.Task1.Sightings.Count == 0 && player.GeoSnapshots.Snapshots.Count == 0 &&
                        pins().Count == 0, "A profile change did not clear the sightings");
                    // Sightings alone are bound too: a profile change clears them before any snapshot.
                    command = GimbalController.RequestTrackingTargetAsync(-45, 0, OutputController.Generation,
                        GimbalController.ManualRevision, () => true);
                    peer.Until(() => command.IsCompleted, "task 1 frame pose again");
                    peer.Pump(3100); peer.MotionPosition(45, 0, 200, 100); peer.Pump(20);
                    PlayerVisionFrame(player, pipeline, Color.Black);
                    Check(player.AddTask1Sighting(new PointF(50, 40)) == null && player.Task1.Sightings.Count == 1,
                        "A sighting after the clear was refused");
                    OutputController.UpdateSettings(peer.Config);
                    Tick(player);
                    Check(player.Task1.Sightings.Count == 0 && pins().Count == 0,
                        "A profile change did not clear sightings without snapshots");
                    WaitUi(player.GeoWrites, "geo snapshot files");
                }
            }
        }
        finally
        {
            FlightDataPins.Show(null);
            if (Directory.Exists(directory)) { Directory.Delete(directory, true); }
        }
    }

    // The Task 1 card shows in the Video view sidebar without payloads, and its text wraps inside the sidebar.
    private static void Task1PanelInVideoView()
    {
        using (var shutdown = new CancellationTokenSource())
        using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new Point(-2000, -2000), Size = new Size(1000, 700) })
        using (var view = new NOMADVideoView(VideoConfig(), shutdown.Token, () => new FakeVideoPipeline()))
        {
            form.Controls.Add(view); form.Show();
            view.UpdateData();
            Application.DoEvents();
            var split = GetField<SplitContainer>(view, "_split");
            var card = GetField<Task1Panel>(view, "_task1Panel").View;
            card.UpdateLayout();
            Check(!split.Panel2Collapsed && card.IsVisible && card.ActualHeight > 150 &&
                card.ActualWidth <= split.Panel2.Width, "The Task 1 card is hidden or wider than the sidebar: " +
                card.ActualWidth + " x " + card.ActualHeight + " in " + split.Panel2.Width + " px");
        }
    }
}
