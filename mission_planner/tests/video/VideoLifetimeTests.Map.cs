// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using NOMAD.MissionPlanner;

internal static partial class VideoLifetimeTests
{
    private const double MapHomeLatitude = 45, MapHomeLongitude = 0;

    // Aircraft at HOME, 10 m up, camera facing heading.
    private static GroundCameraEstimate MapCamera(object epoch, double heading) =>
        new GroundCameraEstimate(epoch, MapHomeLatitude, MapHomeLongitude, 110, 100, -10, 0, heading, 1, "test", 0,
            MapHomeLatitude, MapHomeLongitude);

    // A scan whose points are given as camera-relative (north, east, down) metres. Points 5 m or more below
    // the camera are ground; the others are obstacle hits.
    private static DepthObstacleScan PointScan(IList<double[]> points)
    {
        var north = points.Select(p => p[0]).ToArray();
        var east = points.Select(p => p[1]).ToArray();
        var down = points.Select(p => p[2]).ToArray();
        return new DepthObstacleScan(new ushort[DepthObstacleScan.Sectors], double.PositiveInfinity, 0, 0, north, east,
            down) { Hits = down.Select(d => d < 5).ToArray(), Ground = down.Select(d => d >= 5).ToArray() };
    }

    // A 20 m-north pole from 2 m below to 3 m above the aircraft, plus level ground 10 m below.
    private static List<double[]> PoleScene()
    {
        var points = new List<double[]>();
        for (double down = -3; down <= 2; down += .5) { points.Add(new[] { 20.2, .2, down }); }
        for (double north = 5; north <= 25; north += 2) { points.Add(new[] { north, .2, 10.2 }); }
        return points;
    }

    private static void ObstacleMemoryConfirmation()
    {
        var map = new ObstacleMemory();
        var epoch = new object();
        // One scan, and a second, are not enough: monocular depth noise must not reach ArduPilot.
        Check(map.Integrate(MapCamera(epoch, 0), PointScan(PoleScene()), 100), "First map scan was refused");
        map.Integrate(MapCamera(epoch, 0), PointScan(PoleScene()), 100.3);
        Check(map.Obstacles(100.3).Count == 0, "An obstacle seen in fewer than 3 scans was confirmed");
        map.Integrate(MapCamera(epoch, 0), PointScan(PoleScene()), 100.6);
        var obstacles = map.Obstacles(100.6);
        Check(obstacles.Count == 1 && Math.Abs(obstacles[0][1] - 20.2) < 1e-9 && Math.Abs(obstacles[0][0] - .2) < 1e-9 &&
            Math.Abs(obstacles[0][2] - 13) < 1e-9 && obstacles[0][3] == 0,
            "The pole must be one confirmed cell at its hits, 20.2 m north, top 13 m up, ground at HOME level: " +
            string.Join("; ", obstacles.Select(c => string.Join(",", c.Select(v => v.ToString("0.###"))))));
        var near = map.Near(0, 0, 10, 40, 3, 100.6);
        Check(near.Count == 1 && near[0][0] > 19 && near[0][0] < 22, "Collision band must hold only the pole");
        var ahead = ObstacleMemory.Points(near, 0, 1, 40);
        Check(ahead.Count == 1 && ahead[0][0] > 18 && ahead[0][0] < 21 && Math.Abs(ahead[0][1] - .2) < 1e-4,
            "Pole must be one point about 20 m ahead at its own bearing, was " + Describe(ahead));
        // Facing south, the camera no longer sees the pole, but it is still reported behind the aircraft.
        var behind = ObstacleMemory.Points(near, 180, 1, 40);
        Check(behind.Count == 1 && behind[0][0] < -18 && Math.Abs(behind[0][1] + .2) < 1e-4,
            "Remembered pole must be reported behind the aircraft, was " + Describe(behind));
        Check(map.Obstacles(100.6 + ObstacleMemory.MemorySeconds - .1).Count == 1 &&
            map.Obstacles(100.6 + ObstacleMemory.MemorySeconds + .1).Count == 0,
            "A confirmed obstacle must stay for the memory time and then expire");
        var kept = map.Mapped(100.6 + ObstacleMemory.MemorySeconds + .1);
        Check(kept.Count == 1 && kept[0][4] == 0 && map.Mapped(100.6)[0][4] == 1,
            "The map must keep an expired obstacle, marked as no longer sent");
        Check(map.Near(0, 0, 1, 40, 3, 100.6).Count == 1 && map.Near(0, 0, 17, 40, 3, 100.6).Count == 0,
            "A column taller than the aircraft must still block; one 3 m or more below it must not");

        // Three hits spread over more than 2 s are noise that happens to repeat, not an obstacle.
        var slow = new ObstacleMemory();
        for (int scan = 0; scan < 3; scan++) { slow.Integrate(MapCamera(epoch, 0), PointScan(PoleScene()), scan * 1.5); }
        Check(slow.Obstacles(3).Count == 0, "Hits more than 2 s apart were confirmed");
        // A depth blunder that moves between scans (sky, glare) never confirms; a pole 1 m off still does.
        var noise = new ObstacleMemory();
        for (int scan = 0; scan < 6; scan++)
        { noise.Integrate(MapCamera(epoch, 0), PointScan(new[] { new[] { 15.0, -20 + scan * 8.0, 0 } }), scan * .2); }
        Check(noise.Obstacles(1).Count == 0, "Hits that jump between scans were confirmed");
        var jitter = new ObstacleMemory();
        var offsets = new[] { 0, .9, -.4 };
        for (int scan = 0; scan < offsets.Length; scan++)
        { jitter.Integrate(MapCamera(epoch, 0), PointScan(new[] { new[] { 20.2, offsets[scan], 0 } }), 1 + scan * .3); }
        Check(jitter.Obstacles(2).Count >= 1, "A pole whose hits move less than a cell must be confirmed");
        // The pole walks away: ground seen through its cell in 3 scans in a row removes it, also from the map.
        var moved = new ObstacleMemory();
        for (int scan = 0; scan < 3; scan++) { moved.Integrate(MapCamera(epoch, 0), PointScan(PoleScene()), 10 + scan * .2); }
        var ground = PoleScene().Where(point => point[2] > 5).ToList();
        for (int scan = 0; scan < 2; scan++) { moved.Integrate(MapCamera(epoch, 0), PointScan(ground), 10.6 + scan * .2); }
        Check(moved.Mapped(11).Count == 1, "Two scans that saw through an obstacle removed it");
        moved.Integrate(MapCamera(epoch, 0), PointScan(ground), 11);
        Check(moved.Mapped(11).Count == 0, "An obstacle seen through in 3 scans in a row stayed in the map");
        // The camera is never blind in a turn: scans taken while turning confirm a pole. A ray placed a little wrong
        // in a turn must not erase a real obstacle: ground seen through it while turning never removes it.
        var turning = new ObstacleMemory();
        for (int scan = 0; scan < 3; scan++)
        { turning.Integrate(MapCamera(epoch, scan * 90), PointScan(PoleScene()), 20 + scan * .2); }
        Check(turning.Obstacles(20.4).Count == 1 && turning.TurningScans == 2,
            "Scans taken while turning did not confirm a pole");
        for (int scan = 0; scan < 3; scan++)
        { turning.Integrate(MapCamera(epoch, 270 + scan * 90), PointScan(ground), 20.6 + scan * .2); }
        Check(turning.Mapped(21).Count == 1 && turning.TurningScans == 5, "Scans taken while turning removed an obstacle");

        // Turning 90 degrees in 0.2 s: the scan still counts.
        Check(map.Integrate(MapCamera(epoch, 90), PointScan(PoleScene()), 100.8) && map.TurningScans == 1,
            "A scan taken during a fast turn was not integrated");
        Check(map.Integrate(MapCamera(new object(), 90), PointScan(PoleScene()), 200) && map.Scans == 1,
            "A new HOME or link epoch must clear the memory");
        map.Clear();
        Check(map.Obstacles(200).Count == 0 && map.Scans == 0, "Clear must forget every cell");
        Check(!map.Integrate(new GroundCameraEstimate(epoch, 45, 0, 110, 100, -10, 0, 0, 1, "test"),
            PointScan(PoleScene()), 300), "A camera without HOME position must not start a memory");

        string path = Path.Combine(Path.GetTempPath(), "nomad-map-" + Guid.NewGuid().ToString("N") + ".ply");
        try
        {
            for (int scan = 0; scan < 3; scan++)
            { map.Integrate(MapCamera(epoch, 0), PointScan(PoleScene()), 400 + scan * .2); }
            map.WritePly(path, 400.4);
            var lines = File.ReadAllLines(path);
            int count = int.Parse(lines.First(l => l.StartsWith("element vertex")).Split(' ')[2]);
            Check(count == 1 && lines.Length == Array.IndexOf(lines, "end_header") + 1 + count,
                "PLY vertex count must match the confirmed obstacle cells");
        }
        finally { File.Delete(path); }

        // One full 32 x 24 scan of hits 25 m away must integrate well inside a 30 FPS UI frame.
        var wide = new List<double[]>();
        for (int index = 0; index < 32 * 24; index++)
        {
            double angle = (index % 32 - 16) * 2 * Math.PI / 180;
            wide.Add(new[] { 25 * Math.Cos(angle), 25 * Math.Sin(angle), index / 32 - 12.0 });
        }
        var timed = new ObstacleMemory();
        var watch = Stopwatch.StartNew();
        for (int scan = 0; scan < 10; scan++) { timed.Integrate(MapCamera(epoch, 0), PointScan(wide), scan * .1); }
        double milliseconds = watch.Elapsed.TotalMilliseconds / 10;
        Console.WriteLine("  Obstacle memory: " + milliseconds.ToString("F1") + " ms per 768-cell scan");
        Check(milliseconds < 15, "Obstacle integration took " + milliseconds.ToString("F1") + " ms per scan");
    }

    // Flat ground stays flat: every tile is drawn at the autopilot's ground height, whatever the depth noise.
    private static void GroundGridAndView()
    {
        var grid = new GroundGrid();
        var epoch = new object();
        var random = new Random(3);
        var ground = new List<double[]>();
        for (int index = 0; index < 400; index++)
        {
            ground.Add(new[] { 5 + random.NextDouble() * 40, random.NextDouble() * 40 - 20,
                10 + random.NextDouble() * 6 - 3 });
        }
        grid.Integrate(MapCamera(epoch, 0), PointScan(ground));
        var tiles = grid.Tiles();
        Check(tiles.Count > 50 && tiles.All(tile => tile[2] == 0), "Ground tiles must lie flat at HOME level");
        Check(!tiles.Any(tile => tile[1] < 4), "Ground tiles must lie where the camera saw ground");
        int version = grid.Version;
        grid.Integrate(MapCamera(epoch, 0), PointScan(ground));
        Check(grid.Version == version && grid.Count == tiles.Count, "The same view must not change the ground");
        var raised = new GroundCameraEstimate(epoch, MapHomeLatitude, MapHomeLongitude, 110, 100, -10, 0, 0, 1, "test",
            3, MapHomeLatitude, MapHomeLongitude);
        grid.Integrate(raised, PointScan(ground));
        Check(grid.Tiles().All(tile => tile[2] == 3) && grid.Version != version,
            "Tiles seen again must take the latest ground height");
        grid.Integrate(MapCamera(new object(), 0), PointScan(new[] { new[] { 10.0, 0, 10 } }));
        Check(grid.Count == 1, "A new HOME or link epoch must clear the ground");
        var far = new List<double[]>();
        for (int index = 0; index < 100; index++) { far.Add(new[] { 61.0 + index, 0, 10 }); }
        var farGrid = new GroundGrid();
        farGrid.Integrate(MapCamera(epoch, 0), PointScan(far));
        Check(farGrid.Count == 0, "Ground beyond 60 m must not be drawn");

        Check((MapViewer.Direction(90, 0) - new System.Windows.Media.Media3D.Vector3D(1, 0, 0)).Length < 1e-9 &&
            (MapViewer.Direction(0, 0) - new System.Windows.Media.Media3D.Vector3D(0, 0, -1)).Length < 1e-9 &&
            Math.Abs(MapViewer.Direction(0, 90).Y - 1) < 1e-9, "Map directions must be east, north and up");
        var column = MapViewer.Columns(new[] { new[] { 1.0, 2.0, 8.0, 0.0 } }, 1, new[] { 0, 1, 2 });
        Check(column.Positions.Count == 8 && column.Positions.Min(point => point.Y) == 0 &&
            column.Positions.Max(point => point.Y) == 8 && column.Positions.All(point => point.Z < -1.4),
            "An obstacle must stand as a column from the ground to its top, north as -Z");
        var east = ObstacleMemory.Points(new List<double[]> { new[] { 0.0, 12.0 } }, 0, 1, 40);
        Check(EmbeddedVideoPlayer.ConfirmedStatus(null).StartsWith("No confirmed obstacle") &&
            EmbeddedVideoPlayer.ConfirmedStatus(east) == "Confirmed obstacle 12 m at 90° from the nose",
            "Depth status must name the confirmed obstacle: " + EmbeddedVideoPlayer.ConfirmedStatus(east));
    }

    // Points: the nearest per 5-degree bearing, nearest first, out-of-range cells dropped, a close cell lifted to the
    // minimum range; each point rotated into the body frame lands level with the aircraft again.
    private static void MapPoints()
    {
        double Range(float[] p) => Math.Sqrt(p[0] * p[0] + p[1] * p[1]);
        // A wall of 200 cells on the right must not hide the one cell ahead (the 60 nearest overall would).
        var wall = Enumerable.Range(0, 200).Select(i => new[] { -20 + i * .2, 3.0 }).ToList();
        var points = ObstacleMemory.Points(wall.Concat(new[] { new[] { 30.0, 0.0 }, new[] { .2, .1 },
            new[] { 39.0, 30.0 } }).ToList(), 0, 1, 40);
        Check(points.Count <= 72 && Math.Abs(Range(points[0]) - 1) < 1e-4 &&
            points.Any(p => Math.Abs(p[0] - 30) < 1e-4 && Math.Abs(p[1]) < 1e-4) &&
            points.Zip(points.Skip(1), (a, b) => Range(a) <= Range(b)).All(ordered => ordered) &&
            points.All(p => Range(p) <= 40),
            "Points must be the nearest per bearing within range, nearest first, and keep the cell ahead: " +
            Describe(points.Take(4).ToList()));
        var bin = ObstacleMemory.Points(new List<double[]> { new[] { 10.0, .5 }, new[] { 8.0, .4 } }, 0, 1, 40);
        Check(bin.Count == 1 && Math.Abs(bin[0][0] - 8) < 1e-4, "One bearing bin must keep its nearest cell only");
        // Heading east: a cell east of the aircraft is ahead, one north of it is on the left.
        var turned = ObstacleMemory.Points(new List<double[]> { new[] { 0.0, 10.0 }, new[] { 12.0, 0.0 } }, 90, 1, 40);
        Check(Math.Abs(turned[0][0] - 10) < 1e-4 && Math.Abs(turned[0][1]) < 1e-4 &&
            Math.Abs(turned[1][0]) < 1e-4 && Math.Abs(turned[1][1] + 12) < 1e-4,
            "Points must be relative to the aircraft heading: " + Describe(turned));
        foreach (var attitude in new[] { new BodyAttitude(0, -15, 0), new BodyAttitude(20, 0, 0),
            new BodyAttitude(-12, 8, 0), new BodyAttitude(25, -20, 0) })
        {
            foreach (var level in new[] { new[] { 20f, 0f }, new[] { 0f, 20f }, new[] { 14f, -9f } })
            {
                var body = ObstacleMemory.Body(level, attitude);
                // Body to the heading-level frame: pitch rotation of the roll rotation.
                double roll = attitude.RollDegrees * Math.PI / 180, pitch = attitude.PitchDegrees * Math.PI / 180;
                double right = Math.Cos(roll) * body[1] - Math.Sin(roll) * body[2];
                double down = Math.Sin(roll) * body[1] + Math.Cos(roll) * body[2];
                double forward = Math.Cos(pitch) * body[0] + Math.Sin(pitch) * down;
                down = -Math.Sin(pitch) * body[0] + Math.Cos(pitch) * down;
                Check(Math.Abs(forward - level[0]) < 1e-3 && Math.Abs(right - level[1]) < 1e-3 && Math.Abs(down) < 1e-3,
                    "A body point must be level with the aircraft at roll " + attitude.RollDegrees + ", pitch " +
                    attitude.PitchDegrees + ": " + forward + ", " + right + ", " + down);
            }
        }
        var nose = ObstacleMemory.Body(new[] { 20f, 0f }, new BodyAttitude(0, -15, 0));
        Check(nose[2] < -5, "Pitched nose down, an obstacle level ahead must sit above the body axis, was " + nose[2]);
    }

    private static string Describe(List<float[]> points) =>
        string.Join("; ", points.Select(p => string.Join(",", p.Select(v => v.ToString("0.###")))));

    private static void MapSteering()
    {
        var pole = new List<double[]> { new[] { 8.0, 0.0 } };
        Check(TargetFollowLaw.Steer(3, 0, new List<double[]>(), 0, 40, out double n, out double e, out double turn) &&
            n == 3 && e == 0 && turn == 0, "An empty map must not change the command");
        Check(TargetFollowLaw.Steer(3, 0, pole, 0, 40, out n, out e, out turn) && Math.Abs(turn) >= 20 &&
            Math.Abs(Math.Sqrt(n * n + e * e) - 3) < 1e-9, "A pole 8 m ahead must be steered around at the same speed");
        Check(!TargetFollowLaw.Steer(3, 0, pole, 0, 10, out n, out e, out _) && n == 0 && e == 0,
            "With a narrow view and the pole ahead, steering must hold rather than leave the view");
        Check(TargetFollowLaw.Steer(3, 0, new List<double[]> { new[] { -5.0, 0.0 }, new[] { 30.0, 0.0 } }, 0, 40,
            out _, out _, out turn) && turn == 0, "Obstacles behind or beyond the lookahead must not steer");
        TargetFollowLaw.AtRange(45, 0, 45 + 100 / 6378137.0 * 180 / Math.PI, 0, 25, out double latitude, out double longitude);
        Check(Math.Abs(TargetFollowLaw.Range(45, 0, latitude, longitude) - 25) < 1e-6 && longitude == 0,
            "The depth range must move the target along the line of sight");
    }
}
