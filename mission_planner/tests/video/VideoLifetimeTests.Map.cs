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
        // A new obstacle is new once: hits that spread into the next cell confirm it, but it is not a new obstacle.
        Check(jitter.NewlyConfirmed.Count == 1, "The pole's first confirmation is not a new obstacle");
        jitter.Integrate(MapCamera(epoch, 0), PointScan(new[] { new[] { 20.2, .5, 0 } }), 2);
        Check(jitter.Obstacles(2).Count == 2 && jitter.NewlyConfirmed.Count == 0,
            "Hits spread into the next cell counted as a new obstacle: " + jitter.NewlyConfirmed.Count);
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

        for (int scan = 0; scan < 3; scan++)
        { map.Integrate(MapCamera(epoch, 0), PointScan(PoleScene()), 400 + scan * .2); }
        var lines = ObstacleMemory.Ply(map.Mapped(400.4)).TrimEnd('\n').Split('\n');
        int count = int.Parse(lines.First(l => l.StartsWith("element vertex")).Split(' ')[2]);
        Check(count == 1 && lines.Length == Array.IndexOf(lines, "end_header") + 1 + count,
            "PLY vertex count must match the confirmed obstacle cells");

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
        ObstacleMemoryScanRate(epoch);
    }

    // The aircraft passes a trunk 2.1 m away. The view (90 degrees) turns from it and sees the free part of its 1 m
    // cell. The trunk must stay in the map. When the camera looks at its place and it is gone, it must go.
    private static void ObstacleMemoryKeepsNearTrunk()
    {
        var epoch = new object();
        var trunk = new List<double[]> { new[] { 1.4, -1.8, .15 } };
        var none = new List<double[]>();
        var map = new ObstacleMemory();
        void Scan(List<double[]> trees, double heading, double first)
        {
            for (int scan = 0; scan < 4; scan++)
            { map.Integrate(MapCamera(epoch, heading), BenchScanFrom(trees, 0, 0, heading), first + scan * .25); }
        }
        Scan(trunk, -20, 10);
        Check(map.Obstacles(10.75).Count == 1, "The trunk must be one confirmed cell: " + map.Obstacles(10.75).Count);
        Scan(trunk, 0, 12);
        Check(map.TurningScans == 0 && map.Obstacles(12.75).Count == 1,
            "The map lost a trunk 2.1 m away that is 7 degrees beside the view");
        Scan(none, -20, 14);
        Check(map.Mapped(14.75).Count == 0, "A trunk that is gone stayed in the map");

        // The depth columns of a 90 degree camera are 3.6 degrees apart. An obstacle between two columns goes too.
        for (int scan = 0; scan < 3; scan++)
        { map.Integrate(MapCamera(epoch, 0), PointScan(new[] { new[] { 20.2, .2, 0 } }), 20 + scan * .25); }
        var columns = new[] { -5.4, -1.8, 1.8, 5.4 }.Select(angle => (angle + .57) * Math.PI / 180)
            .Select(angle => new[] { 40 * Math.Cos(angle), 40 * Math.Sin(angle), 10 }).ToList();
        for (int scan = 0; scan < 3; scan++)
        { map.Integrate(MapCamera(epoch, 0), PointScan(columns), 21 + scan * .25); }
        Check(map.Mapped(21.5).Count == 0, "An obstacle between two depth columns stayed in the map");
    }

    // Depth can scan at the camera rate. Frames 33 ms apart share their errors: a blunder in 3 frames (67 ms) must not
    // confirm (it needs 0.1 s from first to last), and frames that see through a real obstacle must not remove it
    // before 0.4 s (ObstacleMemory.ClearSpanSeconds).
    // Random single-scan noise must confirm no more often per scan at 30 Hz than at 5 Hz.
    private static void ObstacleMemoryScanRate(object epoch)
    {
        // Frames 34 ms apart: 3 span 68 ms, 4 span 102 ms (a 33.3 ms frame lands on 0.1 s and confirms by jitter).
        const double Frame = .034;
        var burst = new ObstacleMemory();
        for (int scan = 0; scan < 3; scan++) { burst.Integrate(MapCamera(epoch, 0), PointScan(PoleScene()), scan * Frame); }
        Check(burst.Obstacles(1).Count == 0, "Three frames 67 ms apart confirmed an obstacle");
        burst.Integrate(MapCamera(epoch, 0), PointScan(PoleScene()), 3 * Frame);
        Check(burst.Obstacles(1).Count == 1, "Four frames 0.1 s apart did not confirm the pole");
        var ground = PoleScene().Where(point => point[2] > 5).ToList();
        for (int scan = 4; scan < 16; scan++) { burst.Integrate(MapCamera(epoch, 0), PointScan(ground), scan * Frame); }
        Check(burst.Mapped(1).Count == 1, "Twelve frames 0.37 s apart that saw through the pole removed it");
        burst.Integrate(MapCamera(epoch, 0), PointScan(ground), 16 * Frame);
        Check(burst.Mapped(1).Count == 0, "Frames 0.4 s apart that saw through the pole did not remove it");

        // 30 places 20 m away, 4 m or more apart (no common neighbour cells), each hit by a scan's noise with
        // probability 0.06, independently. The same hits replay at 5 Hz and 30 Hz.
        const int Places = 30, Scans = 60, Trials = 40;
        var places = Enumerable.Range(0, Places).Select(index => new[] {
            Math.Floor(20 * Math.Cos(index * 2 * Math.PI / Places)) + .5,
            Math.Floor(20 * Math.Sin(index * 2 * Math.PI / Places)) + .5, 0.0 }).ToList();
        var random = new Random(20261211);
        int memory5 = 0, memory30 = 0, window5 = 0, window30 = 0;
        for (int trial = 0; trial < Trials; trial++)
        {
            var hits = Enumerable.Range(0, Scans).Select(scan => places.Where(place => random.NextDouble() < .06)
                .ToList()).ToList();
            foreach (double rate in new[] { 5.0, 30 })
            {
                var map = new ObstacleMemory();
                for (int scan = 0; scan < Scans; scan++)
                { map.Integrate(MapCamera(epoch, 0), PointScan(hits[scan]), 1000 + scan / rate); }
                // Before the scan-count window and the span: 3 scans within 2 s (a count here).
                int window = places.Count(place =>
                {
                    var times = hits.Select((points, scan) => (points, scan)).Where(pair => pair.points.Contains(place))
                        .Select(pair => pair.scan / rate).ToList();
                    return times.Any(time => times.Count(other => other <= time && time - other <= 2) >= 3);
                });
                if (rate == 5) { memory5 += map.Mapped(2000).Count; window5 += window; }
                else { memory30 += map.Mapped(2000).Count; window30 += window; }
            }
        }
        int total = Places * Trials;
        Console.WriteLine("  Scan-rate noise, places confirmed of " + total + " in " + Scans + " scans: 5 Hz " + memory5 +
            " (3 scans in 2 s: " + window5 + "), 30 Hz " + memory30 + " (3 scans in 2 s: " + window30 + ")");
        Check(window30 > 2 * window5, "The noise case must confirm more at 30 Hz with a 2 s window: " + window30 + " of " +
            total + " against " + window5);
        Check(memory5 <= window5 && memory30 <= memory5 * 1.15,
            "Random single-scan noise confirmed more often per scan at 30 Hz: " + memory30 + " against " + memory5 +
            " at 5 Hz, of " + total);
    }

    // A long flight fills the memory: confirmed cells stay until seen through. When it is full, a new obstacle near the
    // aircraft must still confirm; the farthest cells make room.
    private static void ObstacleMemoryFull()
    {
        var map = new ObstacleMemory();
        var epoch = new object();
        double time = 0;
        int heading = 0;
        // Scans that turn 90 degrees in 0.2 s add hits and never clear a cell, so each patch stays.
        bool Scan(IList<double[]> points)
        {
            heading = (heading + 90) % 360; time += .2;
            return map.Integrate(MapCamera(epoch, heading), PointScan(points), time);
        }
        // Patches of 32 x 24 cells (north, east), 100 to 424 m north of the aircraft at HOME, each confirmed by 3 scans:
        // more cells than the memory holds.
        int patches = (ObstacleMemory.MaximumCells + 767) / 768;
        var all = new List<double[]>();
        for (int patch = 0; patch < patches; patch++)
        {
            var points = new List<double[]>();
            for (int cell = 0; cell < 768; cell++)
            { points.Add(new[] { 100.5 + patch / 12 * 30 + cell / 32, -399.5 + patch % 12 * 40 + cell % 32, 0 }); }
            for (int scan = 0; scan < 3; scan++) { Scan(points); }
            all.AddRange(points);
        }
        for (int scan = 0; scan < 3; scan++) { Check(Scan(PoleScene()), "A pole scan was refused"); }
        var near = map.Near(0, 0, 10, 40, 3, time);
        Check(near.Count == 1 && near[0][0] > 19 && near[0][0] < 22,
            "A full memory dropped a new obstacle 20 m ahead: " + near.Count + " near cells");
        // Each cell holds one point, so it reports that point exactly (map cells are east, north).
        var kept = new HashSet<(double, double)>(map.Mapped(time).Select(cell => (cell[1], cell[0])));
        double Range(double[] point) => Math.Sqrt(point[0] * point[0] + point[1] * point[1]);
        var nearest = all.OrderBy(Range).First();
        var farthest = all.OrderBy(Range).Last();
        Check(kept.Count <= ObstacleMemory.MaximumCells && kept.Contains((nearest[0], nearest[1])) &&
            !kept.Contains((farthest[0], farthest[1])), "A full memory must drop the farthest cells and keep the " +
            "nearest: " + kept.Count + " cells");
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

    // The fly follow overlay over a 640 x 480 frame from HOME, 10 m up, pitched 10 degrees down: a pole 20 m north is
    // mapped and the route bends 3 m east past it. The ribbon must lie below the horizon, the pole must stand as a red
    // column (it bounds the route) at its bearing, and a route from another epoch must draw nothing.
    private static void PlannedPathOverlay()
    {
        var epoch = new object();
        var map = new ObstacleMemory();
        for (int scan = 0; scan < 3; scan++) { map.Integrate(MapCamera(epoch, 0), PointScan(PoleScene()), 100 + scan * .2); }
        var route = new FollowRoute(epoch, 0, 0, new List<double[]> { new[] { 0.0, 0.0 }, new[] { 12.0, 3.0 },
            new[] { 30.0, 3.0 } }, 0);
        var calibration = new VideoInputProfile { TrackingCalibrated = true, HorizontalFovDeg = 90 };
        var image = new System.Drawing.Size(640, 480);
        byte[] pixels = null;
        bool drawn = false, foreign = true;
        var thread = new System.Threading.Thread(() =>
        {
            var visual = new System.Windows.Media.DrawingVisual();
            using (var graphics = visual.RenderOpen())
            {
                drawn = EmbeddedVideoPlayer.DrawRoute(graphics, route, map, 100.5, MapCamera(epoch, 0), calibration,
                    image, new System.Drawing.RectangleF(0, 0, 640, 480));
                foreign = EmbeddedVideoPlayer.DrawRoute(graphics, new FollowRoute(new object(), 0, 0, null, 0), map,
                    100.5, MapCamera(epoch, 0), calibration, image, new System.Drawing.RectangleF(0, 0, 640, 480));
            }
            var bitmap = new System.Windows.Media.Imaging.RenderTargetBitmap(640, 480, 96, 96,
                System.Windows.Media.PixelFormats.Pbgra32);
            bitmap.Render(visual);
            pixels = new byte[640 * 480 * 4];
            bitmap.CopyPixels(pixels, 640 * 4, 0);
            var png = new System.Windows.Media.Imaging.PngBitmapEncoder();
            png.Frames.Add(System.Windows.Media.Imaging.BitmapFrame.Create(bitmap));
            using (var file = File.Create(Path.Combine(Path.GetTempPath(), "nomad-route-overlay.png"))) { png.Save(file); }
        });
        thread.SetApartmentState(System.Threading.ApartmentState.STA);
        thread.Start();
        Check(thread.Join(TimeSpan.FromSeconds(10)), "The overlay render did not finish within 10 s");
        Check(drawn && !foreign, "The route must draw in its own epoch and nothing in another");
        // Horizon: 10 degrees above the image centre; focal length 320 px for a 90-degree view.
        int horizon = (int)(240 - 320 * Math.Tan(10 * Math.PI / 180));
        int ribbonAbove = 0, ribbonBelow = 0, redAtPole = 0;
        for (int y = 0; y < 480; y++)
        {
            for (int x = 0; x < 640; x++)
            {
                int at = (y * 640 + x) * 4;
                byte blue = pixels[at], green = pixels[at + 1], red = pixels[at + 2];
                if (blue > 60 && green > 50 && red < 30) { if (y < horizon) { ribbonAbove++; } else { ribbonBelow++; } }
                if (red > 150 && green < 120 && blue < 120 && Math.Abs(x - 323) <= 6) { redAtPole++; }
            }
        }
        Check(ribbonBelow > 2000 && ribbonAbove == 0, "The route ribbon must lie on the ground below the horizon, was " +
            ribbonBelow + " below and " + ribbonAbove + " above");
        Check(redAtPole > 30, "The pole bounding the route must stand as a red column at its bearing, was " + redAtPole);
    }

    // An obstacle column fades with the age of its cell: full red when just confirmed, about 35 % at the memory limit.
    private static void ObstacleColumnsFadeByAge()
    {
        var epoch = new object();
        var map = new ObstacleMemory();
        for (int scan = 0; scan < 3; scan++) { map.Integrate(MapCamera(epoch, 0), PointScan(PoleScene()), 100 + scan * .2); }
        var route = new FollowRoute(epoch, 0, 0, new List<double[]> { new[] { 0.0, 0.0 }, new[] { 12.0, 3.0 },
            new[] { 30.0, 3.0 } }, 0);
        var calibration = new VideoInputProfile { TrackingCalibrated = true, HorizontalFovDeg = 90 };
        int brightest(double seconds)
        {
            var pixels = RoutePixels(route, map, seconds, MapCamera(epoch, 0));
            // Above the horizon, where only the column is drawn; premultiplied red is the column's opacity.
            int red = 0;
            for (int y = 20; y < 150; y++)
            for (int x = 316; x <= 330; x++) { red = Math.Max(red, pixels[(y * 640 + x) * 4 + 2]); }
            return red;
        }
        int now = brightest(100.5), old = brightest(100.3 + ObstacleMemory.MemorySeconds);
        Check(now > 200 && old > 60 && old < 110, "A column must fade from full red to about 35 %: just confirmed " +
            now + ", at the memory limit " + old);
        Check(brightest(100.5 + ObstacleMemory.MemorySeconds) == 0, "A column past the memory limit must not be drawn");
    }

    // The route overlay alone over a 640 x 480 frame with a 90-degree view: premultiplied BGRA pixels.
    private static byte[] RoutePixels(FollowRoute route, ObstacleMemory map, double seconds, GroundCameraEstimate camera)
    {
        var pixels = new byte[640 * 480 * 4];
        var thread = new System.Threading.Thread(() =>
        {
            var visual = new System.Windows.Media.DrawingVisual();
            using (var graphics = visual.RenderOpen())
            {
                EmbeddedVideoPlayer.DrawRoute(graphics, route, map, seconds, camera,
                    new VideoInputProfile { TrackingCalibrated = true, HorizontalFovDeg = 90 },
                    new System.Drawing.Size(640, 480), new System.Drawing.RectangleF(0, 0, 640, 480));
            }
            var bitmap = new System.Windows.Media.Imaging.RenderTargetBitmap(640, 480, 96, 96,
                System.Windows.Media.PixelFormats.Pbgra32);
            bitmap.Render(visual);
            bitmap.CopyPixels(pixels, 640 * 4, 0);
        });
        thread.SetApartmentState(System.Threading.ApartmentState.STA);
        thread.Start();
        Check(thread.Join(TimeSpan.FromSeconds(10)), "The route render did not finish within 10 s");
        return pixels;
    }

    // From 4 m away, 60 degrees down and 10 m up, the top of the 13 m pole is behind the camera. The pole foot is
    // 10.66 m along the view axis and 1.54 m below it, at row 286. The red column must go from there to the top edge.
    private static void CloseColumnStaysWhenTheCameraLooksDown()
    {
        var epoch = new object();
        var map = new ObstacleMemory();
        for (int scan = 0; scan < 3; scan++) { map.Integrate(MapCamera(epoch, 0), PointScan(PoleScene()), 100 + scan * .2); }
        double latitude = MapHomeLatitude + 16.2 / 6378137 * 180 / Math.PI;
        var camera = new GroundCameraEstimate(epoch, latitude, MapHomeLongitude, 110, 100, -60, 0, 0, 1, "test", 0,
            MapHomeLatitude, MapHomeLongitude);
        var route = new FollowRoute(epoch, 0, 0, new List<double[]> { new[] { 3.0, 16.2 }, new[] { 3.0, 30.0 } }, 0);
        var pixels = RoutePixels(route, map, 100.5, camera);
        var rows = Enumerable.Range(0, 480).Where(y => Enumerable.Range(310, 60).Any(x =>
        {
            int at = (y * 640 + x) * 4;
            return pixels[at + 2] > 150 && pixels[at + 1] < 120 && pixels[at] < 120;
        })).ToList();
        Check(rows.Count > 270 && rows[0] <= 2 && Math.Abs(rows.Last() - 286) <= 4,
            "The column must go from the pole foot at row 286 to the top edge, was " + rows.Count + " rows" +
            (rows.Count == 0 ? "" : ", " + rows[0] + " to " + rows.Last()));
    }

    // The ends of an upright column 6 m north of a camera 10 m up. Its image row is 240 less 320 times the tangent of
    // the angle above the view axis.
    private static void ColumnEndsAreCutAtTheView()
    {
        var epoch = new object();
        var calibration = new VideoInputProfile { TrackingCalibrated = true, HorizontalFovDeg = 90 };
        var image = new System.Drawing.Size(640, 480);
        (System.Drawing.PointF Foot, System.Drawing.PointF Top)? Ends(double pitch, double north, double topUp) =>
            GroundProjection.TryProjectColumn(calibration, image, new GroundCameraEstimate(epoch, MapHomeLatitude,
                MapHomeLongitude, 110, 100, pitch, 0, 0, 1, "test"), north, 0, 10, 10 - topUp, out var foot,
                out var top) ? (foot, top) : ((System.Drawing.PointF, System.Drawing.PointF)?)null;
        double Row(double above) => 240 - 320 * Math.Tan(above * Math.PI / 180);
        double down = Math.Atan2(10, 6) * 180 / Math.PI;

        var whole = Ends(-30, 6, 12);
        Check(whole.HasValue && Math.Abs(whole.Value.Foot.Y - Row(30 - down)) < .1 &&
            Math.Abs(whole.Value.Top.Y - Row(30 + Math.Atan2(2, 6) * 180 / Math.PI)) < .1,
            "A column in front of the camera must keep both ends, was " + whole);
        var tall = Ends(-60, 6, 18);
        Check(tall.HasValue && Math.Abs(tall.Value.Foot.Y - Row(60 - down)) < .1 && tall.Value.Top.Y < -1000 &&
            tall.Value.Top.Y > -20000 && Math.Abs(tall.Value.Top.X - 320) < .1,
            "A top behind the camera must be cut above the image, was " + tall);
        var up = Ends(45, 6, 18);
        Check(up.HasValue && up.Value.Foot.Y > 1000 && Math.Abs(up.Value.Top.Y - Row(Math.Atan2(8, 6) * 180 / Math.PI - 45)) < .1,
            "A foot behind the camera must be cut below the image, was " + up);
        Check(Ends(-10, -6, 18) == null, "A column behind the camera must have no image");
    }

    // A path that leaves the view and comes back draws two ribbon parts, never one outline across the gap.
    private static void RouteRibbonSplitsAtGaps()
    {
        var path = new List<double[]> { new[] { 0.0, 0.0 }, new[] { 0.0, 20.0 } };
        System.Windows.Point? Pixel(double east, double north, double height) =>
            north > 8 && north < 12 ? (System.Windows.Point?)null : new System.Windows.Point(100 + east * 10, north * 10);
        var runs = EmbeddedVideoPlayer.Ribbon(path, 0, Pixel);
        Check(runs.Count == 2 && runs[0].All(point => point.Y <= 80) && runs[1].All(point => point.Y >= 120),
            "A path out of view in its middle must draw two ribbon parts, was " + runs.Count + ": " +
            string.Join(" | ", runs.Select(run => run.Min(point => point.Y) + ".." + run.Max(point => point.Y))));
        Check(EmbeddedVideoPlayer.Ribbon(path, 0, (east, north, height) => new System.Windows.Point(east, north))
            .Count == 1, "A path fully in view must draw one ribbon");
    }

    private static double SegmentDistance(double[] a, double[] b, double[] point)
    {
        double dn = b[0] - a[0], de = b[1] - a[1], squared = dn * dn + de * de;
        double t = squared > 0 ? Math.Max(0, Math.Min(1, ((point[0] - a[0]) * dn + (point[1] - a[1]) * de) / squared)) : 0;
        return Math.Sqrt(Math.Pow(point[0] - a[0] - t * dn, 2) + Math.Pow(point[1] - a[1] - t * de, 2));
    }

    private static string Describe(List<float[]> points) =>
        string.Join("; ", points.Select(p => string.Join(",", p.Select(v => v.ToString("0.###")))));

    // The aircraft stood at its last report, 0.5 s ago. NOMAD sent 5 m/s north from 0.8 s ago on. A stop command now
    // does not take these setpoints back. A trunk nearer than the clearance to the end of this motion is a no.
    private static void StopRuleSeesSentSetpoints()
    {
        const double Age = .5, First = .8, Speed = 5;
        var sent = new List<double[]> { new[] { 2.0, 0, 0 } };
        for (int ago = 8; ago > 0; ago--) { sent.Add(new[] { ago * .1, Speed, 0 }); }
        var motion = new AircraftMotion(0, 0, 0, 0, sent, BenchHold, Age);
        double vn = 0, ve = 0, an = 0, ae = 0, meters = 0;
        for (double time = 0; time < 10; time += .01)
        {
            PathPlanner.Slowest.Step(time < First ? Speed : 0, 0, .01, ref vn, ref ve, ref an, ref ae);
            meters += vn * .01;
        }
        Check(meters > .6, "The setpoints on their way must move the aircraft: " + meters);
        bool CanStop(double trunk) => PathPlanner.CanStop(new List<double[]> { new[] { trunk, 0.0 } }, motion, 0, 0);
        Check(!CanStop(meters + PathPlanner.ClearanceMeters - .3), "The stop rule missed a trunk " +
            (meters + PathPlanner.ClearanceMeters - .3).ToString("0.00") + " m ahead; the aircraft flies " +
            meters.ToString("0.00") + " m toward it");
        Check(CanStop(meters + PathPlanner.ClearanceMeters + 2), "A far trunk must not stop the aircraft");

        // A turn to the east from 5 m/s north. The clock had one slow answer: the report can be 0.4 s younger than it reads,
        // and then the aircraft turns 2 m earlier. The trunk is on that way.
        var north = Enumerable.Range(1, 15).Reverse().Select(ago => new[] { ago * .1, Speed, 0 }).ToList();
        var trunkOnTurn = new[] { 4.5, 2.25 };
        bool CanTurn(double age, double error) => PathPlanner.CanStop(new List<double[]> { trunkOnTurn },
            new AircraftMotion(Speed, 0, 0, 0, north, 1, age, error), 0, 2.5);
        Check(CanTurn(.6, 0) && !CanTurn(.2, 0), "The trunk must be near only the turn of a new report");
        Check(!CanTurn(.6, .4), "The stop rule used only the largest age of the report");
        trunkOnTurn = new[] { 5, 3.5 };
        Check(CanTurn(.6, 0) && CanTurn(.2, 0) && !CanTurn(.4, 0), "The trunk must be between the turns of the two ages");
        Check(!CanTurn(.6, .4), "The stop rule missed a trunk between the turns of the two ages");
    }

    // Steady flight at (north, east): the setpoints sent in the last second were that velocity.
    private static AircraftMotion Steady(double north, double east) => new AircraftMotion(north, east, 0, 0,
        new List<double[]> { new[] { 1.0, north, east }, new[] { .1, north, east } }, PathPlanner.CommandSeconds, 0);

    // The nearest trunk distance ahead (0.1 m steps) at which a 3 m/s command still leaves a stop.
    private static double Room(AircraftMotion motion)
    {
        double meters = 1;
        while (meters < 40 && !PathPlanner.CanStop(new List<double[]> { new[] { meters, 0.0 } }, motion, 3, 0)) { meters += .1; }
        return meters;
    }

    // Random inputs from a fixed seed: goals near and far, outside the grid or inside an obstacle, aircraft inside the
    // clearance, empty and dense maps, missing and non-finite values. Plan must never throw, never return a
    // non-finite command or path point, and hold whenever it refuses.
    private static void PathPlannerRobustness()
    {
        var random = new Random(20261210);
        double[] special = { double.NaN, double.PositiveInfinity, double.NegativeInfinity, 0, 1e-12, 1e300, -1e300 };
        double Value(double range) => random.Next(25) == 0 ? special[random.Next(special.Length)] :
            (random.NextDouble() * 2 - 1) * range;
        bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
        int planned = 0, moving = 0;
        var clock = Stopwatch.StartNew();
        for (int index = 0; index < 4000; index++)
        {
            double goalRange = new[] { 0, 2.5, 25, 80 }[random.Next(4)];
            double goalNorth = Value(goalRange), goalEast = Value(goalRange);
            var near = random.Next(30) == 0 ? null : new List<double[]>();
            int count = new[] { 0, 1, 5, 40, 250 }[random.Next(5)];
            for (int point = 0; near != null && point < count; point++)
            {
                // Around the goal, inside the aircraft's clearance, or anywhere within reach.
                int place = random.Next(3);
                near.Add(place == 0 ? new[] { goalNorth + Value(1.5), goalEast + Value(1.5) } :
                    place == 1 ? new[] { Value(1.2), Value(1.2) } : new[] { Value(35), Value(35) });
            }
            var sent = new List<double[]>();
            for (int setpoint = random.Next(4); setpoint > 0; setpoint--)
            { sent.Add(new[] { random.NextDouble() * 1.5, Value(6), Value(6) }); }
            var motion = new AircraftMotion(Value(6), Value(6), Value(5), Value(5), random.Next(40) == 0 ? null : sent,
                random.Next(10) == 0 ? Value(40) : .1 + random.NextDouble() * 3,
                random.Next(10) == 0 ? Value(2) : random.NextDouble() * .5);
            double north = Value(5), east = Value(5), heading = Value(400), halfView = Value(90);
            string Input() => "input " + index + ": command " + north + ", " + east + "; goal " + goalNorth + ", " +
                goalEast + "; view " + heading + " +/- " + halfView + "; " + (near?.Count.ToString() ?? "null") +
                " points; velocity " + motion.VelocityNorth + ", " + motion.VelocityEast + "; hold " +
                motion.HoldSeconds + " s";
            bool ok;
            double plannedNorth, plannedEast;
            List<double[]> path;
            try
            {
                ok = PathPlanner.Plan(north, east, goalNorth, goalEast, motion, near, heading, halfView,
                    out plannedNorth, out plannedEast, out path);
            }
            catch (Exception error) { throw new InvalidOperationException("Plan threw on " + Input(), error); }
            Check(Finite(plannedNorth) && Finite(plannedEast) &&
                (path == null || path.All(point => point.Length == 2 && Finite(point[0]) && Finite(point[1]))),
                "Plan returned a non-finite command or path on " + Input());
            Check(ok || (plannedNorth == 0 && plannedEast == 0 && path == null), "A refused plan did not hold on " +
                Input());
            if (ok) { planned++; }
            if (plannedNorth * plannedNorth + plannedEast * plannedEast > .0025) { moving++; }
        }
        Console.WriteLine("  Planner robustness: 4000 inputs, " + planned + " planned, " + moving + " moving, " +
            clock.ElapsedMilliseconds + " ms");
    }

    // A blocked straight line runs the grid search, up to 10 times a second inside Mission Planner. Its 121 x 121
    // grids are 117 kB each, above the 85 kB large object heap threshold: they must be reused, not allocated per plan.
    private static void PathPlannerAllocation()
    {
        const int Plans = 3000;
        var pole = new List<double[]> { new[] { 8.0, 0.0 } };
        var motion = Steady(0, 0);
        Check(PathPlanner.Plan(3, 0, 20, 0, motion, pole, 0, 40, out _, out _, out var path) && path.Count > 2,
            "The allocation fixture must run the grid search");
        AppDomain.MonitoringIsEnabled = true;
        GC.Collect(); GC.WaitForPendingFinalizers(); GC.Collect();
        long bytes = AppDomain.CurrentDomain.MonitoringTotalAllocatedMemorySize;
        int full = GC.CollectionCount(2);
        var clock = Stopwatch.StartNew();
        for (int index = 0; index < Plans; index++) { PathPlanner.Plan(3, 0, 20, 0, motion, pole, 0, 40, out _, out _, out _); }
        double perPlan = (AppDomain.CurrentDomain.MonitoringTotalAllocatedMemorySize - bytes) / (double)Plans;
        full = GC.CollectionCount(2) - full;
        Console.WriteLine("  Planner allocation: " + (perPlan / 1024).ToString("F1") + " kB per blocked plan, " + full +
            " gen 2 collections in " + Plans + " plans, " + (clock.Elapsed.TotalMilliseconds / Plans).ToString("F2") +
            " ms per plan");
        Check(perPlan < 117128, "A blocked plan allocated " + (perPlan / 1024).ToString("F1") +
            " kB, at least one grid array");
    }

    private static void MapSteering()
    {
        // ArduCopter SITL stopped from 3 m/s in 3.1 m and from 5 m/s in 7.1 m (GUIDED velocity steps, 2026-12-10).
        // The planner's own response must never stop shorter, delay included.
        foreach (var (speed, measured) in new[] { (3.0, 3.1), (5.0, 7.06) })
        {
            double stop = speed * PathPlanner.Slow.DelaySeconds + PathPlanner.Slow.StopMeters(speed);
            Check(stop >= measured, "The planner must not assume a shorter stop than SITL from " + speed + " m/s: " +
                stop.ToString("0.00") + " m against " + measured + " m");
            Console.WriteLine("planner stop from " + speed + " m/s: " + stop.ToString("0.00") + " m (SITL " + measured + " m)");
        }
        var pole = new List<double[]> { new[] { 8.0, 0.0 } };
        Check(PathPlanner.Plan(3, 0, 20, 0, Steady( 0, 0), new List<double[]>(), 0, 40, out double n, out double e, out var path) &&
            n == 3 && e == 0 && path.Count == 2, "An empty map must not change the command");
        Check(PathPlanner.Plan(3, 0, 20, 0, Steady( 0, 0), pole, 0, 40, out n, out e, out path) && path.Count > 2 &&
            Math.Abs(e) > .1 && n > 0, "A pole 8 m ahead must be planned around, was " + n + ", " + e);
        Check(path.Zip(path.Skip(1), (a, b) => SegmentDistance(a, b, pole[0])).Min() >= PathPlanner.ClearanceMeters - 1e-9,
            "The planned path must keep the clearance from the pole");
        Check(!PathPlanner.Plan(3, 0, 20, 0, Steady( 0, 0), pole, 0, 2, out n, out e, out path) && n == 0 && e == 0 &&
            path == null, "With a narrow view and the pole ahead, the planner must hold rather than leave the view");
        // Within GoalToleranceMeters of a goal whose straight line is blocked, no path leaves the aircraft: hold.
        Check(!PathPlanner.Plan(1, 0, 1.5, 0, Steady(0, 0), new List<double[]> { new[] { 1.5, .8 } }, 0, 40, out n,
            out e, out path) && n == 0 && e == 0 && path == null, "A blocked goal 1.5 m away must hold");
        var wall = Enumerable.Range(-30, 61).Select(east => new[] { 10.0, east * .5 }).ToList();
        Check(!PathPlanner.Plan(3, 0, 20, 0, Steady( 0, 0), wall, 0, 40, out n, out e, out _) && n == 0 && e == 0,
            "A wall across the whole view must hold");
        Check(PathPlanner.Plan(3, 0, 20, 0, Steady( 0, 0), new List<double[]> { new[] { -5.0, 0.0 }, new[] { 30.0, 0.0 } }, 0,
            40, out n, out e, out _) && n == 3 && e == 0, "Obstacles behind or beyond the goal must not steer");
        Check(PathPlanner.Plan(3, 0, 20, 0, Steady( 5, 0), new List<double[]> { new[] { 4.0, 1.5 } }, 0, 40, out n, out e, out _) &&
            n == 3 && e == 0, "Momentum that passes an obstacle with clearance must keep the command");
        Check(PathPlanner.Plan(3, 0, 20, 0, Steady( 0, 5), new List<double[]> { new[] { 0.0, 3.0 } }, 0, 40, out n, out e, out _) &&
            n * n + e * e < 9, "Sliding east at 5 m/s toward an obstacle 3 m east, the north command must slow, was " +
            n + ", " + e);
        Check(!PathPlanner.Plan(3, 0, double.NaN, 0, Steady( 0, 0), pole, 0, 40, out n, out e, out path) && n == 0 && e == 0 &&
            path == null, "A non-finite goal must hold");
        Check(!PathPlanner.Plan(3, 0, 20, 0, Steady( 0, double.PositiveInfinity), pole, 0, 40, out n, out e, out _) && n == 0 &&
            e == 0, "A non-finite velocity must hold");
        Check(!PathPlanner.Plan(3, 0, 20, 0, Steady( 0, 0), new List<double[]> { new[] { double.NaN, 0.0 } }, 0, 40, out n, out e,
            out _) && n == 0 && e == 0, "A non-finite obstacle point must hold");
        Check(PathPlanner.Plan(3, 0, 20, 0, Steady( 0, 0), new List<double[]> { new[] { 0.0, .5 } }, 0, 40, out n, out e, out _) &&
            n * n + e * e > .01 && e <= 0, "An aircraft already too near an obstacle must still move away from it");
        Check(PathPlanner.Plan(3, 0, 20, 0, Steady(0, 0), new List<double[]> { new[] { .5, 0.0 } }, 0, 40, out n, out e,
            out _) && n < -.1 && Math.Abs(e) < .05, "The move out of clearance must lead straight away from the point");
        Check(!PathPlanner.Plan(3, 0, 20, 0, new AircraftMotion(0, 0, 0, 0, null, PathPlanner.CommandSeconds, 0), pole, 0, 40, out n, out e, out _) &&
            n == 0 && e == 0, "Missing sent setpoints must hold");
        Check(!PathPlanner.Plan(3, 0, 20, 0, new AircraftMotion(0, 0, 0, 0, new List<double[]> { new[] { double.NaN, 1, 0 } }, PathPlanner.CommandSeconds, 0),
            pole, 0, 40, out n, out e, out _) && n == 0 && e == 0, "A non-finite sent setpoint must hold");
        // At 3 m/s, queued 5 m/s setpoints (not yet flown by ArduCopter) need more room ahead than steady 3 m/s ones.
        var queued = new AircraftMotion(3, 0, 0, 0, new List<double[]> { new[] { .5, 5.0, 0 }, new[] { .3, 5.0, 0 },
            new[] { .1, 5.0, 0 } }, PathPlanner.CommandSeconds, 0);
        double steadyRoom = Room(Steady(3, 0)), queuedRoom = Room(queued);
        Check(queuedRoom >= steadyRoom + .2, "Queued 5 m/s setpoints must need more room: " + queuedRoom + " m against " +
            steadyRoom + " m");
        // GUID_TIMEOUT 3 s: ArduCopter may fly the command 3 s if NOMAD stops, so it needs far more room.
        var held = new AircraftMotion(3, 0, 0, 0, new List<double[]> { new[] { 1.0, 3.0, 0 }, new[] { .1, 3.0, 0 } }, 3, 0);
        Check(Room(held) >= steadyRoom + 8, "A 3 s guided timeout must need 9 m more room at 3 m/s");
        // A report 0.5 s old: the aircraft has moved on since, so it needs more room.
        var old = new AircraftMotion(3, 0, 0, 0, new List<double[]> { new[] { 1.0, 3.0, 0 }, new[] { .1, 3.0, 0 } },
            PathPlanner.CommandSeconds, .5);
        Check(Room(old) >= steadyRoom + 1.3, "A 0.5 s old report must need 1.5 m more room at 3 m/s");
        // The plan starts where the aircraft is now, the stop rule at the report. 0.5 s after it at 3 m/s, a pole at
        // this distance is 1.5 m farther from the report, so both together must agree with the room above.
        double Planned(double meters)
        {
            PathPlanner.Plan(3, 0, 1, 0, old, new List<double[]> { new[] { meters, 0.0 } }, 0, 40, out double planned,
                out _, out _);
            return planned;
        }
        Check(Planned(Room(old) - 1.5 + .1) == 3 && Planned(Room(old) - 1.5 - .2) < 3, "With a 0.5 s old report, the " +
            "plan slows for a pole at a wrong place: " + Planned(Room(old) - 1.4) + " and " + Planned(Room(old) - 1.7));
        // A late report limits the speed, also without an obstacle: 5 m/s to 0.35 s, 2 m/s at the oldest one.
        foreach (var (age, speed, expected) in new[] { (0.0, 15.0, 15.0), (.1, 15, 15), (.35, 15, 5), (.35, 5, 5),
            (.5, 5, 3.5), (.5, 3, 3), (.65, 5, 2), (.65, 1, 1) })
        {
            var late = new AircraftMotion(3, 0, 0, 0, new List<double[]>(), PathPlanner.CommandSeconds, age);
            Check(PathPlanner.Plan(speed * .6, speed * .8, 60, 80, late, new List<double[]>(), 0, 180, out n, out e, out _) &&
                Math.Abs(n - expected * .6) < 1e-6 && Math.Abs(e - expected * .8) < 1e-6, speed + " m/s with a report " +
                age + " s old gave " + n + ", " + e + ", not " + expected + " m/s");
        }
        TargetFollowLaw.AtRange(45, 0, 45 + 100 / 6378137.0 * 180 / Math.PI, 0, 25, out double latitude, out double longitude);
        Check(Math.Abs(TargetFollowLaw.Range(45, 0, latitude, longitude) - 25) < 1e-6 && longitude == 0,
            "The depth range must move the target along the line of sight");
    }
}
