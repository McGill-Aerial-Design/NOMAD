// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;
using System.Text;
using NOMAD.MissionPlanner;

internal static partial class VideoLifetimeTests
{
    // Constructed grids only: the disparity a far trunk would truly have, not what the model resolves.
    // A 12 m trunk one cell wide stands at a forward distance ahead of a camera looking east over flat ground; columns
    // puts one trunk in each listed grid column (all columns: a wall).
    private static string TrunkCase(double height, double pitch, double distance, out bool hit, int[] columns = null)
    {
        var calibration = new VideoInputProfile { TrackingCalibrated = true, HorizontalFovDeg = 90 };
        var image = new Size(640, 480);
        var camera = new GroundCameraEstimate(new object(), 45, 0, 100 + height, 100, pitch, 0, 90, 1, "test");
        var grid = GroundDisparity(calibration, image, camera);
        double focal = image.Width / 2.0;
        var trunk = new List<int>();
        foreach (int column in columns ?? new[] { 16 })
        for (int row = 0; row < DepthRows; row++)
        {
            int index = row * DepthColumns + column;
            GroundProjection.Rotate(camera, 1, ((column + .5) * image.Width / DepthColumns - image.Width / 2.0) / focal,
                ((row + .5) * image.Height / DepthRows - image.Height / 2.0) / focal, out _, out double east, out double down);
            double depth = distance / east, z = down * depth;
            if (east > 0 && z <= height && z >= height - 12) { grid[index] = (float)(2 / depth + .1); trunk.Add(index); }
        }
        string reason = DepthObstacles.Scan(grid, DepthColumns, DepthRows, image, calibration, camera, 90, out var scan);
        hit = reason == null && trunk.Any(index => scan.Hits[index]);
        if (reason != null) { return "refused: " + reason; }
        if (hit) { return "HIT " + scan.Hits.Count(cell => cell) + " cells, nearest " + scan.NearestMeters.ToString("0.0") + " m"; }
        // Name the rule that drops each trunk cell, in the order DepthObstacles applies them.
        var rules = new SortedSet<string>();
        foreach (int index in trunk)
        {
            double n = scan.North[index], e = scan.East[index], d = scan.Down[index];
            if (double.IsNaN(n)) { rules.Add("sky gate"); continue; }
            double h = Math.Sqrt(n * n + e * e);
            GroundProjection.Rotate(camera, 1, ((index % DepthColumns + .5) * image.Width / DepthColumns - image.Width / 2.0)
                / focal, ((index / DepthColumns + .5) * image.Height / DepthRows - image.Height / 2.0) / focal,
                out double rn, out double re, out double rd);
            bool open = rd / Math.Sqrt(rn * rn + re * re + rd * rd) <= Math.Sin(5 * Math.PI / 180);
            double depth = e / re;
            if (!open && !(depth < .6 * height / rd)) { rules.Add("0.6 ratio"); }
            else if (d > DepthObstacles.BelowClearanceMeters || d < -DepthObstacles.AboveBandMeters) { rules.Add("vertical band"); }
            else if (h > DepthObstacles.MaximumRangeMeters) { rules.Add("range cap"); }
            else { rules.Add("2-neighbour"); }
        }
        return "miss: " + string.Join(", ", rules) + " (" + trunk.Count + " trunk cells)";
    }

    // Open sky with noise, optionally behind a 15 m treeline wall across the whole image. Curved reads disparity as
    // (1 / depth)^1.5, as the sky case in DepthObstacleGeometry: the linear fit then puts the sky within tens of metres.
    // Far sky makes the ground 32 to 50 m away read as sky (water, haze or a crest), so the far-ground gate sees sky.
    // Returns hit cells, then 3D points on open rays (within 5 degrees of the horizon or above) and their farthest range.
    private static string SkyCase(double height, double pitch, bool curved, double treeline, out int hits,
        bool farSky = false)
    {
        var calibration = new VideoInputProfile { TrackingCalibrated = true, HorizontalFovDeg = 90 };
        var image = new Size(640, 480);
        var camera = new GroundCameraEstimate(new object(), 45, 0, 100 + height, 100, pitch, 0, 90, 1, "test");
        var grid = GroundDisparity(calibration, image, camera);
        var random = new Random(11);
        var open = new bool[grid.Length];
        for (int index = 0; index < grid.Length; index++)
        {
            GroundProjection.Rotate(camera, 1, ((index % DepthColumns + .5) * image.Width / DepthColumns - 320) / 320.0,
                ((index / DepthColumns + .5) * image.Height / DepthRows - 240) / 320.0, out double north, out double east, out double down);
            open[index] = down / Math.Sqrt(north * north + east * east + down * down) <= Math.Sin(5 * Math.PI / 180);
            double depth = treeline / east, z = down * depth;
            if (treeline > 0 && east > 0 && z <= height && z >= height - 15 && 2 / depth + .1 > grid[index])
            { grid[index] = (float)(2 / depth + .1); }
            if (farSky && !open[index] && height / down >= 32 && height / down <= 50) { grid[index] = .1f; }
            if (grid[index] == .1f) { grid[index] = (float)(.1 + random.NextDouble() * .002); }
            else if (curved) { grid[index] = (float)(.1 + 2 * Math.Pow((grid[index] - .1) / 2, 1.5)); }
        }
        string reason = DepthObstacles.Scan(grid, DepthColumns, DepthRows, image, calibration, camera, 90, out var scan);
        hits = reason == null ? scan.Hits.Count(cell => cell) : -1;
        if (reason != null) { return "refused"; }
        var ranges = Enumerable.Range(0, grid.Length).Where(index => open[index] && !double.IsNaN(scan.North[index]))
            .Select(index => Math.Sqrt(scan.North[index] * scan.North[index] + scan.East[index] * scan.East[index])).ToList();
        return hits + "/" + ranges.Count + "/" + (ranges.Count == 0 ? 0 : ranges.Max()).ToString("0");
    }

    private static void DepthFarTrunks()
    {
        var sky = new StringBuilder();
        var skyHits = new StringBuilder();
        foreach (double height in new[] { 4.0, 10.0, 30.0, 50.0 })
        {
            foreach (double pitch in new[] { 0.0, -20.0 })
            {
                foreach (bool curved in new[] { false, true })
                {
                    foreach (double treeline in new[] { 0.0, 80.0 })
                    {
                        sky.Append(SkyCase(height, pitch, curved, treeline, out int skyHit)).Append(' ');
                        skyHits.Append(skyHit).Append(' ');
                    }
                    sky.Append("far-sky ").Append(SkyCase(height, pitch, curved, 0, out int farHit, true)).Append(' ');
                    skyHits.Append(farHit).Append(' ');
                }
            }
        }
        Console.WriteLine("constructed-grid sky/treeline hits/open points/farthest open point m (h 4, 10, 30, 50 m; " +
            "each level, pitched -20; each linear sky, linear treeline 80 m, curved sky, curved treeline): " + sky);
        // Pinned on the code with the pooled ground fit: no sky hits. Water below the aircraft that reads as sky (far-sky
        // at 30 m) does not refuse the scan: the ground beyond it gives the scale.
        string expectedSky = "0/0/0 0/0/0 far-sky 0/0/0 0/0/0 0/0/0 far-sky 0/0/0 0/0/0 0/0/0 far-sky 0/0/0 0/0/0 0/0/0 " +
            "far-sky 0/0/0 0/0/0 0/0/0 far-sky 0/0/0 0/0/0 0/0/0 far-sky 0/0/0 0/0/0 0/0/0 far-sky 0/0/0 " +
            "0/0/0 0/0/0 far-sky 0/0/0 0/0/0 0/0/0 far-sky 0/0/0 0/113/163 0/0/0 far-sky 0/227/217 0/0/0 " +
            "0/0/0 far-sky 0/0/0 0/96/171 0/0/0 far-sky 0/96/192 0/0/0 0/0/0 far-sky 0/0/0 0/289/261 " +
            "0/289/264 far-sky 0/289/261 0/0/0 0/0/0 far-sky 0/0/0 0/143/239 0/143/253 far-sky 0/143/245 ";
        Check(sky.ToString() == expectedSky && skyHits.ToString().Split(' ').All(value => value == "" || value == "0" ||
            value == "-1"), "Sky or a far treeline changed: " + sky);

        var table = new StringBuilder("constructed-grid trunk, 1 cell wide, 12 m tall, 90 deg HFOV, 640x480\n");
        var hits = new StringBuilder();
        foreach (double height in new[] { 4.0, 10.0 })
        {
            foreach (double pitch in new[] { 0.0, -20.0 })
            {
                foreach (double distance in new[] { 20.0, 30.0, 45.0 })
                {
                    string result = TrunkCase(height, pitch, distance, out bool hit);
                    table.AppendLine("h " + height + " m, pitch " + pitch + ", trunk " + distance + " m: " + result);
                    hits.Append(hit ? 'H' : '-');
                }
            }
        }
        // Several trunks every fourth column, and a wall, 30 m ahead at 4 m height with the camera level.
        foreach (int count in new[] { 2, 4, 8, 32 })
        {
            var columns = Enumerable.Range(0, count).Select(i => count == 32 ? i : 2 + 4 * i).ToArray();
            string result = TrunkCase(4, 0, 30, out bool hit, columns);
            table.AppendLine("h 4 m, pitch 0, " + (count == 32 ? "wall" : count + " trunks") + " 30 m: " + result);
            hits.Append(hit ? 'H' : '-');
        }
        Console.WriteLine(table);
        // h4 level, h4 pitched, h10 level, h10 pitched; each 20, 30, 45 m; then 2, 4, 8 trunks and a wall at 30 m.
        // A wall at 30 m covers the 32-50 m ground, so the gate keeps the nearer 10th percentile, and no sky shows
        // beside it. Eight trunks do the same to the ground, but each stands out from the sky between them.
        // Pitched 20 degrees down at 4 m, the farthest ground in view is 30 m: the trunk there stands out from the sky.
        // The two trunks at the image edges are 39 m away: the range limit uses the fitted depth, which reads past 40 m.
        const string expected = "HH-HH-HH-HH--HH-";
        Check(hits.ToString() == expected, "Far trunk hits changed: " + hits + ", expected " + expected + "\n" + table);

        // The range of a trunk ahead from a pooled full-resolution image: it must allow for the pooling. Pitch, roll and
        // distance; pitched 30 degrees down, a 30 m trunk shows only where the ground behind it is too near to compare.
        foreach (var pose in new[] { new[] { 0.0, 0, 30 }, new[] { 0.0, 30, 30 }, new[] { 0.0, 60, 30 },
            new[] { -15.0, 0, 30 }, new[] { -15.0, 30, 30 }, new[] { -30.0, 0, 20 } })
        {
            double pitch = pose[0], roll = pose[1], distance = pose[2];
            var scan = PooledScan(4, pitch, roll, distance);
            Check(Math.Abs(scan.NearestMeters - distance) < .5, "A trunk " + distance + " m ahead (pitch " + pitch +
                ", roll " + roll + ") read " + scan.NearestMeters.ToString("0.0") + " m");
        }
        // Flat ground under a rolled camera: each image row near the horizon holds sky and ground.
        foreach (double height in new[] { 2.5, 3.0, 4.0 })
        {
            foreach (double roll in new[] { 0.0, 10.0, 30.0 })
            {
                var scan = PooledScan(height, 0, roll, double.PositiveInfinity);
                Check(!scan.Hits.Any(cell => cell), "Flat ground at " + height + " m and roll " + roll +
                    " read as an obstacle at " + scan.NearestMeters.ToString("0.0") + " m");
            }
        }
        // Propellers across most of the image are masked: they must not hide the trunk between them.
        var airframe = new bool[DepthColumns * DepthRows];
        for (int index = 0; index < airframe.Length; index++)
        { airframe[index] = index / DepthColumns < 12 && (index % DepthColumns < 10 || index % DepthColumns > 21); }
        Check(Math.Abs(PooledScan(4, -15, 0, 28, airframe).NearestMeters - 28) < .5,
            "A masked airframe beside a trunk 28 m ahead must not hide it");
    }

    // A wall taller than the aircraft, straight ahead over flat ground, with 3% noise. The scale must come from the ground
    // and not from the wall: the wall reads at its distance. Too near to show enough ground, it may refuse, never misread.
    private static void DepthWideWalls()
    {
        var table = new StringBuilder();
        var wrong = new StringBuilder();
        var random = new Random(3);
        foreach (var pose in new[] { new[] { 4.0, -10, 0 }, new[] { 6.0, -10, 0 }, new[] { 10.0, -10, 0 },
            new[] { 4.0, -20, 0 }, new[] { 6.0, -20, 0 }, new[] { 10.0, -20, 0 }, new[] { 6.0, -10, 20 }, new[] { 6.0, -10, 90 } })
        {
            double height = pose[0], pitch = pose[1], roll = pose[2];
            // The 80 degree lens sees 32 degrees down from its axis, 40 when the aircraft is on its side.
            double nearestGround = height / Math.Tan(((roll == 90 ? 40 : 32.2) - pitch) * Math.PI / 180);
            foreach (double width in new[] { 6.0, 30.0, 400.0 })
            {
                foreach (double distance in new[] { 8.0, 10, 12, 15, 20 })
                {
                    string scene = "height " + height + ", pitch " + pitch + ", roll " + roll + ", " + width + " m wide, " +
                        distance + " m ahead: ";
                    var clean = WallGrid(height, pitch, roll, width, distance);
                    for (int trial = 0; trial < 5; trial++)
                    {
                        var grid = clean.Select(value => (float)(.1 + value * (.97 + .06 * random.NextDouble()))).ToArray();
                        string reason = DepthObstacles.Scan(grid, DepthColumns, DepthRows, new Size(640, 480),
                            new VideoInputProfile { TrackingCalibrated = true, HorizontalFovDeg = 80 },
                            WallCamera(height, pitch, roll), 90, out var scan);
                        string result = reason ?? scan.NearestMeters.ToString("0.0") + " m";
                        if (trial == 0) { table.AppendLine(scene + result); }
                        if (reason == null ? Math.Abs(scan.NearestMeters / distance - 1) > .08 : distance > 1.6 * nearestGround)
                        { wrong.AppendLine(scene + result); }
                    }
                }
            }
        }
        Console.WriteLine(table);
        Check(wrong.Length == 0, "A wide wall read at the wrong distance, or was lost:\n" + wrong);
    }

    private static GroundCameraEstimate WallCamera(double height, double pitch, double roll) =>
        new GroundCameraEstimate(new object(), 45, 0, 100 + height, 100, pitch, roll, 90, 1, "test");

    // Disparity of the wall and the ground, each cell pooled as MonocularDepth.Pool does.
    private static double[] WallGrid(double height, double pitch, double roll, double width, double distance)
    {
        const int Samples = 6;
        var camera = WallCamera(height, pitch, roll);
        double focal = 320 / Math.Tan(40 * Math.PI / 180);
        var grid = new double[DepthColumns * DepthRows];
        var cell = new double[Samples * Samples];
        for (int index = 0; index < grid.Length; index++)
        {
            for (int sample = 0; sample < cell.Length; sample++)
            {
                double x = (index % DepthColumns + (sample % Samples + .5) / Samples) * 640 / DepthColumns;
                double y = (index / DepthColumns + (sample / Samples + .5) / Samples) * 480 / DepthRows;
                GroundProjection.Rotate(camera, 1, (x - 320) / focal, (y - 240) / focal, out double north, out double east,
                    out double down);
                double along = distance / east;
                bool wall = Math.Abs(north * along) < width / 2 && down * along <= height;
                cell[sample] = 2 * (wall ? 1 / along : Math.Max(0, down / height));
            }
            Array.Sort(cell);
            grid[index] = cell[(int)(cell.Length * .9)];
        }
        return grid;
    }

    // A trunk 1.8 m wide and 12 m tall straight ahead over flat ground, each cell pooled as MonocularDepth.Pool does.
    private static DepthObstacleScan PooledScan(double height, double pitch, double roll, double distance,
        bool[] airframe = null)
    {
        const int Samples = 16;
        var calibration = new VideoInputProfile { TrackingCalibrated = true, HorizontalFovDeg = 90 };
        var image = new Size(640, 360);
        var camera = new GroundCameraEstimate(new object(), 45, 0, 100 + height, 100, pitch, roll, 90, 1, "test");
        var grid = new float[DepthColumns * DepthRows];
        for (int index = 0; index < grid.Length; index++)
        {
            var cell = new List<float>();
            for (int sample = 0; sample < Samples * Samples; sample++)
            {
                double x = (index % DepthColumns + (sample % Samples + .5) / Samples) * image.Width / DepthColumns;
                double y = (index / DepthColumns + (sample / Samples + .5) / Samples) * image.Height / DepthRows;
                GroundProjection.Rotate(camera, 1, (x - 320) / 320, (y - 180) / 320, out double north, out double east,
                    out double down);
                double inverse = Math.Max(0, down / height), along = distance / east;
                if (east > 0 && Math.Abs(north * along) < .9 && down * along <= height && down * along >= height - 12)
                { inverse = 1 / along; }
                cell.Add((float)(2 * inverse + .1));
            }
            cell.Sort();
            grid[index] = airframe?[index] == true ? 4 : cell[(int)(cell.Count * .9)];
        }
        string reason = DepthObstacles.Scan(grid, DepthColumns, DepthRows, image, calibration, camera, 90, out var scan,
            airframe);
        Check(reason == null, "Pooled scene was refused: " + reason);
        return scan;
    }
}
