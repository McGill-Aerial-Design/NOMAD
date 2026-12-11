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
        // Pinned on the code before the far-ground band (8aa7ea9): the gate change must not add sky hits or points.
        string expectedSky = "0/0/0 0/0/0 far-sky 0/0/0 0/0/0 0/0/0 far-sky 0/0/0 0/0/0 0/0/0 far-sky 0/0/0 0/0/0 0/0/0 " +
            "far-sky 0/0/0 0/0/0 0/0/0 far-sky 0/232/2944 0/0/0 0/0/0 far-sky 0/232/77 0/0/0 0/0/0 " +
            "far-sky 0/0/0 0/0/0 0/0/0 far-sky 0/0/0 0/0/0 0/0/0 far-sky refused 0/161/172 0/0/0 " +
            "far-sky 0/113/7140 0/0/0 0/0/0 far-sky 0/0/0 0/116/185 0/0/0 far-sky refused 0/0/0 0/0/0 " +
            "far-sky 0/0/0 0/309/286 0/309/290 far-sky 0/309/286 0/0/0 0/0/0 far-sky 0/0/0 0/160/260 " +
            "0/160/269 far-sky 0/160/274 ";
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
        // Eight trunks or a wall at 30 m cover the 32-50 m ground, so the gate keeps the nearer 10th percentile.
        // Pitched 20 degrees down at 4 m, the farthest ground in view is 30 m: a 30 m trunk there reads as far as
        // that ground and stays unknown, because nothing nearer than the sky separates it from sky noise.
        const string expected = "HH-H--HH-HH-HH--";
        Check(hits.ToString() == expected, "Far trunk hits changed: " + hits + ", expected " + expected + "\n" + table);
    }
}
