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
    // A 12 m trunk one cell wide stands at a forward distance ahead of a camera looking east over flat ground.
    private static string TrunkCase(double height, double pitch, double distance, out bool hit)
    {
        var calibration = new VideoInputProfile { TrackingCalibrated = true, HorizontalFovDeg = 90 };
        var image = new Size(640, 480);
        var camera = new GroundCameraEstimate(new object(), 45, 0, 100 + height, 100, pitch, 0, 90, 1, "test");
        var grid = GroundDisparity(calibration, image, camera);
        double focal = image.Width / 2.0;
        var trunk = new List<int>();
        for (int row = 0; row < DepthRows; row++)
        {
            int index = row * DepthColumns + 16;
            GroundProjection.Rotate(camera, 1, (16.5 * image.Width / DepthColumns - image.Width / 2.0) / focal,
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
            GroundProjection.Rotate(camera, 1, (16.5 * image.Width / DepthColumns - image.Width / 2.0) / focal,
                ((index / DepthColumns + .5) * image.Height / DepthRows - image.Height / 2.0) / focal,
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
    private static int SkyCase(double height, double pitch, bool curved, double treeline)
    {
        var calibration = new VideoInputProfile { TrackingCalibrated = true, HorizontalFovDeg = 90 };
        var image = new Size(640, 480);
        var camera = new GroundCameraEstimate(new object(), 45, 0, 100 + height, 100, pitch, 0, 90, 1, "test");
        var grid = GroundDisparity(calibration, image, camera);
        var random = new Random(11);
        for (int index = 0; index < grid.Length; index++)
        {
            GroundProjection.Rotate(camera, 1, ((index % DepthColumns + .5) * image.Width / DepthColumns - 320) / 320.0,
                ((index / DepthColumns + .5) * image.Height / DepthRows - 240) / 320.0, out _, out double east, out double down);
            double depth = treeline / east, z = down * depth;
            if (treeline > 0 && east > 0 && z <= height && z >= height - 15 && 2 / depth + .1 > grid[index])
            { grid[index] = (float)(2 / depth + .1); }
            if (grid[index] == .1f) { grid[index] = (float)(.1 + random.NextDouble() * .002); }
            else if (curved) { grid[index] = (float)(.1 + 2 * Math.Pow((grid[index] - .1) / 2, 1.5)); }
        }
        string reason = DepthObstacles.Scan(grid, DepthColumns, DepthRows, image, calibration, camera, 90, out var scan);
        return reason == null ? scan.Hits.Count(cell => cell) : -1;
    }

    private static void DepthFarTrunks()
    {
        var sky = new StringBuilder();
        foreach (double height in new[] { 4.0, 10.0 })
        {
            foreach (double pitch in new[] { 0.0, -20.0 })
            {
                foreach (bool curved in new[] { false, true })
                {
                    foreach (double treeline in new[] { 0.0, 80.0 })
                    { sky.Append(SkyCase(height, pitch, curved, treeline)).Append(' '); }
                }
            }
        }
        Console.WriteLine("constructed-grid sky/treeline hit cells (h4 level, h4 pitched, h10 level, h10 pitched; " +
            "linear sky, linear treeline 80 m, curved sky, curved treeline): " + sky);
        const string expectedSky = "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 ";
        Check(sky.ToString() == expectedSky, "Sky or far treeline hits changed: " + sky);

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
        Console.WriteLine(table);
        // h4 level, h4 pitched, h10 level, h10 pitched; each 20, 30, 45 m.
        // At 4 m the 30 m trunk stands in the horizon band, farther than the far ground sample: the sky gate drops it.
        const string expected = "H--H--HH-HH-";
        Check(hits.ToString() == expected, "Far trunk hits changed: " + hits + ", expected " + expected + "\n" + table);
    }
}
