// SPDX-License-Identifier: Apache-2.0
using System;
using System.Drawing;
using NOMAD.MissionPlanner;

internal static partial class VideoLifetimeTests
{
    private static void CameraDelayProbeRules()
    {
        using (var dark = new Bitmap(64, 48))
        using (var light = new Bitmap(64, 48))
        {
            using (var g = Graphics.FromImage(dark)) { g.Clear(Color.FromArgb(20, 20, 20)); }
            using (var g = Graphics.FromImage(light)) { g.Clear(Color.FromArgb(220, 220, 220)); }
            var a = CameraDelayProbe.Sample(dark);
            var b = CameraDelayProbe.Sample(light);
            Check(a.Length == CameraDelayProbe.Columns * CameraDelayProbe.Rows, "Sample grid size changed");
            Check(CameraDelayProbe.Difference(a, a) == 0, "Identical frames differ");
            Check(Math.Abs(CameraDelayProbe.Difference(a, b) - 200) < 1, "Whole-scene change not measured");
        }
        Check(CameraDelayProbe.ChangeThreshold(new[] { 0f, .5f }) == 6.25f, "Quiet scene threshold wrong");
        Check(CameraDelayProbe.ChangeThreshold(new[] { 5f, 7f }) == 14, "Noisy scene threshold not 2× max");
        Check(CameraDelayProbe.Estimate(new[] { .30, .10, .20, .90 }, 50) == 200, "Median less latency wrong");
        Check(CameraDelayProbe.Estimate(new[] { .01 }, 200) == 0, "Negative delay not clamped");
        Check(CameraDelayProbe.Estimate(new[] { 5.0 }, 0) == 2000, "Large delay not clamped");
        Check(CameraDelayProbe.StepTarget(-45, -90, 30) == -35, "Step not toward range");
        Check(CameraDelayProbe.StepTarget(25, -90, 30) == 15, "Step at upper limit not reversed");
        Check(CameraDelayProbe.StepTarget(-85, -90, -80) == -90, "Narrow range step not clamped");
    }

    private static void GroundHeightFromTelemetry()
    {
        const double tilted = 40 * Math.PI / 180;
        var position = new MAVLink.mavlink_global_position_int_t
        { lat = 450000000, lon = 0, alt = 150000, relative_alt = 50000 };
        var down = new MAVLink.mavlink_distance_sensor_t { current_distance = 4500, min_distance = 20, max_distance = 5000 };
        var terrain = new MAVLink.mavlink_terrain_report_t { lat = 450000000, lon = 0, spacing = 100, terrain_height = 130 };
        string Ground(double roll, double? rangeAge, MAVLink.mavlink_distance_sensor_t? sensor, double? terrainAge,
            MAVLink.mavlink_terrain_report_t? report, out double height, out string source) =>
            VideoMotionHistory.GroundHeight(position, 100, roll, 0, rangeAge, sensor, terrainAge, report,
                out height, out source);
        Check(Ground(0, .1, down, .1, terrain, out double height, out string source) == null && height == 5 &&
            source == "downward rangefinder", "A downward rangefinder must give the ground: " + height + " " + source);
        // relative_alt may differ from altitude less HOME by up to 3 m. The projection uses altitude less HOME less
        // ground, so the rangefinder ground must use that datum: the height above the ground is then the range.
        var mismatched = position; mismatched.alt = 152000;
        Check(VideoMotionHistory.GroundHeight(mismatched, 100, 0, 0, .1, down, null, null, out height, out _) == null &&
            Math.Abs(152 - 100 - height - 45) < 1e-9, "A relative_alt mismatch went into the height above the ground: " +
            (152 - 100 - height) + " m for a 45 m range");
        Check(Ground(tilted, .1, down, .1, terrain, out _, out _)?.Contains("tilts") == true,
            "A tilted rangefinder must refuse, not fall back to terrain");
        Check(Ground(0, .6, down, .1, terrain, out _, out _)?.StartsWith("no downward rangefinder") == true,
            "A stale rangefinder must refuse");
        // Above the rangefinder range, terrain data or else the autopilot's altitude above HOME takes over, named so.
        var far = down; far.current_distance = 5000;
        Check(Ground(0, .1, far, .1, terrain, out height, out source) == null && height == 30 &&
            source.StartsWith("terrain data (above the 50 m"), "Above its range, terrain must replace the rangefinder: " +
            source);
        Check(Ground(0, .1, far, null, null, out height, out source) == null && height == 0 &&
            source.StartsWith("HOME level (above the 50 m"), "Above its range without terrain, HOME level must be used: " +
            source);
        var low = down; low.current_distance = 20;
        Check(Ground(0, .1, low, .1, terrain, out _, out _)?.Contains("minimum") == true,
            "A rangefinder at its minimum must refuse");
        Check(Ground(0, null, null, .1, terrain, out height, out source) == null && height == 30 &&
            source == "terrain data", "Terrain must give the ground without a rangefinder");
        var elsewhere = terrain; elsewhere.lat += 10000;
        Check(Ground(0, null, null, .1, elsewhere, out _, out _) != null, "Terrain for another position was used");
        Check(Ground(0, null, null, 4, terrain, out _, out _) != null, "A stale terrain report was used");
        var absurd = terrain; absurd.terrain_height = 20000;
        Check(Ground(0, null, null, .1, absurd, out _, out _)?.Contains("invalid") == true, "Absurd terrain used");
        Check(Ground(0, null, null, null, null, out height, out source) == null && height == 0 &&
            source.StartsWith("HOME level"), "Without rangefinder or terrain the ground must be HOME level, so named");
    }
}
