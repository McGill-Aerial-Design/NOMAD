// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using System.Drawing;
using System.Linq;
using NOMAD.MissionPlanner;

internal static partial class VideoLifetimeTests
{
    // A simulated camera delay check: the gimbal moves with a constant speed after a dead time, the picture arrives
    // after pictureDelay and the report after reportDelay. The true pose delay is the difference of these two.
    private static string ProbeCheck(out CameraDelay delay, double pictureDelay = .3, double reportDelay = .1,
        double reportPeriod = .05, double speed = 20, Func<double, double, float> scene = null,
        Func<int, double> jitter = null, double? acknowledgeAfter = null, bool acknowledged = false, bool demand = false,
        bool known = true)
    {
        delay = null;
        scene = scene ?? ((angle, area) => (float)(60 * Math.Sin(area / 9 + angle / 6)));
        var probe = new CameraDelayProbe(acknowledged);
        long Ticks(double seconds) => (long)((100 + seconds) * Stopwatch.Frequency);
        double now = 0, sent = -10, from = 0, to = 0, nextReport = 0, late = 0;
        var before = default(CameraDelayProbe.Scene);
        double Angle(double time)
        {
            double travel = Math.Max(0, time - sent - .1) * speed;
            return from + Math.Sign(to - from) * Math.Min(travel, Math.Abs(to - from));
        }
        void Frame()
        {
            now += 1 / 30.0;
            GimbalReport report = null;
            // The newest report that arrived.
            while (nextReport + reportDelay <= now)
            {
                report = acknowledged ? null : new GimbalReport(Ticks(nextReport + reportDelay),
                    demand ? nextReport > sent + .05 ? to : from : Angle(nextReport), demand && known);
                nextReport += reportPeriod;
            }
            double angle = Angle(now - pictureDelay - late);
            probe.Add(Ticks(now), Enumerable.Range(0, CameraDelayProbe.Columns * CameraDelayProbe.Rows)
                .Select(area => scene(angle, area)).ToArray(), report);
        }
        for (int step = 0; step < CameraDelayProbe.Steps; step++)
        {
            double limit = now + 20;
            do { Frame(); before = probe.Still(0); } while (before == null && now < limit);
            if (before == null) { return CameraDelayProbe.Moving; }
            from = to; to = 10 - to; sent = now; late = jitter?.Invoke(step) ?? 0;
            var after = default(CameraDelayProbe.Scene);
            long? changed = null;
            limit = now + 20;
            while (after == null && now < limit)
            {
                Frame();
                changed = changed ?? probe.FirstChange(before, Ticks(sent));
                after = changed.HasValue ? probe.Still(changed.Value, before) : null;
            }
            if (after == null) { return changed.HasValue ? CameraDelayProbe.Moving : CameraDelayProbe.NoChange; }
            string bad = probe.Step(before, after, Ticks(sent), acknowledgeAfter.HasValue ?
                Ticks(sent + acknowledgeAfter.Value) : (long?)null);
            if (bad != null) { return bad; }
        }
        return probe.Result(out delay);
    }

    private static void CameraDelayProbeResults()
    {
        foreach (var (picture, report, speed) in new[] { (.3, .1, 20.0), (.3, .1, 60.0), (.04, .2, 20.0), (1.2, .05, 10.0) })
        {
            string why = ProbeCheck(out var delay, picture, report, speed: speed);
            double truth = (picture - report) * 1000;
            Check(why == null && Math.Abs(delay.PoseMs - truth) <= 10 && !delay.LessExact, "The pose delay is " + truth +
                " ms, but the check gave " + (why ?? delay.PoseMs + " ms"));
            // The dead time of 0.1 s of the gimbal is only in the time from the command to the picture.
            Check(delay.CommandToPictureMs >= picture * 1000 + 100 && delay.CommandToPictureMs < picture * 1000 + 350,
                "The time from the command to the picture is wrong: " + delay.CommandToPictureMs);
        }
        // The servo gimbal of NOMAD: the acknowledgement arrives 0.25 s after the command, the picture from 0.4 s on.
        string servo = ProbeCheck(out var less, acknowledged: true, acknowledgeAfter: .25);
        Check(servo == null && less.LessExact && less.PoseMs >= 150 && less.PoseMs <= 250,
            "The check of a servo gimbal must start at the acknowledgement: " + (servo ?? less.PoseMs + " ms"));
        // A servo mount of the autopilot reports its demand, not its angle.
        string mount = ProbeCheck(out var told, demand: true);
        Check(mount == null && told.LessExact && told.PoseMs >= 200 && told.PoseMs <= 320,
            "The check of a servo mount must start at the first report of the demand: " + (mount ?? told.PoseMs + " ms"));
        // A mount that jumps to its target, and NOMAD does not know that its type does that.
        string jumps = ProbeCheck(out var jump, demand: true, known: false);
        Check(jumps == null && jump.LessExact && jump.PoseMs == told.PoseMs,
            "A report that jumps to the target counts as a measured angle: " + (jumps ?? jump.PoseMs + " ms, less exact: " +
            jump.LessExact));
    }

    // Each case that the check cannot measure gives a reason and no value.
    private static void CameraDelayProbeRefusals()
    {
        void Refused(string text, string why, CameraDelay delay) => Check(delay == null && why != null &&
            why.Contains(text), "The check must refuse with \"" + text + "\", but it gave " + (why ?? delay.PoseMs + " ms"));
        Refused("too far apart: 200 ms, 5.0 per second", ProbeCheck(out var rare, reportPeriod: .2), rare);
        Refused("too late", ProbeCheck(out var late, acknowledged: true, acknowledgeAfter: 2.1), late);
        Refused("too little contrast", ProbeCheck(out var dull,
            scene: (angle, area) => (float)(3.5 * Math.Sin(area / 9 + angle / 6))), dull);
        Refused("no scene change", ProbeCheck(out var fixedScene, scene: (angle, area) => (float)area), fixedScene);
        Refused("the steps do not agree", ProbeCheck(out var jumping, jitter: step => step % 4 < 2 ? 0 : .3), jumping);
        // The picture changes only at one end of the movement: early on the way up and late on the way down.
        Refused("not show clearly", ProbeCheck(out var end, speed: 10, scene: (angle, area) =>
            (float)(area % 2 * (angle < 1 ? 0 : 60))), end);
        Refused("the delay is", ProbeCheck(out var early, .05, .45), early);
    }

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
            Check(CameraDelayProbe.Difference(a, b) < .01, "The brightness of the whole picture must not count");
            using (var g = Graphics.FromImage(light)) { g.FillRectangle(Brushes.Black, 0, 0, 64, 24); }
            Check(Math.Abs(CameraDelayProbe.Difference(a, CameraDelayProbe.Sample(light)) - 110) < 1,
                "A change of half of the picture was not measured");
        }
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
