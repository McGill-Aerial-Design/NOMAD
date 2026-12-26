// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using System.Drawing;
using System.Linq;
using NOMAD.MissionPlanner;

internal static partial class VideoLifetimeTests
{
    private const int DepthColumns = 32, DepthRows = 24;

    // Synthetic disparity = 2 / depth + 0.1 for the flat ground the pose predicts; rays above the horizon are far. The
    // worker keeps the near part of each cell (MonocularDepth.Pool, 90th percentile): 0.4 cells below its centre here.
    private static float[] GroundDisparity(VideoInputProfile calibration, Size image, GroundCameraEstimate camera)
    {
        double height = camera.AltitudeMslMeters - camera.HomeAltitudeMslMeters - camera.GroundHeightAboveHomeMeters;
        double focal = image.Width / (2 * Math.Tan(calibration.HorizontalFovDeg * Math.PI / 360));
        var grid = new float[DepthColumns * DepthRows];
        for (int index = 0; index < grid.Length; index++)
        {
            double x = (index % DepthColumns + .5) * image.Width / DepthColumns;
            double y = (index / DepthColumns + .5) * image.Height / DepthRows;
            GroundProjection.Rotate(camera, 1, (x - image.Width / 2.0) / focal, (y - image.Height / 2.0) / focal,
                out double north, out double east, out double down);
            double length = Math.Sqrt(north * north + east * east + down * down);
            GroundProjection.Rotate(camera, 1, (x - image.Width / 2.0) / focal,
                (y + .4 * image.Height / DepthRows - image.Height / 2.0) / focal, out _, out _, out double near);
            grid[index] = down / length > Math.Sin(5 * Math.PI / 180) ? (float)(2 * near / height + .1) : .1f;
        }
        return grid;
    }

    private static void DepthObstacleGeometry()
    {
        var calibration = new VideoInputProfile { TrackingCalibrated = true, HorizontalFovDeg = 90 };
        var image = new Size(640, 480);
        // 50 m above flat HOME-level ground, camera 30 degrees down, looking east; the aircraft also faces east.
        var camera = new GroundCameraEstimate(new object(), 45, 0, 150, 100, -30, 0, 90, 1, "test");
        var ground = GroundDisparity(calibration, image, camera);
        Check(DepthObstacles.TryScan(ground, DepthColumns, DepthRows, image, calibration, camera, 90, out var clear) &&
            clear.DistancesCm.All(value => value == DepthObstacleScan.NoObstacle) && double.IsInfinity(clear.NearestMeters),
            "Flat ground alone produced an obstacle or no scale fit");
        Check(clear.GroundCells >= 24, "Ground fit used too few cells: " + clear.GroundCells);

        // A 20 m forward-depth pole near the horizon, just right of the image centre (rows 2-3, column 16).
        var pole = (float[])ground.Clone();
        foreach (int row in new[] { 2, 3 }) { pole[row * DepthColumns + 16] = (float)(2.0 / 20 + .1); }
        Check(DepthObstacles.TryScan(pole, DepthColumns, DepthRows, image, calibration, camera, 90, out var scan),
            "Scene with one pole failed to scan");
        Check(scan.NearestMeters > 15 && scan.NearestMeters < 25, "Pole range was " + scan.NearestMeters);
        Check(scan.NearestBodyBearingDegrees < 5 || scan.NearestBodyBearingDegrees > 355,
            "Pole should be ahead of the nose, was " + scan.NearestBodyBearingDegrees);
        Check(scan.DistancesCm[0] < 2500 && scan.DistancesCm.Skip(1).Take(70).All(v => v == DepthObstacleScan.NoObstacle),
            "Pole leaked into sectors other than the nose");
        // The aircraft nose 90 degrees left of the camera puts the same pole on the right (sector 90 degrees).
        Check(DepthObstacles.TryScan(pole, DepthColumns, DepthRows, image, calibration, camera, 0, out var side) &&
            side.DistancesCm[18] < 2500, "Camera-to-body rotation did not move the pole to the right sector");

        // Relative depth has unknown scale and shift: an affine change must give the same metric answer.
        var affine = pole.Select(value => value * 3 + .5f).ToArray();
        Check(DepthObstacles.TryScan(affine, DepthColumns, DepthRows, image, calibration, camera, 90, out var scaled) &&
            Math.Abs(scaled.NearestMeters - scan.NearestMeters) < .01, "Scale/shift fit changed the pole range");

        // Nearer than the 1 m reporting minimum is reported at the minimum, never as clear.
        var touching = (float[])ground.Clone();
        foreach (int row in new[] { 2, 3 }) { touching[row * DepthColumns + 16] = (float)(2.0 / .5 + .1); }
        Check(DepthObstacles.TryScan(touching, DepthColumns, DepthRows, image, calibration, camera, 90, out var near) &&
            near.DistancesCm[0] == 100, "A 0.5 m obstacle must read 1 m, was " + near?.DistancesCm[0]);

        // Below the vertical band (a 20 m-forward point near the image bottom is far below the aircraft): ignored.
        var low = (float[])ground.Clone();
        low[22 * DepthColumns + 16] = (float)(2.0 / 20 + .1);
        Check(DepthObstacles.TryScan(low, DepthColumns, DepthRows, image, calibration, camera, 90, out var lowScan) &&
            lowScan.DistancesCm.All(value => value == DepthObstacleScan.NoObstacle),
            "An object far below the aircraft was reported as a collision obstacle");

        // Flying low (10 m), ground that the model reads 40% nearer than the plane is still well below the aircraft.
        var low10 = new GroundCameraEstimate(new object(), 45, 0, 110, 100, -30, 0, 90, 1, "test");
        var misfit = GroundDisparity(calibration, image, low10);
        foreach (int row in new[] { 20, 21, 22 })
        { int cell = row * DepthColumns + 16; misfit[cell] = (misfit[cell] - .1f) / .6f + .1f; }
        Check(DepthObstacles.TryScan(misfit, DepthColumns, DepthRows, image, calibration, low10, 90, out var misfitScan)
            &&
            misfitScan.DistancesCm.All(value => value == DepthObstacleScan.NoObstacle),
            "Mis-scaled ground near the aircraft was reported as an obstacle: " + misfitScan?.NearestMeters);

        var upward = new GroundCameraEstimate(new object(), 45, 0, 150, 100, 30, 0, 90, 1, "test");
        Check(!DepthObstacles.TryScan(GroundDisparity(calibration, image, upward), DepthColumns, DepthRows, image,
            calibration, upward, 90, out _), "No visible ground must refuse the metric scale");
        var landed = new GroundCameraEstimate(new object(), 45, 0, 101, 100, -30, 0, 90, 1, "test");
        Check(!DepthObstacles.TryScan(ground, DepthColumns, DepthRows, image, calibration, landed, 90, out _),
            "Height below 2 m must refuse the scan");
        string reason = DepthObstacles.Scan(ground, DepthColumns, DepthRows, image, calibration, landed, 90, out _);
        Check(reason != null && reason.Contains("height above ground is 1.0 m"), "Landed refusal named: " + reason);
        reason = DepthObstacles.Scan(GroundDisparity(calibration, image, upward), DepthColumns, DepthRows, image,
            calibration, upward, 90, out _);
        Check(reason != null && reason.Contains("level ground"), "No-ground refusal named: " + reason);
        Check(DepthObstacles.Scan(ground, DepthColumns, DepthRows, image, calibration, camera, 90, out _) == null,
            "A valid scan must report no refusal");
        Check(!DepthObstacles.TryScan(ground.Take(10).ToArray(), DepthColumns, DepthRows, image, calibration, camera, 90,
            out _), "Wrong grid size must be refused");
        Check(!DepthObstacles.TryScan(ground, DepthColumns, DepthRows, image, calibration, camera, double.NaN, out _),
            "Non-finite aircraft heading must be refused");
        Check(clear.Ground.Count(cell => cell) >= clear.GroundCells && !clear.Hits.Any(cell => cell),
            "Flat ground must read as ground cells and give no hit");

        // Sky: the model puts the sky farther than any ground, but its depth is not linear in the true disparity.
        // Here it reads disparity as (1 / depth)^1.5: the linear ground fit then has a low shift, and the sky's small
        // disparity becomes a depth within 40 m. Without the far-ground gate the horizon band is an obstacle.
        var sky = GroundDisparity(calibration, image, low10);
        var random = new Random(7);
        int open = 0;
        for (int index = 0; index < sky.Length; index++)
        {
            if (sky[index] == .1f) { sky[index] = (float)(.1 + random.NextDouble() * .002); open++; }
            else { sky[index] = (float)(.1 + 2 * Math.Pow((sky[index] - .1) / 2, 1.5)); }
        }
        Check(open >= 8, "The sky test needs cells above the horizon");
        Check(DepthObstacles.TryScan(sky, DepthColumns, DepthRows, image, calibration, low10, 90,
            out var skyScan) && !skyScan.Hits.Any(cell => cell) && double.IsNaN(skyScan.North[0]) &&
            skyScan.DistancesCm.All(value => value == DepthObstacleScan.NoObstacle),
            "Sky above the horizon was reported as an obstacle: " + skyScan?.NearestMeters);
        // A wall 25 m ahead fills the whole sky band, so no sky shows: it is still an obstacle.
        var wall = GroundDisparity(calibration, image, low10);
        for (int index = 0; index < wall.Length; index++) { if (wall[index] == .1f) { wall[index] = (float)(2.0 / 25 + .1); } }
        Check(DepthObstacles.TryScan(wall, DepthColumns, DepthRows, image, calibration, low10, 90, out var wallScan) &&
            wallScan.Hits.Count(cell => cell) >= 8 && wallScan.DistancesCm[0] < 3000,
            "A wall that fills the sky band must be an obstacle, nearest " + wallScan?.NearestMeters);
        // One near cell alone is depth noise; the two-cell pole above is still found.
        var speck = (float[])ground.Clone();
        speck[3 * DepthColumns + 16] = (float)(2.0 / 20 + .1);
        Check(DepthObstacles.TryScan(speck, DepthColumns, DepthRows, image, calibration, camera, 90, out var speckScan) &&
            !speckScan.Hits.Any(cell => cell), "A single near depth cell must not be a hit");
    }

    // Gazebo iris: the gimbal camera hangs 0.17 m below and 0.03 m ahead of the body centre; the front propellers
    // (0.1 m radius) sit at 0.13 m forward, 0.22 m to each side, 0.02 m up. The camera is horizon-locked, level and
    // looks ahead; nose-down forward flight tilts the propellers into the top corners of the image.
    private static void AirframeMaskGeometry()
    {
        var image = new Size(640, 360);
        var calibration = new VideoInputProfile { TrackingCalibrated = true, HorizontalFovDeg = 90 };
        // Body direction of the image centre, for a level camera at this heading.
        Action<double, BodyAttitude, double, double, string> centreAt = (heading, body, azimuth, elevation, message) =>
        {
            var camera = new GroundCameraEstimate(new object(), 45, 0, 112, 100, 0, 0, heading, 1, "test");
            new AirframeView(image, calibration, camera, body).Direction(.5, .5, out double seenAzimuth, out double seenElevation);
            Check(Math.Abs(seenElevation - elevation) < 1e-9 &&
                (double.IsNaN(azimuth) || Math.Abs(seenAzimuth - azimuth) < 1e-9), message);
        };
        centreAt(0, new BodyAttitude(0, 0, 0), 0, 0, "A level ray along the nose must be (0, 0)");
        centreAt(90, new BodyAttitude(0, 0, 90), 0, 0, "East with the nose east must be straight ahead");
        centreAt(0, new BodyAttitude(0, -20, 0), 0, 20, "Nose 20 degrees down must lift the level ray to +20 in the body");
        centreAt(90, new BodyAttitude(30, 0, 0), double.NaN, 30, "Right wing down 30 degrees must put the level right ray 30 above");

        // Painted as the operator would: strokes across each front propeller disk, in body directions.
        var mask = new AirframeMask();
        foreach (double side in new[] { -1.0, 1.0 })
        {
            for (int along = -5; along <= 5; along++)
            {
                for (int across = -5; across <= 5; across++)
                {
                    double forward = .10 + along * .02, right = side * .22 + across * .02, up = .19;
                    mask.Paint(Math.Atan2(right, forward) * 180 / Math.PI,
                        Math.Atan2(up, Math.Sqrt(forward * forward + right * right)) * 180 / Math.PI, true, 0);
                }
            }
        }
        Check(AirframeMask.Decode(mask.Encode()).Encode() == mask.Encode() && new AirframeMask().Encode() == "" &&
            AirframeMask.Decode("").IsEmpty, "The mask must survive the profile text round trip");
        bool damaged = false;
        try { AirframeMask.Decode("v3:AAAA"); } catch (FormatException) { damaged = true; }
        Check(damaged, "A damaged mask text must be refused");

        // Camera 12 m above flat HOME-level ground, held 10° down (horizon lock), looking north.
        var camera = new GroundCameraEstimate(new object(), 45, 0, 112, 100, -10, 0, 0, 1, "test");
        var level = mask.Cells(DepthColumns, DepthRows, new AirframeView(image, calibration, camera, new BodyAttitude(0, 0, 0)));
        var diving = mask.Cells(DepthColumns, DepthRows, new AirframeView(image, calibration, camera, new BodyAttitude(0, -25, 0)));
        int centre = DepthRows / 2 * DepthColumns + DepthColumns / 2;
        Check(!level[centre] && !diving[centre], "The gap between the propellers (image centre) must stay visible");
        Check(diving.Count(cell => cell) > level.Count(cell => cell),
            "Nose-down flight must bring more of the propellers into view");
        Check(Enumerable.Range(0, diving.Length).Where(index => diving[index]).All(index =>
            index / DepthColumns < DepthRows / 2 && Math.Abs(index % DepthColumns - DepthColumns / 2 + .5) > DepthColumns / 8),
            "Masked cells must be in the upper corners, clear of the centre band");
        Check(diving[1 * DepthColumns + 1] && diving[1 * DepthColumns + DepthColumns - 2],
            "Nose-down flight must mask both top corners");

        // The propellers read as near objects in the top corners: an obstacle without the mask, unknown with it.
        var ground = GroundDisparity(calibration, image, camera);
        var props = (float[])ground.Clone();
        for (int index = 0; index < props.Length; index++) { if (diving[index]) { props[index] = 2f / .5f + .1f; } }
        Check(DepthObstacles.Scan(props, DepthColumns, DepthRows, image, calibration, camera, 0, out var seen) == null &&
            seen.DistancesCm.Any(value => value != DepthObstacleScan.NoObstacle),
            "Without the mask the propellers must read as obstacles");
        Check(DepthObstacles.Scan(props, DepthColumns, DepthRows, image, calibration, camera, 0, out var masked,
            diving) == null && masked.DistancesCm.All(value => value == DepthObstacleScan.NoObstacle) &&
            masked.AirframeCells == diving.Count(cell => cell) &&
            Enumerable.Range(0, diving.Length).Where(index => diving[index]).All(index => double.IsNaN(masked.North[index])),
            "With the mask the propeller cells must be unknown: no sector, no 3D point");
        // A real obstacle in the gap between the propellers is still reported.
        var pole = (float[])props.Clone();
        foreach (int row in new[] { DepthRows / 2 - 2, DepthRows / 2 - 1 })
        { pole[row * DepthColumns + DepthColumns / 2] = 2f / 15 + .1f; }
        Check(DepthObstacles.Scan(pole, DepthColumns, DepthRows, image, calibration, camera, 0, out var gap,
            diving) == null && gap.DistancesCm[0] < 2000, "An obstacle between the propellers must still be reported");
        Check(DepthObstacles.Scan(ground, DepthColumns, DepthRows, image, calibration, camera, 0, out _,
            new bool[3]) != null, "A mask grid of the wrong size must be refused");

        // Painted on the video with the gimbal tilted 25° up and the body level; read back with the camera level and
        // the nose 25° down. The camera then has the same angle to the body, so the same cells must be masked.
        var flipped = new VideoInputProfile { TrackingCalibrated = true, HorizontalFovDeg = 90, YawSign = -1, PitchSign = -1 };
        var tiltedUp = new GroundCameraEstimate(new object(), 45, 0, 112, 100, 25, 0, 0, 1, "test");
        var painted = new AirframeMask();
        for (int x = 20; x < 200; x += 8)
        {
            for (int y = 20; y < 120; y += 8)
            {
                var view = new AirframeView(image, flipped, tiltedUp, new BodyAttitude(0, 0, 0));
                view.Direction((double)x / image.Width, (double)y / image.Height, out double az, out double el);
                painted.Paint(az, el, true, view.Pointing);
            }
        }
        var atPaint = painted.Cells(DepthColumns, DepthRows, new AirframeView(image, flipped, tiltedUp, new BodyAttitude(0, 0, 0)));
        var levelCamera = new GroundCameraEstimate(new object(), 45, 0, 112, 100, 0, 0, 0, 1, "test");
        var nosedown = painted.Cells(DepthColumns, DepthRows, new AirframeView(image, flipped, levelCamera, new BodyAttitude(0, -25, 0)));
        Check(atPaint[2 * DepthColumns + 3] && !atPaint[DepthRows / 2 * DepthColumns + DepthColumns / 2] &&
            atPaint.SequenceEqual(nosedown), "A mask painted at one gimbal angle must hold at the same body angle");

        // Gimbal yawed to the tail (body azimuth ±180, the bin seam): painted at aircraft heading 30, read at heading
        // -100. The mask is fixed to the body, so the same cells must be masked at both headings.
        var tail = new AirframeMask();
        var backAt30 = new GroundCameraEstimate(new object(), 45, 0, 112, 100, -10, 0, 210, 1, "test");
        for (int x = 0; x < image.Width; x += 8)
        {
            new AirframeView(image, calibration, backAt30, new BodyAttitude(0, 0, 30))
                .Direction((double)x / image.Width, 40.0 / image.Height, out double az, out double el);
            tail.Paint(az, el, true, 180);
        }
        var backAtMinus100 = new GroundCameraEstimate(new object(), 45, 0, 112, 100, -10, 0, 80, 1, "test");
        var seen30 = tail.Cells(DepthColumns, DepthRows, new AirframeView(image, calibration, backAt30, new BodyAttitude(0, 0, 30)));
        var seenMinus100 = tail.Cells(DepthColumns, DepthRows, new AirframeView(image, calibration, backAtMinus100, new BodyAttitude(0, 0, -100)));
        Check(Enumerable.Range(0, DepthColumns).All(column => seen30[2 * DepthColumns + column]) &&
            seen30.SequenceEqual(seenMinus100), "A mask behind the aircraft must hold across the ±180° seam");
    }

    // Each gimbal pointing sector keeps its own mask (the lens is off the yaw axis); the in-flight learner finds the
    // airframe and refuses real obstacles.
    private static void AirframeSectors()
    {
        var calibration = new VideoInputProfile { TrackingCalibrated = true, HorizontalFovDeg = 90 };
        var image = new Size(640, 360);
        var forward = new GroundCameraEstimate(new object(), 45, 0, 112, 100, 20, 0, 0, 1, "test");
        var right = new GroundCameraEstimate(new object(), 45, 0, 112, 100, 20, 0, 90, 1, "test");
        var level = new BodyAttitude(0, 0, 0);
        var mask = new AirframeMask();
        mask.Paint(30, 35, true, 0);
        Check(new[] { 15, 0, 1 }.All(sector => mask.SectorCount(sector) > 0) && mask.SectorCount(2) == 0 &&
            mask.SectorCount(14) == 0, "A stroke must go into its sector and the neighbours, across the nose");
        Check(mask.Cells(DepthColumns, DepthRows, new AirframeView(image, calibration, forward, level)).Any(cell => cell) &&
            !mask.Cells(DepthColumns, DepthRows, new AirframeView(image, calibration, right, level)).Any(cell => cell),
            "A mask painted looking forward must not apply when the gimbal looks right");
        // The brush has no holes, also over the nadir and the zenith, where its cells go around the whole circle.
        // One cell is 2 x 2 degrees, so 2 of the 5 degrees are always inside.
        foreach (double click in new[] { -90, -89, -87, -84.5, -60, 0, 45, 86, 89.5 })
        {
            var brush = new AirframeMask();
            brush.Paint(30, click, true, 0);
            int missed = 0;
            for (double away = 0; away <= 2; away += .25)
            {
                for (double turn = 0; turn < 360; turn += 5)
                {
                    // The direction away degrees from the click: up the elevation axis, then across it.
                    double up = away * Math.Cos(turn * Math.PI / 180) * Math.PI / 180;
                    double across = away * Math.Sin(turn * Math.PI / 180) * Math.PI / 180;
                    double tilt = click * Math.PI / 180, flat = Math.Cos(tilt) - up * Math.Sin(tilt);
                    double bearing = 30 + Math.Atan2(across, flat) * 180 / Math.PI;
                    double high = Math.Atan2(Math.Sin(tilt) + up * Math.Cos(tilt),
                        Math.Sqrt(flat * flat + across * across)) * 180 / Math.PI;
                    if (!brush.Hides(bearing, high, 0)) { missed++; }
                }
            }
            Check(missed == 0, "The brush at " + click + " degrees missed " + missed + " directions within 2 degrees");
        }
        var edge = new AirframeMask();
        int bin = AirframeMask.Index(30, 35);
        edge.Mark(bin, 10);
        Check(edge.SectorCount(0) == 1 && edge.SectorCount(1) == 1 && edge.SectorCount(2) == 0 && edge.Hides(30, 35, 0),
            "A learned direction near a sector edge must reach the neighbour sector too");
        var inside = new AirframeMask();
        inside.Mark(bin, 3);
        Check(inside.SectorCount(0) == 1 && inside.Count == 1, "Well inside a sector it must stay out of its neighbours");
        var seen = new AirframeMask();
        seen.Mark(bin, 3); seen.Mark(bin, 45);
        inside.FillUnseen(seen);
        Check(inside.SectorCount(1) == 1 && inside.SectorCount(15) == 1 && inside.SectorCount(2) == 0 && inside.Count == 3,
            "Only a sector that did not see the direction must take it from its neighbour");

        Check(AirframeMask.Sector(-170) == 8 && AirframeMask.Sector(-30) == 15 && AirframeMask.Sector(112) == 5,
            "Pointing sectors must wrap");
        // Straight up, with hover wobble: the sector must still follow the gimbal yaw (here the nose).
        foreach (double cameraPitch in new[] { 88.0, 90 })
        {
            foreach (double wobble in new[] { -2.0, 2 })
            {
                var zenith = new GroundCameraEstimate(new object(), 45, 0, 112, 100, cameraPitch, 0, 30, 1, "test");
                double pointing = new AirframeView(image, calibration, zenith, new BodyAttitude(wobble, wobble, 30)).Pointing;
                Check(Math.Abs(pointing) < 5, "Straight up, the pointing must stay at the gimbal yaw: " + pointing +
                    " at pitch " + cameraPitch + ", wobble " + wobble);
            }
        }
        Check(AirframeMask.Decode(edge.Encode()).Encode() == edge.Encode() && edge.Encode().Length < 2000,
            "The sector mask text must round-trip and stay small");

        // Heading passes: the first heading starts pass 0; 60° or more away is pass 1; between does not vote.
        var passes = new AirframeLearner();
        Check(passes.Pass(10) == 0 && passes.Pass(350) == 0 && passes.Pass(25) == 0 && passes.Pass(50) == -1 &&
            passes.Pass(100) == 1 && passes.Pass(190) == 1 && passes.Pass(-60) == 1 && passes.Pass(-40) == -1,
            "Heading passes must follow the turn from the first heading, across north");

        // Round trip with a tilted aircraft and reversed image axes: image point, body direction, same image point.
        var reversed = new VideoInputProfile { HorizontalFovDeg = 60, YawSign = -1, PitchSign = -1 };
        var tilted = new AirframeView(image, reversed,
            new GroundCameraEstimate(new object(), 45, 0, 112, 100, -35, 5, 70, 1, "test"), new BodyAttitude(8, -12, 20));
        tilted.Direction(.2, .7, out double azimuth, out double elevation);
        Check(tilted.TryPoint(Vector(azimuth, elevation), out double x, out double y) && Math.Abs(x - .2) < 1e-9 &&
            Math.Abs(y - .7) < 1e-9 && !tilted.TryPoint(Vector(azimuth + 180, -elevation), out _, out _),
            "A body direction must find its image point, and nothing behind the camera");

        AirframeVotes();
        AirframeSweepCoverage();
        AirframeParallax();
    }

    private static double[] Vector(double azimuth, double elevation)
    {
        double a = azimuth * Math.PI / 180, e = elevation * Math.PI / 180;
        return new[] { Math.Cos(e) * Math.Cos(a), Math.Cos(e) * Math.Sin(a), -Math.Sin(e) };
    }

    private static AirframeView ViewAt(Size image, VideoInputProfile lens, double pitch, double yaw) => new AirframeView(
        image, lens, new GroundCameraEstimate(new object(), 45, 0, 112, 100, pitch, 0, yaw, 1, "test"),
        new BodyAttitude(0, 0, 0));

    // One column of the model grid is a leg at both headings; another is a near trunk, at the first heading only.
    private static void AirframeVotes()
    {
        const int Columns = 64, Rows = 48;
        var image = new Size(640, 480);
        foreach (int fov in new[] { 40, 90, 120 })
        {
            var view = ViewAt(image, new VideoInputProfile { HorizontalFovDeg = fov }, 0, 0);
            Func<bool, bool, float[]> shares = (leg, trunk) => Enumerable.Range(0, Columns * Rows).Select(index =>
                (leg && index % Columns / 4 == 4) || (trunk && index % Columns / 4 == 12) ? 1f : 0f).ToArray();
            var learner = new AirframeLearner();
            // The model misses the leg in one frame of six, which must not lose it.
            for (int frame = 0; frame < AirframeLearner.HoldFrames; frame++)
            {
                learner.Vote(view, shares(frame != 2, true), Columns, Rows, 0);
            }
            Check(learner.Holds == 1 && learner.Proposal().IsEmpty && learner.Found(0) > 0,
                "One heading alone must not decide a direction");
            for (int frame = 0; frame < AirframeLearner.HoldFrames; frame++)
            { learner.Vote(view, shares(frame != 2, false), Columns, Rows, 1); }
            var cells = learner.Proposal().DepthCells(DepthColumns, DepthRows, view);
            Check(Enumerable.Range(0, DepthRows).All(row => cells[row * DepthColumns + 8] &&
                !cells[row * DepthColumns + 24] && !cells[row * DepthColumns]),
                "Only the leg must be learned, with no gap, for a lens of " + fov + " degrees");

            var flicker = new AirframeLearner();
            for (int pass = 0; pass < 2; pass++)
            {
                for (int frame = 0; frame < AirframeLearner.HoldFrames; frame++)
                { flicker.Vote(view, shares(frame % 2 == 0, false), Columns, Rows, pass); }
            }
            Check(flicker.Holds == 2 && flicker.Proposal().IsEmpty, "Half of the frames must not decide a direction");
        }
        var partial = new AirframeLearner();
        var wide = ViewAt(image, new VideoInputProfile { HorizontalFovDeg = 90 }, 0, 0);
        var all = Enumerable.Repeat(1f, Columns * Rows).ToArray();
        for (int frame = 0; frame < AirframeLearner.HoldFrames - 1; frame++) { partial.Vote(wide, all, Columns, Rows, 0); }
        partial.BeginHold();
        partial.Vote(wide, all, Columns, Rows, 0);
        Check(partial.Holds == 0 && partial.Found(0) == 0, "A hold with too few frames must decide nothing");
        bool refused = false;
        try { partial.Vote(wide, all, Columns, Rows, -1); }
        catch (ArgumentOutOfRangeException) { refused = true; }
        Check(refused, "A view between the headings must not vote");
    }

    // The sweep must fit the lens: when the model marks everything, each reachable view must be hidden.
    private static void AirframeSweepCoverage()
    {
        var all = Enumerable.Repeat(1f, 64 * 48).ToArray();
        foreach (var (fov, image) in new[] { (40, new Size(640, 360)), (60, new Size(640, 480)), (90, new Size(640, 480)),
            (90, new Size(640, 360)), (120, new Size(640, 360)) })
        {
            var lens = new VideoInputProfile { HorizontalFovDeg = fov, PitchMinDeg = -85, PitchMaxDeg = 45,
                YawMinDeg = -160, YawMaxDeg = 160 };
            var targets = AirframeLearner.SweepTargets(lens, image);
            var learner = new AirframeLearner();
            foreach (int pass in new[] { 0, 1 })
            {
                foreach (var target in targets)
                {
                    var view = ViewAt(image, lens, target.Pitch, target.Yaw);
                    for (int frame = 0; frame < AirframeLearner.HoldFrames; frame++) { learner.Vote(view, all, 64, 48, pass); }
                }
            }
            var mask = learner.Proposal();
            int worst = 0;
            for (int pitch = -85; pitch <= 45; pitch += 13)
            {
                for (int yaw = -160; yaw <= 160; yaw += 11)
                {
                    var cells = mask.Cells(DepthColumns, DepthRows, ViewAt(image, lens, pitch, yaw));
                    worst = Math.Max(worst, cells.Count(cell => !cell));
                }
            }
            // Only image edges and corners between two holds may be missed: 2% of the cells of a view.
            Check(worst * 50 <= DepthColumns * DepthRows, "The sweep must cover each view of a " + fov +
                " degree lens; the worst view misses " + worst + " cells");
        }
        var still = new VideoInputProfile { HorizontalFovDeg = 90, PitchMinDeg = -20, PitchMaxDeg = 10 };
        still.YawMinDeg = 0; still.YawMaxDeg = 0;
        Check(AirframeLearner.SweepTargets(still, new Size(640, 480)).All(target => target.Yaw == 0),
            "A fixed-yaw gimbal must only tilt");

        // Operator defaults (pitch and yaw limits +-90, HFOV 90) and the Gazebo fixture (pitch -85..45, yaw +-160,
        // HFOV 115): the sweep starts at the tilt nearest level, goes out in steps of 15 deg or less, and never goes
        // past 85 deg.
        foreach (var (lens, tilts, yaws) in new[]
        {
            (new VideoInputProfile(), new[] { 0f, -14.17f, -28.33f, -42.5f, -56.67f, -70.83f, -85f, 14.17f, 28.33f,
                42.5f, 56.67f, 70.83f, 85f }, 9),
            (new VideoInputProfile { HorizontalFovDeg = 115, PitchMinDeg = -85, PitchMaxDeg = 45, YawMinDeg = -160,
                YawMaxDeg = 160 }, new[] { 1.67f, 16.11f, 30.56f, 45f, -12.78f, -27.22f, -41.67f, -56.11f, -70.56f,
                -85f }, 15),
        })
        {
            var targets = AirframeLearner.SweepTargets(lens, new Size(1920, 1080));
            var rows = targets.Select(target => target.Pitch).Distinct().ToArray();
            Check(targets.Count == tilts.Length * yaws && rows.Length == tilts.Length &&
                rows.Zip(tilts, (row, tilt) => Math.Abs(row - tilt) < .01).All(same => same) &&
                targets[0].Yaw == lens.YawMinDeg && targets[yaws].Yaw == lens.YawMaxDeg,
                "Sweep order for HFOV " + lens.HorizontalFovDeg + ": " + targets.Count + " views, tilts " +
                string.Join(", ", rows.Select(row => row.ToString("0.00"))));
        }
    }

    // The lens is off the gimbal pitch axis, as in Gazebo (2 cm behind it), so a near part of the airframe shows at
    // another body direction at each tilt. Between two sweep holds it must stay hidden: in forward flight the nose goes
    // down and the horizon-locked camera tilts up in the body, between the holds. The part is a 5 cm sphere 8 cm above
    // and 3 cm ahead of the pitch axis (the fuselage underside); the model marks the 64 x 48 cells that see it.
    private static void AirframeParallax()
    {
        const int Columns = 64, Rows = 48;
        var image = new Size(640, 480);
        var lens = new VideoInputProfile { HorizontalFovDeg = 90, PitchMinDeg = -85, PitchMaxDeg = 45 };
        lens.YawMinDeg = 0; lens.YawMaxDeg = 0;
        double halfWidth = Math.Tan(Math.PI / 4), halfHeight = halfWidth * image.Height / image.Width;
        // Forward, right, down: true when the ray from the lens at this tilt through the image point hits the part.
        Func<double, double, double, bool> seesPart = (pitch, x, y) =>
        {
            double p = pitch * Math.PI / 180, right = (2 * x - 1) * halfWidth, down = (2 * y - 1) * halfHeight;
            var forward = new[] { Math.Cos(p), 0, -Math.Sin(p) };
            var ray = new[] { forward[0] + down * Math.Sin(p), right, forward[2] + down * Math.Cos(p) };
            double length = Math.Sqrt(ray[0] * ray[0] + ray[1] * ray[1] + ray[2] * ray[2]);
            // From the part's centre to the lens, which is 2 cm behind the pitch axis.
            var offset = new[] { -.02 * forward[0] - .03, 0, -.02 * forward[2] + .08 };
            double along = (offset[0] * ray[0] + offset[1] * ray[1] + offset[2] * ray[2]) / length;
            double square = offset[0] * offset[0] + offset[1] * offset[1] + offset[2] * offset[2] - .05 * .05;
            return along * along - square >= 0 && -along + Math.Sqrt(Math.Max(0, along * along - square)) > 0;
        };
        var learner = new AirframeLearner();
        foreach (int pass in new[] { 0, 1 })
        {
            foreach (var target in AirframeLearner.SweepTargets(lens, image))
            {
                var shares = Enumerable.Range(0, Columns * Rows).Select(index => seesPart(target.Pitch,
                    (index % Columns + .5) / Columns, (index / Columns + .5) / Rows) ? 1f : 0f).ToArray();
                var view = ViewAt(image, lens, target.Pitch, 0);
                for (int frame = 0; frame < AirframeLearner.HoldFrames; frame++)
                { learner.Vote(view, shares, Columns, Rows, pass); }
            }
        }
        var mask = learner.Proposal();
        int worst = 0, worstPitch = 0;
        for (int pitch = 3; pitch <= 45; pitch += 3)
        {
            var hidden = mask.DepthCells(DepthColumns, DepthRows, ViewAt(image, lens, pitch, 0));
            int missed = 0;
            for (int cell = 0; cell < hidden.Length; cell++)
            {
                // A depth cell shows the part when one of its ninths does (DepthCells).
                bool part = Enumerable.Range(0, 9).Any(ninth => seesPart(pitch,
                    (cell % DepthColumns + (ninth % 3 + .5) / 3) / DepthColumns,
                    (cell / DepthColumns + (ninth / 3 + .5) / 3) / DepthRows));
                if (part && !hidden[cell]) { missed++; }
            }
            if (missed > worst) { worst = missed; worstPitch = pitch; }
        }
        Check(worst <= 6, "A near airframe part must stay hidden between the sweep tilts; at tilt " + worstPitch +
            " the mask leaves " + worst + " depth cells of it visible");
    }

    // Fly follow with a fresh obstacle scan time but an obstacle memory with no frame for this HOME and link (no scan
    // yet, Clear or a new HOME): the planner and the stop rule cannot run, so the aircraft must hold.
    private static void FollowHoldsWithoutMapFrame()
    {
        using (var peer = new TrackingPeer())
        {
            foreach (var (name, value) in new[] { ("PRX1_TYPE", 2.0), ("AVOID_ENABLE", 2.0), ("GUID_TIMEOUT", .5) })
            { peer.Connection.MAV.param[name] = new MAVLink.MAVLinkParam(name, value, MAVLink.MAV_PARAM_TYPE.REAL32, null); }
            var setpoints = new System.Collections.Concurrent.ConcurrentQueue<(float North, float East)>();
            peer.Observer = (packet, ticks) =>
            {
                if (packet.msgid != (uint)MAVLink.MAVLINK_MSG_ID.SET_POSITION_TARGET_LOCAL_NED) { return; }
                var setpoint = packet.ToStructure<MAVLink.mavlink_set_position_target_local_ned_t>();
                setpoints.Enqueue((setpoint.vx, setpoint.vy));
            };
            var follow = new TargetFollowController(peer.Config) { Map = new ObstacleMemory() };
            peer.ReadyToFly();
            string refusal = follow.Start();
            Check(refusal == null, "Fly follow did not start: " + refusal);
            follow.ObstacleTicks = Stopwatch.GetTimestamp();
            // 50 m up, looking north and 30 degrees down: the box bottom lands on the ground about 50 m ahead.
            var camera = new GroundCameraEstimate(new object(), 45, 0, 150, 100, -30, 0, 0, Stopwatch.GetTimestamp(),
                "test", 0, 45, 0);
            var calibration = new VideoInputProfile { TrackingCalibrated = true, HorizontalFovDeg = 90 };
            follow.Update(true, 0, calibration, new Size(640, 480), new PointF(320, 400), camera);
            peer.Until(() => setpoints.Count > 0, "a setpoint after the follow update");
            peer.Pump(100);
            Check(follow.Active && setpoints.All(value => value.North == 0 && value.East == 0) &&
                follow.Status.StartsWith("Follow holding"), "Without a map frame the follow velocity went out: " +
                string.Join("; ", setpoints.Select(value => value.North + " N " + value.East + " E")) + "; " +
                follow.Status);
            follow.Stop("test end");
        }
    }

    // Fly follow started on the peer aircraft 50 m above HOME at 45 N with a map frame, so commands go out. The camera
    // looks north and 45 degrees down. setpoints gets every SET_POSITION_TARGET_LOCAL_NED that reaches the link.
    private static TargetFollowController StartedFollow(TrackingPeer peer, object epoch,
        System.Collections.Concurrent.ConcurrentQueue<MAVLink.mavlink_set_position_target_local_ned_t> setpoints)
    {
        foreach (var (name, value) in new[] { ("PRX1_TYPE", 2.0), ("AVOID_ENABLE", 2.0), ("GUID_TIMEOUT", .5) })
        { peer.Connection.MAV.param[name] = new MAVLink.MAVLinkParam(name, value, MAVLink.MAV_PARAM_TYPE.REAL32, null); }
        peer.Observer = (packet, ticks) =>
        {
            if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.SET_POSITION_TARGET_LOCAL_NED)
            { setpoints.Enqueue(packet.ToStructure<MAVLink.mavlink_set_position_target_local_ned_t>()); }
        };
        var map = new ObstacleMemory();
        Check(map.Integrate(FollowCamera(epoch, Stopwatch.GetTimestamp()), PointScan(new System.Collections.Generic.List<double[]>()), 1),
            "The map did not take its first scan");
        var follow = new TargetFollowController(peer.Config) { Map = map };
        peer.ReadyToFly();
        string refusal = follow.Start();
        Check(refusal == null, "Fly follow did not start: " + refusal);
        return follow;
    }

    private static GroundCameraEstimate FollowCamera(object epoch, long ticks) =>
        new GroundCameraEstimate(epoch, 45, 0, 150, 100, -45, 0, 0, ticks, "test", 0, 45, 0);

    private static readonly VideoInputProfile FollowLens =
        new VideoInputProfile { TrackingCalibrated = true, HorizontalFovDeg = 90 };

    // The ground contact pixel of a target metres north of the camera (bisection on the image row).
    private static PointF ContactNorth(GroundCameraEstimate camera, double metres)
    {
        double near = 479, far = 0;
        for (int step = 0; step < 40; step++)
        {
            double row = (near + far) / 2;
            bool hit = GroundProjection.TryCreateAnchor(FollowLens, new Size(640, 480), new PointF(320, (float)row),
                camera, 0, out var anchor);
            if (hit && TargetFollowLaw.Range(45, 0, anchor.Latitude, anchor.Longitude) < metres) { near = row; }
            else { far = row; }
        }
        return new PointF(320, (float)((near + far) / 2));
    }

    // A tracker that jumps to another object is not followed; a fast but possible target is. A jump that persists ends
    // in the lost-target stop. The first anchor after a new Start (a new selection) is always taken.
    private static void FollowRejectsTargetJump()
    {
        using (var peer = new TrackingPeer())
        {
            var setpoints = new System.Collections.Concurrent.ConcurrentQueue<MAVLink.mavlink_set_position_target_local_ned_t>();
            var epoch = new object();
            var follow = StartedFollow(peer, epoch, setpoints);
            var image = new Size(640, 480);
            // 10 m/s north from 40 m, one frame each 0.1 s of capture time.
            long start = Stopwatch.GetTimestamp(), tenth = Stopwatch.Frequency / 10;
            for (int frame = 0; frame < 20; frame++)
            {
                var camera = FollowCamera(epoch, start + frame * tenth);
                follow.ObstacleTicks = Stopwatch.GetTimestamp();
                follow.Update(true, 0, FollowLens, image, ContactNorth(camera, 40 + frame), camera);
                Check(!follow.Status.Contains("jumped"), "A 10 m/s target was refused at frame " + frame + ": " +
                    follow.Status);
            }
            Check(follow.Active && follow.Status.StartsWith("Following"), "A 10 m/s target was not followed: " +
                follow.Status);
            follow.Stop("new selection");

            // A new selection: the first anchor is taken wherever it is. The target stands still 20 m north for 1 s.
            follow = StartedFollow(peer, epoch, setpoints);
            follow.StandoffMeters = 15;
            for (int frame = 0; frame < 10; frame++)
            {
                peer.MotionPosition(45, 0, 150, 100);
                var camera = FollowCamera(epoch, Stopwatch.GetTimestamp());
                follow.ObstacleTicks = Stopwatch.GetTimestamp();
                follow.Update(true, 0, FollowLens, image, ContactNorth(camera, 20), camera);
                peer.Receive(100);
            }
            Check(follow.Active && follow.Status.StartsWith("Following"), "A still target was not followed: " +
                follow.Status);
            // The tracker jumps to an object 120 m north and stays on it.
            peer.Pump(100);
            int before = setpoints.Count;
            var clock = Stopwatch.StartNew();
            string firstStatus = null;
            while (follow.Active && clock.ElapsedMilliseconds < 5000)
            {
                peer.MotionPosition(45, 0, 150, 100);
                var camera = FollowCamera(epoch, Stopwatch.GetTimestamp());
                follow.ObstacleTicks = Stopwatch.GetTimestamp();
                follow.Update(true, 0, FollowLens, image, ContactNorth(camera, 120), camera);
                firstStatus = firstStatus ?? follow.Status;
                peer.Receive(100);
            }
            Check(firstStatus.Contains("target position jumped 100 m: not followed"),
                "A 100 m jump was not reported as refused: " + firstStatus);
            var after = setpoints.Skip(before).ToList();
            Check(after.All(value => Math.Sqrt(value.vx * value.vx + value.vy * value.vy) < .5),
                "The aircraft was sent toward the jumped target: " +
                string.Join("; ", after.Select(value => value.vx.ToString("0.0") + " N " + value.vy.ToString("0.0") + " E")));
            Check(!follow.Active && follow.Status.StartsWith("Follow stopped: target lost for 3 s"),
                "A persistent jump did not end in the lost stop after " + clock.ElapsedMilliseconds + " ms: " +
                follow.Status);
        }
    }

    // The aircraft heads 300 degrees and the target is due north. The first yaw setpoint turns from the aircraft
    // heading at the limited rate (7 degrees per second, at most 0.5 s of turn), not straight to the bearing.
    private static void FollowFirstYawFromHeading()
    {
        using (var peer = new TrackingPeer())
        {
            var setpoints = new System.Collections.Concurrent.ConcurrentQueue<MAVLink.mavlink_set_position_target_local_ned_t>();
            var epoch = new object();
            var follow = StartedFollow(peer, epoch, setpoints);
            peer.Attitude((float)(-60 * Math.PI / 180)); peer.MotionPosition(45, 0, 150, 100); peer.Receive(100);
            var camera = FollowCamera(epoch, Stopwatch.GetTimestamp());
            follow.ObstacleTicks = Stopwatch.GetTimestamp();
            follow.Update(true, 0, FollowLens, new Size(640, 480), ContactNorth(camera, 40), camera);
            peer.Until(() => setpoints.Any(value => (value.type_mask & 1024) == 0), "a yaw setpoint");
            double yaw = setpoints.First(value => (value.type_mask & 1024) == 0).yaw * 180 / Math.PI;
            double turn = GeoMath.Wrap(yaw + 60);
            Check(turn > 0 && turn <= 3.5 + 1e-3, "The first yaw turned " + turn.ToString("0.0") +
                " degrees from the aircraft heading; the limit is 3.5 (" + follow.Status + ")");
            follow.Stop("test end");
        }
    }

    // A still target 12 m away, inside the 30 m standoff: the aircraft holds position and only yaws, and the status
    // says so (not a loss, refusal or obstacle hold), so the operator does not take it for a failure.
    private static void FollowInsideStandoff()
    {
        using (var peer = new TrackingPeer())
        {
            var setpoints = new System.Collections.Concurrent.ConcurrentQueue<MAVLink.mavlink_set_position_target_local_ned_t>();
            var epoch = new object();
            var follow = StartedFollow(peer, epoch, setpoints);
            var camera = FollowCamera(epoch, Stopwatch.GetTimestamp());
            follow.ObstacleTicks = Stopwatch.GetTimestamp();
            follow.Update(true, 0, FollowLens, new Size(640, 480), ContactNorth(camera, 12), camera);
            peer.Until(() => setpoints.Count > 0, "a setpoint after the follow update");
            Check(follow.Active && follow.Status ==
                "Holding position, yaw only: target is 12 m away, inside the 30 m standoff.",
                "Inside the standoff the status was: " + follow.Status);
            Check(setpoints.All(value => value.vx == 0 && value.vy == 0 && (value.type_mask & 1024) == 0),
                "Inside the standoff a setpoint was not a hold with a yaw: " + string.Join("; ",
                setpoints.Select(value => value.vx + " N " + value.vy + " E mask " + value.type_mask)));
            follow.Stop("test end");
        }
    }

    // 20 runs of a walker at 1.2 m/s north and of a still target, 30 Hz projections with 0.5 m (1 sigma) noise on
    // each axis for 6 s. The walker is then hidden for 3 s: predicted from its last projection and estimate, it must
    // be within 1.5 m of the truth. The still target must never be predicted to move.
    private static void TargetVelocityWalker()
    {
        double metre = 1 / 6378137.0 * 180 / Math.PI;
        long second = Stopwatch.Frequency, start = 1000 * second;
        string Worst(double meters) => double.IsInfinity(meters) ? "not predicted" : meters.ToString("0.00") + " m";
        foreach (double speed in new[] { 0.0, 1.2 })
        {
            var mean = new double[7];
            double least = double.MaxValue, most = 0, worst = 0;
            int predicted = 0;
            for (int run = 0; run < 20; run++)
            {
                var random = new Random(run);
                double Noise() => .5 * Math.Sqrt(-2 * Math.Log(1 - random.NextDouble())) *
                    Math.Cos(2 * Math.PI * random.NextDouble());
                var estimate = new TargetVelocityEstimate();
                double north = 0, east = 0;
                for (int frame = 0; frame <= 180; frame++)
                {
                    double seconds = frame / 30.0;
                    north = speed * seconds + Noise(); east = Noise();
                    estimate.Update(45 + north * metre, east * metre, start + (long)(seconds * second));
                    double read = Math.Sqrt(estimate.North * estimate.North + estimate.East * estimate.East);
                    if (frame % 30 == 0) { mean[frame / 30] += read / 20; }
                    if (seconds >= 3) { least = Math.Min(least, read); most = Math.Max(most, read); }
                    if (speed == 0 && TargetFollowLaw.Predict(45, 0, estimate.North, estimate.East, 1, out _, out _))
                    { predicted++; }
                }
                if (speed > 0)
                {
                    bool moved = TargetFollowLaw.Predict(45 + north * metre, east * metre, estimate.North,
                        estimate.East, 3, out double latitude, out double longitude);
                    double error = TargetFollowLaw.Range(45 + speed * 9 * metre, 0, latitude, longitude);
                    worst = Math.Max(worst, moved ? error : double.PositiveInfinity);
                }
            }
            Console.WriteLine("  " + speed + " m/s target, mean estimate at 0..6 s: " +
                string.Join(" ", mean.Select(value => value.ToString("0.00"))) + " m/s; after 3 s from " +
                least.ToString("0.00") + " to " + most.ToString("0.00") + " m/s" +
                (speed > 0 ? "; worst 3 s prediction error " + Worst(worst) : ""));
            Check(speed == 0 || worst <= 1.5, "A 1.2 m/s walker was not predicted through 3 s within 1.5 m: " +
                Worst(worst));
            Check(predicted == 0, "A still target was predicted to move in " + predicted + " frames");
        }
    }

    // Stop says it sent a zero-velocity setpoint only when it did: never after the pilot took the aircraft back.
    private static void FollowStopStatesWhatWasSent()
    {
        using (var peer = new TrackingPeer())
        {
            foreach (var (name, value) in new[] { ("PRX1_TYPE", 2.0), ("AVOID_ENABLE", 2.0), ("GUID_TIMEOUT", .5) })
            { peer.Connection.MAV.param[name] = new MAVLink.MAVLinkParam(name, value, MAVLink.MAV_PARAM_TYPE.REAL32, null); }
            int setpoints = 0;
            peer.Observer = (packet, ticks) =>
            {
                if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.SET_POSITION_TARGET_LOCAL_NED)
                { System.Threading.Interlocked.Increment(ref setpoints); }
            };
            var follow = new TargetFollowController(peer.Config);
            peer.ReadyToFly();
            Check(follow.Start() == null, "Fly follow did not start: " + follow.Status);
            Check(follow.Stop("Fly follow stopped: test"), "A stop with GUIDED and armed queued no hold: " + follow.Status);
            peer.Until(() => System.Threading.Volatile.Read(ref setpoints) == 1, "the stop's zero-velocity setpoint");
            peer.Until(() => follow.Status == "Fly follow stopped: test; zero-velocity setpoint written to the link.",
                "the status of the written hold");

            peer.ReadyToFly();
            Check(follow.Start() == null, "Fly follow did not restart: " + follow.Status);
            peer.Heartbeat(4, armed: false); peer.Receive(200);
            Check(!follow.Stop("Fly follow stopped: test") && follow.Status.EndsWith("; no command sent: the aircraft is disarmed."),
                "A stop after disarm claimed a hold: " + follow.Status);
            peer.Pump(300);
            Check(System.Threading.Volatile.Read(ref setpoints) == 1, "A stop after disarm sent a setpoint: " + setpoints);
        }
    }

    // A slow link (200 ms a message) under 5 s of setpoints at 10 Hz and 5-point obstacle batches at 5 Hz, then a
    // hold. The queue stays bounded; a setpoint waits for one message at most; no setpoint goes out after a newer one;
    // the hold goes out last; and a setpoint counts as sent only after its write, never when it was replaced.
    private static void FollowSendQueueBounded()
    {
        var sender = new LatestSender();
        var wire = new System.Collections.Concurrent.ConcurrentQueue<(bool Setpoint, int Sequence, long Start, long End)>();
        var sentAt = new System.Collections.Concurrent.ConcurrentDictionary<int, long>();
        var posted = new System.Collections.Concurrent.ConcurrentDictionary<int, long>();
        Func<bool> Message(bool setpoint, int sequence) => () =>
        {
            long start = Stopwatch.GetTimestamp();
            System.Threading.Thread.Sleep(200);
            wire.Enqueue((setpoint, sequence, start, Stopwatch.GetTimestamp()));
            return true;
        };
        void Post(int sequence)
        {
            posted[sequence] = Stopwatch.GetTimestamp();
            sender.Setpoint(Message(true, sequence), ticks => sentAt[sequence] = ticks);
        }
        int most = 0, last = 0;
        var clock = Stopwatch.StartNew();
        for (long batches = 0; clock.ElapsedMilliseconds < 5000; System.Threading.Thread.Sleep(100))
        {
            Post(++last);
            if (clock.ElapsedMilliseconds >= batches * 200)
            { sender.Batch(Enumerable.Range(0, 5).Select(point => Message(false, point)).ToArray()); batches++; }
            most = Math.Max(most, sender.Pending);
        }
        Check(most <= 3, "The send queue grew to " + most + " posts on a slow link");
        int hold = ++last;
        Post(hold);
        Check(System.Threading.SpinWait.SpinUntil(() => sentAt.ContainsKey(hold), 2000),
            "The final hold did not go out within 2 s");
        var setpoints = wire.Where(message => message.Setpoint).ToList();
        double Ms(long ticks) => ticks * 1000.0 / Stopwatch.Frequency;
        Check(setpoints.Last().Sequence == hold, "The last setpoint on the wire was not the hold");
        Check(setpoints.Zip(setpoints.Skip(1), (a, b) => a.Sequence < b.Sequence).All(newer => newer),
            "A stale setpoint went out after a newer one: " + string.Join(",", setpoints.Select(m => m.Sequence)));
        Check(setpoints.All(m => sentAt.TryGetValue(m.Sequence, out long at) && at >= m.End) &&
            sentAt.Count == setpoints.Count, "A setpoint counted as sent before its write or when it was replaced");
        double wait = setpoints.Max(m => Ms(m.Start - posted[m.Sequence]));
        Check(wait < 350, "A setpoint waited " + wait.ToString("0") + " ms, more than the one message in flight");
        Console.WriteLine("  Slow link: " + last + " setpoints posted, " + setpoints.Count + " sent, most " + most +
            " posts queued or running, longest setpoint wait " + wait.ToString("0") + " ms");
    }

    private static void TargetFollowGeometry()
    {
        double north100 = 45 + 100 / 6378137.0 * 180 / Math.PI;
        Check(TargetFollowLaw.TryVelocity(45, 0, north100, 0, 0, 0, 30, 5, .5, out double vn, out double ve,
            out double yaw) && Math.Abs(vn - 5) < 1e-6 && Math.Abs(ve) < 1e-6 && Math.Abs(yaw) < 1e-6,
            "Far target must close at the speed limit facing north");
        double north30 = 45 + 30 / 6378137.0 * 180 / Math.PI;
        Check(TargetFollowLaw.TryVelocity(45, 0, north30, 0, 0, 0, 30, 5, .5, out vn, out ve, out _) &&
            Math.Abs(vn) < 1e-3 && Math.Abs(ve) < 1e-3, "At the standoff the aircraft must hold");
        Check(TargetFollowLaw.TryVelocity(45, 0, north30, 0, 2, 0, 30, 5, .5, out vn, out _, out _) &&
            Math.Abs(vn - 2) < 1e-3, "A moving target's velocity must be fed forward");
        double east10 = 10 / (6378137.0 * Math.Cos(45 * Math.PI / 180)) * 180 / Math.PI;
        Check(TargetFollowLaw.TryVelocity(45, 0, 45, east10, 0, 0, 30, 5, .5, out vn, out ve, out yaw) &&
            Math.Abs(ve + 5) < 1e-3 && Math.Abs(yaw - 90) < 1e-3, "Too-close target must back away, facing it");
        Check(!TargetFollowLaw.TryVelocity(45, 0, north100, 0, 0, 0, 2, 5, .5, out _, out _, out _) &&
            !TargetFollowLaw.TryVelocity(45, 0, double.NaN, 0, 0, 0, 30, 5, .5, out _, out _, out _) &&
            !TargetFollowLaw.TryVelocity(45, 0, north100, 0, 0, 0, 30, 50, .5, out _, out _, out _) &&
            !TargetFollowLaw.TryVelocity(45, 0, 45 + 2000 / 6378137.0 * 180 / Math.PI, 0, 0, 0, 30, 5, .5,
                out _, out _, out _), "Invalid standoff, non-finite input, excessive speed or far target accepted");

        Func<double, double, bool> same = (a, b) => Math.Abs(GeoMath.Wrap(a - b)) < 1e-6;
        Check(same(TargetFollowLaw.NextYaw(null, 370, .1), 10), "First yaw must face the target");
        Check(TargetFollowLaw.NextYaw(10, 14, .1) == 10, "A change inside the 5 degree deadband must hold the yaw");
        Check(same(TargetFollowLaw.NextYaw(10, 90, .1), 13), "Yaw must turn at 30 degrees per second");
        Check(same(TargetFollowLaw.NextYaw(350, 10, .1), 353), "Yaw must turn the short way across north");
        Check(same(TargetFollowLaw.NextYaw(10, 90, 5), 25), "A long gap must not jump more than 0.5 s of turn");
        // The aircraft turns no faster than the gimbal can counter it (default tracking rate 10 degrees per second).
        var slowGimbal = new VideoInputProfile { TrackingMaxRateDegSec = 10 };
        var fastGimbal = new VideoInputProfile { TrackingMaxRateDegSec = 60 };
        Check(same(TargetFollowLaw.YawRate(slowGimbal.TrackingMaxRateDegSec), 7) &&
            same(TargetFollowLaw.YawRate(fastGimbal.TrackingMaxRateDegSec), 30),
            "Follow yaw rate must be 70% of the gimbal tracking rate, at most 30 degrees per second");
        Check(same(TargetFollowLaw.NextYaw(10, 90, .1, TargetFollowLaw.YawRate(slowGimbal.TrackingMaxRateDegSec)),
            10.7),
            "Yaw must turn at the gimbal-limited rate");


        // Camera looking north with a 40 degree half view: forward passes, backward holds, sideways is cut to the cone.
        TargetFollowLaw.LimitToView(3, 0, 0, 40, out vn, out ve);
        Check(Math.Abs(vn - 3) < 1e-9 && Math.Abs(ve) < 1e-9, "Forward velocity inside the view must pass unchanged");
        TargetFollowLaw.LimitToView(-5, 0, 0, 40, out vn, out ve);
        Check(vn == 0 && ve == 0, "Backward velocity must become a hold");
        TargetFollowLaw.LimitToView(0, 4, 0, 40, out vn, out ve);
        Check(vn == 0 && ve == 0, "Pure sideways velocity has no forward part and must become a hold");
        TargetFollowLaw.LimitToView(1, 5, 0, 40, out vn, out ve);
        Check(Math.Abs(vn - 1) < 1e-9 && Math.Abs(ve - Math.Tan(40 * Math.PI / 180)) < 1e-9,
            "Sideways part must be cut to the edge of the view");
        TargetFollowLaw.LimitToView(0, -3, 270, 40, out vn, out ve);
        Check(Math.Abs(vn) < 1e-9 && Math.Abs(ve + 3) < 1e-9, "The cone must follow the camera heading");

        // A hidden target moving north at 4 m/s: predicted 8 m on after 2 s, refused past 4 s, 25 m or when slow.
        Check(TargetFollowLaw.Predict(45, 0, 4, 0, 2, out double latitude, out double longitude) &&
            Math.Abs(TargetFollowLaw.Range(45, 0, latitude, longitude) - 8) < 1e-6 && latitude > 45 && longitude == 0,
            "A hidden target must be predicted along its last velocity");
        Check(!TargetFollowLaw.Predict(45, 0, 2, 0, 4.1, out _, out _), "Prediction must end after 4 s");
        Check(!TargetFollowLaw.Predict(45, 0, 8, 0, 3.5, out _, out _), "Prediction must end after 25 m");
        Check(!TargetFollowLaw.Predict(45, 0, .5, 0, 1, out _, out _), "A target standing still must not be predicted");

        // Prediction -> follow law -> camera cone, camera facing north, target 30 m north (at standoff), hidden 2 s.
        double north30m = 45 + 30 / 6378137.0 * 180 / Math.PI;
        Check(TargetFollowLaw.Predict(north30m, 0, 3, 0, 2, out latitude, out longitude) &&
            TargetFollowLaw.TryVelocity(45, 0, latitude, longitude, 3, 0, 30, 5, .5, out vn, out ve, out _),
            "A receding hidden target must give a command");
        TargetFollowLaw.LimitToView(vn, ve, 0, 40, out vn, out ve);
        Check(vn > 3 && Math.Abs(ve) < 1e-6, "A receding hidden target must be followed forward, got " +
            vn.ToString("F2") + " m/s");
        // Crossing east: the sideways part is outside the cone, so the command is cut; only the yaw follows.
        Check(TargetFollowLaw.Predict(north30m, 0, 0, 3, 2, out latitude, out longitude) &&
            TargetFollowLaw.TryVelocity(45, 0, latitude, longitude, 0, 3, 30, 5, .5, out vn, out ve, out yaw),
            "A crossing hidden target must give a command");
        TargetFollowLaw.LimitToView(vn, ve, 0, 40, out vn, out ve);
        Check(yaw > 5 && Math.Sqrt(vn * vn + ve * ve) < 1.5, "A crossing hidden target must turn the yaw, not fly " +
            "sideways; yaw " + yaw.ToString("F1") + ", speed " + Math.Sqrt(vn * vn + ve * ve).ToString("F2"));
        Check(!TargetFollowLaw.Predict(45, 0, double.NaN, 0, 1, out _, out _) &&
            !TargetFollowLaw.Predict(45, 0, 4, 0, -1, out _, out _), "Non-finite or negative inputs must be refused");

        var estimate = new TargetVelocityEstimate();
        long second = Stopwatch.Frequency, start = 1000 * second;
        estimate.Update(45, 0, start);
        estimate.Update(45 + 5 / 6378137.0 * 180 / Math.PI, 0, start + second);
        Check(estimate.North == 0, "Positions 1 s apart are too short a fit and must read 0 m/s");
        estimate.Update(45 + 10 / 6378137.0 * 180 / Math.PI, 0, start + 2 * second);
        Check(Math.Abs(estimate.North - 5) < 1e-3 && Math.Abs(estimate.East) < 1e-6,
            "Positions 5 m and 1 s apart over 2 s must read 5 m/s: " + estimate.North.ToString("F2"));
        estimate.Update(45 + 110 / 6378137.0 * 180 / Math.PI, 0, start + 3 * second);
        Check(estimate.North == 0 && estimate.East == 0, "A 100 m/s jump must restart the estimate");
        estimate.Update(45 + 115 / 6378137.0 * 180 / Math.PI, 0, start + 6 * second);
        Check(estimate.North == 0, "A 3 s gap must restart the estimate");

        // 30 Hz projections with +/-0.5 m jitter: a still target must read near zero, a 5 m/s target near 5.
        double metre = 1 / 6378137.0 * 180 / Math.PI;
        foreach (double speed in new[] { 0.0, 5.0 })
        {
            var jittered = new TargetVelocityEstimate();
            for (int frame = 0; frame <= 180; frame++)
            {
                double seconds = frame / 30.0, jitter = frame % 2 == 0 ? .5 : -.5;
                jittered.Update(45 + (speed * seconds + jitter) * metre, 0, start + (long)(seconds * second));
            }
            Check(speed > 0 || !TargetFollowLaw.Predict(45, 0, jittered.North, jittered.East, 1, out _, out _),
                "A jittered still target must not be predicted: " + jittered.North.ToString("F2") + " m/s");
            Check(Math.Abs(jittered.North - speed) < 1 && Math.Abs(jittered.East) < 1e-6,
                "Jittered " + speed + " m/s target read " + jittered.North.ToString("F2") + " m/s");
        }
    }
}
