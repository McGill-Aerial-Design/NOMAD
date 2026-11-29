// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using System.Drawing;
using System.Linq;
using NOMAD.MissionPlanner;

internal static partial class VideoLifetimeTests
{
    private const int DepthColumns = 32, DepthRows = 24;

    // Synthetic disparity = 2 / depth + 0.1 for the flat ground the pose predicts; rays above the horizon are far.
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
            grid[index] = down / length > Math.Sin(5 * Math.PI / 180) ? (float)(2 * down / height + .1) : .1f;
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
        touching[2 * DepthColumns + 16] = (float)(2.0 / .5 + .1);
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
    }

    // Gazebo iris: the gimbal camera hangs 0.17 m below and 0.03 m ahead of the body centre; the front propellers
    // (0.1 m radius) sit at 0.13 m forward, 0.22 m to each side, 0.02 m up. The camera is horizon-locked, level and
    // looks ahead; nose-down forward flight tilts the propellers into the top corners of the image.
    private static void AirframeMaskGeometry()
    {
        var body = new BodyAttitude(0, 0, 0);
        AirframeMask.ToBody(1, 0, 0, body, out double azimuth, out double elevation);
        Check(Math.Abs(azimuth) < 1e-9 && Math.Abs(elevation) < 1e-9, "A level ray along the nose must be (0, 0)");
        AirframeMask.ToBody(0, 1, 0, new BodyAttitude(0, 0, 90), out azimuth, out _);
        Check(Math.Abs(azimuth) < 1e-9, "East with the nose east must be straight ahead");
        AirframeMask.ToBody(1, 0, 0, new BodyAttitude(0, -20, 0), out _, out elevation);
        Check(Math.Abs(elevation - 20) < 1e-9, "Nose 20 degrees down must lift the level ray to +20 in the body");
        AirframeMask.ToBody(0, 1, 0, new BodyAttitude(30, 0, 0), out _, out elevation);
        Check(Math.Abs(elevation - 30) < 1e-9, "Right wing down 30 degrees must put the level right ray 30 above");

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
        try { AirframeMask.Decode("v2:AAAA"); } catch (FormatException) { damaged = true; }
        Check(damaged, "A damaged mask text must be refused");

        var calibration = new VideoInputProfile { TrackingCalibrated = true, HorizontalFovDeg = 90 };
        var image = new Size(640, 360);
        // Camera 12 m above flat HOME-level ground, held 10° down (horizon lock), looking north.
        var camera = new GroundCameraEstimate(new object(), 45, 0, 112, 100, -10, 0, 0, 1, "test");
        var level = mask.Cells(DepthColumns, DepthRows, image, calibration, camera, new BodyAttitude(0, 0, 0));
        var diving = mask.Cells(DepthColumns, DepthRows, image, calibration, camera, new BodyAttitude(0, -25, 0));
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
        pole[(DepthRows / 2 - 1) * DepthColumns + DepthColumns / 2] = 2f / 15 + .1f;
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
                AirframeMask.Ray(new PointF(x, y), image, flipped, tiltedUp, out double north, out double east, out double down);
                AirframeMask.ToBody(north, east, down, new BodyAttitude(0, 0, 0), out double az, out double el);
                painted.Paint(az, el, true, AirframeMask.Pointing(image, flipped, tiltedUp, new BodyAttitude(0, 0, 0)));
            }
        }
        var atPaint = painted.Cells(DepthColumns, DepthRows, image, flipped, tiltedUp, new BodyAttitude(0, 0, 0));
        var levelCamera = new GroundCameraEstimate(new object(), 45, 0, 112, 100, 0, 0, 0, 1, "test");
        var nosedown = painted.Cells(DepthColumns, DepthRows, image, flipped, levelCamera, new BodyAttitude(0, -25, 0));
        Check(atPaint[2 * DepthColumns + 3] && !atPaint[DepthRows / 2 * DepthColumns + DepthColumns / 2] &&
            atPaint.SequenceEqual(nosedown), "A mask painted at one gimbal angle must hold at the same body angle");

        // Gimbal yawed to the tail (body azimuth ±180, the bin seam): painted at aircraft heading 30, read at heading
        // -100. The mask is fixed to the body, so the same cells must be masked at both headings.
        var tail = new AirframeMask();
        var backAt30 = new GroundCameraEstimate(new object(), 45, 0, 112, 100, -10, 0, 210, 1, "test");
        for (int x = 0; x < image.Width; x += 8)
        {
            AirframeMask.Ray(new PointF(x, 40), image, calibration, backAt30, out double north, out double east, out double down);
            AirframeMask.ToBody(north, east, down, new BodyAttitude(0, 0, 30), out double az, out double el);
            tail.Paint(az, el, true, 180);
        }
        var backAtMinus100 = new GroundCameraEstimate(new object(), 45, 0, 112, 100, -10, 0, 80, 1, "test");
        var seen30 = tail.Cells(DepthColumns, DepthRows, image, calibration, backAt30, new BodyAttitude(0, 0, 30));
        var seenMinus100 = tail.Cells(DepthColumns, DepthRows, image, calibration, backAtMinus100,
            new BodyAttitude(0, 0, -100));
        Check(Enumerable.Range(0, DepthColumns).All(column => seen30[2 * DepthColumns + column]) &&
            seen30.SequenceEqual(seenMinus100), "A mask behind the aircraft must hold across the ±180° seam");
    }

    // Each gimbal pointing sector keeps its own mask (the lens is off the yaw axis); the in-flight learner finds the
    // airframe and refuses real obstacles.
    private static void AirframeSectorsAndLearning()
    {
        var calibration = new VideoInputProfile { TrackingCalibrated = true, HorizontalFovDeg = 90 };
        var image = new Size(640, 360);
        var forward = new GroundCameraEstimate(new object(), 45, 0, 112, 100, 20, 0, 0, 1, "test");
        var right = new GroundCameraEstimate(new object(), 45, 0, 112, 100, 20, 0, 90, 1, "test");
        var level = new BodyAttitude(0, 0, 0);
        var mask = new AirframeMask();
        mask.Paint(30, 35, true, 0);
        Check(mask.SectorCount(0) > 0 && mask.SectorCount(1) == 0 && mask.SectorCount(7) == 0,
            "Paint at the sector centre must stay in that sector");
        Check(mask.Cells(DepthColumns, DepthRows, image, calibration, forward, level).Any(cell => cell) &&
            !mask.Cells(DepthColumns, DepthRows, image, calibration, right, level).Any(cell => cell),
            "A mask painted looking forward must not apply when the gimbal looks right");
        var edge = new AirframeMask();
        edge.Paint(30, 35, true, 20);
        Check(edge.SectorCount(0) > 0 && edge.SectorCount(1) > 0 && edge.SectorCount(2) == 0,
            "Paint near a sector edge must reach the neighbour sector too");
        var inside = new AirframeMask();
        inside.Paint(30, 35, true, 5);
        Check(inside.SectorCount(0) > 0 && inside.SectorCount(1) == 0 && inside.SectorCount(7) == 0,
            "Paint well inside a sector must stay out of its neighbours");

        Check(AirframeMask.Sector(-170) == 4 && AirframeMask.Sector(-30) == 7 && AirframeMask.Sector(112) == 2,
            "Pointing sectors must wrap");
        Check(AirframeMask.Decode(edge.Encode()).Encode() == edge.Encode() && edge.Encode().Length < 2000,
            "The sector mask text must round-trip and stay small");
        var sweep = EmbeddedVideoPlayer.SweepYaws(-90, 90);
        Check(sweep.SequenceEqual(new float[] { -90, -45, 0, 45, 90, 45, 0, -45 }) &&
            EmbeddedVideoPlayer.SweepYaws(-30, 30).SequenceEqual(new float[] { -30, 0, 30, 0 }),
            "The sweep must visit the travel ends and sector centres only, and come back");

        // Airframe: near, fixed to the body, same range while the aircraft flies legs in four headings.
        var random = new Random(4);
        var airframe = new AirframeLearner();
        for (int view = 0; view < 40; view++)
        {
            double heading = view / 10 * 90, along = view % 10 * 2;
            airframe.Vote(0, 30, 35, random.NextDouble() < .9, 1.5 + random.NextDouble() * .3, heading,
                along * Math.Sin(heading * Math.PI / 180), along * Math.Cos(heading * Math.PI / 180));
        }
        Check(airframe.Found()[0] == 1 && airframe.Proposal().SectorCount(0) > 1 && airframe.Proposal().SectorCount(1) == 0,
            "A near direction fixed to the body in four headings must be learned, grown by the brush");
        // A tree seen while hovering and sweeping the gimbal: one heading, no travel.
        var tree = new AirframeLearner();
        for (int view = 0; view < 40; view++) { tree.Vote(0, 30, 35, true, 6, 10, 0, 0); }
        // A tree line all around, 30 m away: hit at every heading while flying.
        var ring = new AirframeLearner();
        for (int view = 0; view < 40; view++) { ring.Vote(0, 30, 35, true, 25 + view % 10, view * 9, view, 0); }
        // A near tree line: the range changes as the aircraft flies.
        var near = new AirframeLearner();
        for (int view = 0; view < 40; view++)
        { near.Vote(0, 30, 35, true, 6 + 5 * Math.Sin(view), view * 9, view, 0); }
        // Too few views to decide.
        var few = new AirframeLearner();
        for (int view = 0; view < 10; view++) { few.Vote(0, 30, 35, true, 1.5, view * 36, view * 2, 0); }
        Check(tree.Proposal().IsEmpty && ring.Proposal().IsEmpty && near.Proposal().IsEmpty && few.Proposal().IsEmpty,
            "A tree, a tree line far or near, and too few views must not be learned as airframe");
        Check(few.Seen()[0] == 0 && ring.Seen()[0] == 1, "Coverage must count only directions with enough views");
        // The 5 m learning square: four headings, views along all four sides. Yawing in place gives no travel.
        var square = new AirframeLearner();
        var spin = new AirframeLearner();
        for (int view = 0; view < 40; view++)
        {
            AirframeSquareLaw.Corner(view / 10, out double north, out double east);
            square.Vote(0, 30, 35, true, 1.5, view / 10 * 90 + 180, east, north);
            spin.Vote(0, 30, 35, true, 1.5, view * 9, 0, 0);
        }
        Check(square.Found()[0] == 1 && spin.Proposal().IsEmpty,
            "The 5 m square must learn the airframe; yawing in place must not");
        // A flight that learns nothing says which rule the best direction fails.
        foreach (var (learner, rule) in new[] { (square, "learned"), (tree, "fewer than 3 headings"),
            (spin, "less than 4 m of travel"), (near, "range varies"), (ring, "farther than 8 m") })
        {
            string best = learner.Best();
            Check(best != null && best.EndsWith(rule) || best != null && best.Contains("→ " + rule),
                "Learner diagnosis must name the failing rule '" + rule + "'; got: " + best);
        }
        Check(few.Best() == null, "A learner with no decided direction must not diagnose one");
        AirframeSquareFlightLaw();
    }

    // A kinematic aircraft that holds each yaw target and velocity for 0.1 s flies the square: corners in order,
    // inside the area, legs in four headings, turns at 20°/s at most, and no motion while the nose is off the leg.
    private static void AirframeSquareFlightLaw()
    {
        double north = 0, east = 0, heading = 0;
        double? yaw = null;
        int corner = 0, legs = 0;
        var octants = new System.Collections.Generic.HashSet<int>();
        for (int step = 0; step < 1200; step++)
        {
            int next = AirframeSquareLaw.Step(corner, north, east, heading, yaw, .1, out double vn, out double ve,
                out double target);
            Check(next == corner || next == corner + 1, "The square must take corners in order");
            if (next != corner) { legs++; }
            corner = next;
            Check(Math.Abs(GroundProjection.Wrap(target - heading)) <= AirframeSquareLaw.TurnDegreesPerSecond * .1 + 1e-9,
                "The square must turn at 20°/s at most");
            bool moving = vn != 0 || ve != 0;
            if (moving)
            {
                double bearing = Math.Atan2(ve, vn) * 180 / Math.PI;
                Check(Math.Abs(GroundProjection.Wrap(bearing - heading)) <= AirframeSquareLaw.AlignedDegrees,
                    "The square must not move while the nose is off the leg");
                Check(Math.Sqrt(vn * vn + ve * ve) <= AirframeSquareLaw.SpeedMetersPerSecond + 1e-9,
                    "The square must fly at 1 m/s at most");
                octants.Add((int)(((heading % 360) + 360) % 360 / 45));
            }
            yaw = target; heading = target; north += vn * .1; east += ve * .1;
            Check(Math.Sqrt(north * north + east * east) < AirframeSquareFlight.LeaveMeters,
                "The square must stay inside the 5 m area");
        }
        Check(legs >= 6 && octants.Count >= 4,
            "Two minutes must fly more than a lap in four headings; legs=" + legs + " headings=" + octants.Count);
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

        Func<double, double, bool> same = (a, b) => Math.Abs(GroundProjection.Wrap(a - b)) < 1e-6;
        Check(same(TargetFollowLaw.NextYaw(null, 370, .1), 10), "First yaw must face the target");
        Check(TargetFollowLaw.NextYaw(10, 14, .1) == 10, "A change inside the 5 degree deadband must hold the yaw");
        Check(same(TargetFollowLaw.NextYaw(10, 90, .1), 13), "Yaw must turn at 30 degrees per second");
        Check(same(TargetFollowLaw.NextYaw(350, 10, .1), 353), "Yaw must turn the short way across north");
        Check(same(TargetFollowLaw.NextYaw(10, 90, 5), 25), "A long gap must not jump more than 0.5 s of turn");
        // The aircraft turns no faster than the gimbal can counter it (default tracking rate 10 degrees per second).
        var slowGimbal = new VideoInputProfile { TrackingMaxRateDegSec = 10 };
        var fastGimbal = new VideoInputProfile { TrackingMaxRateDegSec = 60 };
        Check(same(TargetFollowLaw.YawRate(slowGimbal), 7) && same(TargetFollowLaw.YawRate(fastGimbal), 30),
            "Follow yaw rate must be 70% of the gimbal tracking rate, at most 30 degrees per second");
        Check(same(TargetFollowLaw.NextYaw(10, 90, .1, TargetFollowLaw.YawRate(slowGimbal)), 10.7),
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
        Check(!TargetFollowLaw.Predict(45, 0, .7, 0, 1, out _, out _), "A target standing still must not be predicted");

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
        Check(Math.Abs(estimate.North - 1.5) < 1e-3 && Math.Abs(estimate.East) < 1e-6,
            "Smoothed target velocity must take 30% of a 5 m/s step");
        estimate.Update(45 + 105 / 6378137.0 * 180 / Math.PI, 0, start + 2 * second);
        Check(estimate.North == 0 && estimate.East == 0, "A 100 m/s jump must restart the estimate");
        estimate.Update(45 + 110 / 6378137.0 * 180 / Math.PI, 0, start + 5 * second);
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
