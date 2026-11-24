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
            Check(Math.Abs(jittered.North - speed) < 1 && Math.Abs(jittered.East) < 1e-6,
                "Jittered " + speed + " m/s target read " + jittered.North.ToString("F2") + " m/s");
        }
    }
}
