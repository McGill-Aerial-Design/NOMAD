// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;

namespace NOMAD.MissionPlanner
{
    // Monocular depth is relative. The ground plane below the camera (pose + altitude, as GroundProjection uses)
    // predicts metric depth for ground cells; a robust fit of disparity = scale / depth + shift on those cells
    // converts every cell to metres. Cells clearly nearer than the ground behind them are obstacles.
    internal sealed class DepthObstacleScan
    {
        internal const int Sectors = 72, SectorDegrees = 5;
        internal const ushort NoObstacle = ushort.MaxValue;
        // Horizontal distance (cm) per 5-degree body-frame sector, clockwise from the nose; 65535 = no reading.
        internal ushort[] DistancesCm { get; }
        internal double NearestMeters { get; }
        internal double NearestBodyBearingDegrees { get; }
        internal int GroundCells { get; }
        // Cells left out because the camera sees its own airframe there.
        internal int AirframeCells { get; set; }
        // True per grid cell that this scan reported as an obstacle.
        internal bool[] Hits { get; set; }
        // True per grid cell that reads as level ground (within 25% of the ground depth).
        internal bool[] Ground { get; set; }
        // Metric point per grid cell from the camera, north/east/down metres; NaN where depth is invalid or sky.
        internal double[] North { get; }
        internal double[] East { get; }
        internal double[] Down { get; }
        internal DepthObstacleScan(ushort[] distances, double nearest, double bearing, int ground, double[] north,
            double[] east, double[] down)
        {
            DistancesCm = distances; NearestMeters = nearest; NearestBodyBearingDegrees = bearing; GroundCells = ground;
            North = north; East = east; Down = down;
        }
    }

    internal static class DepthObstacles
    {
        private const double Radians = Math.PI / 180;
        // ponytail: fixed policy constants; expose them in the profile once flight tests show they need tuning.
        // Points more than 3 m below the aircraft cannot hit it in level flight. This also keeps ground-level
        // objects (the tracked target) and mis-scaled ground cells out of avoidance when flying low.
        internal const double MaximumRangeMeters = 40, MinimumRangeMeters = 1;
        internal const double BelowClearanceMeters = 3, AboveBandMeters = 10;
        // An obstacle reads at most 60% of the ground depth behind it; ground reads within 25% of it.
        private const double ObstacleFraction = .6, GroundTolerance = .25, GroundRangeMeters = 300;
        private const int MinimumGroundCells = 24;

        internal static bool TryScan(float[] grid, int columns, int rows, Size image, VideoInputProfile calibration,
            GroundCameraEstimate camera, double aircraftHeadingDegrees, out DepthObstacleScan scan) =>
            Scan(grid, columns, rows, image, calibration, camera, aircraftHeadingDegrees, out scan) == null;

        // columns x rows disparity grid. Returns null on success, else the operator-facing refusal. airframe marks
        // cells that see the aircraft itself (AirframeMask.Cells): unknown, never ground, obstacle or 3D point.
        internal static string Scan(float[] grid, int columns, int rows, Size image, VideoInputProfile calibration,
            GroundCameraEstimate camera, double aircraftHeadingDegrees, out DepthObstacleScan scan, bool[] airframe = null)
        {
            scan = null;
            if (grid == null || columns < 4 || rows < 4 || grid.Length != columns * rows || image.Width < 1 ||
                image.Height < 1 || camera == null || !GroundProjection.Finite(aircraftHeadingDegrees))
            { return "invalid depth input"; }
            if (airframe != null && airframe.Length != grid.Length) { return "invalid airframe mask grid"; }
            if (calibration == null || calibration.HorizontalFovDeg < 5 || calibration.HorizontalFovDeg > 170 ||
                Math.Abs(calibration.PitchSign) != 1 || Math.Abs(calibration.YawSign) != 1)
            { return "camera field of view or signs are invalid (Settings → Video)"; }
            double height = camera.AltitudeMslMeters - camera.HomeAltitudeMslMeters - camera.GroundHeightAboveHomeMeters;
            if (!GroundProjection.Finite(height) || height < 2 || height > 1000)
            { return "height above ground is " + height.ToString("0.0") + " m; needs 2 to 1000 m"; }
            double focal = image.Width / (2 * Math.Tan(calibration.HorizontalFovDeg * Radians / 2));
            int count = columns * rows;
            var north = new double[count]; var east = new double[count]; var down = new double[count];
            var groundDepth = new double[count];
            var samples = new List<int>();
            for (int index = 0; index < count; index++)
            {
                double x = (index % columns + .5) * image.Width / columns, y = (index / columns + .5) * image.Height / rows;
                double right = (x - image.Width / 2.0) / focal * calibration.YawSign;
                double below = (y - image.Height / 2.0) / focal * calibration.PitchSign;
                GroundProjection.Rotate(camera, 1, right, below, out north[index], out east[index], out down[index]);
                double length = Math.Sqrt(north[index] * north[index] + east[index] * east[index] + down[index] * down[index]);
                // Forward depth of the flat ground along this ray (the ray has unit optical-axis component).
                groundDepth[index] = down[index] / length > Math.Sin(5 * Radians) ? height / down[index] : double.PositiveInfinity;
                float value = grid[index];
                if (groundDepth[index] <= GroundRangeMeters && GroundProjection.Finite(value) && value > 0 &&
                    airframe?[index] != true) { samples.Add(index); }
            }
            if (!TryFit(grid, groundDepth, samples, out double scale, out double shift, out int used))
            { return "too little level ground in view to scale depth (" + samples.Count + " cells); tilt the camera down"; }
            double skyGate = FarGround(grid, samples, groundDepth, scale, shift);
            var distances = Enumerable.Repeat(DepthObstacleScan.NoObstacle, DepthObstacleScan.Sectors).ToArray();
            var pointNorth = Enumerable.Repeat(double.NaN, count).ToArray();
            var pointEast = (double[])pointNorth.Clone(); var pointDown = (double[])pointNorth.Clone();
            var candidates = new bool[count];
            var ground = new bool[count];
            for (int index = 0; index < count; index++)
            {
                double disparity = grid[index] - shift;
                if (!GroundProjection.Finite(grid[index]) || disparity <= 0 || airframe?[index] == true) { continue; }
                // Near or above the horizon there is no ground to compare with: a cell there must read nearer than
                // the far ground of this frame, or it is sky (unknown, no point).
                bool open = double.IsPositiveInfinity(groundDepth[index]);
                if (open && grid[index] < skyGate) { continue; }
                double depth = scale / disparity;
                pointNorth[index] = north[index] * depth; pointEast[index] = east[index] * depth;
                pointDown[index] = down[index] * depth;
                ground[index] = !open && Math.Abs(depth / groundDepth[index] - 1) <= GroundTolerance;
                // Ground (or a ray whose ground lies nearer than its depth) is not an obstacle.
                if (!(depth < ObstacleFraction * groundDepth[index])) { continue; }
                double vertical = down[index] * depth;
                double horizontal = Math.Sqrt(Math.Pow(north[index] * depth, 2) + Math.Pow(east[index] * depth, 2));
                candidates[index] = vertical <= BelowClearanceMeters && vertical >= -AboveBandMeters &&
                    horizontal <= MaximumRangeMeters;
            }
            // One depth cell alone is noise: an obstacle covers at least two neighbouring cells.
            var hits = new bool[count];
            double nearest = double.PositiveInfinity, nearestBearing = 0;
            for (int index = 0; index < count; index++)
            {
                int column = index % columns, row = index / columns;
                if (!candidates[index] ||
                    !((column > 0 && candidates[index - 1]) || (column < columns - 1 && candidates[index + 1]) ||
                      (row > 0 && candidates[index - columns]) || (row < rows - 1 && candidates[index + columns])))
                { continue; }
                hits[index] = true;
                double n = pointNorth[index], e = pointEast[index];
                // Nearer than the reporting minimum is the most urgent case: report it at the minimum, never as clear.
                double horizontal = Math.Max(MinimumRangeMeters, Math.Sqrt(n * n + e * e));
                double bearing = Wrap360(Math.Atan2(e, n) / Radians - aircraftHeadingDegrees);
                int sector = (int)Math.Round(bearing / DepthObstacleScan.SectorDegrees) % DepthObstacleScan.Sectors;
                ushort centimeters = (ushort)Math.Round(horizontal * 100);
                if (centimeters < distances[sector]) { distances[sector] = centimeters; }
                if (horizontal < nearest) { nearest = horizontal; nearestBearing = bearing; }
            }
            scan = new DepthObstacleScan(distances, nearest, nearestBearing, used, pointNorth, pointEast, pointDown)
            {
                AirframeCells = airframe == null ? 0 : Array.FindAll(airframe, cell => cell).Length,
                Hits = hits, Ground = ground,
            };
            return null;
        }

        // Disparity a cell near or above the horizon must reach to count: the far ground of this frame (the 10th
        // percentile of the ground cells, up to 300 m away). The model puts the sky farther than any ground, but the
        // ground fit's shift can turn the sky's small disparity into tens of metres. An obstacle within 40 m reads
        // nearer than the far ground, also when it fills the whole sky band and no sky shows.
        // Low over the ground the 10th percentile is only about 6 x height away (25 m at 4 m), so the gate also takes
        // the median ground the model sees 32 to 50 m away. Only cells that read as ground there count (within 25% of
        // the fitted ground depth, at least 4 cells, nearer than most open cells): sky, water or haze there must not
        // lower the gate. The gate never goes past ground in view: a fit carried beyond it let sky noise through as
        // obstacles at 40 m in tests.
        private static double FarGround(float[] grid, List<int> samples, double[] groundDepth, double scale,
            double shift)
        {
            var values = samples.Select(index => grid[index]).OrderBy(value => value).ToList();
            double gate = values[values.Count / 10];
            var far = new List<float>();
            foreach (int index in samples)
            {
                double depth = groundDepth[index];
                if (depth >= .8 * MaximumRangeMeters && depth <= 1.25 * MaximumRangeMeters &&
                    Math.Abs(scale / (grid[index] - shift) / depth - 1) <= GroundTolerance) { far.Add(grid[index]); }
            }
            if (far.Count < 4) { return gate; }
            far.Sort();
            double median = far[far.Count / 2];
            if (median >= gate) { return gate; }
            // The far ground must also read nearer than nine tenths of the open cells (mostly sky), else it is sky too.
            int open = 0, above = 0;
            for (int index = 0; index < grid.Length; index++)
            {
                if (!double.IsPositiveInfinity(groundDepth[index]) || !GroundProjection.Finite(grid[index])) { continue; }
                open++;
                if (grid[index] >= median) { above++; }
            }
            return open > 0 && above >= open - open * 9 / 10 ? gate : median;
        }

        // Least squares disparity = scale * (1/depth) + shift on ground cells, refitted twice without outliers.
        internal static bool TryFit(float[] grid, double[] depth, List<int> samples, out double scale, out double shift,
            out int used)
        {
            scale = shift = 0; used = 0;
            var current = samples;
            for (int pass = 0; pass < 3; pass++)
            {
                if (current.Count < MinimumGroundCells) { return false; }
                double sx = 0, sy = 0, sxx = 0, sxy = 0;
                foreach (int index in current)
                {
                    double x = 1 / depth[index], y = grid[index];
                    sx += x; sy += y; sxx += x * x; sxy += x * y;
                }
                double n = current.Count, denominator = n * sxx - sx * sx;
                if (Math.Abs(denominator) < 1e-12) { return false; }
                scale = (n * sxy - sx * sy) / denominator;
                shift = (sy - scale * sx) / n;
                if (!GroundProjection.Finite(scale) || !GroundProjection.Finite(shift) || scale <= 0) { return false; }
                double s = scale, b = shift;
                var residuals = current.Select(index => Math.Abs(grid[index] - (s / depth[index] + b))).OrderBy(r => r).ToArray();
                double limit = Math.Max(3 * residuals[residuals.Length / 2], 1e-6);
                current = current.Where(index => Math.Abs(grid[index] - (s / depth[index] + b)) <= limit).ToList();
            }
            used = current.Count;
            return used >= MinimumGroundCells;
        }

        private static double Wrap360(double degrees) => ((degrees % 360) + 360) % 360;
    }
}
