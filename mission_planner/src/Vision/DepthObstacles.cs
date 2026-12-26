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
        // Ground reads nearer from cell to cell at this share or more of the rate of the ground near the aircraft.
        private const double GroundRiseShare = .2;
        // MonocularDepth.Pool keeps this quantile of each cell's disparity: the near part of a ground cell.
        private const double PooledShare = .9;
        // A cell above the horizon that reads farther than the far ground counts only if it stands out from the sky of
        // its row by this share of the way to the far ground. A row needs this many sky cells to compare with.
        private const double StandOutShare = .5;
        private const int MinimumSkyCells = 8;

        // The mapped obstacles for one plan, as (north, east) metres from the aircraft at latitude, longitude and MSL
        // altitude; east and north are that position in the map. Null when the map has no frame for the epoch.
        // The position must be the one that the goal starts from (TargetFollowController.TryAircraft), not the pose of
        // frame: that is up to 0.5 s old, so from there each obstacle reads too far ahead. frame gives the epoch and
        // HOME.
        internal static List<double[]> ForPlan(ObstacleMemory map, GroundCameraEstimate frame, double latitude,
            double longitude, double altitudeMslMeters, double nowSeconds, out double east, out double north)
        {
            east = north = 0;
            return map != null && map.TryLocal(frame.Epoch, latitude, longitude, altitudeMslMeters -
                frame.HomeAltitudeMslMeters, out east, out north, out double up) ? map.Near(east, north, up,
                PathPlanner.RadiusMeters + PathPlanner.ComfortMeters, BelowClearanceMeters, nowSeconds) : null;
        }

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
                image.Height < 1 || camera == null || !GeoMath.Finite(aircraftHeadingDegrees))
            { return "invalid depth input"; }
            if (airframe != null && airframe.Length != grid.Length) { return "invalid airframe mask grid"; }
            if (calibration == null || calibration.HorizontalFovDeg < 5 || calibration.HorizontalFovDeg > 170 ||
                Math.Abs(calibration.PitchSign) != 1 || Math.Abs(calibration.YawSign) != 1)
            { return "camera field of view or signs are invalid (Settings → Video)"; }
            double height = camera.AltitudeMslMeters - camera.HomeAltitudeMslMeters - camera.GroundHeightAboveHomeMeters;
            if (!GeoMath.Finite(height) || height < 2 || height > 1000)
            { return "height above ground is " + height.ToString("0.0") + " m; needs 2 to 1000 m"; }
            double focal = image.Width / (2 * Math.Tan(calibration.HorizontalFovDeg * Radians / 2));
            int count = columns * rows;
            // debt: above about 130 deg HFOV below about 2.5 m, pooled passes 1/40 m and every object point reads
            // nearer than 40 m; revisit when a profile flies that low with that lens; then pool at the cell centre.
            double pooled = PooledInverseDepth(camera, (double)image.Width / columns / focal,
                (double)image.Height / rows / focal) / height;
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
                if (groundDepth[index] <= GroundRangeMeters && GeoMath.Finite(value) && value > 0 &&
                    airframe?[index] != true) { samples.Add(index); }
            }
            var level = LevelGround(grid, columns, groundDepth, samples);
            if (!TryFit(grid, groundDepth, level, out double scale, out double shift, out int used))
            { return "too little level ground in view to scale depth (" + samples.Count + " cells); tilt the camera down"; }
            double skyGate = FarGround(grid, samples, groundDepth, scale, shift, airframe);
            var rowGates = RowGates(grid, columns, rows, down, airframe, skyGate, scale / MaximumRangeMeters + shift);
            var distances = Enumerable.Repeat(DepthObstacleScan.NoObstacle, DepthObstacleScan.Sectors).ToArray();
            var pointNorth = Enumerable.Repeat(double.NaN, count).ToArray();
            var pointEast = (double[])pointNorth.Clone(); var pointDown = (double[])pointNorth.Clone();
            var candidates = new bool[count];
            var ground = new bool[count];
            for (int index = 0; index < count; index++)
            {
                double disparity = grid[index] - shift;
                if (!GeoMath.Finite(grid[index]) || disparity <= 0 || airframe?[index] == true) { continue; }
                // Near or above the horizon there is no ground to compare with: a cell there must read nearer than
                // the far ground of this frame or stand out from the sky beside it, or it is sky (unknown, no point).
                bool open = double.IsPositiveInfinity(groundDepth[index]);
                if (open && grid[index] < (down[index] < 0 ? rowGates[index / columns] : skyGate)) { continue; }
                double depth = scale / disparity;
                ground[index] = !open && Math.Abs(depth / groundDepth[index] - 1) <= GroundTolerance;
                // The fit pairs the near part of each ground cell with the cell centre, so its depth is right for
                // ground at the centre. An object reads the same all over its cell: its point undoes that offset.
                // The obstacle rules below keep the fitted depth, which is never nearer.
                double range = ground[index] ? depth : 1 / (1 / depth + pooled);
                pointNorth[index] = north[index] * range; pointEast[index] = east[index] * range;
                pointDown[index] = down[index] * range;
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

        // The samples that see ground and not something upright on it. The inverse depth of level ground grows at the same
        // rate from each cell to the next one nearer to the aircraft; on a wall, building or tree line it stays the
        // same. Without this step, a wide wall is most of the samples and the outlier step of TryFit keeps it.
        private static List<int> LevelGround(float[] grid, int columns, double[] depth, List<int> samples)
        {
            var known = new HashSet<int>(samples);
            // Along the columns of the grid, or along its rows when the camera is rolled on its side.
            double down = 0, across = 0;
            foreach (int index in samples)
            {
                if (known.Contains(index + columns)) { down = Math.Abs(1 / depth[index + columns] - 1 / depth[index]); }
                if (index % columns < columns - 1 && known.Contains(index + 1))
                { across = Math.Abs(1 / depth[index + 1] - 1 / depth[index]); }
            }
            int step = down >= across ? columns : 1;
            var rises = new Dictionary<int, double>();
            foreach (int index in samples)
            {
                int first = Neighbour(index, -step), last = Neighbour(index, step);
                double change = 1 / depth[last] - 1 / depth[first];
                if (Math.Abs(change) > 1e-9) { rises[index] = (grid[last] - grid[first]) / change; }
            }
            if (rises.Count == 0) { return samples; }
            // The nearest cells are the surest ground. All cells count too: water near the aircraft can read as sky.
            double ground = Math.Max(Rise(rises.Keys.OrderBy(index => depth[index]).Take(Math.Max(MinimumGroundCells,
                rises.Count / 3)), .5), Rise(rises.Keys, .6));
            return rises.Keys.Where(index => rises[index] >= GroundRiseShare * ground).ToList();

            double Rise(IEnumerable<int> cells, double share)
            {
                var sorted = cells.Select(index => rises[index]).OrderBy(rise => rise).ToList();
                return sorted[(int)(sorted.Count * share)];
            }
            int Neighbour(int index, int offset) => known.Contains(index + offset) &&
                (offset * offset != 1 || (index + offset) / columns == index / columns) ? index + offset : index;
        }

        // Inverse depth by which the pooled reading of a ground cell is nearer than its centre, for a camera 1 m above
        // the ground. Inverse ground depth is linear in the image, so it is the same for all cells. Left in the range of
        // an object, it makes a trunk 30 m away read 6 m too far at 4 m height.
        private static double PooledInverseDepth(GroundCameraEstimate camera, double cellWidth, double cellHeight)
        {
            GroundProjection.Rotate(camera, 0, cellWidth, 0, out _, out _, out double across);
            GroundProjection.Rotate(camera, 0, 0, cellHeight, out _, out _, out double along);
            double wide = Math.Max(Math.Abs(across), Math.Abs(along)), narrow = Math.Min(Math.Abs(across), Math.Abs(along));
            double rest = 1 - PooledShare;
            // Quantile of the sum of two uniform ranges (the cell's two sides), from its centre.
            return narrow <= 2 * rest * wide ? (.5 - rest) * wide : (wide + narrow) / 2 - Math.Sqrt(2 * rest * wide * narrow);
        }

        // Sky gate per grid row, for cells above the horizon. A thin trunk past the far ground in view reads below the
        // frame's gate but clearly above the sky beside it. A row gate is lower than the frame gate only where most of
        // the row reads far (sky); it stops at the maximum range. A row full of trees keeps the frame gate.
        private static double[] RowGates(float[] grid, int columns, int rows, double[] down, bool[] airframe,
            double skyGate, double rangeGate)
        {
            var gates = Enumerable.Repeat(skyGate, rows).ToArray();
            var sky = new List<float>(columns);
            for (int row = 0; row < rows; row++)
            {
                sky.Clear();
                for (int index = row * columns; index < (row + 1) * columns; index++)
                { if (down[index] < 0 && airframe?[index] != true && GeoMath.Finite(grid[index])) { sky.Add(grid[index]); } }
                if (sky.Count < MinimumSkyCells) { continue; }
                sky.Sort();
                double middle = sky[sky.Count / 2];
                // A fit that puts the sky itself within the maximum range is wrong past the ground: do not extend it.
                if (middle >= rangeGate) { continue; }
                gates[row] = Math.Min(skyGate, Math.Max(rangeGate, middle + StandOutShare * (skyGate - middle)));
            }
            return gates;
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
            double shift, bool[] airframe)
        {
            // Water that reads as sky is far beyond the fitted ground: it is not the far ground.
            var values = samples.Where(index => (1 + GroundTolerance) * (grid[index] - shift) >= scale / groundDepth[index])
                .Select(index => grid[index]).OrderBy(value => value).ToList();
            if (values.Count == 0) { return double.PositiveInfinity; }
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
                if (!double.IsPositiveInfinity(groundDepth[index]) || !GeoMath.Finite(grid[index]) ||
                    airframe?[index] == true) { continue; }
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
            double limit = 0;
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
                if (!GeoMath.Finite(scale) || !GeoMath.Finite(shift) || scale <= 0) { return false; }
                double s = scale, b = shift;
                var residuals = current.Select(index => Math.Abs(grid[index] - (s / depth[index] + b))).OrderBy(r => r).ToArray();
                limit = Math.Max(3 * residuals[residuals.Length / 2], 1e-6);
                current = current.Where(index => Math.Abs(grid[index] - (s / depth[index] + b)) <= limit).ToList();
            }
            used = current.Count;
            if (used < MinimumGroundCells) { return false; }
            // Cells of a wall that fills the view all read the same: their noise alone must not give a scale.
            double range = current.Max(index => 1 / depth[index]) - current.Min(index => 1 / depth[index]);
            return limit <= scale * range / 2;
        }

        private static double Wrap360(double degrees) => ((degrees % 360) + 360) % 360;
    }
}
