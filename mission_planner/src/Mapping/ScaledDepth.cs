// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Drawing;

namespace NOMAD.MissionPlanner
{
    // One view grid of relative depth turned into metres for the 3D map. Each cell has a ray (north, east, down per
    // metre forward) and a forward depth. The scale comes from cells that see the ground: their depth must match
    // the ray's hit on the terrain heights, not on a level plane, so hills do not bend the scale.
    // For viewing only: the obstacle scan keeps its own level-ground fit.
    internal sealed class ScaledDepth
    {
        internal const double GroundRangeMeters = 300;
        private const double Radians = Math.PI / 180;

        internal GroundCameraEstimate Camera { get; private set; }
        internal VideoInputProfile Calibration { get; private set; }
        internal Size Image { get; private set; }
        internal int Columns { get; private set; }
        internal int Rows { get; private set; }
        internal double East { get; private set; }
        internal double North { get; private set; }
        internal double Up { get; private set; }
        internal double Focal { get; private set; }
        internal double[] RayNorth { get; private set; }
        internal double[] RayEast { get; private set; }
        internal double[] RayDown { get; private set; }
        // Forward metres to the terrain along each ray (+inf when it misses) and to the surface the model sees
        // (NaN unknown, +inf sky).
        internal double[] GroundDepth { get; private set; }
        internal double[] Depth { get; private set; }

        // Null when the frame cannot be scaled: bad input, no HOME, too low or too high, or too little ground.
        internal static ScaledDepth Create(GroundCameraEstimate camera, float[] grid, Size image,
            VideoInputProfile calibration, TerrainHeights terrain, int columns = DepthGrid.ViewColumns,
            int rows = DepthGrid.ViewRows)
        {
            if (grid == null || grid.Length != columns * rows || image.Width < 1 || image.Height < 1 ||
                calibration == null || calibration.HorizontalFovDeg < 5 || calibration.HorizontalFovDeg > 170 ||
                !DepthMap.TryLocal(camera, out double east, out double north, out double up)) { return null; }
            double height = up - terrain.Height(east, north);
            if (!GroundProjection.Finite(height) || height < 2 || height > 1000) { return null; }
            int count = columns * rows;
            var frame = new ScaledDepth
            {
                Camera = camera, Calibration = calibration, Image = image, Columns = columns, Rows = rows,
                East = east, North = north, Up = up,
                Focal = image.Width / (2 * Math.Tan(calibration.HorizontalFovDeg * Radians / 2)),
                RayNorth = new double[count], RayEast = new double[count], RayDown = new double[count],
                GroundDepth = new double[count], Depth = new double[count],
            };
            var samples = new List<int>();
            for (int index = 0; index < count; index++)
            {
                double x = (index % columns + .5) * image.Width / columns, y = (index / columns + .5) * image.Height / rows;
                GroundProjection.Rotate(camera, 1, (x - image.Width / 2.0) / frame.Focal * calibration.YawSign,
                    (y - image.Height / 2.0) / frame.Focal * calibration.PitchSign, out frame.RayNorth[index],
                    out frame.RayEast[index], out frame.RayDown[index]);
                frame.GroundDepth[index] = terrain.Hit(east, north, up, frame.RayNorth[index], frame.RayEast[index],
                    frame.RayDown[index]);
                if (frame.GroundDepth[index] <= GroundRangeMeters && GroundProjection.Finite(grid[index]) &&
                    grid[index] > 0) { samples.Add(index); }
            }
            if (!DepthObstacles.TryFit(grid, frame.GroundDepth, samples, out double scale, out double shift, out _))
            { return null; }
            for (int index = 0; index < count; index++)
            {
                double disparity = grid[index] - shift;
                // No disparity left after the shift is sky (infinitely far); a non-finite cell is unknown.
                frame.Depth[index] = !GroundProjection.Finite(grid[index]) ? double.NaN :
                    disparity > 0 ? scale / disparity : double.PositiveInfinity;
            }
            return frame;
        }

        internal double RayLength(int index) => Math.Sqrt(RayNorth[index] * RayNorth[index] +
            RayEast[index] * RayEast[index] + RayDown[index] * RayDown[index]);

        // True when the depth bends sharply against its neighbours in either image direction: the pooled depth of
        // an edge cell mixes near and far surfaces, so its point would float between them.
        internal bool Edge(int index, double fraction)
        {
            int column = index % Columns, row = index / Columns;
            if (column == 0 || row == 0 || column == Columns - 1 || row == Rows - 1) { return true; }
            double d = Depth[index], left = Depth[index - 1], right = Depth[index + 1], above = Depth[index - Columns],
                below = Depth[index + Columns];
            if (!GroundProjection.Finite(left + right + above + below)) { return true; }
            return Math.Abs(left + right - 2 * d) > fraction * d || Math.Abs(above + below - 2 * d) > fraction * d;
        }
    }
}
