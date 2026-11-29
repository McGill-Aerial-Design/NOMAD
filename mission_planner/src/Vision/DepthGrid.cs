// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;

namespace NOMAD.MissionPlanner
{
    // Pools a model disparity image into a small grid. Built into both the plugin and the media worker.
    internal static class DepthGrid
    {
        // The 3D map's view grid: finer than the obstacle grid, so splats keep image detail.
        internal const int ViewColumns = 96, ViewRows = 72;

        // Each cell keeps the given percentile (0 to 1) of its finite values; NaN when it has none.
        internal static float[] Pool(float[] disparity, int width, int height, int columns, int rows, double percentile)
        {
            var grid = new float[columns * rows];
            var cell = new List<float>();
            for (int row = 0; row < rows; row++)
            {
                for (int column = 0; column < columns; column++)
                {
                    cell.Clear();
                    for (int y = row * height / rows; y < (row + 1) * height / rows; y++)
                    {
                        for (int x = column * width / columns; x < (column + 1) * width / columns; x++)
                        {
                            float value = disparity[y * width + x];
                            if (!float.IsNaN(value) && !float.IsInfinity(value)) { cell.Add(value); }
                        }
                    }
                    if (cell.Count == 0) { grid[row * columns + column] = float.NaN; continue; }
                    cell.Sort();
                    grid[row * columns + column] = cell[Math.Min(cell.Count - 1, (int)(cell.Count * percentile))];
                }
            }
            return grid;
        }
    }
}
