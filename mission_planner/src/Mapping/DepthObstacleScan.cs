// SPDX-License-Identifier: Apache-2.0
namespace NOMAD.MissionPlanner
{
    // One depth scan (DepthObstacles.Scan) as plain arrays, for the obstacle memory and the ground grid.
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
}
