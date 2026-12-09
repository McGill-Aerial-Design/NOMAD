// SPDX-License-Identifier: Apache-2.0
using System.Collections.Generic;

namespace NOMAD.MissionPlanner
{
    // Ground that the depth scans read as level, on 2 m tiles in ENU metres from HOME. For the 3D map only.
    // Monocular depth cannot measure terrain shape: the scan scales depth on the assumption of level ground at the
    // autopilot's ground height, so each tile is drawn at that height. The map shows where the camera saw open
    // ground, not hills.
    internal sealed class GroundGrid
    {
        internal const double TileMeters = 2, RangeMeters = 60;
        internal const int MaximumTiles = 200000;
        private readonly Dictionary<long, double> _tiles = new Dictionary<long, double>();
        private object _epoch;
        internal int Count => _tiles.Count;
        // Changes whenever a tile was added or moved, so a view rebuilds only when it must.
        internal int Version { get; private set; }

        internal void Clear() { _tiles.Clear(); _epoch = null; Version++; }

        internal void Integrate(GroundCameraEstimate camera, DepthObstacleScan scan)
        {
            if (scan?.Ground == null || !ObstacleMemory.TryLocal(camera, out double east, out double north, out _) ||
                !GroundProjection.Finite(camera.GroundHeightAboveHomeMeters)) { return; }
            if (!ReferenceEquals(_epoch, camera.Epoch)) { Clear(); _epoch = camera.Epoch; }
            double height = camera.GroundHeightAboveHomeMeters;
            for (int index = 0; index < scan.Ground.Length; index++)
            {
                double dn = scan.North[index], de = scan.East[index];
                if (!scan.Ground[index] || !(dn * dn + de * de <= RangeMeters * RangeMeters)) { continue; }
                long key = ObstacleMemory.Pack((long)System.Math.Floor((east + de) / TileMeters),
                    (long)System.Math.Floor((north + dn) / TileMeters));
                bool known = _tiles.TryGetValue(key, out double old);
                if ((!known && _tiles.Count >= MaximumTiles) || (known && old == height)) { continue; }
                _tiles[key] = height;
                Version++;
            }
        }

        // Tile centres (east, north, height above HOME).
        internal List<double[]> Tiles()
        {
            var result = new List<double[]>(_tiles.Count);
            foreach (var pair in _tiles)
            {
                ObstacleMemory.Unpack(pair.Key, out long x, out long y);
                result.Add(new[] { (x + .5) * TileMeters, (y + .5) * TileMeters, pair.Value });
            }
            return result;
        }
    }
}
