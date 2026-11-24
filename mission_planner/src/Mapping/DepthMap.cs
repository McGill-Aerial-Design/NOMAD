// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;

namespace NOMAD.MissionPlanner
{
    // 1 m voxel memory of what the camera has seen, in ENU metres from HOME (up = height above HOME).
    // Poses come from the autopilot and gimbal; there is no visual SLAM. Evidence is asymmetric: one hit makes
    // an obstacle, while free space needs repeated misses. Obstacles not seen again for 2 minutes expire, so a
    // false hit or a deer that walked away does not brake the aircraft forever.
    internal sealed class DepthMap
    {
        internal const double CellMeters = 1, IntegrateRangeMeters = 30, CarveFraction = .7;
        internal const double MemorySeconds = 120, MaximumTurnDegreesPerSecond = 30;
        internal const int MaximumCells = 400000;
        private const float Hit = .85f, Miss = -.4f, Lowest = -2, Highest = 3.5f, Occupied = .5f;
        private const double EarthRadiusMeters = 6378137, Radians = Math.PI / 180;

        private struct Cell { internal float Evidence; internal double Seen; }

        private readonly Dictionary<long, Cell> _cells = new Dictionary<long, Cell>();
        private readonly HashSet<long> _occupied = new HashSet<long>();
        private object _epoch;
        private double _homeLatitude, _homeLongitude, _lastHeading = double.NaN, _lastSeconds;
        internal int Cells => _cells.Count;
        internal int OccupiedCells => _occupied.Count;
        internal int Scans { get; private set; }
        internal int SkippedTurning { get; private set; }
        internal bool Full => _cells.Count >= MaximumCells;

        internal void Clear()
        {
            _cells.Clear(); _occupied.Clear(); _epoch = null; _lastHeading = double.NaN;
            Scans = SkippedTurning = 0;
        }

        // ENU position of a geographic point relative to this map's HOME; false before the first scan.
        internal bool TryLocal(double latitude, double longitude, double altitudeAboveHome,
            out double east, out double north, out double up)
        {
            east = north = up = 0;
            if (_epoch == null) { return false; }
            Local(latitude, longitude, _homeLatitude, _homeLongitude, out east, out north);
            up = altitudeAboveHome;
            return true;
        }

        // The camera's ENU position from its own HOME; the same frame as the map for the same epoch.
        internal static bool TryLocal(GroundCameraEstimate camera, out double east, out double north, out double up)
        {
            east = north = up = 0;
            if (camera == null || !GroundProjection.Finite(camera.HomeLatitude) ||
                !GroundProjection.Finite(camera.HomeLongitude)) { return false; }
            Local(camera.Latitude, camera.Longitude, camera.HomeLatitude, camera.HomeLongitude, out east, out north);
            up = camera.AltitudeMslMeters - camera.HomeAltitudeMslMeters;
            return GroundProjection.Finite(east) && GroundProjection.Finite(north) && GroundProjection.Finite(up);
        }

        private static void Local(double latitude, double longitude, double homeLatitude, double homeLongitude,
            out double east, out double north)
        {
            north = (latitude - homeLatitude) * Radians * EarthRadiusMeters;
            east = GroundProjection.Wrap(longitude - homeLongitude) * Radians * EarthRadiusMeters *
                Math.Cos(homeLatitude * Radians);
        }

        // Adds one metric depth scan taken from camera. Returns false when it was skipped.
        internal bool Integrate(GroundCameraEstimate camera, DepthObstacleScan scan, double nowSeconds)
        {
            if (camera == null || scan?.North == null || !GroundProjection.Finite(camera.HomeLatitude) ||
                !GroundProjection.Finite(camera.HomeLongitude)) { return false; }
            // A new HOME, reboot or link gives a new epoch: the old cells are in another frame.
            if (!ReferenceEquals(_epoch, camera.Epoch))
            {
                Clear();
                _epoch = camera.Epoch; _homeLatitude = camera.HomeLatitude; _homeLongitude = camera.HomeLongitude;
            }
            // A 5 degree pose error moves a 30 m point 2.6 m: skip scans taken while the view turns fast.
            double elapsed = nowSeconds - _lastSeconds, heading = camera.HeadingDegrees;
            bool turning = GroundProjection.Finite(_lastHeading) && elapsed > 0 && elapsed < 1 &&
                Math.Abs(GroundProjection.Wrap(heading - _lastHeading)) / elapsed > MaximumTurnDegreesPerSecond;
            _lastHeading = heading; _lastSeconds = nowSeconds;
            if (turning) { SkippedTurning++; return false; }
            TryLocal(camera.Latitude, camera.Longitude, camera.AltitudeMslMeters - camera.HomeAltitudeMslMeters,
                out double east, out double north, out double up);
            // Keys hold +/-1 km; keep a margin for the 30 m rays.
            if (Math.Abs(east) > 900 || Math.Abs(north) > 900 || Math.Abs(up) > 900) { return false; }
            for (int index = 0; index < scan.North.Length; index++)
            {
                double n = scan.North[index], e = scan.East[index], d = scan.Down[index];
                if (!GroundProjection.Finite(n) || !GroundProjection.Finite(e) || !GroundProjection.Finite(d))
                { continue; }
                double range = Math.Sqrt(n * n + e * e + d * d);
                if (range < .5) { continue; }
                // Carve free space only part of the way: an overestimated depth must not carve through an obstacle.
                double carve = Math.Min(CarveFraction * range, CarveFraction * IntegrateRangeMeters);
                Carve(east, north, up, e / range, n / range, -d / range, carve, nowSeconds);
                if (range <= IntegrateRangeMeters) { Add(Key(east + e, north + n, up - d), Hit, nowSeconds); }
            }
            Scans++;
            return true;
        }

        private void Carve(double east, double north, double up, double de, double dn, double du, double length,
            double now)
        {
            long last = long.MinValue;
            for (double step = CellMeters / 2; step < length; step += CellMeters / 2)
            {
                long key = Key(east + de * step, north + dn * step, up + du * step);
                if (key != last) { Add(key, Miss, now); last = key; }
            }
        }

        private void Add(long key, float change, double now)
        {
            bool known = _cells.TryGetValue(key, out var cell);
            if (!known && Full) { return; }
            cell.Evidence = Math.Max(Lowest, Math.Min(Highest, cell.Evidence + change));
            if (change > 0) { cell.Seen = now; }
            _cells[key] = cell;
            if (cell.Evidence >= Occupied) { _occupied.Add(key); } else { _occupied.Remove(key); }
        }

        // Occupied cell centres (east, north, up), seen within the memory time.
        internal List<double[]> Obstacles(double nowSeconds)
        {
            var result = new List<double[]>(_occupied.Count);
            foreach (long key in _occupied)
            {
                if (nowSeconds - _cells[key].Seen > MemorySeconds) { continue; }
                Unpack(key, out double east, out double north, out double up);
                result.Add(new[] { east, north, up });
            }
            return result;
        }

        // Remembered obstacles near the aircraft as relative (north, east) metres, within the collision band.
        internal List<double[]> Near(double east, double north, double up, double radius, double below, double above,
            double nowSeconds)
        {
            return Obstacles(nowSeconds)
                .Where(cell => cell[2] >= up - below && cell[2] <= up + above &&
                    Math.Abs(cell[0] - east) <= radius && Math.Abs(cell[1] - north) <= radius)
                .Select(cell => new[] { cell[1] - north, cell[0] - east }).ToList();
        }

        // 5-degree body sectors (cm, nose clockwise) from remembered obstacles, for OBSTACLE_DISTANCE.
        internal static ushort[] Sectors(List<double[]> near, double aircraftHeadingDegrees, double minimum, double maximum)
        {
            var distances = Enumerable.Repeat(DepthObstacleScan.NoObstacle, DepthObstacleScan.Sectors).ToArray();
            foreach (var cell in near)
            {
                double horizontal = Math.Max(minimum, Math.Sqrt(cell[0] * cell[0] + cell[1] * cell[1]) - CellMeters / 2);
                if (horizontal > maximum) { continue; }
                double bearing = Math.Atan2(cell[1], cell[0]) / Radians - aircraftHeadingDegrees;
                int sector = (int)Math.Round((((bearing % 360) + 360) % 360) / DepthObstacleScan.SectorDegrees) %
                    DepthObstacleScan.Sectors;
                ushort centimeters = (ushort)Math.Round(horizontal * 100);
                if (centimeters < distances[sector]) { distances[sector] = centimeters; }
            }
            return distances;
        }

        // ASCII PLY of remembered obstacle cells: x east, y north, z up, metres from HOME.
        internal void WritePly(string path, double nowSeconds)
        {
            var cells = Obstacles(nowSeconds);
            var text = new StringBuilder();
            text.Append("ply\nformat ascii 1.0\ncomment NOMAD depth map, ENU metres from HOME, 1 m cells\n");
            text.Append("element vertex ").Append(cells.Count).Append('\n');
            text.Append("property float x\nproperty float y\nproperty float z\nend_header\n");
            foreach (var cell in cells)
            {
                text.Append(cell[0].ToString("0.###", CultureInfo.InvariantCulture)).Append(' ')
                    .Append(cell[1].ToString("0.###", CultureInfo.InvariantCulture)).Append(' ')
                    .Append(cell[2].ToString("0.###", CultureInfo.InvariantCulture)).Append('\n');
            }
            File.WriteAllText(path, text.ToString());
        }

        // 21 bits per axis: +/-1 km horizontally and vertically at 1 m.
        internal static long Key(double east, double north, double up, double cell = CellMeters)
        {
            long x = (long)Math.Floor(east / cell) + (1 << 20), y = (long)Math.Floor(north / cell) + (1 << 20);
            long z = (long)Math.Floor(up / cell) + (1 << 20);
            const long Mask = (1 << 21) - 1;
            return ((x & Mask) << 42) | ((y & Mask) << 21) | (z & Mask);
        }

        private static void Unpack(long key, out double east, out double north, out double up)
        {
            const long Mask = (1 << 21) - 1;
            east = (((key >> 42) & Mask) - (1 << 20) + .5) * CellMeters;
            north = (((key >> 21) & Mask) - (1 << 20) + .5) * CellMeters;
            up = ((key & Mask) - (1 << 20) + .5) * CellMeters;
        }
    }
}
