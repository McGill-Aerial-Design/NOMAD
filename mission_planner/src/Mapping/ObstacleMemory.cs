// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Text;

namespace NOMAD.MissionPlanner
{
    // Confirmed obstacles from the depth scans, in ENU metres from HOME (up = height above HOME), on a 1 m
    // horizontal grid. This is what ArduPilot proximity and fly-follow steering use, so it is conservative:
    // a cell is an obstacle only when 3 different scans of the last 10, within 2 s and at least 0.1 s apart from
    // first to last, hit it or a cell next to it. Monocular depth noise rarely repeats in one place; a real obstacle
    // does. If a scan's noise hits a place with probability p, independent of other scans, 3 of 10 scans confirm it
    // with about 120 p^3, at any scan rate. A window in seconds would grow with the rate: 2 s at 30 Hz holds 60 scans
    // (34,220 p^3). Frames 33 ms apart are not independent (glare or a mis-scaled patch lasts some frames), so the
    // hits must span 0.1 s; at 5 Hz, 3 scans always span 0.4 s. A confirmed obstacle is kept for 10 s after it was
    // last confirmed, so ArduPilot still brakes for it just after it leaves the camera view, and a false one goes
    // soon. The map view and PLY keep every confirmed cell until 3 scans in a row, 0.4 s or more apart, see through
    // it, Clear, a new epoch or a full memory (MaximumCells; the farthest cells go first). Poses come from the
    // autopilot and gimbal (with RTK, to centimetres); there is no visual SLAM.
    internal sealed class ObstacleMemory
    {
        internal const double CellMeters = 1, ConfirmSeconds = 2, MemorySeconds = 10;
        internal const int ConfirmScans = 3, ClearScans = 3, ConfirmWindowScans = 10;
        // The first and last of the confirming scans must be this far apart: consecutive frames share their errors.
        internal const double MinimumSpanSeconds = .1;
        // The first and last of the clearing scans must be this far apart. A quick confirmation is the latency gain; a
        // quick removal is not wanted. At 5 Hz, 3 scans spanned 0.4 s; with a 0.1 s span at 30 Hz, see-through scans
        // erased real trunks within 5 m 81 to 87 times per 30-seed fly follow bench row (0 to 5 at 4 Hz).
        internal const double ClearSpanSeconds = .4;
        private const double RayStepMeters = .5;
        // A ray sees through a cell only when the camera sees it within 4 degrees of the hits of the cell. Near the
        // aircraft, a cell fills a large part of the view: a trunk can be beside the view, or behind another trunk,
        // while rays go through the free part of its cell. Up to 131 degrees of view, the 32 depth columns are at most
        // 8 degrees apart, so a ray goes this near to each place in the view.
        private static readonly double SeenThroughCosine = Math.Cos(4 * Radians);
        // While the view turns fast, a small timing error moves a 30 m point a metre or more. Such a scan still adds
        // hits (3 scans must agree to confirm, so the camera is never blind in a turn), but it never clears a cell:
        // a misplaced ray must not erase a real obstacle.
        internal const double ClearTurnDegreesPerSecond = 15;
        private const double Radians = Math.PI / 180;
        internal const int MaximumCells = 100000;
        private const int SeenGridSize = 2048, SeenGridHalf = SeenGridSize / 2;

        private sealed class Cell
        {
            // Scan numbers and times of the latest hits (newest last), the highest hit and the ground under it.
            internal readonly List<(int Scan, double Seconds)> Hits = new List<(int, double)>();
            internal double Up = double.NegativeInfinity, Ground;
            // Sum of every hit point, so the cell reports where its hits are, not its centre.
            internal double SumEast, SumNorth;
            internal int Points;
            // Scans since the last hit whose rays passed through this cell to something farther, and the first one's time.
            internal int Misses;
            internal double FirstMiss;
            internal double Confirmed = double.NegativeInfinity;
        }

        private readonly Dictionary<long, Cell> _cells = new Dictionary<long, Cell>();
        // For ClearSeenThrough: one bit for each cell around the aircraft (512 kB). Each call clears it first.
        private ulong[] _seenGrid;
        private object _epoch;
        private double _homeLatitude, _homeLongitude, _lastHeading = double.NaN, _lastSeconds;
        internal int Scans { get; private set; }
        // New obstacles of the last scan: cells it confirmed with no cell confirmed (within MemorySeconds) in their 3x3
        // neighbourhood before it, as (mean hit east, north, top). A known trunk whose hits spread into the next cell
        // is not new.
        internal IReadOnlyList<double[]> NewlyConfirmed => _fresh;
        private readonly List<double[]> _fresh = new List<double[]>();
        // Scans taken while the view turned faster than ClearTurnDegreesPerSecond: hits only, no clearing.
        internal int TurningScans { get; private set; }
        internal void Clear()
        {
            _cells.Clear(); _epoch = null; _lastHeading = double.NaN;
            Scans = TurningScans = 0;
        }

        // ENU position of a geographic point relative to this memory's HOME; false before the first scan or when the
        // point belongs to another epoch (HOME, reboot or link).
        internal bool TryLocal(object epoch, double latitude, double longitude, double altitudeAboveHome,
            out double east, out double north, out double up)
        {
            east = north = up = 0;
            if (_epoch == null || !ReferenceEquals(epoch, _epoch)) { return false; }
            GeoMath.Offset(_homeLatitude, _homeLongitude, latitude, longitude, out north, out east);
            up = altitudeAboveHome;
            return true;
        }

        // The camera's ENU position from its own HOME; the same frame as the memory for the same epoch.
        internal static bool TryLocal(GroundCameraEstimate camera, out double east, out double north, out double up)
        {
            east = north = up = 0;
            if (camera == null || !GeoMath.Finite(camera.HomeLatitude) ||
                !GeoMath.Finite(camera.HomeLongitude)) { return false; }
            GeoMath.Offset(camera.HomeLatitude, camera.HomeLongitude, camera.Latitude, camera.Longitude,
                out north, out east);
            up = camera.AltitudeMslMeters - camera.HomeAltitudeMslMeters;
            return GeoMath.Finite(east) && GeoMath.Finite(north) && GeoMath.Finite(up);
        }

        // Adds the obstacle hits of one scan taken from camera; nowSeconds is the frame's capture time. Returns false
        // when it was skipped: there is no HOME, so the cells have no frame.
        internal bool Integrate(GroundCameraEstimate camera, DepthObstacleScan scan, double nowSeconds)
        {
            _fresh.Clear();
            if (camera == null || scan?.Hits == null || !TryLocal(camera, out double east, out double north,
                out double up)) { return false; }
            // A new HOME, reboot or link gives a new epoch: the old cells are in another frame.
            if (!ReferenceEquals(_epoch, camera.Epoch))
            {
                Clear();
                _epoch = camera.Epoch; _homeLatitude = camera.HomeLatitude; _homeLongitude = camera.HomeLongitude;
            }
            double elapsed = nowSeconds - _lastSeconds, heading = camera.HeadingDegrees;
            bool turning = GeoMath.Finite(_lastHeading) && elapsed > 0 && elapsed < 1 &&
                Math.Abs(GeoMath.Wrap(heading - _lastHeading)) / elapsed > ClearTurnDegreesPerSecond;
            _lastHeading = heading; _lastSeconds = nowSeconds;
            if (turning) { TurningScans++; }
            if (_cells.Count + scan.Hits.Length > MaximumCells) { MakeRoom(east, north, nowSeconds, scan.Hits.Length); }
            int number = ++Scans;
            var touched = new HashSet<long>();
            for (int index = 0; index < scan.Hits.Length; index++)
            {
                if (!scan.Hits[index]) { continue; }
                double cellEast = east + scan.East[index], cellNorth = north + scan.North[index];
                double cellUp = up - scan.Down[index];
                long key = Key(cellEast, cellNorth);
                if (!_cells.TryGetValue(key, out var cell)) { cell = new Cell(); _cells.Add(key, cell); }
                cell.Up = Math.Max(cell.Up, cellUp);
                cell.SumEast += cellEast; cell.SumNorth += cellNorth; cell.Points++; cell.Misses = 0;
                cell.Ground = camera.GroundHeightAboveHomeMeters;
                if (touched.Add(key)) { cell.Hits.Add((number, nowSeconds)); }
                if (cell.Hits.Count > ConfirmScans * 2) { cell.Hits.RemoveAt(0); }
            }
            foreach (long key in touched) { Confirm(key, number, nowSeconds); }
            if (!turning) { ClearSeenThrough(scan, east, north, up, touched, nowSeconds); }
            if (number % 50 == 0) { Forget(nowSeconds); }
            return true;
        }

        // Distinct recent scans that hit this cell or its 8 neighbours: enough of them, and far enough apart in time.
        private void Confirm(long key, int number, double now)
        {
            var scans = new HashSet<int>();
            double first = double.PositiveInfinity, last = double.NegativeInfinity;
            bool known = false;
            Unpack(key, out long x, out long y);
            for (long dx = -1; dx <= 1; dx++)
            {
                for (long dy = -1; dy <= 1; dy++)
                {
                    if (!_cells.TryGetValue(Pack(x + dx, y + dy), out var near)) { continue; }
                    // Confirmed by an earlier scan; this scan's own confirmations have Confirmed == now.
                    known |= near.Confirmed < now && now - near.Confirmed <= MemorySeconds;
                    foreach (var hit in near.Hits)
                    {
                        if (now - hit.Seconds > ConfirmSeconds || number - hit.Scan >= ConfirmWindowScans) { continue; }
                        scans.Add(hit.Scan);
                        first = Math.Min(first, hit.Seconds); last = Math.Max(last, hit.Seconds);
                    }
                }
            }
            if (scans.Count < ConfirmScans || last - first < MinimumSpanSeconds) { return; }
            var cell = _cells[key];
            if (!known) { _fresh.Add(new[] { cell.SumEast / cell.Points, cell.SumNorth / cell.Points, cell.Up }); }
            cell.Confirmed = now;
        }

        // The map follows what the camera sees now: a cell that ClearScans scans in a row see through (a ray passes
        // it, between its ground and top, to a point farther away) and do not hit is gone, like a deer that walked
        // off. Rays stop 1 m before their point, so the surface they end on is never cleared by its own ray.
        private void ClearSeenThrough(DepthObstacleScan scan, double east, double north, double up, HashSet<long> hit,
            double now)
        {
            if (_cells.Count == 0) { return; }
            // Most steps of a ray are in no cell, and a look in the dictionary is slow. So each step looks at one bit first.
            // A ray ends 1000 m from the aircraft at most, and the grid goes 1024 cells to each side: no step is outside.
            var grid = _seenGrid ?? (_seenGrid = new ulong[SeenGridSize * SeenGridSize / 64]);
            Array.Clear(grid, 0, grid.Length);
            long originX = (long)Math.Floor(east / CellMeters) - SeenGridHalf;
            long originY = (long)Math.Floor(north / CellMeters) - SeenGridHalf;
            foreach (long key in _cells.Keys)
            {
                if (hit.Contains(key)) { continue; } // The scan hit this cell, so it is still there.
                Unpack(key, out long x, out long y);
                long gx = x - originX, gy = y - originY;
                if ((ulong)gx >= SeenGridSize || (ulong)gy >= SeenGridSize) { continue; }
                int bit = ((int)gx << 11) | (int)gy;
                grid[bit >> 6] |= 1UL << (bit & 63);
            }
            var passed = new List<long>();
            for (int index = 0; index < scan.Hits.Length; index++)
            {
                double pointNorth = scan.North[index], pointEast = scan.East[index], pointDown = scan.Down[index];
                if (!GeoMath.Finite(pointNorth) || !GeoMath.Finite(pointEast) ||
                    !GeoMath.Finite(pointDown)) { continue; }
                double horizontal = Math.Sqrt(pointNorth * pointNorth + pointEast * pointEast);
                // A far point can be kilometres away; no cell is, and the steps run on the UI thread.
                double end = Math.Min(horizontal - CellMeters, 1000);
                double cosHorizontal = SeenThroughCosine * horizontal;
                for (double step = RayStepMeters; step < end; step += RayStepMeters)
                {
                    double fraction = step / horizontal;
                    long x = (long)Math.Floor((east + pointEast * fraction) / CellMeters);
                    long y = (long)Math.Floor((north + pointNorth * fraction) / CellMeters);
                    int bit = ((int)(x - originX) << 11) | (int)(y - originY);
                    if ((grid[bit >> 6] & (1UL << (bit & 63))) == 0) { continue; }
                    long key = Pack(x, y);
                    var cell = _cells[key];
                    double hitEast = cell.SumEast / cell.Points - east, hitNorth = cell.SumNorth / cell.Points - north;
                    if (pointNorth * hitNorth + pointEast * hitEast <
                        cosHorizontal * Math.Sqrt(Squared(hitEast, hitNorth))) { continue; }
                    double rayUp = up - pointDown * fraction;
                    if (rayUp <= cell.Up && rayUp >= cell.Ground)
                    {
                        grid[bit >> 6] &= ~(1UL << (bit & 63)); // One miss for each scan.
                        passed.Add(key);
                    }
                }
            }
            foreach (long key in passed)
            {
                var cell = _cells[key];
                if (++cell.Misses == 1) { cell.FirstMiss = now; }
                if (cell.Misses >= ClearScans && now - cell.FirstMiss >= ClearSpanSeconds) { _cells.Remove(key); }
            }
        }

        // Room for a scan of count hits in a full memory: first unconfirmed hits that did not confirm in time, then the
        // farthest tenth of the cells from the aircraft. A new obstacle near the aircraft matters more than an old one
        // far away; ArduPilot gets cells within DepthObstacles.MaximumRangeMeters only.
        // ponytail: sorts every cell when full (tens of ms, about once per 10,000 new cells); keep a distance index if
        // that shows in the frame time.
        private void MakeRoom(double east, double north, double now, int count)
        {
            Forget(now);
            int excess = _cells.Count + count - MaximumCells;
            if (excess <= 0) { return; }
            var far = _cells.OrderByDescending(pair => Squared(pair.Value.SumEast / pair.Value.Points - east,
                    pair.Value.SumNorth / pair.Value.Points - north))
                .Take(Math.Max(excess, MaximumCells / 10)).Select(pair => pair.Key).ToList();
            foreach (long key in far) { _cells.Remove(key); }
        }

        private static double Squared(double east, double north) => east * east + north * north;

        // Unconfirmed hits that did not confirm in time; confirmed cells stay for the map.
        private void Forget(double now)
        {
            var old = _cells.Where(pair => double.IsNegativeInfinity(pair.Value.Confirmed) &&
                (pair.Value.Hits.Count == 0 || now - pair.Value.Hits[pair.Value.Hits.Count - 1].Seconds > ConfirmSeconds))
                .Select(pair => pair.Key).ToList();
            foreach (long key in old) { _cells.Remove(key); }
        }

        // Confirmed obstacle cells (mean hit east, north, up of the highest hit, ground), within the memory time.
        internal List<double[]> Obstacles(double nowSeconds) => Mapped(nowSeconds).Where(cell => cell[4] == 1).ToList();

        // As Obstacles, only within radius metres (horizontal) of (east, north), with each cell's age: (mean hit east,
        // north, top, ground, seconds since its last confirmation). Read-only; for the video overlay.
        internal List<double[]> ObstaclesWithAge(double east, double north, double radius, double nowSeconds)
        {
            var result = new List<double[]>();
            foreach (var cell in _cells.Values)
            {
                double age = nowSeconds - cell.Confirmed;
                if (!(age <= MemorySeconds)) { continue; }
                double cellEast = cell.SumEast / cell.Points, cellNorth = cell.SumNorth / cell.Points;
                if (Squared(cellEast - east, cellNorth - north) > radius * radius) { continue; }
                result.Add(new[] { cellEast, cellNorth, cell.Up, cell.Ground, age });
            }
            return result;
        }

        // Every cell ever confirmed, for the map: (mean hit east, north, top, ground, 1 when within the memory time
        // else 0).
        internal List<double[]> Mapped(double nowSeconds)
        {
            var result = new List<double[]>();
            foreach (var pair in _cells)
            {
                if (double.IsNegativeInfinity(pair.Value.Confirmed)) { continue; }
                var cell = pair.Value;
                result.Add(new[] { cell.SumEast / cell.Points, cell.SumNorth / cell.Points, cell.Up, cell.Ground,
                    nowSeconds - cell.Confirmed <= MemorySeconds ? 1 : 0 });
            }
            return result;
        }

        // Confirmed obstacles near the aircraft as relative (north, east) metres. A cell counts when its top is no
        // more than below metres under the aircraft: a column taller than the aircraft still blocks it.
        internal List<double[]> Near(double east, double north, double up, double radius, double below,
            double nowSeconds)
        {
            var near = new List<double[]>();
            foreach (var cell in _cells.Values)
            {
                if (nowSeconds - cell.Confirmed > MemorySeconds || cell.Up < up - below) { continue; }
                double cellEast = cell.SumEast / cell.Points, cellNorth = cell.SumNorth / cell.Points;
                if (Math.Abs(cellEast - east) <= radius && Math.Abs(cellNorth - north) <= radius)
                { near.Add(new[] { cellNorth - north, cellEast - east }); }
            }
            return near;
        }

        // Level (forward, right) metres from the aircraft to the nearest obstacle in each 5-degree bearing bin, nearest
        // first, for OBSTACLE_DISTANCE_3D. Each point keeps its own bearing. One point per bin covers every direction
        // and stays under ArduPilot's default OA_DB_QUEUE_SIZE (80): 72 points at most.
        // debt: up to 72 points per batch, about 15 kB/s at 5 Hz; revisit when depth must run over a telemetry radio;
        // then send only cells that changed, or fewer batches.
        internal static List<float[]> Points(List<double[]> near, double aircraftHeadingDegrees, double minimum,
            double maximum)
        {
            var nearest = new Dictionary<int, float[]>();
            foreach (var cell in near)
            {
                double horizontal = Math.Sqrt(cell[0] * cell[0] + cell[1] * cell[1]);
                if (horizontal > maximum) { continue; }
                double bearing = Math.Atan2(cell[1], cell[0]) - aircraftHeadingDegrees * Radians;
                double range = Math.Max(minimum, horizontal);
                int bin = Bin(bearing);
                if (nearest.TryGetValue(bin, out var kept) && Range(kept) <= range) { continue; }
                nearest[bin] = new[] { (float)(range * Math.Cos(bearing)), (float)(range * Math.Sin(bearing)) };
            }
            return nearest.Values.OrderBy(Range).ToList();
        }

        internal static double Range(float[] point) => Math.Sqrt(point[0] * point[0] + point[1] * point[1]);

        // The 5-degree bearing bin of a bearing from the nose (radians), or of a level (forward, right) point.
        private static int Bin(double bearing) =>
            (int)Math.Round(((bearing / Radians % 360) + 360) % 360 / DepthObstacleScan.SectorDegrees) %
            DepthObstacleScan.Sectors;

        internal static int Bin(float[] level) => Bin(Math.Atan2(level[1], level[0]));

        // A level (forward, right) point as body FRD (forward, right, down) metres at the aircraft's height.
        // ArduPilot rotates each point by the full attitude and BendyRuler measures margins in 3D, so a point sent
        // with down = 0 would sit below the path while the aircraft pitches forward.
        internal static float[] Body(float[] level, BodyAttitude attitude)
        {
            double roll = attitude.RollDegrees * Radians, pitch = attitude.PitchDegrees * Radians;
            double cr = Math.Cos(roll), sr = Math.Sin(roll), cp = Math.Cos(pitch), sp = Math.Sin(pitch);
            return new[] { (float)(cp * level[0]), (float)(cr * level[1] + sr * sp * level[0]),
                (float)(-sr * level[1] + cr * sp * level[0]) };
        }

        // ASCII PLY of the mean hit of each cell from Mapped: x east, y north, z up (top), metres from HOME.
        internal static string Ply(List<double[]> cells)
        {
            var text = new StringBuilder();
            text.Append("ply\nformat ascii 1.0\ncomment NOMAD obstacles, ENU metres from HOME, 1 m cells\n");
            text.Append("element vertex ").Append(cells.Count).Append('\n');
            text.Append("property float x\nproperty float y\nproperty float z\nend_header\n");
            foreach (var cell in cells)
            {
                text.Append(cell[0].ToString("0.###", CultureInfo.InvariantCulture)).Append(' ')
                    .Append(cell[1].ToString("0.###", CultureInfo.InvariantCulture)).Append(' ')
                    .Append(cell[2].ToString("0.###", CultureInfo.InvariantCulture)).Append('\n');
            }
            return text.ToString();
        }

        // 1 m cells, 32 bits per axis: +/-2 billion cells, more than the way round the Earth. So HOME can be at any
        // distance. The flat-earth frame is scaled at HOME: 10 km north of it, distances near the aircraft are 0.2 %
        // off (at 45 degrees of latitude), 5 cm over 30 m.
        private static long Key(double east, double north) =>
            Pack((long)Math.Floor(east / CellMeters), (long)Math.Floor(north / CellMeters));

        internal static long Pack(long x, long y) => ((x + (1L << 31)) << 32) | ((y + (1L << 31)) & 0xFFFFFFFFL);

        internal static void Unpack(long key, out long x, out long y)
        {
            x = (long)((ulong)key >> 32) - (1L << 31);
            y = (key & 0xFFFFFFFFL) - (1L << 31);
        }
    }
}
