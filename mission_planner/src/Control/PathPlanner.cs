// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Linq;

namespace NOMAD.MissionPlanner
{
    // Local path planner for fly follow, replanned with every setpoint (10 Hz). A* on a 0.5 m grid of +/-30 m around
    // the aircraft, from the confirmed obstacle cells (ObstacleMemory.Near). A cell nearer than ClearanceMeters to an
    // obstacle point is blocked; cells up to ComfortMeters cost more, so the path keeps to the middle of a gap.
    // Only cells inside the camera view wedge are open: the aircraft never plans into space the camera has not seen.
    // The path ends at the goal or, for a goal outside the grid, at the grid edge plus the straight rest.
    // A clear straight line keeps the follow law's command unchanged; otherwise the aircraft flies toward the
    // path point LookaheadSeconds ahead (pure pursuit) at the follow law's speed, slower before a turn. Leaving the
    // aircraft against its present velocity costs more, so a replan does not flip between two equal gaps.
    // Last, the stop rule: a command is sent only if the aircraft can still stop clear of every mapped obstacle
    // point after it, for any response in the envelope (Fastest, Fast, Slow, Slowest). The rollout assumes NOMAD
    // may send nothing more: ArduCopter then flies this command for GUID_TIMEOUT. With fixed points and the planner's
    // own response, the aircraft then always keeps a stop (to 0.017 m in the benchmark). Inside ClearanceMeters of a
    // point seen late, the aircraft first moves straight away from it; that move checks mapped points only.
    // ponytail: replans from scratch and rolls out 4 responses at 0.01 s for each candidate (2 to 4 ms mean, 14 ms
    // worst in the forest benchmark, against 100 ms a setpoint); keep the previous search only if profiling shows a
    // need.
    internal static class PathPlanner
    {
        internal const double CellMeters = .5, RadiusMeters = 30, ClearanceMeters = 1, ComfortMeters = 3;
        // The oldest position report that a plan uses, link delay included (docs/video.md). An older one gives a hold
        // until the next report.
        internal const double MaximumPositionAge = .65;
        // The later the reports, the later the aircraft turns away from a trunk that comes into view. At 5 m/s with
        // reports 0.4 s to 0.6 s old, the benchmark hit trunks. With this limit it hit none (docs/video.md).
        internal static double SpeedLimit(double ageSeconds) => ageSeconds <= .35 ? 1.75 / Math.Max(ageSeconds, .01) :
            Math.Max(2, 5 - 10 * (ageSeconds - .35));
        internal const double SmoothMeters = 1.5, GoalToleranceMeters = 2;
        internal const double LookaheadSeconds = 1, MinimumLookaheadMeters = 2;
        // Lateral acceleration for a turn ahead: speed <= sqrt(TurnAcceleration * turn radius).
        internal const double TurnAcceleration = 2;
        internal const double MomentumMeters = 3, EscapeMeters = .1, EscapeSpeed = 1;
        // One setpoint lasts CommandSeconds (TargetFollowController sends at 10 Hz).
        internal const double CommandSeconds = .1;
        // ArduCopter 4.6 SITL GUIDED velocity (2026-12-10, scripts in docs/video.md): 140 stops from random 10 Hz
        // setpoints (turns of up to 120 degrees, brakes, full speed), four runs. Fast and Slow bound them: each logged
        // stop stayed within 0.36 m of the segment between their rollouts (0.34 m in the run held out of the fit).
        // A command must leave a stop for every response between them: a stop that is safe for the fast one can be
        // too late for the slow one, and a turn that is safe for the slow one can cut nearer for the fast one.
        // Straight stops: SITL 3.1 m from 3 m/s and 7.1 m from 5 m/s; Slow 3.4 m and 7.4 m.
        internal static readonly VelocityResponse Fast = new VelocityResponse(.04, .28, 4.6, 6.6);
        internal static readonly VelocityResponse Slow = new VelocityResponse(.28, .48, 2.7, 5.6);
        // Margins past SITL for a real aircraft (wind, mass, tuning): in the benchmark, aircraft out to these bounds and
        // past them (no delay at 7.5 m/s^2; 0.5 s delay at 1.8 m/s^2) did not collide, and the mean time grew 0.1 s.
        internal static readonly VelocityResponse Fastest = new VelocityResponse(0, .2, 6, 9);
        internal static readonly VelocityResponse Slowest = new VelocityResponse(.4, .6, 2.2, 4);
        // Fastest to slowest: the stop rule checks the segments between neighbours.
        private static readonly VelocityResponse[] Envelope = { Fastest, Fast, Slow, Slowest };
        private const double ComfortWeight = 2, Radians = Math.PI / 180, RolloutStep = .01;
        private const int Half = (int)(RadiusMeters / CellMeters), Size = 2 * Half + 1;
        // Grid buffers, cleared and reused: each double grid is 117 kB, above the 85 kB large object heap threshold,
        // and a blocked line runs the search at 10 Hz. One set per thread, so concurrent callers never share one.
        [ThreadStatic] private static double[] _distance, _cost;
        [ThreadStatic] private static int[] _parent;

        // north, east: the follow law's velocity after the view limit. goalNorth, goalEast: where it leads, metres
        // from the aircraft. motion: the aircraft's present velocity and acceleration and the previous setpoint,
        // which it still follows for its delay. near: obstacle points as
        // (north, east) metres from the aircraft. The aircraft is where it is now: its report plus the reported
        // velocity for the age of the report. The stop rule alone starts at the report, because its rollout flies that
        // time with the setpoints sent before. Returns false (and a hold) when no path leaves the aircraft (also
        // when it is within GoalToleranceMeters of a goal that it cannot see) or an input is not finite.
        // path: (north, east) metres from the aircraft, first point (0, 0).
        internal static bool Plan(double north, double east, double goalNorth, double goalEast, AircraftMotion motion,
            IList<double[]> near, double cameraHeadingDegrees, double halfViewDegrees, out double plannedNorth,
            out double plannedEast, out List<double[]> path)
        {
            plannedNorth = plannedEast = 0; path = null;
            if (!Finite(north, east, goalNorth, goalEast, motion.VelocityNorth, motion.VelocityEast,
                motion.AccelerationNorth, motion.AccelerationEast, cameraHeadingDegrees, halfViewDegrees) ||
                !(motion.HoldSeconds >= CommandSeconds && motion.HoldSeconds <= 30) ||
                !(motion.SampleAgeSeconds >= 0 && motion.SampleAgeSeconds <= 1) ||
                motion.Sent == null || motion.Sent.Any(sent => sent == null || sent.Length < 3 ||
                !Finite(sent[0], sent[1], sent[2])) || near != null && near.Any(point => point == null ||
                point.Length < 2 || !Finite(point[0], point[1]))) { return false; }
            double speed = Math.Sqrt(north * north + east * east), limit = SpeedLimit(motion.SampleAgeSeconds);
            if (speed > limit) { north *= limit / speed; east *= limit / speed; speed = limit; }
            plannedNorth = north; plannedEast = east;
            path = new List<double[]> { new[] { 0.0, 0.0 }, new[] { goalNorth, goalEast } };
            if (speed < .05) { return true; }
            if (Away(near, out double awayNorth, out double awayEast))
            {
                plannedNorth = awayNorth * EscapeSpeed; plannedEast = awayEast * EscapeSpeed;
                path = new List<double[]> { new[] { 0.0, 0.0 }, new[] { awayNorth * ClearanceMeters,
                    awayEast * ClearanceMeters } };
            }
            else if (!Sight(near, 0, 0, goalNorth, goalEast))
            {
                var cells = Search(Distances(near), goalNorth, goalEast, motion.VelocityNorth, motion.VelocityEast,
                    cameraHeadingDegrees, halfViewDegrees);
                // One cell: the aircraft is already within GoalToleranceMeters and cannot see the goal; it holds.
                if (cells == null || cells.Count < 2) { plannedNorth = plannedEast = 0; path = null; return false; }
                path = Smooth(near, cells);
                if (!InGrid(goalNorth, goalEast)) { path.Add(new[] { goalNorth, goalEast }); }
                Pursue(near, path, Math.Min(speed, TurnSpeed(path, speed)), out plannedNorth, out plannedEast);
            }
            double scale = SafeScale(FromReport(near, motion), motion, plannedNorth, plannedEast);
            plannedNorth *= scale; plannedEast *= scale;
            return true;
        }

        // Obstacle points around the present place of the aircraft, as metres from its position report.
        internal static IList<double[]> FromReport(IList<double[]> near, AircraftMotion motion) =>
            near == null || motion.SampleAgeSeconds == 0 ? near : near.Select(point => new[] {
                point[0] + motion.VelocityNorth * motion.SampleAgeSeconds,
                point[1] + motion.VelocityEast * motion.SampleAgeSeconds }).ToList();

        // The largest of 1, 3/4, 1/2, 1/4 of the command after which the aircraft can still stop without coming nearer
        // than ClearanceMeters to an obstacle point (or nearer than it already is); else 0, a stop now.
        private static double SafeScale(IList<double[]> near, AircraftMotion motion, double north, double east)
        {
            for (double scale = 1; scale > 0; scale -= .25)
            {
                if (CanStop(near, motion, north * scale, east * scale)) { return scale; }
            }
            return 0;
        }

        // True when the aircraft can stop clear after this command, for any response in the Envelope. near: metres from
        // the position report. It must be true for each age that the report can have, in steps of one command: they give
        // different setpoints that the aircraft did not fly yet.
        internal static bool CanStop(IList<double[]> near, AircraftMotion motion, double north, double east)
        {
            int steps = motion.AgeErrorSeconds < CommandSeconds / 5 ? 0 :
                (int)Math.Ceiling(motion.AgeErrorSeconds / CommandSeconds - 1e-6);
            for (int step = 0; step <= steps; step++)
            {
                var younger = step == 0 ? motion : motion.Younger(motion.AgeErrorSeconds * step / steps);
                if (!CanStop(near, younger, north, east, Envelope)) { return false; }
            }
            return true;
        }

        internal static bool CanStop(IList<double[]> near, AircraftMotion motion, double north, double east,
            VelocityResponse response) => CanStop(near, motion, north, east, new[] { response, response });

        // Rollout of the responses in lockstep: the setpoints already sent for each delay, this command for up to
        // HoldSeconds, then a stop. Each obstacle point must keep the clearance from each segment between two
        // neighbouring responses' positions, so a response between them passes too.
        private static bool CanStop(IList<double[]> near, AircraftMotion motion, double north, double east,
            VelocityResponse[] chain)
        {
            var states = chain.Select(response => new Rollout(motion, response, north, east)).ToArray();
            var slowest = chain[chain.Length - 1];
            // The aircraft still flies the setpoints on their way: a stop command can follow a fast one.
            double commanded = motion.Sent.Select(sent => Math.Sqrt(sent[1] * sent[1] + sent[2] * sent[2]))
                .Concat(new[] { Math.Sqrt(north * north + east * east) }).Max();
            double speed = Math.Sqrt(motion.VelocityNorth * motion.VelocityNorth +
                motion.VelocityEast * motion.VelocityEast) + commanded;
            double reach = slowest.StopMeters(speed) + ClearanceMeters +
                speed * (slowest.DelaySeconds + motion.SampleAgeSeconds + motion.HoldSeconds);
            // An aircraft already nearer than ClearanceMeters may leave: its line out may dip EscapeMeters (a grid
            // step of Search) below the present nearest range, if it stops farther away than it started.
            double floor = ClearanceMeters;
            var close = new List<double[]>();
            foreach (var point in near ?? Array.Empty<double[]>())
            {
                double range = Math.Sqrt(point[0] * point[0] + point[1] * point[1]);
                floor = Math.Min(floor, range);
                if (range <= reach) { close.Add(point); }
            }
            double start = floor;
            if (start < ClearanceMeters) { floor = Math.Max(0, start - EscapeMeters); }
            double end = slowest.DelaySeconds + motion.SampleAgeSeconds + motion.HoldSeconds +
                VelocityResponse.MaximumStopSeconds;
            for (double time = 0; time < end && !states.All(state => state.Stopped); time += RolloutStep)
            {
                foreach (var state in states) { state.Step(time); }
                foreach (var point in close)
                {
                    for (int index = 1; index < states.Length; index++)
                    {
                        var from = states[index - 1]; var to = states[index];
                        if (SegmentDistance(point, from.North, from.East, to.North, to.East) < floor) { return false; }
                    }
                }
            }
            return start >= ClearanceMeters || states.All(state => Nearest(close, state.North, state.East) > start);
        }

        private static double SegmentDistance(double[] point, double fromNorth, double fromEast, double toNorth,
            double toEast)
        {
            double dn = toNorth - fromNorth, de = toEast - fromEast, length = dn * dn + de * de;
            double along = length < 1e-12 ? 0 :
                Math.Max(0, Math.Min(1, ((point[0] - fromNorth) * dn + (point[1] - fromEast) * de) / length));
            double n = point[0] - fromNorth - along * dn, e = point[1] - fromEast - along * de;
            return Math.Sqrt(n * n + e * e);
        }

        // One response's rollout from the aircraft's present motion.
        private sealed class Rollout
        {
            private readonly AircraftMotion _motion;
            private readonly VelocityResponse _response;
            private readonly double _commandNorth, _commandEast;
            private double _vn, _ve, _an, _ae;
            internal double North { get; private set; }
            internal double East { get; private set; }
            internal bool Stopped { get; private set; }

            internal Rollout(AircraftMotion motion, VelocityResponse response, double north, double east)
            {
                _motion = motion; _response = response; _commandNorth = north; _commandEast = east;
                _vn = motion.VelocityNorth; _ve = motion.VelocityEast;
                _an = motion.AccelerationNorth; _ae = motion.AccelerationEast;
            }

            internal void Step(double time)
            {
                // The state is SampleAgeSeconds old; this command acts after the delay, for up to HoldSeconds.
                double delay = _response.DelaySeconds + _motion.SampleAgeSeconds, stopAt = delay + _motion.HoldSeconds;
                var target = time >= stopAt ? new[] { 0.0, 0.0 } : time >= delay ?
                    new[] { _commandNorth, _commandEast } : _motion.Applied(delay - time);
                _response.Step(target[0], target[1], RolloutStep, ref _vn, ref _ve, ref _an, ref _ae);
                North += _vn * RolloutStep; East += _ve * RolloutStep;
                Stopped = time >= stopAt && _vn * _vn + _ve * _ve < .0025 && _an * _an + _ae * _ae < .0025;
            }
        }

        // Inside ClearanceMeters of obstacle points (a point seen late), the aircraft first leaves straight away from
        // them, each weighted by how far inside it is. A path along a trunk would not open the range in one setpoint.
        private static bool Away(IList<double[]> near, out double north, out double east)
        {
            north = east = 0;
            foreach (var point in near ?? Array.Empty<double[]>())
            {
                double range = Math.Sqrt(point[0] * point[0] + point[1] * point[1]);
                if (range >= ClearanceMeters || range < 1e-6) { continue; }
                north -= point[0] / range * (ClearanceMeters - range);
                east -= point[1] / range * (ClearanceMeters - range);
            }
            double length = Math.Sqrt(north * north + east * east);
            if (length < 1e-6) { return false; }
            north /= length; east /= length;
            return true;
        }

        private static double Nearest(List<double[]> points, double north, double east)
        {
            double nearest = double.PositiveInfinity;
            foreach (var point in points)
            { nearest = Math.Min(nearest, Length(point, new[] { north, east })); }
            return nearest;
        }

        // Distance from each grid cell to the nearest obstacle point, up to ComfortMeters (else infinity).
        private static double[] Distances(IList<double[]> near)
        {
            var distance = _distance ?? (_distance = new double[Size * Size]);
            for (int index = 0; index < distance.Length; index++) { distance[index] = double.PositiveInfinity; }
            int reach = (int)Math.Ceiling(ComfortMeters / CellMeters);
            foreach (var point in near ?? Array.Empty<double[]>())
            {
                int row = Index(point[0]), column = Index(point[1]);
                for (int r = Math.Max(0, row - reach); r <= Math.Min(Size - 1, row + reach); r++)
                {
                    for (int c = Math.Max(0, column - reach); c <= Math.Min(Size - 1, column + reach); c++)
                    {
                        double dn = Meters(r) - point[0], de = Meters(c) - point[1], squared = dn * dn + de * de;
                        if (squared < distance[r * Size + c]) { distance[r * Size + c] = squared; }
                    }
                }
            }
            for (int index = 0; index < distance.Length; index++) { distance[index] = Math.Sqrt(distance[index]); }
            return distance;
        }

        // A* from the aircraft cell. A blocked cell is entered only to move away from its obstacle, so an aircraft
        // already too near can still leave. Within MomentumMeters, a step that leaves against the present velocity
        // costs up to (1 + speed) times more. Returns the cells from start to exit, or null.
        private static List<int> Search(double[] distance, double goalNorth, double goalEast, double velocityNorth,
            double velocityEast, double heading, double halfView)
        {
            double speed = Math.Sqrt(velocityNorth * velocityNorth + velocityEast * velocityEast);
            double viewNorth = Math.Cos(heading * Radians), viewEast = Math.Sin(heading * Radians);
            double viewCos = Math.Cos(Math.Min(180, halfView) * Radians);
            bool inside = InGrid(goalNorth, goalEast);
            int start = Half * Size + Half;
            var cost = _cost ?? (_cost = new double[Size * Size]);
            var parent = _parent ?? (_parent = new int[Size * Size]);
            for (int index = 0; index < cost.Length; index++) { cost[index] = double.PositiveInfinity; }
            var open = new MinHeap(Size * 8);
            cost[start] = 0; open.Push(Distance(start, goalNorth, goalEast), start);
            while (open.Count > 0)
            {
                open.Pop(out double f, out int cell);
                int row = cell / Size, column = cell % Size;
                double h = Distance(cell, goalNorth, goalEast);
                if (f > cost[cell] + h + 1e-9) { continue; } // a stale heap entry
                if (inside ? h <= GoalToleranceMeters : (row == 0 || column == 0 || row == Size - 1 || column == Size - 1))
                { return Trace(parent, start, cell); }
                for (int dr = -1; dr <= 1; dr++)
                {
                    for (int dc = -1; dc <= 1; dc++)
                    {
                        int r = row + dr, c = column + dc, next = r * Size + c;
                        if ((dr == 0 && dc == 0) || r < 0 || c < 0 || r >= Size || c >= Size) { continue; }
                        if (distance[next] < ClearanceMeters && !(distance[next] > distance[cell])) { continue; }
                        double north = Meters(r), east = Meters(c), range = Math.Sqrt(north * north + east * east);
                        // The view wedge; the aircraft's own surroundings (1.5 m) are always open.
                        if (range > 1.5 && north * viewNorth + east * viewEast < range * viewCos) { continue; }
                        double step = CellMeters * (dr != 0 && dc != 0 ? Math.Sqrt(2) : 1) * (1 + Penalty(distance[next]));
                        if (speed > .1 && range > 0 && range <= MomentumMeters)
                        { step *= 1 + (speed - (north * velocityNorth + east * velocityEast) / range) / 2; }
                        if (cost[cell] + step >= cost[next]) { continue; }
                        cost[next] = cost[cell] + step; parent[next] = cell;
                        open.Push(cost[next] + Distance(next, goalNorth, goalEast), next);
                    }
                }
            }
            return null;
        }

        private static double Penalty(double distance) => distance >= ComfortMeters ? 0 :
            ComfortWeight * (ComfortMeters - Math.Max(distance, ClearanceMeters)) / (ComfortMeters - ClearanceMeters);

        private static List<int> Trace(int[] parent, int start, int cell)
        {
            var cells = new List<int> { cell };
            while (cell != start && cells.Count <= parent.Length) { cell = parent[cell]; cells.Add(cell); }
            cells.Reverse();
            return cells;
        }

        // The grid path as straight segments: from each corner, the farthest path cell in sight with SmoothMeters
        // to spare. Grid steps alone would read as turns every cell.
        private static List<double[]> Smooth(IList<double[]> near, List<int> cells)
        {
            var path = new List<double[]> { new[] { 0.0, 0.0 } };
            int anchor = 0;
            for (int index = 1; index < cells.Count; index++)
            {
                if (index + 1 < cells.Count && Sight(near, Meters(cells[anchor] / Size), Meters(cells[anchor] % Size),
                    Meters(cells[index + 1] / Size), Meters(cells[index + 1] % Size), SmoothMeters)) { continue; }
                path.Add(new[] { Meters(cells[index] / Size), Meters(cells[index] % Size) });
                anchor = index;
            }
            return path;
        }

        // Every obstacle point is at least clearance from the straight segment (exact, not on the grid).
        private static bool Sight(IList<double[]> near, double fromNorth, double fromEast, double toNorth, double toEast,
            double clearance = ClearanceMeters)
        {
            double dn = toNorth - fromNorth, de = toEast - fromEast, squared = dn * dn + de * de;
            foreach (var point in near ?? Array.Empty<double[]>())
            {
                double along = squared > 0 ? Math.Max(0, Math.Min(1,
                    ((point[0] - fromNorth) * dn + (point[1] - fromEast) * de) / squared)) : 0;
                double n = point[0] - fromNorth - along * dn, e = point[1] - fromEast - along * de;
                if (n * n + e * e < clearance * clearance) { return false; }
            }
            return true;
        }

        // The point LookaheadSeconds ahead along the path sets the direction, but never past a point whose straight
        // line from the aircraft would cut a corner into the clearance.
        private static void Pursue(IList<double[]> near, List<double[]> path, double speed, out double north,
            out double east)
        {
            double lookahead = Math.Max(MinimumLookaheadMeters, speed * LookaheadSeconds), travelled = 0;
            double[] aim = path[1];
            for (int index = 1; index < path.Count; index++)
            {
                double step = Length(path[index - 1], path[index]);
                double take = Math.Min(1, Math.Max(0, (lookahead - travelled) / step));
                var point = new[] { path[index - 1][0] + (path[index][0] - path[index - 1][0]) * take,
                    path[index - 1][1] + (path[index][1] - path[index - 1][1]) * take };
                if (index > 1 && !Sight(near, 0, 0, point[0], point[1])) { break; }
                aim = point; travelled += step;
                if (take < 1) { break; }
            }
            double range = Math.Sqrt(aim[0] * aim[0] + aim[1] * aim[1]);
            north = range > 0 ? speed * aim[0] / range : 0;
            east = range > 0 ? speed * aim[1] / range : 0;
        }

        // Speed that can still slow to each corner ahead in time. Pure pursuit with a lookahead L cuts a corner of
        // angle a on a radius of about L / (2 sin(a/2)); with L = speed * LookaheadSeconds (at least
        // MinimumLookaheadMeters) the lateral acceleration stays within TurnAcceleration.
        private static double TurnSpeed(List<double[]> path, double speed)
        {
            double limit = speed, travelled = 0;
            for (int index = 1; index + 1 < path.Count; index++)
            {
                travelled += Length(path[index - 1], path[index]);
                if (travelled > speed * speed / (2 * TurnAcceleration) + MinimumLookaheadMeters) { break; }
                double a = Math.Atan2(path[index][1] - path[index - 1][1], path[index][0] - path[index - 1][0]);
                double b = Math.Atan2(path[index + 1][1] - path[index][1], path[index + 1][0] - path[index][0]);
                double half = Math.Sin(Math.Abs(GeoMath.Wrap((b - a) / Radians)) * Radians / 2);
                if (half < 1e-3) { continue; }
                double corner = Math.Max(TurnAcceleration * LookaheadSeconds / (2 * half),
                    Math.Sqrt(TurnAcceleration * MinimumLookaheadMeters / (2 * half)));
                limit = Math.Min(limit, Math.Sqrt(corner * corner + 2 * TurnAcceleration * travelled));
            }
            return Math.Max(1, limit);
        }

        private static bool Finite(params double[] values) => values.All(GeoMath.Finite);

        private static double Length(double[] a, double[] b)
        {
            double dn = b[0] - a[0], de = b[1] - a[1];
            return Math.Sqrt(dn * dn + de * de);
        }
        private static double Meters(int index) => (index - Half) * CellMeters;
        private static int Index(double meters) => (int)Math.Round(meters / CellMeters) + Half;
        private static bool InGrid(double north, double east) =>
            Math.Abs(north) <= RadiusMeters && Math.Abs(east) <= RadiusMeters;
        private static double Distance(int cell, double north, double east)
        {
            double dn = Meters(cell / Size) - north, de = Meters(cell % Size) - east;
            return Math.Sqrt(dn * dn + de * de);
        }

        // Binary min-heap of (priority, cell); .NET Framework has no PriorityQueue.
        private sealed class MinHeap
        {
            private double[] _keys; private int[] _values;
            internal int Count { get; private set; }
            internal MinHeap(int capacity) { _keys = new double[capacity]; _values = new int[capacity]; }

            internal void Push(double key, int value)
            {
                if (Count == _keys.Length) { Array.Resize(ref _keys, Count * 2); Array.Resize(ref _values, Count * 2); }
                int child = Count++;
                while (child > 0)
                {
                    int up = (child - 1) / 2;
                    if (_keys[up] <= key) { break; }
                    _keys[child] = _keys[up]; _values[child] = _values[up]; child = up;
                }
                _keys[child] = key; _values[child] = value;
            }

            internal void Pop(out double key, out int value)
            {
                key = _keys[0]; value = _values[0];
                double lastKey = _keys[--Count]; int lastValue = _values[Count];
                int parent = 0;
                while (true)
                {
                    int child = 2 * parent + 1;
                    if (child >= Count) { break; }
                    if (child + 1 < Count && _keys[child + 1] < _keys[child]) { child++; }
                    if (_keys[child] >= lastKey) { break; }
                    _keys[parent] = _keys[child]; _values[parent] = _values[child]; parent = child;
                }
                _keys[parent] = lastKey; _values[parent] = lastValue;
            }
        }
    }

    // The aircraft's ground velocity (m/s) and acceleration (m/s^2), north and east, and the setpoints sent in the last
    // Slow.DelaySeconds and the one before them: (seconds ago, north, east), oldest first. ArduCopter still flies
    // them in turn. HoldSeconds: how long ArduCopter keeps one setpoint if no other comes (GUID_TIMEOUT, at least
    // CommandSeconds): the stop rule must hold if NOMAD or the link stops after this command. SampleAgeSeconds: the
    // largest age that the velocity and position report can have. AgeErrorSeconds: how much younger it can be.
    internal readonly struct AircraftMotion
    {
        internal double VelocityNorth { get; }
        internal double VelocityEast { get; }
        internal double AccelerationNorth { get; }
        internal double AccelerationEast { get; }
        internal IReadOnlyList<double[]> Sent { get; }
        internal double HoldSeconds { get; }
        internal double SampleAgeSeconds { get; }
        internal double AgeErrorSeconds { get; }

        internal AircraftMotion(double velocityNorth, double velocityEast, double accelerationNorth,
            double accelerationEast, IReadOnlyList<double[]> sent, double holdSeconds, double sampleAgeSeconds,
            double ageErrorSeconds = 0)
        {
            VelocityNorth = velocityNorth; VelocityEast = velocityEast; AccelerationNorth = accelerationNorth;
            AccelerationEast = accelerationEast; Sent = sent; HoldSeconds = holdSeconds;
            SampleAgeSeconds = sampleAgeSeconds; AgeErrorSeconds = ageErrorSeconds;
        }

        internal AircraftMotion Younger(double seconds) => new AircraftMotion(VelocityNorth, VelocityEast, AccelerationNorth,
            AccelerationEast, Sent, HoldSeconds, Math.Max(0, SampleAgeSeconds - seconds));

        // The setpoint the aircraft flies now if it reacts after delaySeconds: the newest one sent at least that long
        // ago. Before any setpoint, a GUIDED copter holds (0, 0).
        internal double[] Applied(double delaySeconds)
        {
            var applied = new[] { 0.0, 0.0 };
            foreach (var sent in Sent)
            {
                if (sent[0] >= delaySeconds - 1e-6) { applied = new[] { sent[1], sent[2] }; }
            }
            return applied;
        }
    }

    // How the aircraft's ground velocity follows a velocity setpoint: the old setpoint for DelaySeconds, then an
    // acceleration toward (setpoint - velocity) / TimeConstantSeconds, at most Acceleration, that changes at most Jerk
    // per second. The planner's rollout and the hardware-free benchmark use it with different values.
    internal sealed class VelocityResponse
    {
        internal const double MaximumStopSeconds = 10;
        internal double DelaySeconds { get; }
        internal double TimeConstantSeconds { get; }
        internal double Acceleration { get; }
        internal double Jerk { get; }

        internal VelocityResponse(double delaySeconds, double timeConstantSeconds, double acceleration, double jerk)
        {
            DelaySeconds = delaySeconds; TimeConstantSeconds = timeConstantSeconds; Acceleration = acceleration;
            Jerk = jerk;
        }

        internal void Step(double targetNorth, double targetEast, double seconds, ref double vn, ref double ve,
            ref double an, ref double ae)
        {
            double wantNorth = (targetNorth - vn) / TimeConstantSeconds;
            double wantEast = (targetEast - ve) / TimeConstantSeconds;
            double want = Math.Sqrt(wantNorth * wantNorth + wantEast * wantEast);
            if (want > Acceleration) { wantNorth *= Acceleration / want; wantEast *= Acceleration / want; }
            double dn = wantNorth - an, de = wantEast - ae, change = Math.Sqrt(dn * dn + de * de);
            if (change > Jerk * seconds) { dn *= Jerk * seconds / change; de *= Jerk * seconds / change; }
            an += dn; ae += de; vn += an * seconds; ve += ae * seconds;
        }

        // Distance to stop from speed in a straight line, after the delay.
        internal double StopMeters(double speed)
        {
            double vn = speed, ve = 0, an = 0, ae = 0, meters = 0;
            for (double time = 0; time < MaximumStopSeconds && vn > .01; time += .01)
            {
                Step(0, 0, .01, ref vn, ref ve, ref an, ref ae);
                meters += Math.Max(0, vn) * .01;
            }
            return meters;
        }
    }
}
