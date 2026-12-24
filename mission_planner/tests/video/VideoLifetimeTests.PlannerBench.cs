// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using NOMAD.MissionPlanner;

// Closed-loop fly follow through seeded trunk corridors, hardware-free. A synthetic depth camera (90-degree view,
// 4 Hz, 40 m, occlusion, exact or biased depth, 0.3 or 0.5 s late) feeds the real ObstacleMemory; the real follow
// law, view limit and PathPlanner command an aircraft: a velocity response model (ModelAircraft), or ArduCopter SITL
// through scripts/simulation/follow_planner_sitl.py (SitlAircraft). The target stands 90 m north.
// Before PathPlanner (TargetFollowLaw.Steer, 2026-12-10, 30 seeds, exact depth): 0 of 60 reached with its 3.5 m
// clearance (it held about 2 m from HOME); 12 of 60 with 16 collisions at 1 m. Results are in docs/video.md.
// The oracle is the shortest path on the true trunks at a given surface clearance: no planner can be shorter.
// This does not model ArduPilot simple avoidance, wind or pose error; flight tests remain the qualifier.
internal static partial class VideoLifetimeTests
{
    private const double BenchStep = .05, BenchCommand = .1, BenchScan = .25, BenchLatency = .3;
    // Age of the frame that gives each command its camera pose: the oldest one that the controllers accept
    // (TargetFollowController.MaximumSampleAge, PlannedGoToController.MaximumFrameAge). Its camera delay, link and
    // decoder are the same as those of the depth frames, so the pose is never the present one.
    private const double BenchFrame = .5;
    // GUID_TIMEOUT the benchmark assumes (the ArduCopter default is 3 s).
    private const double BenchHold = .5;
    // Aircraft: the SITL fit and the slow bound the planner assumes, and ones outside them: faster, and slower still.
    internal static readonly VelocityResponse MiddleAircraft = new VelocityResponse(.16, .38, 3.65, 6.1);
    internal static readonly VelocityResponse FasterAircraft = new VelocityResponse(0, .15, 7.5, 12);
    internal static readonly VelocityResponse SlowerAircraft = new VelocityResponse(.5, .7, 1.8, 3.2);
    private const double BenchTargetNorth = 90, BenchStandoff = 10, BenchSpeed = 5, BenchView = 90;
    private const double BenchRadius = .35, BenchTimeout = 120, BenchWallEast = 16.5, BenchMinimumClearance = .45;
    private const double EarthRadius = 6378137, Degrees = 180 / Math.PI;

    internal sealed class BenchRun
    {
        internal bool Reached;
        internal int Collisions;
        internal double Clearance = 99, Seconds, Length, PlanTicks, PlanMaxTicks;
        internal int Plans, Held;
        // Setpoints after which the aircraft could not stop clear of the map: with a point new since the last
        // setpoint (seen late), or with the previous map too (the rollout did not match the aircraft).
        internal int SeenLate, ModelBreaks;
    }

    // wildlife.forest: one trunk always on the straight line, the rest seeded at least 3 m apart in a 30 m corridor.
    internal static List<double[]> BenchForest(int seed, bool walled)
    {
        var random = new Random(seed);
        var trees = new List<double[]> { new[] { 40.0, 0.0, .5 } };
        for (int attempt = 0; attempt < 4000; attempt++)
        {
            double north = 12 + 56 * random.NextDouble(), east = -15 + 30 * random.NextDouble();
            double radius = .2 + .3 * random.NextDouble();
            if (trees.All(t => Math.Sqrt(Math.Pow(north - t[0], 2) + Math.Pow(east - t[1], 2)) > radius + t[2] + 3))
            { trees.Add(new[] { north, east, radius }); }
        }
        if (!walled) { return trees; }
        for (int north = -15; north <= 95; north++)
        {
            trees.Add(new[] { (double)north, -BenchWallEast, .5 }); trees.Add(new[] { (double)north, BenchWallEast, .5 });
        }
        for (int east = -16; east <= 16; east++) { trees.Add(new[] { -15.0, east, .5 }); }
        return trees;
    }

    private static double Surface(List<double[]> trees, double north, double east) =>
        trees.Count == 0 ? 99 : trees.Min(t => Math.Sqrt(Math.Pow(north - t[0], 2) + Math.Pow(east - t[1], 2)) - t[2]);

    private static void BenchLatLon(double north, double east, out double latitude, out double longitude)
    {
        latitude = MapHomeLatitude + north / EarthRadius * Degrees;
        longitude = MapHomeLongitude + east / (EarthRadius * Math.Cos(MapHomeLatitude / Degrees)) * Degrees;
    }

    // What the camera sees from (north, east) facing heading: the nearest trunk per 1-degree ray, as points 2 m
    // above, level with and 2 m below the camera; a ray with no trunk ends on the ground at 40 m. With error, a trunk
    // range reads as the Gazebo tier 2 depth did on upright trunks (2026-12-02): -20% at 6 m to +15% at 28 m, plus
    // 5% noise per ray.
    private static DepthObstacleScan BenchScanFrom(List<double[]> trees, double north, double east, double heading,
        Random error = null)
    {
        var points = new List<double[]>();
        for (double offset = -BenchView / 2; offset <= BenchView / 2; offset += 1)
        {
            double angle = (heading + offset) / Degrees, dn = Math.Cos(angle), de = Math.Sin(angle);
            double nearest = DepthObstacles.MaximumRangeMeters;
            foreach (var t in trees)
            {
                double ox = t[0] - north, oy = t[1] - east, along = ox * dn + oy * de;
                double miss = ox * ox + oy * oy - along * along;
                if (along <= 0 || miss > t[2] * t[2]) { continue; }
                nearest = Math.Min(nearest, along - Math.Sqrt(t[2] * t[2] - miss));
            }
            if (nearest >= DepthObstacles.MaximumRangeMeters) { points.Add(new[] { 40 * dn, 40 * de, 10.0 }); continue; }
            if (error != null)
            {
                double bias = Math.Max(-.2, Math.Min(.15, -.2 + (nearest - 6) * .35 / 22));
                double noise = Math.Sqrt(-2 * Math.Log(1 - error.NextDouble())) * Math.Cos(2 * Math.PI * error.NextDouble());
                nearest *= 1 + bias + .05 * noise;
            }
            foreach (double down in new[] { -2.0, 0, 2 }) { points.Add(new[] { nearest * dn, nearest * de, down }); }
        }
        return PointScan(points);
    }

    // The stop rule alone: fixed obstacle points, one response for the rollout and the aircraft, true acceleration.
    // Every setpoint is the largest of 1, 3/4, 1/2, 1/4, 0 of a 5 m/s run at a trunk that still leaves a stop;
    // after it, a stop must still be possible. Returns the deepest break below ClearanceMeters (0: none).
    internal static double StopRuleBreak(VelocityResponse response, double headingDegrees)
    {
        var near = new List<double[]>();
        for (double bearing = 0; bearing < 360; bearing += 20)
        {
            near.Add(new[] { 12 + .3 * Math.Cos(bearing * Math.PI / 180), .3 * Math.Sin(bearing * Math.PI / 180) });
        }
        double north = 0, east = 0, vn = 0, ve = 0, an = 0, ae = 0, deepest = 0;
        var sent = new List<(double Seconds, double North, double East)> { (double.NegativeInfinity, 0, 0) };
        double cn = 5 * Math.Cos(headingDegrees * Math.PI / 180), ce = 5 * Math.Sin(headingDegrees * Math.PI / 180);
        for (double time = 0; time < 12; time += BenchStep)
        {
            if (Math.Abs(time / BenchCommand - Math.Round(time / BenchCommand)) < 1e-6)
            {
                var relative = near.Select(point => new[] { point[0] - north, point[1] - east }).ToList();
                var motion = new AircraftMotion(vn, ve, an, ae, sent.Where(command => time - command.Seconds < 2)
                    .Select(command => new[] { time - command.Seconds, command.North, command.East }).ToList(),
                    PathPlanner.CommandSeconds, 0);
                if (!PathPlanner.CanStop(relative, motion, 0, 0, response))
                {
                    deepest = Math.Max(deepest, PathPlanner.ClearanceMeters - relative.Min(point =>
                        Math.Sqrt(point[0] * point[0] + point[1] * point[1])));
                }
                double scale = 1;
                while (scale > 0 && !PathPlanner.CanStop(relative, motion, cn * scale, ce * scale, response))
                { scale -= .25; }
                sent.Add((time, cn * Math.Max(0, scale), ce * Math.Max(0, scale)));
            }
            for (int sub = 0; sub < 5; sub++)
            {
                double at = time + sub * BenchStep / 5;
                var applied = sent.Last(command => command.Seconds + response.DelaySeconds <= at + 1e-9);
                response.Step(applied.North, applied.East, BenchStep / 5, ref vn, ref ve, ref an, ref ae);
                north += vn * BenchStep / 5; east += ve * BenchStep / 5;
            }
        }
        return deepest;
    }

    // The flown aircraft. Each BenchStep it takes the setpoint just sent (or null), moves, and gives its new state.
    internal interface IBenchAircraft
    {
        // ArduCopter GUID_TIMEOUT: how long the aircraft keeps a setpoint when no other comes.
        double HoldSeconds { get; }
        void Advance(double time, double[] setpoint, ref double north, ref double east, ref double vn, ref double ve);
    }

    // A response model that flies the setpoint sent one delay earlier, and stops after HoldSeconds without one.
    internal sealed class ModelAircraft : IBenchAircraft
    {
        private readonly VelocityResponse _response;
        private readonly List<(double Seconds, double North, double East)> _sent =
            new List<(double, double, double)> { (double.NegativeInfinity, 0, 0) };
        private double _an, _ae;
        public double HoldSeconds { get; }
        internal VelocityResponse Response => _response;

        internal ModelAircraft(VelocityResponse response, double holdSeconds)
        { _response = response; HoldSeconds = holdSeconds; }

        public void Advance(double time, double[] setpoint, ref double north, ref double east, ref double vn,
            ref double ve)
        {
            if (setpoint != null) { _sent.Add((time, setpoint[0], setpoint[1])); }
            for (int sub = 0; sub < 5; sub++)
            {
                double at = time + sub * BenchStep / 5;
                var applied = _sent.Last(command => command.Seconds + _response.DelaySeconds <= at + 1e-9);
                bool timedOut = at - applied.Seconds - _response.DelaySeconds > HoldSeconds;
                _response.Step(timedOut ? 0 : applied.North, timedOut ? 0 : applied.East, BenchStep / 5, ref vn, ref ve,
                    ref _an, ref _ae);
                north += vn * BenchStep / 5; east += ve * BenchStep / 5;
            }
        }
    }

    // ArduCopter SITL through scripts/simulation/follow_planner_sitl.py, which reads "SITL> CMD north east" and
    // "SITL> STEP" from this process, keeps real time (BenchStep a step) and answers "STATE north east vn ve" in metres
    // from the start point.
    internal sealed class SitlAircraft : IBenchAircraft
    {
        public double HoldSeconds { get; }
        internal SitlAircraft(double holdSeconds) { HoldSeconds = holdSeconds; }

        public void Advance(double time, double[] setpoint, ref double north, ref double east, ref double vn,
            ref double ve)
        {
            if (setpoint != null)
            {
                Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "SITL> CMD {0:R} {1:R}", setpoint[0],
                    setpoint[1]));
            }
            Console.WriteLine("SITL> STEP");
            string[] state = (Console.ReadLine() ?? "").Split(' ');
            Check(state.Length == 5 && state[0] == "STATE", "The SITL driver must answer STATE");
            north = double.Parse(state[1], CultureInfo.InvariantCulture);
            east = double.Parse(state[2], CultureInfo.InvariantCulture);
            vn = double.Parse(state[3], CultureInfo.InvariantCulture);
            ve = double.Parse(state[4], CultureInfo.InvariantCulture);
        }
    }

    // The telemetry link of the bench, in steps of BenchStep. A report comes each Every seconds and needs Down seconds,
    // and up to Jitter more, to NOMAD. From LateFrom on, Down is LateDown and Up is LateUp. A setpoint needs Up seconds,
    // and AutopilotClock knows a slower way up at most UpKnownSeconds later. Clock: NOMAD
    // knows the autopilot's clock (AutopilotClock), so the age has the delay down and, as its upper bound, the way up.
    // Spike: each 5 s one answer of the clock is this much slower, and AutopilotClock keeps it for 2.5 s.
    // Without it, the age counts from the arrival, as before 2026-12-23.
    internal sealed class BenchLink
    {
        internal double Every = BenchStep, Up, Down, Jitter, LateFrom = double.PositiveInfinity, LateDown, Spike;
        internal double? LateUp;
        internal bool Clock = true;
        private const double UpKnownSeconds = 2;
        internal string Name = "";

        internal double DownAt(double time) => time >= LateFrom ? LateDown : Down;

        internal double UpAt(double time) => time >= LateFrom ? LateUp ?? Up : Up;

        // How old the pose of a frame is at the capture. With the clock, NOMAD takes the reports by the time at which they
        // were made. AutopilotClock.TryMade is wrong by half of the difference of the two ways: with a longer way up, the
        // pose is that of a later moment (negative), and the obstacles are farther away. Without it, the arrival counts.
        internal double PoseLateAt(double time) => Clock ? (DownAt(time) - Up) / 2 : DownAt(time);

        // The step at which the report made at step made arrives.
        private int Arrival(int made) => made + (int)Math.Round((DownAt(made * BenchStep) +
            (Jitter > 0 ? new Random(made).NextDouble() * Jitter : 0)) / BenchStep);

        // The step at which the newest report that has arrived was made.
        internal int Newest(int step)
        {
            int every = Math.Max(1, (int)Math.Round(Every / BenchStep)), made = step / every * every;
            while (made > 0 && Arrival(made) > step) { made -= every; }
            return made;
        }

        internal double KnownAge(int step, int made) => Clock ? (step - made) * BenchStep + UpAt(step * BenchStep - UpKnownSeconds) +
            (step * BenchStep % 5 < 2.5 ? Spike : 0) :
            Math.Max(0, step - Arrival(made)) * BenchStep;

        // The error that AutopilotClock gives with the age: its slowest new answer less the fastest one of 10 s.
        internal double AgeError(int step)
        {
            double time = step * BenchStep, before = UpAt(time - AutopilotClock.SampleSeconds);
            return Clock ? Math.Max(0, UpAt(time - UpKnownSeconds) - before) + (time % 5 < 2.5 ? Spike : 0) : 0;
        }

        public override string ToString() => string.Format(CultureInfo.InvariantCulture,
            "{0,4:0} Hz up {1:0.0} down {2:0.0}{3}{4} {5,-7}", 1 / Every, Up, Down, Jitter > 0 ? "+0.." + Jitter : "",
            (double.IsInfinity(LateFrom) ? "" : ", " + LateDown + (LateUp.HasValue ? ", up " + LateUp : "") + " from " + LateFrom + " s") + (Spike > 0 ? ", spike " + Spike : ""),
            Clock ? "clock" : "arrival");
    }

    // The same follow law, view limit and planner as TargetFollowController.Command. The camera pose comes from a frame
    // that is frame seconds old. link: the telemetry (BenchLink). As in the controller, the aircraft is at the report
    // plus its velocity for its age, a new report gives the acceleration, and an age over the limit gives a hold.
    // stallSeconds: NOMAD sends no setpoint from then on (a stall or a link loss); the run ends when the aircraft stops.
    // scan: seconds between depth scans. Below BenchStep, a step takes more than one scan, all from its one pose and
    // time.
    internal static BenchRun FlyFollowBench(List<double[]> trees, double latency, bool depthError = false,
        IBenchAircraft aircraft = null, double stallSeconds = double.PositiveInfinity, double scan = BenchScan,
        double speed = BenchSpeed, double frame = BenchFrame, BenchLink link = null)
    {
        link = link ?? new BenchLink();
        aircraft = aircraft ?? new ModelAircraft(MiddleAircraft, BenchHold);
        var sent = new List<(double Seconds, double North, double East)> { (double.NegativeInfinity, 0, 0) };
        double seenNorth = 0, seenEast = 0, stalled = double.NaN;
        IList<double[]> previousNear = new List<double[]>();
        bool stoppable = true;
        var run = new BenchRun();
        var map = new ObstacleMemory();
        var epoch = new object();
        var error = depthError ? new Random(trees.Count) : null;
        var pending = new Queue<(double Due, double Captured, double PoseStep, DepthObstacleScan Scan)>();
        BenchLatLon(BenchTargetNorth, 0, out double targetLatitude, out double targetLongitude);
        double north = 0, east = 0, vn = 0, ve = 0, cn = 0, ce = 0, nextCommand = 0, nextScan = 0, time = 0;
        double halfView = BenchView / 2 - 5;
        bool inside = false;
        // The state at each step: north, east, north and east velocity, camera heading. Before the start, the first one.
        var states = new List<double[]>();
        double[] At(double step) => states[Math.Max(0, Math.Min(states.Count - 1, (int)Math.Round(step)))];
        double[] Before(double seconds) => At(states.Count - 1 - Math.Round(seconds / BenchStep));
        int seenReport = -1;
        double an = 0, ae = 0, held = 0;
        // Setpoints on their way up.
        var rising = new Queue<(double Due, double[] Setpoint)>();
        for (; time < BenchTimeout; time += BenchStep)
        {
            double heading = Math.Atan2(-east, BenchTargetNorth - north) * Degrees; // the gimbal holds the target
            states.Add(new[] { north, east, vn, ve, heading });
            BenchLatLon(north, east, out double latitude, out double longitude);
            while (time >= nextScan)
            {
                nextScan += scan;
                pending.Enqueue((time + latency, time, states.Count - 1 - link.PoseLateAt(time) / BenchStep,
                    BenchScanFrom(trees, north, east, heading, error)));
            }
            while (pending.Count > 0 && pending.Peek().Due <= time)
            {
                var due = pending.Dequeue();
                double[] told = At(due.PoseStep);
                BenchLatLon(told[0], told[1], out double toldLatitude, out double toldLongitude);
                var camera = new GroundCameraEstimate(epoch, toldLatitude, toldLongitude, 110, 100, -10, 0, told[4], 1,
                    "bench", 0, MapHomeLatitude, MapHomeLongitude);
                // As the plugin: the map takes the capture time.
                map.Integrate(camera, due.Scan, due.Captured);
            }
            double[] setpoint = null;
            if (time >= stallSeconds)
            {
                if (double.IsNaN(stalled)) { stalled = time; }
                if (time - stalled > aircraft.HoldSeconds + 1 && vn * vn + ve * ve < .01) { break; }
            }
            else if (time >= nextCommand)
            {
                nextCommand += BenchCommand;
                if (Math.Sqrt(Math.Pow(BenchTargetNorth - north, 2) + east * east) <= BenchStandoff + 2)
                { run.Reached = true; break; }
                int newest = link.Newest(states.Count - 1);
                double[] seen = Before(frame + link.PoseLateAt(time)), reported = states[newest];
                double age = link.KnownAge(states.Count - 1, newest), rvn = reported[2], rve = reported[3];
                double rn = reported[0] + rvn * age, re = reported[1] + rve * age;
                heading = seen[4];
                BenchLatLon(seen[0], seen[1], out latitude, out longitude);
                var pose = new GroundCameraEstimate(epoch, latitude, longitude, 110, 100, -10, 0, heading, 1, "bench", 0,
                    MapHomeLatitude, MapHomeLongitude);
                BenchLatLon(rn, re, out latitude, out longitude);
                Check(TargetFollowLaw.TryVelocity(latitude, longitude, targetLatitude, targetLongitude, 0, 0,
                    BenchStandoff, speed, .5, out cn, out ce, out _), "Bench follow geometry was refused");
                TargetFollowLaw.LimitToView(cn, ce, heading, halfView, out cn, out ce);
                long started = Stopwatch.GetTimestamp();
                var near = DepthObstacles.ForPlan(map, pose, latitude, longitude, 110, time, out _, out _);
                double gn = BenchTargetNorth - rn, ge = -re, range = Math.Sqrt(gn * gn + ge * ge);
                double along = Math.Max(0, range - BenchStandoff) / range;
                // The controller differences reported velocity; it does not see the aircraft's acceleration.
                if (newest != seenReport)
                {
                    double between = Math.Max(1, newest - Math.Max(0, seenReport)) * BenchStep;
                    an = (rvn - seenNorth) / between; ae = (rve - seenEast) / between;
                    seenNorth = rvn; seenEast = rve; seenReport = newest;
                }
                var motion = new AircraftMotion(rvn, rve, an, ae,
                    sent.Where(command => time - command.Seconds < 2).Select(command =>
                        new[] { time - command.Seconds, command.North, command.East }).ToList(),
                    aircraft.HoldSeconds, age, link.AgeError(states.Count - 1));
                bool old = age > PathPlanner.MaximumPositionAge;
                held = old ? held + BenchCommand : 0;
                if (old) { run.Held++; }
                // Without a scan in the map, or with an old position, the controllers hold.
                if (near == null || old) { near = near ?? new List<double[]>(); cn = ce = 0; }
                else
                {
                    PathPlanner.Plan(cn, ce, gn * along, ge * along, motion, near, heading, halfView, out cn, out ce,
                        out _);
                }
                bool canStop = PathPlanner.CanStop(PathPlanner.FromReport(near, motion), motion, cn, ce);
                if (!canStop && stoppable)
                {
                    var before = previousNear.Select(point => new[] { point[0] - (rn - point[2]),
                        point[1] - (re - point[3]) }).ToList();
                    if (PathPlanner.CanStop(PathPlanner.FromReport(before, motion), motion, cn, ce)) { run.SeenLate++; }
                    else { run.ModelBreaks++; }
                }
                stoppable = canStop;
                previousNear = near.Select(point => new[] { point[0], point[1], rn, re }).ToList();
                sent.Add((time, cn, ce));
                setpoint = new[] { cn, ce };
                long ticks = Stopwatch.GetTimestamp() - started;
                run.PlanTicks += ticks; run.PlanMaxTicks = Math.Max(run.PlanMaxTicks, ticks); run.Plans++;
            }
            if (setpoint != null) { rising.Enqueue((time + link.UpAt(time), setpoint)); }
            setpoint = rising.Count > 0 && rising.Peek().Due <= time + 1e-9 ? rising.Dequeue().Setpoint : null;
            // After 3 s of holds the controllers stop the command.
            if (held > 3 && double.IsNaN(stalled)) { stallSeconds = time; }
            aircraft.Advance(time, setpoint, ref north, ref east, ref vn, ref ve);
            run.Length += Math.Sqrt(vn * vn + ve * ve) * BenchStep;
            double surface = Surface(trees, north, east);
            run.Clearance = Math.Min(run.Clearance, surface);
            if (surface < BenchRadius && !inside) { run.Collisions++; }
            inside = surface < BenchRadius;
        }
        run.Seconds = time;
        return run;
    }

    // Shortest path length from HOME to within standoff + 2 m of the target that keeps clearance from every trunk
    // surface: 8-connected Dijkstra on a 0.25 m grid, then string-pulled. Infinity when no such path exists.
    internal static double OracleLength(List<double[]> trees, double clearance)
    {
        const double cell = .25, minNorth = -14, maxNorth = BenchTargetNorth, minEast = -40, maxEast = 40;
        int rows = (int)((maxNorth - minNorth) / cell) + 1, columns = (int)((maxEast - minEast) / cell) + 1;
        var free = new bool[rows * columns];
        for (int r = 0; r < rows; r++)
        {
            for (int c = 0; c < columns; c++) { free[r * columns + c] = true; }
        }
        foreach (var t in trees)
        {
            double reach = t[2] + clearance;
            int firstRow = Math.Max(0, (int)((t[0] - reach - minNorth) / cell));
            int firstColumn = Math.Max(0, (int)((t[1] - reach - minEast) / cell));
            for (int r = firstRow; r < rows && minNorth + r * cell <= t[0] + reach; r++)
            {
                for (int c = firstColumn; c < columns && minEast + c * cell <= t[1] + reach; c++)
                {
                    if (Math.Pow(minNorth + r * cell - t[0], 2) + Math.Pow(minEast + c * cell - t[1], 2) < reach * reach)
                    { free[r * columns + c] = false; }
                }
            }
        }
        int start = (int)(-minNorth / cell) * columns + (int)(-minEast / cell);
        if (!free[start]) { return double.PositiveInfinity; }
        var cost = Enumerable.Repeat(double.PositiveInfinity, rows * columns).ToArray();
        var parent = new int[rows * columns];
        var queue = new SortedSet<(double Cost, int Index)>();
        cost[start] = 0; queue.Add((0, start));
        int goal = -1;
        while (queue.Count > 0)
        {
            var top = queue.Min; queue.Remove(top);
            int r0 = top.Index / columns, c0 = top.Index % columns;
            if (Math.Sqrt(Math.Pow(minNorth + r0 * cell - BenchTargetNorth, 2) + Math.Pow(minEast + c0 * cell, 2)) <=
                BenchStandoff + 2) { goal = top.Index; break; }
            for (int dr = -1; dr <= 1; dr++)
            {
                for (int dc = -1; dc <= 1; dc++)
                {
                    int r = r0 + dr, c = c0 + dc, next = r * columns + c;
                    if ((dr == 0 && dc == 0) || r < 0 || c < 0 || r >= rows || c >= columns || !free[next]) { continue; }
                    double step = top.Cost + cell * Math.Sqrt(dr * dr + dc * dc);
                    if (step >= cost[next]) { continue; }
                    if (!double.IsPositiveInfinity(cost[next])) { queue.Remove((cost[next], next)); }
                    cost[next] = step; parent[next] = top.Index; queue.Add((step, next));
                }
            }
        }
        if (goal < 0) { return double.PositiveInfinity; }
        var path = new List<int> { goal };
        while (path[path.Count - 1] != start) { path.Add(parent[path[path.Count - 1]]); }
        path.Reverse();
        bool Sight(int a, int b)
        {
            double ra = a / columns, ca = a % columns, rb = b / columns, cb = b % columns;
            int steps = (int)(Math.Sqrt(Math.Pow(rb - ra, 2) + Math.Pow(cb - ca, 2)) * 2) + 1;
            for (int s = 0; s <= steps; s++)
            {
                int r = (int)Math.Round(ra + (rb - ra) * s / steps), c = (int)Math.Round(ca + (cb - ca) * s / steps);
                if (!free[r * columns + c]) { return false; }
            }
            return true;
        }
        double length = 0;
        int anchor = 0;
        for (int index = 1; index < path.Count; index++)
        {
            if (index + 1 < path.Count && Sight(path[anchor], path[index + 1])) { continue; }
            length += cell * Math.Sqrt(Math.Pow(path[index] / columns - path[anchor] / columns, 2) +
                Math.Pow(path[index] % columns - path[anchor] % columns, 2));
            anchor = index;
        }
        return length;
    }

    // One seeded corridor flown by ArduCopter SITL; scripts/simulation/follow_planner_sitl.py starts it and sets
    // NOMAD_SITL_SEED, NOMAD_SITL_WALLED, NOMAD_SITL_HOLD and NOMAD_SITL_STALL (seconds; none: no stall). Without
    // them the case reports unavailable.
    private static void PathPlannerSitl()
    {
        string seed = Environment.GetEnvironmentVariable("NOMAD_SITL_SEED");
        if (seed == null) { Console.WriteLine("path planner SITL: unavailable (run follow_planner_sitl.py)"); return; }
        var trees = BenchForest(int.Parse(seed, CultureInfo.InvariantCulture),
            Environment.GetEnvironmentVariable("NOMAD_SITL_WALLED") == "1");
        double hold = double.Parse(Environment.GetEnvironmentVariable("NOMAD_SITL_HOLD"), CultureInfo.InvariantCulture);
        string stall = Environment.GetEnvironmentVariable("NOMAD_SITL_STALL");
        var run = FlyFollowBench(trees, BenchLatency, false, new SitlAircraft(hold), string.IsNullOrEmpty(stall) ?
            double.PositiveInfinity : double.Parse(stall, CultureInfo.InvariantCulture));
        Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
            "SITL> RESULT reached {0} collisions {1} clearance {2:0.00} seconds {3:0.0} breaks {4}/{5}",
            run.Reached ? 1 : 0, run.Collisions, run.Clearance, run.Seconds, run.SeenLate, run.ModelBreaks));
    }

    // Report only, opt-in (NOMAD_PLANNER_CPU=1): in-envelope aircraft (fast, middle, slow; open and walled; 30 seeds
    // or NOMAD_PLANNER_SEEDS) at depth scan periods, latencies and follow speeds. CPU depth scans every 0.6-0.7 s.
    // The bench has no 1 s obstacle-age hold of TargetFollowController: it shows what the scan rate alone does.
    private static void PathPlannerAtSlowDepth()
    {
        if (Environment.GetEnvironmentVariable("NOMAD_PLANNER_CPU") != "1")
        { Console.WriteLine("path planner at slow depth: unavailable (set NOMAD_PLANNER_CPU=1)"); return; }
        int seeds = int.TryParse(Environment.GetEnvironmentVariable("NOMAD_PLANNER_SEEDS"), out int count) ? count : 30;
        Console.WriteLine("scan_s lat_s speed runs reach collide minClear under1m time_s");
        foreach (var (scan, latency, speed) in new[] { (.4, .5, 5.0), (.65, .7, 5), (.65, .9, 5), (.65, .7, 3),
            (.65, .7, 2) })
        {
            var runs = new List<BenchRun>();
            for (int seed = 1; seed <= seeds; seed++)
            {
                foreach (bool walled in new[] { false, true })
                {
                    foreach (var aircraft in new[] { PathPlanner.Fast, MiddleAircraft, PathPlanner.Slow })
                    {
                        runs.Add(FlyFollowBench(BenchForest(seed, walled), latency, false,
                            new ModelAircraft(aircraft, BenchHold), scan: scan, speed: speed));
                    }
                }
            }
            var reached = runs.Where(r => r.Reached).ToList();
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "{0,6:0.000} {1,5:0.00} {2,5:0.0} {3,4} {4,5} {5,7} {6,8:0.00} {7,7} {8,6:0.0}", scan, latency, speed,
                runs.Count, reached.Count, runs.Sum(r => r.Collisions), runs.Min(r => r.Clearance),
                runs.Count(r => r.Clearance < 1), reached.Count > 0 ? reached.Average(r => r.Seconds) : double.NaN));
        }
    }

    // Four flights at 5 m/s that hit a trunk, or passed it at 0.12 m to 0.22 m, before the speed limit for late reports.
    private static void LateReportsFlySlower()
    {
        foreach (var (seed, aircraft, name, up, down) in new[] { (38, PathPlanner.Fast, "fast", .25, .25),
            (2, PathPlanner.Fast, "fast", .25, .25), (36, MiddleAircraft, "middle", .4, .1),
            (14, MiddleAircraft, "middle", .2, .3) })
        {
            var run = FlyFollowBench(BenchForest(seed, false), BenchLatency, false, new ModelAircraft(aircraft, BenchHold),
                link: new BenchLink { Every = .1, Up = up, Down = down });
            Check(run.Collisions == 0 && run.Clearance >= BenchMinimumClearance, "Seed " + seed + ", " + name + ", " + up +
                " s up and " + down + " s down: the nearest trunk is " + run.Clearance.ToString("0.00") + " m away");
        }
    }

    // Report only, opt-in, for the tables in docs/video.md. NOMAD_PLANNER_AGE=frames: older frames; links: telemetry
    // links with and without the autopilot's clock; late: slow links; change: links that change in the flight; rates: depth scan rates. Open and walled corridors.
    private static void PathPlannerAtOldPoses()
    {
        string wanted = Environment.GetEnvironmentVariable("NOMAD_PLANNER_AGE");
        if (string.IsNullOrEmpty(wanted))
        { Console.WriteLine("path planner with old poses: unavailable (set NOMAD_PLANNER_AGE)"); return; }
        void Row(string name, VelocityResponse[] aircraft, int first, int seeds, double scan, double latency,
            double frame, BenchLink link)
        {
            var runs = EachSeed(seeds, seed => new[] { false, true }.SelectMany(walled => aircraft.Select(response =>
                FlyFollowBench(BenchForest(first + seed, walled), latency, false,
                    new ModelAircraft(response, BenchHold), scan: scan, frame: frame, link: link))).ToList())
                .SelectMany(list => list).ToList();
            var reached = runs.Where(r => r.Reached).ToList();
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "ROW {0,-8} seeds {1,2}+{2,-2} scan {3:0.00} " +
                "frame {4:0.0} {5} runs {6,3} reached {7,3} collisions {8,2} nearest {9,5:0.00} under0.45 {10,2} " +
                "time {11:0.0} held {12:0.0}%", name, first, seeds, scan, frame, link, runs.Count, reached.Count,
                runs.Sum(r => r.Collisions), runs.Min(r => r.Clearance),
                runs.Count(r => r.Clearance < BenchMinimumClearance),
                reached.Count > 0 ? reached.Average(r => r.Seconds) : double.NaN,
                100.0 * runs.Sum(r => r.Held) / runs.Sum(r => r.Plans)));
        }

        var envelope = new[] { PathPlanner.Fast, MiddleAircraft, PathPlanner.Slow };
        foreach (int first in new[] { 0, 10, 20 })
        {
            if (wanted == "frames")
            {
                foreach (double frame in new[] { 0, .2, .3, .4, .5 })
                { Row("envelope", envelope, first, 10, BenchScan, BenchLatency, frame, new BenchLink()); }
            }
            if (wanted == "links")
            {
                foreach (bool clock in new[] { true, false })
                {
                    foreach (var link in new[] { new BenchLink { Every = .1 },
                        new BenchLink { Every = .1, Up = .1, Down = .1 },
                        new BenchLink { Every = .1, Up = .2, Down = .2 },
                        new BenchLink { Every = .1, Up = .4, Down = .1 },
                        new BenchLink { Every = .1, Up = .1, Down = .4 }, new BenchLink { Every = .1, Jitter = .2 },
                        new BenchLink { Every = .5 }, new BenchLink { Every = .5, Up = .1, Down = .1 },
                        new BenchLink { Every = .5, Jitter = .2 }, new BenchLink { Every = .5, Down = .5 },
                        new BenchLink { Every = .1, Up = .1, Down = .1, LateFrom = 6, LateDown = .6 } })
                    {
                        link.Clock = clock;
                        Row("envelope", envelope, first, 10, BenchScan, BenchLatency, BenchFrame, link);
                    }
                }
            }
        }
        if (wanted == "late")
        {
            foreach (var (every, up, down) in new[] { (.1, .2, .2), (.1, .4, .1), (.1, .2, .3), (.1, .25, .25),
                (.1, .3, .3), (.2, .2, .3) })
            {
                Row("envelope", envelope, 0, 40, BenchScan, BenchLatency, BenchFrame,
                    new BenchLink { Every = every, Up = up, Down = down });
            }
        }
        if (wanted == "change")
        {
            foreach (double late in new[] { .3, .5 })
            {
                Row("envelope", envelope, 0, 40, BenchScan, BenchLatency, BenchFrame,
                    new BenchLink { Every = .1, Up = .1, Down = .1, LateFrom = 6, LateDown = .1, LateUp = late });
            }
            foreach (double spike in new[] { .1, .2, .4 })
            {
                Row("envelope", envelope, 0, 40, BenchScan, BenchLatency, BenchFrame,
                    new BenchLink { Every = .1, Up = .1, Down = .1, Spike = spike });
            }
        }
        if (wanted != "rates") { return; }
        foreach (var (scan, latency) in new[] {
            (BenchScan, BenchLatency), (.1, .27), (1 / 15.0, .27), (1 / 30.0, .27) })
        {
            Row("envelope", envelope, 0, 30, scan, latency, BenchFrame, new BenchLink());
            Row("slower", new[] { SlowerAircraft }, 0, 40, scan, latency, BenchFrame, new BenchLink());
        }
    }

    // Flies seeds 1 to count on all cores and gives the results in seed order. A flight uses its own aircraft, map
    // and simulated time, and PathPlanner keeps its buffers for each thread, so the results do not change.
    private static T[] EachSeed<T>(int count, Func<int, T> fly)
    {
        var results = new T[count];
        System.Threading.Tasks.Parallel.For(0, count, index => results[index] = fly(index + 1));
        return results;
    }

    private static void PathPlannerBenchmark()
    {
        double straight = BenchTargetNorth - BenchStandoff - 2, tick = 1e6 / Stopwatch.Frequency;
        // NOMAD_PLANNER_SEEDS=30 runs the longer holdout set (about 4 minutes).
        foreach (var response in new[] { PathPlanner.Fastest, PathPlanner.Fast, PathPlanner.Slow, PathPlanner.Slowest })
        {
            foreach (double heading in new[] { 0.0, 1, 3 })
            {
                double deepest = StopRuleBreak(response, heading);
                Console.WriteLine("stop rule, delay {0} s, heading {1}: deepest break {2:0.000} m", response.DelaySeconds,
                    heading, deepest);
                // 0.017 m at most (2026-12-10, Slowest): rollout and aircraft both step 0.01 s, at other phases.
                Check(deepest <= .02, "The stop rule must hold when the aircraft is the planner's own model");
            }
        }
        int seeds = int.TryParse(Environment.GetEnvironmentVariable("NOMAD_PLANNER_SEEDS"), out int count) ? count : 10;
        var open = FlyFollowBench(new List<double[]>(), BenchLatency);
        Console.WriteLine("open field: {0:0.0} s, path ratio {1:0.000}", open.Seconds, open.Length / straight);
        Check(open.Reached && open.Length / straight < 1.01, "Follow must fly straight across an empty field");
        // One flight alone: a flight beside others on all cores measures the load of the computer, not the planner.
        var timed = FlyFollowBench(BenchForest(1, true), BenchLatency);
        Console.WriteLine("plan time, one walled flight: mean {0:0} us, largest {1:0} us", timed.PlanTicks / timed.Plans *
            tick, timed.PlanMaxTicks * tick);
        Console.WriteLine("case   depth  aircraft lat_s seeds reach collide minClear time_s pathRatio oracleRatio");
        // NOMAD stops sending (a stall or link loss) part way: ArduCopter flies the last setpoint for GUID_TIMEOUT and
        // then stops. The stop rule assumed that, so no run may collide.
        int stallHits = 0;
        double stallClearance = double.PositiveInfinity;
        foreach (var stall in EachSeed(seeds, seed => new[] { false, true }.SelectMany(walled =>
            new[] { PathPlanner.Fast, MiddleAircraft, PathPlanner.Slow }.Select(aircraft => FlyFollowBench(
                BenchForest(seed, walled), BenchLatency, false, new ModelAircraft(aircraft, BenchHold),
                3 + 1.3 * seed))).ToList()).SelectMany(list => list))
        { stallHits += stall.Collisions; stallClearance = Math.Min(stallClearance, stall.Clearance); }
        Console.WriteLine("stall: {0} runs, {1} collisions, nearest trunk {2:0.00} m", seeds * 6, stallHits, stallClearance);
        Check(stallHits == 0, "A stall must not lead to a collision");
        // Depth at 30 Hz (VideoSession.DepthOfferHz) with the confirmation rules, and 0.03 s less delay: the measured
        // drop of NOMAD's own pull-to-applied time (2026-12-11). The rest of the 0.3 s and 0.5 s is camera and link.
        const double Fast = 1 / 30.0, Slow = BenchScan;
        // Reports at 2 Hz that are 0.5 s late are 0.5 s to 0.95 s old. NOMAD holds at more than MaximumPositionAge, so
        // this flight goes on for a short time after each report only. The last link is good for 6 s, then 0.6 s late:
        // the command must end with holds.
        BenchLink good = new BenchLink(), old = new BenchLink { Every = .5, Down = .5, Name = " old report" };
        var worse = new BenchLink { Every = .1, Up = .1, Down = .1, LateFrom = 6, LateDown = .6, Name = " late link" };
        // The 10 Hz that a command asks for, 0.2 s and 0.5 s late in all: these flights must arrive.
        BenchLink usual = new BenchLink { Every = .1, Up = .1, Down = .1, Name = " 10 Hz 0.2 s" },
            slowest = new BenchLink { Every = .1, Up = .25, Down = .25, Name = " 10 Hz 0.5 s" },
            slowUp = new BenchLink { Every = .1, Up = .4, Down = .1, Name = " 10 Hz up 0.4 s" };
        var cases = new[] {
            (.3, false, MiddleAircraft, BenchHold, Slow, good), (.5, false, MiddleAircraft, BenchHold, Slow, good),
            (.3, true, MiddleAircraft, BenchHold, Slow, good), (.3, false, PathPlanner.Fast, BenchHold, Slow, good),
            (.3, false, PathPlanner.Slow, BenchHold, Slow, good),
            (.3, false, PathPlanner.Fastest, BenchHold, Slow, good),
            (.3, false, PathPlanner.Slowest, BenchHold, Slow, good), (.3, false, MiddleAircraft, 3.0, Slow, good),
            (.3, false, FasterAircraft, BenchHold, Slow, good), (.3, false, SlowerAircraft, BenchHold, Slow, good),
            (.27, false, MiddleAircraft, BenchHold, Fast, good), (.47, false, MiddleAircraft, BenchHold, Fast, good),
            (.27, true, MiddleAircraft, BenchHold, Fast, good), (.27, false, SlowerAircraft, BenchHold, Fast, good),
            (.3, false, PathPlanner.Fast, BenchHold, Slow, usual),
            (.3, false, MiddleAircraft, BenchHold, Slow, usual),
            (.3, false, PathPlanner.Slow, BenchHold, Slow, usual),
            (.3, false, PathPlanner.Fast, BenchHold, Slow, slowUp),
            (.3, false, MiddleAircraft, BenchHold, Slow, slowUp),
            (.3, false, PathPlanner.Slow, BenchHold, Slow, slowUp),
            (.3, false, PathPlanner.Fast, BenchHold, Slow, slowest),
            (.3, false, MiddleAircraft, BenchHold, Slow, slowest),
            (.3, false, PathPlanner.Slow, BenchHold, Slow, slowest),
            (.3, false, PathPlanner.Fast, BenchHold, Slow, old),
            (.3, false, MiddleAircraft, BenchHold, Slow, old),
            (.3, false, PathPlanner.Slow, BenchHold, Slow, old),
            (.3, false, PathPlanner.Fast, BenchHold, Slow, worse),
            (.3, false, MiddleAircraft, BenchHold, Slow, worse),
            (.3, false, PathPlanner.Slow, BenchHold, Slow, worse) };
        foreach (var (latency, depthError, aircraft, hold, scan, link) in cases)
        {
            foreach (bool walled in new[] { false, true })
            {
                var flown = EachSeed(seeds, seed =>
                {
                    var trees = BenchForest(seed, walled);
                    return (Run: FlyFollowBench(trees, latency, depthError, new ModelAircraft(aircraft, hold),
                        scan: scan, link: link),
                        Oracle: OracleLength(trees, PathPlanner.ClearanceMeters) / straight);
                });
                var runs = flown.Select(item => item.Run).ToList();
                var oracle = flown.Select(item => item.Oracle).ToList();
                var reached = runs.Where(r => r.Reached).ToList();
                string row = string.Format(
                    "{0,-6} {9,-6} {10,-8} {1,5:0.0} {2,5} {3,5} {4,7} {5,8:0.00} {6,6:0.0} {7,9:0.000} {8,11:0.000}",
                    walled ? "walled" : "forest", latency, runs.Count, reached.Count, runs.Sum(r => r.Collisions),
                    runs.Min(r => r.Clearance), reached.Count > 0 ? reached.Average(r => r.Seconds) : double.NaN,
                    reached.Count > 0 ? reached.Average(r => r.Length / straight) : double.NaN, oracle.Average(),
                    depthError ? "error" : "exact",
                    (aircraft == MiddleAircraft ? "middle" : aircraft == PathPlanner.Fast ? "fast" :
                    aircraft == PathPlanner.Slow ? "slow" : aircraft == PathPlanner.Fastest ? "fastest" :
                    aircraft == PathPlanner.Slowest ? "slowest" : aircraft == FasterAircraft ? "faster" : "slower") +
                    (hold == BenchHold ? "" : " hold " + hold + " s") + (scan == BenchScan ? "" : " 30 Hz") +
                    link.Name);
                string failed = string.Join(", ", runs.Select((r, index) => (r, index + 1))
                    .Where(pair => !pair.r.Reached || pair.r.Collisions > 0).Select(pair => "seed " + pair.Item2));
                row += string.Format("  breaks: seen late {0}, other {1}; commands {2:0.0}/s", runs.Sum(r => r.SeenLate),
                    runs.Sum(r => r.ModelBreaks), runs.Sum(r => r.Plans) / runs.Sum(r => r.Seconds));
                Console.WriteLine(row + (failed.Length > 0 ? "  failed: " + failed : ""));
                // Inside the response envelope (Fast to Slow), no run may come nearer than BenchMinimumClearance to a
                // trunk, and at most two runs in ten may hold in front of a blocked view. Aircraft outside the
                // envelope (faster, slower) are a report only: the stop rule does not assume them. With 40 seeds
                // (2026-12-11) the slower aircraft hits trunks in 5 of 80 runs at 4 Hz, 8 at 30 Hz (4 with a 0.3 s
                // delay), 7 to 10 at 10, 15 and 20 Hz; seeds 1 to 10 at 4 Hz happen to have none. Do not assert it.
                bool inside = aircraft != SlowerAircraft && aircraft != FasterAircraft;
                // With old reports, the flight may end on the way, but it must hold and keep the same clearance.
                Check(seeds != 10 || !inside || runs.Sum(r => r.Collisions) == 0 &&
                    (link == old || link == worse ? runs.All(r => r.Held > 0) : reached.Count >= 8) &&
                    runs.Min(r => r.Clearance) >= BenchMinimumClearance,
                    "Fly follow must cross the corridors without a collision: " + row);
            }
        }
    }
}
