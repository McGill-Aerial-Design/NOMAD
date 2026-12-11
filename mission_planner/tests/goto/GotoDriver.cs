// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using Newtonsoft.Json.Linq;

namespace NOMAD.MissionPlanner
{
    // A NOMAD-planned go-to, flown by ArduCopter SITL through scripts/simulation/follow_planner_sitl.py --driver.
    // It is FlyFollowBench (tests/video/VideoLifetimeTests.PlannerBench.cs) with a static goal from a corridor file
    // that follow_avoidance_sitl.py --corridor-dir wrote: the same synthetic camera (90 degrees facing the goal, 4 Hz,
    // 40 m, 1-degree rays, exact depth, 0.3 s late) feeds the real ObstacleMemory, and the real PathPlanner and stop
    // rule set each 10 Hz velocity. The command before the planner is TargetFollowLaw.TryVelocity with standoff 0
    // (gain 0.5, speed cap): TargetFollow.cs needs MAVLink and OutputController, and TryVelocity refuses a standoff
    // under 5 m. The camera faces the goal, so TargetFollowLaw.LimitToView leaves that command unchanged.
    // Usage: GotoDriver <corridor.json> <GUID_TIMEOUT s> <speed m/s>. Protocol: SitlAircraft in PlannerBench.cs.
    internal static class GotoDriver
    {
        private const double Step = .05, Command = .1, Scan = .25, Latency = .3, View = 90, Timeout = 150;
        private const double HomeLatitude = 45, HomeLongitude = 0, EarthRadius = 6378137, Degrees = 180 / Math.PI;

        private static int Main(string[] args)
        {
            var corridor = JObject.Parse(File.ReadAllText(args[0]));
            double hold = double.Parse(args[1], CultureInfo.InvariantCulture);
            double speed = double.Parse(args[2], CultureInfo.InvariantCulture);
            var trees = corridor["trees"].Concat(corridor["walls"]).Select(t => t.ToObject<double[]>()).ToList();
            double goalNorth = (double)corridor["goal"][0], goalEast = (double)corridor["goal"][1];
            double reach = (double)corridor["reach_m"];
            var sent = new List<(double Seconds, double North, double East)> { (double.NegativeInfinity, 0, 0) };
            var pending = new Queue<(double Due, GroundCameraEstimate Camera, DepthObstacleScan Scan)>();
            var map = new ObstacleMemory();
            var epoch = new object();
            double north = 0, east = 0, vn = 0, ve = 0, cn = 0, ce = 0, seenNorth = 0, seenEast = 0;
            double nextCommand = 0, nextScan = 0, time = 0, halfView = View / 2 - 5;
            bool reached = false;
            for (; time < Timeout; time += Step)
            {
                double gn = goalNorth - north, ge = goalEast - east, range = Math.Sqrt(gn * gn + ge * ge);
                double heading = Math.Atan2(ge, gn) * Degrees; // the camera faces the goal
                LatLon(north, east, out double latitude, out double longitude);
                if (time >= nextScan)
                {
                    nextScan += Scan;
                    var camera = new GroundCameraEstimate(epoch, latitude, longitude, 110, 100, -10, 0, heading, 1,
                        "goto", 0, HomeLatitude, HomeLongitude);
                    pending.Enqueue((time + Latency, camera, ScanFrom(trees, north, east, heading)));
                }
                while (pending.Count > 0 && pending.Peek().Due <= time)
                {
                    var due = pending.Dequeue();
                    map.Integrate(due.Camera, due.Scan, time);
                }
                double[] setpoint = null;
                if (time >= nextCommand)
                {
                    nextCommand += Command;
                    if (range <= reach) { reached = true; break; }
                    double closing = Math.Min(speed, .5 * range);
                    cn = closing * gn / range; ce = closing * ge / range;
                    var near = map.Near(east, north, 10, PathPlanner.RadiusMeters + PathPlanner.ComfortMeters,
                        DepthObstacles.BelowClearanceMeters, time);
                    var motion = new AircraftMotion(vn, ve, (vn - seenNorth) / Command, (ve - seenEast) / Command,
                        sent.Where(command => time - command.Seconds < 1).Select(command =>
                            new[] { time - command.Seconds, command.North, command.East }).ToList(), hold, 0);
                    seenNorth = vn; seenEast = ve;
                    PathPlanner.Plan(cn, ce, gn, ge, motion, near, heading, halfView, out cn, out ce, out _);
                    sent.Add((time, cn, ce));
                    setpoint = new[] { cn, ce };
                }
                if (setpoint != null)
                {
                    Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "SITL> CMD {0:R} {1:R}", cn, ce));
                }
                Console.WriteLine("SITL> STEP");
                string[] state = (Console.ReadLine() ?? "").Split(' ');
                if (state.Length != 5 || state[0] != "STATE") { Console.WriteLine("SITL> FAIL no STATE"); return 1; }
                north = double.Parse(state[1], CultureInfo.InvariantCulture);
                east = double.Parse(state[2], CultureInfo.InvariantCulture);
                vn = double.Parse(state[3], CultureInfo.InvariantCulture);
                ve = double.Parse(state[4], CultureInfo.InvariantCulture);
            }
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "SITL> RESULT reached {0} seconds {1:0.0}",
                reached ? 1 : 0, time));
            return 0;
        }

        private static void LatLon(double north, double east, out double latitude, out double longitude)
        {
            latitude = HomeLatitude + north / EarthRadius * Degrees;
            longitude = HomeLongitude + east / (EarthRadius * Math.Cos(HomeLatitude / Degrees)) * Degrees;
        }

        // VideoLifetimeTests.BenchScanFrom without depth error, then PointScan: the nearest trunk per 1-degree ray as
        // points 2 m above, level with and 2 m below the camera; a ray with no trunk ends on the ground at 40 m.
        private static DepthObstacleScan ScanFrom(List<double[]> trees, double north, double east, double heading)
        {
            var points = new List<double[]>();
            for (double offset = -View / 2; offset <= View / 2; offset += 1)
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
                foreach (double down in new[] { -2.0, 0, 2 }) { points.Add(new[] { nearest * dn, nearest * de, down }); }
            }
            var n = points.Select(p => p[0]).ToArray();
            var e = points.Select(p => p[1]).ToArray();
            var d = points.Select(p => p[2]).ToArray();
            return new DepthObstacleScan(new ushort[DepthObstacleScan.Sectors], double.PositiveInfinity, 0, 0, n, e, d)
            { Hits = d.Select(x => x < 5).ToArray(), Ground = d.Select(x => x >= 5).ToArray() };
        }
    }
}
