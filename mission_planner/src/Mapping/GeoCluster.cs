// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;

namespace NOMAD.MissionPlanner
{
    // A point on flat ground, in metres north and east of a reference point.
    internal struct LocalPoint
    {
        internal double North { get; }
        internal double East { get; }
        internal LocalPoint(double north, double east) { North = north; East = east; }
    }

    // Some points and their minimum enclosing circle (centre and radius, in the points' frame).
    internal sealed class GeoGroup
    {
        // Input indices, ascending.
        internal IReadOnlyList<int> Members { get; }
        internal double North { get; }
        internal double East { get; }
        internal double RadiusMeters { get; }
        // A near-link warning names a point of this group: a small position error can join or split it.
        internal bool Warned { get; }
        internal GeoGroup(IReadOnlyList<int> members, double north, double east, double radius, bool warned = false)
        { Members = members; North = north; East = east; RadiusMeters = radius; Warned = warned; }
    }

    internal sealed class GeoClusterReport
    {
        // The link distance of the groups (and the circle radius of the diagnostic).
        internal double RadiusMeters { get; }
        // The groups: points linked by distances of at most the radius, directly or through other points.
        internal IReadOnlyList<GeoGroup> Connected { get; }
        // Diagnostic only: the fewest groups that each fit in a radius circle; null when more than SubsetLimit
        // points are linked within twice the radius.
        internal IReadOnlyList<GeoGroup> Exact { get; }
        // The diagnostic gives other groups than the connected rule (not only other sizes).
        internal bool RulesDiffer { get; }
        // Operator text, one line each; empty when no pair is near the link distance.
        internal IReadOnlyList<string> Warnings { get; }
        internal GeoClusterReport(double radius, IReadOnlyList<GeoGroup> connected, IReadOnlyList<GeoGroup> exact,
            bool rulesDiffer, IReadOnlyList<string> warnings)
        { RadiusMeters = radius; Connected = connected; Exact = exact; RulesDiffer = rulesDiffer; Warnings = warnings; }
    }

    // Groups points on flat ground by a distance. The rule: points 10 m apart or closer share a group, and the link
    // chains (connected groups); a point with no other point within 10 m is a group of one. A diagnostic also gives
    // the fewest groups whose minimum enclosing circle fits the radius. No host or UI types: this file is in the core
    // set (test-plugin-core).
    internal static class GeoCluster
    {
        internal const double DefaultRadiusMeters = 10, ToleranceMeters = 1e-6;
        // A pair this close to the link distance is near a boundary: a projection error can make or break the link.
        internal const double NearLinkMeters = 1;
        // Exact diagnostic. Points that can share a circle (each pair within twice the radius, through other points)
        // form one part. A part up to SubsetLimit points is solved over every subset: the fewest groups, then the
        // least total radius, then the group of the lowest point with the lowest indices. A larger part is searched
        // over the largest groups that one circle holds: the count is exact, the radius tie-break is not.
        // debt: subset search to 12 points, 64 points a part; revisit when the diagnostic must break ties in larger
        // parts; then add a radius bound to the large-part search.
        internal const int SubsetLimit = 12, PartLimit = 64;
        // Analyze runs on each operator click, so its diagnostic uses only the bounded subset search.
        // debt: no diagnostic when more than 12 points share a part (64 points in 60 x 60 m took 113 ms); revisit
        // when the diagnostic is needed for denser groups; then run it off the UI thread.

        // frames: optional frame number of each point, so that a near pair from two frames says so (its distance
        // carries the GNSS position and heading error of both frames).
        internal static GeoClusterReport Analyze(IReadOnlyList<LocalPoint> points,
            double radius = DefaultRadiusMeters, IReadOnlyList<int> frames = null)
        {
            var connected = ConnectedGroups(points, radius);
            var group = new int[points.Count];
            for (int index = 0; index < connected.Count; index++)
            { foreach (int member in connected[index].Members) { group[member] = index; } }
            var warnings = new List<string>();
            var warned = new bool[connected.Count];
            for (int first = 0; first < points.Count; first++)
            {
                for (int second = first + 1; second < points.Count; second++)
                {
                    double distance = Distance(points[first], points[second]);
                    if (Math.Abs(distance - radius) > NearLinkMeters) { continue; }
                    warned[group[first]] = warned[group[second]] = true;
                    bool apart = frames != null && frames[first] != frames[second];
                    warnings.Add("Points " + (first + 1) + " and " + (second + 1) + " are " + Text(distance, "0.00") +
                        " m apart (" + (distance <= radius + ToleranceMeters ? "linked" : "not linked") +
                        (apart ? ", from different frames" : "") + "): within " + Text(NearLinkMeters, "0") +
                        " m of the " + Text(radius, "0.##") + " m link.");
                }
            }
            bool bounded = Parts(points, 2 * radius + 2 * ToleranceMeters).All(part => part.Length <= SubsetLimit);
            var exact = bounded ? ExactDiskGroups(points, radius) : null;
            var connectedSets = new HashSet<string>(connected.Select(item => string.Join(",", item.Members)));
            bool differ = exact != null && exact.Any(item => !connectedSets.Contains(string.Join(",", item.Members)));
            var flagged = connected.Select((item, index) =>
                new GeoGroup(item.Members, item.North, item.East, item.RadiusMeters, warned[index])).ToArray();
            return new GeoClusterReport(radius, flagged, exact, differ, warnings);
        }

        // The fewest groups whose minimum enclosing circle radius is at most radius (+ ToleranceMeters).
        internal static IReadOnlyList<GeoGroup> ExactDiskGroups(IReadOnlyList<LocalPoint> points,
            double radius = DefaultRadiusMeters)
        {
            Validate(points, radius);
            var groups = new List<int[]>();
            foreach (var part in Parts(points, 2 * radius + 2 * ToleranceMeters))
            {
                if (part.Length > PartLimit)
                {
                    throw new ArgumentException(part.Length + " points are linked within twice the radius; the " +
                        "limit is " + PartLimit + ".");
                }
                groups.AddRange(part.Length <= SubsetLimit ? SubsetSearch(points, part, radius)
                    : LargePartSearch(points, part, radius));
            }
            return groups.OrderBy(members => members[0]).Select(members => Enclose(points, members)).ToArray();
        }

        // Groups of points linked by distances of at most radius (+ ToleranceMeters).
        internal static IReadOnlyList<GeoGroup> ConnectedGroups(IReadOnlyList<LocalPoint> points,
            double radius = DefaultRadiusMeters)
        {
            Validate(points, radius);
            return Parts(points, radius + ToleranceMeters).Select(members => Enclose(points, members)).ToArray();
        }

        // The minimum enclosing circle of some points (Welzl, without the random order: the parts are small).
        internal static GeoGroup Enclose(IReadOnlyList<LocalPoint> points, IReadOnlyList<int> members)
        {
            Circle(points, members, out double north, out double east, out double radius);
            return new GeoGroup(members.OrderBy(member => member).ToArray(), north, east, radius);
        }

        private static void Circle(IReadOnlyList<LocalPoint> points, IReadOnlyList<int> members,
            out double north, out double east, out double radius)
        {
            north = east = radius = 0;
            if (members.Count == 0) { return; }
            north = points[members[0]].North; east = points[members[0]].East;
            for (int i = 1; i < members.Count; i++)
            {
                var a = points[members[i]];
                if (Inside(a, north, east, radius)) { continue; }
                north = a.North; east = a.East; radius = 0;
                for (int j = 0; j < i; j++)
                {
                    var b = points[members[j]];
                    if (Inside(b, north, east, radius)) { continue; }
                    north = (a.North + b.North) / 2; east = (a.East + b.East) / 2; radius = Distance(a, b) / 2;
                    for (int k = 0; k < j; k++)
                    {
                        var c = points[members[k]];
                        if (!Inside(c, north, east, radius)) { ThroughThree(a, b, c, out north, out east, out radius); }
                    }
                }
            }
        }

        // The circle through three points; for nearly collinear points, the circle on their farthest pair.
        private static void ThroughThree(LocalPoint a, LocalPoint b, LocalPoint c, out double north, out double east,
            out double radius)
        {
            double bn = b.North - a.North, be = b.East - a.East, cn = c.North - a.North, ce = c.East - a.East;
            double d = 2 * (bn * ce - be * cn);
            double scale = Math.Max(bn * bn + be * be, cn * cn + ce * ce);
            if (Math.Abs(d) <= 1e-12 * Math.Max(scale, 1e-12))
            {
                var pairs = new[] { (a, b), (a, c), (b, c) };
                var far = pairs.OrderByDescending(pair => Distance(pair.Item1, pair.Item2)).First();
                north = (far.Item1.North + far.Item2.North) / 2; east = (far.Item1.East + far.Item2.East) / 2;
                radius = Distance(far.Item1, far.Item2) / 2;
                return;
            }
            double b2 = bn * bn + be * be, c2 = cn * cn + ce * ce;
            double un = (ce * b2 - be * c2) / d, ue = (bn * c2 - cn * b2) / d;
            north = a.North + un; east = a.East + ue; radius = Math.Sqrt(un * un + ue * ue);
        }

        private static bool Inside(LocalPoint point, double north, double east, double radius) =>
            Math.Sqrt((point.North - north) * (point.North - north) + (point.East - east) * (point.East - east)) <=
            radius + 1e-9;

        // Every subset of a small part, by dynamic programming over bit masks.
        private static IEnumerable<int[]> SubsetSearch(IReadOnlyList<LocalPoint> points, int[] part, double radius)
        {
            int count = part.Length, full = (1 << count) - 1;
            var radii = new double[full + 1];
            for (int mask = 1; mask <= full; mask++)
            {
                Circle(points, Members(part, (ulong)mask), out _, out _, out double value);
                radii[mask] = value;
            }
            var groups = new int[full + 1];
            var sums = new double[full + 1];
            var picks = new int[full + 1];
            for (int mask = 1; mask <= full; mask++)
            {
                int low = mask & -mask;
                groups[mask] = int.MaxValue;
                for (int pick = mask; pick > 0; pick = (pick - 1) & mask)
                {
                    if ((pick & low) == 0 || radii[pick] > radius + ToleranceMeters) { continue; }
                    int rest = mask ^ pick, total = groups[rest] + 1;
                    double sum = sums[rest] + radii[pick];
                    bool better = total < groups[mask] || (total == groups[mask] && (sum < sums[mask] - 1e-9 ||
                        (sum <= sums[mask] + 1e-9 && pick < picks[mask])));
                    if (better) { groups[mask] = total; sums[mask] = sum; picks[mask] = pick; }
                }
            }
            for (int mask = full; mask != 0; mask ^= picks[mask]) { yield return Members(part, (ulong)picks[mask]); }
        }

        // Branches on the group of the lowest point left, over the largest groups that one radius circle holds.
        // Every coverable set fits a circle centred on a point or through two points at the radius, so these
        // candidates reach the fewest groups.
        private static IEnumerable<int[]> LargePartSearch(IReadOnlyList<LocalPoint> points, int[] part, double radius)
        {
            var candidates = Candidates(points, part, radius);
            var memo = new Dictionary<ulong, Tuple<int, double, ulong>>();
            var radii = new Dictionary<ulong, double>();
            ulong all = part.Length == 64 ? ulong.MaxValue : (1UL << part.Length) - 1;
            for (ulong left = all; left != 0;)
            {
                ulong group = Solve(points, part, candidates, left, memo, radii).Item3;
                yield return Members(part, group);
                left &= ~group;
            }
        }

        private static Tuple<int, double, ulong> Solve(IReadOnlyList<LocalPoint> points, int[] part,
            List<ulong> candidates, ulong left, Dictionary<ulong, Tuple<int, double, ulong>> memo,
            Dictionary<ulong, double> radii)
        {
            if (left == 0) { return Tuple.Create(0, 0.0, 0UL); }
            if (memo.TryGetValue(left, out var known)) { return known; }
            ulong low = left & (~left + 1);
            var options = new List<ulong>();
            foreach (ulong candidate in candidates)
            {
                ulong group = candidate & left;
                if ((group & low) != 0 && !options.Contains(group)) { options.Add(group); }
            }
            options.RemoveAll(group => options.Any(other => other != group && (group & other) == group));
            options.Sort((first, second) => first.CompareTo(second));
            Tuple<int, double, ulong> best = null;
            foreach (ulong group in options)
            {
                var rest = Solve(points, part, candidates, left & ~group, memo, radii);
                if (!radii.TryGetValue(group, out double value))
                {
                    Circle(points, Members(part, group), out _, out _, out value);
                    radii[group] = value;
                }
                int total = rest.Item1 + 1;
                double sum = rest.Item2 + value;
                if (best == null || total < best.Item1 || (total == best.Item1 && sum < best.Item2 - 1e-9))
                { best = Tuple.Create(total, sum, group); }
            }
            memo[left] = best;
            return best;
        }

        // Point masks of the radius circles centred on each point and through each close pair, without duplicates
        // or masks inside another.
        private static List<ulong> Candidates(IReadOnlyList<LocalPoint> points, int[] part, double radius)
        {
            var centres = new List<LocalPoint>();
            for (int i = 0; i < part.Length; i++)
            {
                var a = points[part[i]];
                centres.Add(a);
                for (int j = i + 1; j < part.Length; j++)
                {
                    var b = points[part[j]];
                    double distance = Distance(a, b);
                    if (distance <= 0 || distance > 2 * radius) { continue; }
                    double half = Math.Sqrt(Math.Max(0, radius * radius - distance * distance / 4));
                    double mn = (a.North + b.North) / 2, me = (a.East + b.East) / 2;
                    double pn = -(b.East - a.East) / distance, pe = (b.North - a.North) / distance;
                    centres.Add(new LocalPoint(mn + pn * half, me + pe * half));
                    centres.Add(new LocalPoint(mn - pn * half, me - pe * half));
                }
            }
            var masks = new HashSet<ulong>();
            foreach (var centre in centres)
            {
                ulong mask = 0;
                for (int index = 0; index < part.Length; index++)
                {
                    if (Distance(points[part[index]], centre) <= radius + ToleranceMeters) { mask |= 1UL << index; }
                }
                masks.Add(mask);
            }
            var unique = masks.ToList();
            return unique.Where(mask => !unique.Any(other => other != mask && (mask & other) == mask)).ToList();
        }

        private static int[] Members(int[] part, ulong mask)
        {
            var members = new List<int>();
            for (int index = 0; index < part.Length; index++)
            {
                if ((mask & (1UL << index)) != 0) { members.Add(part[index]); }
            }
            return members.ToArray();
        }

        // Linked parts by a distance; each part ascending, parts in order of their lowest point.
        private static List<int[]> Parts(IReadOnlyList<LocalPoint> points, double link)
        {
            var parent = Enumerable.Range(0, points.Count).ToArray();
            int Root(int index) { while (parent[index] != index) { index = parent[index] = parent[parent[index]]; } return index; }
            for (int first = 0; first < points.Count; first++)
            {
                for (int second = first + 1; second < points.Count; second++)
                {
                    if (Distance(points[first], points[second]) > link) { continue; }
                    int a = Root(first), b = Root(second);
                    parent[Math.Max(a, b)] = Math.Min(a, b);
                }
            }
            return Enumerable.Range(0, points.Count).GroupBy(Root).Select(part => part.ToArray())
                .OrderBy(part => part[0]).ToList();
        }

        private static void Validate(IReadOnlyList<LocalPoint> points, double radius)
        {
            if (points == null) { throw new ArgumentNullException(nameof(points)); }
            if (!GeoMath.Finite(radius) || radius <= 0 || radius > 10000)
            { throw new ArgumentException("The group radius must be more than 0 m and at most 10 km."); }
            if (points.Any(point => !GeoMath.Finite(point.North) || !GeoMath.Finite(point.East) ||
                Math.Abs(point.North) > 1e6 || Math.Abs(point.East) > 1e6))
            { throw new ArgumentException("Every point must be finite and within 1000 km."); }
        }

        private static string Text(double value, string format) => value.ToString(format, CultureInfo.InvariantCulture);

        internal static double Distance(LocalPoint first, LocalPoint second) =>
            Math.Sqrt((first.North - second.North) * (first.North - second.North) +
                (first.East - second.East) * (first.East - second.East));
    }
}
