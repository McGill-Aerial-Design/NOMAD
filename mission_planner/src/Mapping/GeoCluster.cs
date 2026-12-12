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
        // The link distance of the groups.
        internal double RadiusMeters { get; }
        // The groups: points linked by distances of at most the radius, directly or through other points.
        internal IReadOnlyList<GeoGroup> Connected { get; }
        // Operator text, one line each; empty when no pair is near the link distance.
        internal IReadOnlyList<string> Warnings { get; }
        internal GeoClusterReport(double radius, IReadOnlyList<GeoGroup> connected, IReadOnlyList<string> warnings)
        { RadiusMeters = radius; Connected = connected; Warnings = warnings; }
    }

    // Groups points on flat ground by a distance. The rule: points 10 m apart or closer share a group, and the link
    // chains (connected groups); a point with no other point within 10 m is a group of one. No host or UI types: this
    // file is in the core set (test-plugin-core).
    internal static class GeoCluster
    {
        internal const double DefaultRadiusMeters = 10, ToleranceMeters = 1e-6;
        // A pair this close to the link distance is near a boundary: a projection error can make or break the link.
        internal const double NearLinkMeters = 1;

        // frames: optional frame number of each point, so that a near pair from two frames says so (its distance
        // carries the GNSS position and heading error of both frames). labels: optional number of each point in the
        // warnings; else its index + 1.
        internal static GeoClusterReport Analyze(IReadOnlyList<LocalPoint> points,
            double radius = DefaultRadiusMeters, IReadOnlyList<int> frames = null, IReadOnlyList<int> labels = null)
        {
            var connected = ConnectedGroups(points, radius);
            if ((frames != null && frames.Count != points.Count) || (labels != null && labels.Count != points.Count))
            { throw new ArgumentException("Each point needs one frame number and one label."); }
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
                    warnings.Add("Points " + (labels?[first] ?? first + 1) + " and " + (labels?[second] ?? second + 1) +
                        " are " + Text(distance, "0.00") +
                        " m apart (" + (distance <= radius + ToleranceMeters ? "linked" : "not linked") +
                        (apart ? ", from different frames" : "") + "): within " + Text(NearLinkMeters, "0") +
                        " m of the " + Text(radius, "0.##") + " m link.");
                }
            }
            var flagged = connected.Select((item, index) =>
                new GeoGroup(item.Members, item.North, item.East, item.RadiusMeters, warned[index])).ToArray();
            return new GeoClusterReport(radius, flagged, warnings);
        }

        // Groups of points linked by distances of at most radius (+ ToleranceMeters).
        internal static IReadOnlyList<GeoGroup> ConnectedGroups(IReadOnlyList<LocalPoint> points,
            double radius = DefaultRadiusMeters)
        {
            Validate(points, radius);
            return Parts(points, radius + ToleranceMeters).Select(members => Enclose(points, members)).ToArray();
        }

        // The minimum enclosing circle of some points (Welzl, without the random order: the groups are small).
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
