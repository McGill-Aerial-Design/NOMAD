// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Linq;
using NOMAD.MissionPlanner;

internal static partial class VideoLifetimeTests
{
    private static LocalPoint[] Line(params double[] east) => east.Select(value => new LocalPoint(0, value)).ToArray();

    private static string GroupText(IReadOnlyList<GeoGroup> groups) =>
        string.Join(" | ", groups.Select(group => string.Join(",", group.Members)));

    private static void GeoClusterRules()
    {
        // The rule: points 10 m apart or closer share a group and the link chains. 15 and 22 m are 7 m apart.
        var line = GeoCluster.Analyze(Line(0, 15, 22, 37));
        Check(GroupText(line.Connected) == "0 | 1,2 | 3" && line.Warnings.Count == 0,
            "0/15/22/37 m must give groups of 1, 2 and 1 under a 10 m link: " + GroupText(line.Connected));

        var chain = GeoCluster.Analyze(Line(0, 8, 16, 24));
        Check(GroupText(chain.Connected) == "0,1,2,3" && Math.Abs(chain.Connected[0].RadiusMeters - 12) < 1e-9,
            "A chain of 0/8/16/24 m must be one group of 4: " + GroupText(chain.Connected));

        // The link holds at 10 m inclusive. Pairs 9-11 m apart get a warning: an error can make or break the link.
        foreach (double distance in new[] { 9.99, 10.0, 10.01 })
        {
            bool linked = distance <= 10;
            var pair = GeoCluster.Analyze(Line(0, distance));
            string expected = "Points 1 and 2 are " + distance.ToString("0.00", System.Globalization.CultureInfo
                .InvariantCulture) + " m apart (" + (linked ? "linked" : "not linked") + "): within 1 m of the 10 m link.";
            Check(pair.Connected.Count == (linked ? 1 : 2) && pair.Connected.All(group => group.Warned) &&
                pair.Warnings.SequenceEqual(new[] { expected }), "A pair " + distance + " m apart: " +
                GroupText(pair.Connected) + " / " + string.Join(" / ", pair.Warnings));
        }
        foreach (double distance in new[] { 8.99, 11.01 })
        {
            Check(GeoCluster.Analyze(Line(0, distance)).Warnings.Count == 0,
                "A pair " + distance + " m apart is outside the 9-11 m warning band");
        }
        // Labels: the warning names the object numbers, not the input positions.
        var labelled = GeoCluster.Analyze(Line(0, 30, 39.5), 10, null, new[] { 1, 3, 4 });
        Check(labelled.Warnings.Single().StartsWith("Points 3 and 4 are 9.50 m apart"),
            "A near-link warning did not name the object numbers: " + labelled.Warnings.Single());
        Check(Throws(() => GeoCluster.Analyze(Line(0, 5), 10, new[] { 1 })) &&
            Throws(() => GeoCluster.Analyze(Line(0, 5), 10, null, new[] { 1, 2, 3 })),
            "A frame or label list of the wrong length was accepted");
        var frames = GeoCluster.Analyze(Line(0, 9.6, 40), 10, new[] { 1, 2, 2 });
        Check(frames.Warnings.Single().Contains("(linked, from different frames)") && frames.Connected[0].Warned &&
            !frames.Connected[1].Warned, "A near pair from two frames was not named: " + frames.Warnings.Single());

        var across = GeoCluster.Analyze(Line(0, 9, 18));
        Check(across.Connected.Count == 1 && Math.Abs(across.Connected[0].RadiusMeters - 9) < 1e-9 &&
            Math.Abs(across.Connected[0].East - 9) < 1e-9,
            "Three points 9 m apart must be one group, circle radius 9 m: " + GroupText(across.Connected));
        var apart = GeoCluster.Analyze(Line(0, 12));
        Check(apart.Connected.Count == 2 && apart.Warnings.Count == 0,
            "Two points 12 m apart must be two groups of one, without a warning");

        var clear = GeoCluster.Analyze(Line(0, 5, 40));
        Check(clear.Warnings.Count == 0 && clear.Connected.All(group => !group.Warned), "A clear layout got a warning");
        var empty = GeoCluster.Analyze(new LocalPoint[0]);
        Check(empty.Connected.Count == 0 && empty.Warnings.Count == 0, "Empty input");
        var one = GeoCluster.Analyze(Line(3));
        Check(one.Connected.Count == 1 && one.Connected[0].RadiusMeters == 0 && one.Connected[0].East == 3 &&
            one.Warnings.Count == 0, "One point must be one group of radius 0");
        var many = GeoCluster.Analyze(Enumerable.Range(0, 65).Select(i => new LocalPoint(0, i * .5)).ToArray());
        Check(many.Connected.Count == 1 && Math.Abs(many.Connected[0].RadiusMeters - 16) < 1e-9,
            "65 points 0.5 m apart must be one group, circle radius 16 m");

        Check(Throws(() => GeoCluster.Analyze(Line(double.NaN))), "A non-finite point was accepted");
        Check(Throws(() => GeoCluster.Analyze(Line(0), 0)), "A zero radius was accepted");
    }

    private static bool Throws(Action action)
    {
        try { action(); return false; }
        catch (ArgumentException) { return true; }
    }

    // Random fields: each group is linked inside itself, a pair 10 m apart or closer shares a group, and each group
    // circle is the smallest that holds its members.
    private static void GeoClusterRandomFields()
    {
        var random = new Random(11);
        for (int trial = 0; trial < 40; trial++)
        {
            int count = 3 + trial % 10;
            double side = trial < 20 ? 30 : 80;
            var points = Enumerable.Range(0, count).Select(_ =>
                new LocalPoint(random.NextDouble() * side, random.NextDouble() * side)).ToArray();
            var report = GeoCluster.Analyze(points);
            var members = report.Connected.SelectMany(group => group.Members).OrderBy(index => index).ToArray();
            Check(members.SequenceEqual(Enumerable.Range(0, count)), "The groups do not hold every point once");
            var groupOf = new int[count];
            for (int index = 0; index < report.Connected.Count; index++)
            { foreach (int member in report.Connected[index].Members) { groupOf[member] = index; } }
            foreach (var group in report.Connected)
            {
                var reached = new HashSet<int> { group.Members[0] };
                for (bool grew = true; grew;)
                {
                    grew = false;
                    foreach (int member in group.Members.Where(member => !reached.Contains(member)).ToArray())
                    {
                        if (!reached.Any(other => GeoCluster.Distance(points[member], points[other]) <= 10)) { continue; }
                        reached.Add(member); grew = true;
                    }
                }
                Check(reached.Count == group.Members.Count, "Trial " + trial + ": a group is not linked inside itself");
                int mask = group.Members.Aggregate(0, (value, member) => value | 1 << member);
                Check(group.Members.All(member => Math.Sqrt(Math.Pow(points[member].North - group.North, 2) +
                    Math.Pow(points[member].East - group.East, 2)) <= group.RadiusMeters + 1e-6) &&
                    Math.Abs(BruteRadius(points, mask) - group.RadiusMeters) < 1e-6,
                    "Trial " + trial + ": a group circle does not hold its members or is not the smallest");
            }
            for (int first = 0; first < count; first++)
            {
                for (int second = first + 1; second < count; second++)
                {
                    Check(GeoCluster.Distance(points[first], points[second]) > 10 || groupOf[first] == groupOf[second],
                        "Trial " + trial + ": two points 10 m apart or closer are in different groups");
                }
            }
        }
    }

    // The smallest circle on a pair (diameter) or through a triple that holds every point of the mask.
    private static double BruteRadius(LocalPoint[] points, int mask)
    {
        var set = Enumerable.Range(0, points.Length).Where(index => (mask & (1 << index)) != 0).ToArray();
        if (set.Length == 1) { return 0; }
        double best = double.MaxValue;
        void Try(double north, double east, double radius)
        {
            if (radius < best && set.All(index => Math.Sqrt(Math.Pow(points[index].North - north, 2) +
                Math.Pow(points[index].East - east, 2)) <= radius + 1e-9)) { best = radius; }
        }
        foreach (int a in set)
        {
            foreach (int b in set.Where(index => index > a))
            {
                var p = points[a]; var q = points[b];
                Try((p.North + q.North) / 2, (p.East + q.East) / 2, GeoCluster.Distance(p, q) / 2);
                foreach (int c in set.Where(index => index > b))
                {
                    var r = points[c];
                    double bn = q.North - p.North, be = q.East - p.East, cn = r.North - p.North, ce = r.East - p.East;
                    double d = 2 * (bn * ce - be * cn);
                    if (Math.Abs(d) < 1e-12) { continue; }
                    double un = (ce * (bn * bn + be * be) - be * (cn * cn + ce * ce)) / d;
                    double ue = (bn * (cn * cn + ce * ce) - cn * (bn * bn + be * be)) / d;
                    Try(p.North + un, p.East + ue, Math.Sqrt(un * un + ue * ue));
                }
            }
        }
        return best;
    }
}
