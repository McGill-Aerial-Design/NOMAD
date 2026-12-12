// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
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
        // The diagnostic (fewest 10 m radius circles) is 2 + 2 and differs; it is not a warning.
        Check(GroupText(line.Exact) == "0,1 | 2,3" && line.RulesDiffer, "Diagnostic of 0/15/22/37 m: " +
            GroupText(line.Exact));

        var chain = GeoCluster.Analyze(Line(0, 8, 16, 24));
        Check(GroupText(chain.Connected) == "0,1,2,3" && Math.Abs(chain.Connected[0].RadiusMeters - 12) < 1e-9 &&
            chain.Exact.Count == 2 && chain.RulesDiffer, "A chain of 0/8/16/24 m must be one group of 4: " +
            GroupText(chain.Connected));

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
        var frames = GeoCluster.Analyze(Line(0, 9.6, 40), 10, new[] { 1, 2, 2 });
        Check(frames.Warnings.Single().Contains("(linked, from different frames)") && frames.Connected[0].Warned &&
            !frames.Connected[1].Warned, "A near pair from two frames was not named: " + frames.Warnings.Single());

        var across = GeoCluster.Analyze(Line(0, 9, 18));
        Check(across.Connected.Count == 1 && Math.Abs(across.Connected[0].RadiusMeters - 9) < 1e-9 &&
            Math.Abs(across.Connected[0].East - 9) < 1e-9 && !across.RulesDiffer,
            "Three points 9 m apart must be one group, circle radius 9 m: " + GroupText(across.Connected));
        var apart = GeoCluster.Analyze(Line(0, 12));
        Check(apart.Connected.Count == 2 && apart.Exact.Count == 1 && apart.Warnings.Count == 0,
            "Two points 12 m apart must be two groups of one, without a warning");

        // Diagnostic: a radius limit at 9.99 and 10.01 m, on a pair (diameter) and on an equilateral triangle.
        foreach (double radius in new[] { 9.99, 10.01 })
        {
            int expected = radius < 10 ? 1 : 2;
            Check(GeoCluster.ExactDiskGroups(Line(0, 2 * radius)).Count == expected,
                "A pair " + (2 * radius) + " m apart must give " + expected + " circle(s)");
            double side = radius * Math.Sqrt(3);
            var triangle = new[] { new LocalPoint(0, 0), new LocalPoint(0, side),
                new LocalPoint(side * Math.Sqrt(3) / 2, side / 2) };
            var groups = GeoCluster.ExactDiskGroups(triangle);
            Check(groups.Count == expected, "A triangle of circumradius " + radius + " m gave " + groups.Count + " circles");
            if (expected == 1) { Check(Math.Abs(groups[0].RadiusMeters - radius) < 1e-9, "Triangle circle radius"); }
        }
        // Diagnostic tie-break: 0/9/20/24 m is 2 + 2 (radii 4.5 and 2), not 3 + 1 (10 and 0) or 1 + 3 (0 and 7.5).
        Check(GroupText(GeoCluster.ExactDiskGroups(Line(0, 9, 20, 24))) == "0,1 | 2,3",
            "The radius tie-break chose a wider group");

        var clear = GeoCluster.Analyze(Line(0, 5, 40));
        Check(clear.Warnings.Count == 0 && clear.Connected.All(group => !group.Warned), "A clear layout got a warning");
        var empty = GeoCluster.Analyze(new LocalPoint[0]);
        Check(empty.Exact.Count == 0 && empty.Connected.Count == 0 && empty.Warnings.Count == 0, "Empty input");
        var one = GeoCluster.Analyze(Line(3));
        Check(one.Connected.Count == 1 && one.Connected[0].RadiusMeters == 0 && one.Connected[0].East == 3 &&
            one.Warnings.Count == 0, "One point must be one group of radius 0");
        var many = GeoCluster.Analyze(Enumerable.Range(0, 65).Select(i => new LocalPoint(0, i * .5)).ToArray());
        Check(many.Connected.Count == 1 && many.Exact == null, "65 linked points must give one group, no diagnostic");
        var thirteen = GeoCluster.Analyze(Line(Enumerable.Range(0, 13).Select(index => index * 1.0).ToArray()));
        var twelve = GeoCluster.Analyze(Line(Enumerable.Range(0, 12).Select(index => index * 1.0).ToArray()));
        Check(thirteen.Exact == null && twelve.Exact?.Count == 1,
            "The diagnostic must stop above 12 points within 20 m of each other");

        Check(Throws(() => GeoCluster.Analyze(Line(double.NaN))), "A non-finite point was accepted");
        Check(Throws(() => GeoCluster.Analyze(Line(0), 0)), "A zero radius was accepted");
        Check(Throws(() => GeoCluster.ExactDiskGroups(Enumerable.Range(0, 65).Select(i => new LocalPoint(0, i * .5))
            .ToArray())), "65 linked points were accepted by the diagnostic");
    }

    private static bool Throws(Action action)
    {
        try { action(); return false; }
        catch (ArgumentException) { return true; }
    }

    // Every partition of small random sets, each group tested by its own minimum enclosing circle.
    private static void GeoClusterBruteForce()
    {
        var random = new Random(7);
        for (int trial = 0; trial < 150; trial++)
        {
            int count = 3 + trial % 6;
            var points = Enumerable.Range(0, count).Select(_ =>
                new LocalPoint(random.NextDouble() * 40, random.NextDouble() * 40)).ToArray();
            var radii = new double[1 << count];
            for (int mask = 1; mask < radii.Length; mask++) { radii[mask] = BruteRadius(points, mask); }
            int bestCount = int.MaxValue; double bestSum = double.MaxValue;
            foreach (var labels in Partitions(count))
            {
                var masks = new int[count];
                for (int index = 0; index < count; index++) { masks[labels[index]] |= 1 << index; }
                var used = masks.Where(mask => mask != 0).ToArray();
                if (used.Any(mask => radii[mask] > 10 + 1e-6)) { continue; }
                double sum = used.Sum(mask => radii[mask]);
                if (used.Length < bestCount || (used.Length == bestCount && sum < bestSum))
                { bestCount = used.Length; bestSum = sum; }
            }
            var groups = GeoCluster.ExactDiskGroups(points);
            Check(groups.Count == bestCount && Math.Abs(groups.Sum(group => group.RadiusMeters) - bestSum) < 1e-6,
                "Trial " + trial + ": " + groups.Count + " groups, total radius " + groups.Sum(g => g.RadiusMeters) +
                "; every partition gives " + bestCount + " and " + bestSum);
            CheckGroups(points, groups, 10);
        }
    }

    private static void CheckGroups(LocalPoint[] points, IReadOnlyList<GeoGroup> groups, double radius)
    {
        var members = groups.SelectMany(group => group.Members).OrderBy(index => index).ToArray();
        Check(members.SequenceEqual(Enumerable.Range(0, points.Length)), "The groups do not hold every point once");
        foreach (var group in groups)
        {
            int mask = 0;
            foreach (int member in group.Members)
            {
                Check(Math.Sqrt(Math.Pow(points[member].North - group.North, 2) +
                    Math.Pow(points[member].East - group.East, 2)) <= group.RadiusMeters + 1e-6,
                    "A member is outside its group circle");
                mask |= points.Length <= 30 ? 1 << member : 0;
            }
            Check(group.RadiusMeters <= radius + 1e-6, "A group radius is above the limit: " + group.RadiusMeters);
            if (points.Length <= 12)
            { Check(Math.Abs(BruteRadius(points, mask) - group.RadiusMeters) < 1e-6, "A group circle is not minimal"); }
        }
    }

    // Every set partition as group labels (restricted growth strings).
    private static IEnumerable<int[]> Partitions(int count)
    {
        var labels = new int[count];
        IEnumerable<int[]> From(int index, int groups)
        {
            if (index == count) { yield return labels; yield break; }
            for (int label = 0; label <= groups; label++)
            {
                labels[index] = label;
                foreach (var item in From(index + 1, Math.Max(groups, label + 1))) { yield return item; }
            }
        }
        return From(0, 0);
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

    private static void GeoClusterLargeAndTimed()
    {
        // 20 points 2.5 m apart are one linked part above the subset limit. On a line the fewest groups of 20 m span
        // are found from one end: 3.
        var line = Line(Enumerable.Range(0, 20).Select(index => index * 2.5).ToArray());
        var groups = GeoCluster.ExactDiskGroups(line);
        Check(groups.Count == 3, "20 points over 47.5 m must give 3 groups: " + GroupText(groups));
        CheckGroups(line, groups, 10);

        // Linked parts of 13 and 14 points use the large-part search. Its group count must equal the fewest groups from
        // every subset, with each subset's circle checked against the small-set brute force above.
        var random = new Random(11);
        for (int trial = 0; trial < 12; trial++)
        {
            int count = 13 + trial % 2;
            var points = Enumerable.Range(0, count).Select(_ =>
                new LocalPoint(random.NextDouble() * 30, random.NextDouble() * 30)).ToArray();
            var fewest = new int[1 << count];
            var coverable = new bool[1 << count];
            for (int mask = 1; mask < fewest.Length; mask++)
            {
                var members = Enumerable.Range(0, count).Where(index => (mask & (1 << index)) != 0).ToArray();
                coverable[mask] = GeoCluster.Enclose(points, members).RadiusMeters <= 10 + 1e-6;
                int low = mask & -mask;
                fewest[mask] = int.MaxValue;
                for (int pick = mask; pick > 0; pick = (pick - 1) & mask)
                {
                    if ((pick & low) != 0 && pick <= mask && coverable[pick])
                    { fewest[mask] = Math.Min(fewest[mask], fewest[mask ^ pick] + 1); }
                }
            }
            var found = GeoCluster.ExactDiskGroups(points);
            Check(found.Count == fewest[fewest.Length - 1], "Large-part trial " + trial + ": " + found.Count +
                " groups; every subset gives " + fewest[fewest.Length - 1]);
            CheckGroups(points, found, 10);
        }

        GeoCluster.Analyze(Line(0, 5, 30));
        // Analyze runs on each click: 64 points in 60 x 60 m took 113 ms with the unbounded diagnostic.
        foreach (var field in new[] { Tuple.Create(40, 60.0), Tuple.Create(40, 200.0), Tuple.Create(64, 60.0) })
        {
            double side = field.Item2;
            var points = Enumerable.Range(0, field.Item1).Select(_ =>
                new LocalPoint(random.NextDouble() * side, random.NextDouble() * side)).ToArray();
            var clock = Stopwatch.StartNew();
            var report = GeoCluster.Analyze(points);
            clock.Stop();
            Check(clock.ElapsedMilliseconds < 50, field.Item1 + " points in " + side + " m took " +
                clock.ElapsedMilliseconds + " ms");
            var exact = report.Exact ?? GeoCluster.ExactDiskGroups(points);
            CheckGroups(points, exact, 10);
            // The rule: a pair 10 m apart or closer is in one group, and each group is linked inside itself.
            var groupOf = new int[points.Length];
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
                Check(reached.Count == group.Members.Count, "A connected group is not linked inside itself");
            }
            for (int first = 0; first < points.Length; first++)
            {
                for (int second = first + 1; second < points.Length; second++)
                {
                    Check(GeoCluster.Distance(points[first], points[second]) > 10 || groupOf[first] == groupOf[second],
                        "Two points 10 m apart or closer are in different groups");
                }
            }
            // Points more than 20 m from each other cannot share a group: a greedy set of them is a lower bound.
            var apart = new List<LocalPoint>();
            foreach (var point in points)
            { if (apart.All(other => GeoCluster.Distance(point, other) > 20 + 1e-6)) { apart.Add(point); } }
            Check(exact.Count >= apart.Count, field.Item1 + " points in " + side + " m: " + exact.Count +
                " groups is below the " + apart.Count + " points that are pairwise more than 20 m apart");
        }
    }
}
