// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;

namespace NOMAD.MissionPlanner
{
    // A herd centre from Stage 1 sightings: the centre of the smallest circle around its sightings.
    internal sealed class Task1Herd
    {
        internal double Latitude { get; }
        internal double Longitude { get; }
        internal int Sightings { get; }
        internal double RadiusMeters { get; }
        internal Task1Herd(double latitude, double longitude, int sightings, double radius)
        { Latitude = latitude; Longitude = longitude; Sightings = sightings; RadiusMeters = radius; }
    }

    // AEAC 2027 Task 1 (CONOPS 5.2.3): Stage 1 deer sightings chained into herd centres, and the survey report
    // text. The Stage 2 deer and their 10 m groups are the geo snapshot set (GeoSnapshotSet, GeoCluster). No host
    // or UI types: this file is in the core set (test-plugin-core).
    internal sealed class Task1Survey
    {
        // A 10 m cluster link plus the error of a sighting from a moving aircraft.
        internal const double HerdLinkMeters = 15;
        internal const string FileSuffix = "_task1_survey.txt";
        private const double EarthRadiusMeters = 6378137, Radians = Math.PI / 180;
        private readonly List<Tuple<double, double>> _sightings = new List<Tuple<double, double>>();

        // Latitude and longitude of each sighting, in click order.
        internal IReadOnlyList<Tuple<double, double>> Sightings => _sightings;

        // Adds a sighting; returns null, or why not.
        internal string AddSighting(double latitude, double longitude)
        {
            if (!GeoMath.Finite(latitude) || !GeoMath.Finite(longitude) || Math.Abs(latitude) > 85 ||
                Math.Abs(longitude) > 180)
            { return "The sighting has no valid position."; }
            _sightings.Add(Tuple.Create(latitude, longitude));
            return null;
        }

        // Sightings 15 m apart or closer share a herd, and the link chains (GeoCluster).
        internal IReadOnlyList<Task1Herd> Herds()
        {
            if (_sightings.Count == 0) { return Array.Empty<Task1Herd>(); }
            var origin = _sightings[0];
            var points = _sightings.Select(item =>
            {
                GeoMath.Offset(origin.Item1, origin.Item2, item.Item1, item.Item2, out double north, out double east);
                return new LocalPoint(north, east);
            }).ToArray();
            return GeoCluster.ConnectedGroups(points, HerdLinkMeters).Select(group => new Task1Herd(
                origin.Item1 + group.North / EarthRadiusMeters / Radians,
                GeoMath.Wrap(origin.Item2 + group.East / (EarthRadiusMeters * Math.Cos(origin.Item1 * Radians)) / Radians),
                group.Members.Count, group.RadiusMeters)).ToArray();
        }

        // The report text in the CONOPS example form: "12 deer total in clusters of 4, 3, 2, 1, 1, and 1."
        // Returns null, or why not. total and sizes come separately so that the sum check means something.
        internal static string ReportText(int total, IReadOnlyList<int> sizes, out string text)
        {
            text = null;
            if (sizes == null || total < 0 || sizes.Any(size => size < 1))
            { return "Each cluster must hold at least one deer."; }
            if (sizes.Sum() != total)
            { return "The clusters hold " + sizes.Sum() + " deer, not the total of " + total + "."; }
            var sorted = sizes.OrderByDescending(size => size).ToArray();
            string clusters;
            if (sorted.Length == 0) { clusters = ""; }
            else if (sorted.Length == 1) { clusters = " in 1 cluster of " + sorted[0]; }
            else if (sorted.Length == 2) { clusters = " in clusters of " + sorted[0] + " and " + sorted[1]; }
            else
            {
                clusters = " in clusters of " + string.Join(", ", sorted.Take(sorted.Length - 1)) + ", and " +
                    sorted[sorted.Length - 1];
            }
            text = total + " deer total" + clusters + ".";
            // TODO(AEAC2027): add the tag list here (AE27-T1-006), e.g. " ID tags: H7, K4, and 3P."
            // TODO(AEAC2027): add the anomaly text here (AE27-T1-006), e.g. " One deer is wearing a hat."
            return null;
        }

        // "<team>_task1_survey.txt"; returns null, or why not.
        internal static string ReportFileName(string team, out string name)
        {
            name = null;
            string trimmed = team?.Trim() ?? "";
            if (trimmed.Length == 0) { return "Enter the team name in Settings → Aircraft."; }
            if (trimmed.IndexOfAny(Path.GetInvalidFileNameChars()) >= 0)
            { return "The team name has a character that a file name cannot hold."; }
            name = trimmed + FileSuffix;
            return null;
        }
    }
}
