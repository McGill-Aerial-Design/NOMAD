// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Globalization;
using System.Linq;

namespace NOMAD.MissionPlanner
{
    // One operator mark on a frozen frame. Marks of the same object in different frames share its number.
    internal sealed class GeoMark
    {
        internal int Number { get; }
        internal PointF Pixel { get; }
        // Metres north and east of the point below the camera, at the snapshot's target height.
        internal double North { get; }
        internal double East { get; }
        internal double Latitude { get; }
        internal double Longitude { get; }
        // The click was on the ghost of an earlier mark, so it took that mark's number.
        internal bool Linked { get; }
        internal GeoMark(int number, PointF pixel, double north, double east, double latitude, double longitude,
            bool linked)
        {
            Number = number; Pixel = pixel; North = north; East = east; Latitude = latitude; Longitude = longitude;
            Linked = linked;
        }
    }

    // A frozen frame: the camera pose at the frame time (less the camera delay) and the marks on it. The pixels stay
    // with the player, which saves them when it freezes the frame.
    internal sealed class GeoSnapshot
    {
        internal int Number { get; }
        internal GroundCameraEstimate Camera { get; }
        internal Size Image { get; }
        internal long Sequence { get; }
        internal DateTime ReceivedUtc { get; }
        internal double TargetHeightMeters { get; }
        // The hover indicator at the freeze, and its problems (empty in a steady hover).
        internal string Hover { get; }
        internal IReadOnlyList<string> HoverIssues { get; }
        internal List<GeoMark> Marks { get; } = new List<GeoMark>();
        internal GeoSnapshot(int number, GroundCameraEstimate camera, Size image, long sequence, DateTime receivedUtc,
            double targetHeight, string hover, IReadOnlyList<string> hoverIssues)
        {
            Number = number; Camera = camera; Image = image; Sequence = sequence; ReceivedUtc = receivedUtc;
            TargetHeightMeters = targetHeight; Hover = hover; HoverIssues = hoverIssues;
        }

        // Camera height above the plane of the marks.
        internal double HeightAboveTargetMeters => Camera.AltitudeMslMeters - Camera.HomeAltitudeMslMeters -
            Camera.GroundHeightAboveHomeMeters - TargetHeightMeters;
    }

    // A mark of an earlier frame, projected into this one.
    internal sealed class GeoGhost
    {
        internal int Number { get; }
        internal PointF Pixel { get; }
        // The ring of GeoSnapshotSet.RingMeters around it, in pixels of this frame.
        internal PointF[] Ring { get; }
        internal GeoGhost(int number, PointF pixel, PointF[] ring) { Number = number; Pixel = pixel; Ring = ring; }
    }

    // One marked object: its position from the frame where its mark is nearest the image centre.
    // TODO(AEAC2027): the survey branch keeps per-object tag and note fields beside this, keyed by Number.
    internal sealed class GeoEntity
    {
        internal int Number { get; }
        internal GeoSnapshot Snapshot { get; }
        internal GeoMark Mark { get; }
        // Metres north and east of the first snapshot's camera. Two objects from the same frame keep their exact
        // distance in that frame: GNSS position and heading errors cancel. Objects from different frames carry them.
        internal LocalPoint Position { get; }
        internal GeoEntity(int number, GeoSnapshot snapshot, GeoMark mark, LocalPoint position)
        { Number = number; Snapshot = snapshot; Mark = mark; Position = position; }
    }

    // Frozen frames and their marks, and the groups of the marked objects. No UI: the player owns one.
    internal sealed class GeoSnapshotSet
    {
        // GNSS position error between frames: the ring drawn around each ghost.
        internal const double RingMeters = 2;
        // A click this close to a mark, or to a ghost (or inside its ring), uses it.
        internal const float PickPixels = 16;
        // A steady hover for a frozen frame: below this ground speed and turn rate.
        internal const double SteadySpeedMetersPerSecond = .8, SteadyRateDegreesPerSecond = 5;
        private const double EarthRadiusMeters = 6378137, Radians = Math.PI / 180;
        private readonly List<GeoSnapshot> _snapshots = new List<GeoSnapshot>();
        private int _nextNumber = 1;
        internal IReadOnlyList<GeoSnapshot> Snapshots => _snapshots;

        internal GeoSnapshot Add(GroundCameraEstimate camera, Size image, long sequence, DateTime receivedUtc,
            double targetHeight, string hover, IReadOnlyList<string> hoverIssues)
        {
            var snapshot = new GeoSnapshot(_snapshots.Count + 1, camera, image, sequence, receivedUtc, targetHeight,
                hover, hoverIssues);
            _snapshots.Add(snapshot);
            return snapshot;
        }

        // Adds a mark at a pixel; returns null, or why not. A click on a ghost links the mark to that object.
        internal string Mark(GeoSnapshot snapshot, VideoInputProfile calibration, PointF pixel)
        {
            if (snapshot.Marks.Any(mark => Distance(mark.Pixel, pixel) < PickPixels))
            { return "A mark is already there. Right-click a mark to remove it."; }
            if (!GroundProjection.TryProjectLocal(calibration, snapshot.Image, pixel, snapshot.Camera,
                snapshot.TargetHeightMeters, out double north, out double east, out var anchor))
            { return "This point does not meet the ground plane. Click nearer the image centre."; }
            var ghost = Ghosts(snapshot, calibration)
                .Where(item => Distance(item.Pixel, pixel) <= Math.Max(PickPixels, RingPixels(item)))
                .OrderBy(item => Distance(item.Pixel, pixel)).FirstOrDefault();
            int number = ghost?.Number ?? _nextNumber++;
            snapshot.Marks.Add(new GeoMark(number, pixel, north, east, anchor.Latitude, anchor.Longitude,
                ghost != null));
            return null;
        }

        // Removes the mark nearest the pixel, within PickPixels; false when there is none.
        internal bool Unmark(GeoSnapshot snapshot, PointF pixel)
        {
            var mark = snapshot.Marks.Where(item => Distance(item.Pixel, pixel) < PickPixels)
                .OrderBy(item => Distance(item.Pixel, pixel)).FirstOrDefault();
            return mark != null && snapshot.Marks.Remove(mark);
        }

        // Objects marked in other frames but not in this one, where this frame sees them.
        internal IReadOnlyList<GeoGhost> Ghosts(GeoSnapshot snapshot, VideoInputProfile calibration)
        {
            var ghosts = new List<GeoGhost>();
            foreach (var entity in Entities())
            {
                if (snapshot.Marks.Any(mark => mark.Number == entity.Number)) { continue; }
                GeoMath.Offset(snapshot.Camera.Latitude, snapshot.Camera.Longitude, entity.Mark.Latitude,
                    entity.Mark.Longitude, out double north, out double east);
                if (!GroundProjection.TryProject(calibration, snapshot.Image, snapshot.Camera, north, east,
                    snapshot.HeightAboveTargetMeters, out var pixel)) { continue; }
                ghosts.Add(new GeoGhost(entity.Number, pixel, Circle(snapshot, calibration, north, east, RingMeters)));
            }
            return ghosts;
        }

        // Every marked object, in number order.
        internal IReadOnlyList<GeoEntity> Entities()
        {
            if (_snapshots.Count == 0) { return Array.Empty<GeoEntity>(); }
            var origin = _snapshots[0].Camera;
            return _snapshots.SelectMany(snapshot => snapshot.Marks.Select(mark => new { snapshot, mark }))
                .GroupBy(item => item.mark.Number).OrderBy(group => group.Key)
                .Select(group =>
                {
                    var best = group.OrderBy(item => CentreDistance(item.snapshot, item.mark)).First();
                    GeoMath.Offset(origin.Latitude, origin.Longitude, best.snapshot.Camera.Latitude,
                        best.snapshot.Camera.Longitude, out double north, out double east);
                    return new GeoEntity(group.Key, best.snapshot, best.mark,
                        new LocalPoint(north + best.mark.North, east + best.mark.East));
                }).ToArray();
        }

        // The groups of the objects (GeoCluster: linked within 10 m). A near pair from two frames says so.
        internal GeoClusterReport Groups(IReadOnlyList<GeoEntity> entities) =>
            GeoCluster.Analyze(entities.Select(entity => entity.Position).ToArray(), GeoCluster.DefaultRadiusMeters,
                entities.Select(entity => entity.Snapshot.Number).ToArray());

        // A group circle in the pixels of a snapshot.
        internal PointF[] GroupCircle(GeoSnapshot snapshot, VideoInputProfile calibration, GeoGroup group)
        {
            var origin = _snapshots[0].Camera;
            GeoMath.Offset(origin.Latitude, origin.Longitude, snapshot.Camera.Latitude, snapshot.Camera.Longitude,
                out double north, out double east);
            return Circle(snapshot, calibration, group.North - north, group.East - east, group.RadiusMeters);
        }

        // A point for each object and a circle around each group of two or more, for the Flight Data map.
        internal IReadOnlyList<MapPin> MapPins(IReadOnlyList<GeoEntity> entities, GeoClusterReport report)
        {
            var pins = entities.Select(entity => new MapPin(entity.Mark.Latitude, entity.Mark.Longitude, 0,
                "#" + entity.Number)).ToList();
            if (_snapshots.Count == 0) { return pins; }
            var origin = _snapshots[0].Camera;
            for (int index = 0; index < report.Connected.Count; index++)
            {
                var group = report.Connected[index];
                if (group.RadiusMeters <= 0) { continue; }
                double latitude = origin.Latitude + group.North / EarthRadiusMeters / Radians;
                double longitude = GeoMath.Wrap(origin.Longitude + group.East /
                    (EarthRadiusMeters * Math.Cos(origin.Latitude * Radians)) / Radians);
                pins.Add(new MapPin(latitude, longitude, group.RadiusMeters, "Group " + (index + 1) + ": " +
                    group.Members.Count, group.Warned));
            }
            return pins;
        }

        // The hover indicator: ground speed, turn rate, ground height source and mount pose source. issues lists
        // what is not a steady hover with a measured ground; empty when all is good.
        internal static string Hover(double speed, double rate, GroundCameraEstimate camera, string cameraGap,
            out IReadOnlyList<string> issues)
        {
            var problems = new List<string>();
            if (!GeoMath.Finite(speed)) { problems.Add("no ground speed"); }
            else if (speed > SteadySpeedMetersPerSecond) { problems.Add("moving " + Text(speed) + " m/s"); }
            if (!GeoMath.Finite(rate)) { problems.Add("no turn rate"); }
            else if (rate > SteadyRateDegreesPerSecond) { problems.Add("turning " + Text(rate) + "°/s"); }
            if (camera == null) { problems.Add("no camera pose (" + (cameraGap ?? "unknown") + ")"); }
            else if (camera.GroundSource?.StartsWith("HOME level", StringComparison.Ordinal) != false)
            { problems.Add("ground height is HOME level, not measured"); }
            issues = problems;
            string ground = camera == null ? "none" : camera.GroundSource ?? "unknown";
            string mount = camera == null ? "none" :
                camera.Source?.Contains("command") == true ? "NOMAD command" : "autopilot report";
            return "Hover " + (GeoMath.Finite(speed) ? Text(speed) : "?") + " m/s, " +
                (GeoMath.Finite(rate) ? Text(rate) : "?") + "°/s; ground: " + ground + "; mount: " + mount;
        }

        // The outline of a ground circle (around a point north and east of the camera) in the pixels of a snapshot.
        // Points that do not project are left out.
        private static PointF[] Circle(GeoSnapshot snapshot, VideoInputProfile calibration, double north, double east,
            double radius)
        {
            var points = new List<PointF>();
            for (int step = 0; step < 48; step++)
            {
                double angle = step * 7.5 * Radians;
                if (GroundProjection.TryProject(calibration, snapshot.Image, snapshot.Camera,
                    north + radius * Math.Cos(angle), east + radius * Math.Sin(angle), snapshot.HeightAboveTargetMeters,
                    out var pixel)) { points.Add(pixel); }
            }
            return points.ToArray();
        }

        private static float RingPixels(GeoGhost ghost) =>
            ghost.Ring.Length == 0 ? 0 : ghost.Ring.Max(point => Distance(point, ghost.Pixel));

        private static float CentreDistance(GeoSnapshot snapshot, GeoMark mark) =>
            Distance(mark.Pixel, new PointF(snapshot.Image.Width / 2f, snapshot.Image.Height / 2f));

        private static float Distance(PointF first, PointF second) =>
            (float)Math.Sqrt((first.X - second.X) * (first.X - second.X) + (first.Y - second.Y) * (first.Y - second.Y));

        private static string Text(double value) => value.ToString("0.0", CultureInfo.InvariantCulture);
    }
}
