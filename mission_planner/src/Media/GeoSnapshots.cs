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
        // Height of the marked point: HOME altitude plus ground height plus target height.
        internal double AltitudeMslMeters { get; }
        // The click was on the ghost of an earlier mark, so it took that mark's number.
        internal bool Linked { get; }
        internal GeoMark(int number, PointF pixel, double north, double east, double latitude, double longitude,
            double altitudeMsl, bool linked)
        {
            Number = number; Pixel = pixel; North = north; East = east; Latitude = latitude; Longitude = longitude;
            AltitudeMslMeters = altitudeMsl; Linked = linked;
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
        // The camera delay that the frame pose used.
        internal int CameraDelayMs { get; set; }
        internal List<GeoMark> Marks { get; } = new List<GeoMark>();
        // The picture could not be written. NOMAD does not keep its pixels, so no later save can write it.
        internal bool PictureLost { get; set; }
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

    // A marked object projected into a frame: a ghost on a frozen frame, or a marker on the live video.
    internal sealed class GeoGhost
    {
        internal int Number { get; }
        internal PointF Pixel { get; }
        // Metres north and east of this frame's camera, and down from it to the object.
        internal double North { get; }
        internal double East { get; }
        internal double Down { get; }
        // The ring of GeoSnapshotSet.RingMeters around it, in pixels of this frame; empty when part of it does not
        // project.
        internal PointF[] Ring { get; }
        internal GeoGhost(int number, PointF pixel, double north, double east, double down, PointF[] ring)
        { Number = number; Pixel = pixel; North = north; East = east; Down = down; Ring = ring; }
    }

    // One marked object: its position from the frame where its mark is nearest the image centre.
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
        // GNSS position error between frames: the ring drawn around each ghost. A click on the ground this close
        // to a ghost links to it.
        internal const double RingMeters = 2;
        // A click this close to a mark uses it. The player gives this distance in view pixels.
        internal const float PickPixels = 16;
        // A steady hover for a frozen frame: below this ground speed and turn rate.
        internal const double SteadySpeedMetersPerSecond = .8, SteadyRateDegreesPerSecond = 5;
        private const double EarthRadiusMeters = 6378137, Radians = Math.PI / 180;
        // The longest object label.
        internal const int LabelLength = 16;
        private readonly List<GeoSnapshot> _snapshots = new List<GeoSnapshot>();
        private readonly Dictionary<int, string> _labels = new Dictionary<int, string>();
        private readonly HashSet<int> _done = new HashSet<int>();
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

        // Adds a mark at a pixel; returns null, or why not. A click within RingMeters of a ghost on the ground links
        // the mark to that object. pick: the mark distance in image pixels.
        internal string Mark(GeoSnapshot snapshot, VideoInputProfile calibration, PointF pixel, float pick = PickPixels)
        {
            if (snapshot.Marks.Any(mark => Distance(mark.Pixel, pixel) < pick))
            { return "A mark is already there. Right-click a mark to remove it."; }
            if (!GroundProjection.TryProjectLocal(calibration, snapshot.Image, pixel, snapshot.Camera,
                snapshot.TargetHeightMeters, out double north, out double east, out var anchor))
            { return "This point does not meet the ground plane. Click nearer the image centre."; }
            var ghost = Pick(Ghosts(snapshot, calibration), snapshot.Camera, snapshot.Image, calibration, pixel, pick);
            int number = ghost?.Number ?? _nextNumber++;
            snapshot.Marks.Add(new GeoMark(number, pixel, north, east, anchor.Latitude, anchor.Longitude,
                anchor.AltitudeMslMeters, ghost != null));
            return null;
        }

        // Removes the mark nearest the pixel, within pick image pixels; false when there is none.
        internal bool Unmark(GeoSnapshot snapshot, PointF pixel, float pick = PickPixels)
        {
            var mark = snapshot.Marks.Where(item => Distance(item.Pixel, pixel) < pick)
                .OrderBy(item => Distance(item.Pixel, pixel)).FirstOrDefault();
            return mark != null && snapshot.Marks.Remove(mark);
        }

        // Objects marked in other frames but not in this one, inside this frame's image.
        internal IReadOnlyList<GeoGhost> Ghosts(GeoSnapshot snapshot, VideoInputProfile calibration) => Entities()
            .Where(entity => snapshot.Marks.All(mark => mark.Number != entity.Number))
            .Select(entity => Project(entity, snapshot.Camera, snapshot.Image, calibration))
            .Where(ghost => ghost != null).ToArray();

        // Each of the objects inside a live frame, projected with that frame's camera pose.
        internal static IReadOnlyList<GeoGhost> LiveMarkers(IReadOnlyList<GeoEntity> entities,
            GroundCameraEstimate camera, Size image, VideoInputProfile calibration) =>
            entities.Select(entity => Project(entity, camera, image, calibration)).Where(item => item != null)
                .ToArray();

        // The marker that a click is on: within RingMeters on the ground at the marker's own height, or within pick
        // image pixels of its centre (a far or shallow ring is too small to hit). The nearest of them, measured as a
        // part of each limit; null when there is none.
        internal static GeoGhost Pick(IReadOnlyList<GeoGhost> markers, GroundCameraEstimate camera, Size image,
            VideoInputProfile calibration, PointF pixel, float pick = PickPixels)
        {
            GeoGhost best = null;
            double nearest = 1;
            foreach (var marker in markers)
            {
                double score = Distance(pixel, marker.Pixel) / pick;
                double plane = camera.AltitudeMslMeters - camera.HomeAltitudeMslMeters - marker.Down;
                if (GroundProjection.Intersect(calibration, image, pixel, camera, plane, out double north,
                    out double east))
                {
                    score = Math.Min(score, Math.Sqrt((north - marker.North) * (north - marker.North) +
                        (east - marker.East) * (east - marker.East)) / RingMeters);
                }
                if (score <= nearest) { nearest = score; best = marker; }
            }
            return best;
        }

        // An object projected into a frame at its own height (the camera altitude less the altitude of its mark);
        // null when it is outside the image or not below the camera.
        private static GeoGhost Project(GeoEntity entity, GroundCameraEstimate camera, Size image,
            VideoInputProfile calibration)
        {
            GeoMath.Offset(camera.Latitude, camera.Longitude, entity.Mark.Latitude, entity.Mark.Longitude,
                out double north, out double east);
            double down = camera.AltitudeMslMeters - entity.Mark.AltitudeMslMeters;
            if (!(down >= 1) || !GroundProjection.TryProject(calibration, image, camera, north, east, down,
                out var pixel) || pixel.X < 0 || pixel.Y < 0 || pixel.X > image.Width || pixel.Y > image.Height)
            { return null; }
            return new GeoGhost(entity.Number, pixel, north, east, down,
                Circle(camera, image, calibration, north, east, RingMeters, down));
        }

        // The operator label of an object; empty when it has none.
        internal string Label(int number) => _labels.TryGetValue(number, out string label) ? label : "";

        internal bool Done(int number) => _done.Contains(number);

        // Sets the label of an object (trimmed, at most LabelLength characters); returns null, or why not.
        internal string SetLabel(int number, string text)
        {
            string label = (text ?? "").Trim();
            if (label.Length > LabelLength) { return "A label has at most " + LabelLength + " characters."; }
            if (label.Any(char.IsControl)) { return "A label is one line of text, without tabs."; }
            if (Entities().All(entity => entity.Number != number)) { return "Object " + number + " is not marked."; }
            if (label.Length == 0) { _labels.Remove(number); } else { _labels[number] = label; }
            return null;
        }

        internal void SetDone(int number, bool done)
        {
            if (done) { _done.Add(number); } else { _done.Remove(number); }
        }

        // "#3" or "#3 doe".
        internal string Name(int number) => Label(number).Length == 0 ? "#" + number : "#" + number + " " +
            Label(number);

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
                entities.Select(entity => entity.Snapshot.Number).ToArray(),
                entities.Select(entity => entity.Number).ToArray());

        // A group circle in the pixels of a snapshot.
        internal PointF[] GroupCircle(GeoSnapshot snapshot, VideoInputProfile calibration, GeoGroup group)
        {
            var origin = _snapshots[0].Camera;
            GeoMath.Offset(origin.Latitude, origin.Longitude, snapshot.Camera.Latitude, snapshot.Camera.Longitude,
                out double north, out double east);
            return Circle(snapshot.Camera, snapshot.Image, calibration, group.North - north, group.East - east,
                group.RadiusMeters, snapshot.HeightAboveTargetMeters);
        }

        // A point for each object and a circle around each group of two or more, for the Flight Data map.
        internal IReadOnlyList<MapPin> MapPins(IReadOnlyList<GeoEntity> entities, GeoClusterReport report)
        {
            var pins = entities.Select(entity => new MapPin(entity.Mark.Latitude, entity.Mark.Longitude, 0,
                Name(entity.Number), done: Done(entity.Number))).ToList();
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

        // The outline of a ground circle (around a point north and east of the camera, down metres below it) in the
        // pixels of a frame; empty when a point of it does not project, so no outline closes across a gap.
        private static PointF[] Circle(GroundCameraEstimate camera, Size image, VideoInputProfile calibration,
            double north, double east, double radius, double down)
        {
            var points = new PointF[48];
            for (int step = 0; step < points.Length; step++)
            {
                double angle = step * 7.5 * Radians;
                if (!GroundProjection.TryProject(calibration, image, camera, north + radius * Math.Cos(angle),
                    east + radius * Math.Sin(angle), down, out points[step])) { return Array.Empty<PointF>(); }
            }
            return points;
        }

        private static float CentreDistance(GeoSnapshot snapshot, GeoMark mark) =>
            Distance(mark.Pixel, new PointF(snapshot.Image.Width / 2f, snapshot.Image.Height / 2f));

        private static float Distance(PointF first, PointF second) =>
            (float)Math.Sqrt((first.X - second.X) * (first.X - second.X) + (first.Y - second.Y) * (first.Y - second.Y));

        private static string Text(double value) => value.ToString("0.0", CultureInfo.InvariantCulture);
    }
}
