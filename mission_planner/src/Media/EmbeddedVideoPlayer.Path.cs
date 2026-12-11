// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using Media = System.Windows.Media;
using WpfPoint = System.Windows.Point;

namespace NOMAD.MissionPlanner
{
    public partial class EmbeddedVideoPlayer
    {
        // Fly follow's latest plan, drawn into the displayed frame with that frame's own camera pose (not the newest
        // telemetry, so it does not swim by the camera delay): the path as a ribbon on the ground as wide as the
        // planner's clearance corridor, and a column from the ground to the top of each mapped obstacle cell within
        // the planning radius, red where it bounds the path. Only while fly follow runs and the plan is fresh.
        private const double RouteFreshSeconds = .5, RouteSampleMeters = 1;
        private static readonly Media.Brush RouteFill = Frozen(Media.Color.FromArgb(70, 0, 200, 255));
        private static readonly Media.Pen RouteEdge = Pen(Media.Color.FromArgb(220, 0, 200, 255), 1.5);
        private static readonly Media.Pen ColumnHalo = Pen(Media.Color.FromArgb(150, 0, 0, 0), 5);
        private static readonly Media.Pen ColumnNear = Pen(WpfTheme.Error, 3);
        private static readonly Media.Pen ColumnFar = Pen(WpfTheme.Warning, 2);

        private void PaintPlannedPath(VideoSurface surface, Media.DrawingContext graphics)
        {
            var route = _flightFollow?.Active == true ? _flightFollow.Route : null;
            var frame = _displayedVideoFrame;
            var camera = frame?.Fresh == true && frame.Motion?.IsCurrent == true ? frame.Motion.Camera : null;
            long now = Stopwatch.GetTimestamp();
            if (route == null || camera == null || (now - route.Ticks) / (double)Stopwatch.Frequency > RouteFreshSeconds)
            { return; }
            var area = VideoGeometry.ImageRectangle(frame.Image.Size, surface.Viewport);
            if (!DrawRoute(graphics, route, _map, now / (double)Stopwatch.Frequency, camera, _input, frame.Image.Size,
                area) || route.EastNorth.Count > 0) { return; }
            var text = OverlayText(surface, "Fly follow: no path inside the camera view; holding", WpfTheme.Error);
            graphics.DrawText(text, new WpfPoint(area.X + (area.Width - text.Width) / 2, area.Y + 8));
        }

        // Draws the route and the map's obstacle columns over the image rectangle area, projected with camera.
        // False when the route belongs to another map epoch than the camera.
        internal static bool DrawRoute(Media.DrawingContext graphics, FollowRoute route, ObstacleMemory map,
            double seconds, GroundCameraEstimate camera, VideoInputProfile calibration, Size image, RectangleF area)
        {
            if (!map.TryLocal(route.Epoch, camera.Latitude, camera.Longitude,
                camera.AltitudeMslMeters - camera.HomeAltitudeMslMeters, out double east, out double north,
                out double up)) { return false; }
            WpfPoint? Pixel(double pointEast, double pointNorth, double height)
            {
                if (!GroundProjection.TryProject(calibration, image, camera, pointNorth - north, pointEast - east,
                    up - height, out PointF pixel)) { return null; }
                return At(area.X + pixel.X * area.Width / image.Width, area.Y + pixel.Y * area.Height / image.Height);
            }
            graphics.PushClip(new Media.RectangleGeometry(ToRect(area)));
            foreach (var cell in map.Obstacles(seconds))
            {
                double dx = cell[0] - east, dy = cell[1] - north;
                if (Math.Sqrt(dx * dx + dy * dy) > PathPlanner.RadiusMeters) { continue; }
                var bottom = Pixel(cell[0], cell[1], cell[3]);
                var top = Pixel(cell[0], cell[1], cell[2]);
                if (bottom == null || top == null) { continue; }
                bool bounds = RouteDistance(route.EastNorth, cell[0], cell[1]) <= PathPlanner.ComfortMeters;
                graphics.DrawLine(ColumnHalo, bottom.Value, top.Value);
                graphics.DrawLine(bounds ? ColumnNear : ColumnFar, bottom.Value, top.Value);
            }
            PaintRibbon(graphics, Ribbon(route.EastNorth, camera.GroundHeightAboveHomeMeters, Pixel));
            graphics.Pop();
            return true;
        }

        // Left edge forward, then right edge back, for the path samples from the aircraft that project into the image.
        private static List<WpfPoint> Ribbon(IReadOnlyList<double[]> path, double ground,
            Func<double, double, double, WpfPoint?> pixel)
        {
            var left = new List<WpfPoint>();
            var right = new List<WpfPoint>();
            for (int index = 1; index < path.Count; index++)
            {
                double de = path[index][0] - path[index - 1][0], dn = path[index][1] - path[index - 1][1];
                double length = Math.Sqrt(de * de + dn * dn);
                if (length < 1e-6) { continue; }
                double across = PathPlanner.ClearanceMeters / length;
                for (double step = 0; step <= length; step += RouteSampleMeters)
                {
                    double e = path[index - 1][0] + de * step / length, n = path[index - 1][1] + dn * step / length;
                    var l = pixel(e - dn * across, n + de * across, ground);
                    var r = pixel(e + dn * across, n - de * across, ground);
                    if (l == null || r == null) { continue; }
                    left.Add(l.Value); right.Add(r.Value);
                }
            }
            right.Reverse();
            left.AddRange(right);
            return left;
        }

        private static void PaintRibbon(Media.DrawingContext graphics, List<WpfPoint> outline)
        {
            if (outline.Count < 4) { return; }
            var ribbon = new Media.StreamGeometry();
            using (var draw = ribbon.Open())
            {
                draw.BeginFigure(outline[0], true, true);
                draw.PolyLineTo(outline.GetRange(1, outline.Count - 1), true, false);
            }
            ribbon.Freeze();
            graphics.DrawGeometry(RouteFill, RouteEdge, ribbon);
        }

        // Horizontal distance from (east, north) to the nearest path segment.
        private static double RouteDistance(IReadOnlyList<double[]> path, double east, double north)
        {
            double nearest = double.PositiveInfinity;
            for (int index = 1; index < path.Count; index++)
            {
                double de = path[index][0] - path[index - 1][0], dn = path[index][1] - path[index - 1][1];
                double squared = de * de + dn * dn;
                double t = squared > 0 ? Math.Max(0, Math.Min(1,
                    ((east - path[index - 1][0]) * de + (north - path[index - 1][1]) * dn) / squared)) : 0;
                nearest = Math.Min(nearest, Math.Sqrt(Math.Pow(east - path[index - 1][0] - t * de, 2) +
                    Math.Pow(north - path[index - 1][1] - t * dn, 2)));
            }
            return nearest;
        }

        private static Media.Brush Frozen(Media.Color color)
        {
            var brush = new Media.SolidColorBrush(color);
            brush.Freeze();
            return brush;
        }
    }
}
