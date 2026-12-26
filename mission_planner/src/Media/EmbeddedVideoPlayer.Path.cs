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
        private static readonly Media.Brush RouteFill = WpfTheme.Brush(NOMADTheme.OVERLAY_ROUTE, 70);
        private static readonly Media.Pen RouteEdge = Pen(WpfTheme.Brush(NOMADTheme.OVERLAY_ROUTE, 220), 1.5);
        private static readonly Media.Pen ColumnHalo = Pen(Media.Color.FromArgb(150, 0, 0, 0), 5);
        private static readonly Media.Pen ColumnNear = Pen(WpfTheme.Error, 3);
        private static readonly Media.Pen ColumnFar = Pen(WpfTheme.Warning, 2, true);

        private void PaintPlannedPath(VideoSurface surface, Media.DrawingContext graphics)
        {
            PaintGoToGoal(surface, graphics);
            var route = _flightFollow?.Active == true ? _flightFollow.Route : _goTo?.Active == true ? _goTo.Route : null;
            var frame = _displayedVideoFrame;
            var camera = frame?.Fresh == true && frame.Motion?.IsCurrent == true ? frame.Motion.Camera : null;
            long now = Stopwatch.GetTimestamp();
            if (route == null || frame?.Fresh != true ||
                (now - route.Ticks) / (double)Stopwatch.Frequency > RouteFreshSeconds) { return; }
            var area = VideoGeometry.ImageRectangle(frame.Image.Size, surface.Viewport);
            // Below the fly follow badge.
            if (camera == null)
            {
                DrawLabel(surface, graphics, "Planned path not shown: " + (frame.Motion?.CameraGap ?? "no camera pose"),
                    WpfTheme.Warning, area.X + area.Width / 2, area.Y + 36, .5, 0, area);
                return;
            }
            if (!DrawRoute(graphics, route, _map, now / (double)Stopwatch.Frequency, camera, _input, frame.Image.Size,
                area) || route.EastNorth.Count > 0) { return; }
            if (_goTo?.Active == true) { return; } // the badge says why fly to here yaws or holds
            DrawLabel(surface, graphics, "Fly follow holding: no path inside the camera view. " +
                "Stop and fly around by hand", WpfTheme.Error, area.X + area.Width / 2, area.Y + 36, .5, 0, area);
        }

        // Draws the route and the map's obstacle columns over the image rectangle area, projected with camera.
        // False when the route belongs to another map epoch than the camera.
        internal static bool DrawRoute(Media.DrawingContext graphics, FollowRoute route, ObstacleMemory map,
            double seconds, GroundCameraEstimate camera, VideoInputProfile calibration, Size image, RectangleF area)
        {
            if (!map.TryLocal(route.Epoch, camera.Latitude, camera.Longitude,
                camera.AltitudeMslMeters - camera.HomeAltitudeMslMeters, out double east, out double north,
                out double up)) { return false; }
            WpfPoint Shown(PointF pixel) =>
                At(area.X + pixel.X * area.Width / image.Width, area.Y + pixel.Y * area.Height / image.Height);
            WpfPoint? Pixel(double pointEast, double pointNorth, double height) =>
                GroundProjection.TryProject(calibration, image, camera, pointNorth - north, pointEast - east,
                    up - height, out PointF pixel) ? Shown(pixel) : (WpfPoint?)null;
            graphics.PushClip(new Media.RectangleGeometry(ToRect(area)));
            foreach (var cell in map.ObstaclesWithAge(east, north, PathPlanner.RadiusMeters, seconds))
            {
                // A camera that looks down has the top of a close, tall obstacle behind it: the part in front stays.
                if (!GroundProjection.TryProjectColumn(calibration, image, camera, cell[1] - north, cell[0] - east,
                    up - cell[3], up - cell[2], out PointF foot, out PointF head)) { continue; }
                WpfPoint bottom = Shown(foot), top = Shown(head);
                bool bounds = RouteDistance(route.EastNorth, cell[0], cell[1]) <= PathPlanner.ComfortMeters;
                // An older cell fades, so a column seen just now stands out from one seen seconds ago.
                graphics.PushOpacity(ColumnOpacity(cell[4]));
                graphics.DrawLine(ColumnHalo, bottom, top);
                graphics.DrawLine(bounds ? ColumnNear : ColumnFar, bottom, top);
                graphics.Pop();
            }
            PaintRibbon(graphics, Ribbon(route.EastNorth, camera.GroundHeightAboveHomeMeters, Pixel));
            graphics.Pop();
            return true;
        }

        // Column opacity for a cell of this age: full at 0 s, 35 % at the obstacle memory limit.
        private static double ColumnOpacity(double ageSeconds) =>
            1 - .65 * Math.Max(0, Math.Min(1, ageSeconds / ObstacleMemory.MemorySeconds));

        // One outline per run of path samples that project into the image: left edge forward, then right edge back.
        // A sample that does not project ends the run, so no outline bridges a part of the path out of view.
        internal static List<List<WpfPoint>> Ribbon(IReadOnlyList<double[]> path, double ground,
            Func<double, double, double, WpfPoint?> pixel)
        {
            var runs = new List<List<WpfPoint>>();
            var left = new List<WpfPoint>();
            var right = new List<WpfPoint>();
            void EndRun()
            {
                if (left.Count >= 2) { right.Reverse(); left.AddRange(right); runs.Add(left); }
                left = new List<WpfPoint>(); right = new List<WpfPoint>();
            }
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
                    if (l == null || r == null) { EndRun(); continue; }
                    left.Add(l.Value); right.Add(r.Value);
                }
            }
            EndRun();
            return runs;
        }

        private static void PaintRibbon(Media.DrawingContext graphics, List<List<WpfPoint>> outlines)
        {
            if (outlines.Count == 0) { return; }
            var ribbon = new Media.StreamGeometry();
            using (var draw = ribbon.Open())
            {
                foreach (var outline in outlines)
                {
                    draw.BeginFigure(outline[0], true, true);
                    draw.PolyLineTo(outline.GetRange(1, outline.Count - 1), true, false);
                }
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
