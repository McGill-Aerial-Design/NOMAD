// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;
using GMap.NET;
using GMap.NET.WindowsForms;
using GMap.NET.WindowsForms.Markers;

namespace NOMAD.MissionPlanner
{
    // A point (RadiusMeters 0) or a circle to show on the Flight Data map. A done point is green, others amber.
    internal sealed class MapPin
    {
        internal double Latitude { get; }
        internal double Longitude { get; }
        internal double RadiusMeters { get; }
        internal string Label { get; }
        internal bool Warned { get; }
        internal bool Done { get; }
        internal MapPin(double latitude, double longitude, double radius, string label, bool warned = false,
            bool done = false)
        {
            Latitude = latitude; Longitude = longitude; RadiusMeters = radius; Label = label; Warned = warned;
            Done = done;
        }
    }

    // Read-only pins on Mission Planner's Flight Data map: one overlay, no click handlers and no commands. The operator
    // uses Mission Planner's own map menu (for example Fly To Here) to act on a pin. The plugin attaches the overlay
    // once the map exists and removes it on exit; until then Show only keeps the pins.
    // ponytail: one pin set, from the player that changed its snapshots last; add an owner key when two players
    // with geo snapshots must show pins at the same time.
    internal static class FlightDataPins
    {
        internal const string OverlayId = "NOMAD pins";
        private static GMapControl _map;
        private static GMapOverlay _overlay;
        private static IReadOnlyList<MapPin> _pins = Array.Empty<MapPin>();

        internal static void Attach(GMapControl map)
        {
            Detach();
            if (map == null || map.IsDisposed) { return; }
            _map = map;
            _overlay = new GMapOverlay(OverlayId);
            map.Overlays.Add(_overlay);
            Draw();
        }

        internal static void Detach()
        {
            var map = _map; var overlay = _overlay;
            _map = null; _overlay = null;
            if (map == null || overlay == null || map.IsDisposed) { return; }
            Clear(overlay);
            map.Overlays.Remove(overlay);
            map.Invalidate();
        }

        // Replaces every pin. Call on the map's UI thread.
        internal static void Show(IReadOnlyList<MapPin> pins)
        {
            _pins = pins?.ToArray() ?? Array.Empty<MapPin>();
            Draw();
        }

        private static void Draw()
        {
            var overlay = _overlay;
            if (overlay == null || _map == null || _map.IsDisposed) { return; }
            Clear(overlay);
            foreach (var pin in _pins)
            {
                var point = new PointLatLng(pin.Latitude, pin.Longitude);
                if (pin.RadiusMeters <= 0)
                {
                    var type = pin.Done ? GMarkerGoogleType.green_small : GMarkerGoogleType.orange_small;
                    overlay.Markers.Add(new GMarkerGoogle(point, type)
                    { IsHitTestVisible = false, ToolTipText = pin.Label, ToolTipMode = MarkerTooltipMode.Always });
                    continue;
                }
                var color = pin.Warned ? Color.Orange : Color.LimeGreen;
                overlay.Polygons.Add(new GMapPolygon(Circle(pin), pin.Label)
                {
                    IsHitTestVisible = false, Stroke = new Pen(color, 2), Fill = new SolidBrush(Color.FromArgb(30, color)),
                });
            }
            _map?.Invalidate();
        }

        // Removes the pins and frees their pens, brushes and marker images.
        private static void Clear(GMapOverlay overlay)
        {
            foreach (var polygon in overlay.Polygons)
            { polygon.Stroke?.Dispose(); polygon.Fill?.Dispose(); polygon.Dispose(); }
            foreach (var marker in overlay.Markers) { marker.Dispose(); }
            overlay.Markers.Clear();
            overlay.Polygons.Clear();
        }

        // 36 points on a flat-earth circle around the pin.
        internal static List<PointLatLng> Circle(MapPin pin)
        {
            const double EarthRadiusMeters = 6378137, Radians = Math.PI / 180;
            var points = new List<PointLatLng>();
            for (int step = 0; step < 36; step++)
            {
                double angle = step * 10 * Radians;
                double north = pin.RadiusMeters * Math.Cos(angle), east = pin.RadiusMeters * Math.Sin(angle);
                points.Add(new PointLatLng(pin.Latitude + north / EarthRadiusMeters / Radians,
                    pin.Longitude + east / (EarthRadiusMeters * Math.Cos(pin.Latitude * Radians)) / Radians));
            }
            return points;
        }
    }
}
