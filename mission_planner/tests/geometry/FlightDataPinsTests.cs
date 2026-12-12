// SPDX-License-Identifier: Apache-2.0
using System;
using System.Linq;
using GMap.NET.WindowsForms;
using NOMAD.MissionPlanner;

// The read-only pin overlay on a detached GMap control: pins kept before the map exists, drawn once it attaches,
// replaced as a set, never hit-testable, and removed on detach.
internal static class FlightDataPinsTests
{
    internal static void Run(Action<bool, string> check)
    {
        FlightDataPins.Show(new[] { new MapPin(45, -75, 0, "#1"), new MapPin(45, -75.0001, 0, "#2"),
            new MapPin(45, -75, 10, "Group 1: 2", true) });
        using (var map = new GMapControl())
        {
            FlightDataPins.Attach(map);
            var overlay = map.Overlays.SingleOrDefault(item => item.Id == FlightDataPins.OverlayId);
            check(overlay != null && overlay.Markers.Count == 2 && overlay.Polygons.Count == 1,
                "pins shown before the map attached are drawn once it attaches");
            check(overlay.Markers.All(marker => !marker.IsHitTestVisible) &&
                overlay.Polygons.All(polygon => !polygon.IsHitTestVisible), "map pins never take mouse input");
            var circle = overlay.Polygons[0].Points;
            check(circle.Count == 36 && circle.All(point => Math.Abs(Math.Sqrt(
                Math.Pow((point.Lat - 45) * Math.PI / 180 * 6378137, 2) +
                Math.Pow((point.Lng + 75) * Math.PI / 180 * 6378137 * Math.Cos(45 * Math.PI / 180), 2)) - 10) < .01),
                "a group circle is 10 m around its centre");
            var oldPen = overlay.Polygons[0].Stroke;
            FlightDataPins.Show(new[] { new MapPin(45, -75, 0, "#3") });
            check(overlay.Markers.Count == 1 && overlay.Polygons.Count == 0 && overlay.Markers[0].ToolTipText == "#3",
                "a new pin set replaces the old one");
            bool freed;
            try { var width = oldPen.Width; freed = false; }
            catch (ArgumentException) { freed = true; }
            check(freed, "a replaced group circle kept its pen");
            FlightDataPins.Detach();
            check(map.Overlays.All(item => item.Id != FlightDataPins.OverlayId), "detach removes the overlay");
            FlightDataPins.Show(new MapPin[0]);
            check(map.Overlays.Count(item => item.Id == FlightDataPins.OverlayId) == 0, "a detached map gets no pins");
        }
    }
}
