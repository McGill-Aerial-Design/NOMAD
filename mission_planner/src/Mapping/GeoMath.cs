// SPDX-License-Identifier: Apache-2.0
using System;

namespace NOMAD.MissionPlanner
{
    // Angle, flat-earth and number checks shared by the camera projection, the obstacle memory, the follow law
    // and the path planner. No host or UI types: this file is in the core set (test-plugin-core).
    internal static class GeoMath
    {
        private const double EarthRadiusMeters = 6378137, Radians = Math.PI / 180;

        internal static double Wrap(double degrees) => Math.Atan2(Math.Sin(degrees * Radians),
            Math.Cos(degrees * Radians)) / Radians;

        // Flat-earth north and east metres from one point to another, scaled at the first latitude.
        internal static void Offset(double fromLatitude, double fromLongitude, double toLatitude, double toLongitude,
            out double north, out double east)
        {
            north = (toLatitude - fromLatitude) * Radians * EarthRadiusMeters;
            east = Wrap(toLongitude - fromLongitude) * Radians * EarthRadiusMeters * Math.Cos(fromLatitude * Radians);
        }

        internal static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
