// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;

namespace NOMAD.MissionPlanner
{
    // Pure follow law: hold a horizontal standoff from a ground target along the line of sight, add the
    // target's own velocity, clamp speed. Altitude is held (vz = 0); yaw faces the target.
    internal static class TargetFollowLaw
    {
        private const double EarthRadiusMeters = 6378137, Radians = Math.PI / 180;

        internal static bool TryVelocity(double aircraftLatitude, double aircraftLongitude, double targetLatitude,
            double targetLongitude, double targetNorth, double targetEast, double standoffMeters, double maximumSpeed,
            double gain, out double north, out double east, out double yawDegrees)
        {
            north = east = yawDegrees = 0;
            if (!Finite(aircraftLatitude, aircraftLongitude, targetLatitude, targetLongitude, targetNorth, targetEast,
                standoffMeters, maximumSpeed, gain) || Math.Abs(aircraftLatitude) > 85 || Math.Abs(targetLatitude) > 85 ||
                standoffMeters < 5 || standoffMeters > 300 || maximumSpeed <= 0 || maximumSpeed > 15 ||
                gain <= 0 || gain > 2) { return false; }
            GeoMath.Offset(aircraftLatitude, aircraftLongitude, targetLatitude, targetLongitude,
                out double dn, out double de);
            double range = Math.Sqrt(dn * dn + de * de);
            if (range < .5 || range > 1000) { return false; }
            double closing = gain * (range - standoffMeters);
            north = closing * dn / range + targetNorth;
            east = closing * de / range + targetEast;
            double speed = Math.Sqrt(north * north + east * east);
            if (speed > maximumSpeed) { north *= maximumSpeed / speed; east *= maximumSpeed / speed; }
            yawDegrees = Math.Atan2(de, dn) / Radians;
            return true;
        }

        // Projection noise swings the bearing, most at close range. Ignore small changes and turn at a bounded
        // rate, so the aircraft yaw does not chase noise or outrun the gimbal tracking loop.
        internal const double YawDeadbandDegrees = 5, YawRateDegrees = 30;
        // The gimbal counters aircraft yaw from the same rate budget it uses to follow the target in the image
        // (Settings → Video tracking rate). The aircraft turns at 70% of that rate at most, so the gimbal keeps up
        // and keeps 30% to centre the target.
        internal const double GimbalYawShare = .7;

        internal static double YawRate(double trackingMaxRateDegSec) =>
            Math.Min(YawRateDegrees, GimbalYawShare * trackingMaxRateDegSec);

        internal static double NextYaw(double? previousDegrees, double bearingDegrees, double seconds,
            double rateDegrees = YawRateDegrees)
        {
            if (!previousDegrees.HasValue || !GeoMath.Finite(previousDegrees.Value))
            { return GeoMath.Wrap(bearingDegrees); }
            double error = GeoMath.Wrap(bearingDegrees - previousDegrees.Value);
            if (Math.Abs(error) <= YawDeadbandDegrees) { return previousDegrees.Value; }
            double step = rateDegrees * Math.Max(0, Math.Min(.5, seconds));
            return GeoMath.Wrap(previousDegrees.Value + Math.Max(-step, Math.Min(step, error)));
        }

        // The camera has seen only what is in front of it: never move backwards or outside its view.
        // Velocity outside a cone of halfAngle around the camera heading is cut; a backward command becomes a hold.
        internal static void LimitToView(double north, double east, double cameraHeadingDegrees, double halfAngleDegrees,
            out double limitedNorth, out double limitedEast)
        {
            limitedNorth = limitedEast = 0;
            if (!Finite(north, east, cameraHeadingDegrees, halfAngleDegrees) || halfAngleDegrees <= 0) { return; }
            double heading = cameraHeadingDegrees * Radians;
            double along = north * Math.Cos(heading) + east * Math.Sin(heading);
            if (along <= 0) { return; }
            double cross = -north * Math.Sin(heading) + east * Math.Cos(heading);
            double limit = along * Math.Tan(Math.Min(80, halfAngleDegrees) * Radians);
            cross = Math.Max(-limit, Math.Min(limit, cross));
            limitedNorth = along * Math.Cos(heading) - cross * Math.Sin(heading);
            limitedEast = along * Math.Sin(heading) + cross * Math.Cos(heading);
        }

        // Moves a target point along the line of sight to a nearer range (for the depth range cross-check).
        internal static void AtRange(double fromLatitude, double fromLongitude, double toLatitude, double toLongitude,
            double rangeMeters, out double latitude, out double longitude)
        {
            GeoMath.Offset(fromLatitude, fromLongitude, toLatitude, toLongitude, out double north,
                out double east);
            double scale = rangeMeters / Math.Max(1e-6, Math.Sqrt(north * north + east * east));
            latitude = fromLatitude + north * scale / (Radians * EarthRadiusMeters);
            longitude = fromLongitude + east * scale / (Radians * EarthRadiusMeters * Math.Cos(fromLatitude * Radians));
        }

        // A hidden target keeps its last measured velocity for a bounded time and distance. False when it was
        // standing still, the time or distance limit is spent, or the inputs are not finite. With 0.5 m projection
        // noise, a still target reads 0.33 m/s at most and a 1.2 m/s walker 0.87 m/s at least (tests).
        internal const double PredictSeconds = 4, PredictMeters = 25, PredictMinimumSpeed = .6;

        internal static bool Predict(double latitude, double longitude, double north, double east, double seconds,
            out double predictedLatitude, out double predictedLongitude)
        {
            predictedLatitude = latitude; predictedLongitude = longitude;
            double speed = Math.Sqrt(north * north + east * east);
            if (!Finite(latitude, longitude, north, east, seconds) || Math.Abs(latitude) > 85 || seconds < 0 ||
                seconds > PredictSeconds || speed < PredictMinimumSpeed || speed * seconds > PredictMeters)
            { return false; }
            predictedLatitude = latitude + north * seconds / (Radians * EarthRadiusMeters);
            predictedLongitude = longitude +
                east * seconds / (Radians * EarthRadiusMeters * Math.Cos(latitude * Radians));
            return true;
        }

        internal static double Range(double fromLatitude, double fromLongitude, double toLatitude, double toLongitude)
        {
            GeoMath.Offset(fromLatitude, fromLongitude, toLatitude, toLongitude, out double north,
                out double east);
            return Math.Sqrt(north * north + east * east);
        }

        private static bool Finite(params double[] values)
        {
            foreach (double value in values) { if (!GeoMath.Finite(value)) { return false; } }
            return true;
        }
    }

    // Target ground velocity: the least-squares slope of the positions of the last 2 s. With per-frame projection
    // jitter (about 0.5 m) at 30 Hz, a still target reads 0.33 m/s at most that way; the earlier average of 0.5 s
    // differences read up to 2 m/s. No velocity before 1.8 s of positions: a shorter fit is too noisy (about
    // 0.9 m/s over 0.5 s). A gap or impossible jump restarts it.
    internal sealed class TargetVelocityEstimate
    {
        private const double MaximumSpeed = 25, Window = 2, Baseline = 1.8, Gap = 1.5;
        // North and east metres from the first position, with Stopwatch ticks, oldest first.
        private readonly List<(double North, double East, long Ticks)> _positions = new List<(double, double, long)>();
        private double _latitude, _longitude;
        internal double North { get; private set; }
        internal double East { get; private set; }

        internal void Update(double latitude, double longitude, long ticks)
        {
            if (_positions.Count == 0) { _latitude = latitude; _longitude = longitude; }
            GeoMath.Offset(_latitude, _longitude, latitude, longitude, out double north, out double east);
            if (_positions.Count > 0)
            {
                var last = _positions[_positions.Count - 1];
                double seconds = Seconds(ticks - last.Ticks);
                if (seconds <= 0) { return; }
                double step = Math.Sqrt((north - last.North) * (north - last.North) +
                    (east - last.East) * (east - last.East));
                if (seconds > Gap || step / Math.Max(seconds, .5) > MaximumSpeed)
                { Reset(); Update(latitude, longitude, ticks); return; }
            }
            _positions.Add((north, east, ticks));
            while (Seconds(ticks - _positions[0].Ticks) > Window) { _positions.RemoveAt(0); }
            North = East = 0;
            if (Seconds(ticks - _positions[0].Ticks) < Baseline) { return; }
            double meanTime = _positions.Average(p => Seconds(p.Ticks - ticks));
            double meanNorth = _positions.Average(p => p.North), meanEast = _positions.Average(p => p.East);
            double spread = 0;
            foreach (var p in _positions)
            {
                double time = Seconds(p.Ticks - ticks) - meanTime;
                spread += time * time; North += time * (p.North - meanNorth); East += time * (p.East - meanEast);
            }
            North /= spread; East /= spread;
        }

        internal void Reset() { North = East = 0; _positions.Clear(); }

        private static double Seconds(long ticks) => ticks / (double)Stopwatch.Frequency;
    }
}
