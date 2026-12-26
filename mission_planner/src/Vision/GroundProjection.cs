// SPDX-License-Identifier: Apache-2.0
using System;
using System.Drawing;
using static NOMAD.MissionPlanner.GeoMath;

namespace NOMAD.MissionPlanner
{
    // These are camera estimates and search hints, never evidence that a target was visually found.
    internal sealed class GroundAreaAnchor
    {
        internal object Epoch { get; }
        internal double Latitude { get; }
        internal double Longitude { get; }
        internal double AltitudeMslMeters { get; }
        internal GroundAreaAnchor(object epoch, double latitude, double longitude, double altitudeMsl)
        { Epoch = epoch; Latitude = latitude; Longitude = longitude; AltitudeMslMeters = altitudeMsl; }
    }

    internal static class GroundProjection
    {
        private const double EarthRadiusMeters = 6378137, Radians = Math.PI / 180, MaximumRangeMeters = 5000;

        internal static bool TryCreateAnchor(VideoInputProfile calibration, Size image, PointF pixel,
            GroundCameraEstimate camera, double planeHeightAboveHomeMeters, out GroundAreaAnchor anchor)
        {
            anchor = null;
            return Intersect(calibration, image, pixel, camera, planeHeightAboveHomeMeters, out double north,
                out double east) && TryAnchor(camera, north, east, planeHeightAboveHomeMeters, out anchor);
        }

        // Where the ray of a pixel meets a plane targetHeightMeters above the ground below the camera
        // (GroundHeightAboveHomeMeters): metres north and east of the point below the camera, and its anchor.
        // A target height of the clicked surface (not 0) removes the radial error of a click on a raised object.
        internal static bool TryProjectLocal(VideoInputProfile calibration, Size image, PointF pixel,
            GroundCameraEstimate camera, double targetHeightMeters, out double north, out double east,
            out GroundAreaAnchor anchor)
        {
            north = east = 0; anchor = null;
            if (camera == null || !Finite(targetHeightMeters) || Math.Abs(targetHeightMeters) > 100) { return false; }
            double plane = camera.GroundHeightAboveHomeMeters + targetHeightMeters;
            return Intersect(calibration, image, pixel, camera, plane, out north, out east) &&
                TryAnchor(camera, north, east, plane, out anchor);
        }

        // Where the ray of a pixel meets a plane planeHeightAboveHomeMeters above HOME: metres north and east of the
        // point below the camera. False for a ray less than 5° below the horizon or a point over 5 km away.
        internal static bool Intersect(VideoInputProfile calibration, Size image, PointF pixel,
            GroundCameraEstimate camera, double planeHeightAboveHomeMeters, out double north, out double east)
        {
            north = east = 0;
            if (!Valid(calibration, image, camera) || !Finite(pixel.X) || !Finite(pixel.Y) ||
                pixel.X < 0 || pixel.Y < 0 || pixel.X > image.Width || pixel.Y > image.Height ||
                !Finite(planeHeightAboveHomeMeters) || Math.Abs(planeHeightAboveHomeMeters) > 10000) { return false; }
            double height = camera.AltitudeMslMeters - camera.HomeAltitudeMslMeters - planeHeightAboveHomeMeters;
            if (height < 1 || height > MaximumRangeMeters) { return false; }
            double focal = image.Width / (2 * Math.Tan(calibration.HorizontalFovDeg * Radians / 2));
            double right = (pixel.X - image.Width / 2.0) / focal * calibration.YawSign;
            double down = (pixel.Y - image.Height / 2.0) / focal * calibration.PitchSign;
            Rotate(camera, 1, right, down, out north, out east, out double vertical);
            double length = Math.Sqrt(north * north + east * east + vertical * vertical);
            if (vertical / length < Math.Sin(5 * Radians)) { return false; }
            double distance = height / vertical;
            north *= distance; east *= distance;
            return Math.Sqrt(north * north + east * east) <= MaximumRangeMeters;
        }

        private static bool TryAnchor(GroundCameraEstimate camera, double north, double east,
            double planeHeightAboveHomeMeters, out GroundAreaAnchor anchor)
        {
            anchor = null;
            double latitude = camera.Latitude + north / EarthRadiusMeters / Radians;
            double longitude = Wrap(camera.Longitude + east /
                (EarthRadiusMeters * Math.Cos(camera.Latitude * Radians)) / Radians);
            if (Math.Abs(latitude) > 85) { return false; }
            anchor = new GroundAreaAnchor(camera.Epoch, latitude, longitude,
                camera.HomeAltitudeMslMeters + planeHeightAboveHomeMeters);
            return true;
        }

        internal static bool TryProjectAnchor(VideoInputProfile calibration, Size image, GroundAreaAnchor anchor,
            GroundCameraEstimate camera, out PointF pixel)
        {
            pixel = PointF.Empty;
            if (!Valid(calibration, image, camera) || anchor == null || !ReferenceEquals(anchor.Epoch, camera.Epoch) ||
                !Finite(anchor.Latitude) || Math.Abs(anchor.Latitude) > 85 || !Finite(anchor.Longitude) ||
                Math.Abs(anchor.Longitude) > 180 || !Finite(anchor.AltitudeMslMeters)) { return false; }
            Offset(camera.Latitude, camera.Longitude, anchor.Latitude, anchor.Longitude, out double north,
                out double east);
            double down = camera.AltitudeMslMeters - anchor.AltitudeMslMeters;
            if (Math.Sqrt(north * north + east * east) > MaximumRangeMeters || Math.Abs(down) > MaximumRangeMeters)
            { return false; }
            return TryProject(calibration, image, camera, north, east, down, out pixel);
        }

        // Image pixel of a point north, east and down metres from the camera; false behind or beside the camera.
        internal static bool TryProject(VideoInputProfile calibration, Size image, GroundCameraEstimate camera,
            double north, double east, double down, out PointF pixel)
        {
            pixel = PointF.Empty;
            return Valid(calibration, image, camera) && Project(calibration, image, camera, north, east, down, out pixel);
        }

        // Image ends of an upright column: the pixels of its foot and top, footDown and topDown metres below the camera.
        // An end behind or beside the camera is cut 87° from the view axis, which is outside the widest image (170°).
        // False when no part of the column is in front of the camera.
        internal static bool TryProjectColumn(VideoInputProfile calibration, Size image, GroundCameraEstimate camera,
            double north, double east, double footDown, double topDown, out PointF foot, out PointF top)
        {
            foot = top = PointF.Empty;
            if (!Valid(calibration, image, camera)) { return false; }
            Rotate(camera, 1, 0, 0, out double fn, out double fe, out double fd);
            double level = north * fn + east * fe;
            double nearest = Math.Max(.11, Math.Sqrt(north * north + east * east) / 20);
            bool footCut = level + footDown * fd < nearest, topCut = level + topDown * fd < nearest;
            if (footCut && topCut) { return false; }
            double cut = (nearest - level) / fd;
            return Project(calibration, image, camera, north, east, footCut ? cut : footDown, out foot) &&
                Project(calibration, image, camera, north, east, topCut ? cut : topDown, out top);
        }

        // Image shift of a distant static point at a pixel when the camera turns from one pose to the next. It uses
        // orientation only, so it needs no position. False without a calibrated camera or across a pose epoch.
        internal static bool TryRotationShift(VideoInputProfile calibration, Size image, GroundCameraEstimate before,
            GroundCameraEstimate after, PointF pixel, out PointF shift)
        {
            shift = PointF.Empty;
            if (!Oriented(calibration, image, before) || !Oriented(calibration, image, after) ||
                !ReferenceEquals(before.Epoch, after.Epoch) || !Finite(pixel.X) || !Finite(pixel.Y)) { return false; }
            double focal = image.Width / (2 * Math.Tan(calibration.HorizontalFovDeg * Radians / 2));
            Rotate(before, 1, (pixel.X - image.Width / 2.0) / focal * calibration.YawSign,
                (pixel.Y - image.Height / 2.0) / focal * calibration.PitchSign, out double north, out double east,
                out double down);
            if (!Project(calibration, image, after, north, east, down, out var moved)) { return false; }
            shift = new PointF(moved.X - pixel.X, moved.Y - pixel.Y);
            return true;
        }

        private static bool Project(VideoInputProfile calibration, Size image, GroundCameraEstimate camera,
            double north, double east, double down, out PointF pixel)
        {
            pixel = PointF.Empty;
            Rotate(camera, 1, 0, 0, out double fn, out double fe, out double fd);
            Rotate(camera, 0, 1, 0, out double rn, out double re, out double rd);
            Rotate(camera, 0, 0, 1, out double dn, out double de, out double dd);
            double forward = north * fn + east * fe + down * fd;
            if (forward <= .1) { return false; }
            double focal = image.Width / (2 * Math.Tan(calibration.HorizontalFovDeg * Radians / 2));
            double x = image.Width / 2.0 + focal * (north * rn + east * re + down * rd) /
                forward * calibration.YawSign;
            double y = image.Height / 2.0 + focal * (north * dn + east * de + down * dd) /
                forward * calibration.PitchSign;
            if (!Finite(x) || !Finite(y) || Math.Abs(x) > 1e7 || Math.Abs(y) > 1e7) { return false; }
            pixel = new PointF((float)x, (float)y);
            return true;
        }

        private static bool Valid(VideoInputProfile calibration, Size image, GroundCameraEstimate camera) =>
            Oriented(calibration, image, camera) && Finite(camera.Latitude) && Math.Abs(camera.Latitude) <= 85 &&
            Finite(camera.Longitude) && Math.Abs(camera.Longitude) <= 180 &&
            Finite(camera.AltitudeMslMeters) && Finite(camera.HomeAltitudeMslMeters);

        private static bool Oriented(VideoInputProfile calibration, Size image, GroundCameraEstimate camera) =>
            calibration?.TrackingCalibrated == true && image.Width > 0 && image.Height > 0 &&
            calibration.HorizontalFovDeg >= 5 && calibration.HorizontalFovDeg <= 170 &&
            Math.Abs(calibration.PitchSign) == 1 && Math.Abs(calibration.YawSign) == 1 && camera?.Epoch != null &&
            Finite(camera.PitchDegrees) && Math.Abs(camera.PitchDegrees) <= 90 &&
            Finite(camera.RollDegrees) && Math.Abs(camera.RollDegrees) <= 180 && Finite(camera.HeadingDegrees);

        internal static void Rotate(GroundCameraEstimate camera, double forward, double right, double down,
            out double north, out double east, out double vertical)
        {
            double roll = camera.RollDegrees * Radians, pitch = camera.PitchDegrees * Radians;
            double yaw = camera.HeadingDegrees * Radians;
            double rolledRight = Math.Cos(roll) * right - Math.Sin(roll) * down;
            double rolledDown = Math.Sin(roll) * right + Math.Cos(roll) * down;
            double horizontal = Math.Cos(pitch) * forward + Math.Sin(pitch) * rolledDown;
            vertical = -Math.Sin(pitch) * forward + Math.Cos(pitch) * rolledDown;
            north = Math.Cos(yaw) * horizontal - Math.Sin(yaw) * rolledRight;
            east = Math.Sin(yaw) * horizontal + Math.Cos(yaw) * rolledRight;
        }
    }

    internal sealed class VideoHeadingEstimate
    {
        internal float RelativeDegrees { get; }
        internal string Source { get; }
        internal bool Estimated => true;
        internal long ReceivedTicks { get; }
        internal VideoHeadingEstimate(float relativeDegrees, string source, long receivedTicks)
        { RelativeDegrees = relativeDegrees; Source = source; ReceivedTicks = receivedTicks; }
        internal PointF RingOffset => RingPoint(RelativeDegrees);
        internal static PointF RingPoint(double degrees) => new PointF((float)Math.Sin(degrees * Math.PI / 180),
            (float)-Math.Cos(degrees * Math.PI / 180));
    }
}
