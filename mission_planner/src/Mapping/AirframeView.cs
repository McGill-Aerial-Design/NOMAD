// SPDX-License-Identifier: Apache-2.0
using System;
using System.Drawing;

namespace NOMAD.MissionPlanner
{
    // How one video frame sees the aircraft body: the lens field of view and image shape, the camera and aircraft
    // attitudes. Converts between image points (fractions of the width and height, from the top left) and directions
    // fixed to the aircraft body. The same camera model as the obstacle scan.
    internal sealed class AirframeView
    {
        private const double Radians = Math.PI / 180;
        // Camera axes in body axes (forward, right, down), and half the image size one unit ahead of the lens.
        private readonly double[] _forward, _right, _down;
        private readonly double _halfWidth, _halfHeight;

        // Body azimuth where the gimbal points. Near straight up or down the optical axis has almost no level part,
        // so the camera down axis (level there) takes over and the pointing stays steady.
        internal double Pointing { get; }

        internal AirframeView(Size image, VideoInputProfile lens, GroundCameraEstimate camera, BodyAttitude body)
        {
            _halfWidth = Math.Tan(lens.HorizontalFovDeg * Radians / 2);
            _halfHeight = _halfWidth * image.Height / image.Width;
            var forward = Earth(camera, 1, 0, 0);
            var down = Earth(camera, 0, 0, 1);
            _forward = ToBody(forward, body);
            _right = ToBody(Earth(camera, 0, lens.YawSign, 0), body);
            _down = ToBody(Earth(camera, 0, 0, lens.PitchSign), body);
            double up = Math.Max(-1, Math.Min(1, -forward[2])), level = Math.Sqrt(1 - up * up);
            var pointing = ToBody(new[] { forward[0] * level + down[0] * up, forward[1] * level + down[1] * up, 0 }, body);
            Pointing = Math.Atan2(pointing[1], pointing[0]) / Radians;
        }

        internal static double VerticalFovDegrees(Size image, VideoInputProfile lens) =>
            2 * Math.Atan(Math.Tan(lens.HorizontalFovDeg * Radians / 2) * image.Height / image.Width) / Radians;

        // Body azimuth (clockwise from the nose) and elevation (up positive) of an image point, in degrees.
        internal void Direction(double x, double y, out double azimuth, out double elevation)
        {
            double right = (2 * x - 1) * _halfWidth, down = (2 * y - 1) * _halfHeight;
            double ahead = _forward[0] + right * _right[0] + down * _down[0];
            double side = _forward[1] + right * _right[1] + down * _down[1];
            double below = _forward[2] + right * _right[2] + down * _down[2];
            azimuth = Math.Atan2(side, ahead) / Radians;
            elevation = Math.Atan2(-below, Math.Sqrt(ahead * ahead + side * side)) / Radians;
        }

        // The image point that shows a body direction (forward, right, down); false when it is out of view.
        internal bool TryPoint(double[] direction, out double x, out double y)
        {
            double ahead = Dot(direction, _forward);
            x = (Dot(direction, _right) / ahead / _halfWidth + 1) / 2;
            y = (Dot(direction, _down) / ahead / _halfHeight + 1) / 2;
            return ahead > 0 && x >= 0 && x < 1 && y >= 0 && y < 1;
        }

        private static double Dot(double[] a, double[] b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

        // A camera-axis vector in earth axes (north, east, down).
        private static double[] Earth(GroundCameraEstimate camera, double forward, double right, double down)
        {
            GroundProjection.Rotate(camera, forward, right, down, out double north, out double east, out double vertical);
            return new[] { north, east, vertical };
        }

        // An earth vector in body axes: undo yaw, then pitch, then roll (ArduPilot's Z-Y-X order).
        private static double[] ToBody(double[] earth, BodyAttitude body)
        {
            double yaw = body.YawDegrees * Radians, pitch = body.PitchDegrees * Radians;
            double roll = body.RollDegrees * Radians;
            double x = Math.Cos(yaw) * earth[0] + Math.Sin(yaw) * earth[1];
            double y = -Math.Sin(yaw) * earth[0] + Math.Cos(yaw) * earth[1];
            double below = Math.Sin(pitch) * x + Math.Cos(pitch) * earth[2];
            return new[] { Math.Cos(pitch) * x - Math.Sin(pitch) * earth[2],
                Math.Cos(roll) * y + Math.Sin(roll) * below, -Math.Sin(roll) * y + Math.Cos(roll) * below };
        }
    }
}
