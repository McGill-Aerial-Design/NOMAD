// SPDX-License-Identifier: Apache-2.0
using System;
using System.Drawing;
using System.Linq;
using NOMAD.MissionPlanner;

internal static partial class VideoLifetimeTests
{
    private static readonly VideoInputProfile GeoCalibration =
        new VideoInputProfile { TrackingCalibrated = true, HorizontalFovDeg = 100 };
    private static readonly Size GeoImage = new Size(1920, 1080);

    // A camera 25 m above flat ground (HOME at 100 m, ground at HOME level).
    private static GroundCameraEstimate GeoCamera(object epoch, double latitude, double longitude, double pitch,
        double roll, double heading, double ground = 0) =>
        new GroundCameraEstimate(epoch, latitude, longitude, 125 + ground, 100, pitch, roll, heading, 1, "test",
            ground, groundSource: "downward rangefinder");

    private static void GroundProjectionTargetHeight()
    {
        var epoch = new object();
        var pixels = new[] { new PointF(960, 540), new PointF(100, 80), new PointF(1820, 1000), new PointF(300, 900),
            new PointF(1700, 150) };
        foreach (double pitch in new[] { -90.0, -87 })
        {
            foreach (double roll in new[] { -5.0, 0, 5 })
            {
                for (double heading = 0; heading < 360; heading += 30)
                {
                    var camera = GeoCamera(epoch, 45, -75, pitch, roll, heading, 3);
                    foreach (double target in new[] { 0.0, 1 })
                    {
                        foreach (var pixel in pixels)
                        {
                            Check(GroundProjection.TryProjectLocal(GeoCalibration, GeoImage, pixel, camera, target,
                                out double north, out double east, out var anchor) &&
                                GroundProjection.TryProject(GeoCalibration, GeoImage, camera, north, east, 25 - target,
                                out var back) && Distance(pixel, back) < .01,
                                "Pixel to ground to pixel failed at pitch " + pitch + ", roll " + roll + ", heading " +
                                heading + ", target " + target + ", pixel " + pixel);
                            GroundProjection.TryCreateAnchor(GeoCalibration, GeoImage, pixel, camera, 3 + target,
                                out var expected);
                            Check(anchor.Latitude == expected.Latitude && anchor.Longitude == expected.Longitude &&
                                anchor.AltitudeMslMeters == 103 + target, "The local anchor differs from TryCreateAnchor");
                        }
                    }
                }
            }
        }
        var nadir = GeoCamera(epoch, 45, -75, -90, 0, 0);
        Check(GroundProjection.TryProjectLocal(GeoCalibration, GeoImage, new PointF(960, 540), nadir, 0,
            out double n0, out double e0, out _) && Math.Abs(n0) < 1e-9 && Math.Abs(e0) < 1e-9,
            "The image centre at nadir is not the point below the camera");

        // A raised surface 1 m above the ground, 10 m from the point below the camera: projected to the ground it
        // reads 25/24 too far (4.2 %); projected to its own height it is exact.
        Check(GroundProjection.TryProject(GeoCalibration, GeoImage, nadir, 8, 6, 24, out var raised),
            "The raised surface is not in the image");
        GroundProjection.TryProjectLocal(GeoCalibration, GeoImage, raised, nadir, 0, out double gn, out double ge, out _);
        Check(Math.Abs(Math.Sqrt(gn * gn + ge * ge) - 10 * 25 / 24.0) < 1e-6,
            "Ground projection of the raised surface lost its expected radial error: " + Math.Sqrt(gn * gn + ge * ge));
        Check(GroundProjection.TryProjectLocal(GeoCalibration, GeoImage, raised, nadir, 1, out double tn, out double te,
            out _) && Math.Abs(tn - 8) < 1e-6 && Math.Abs(te - 6) < 1e-6,
            "A 1 m target height did not remove the radial error: " + tn + ", " + te);

        var uncalibrated = new VideoInputProfile { TrackingCalibrated = false, HorizontalFovDeg = 100 };
        Check(!GroundProjection.TryProjectLocal(uncalibrated, GeoImage, new PointF(960, 540), nadir, 0, out _, out _,
            out _), "An uncalibrated camera projected a pixel");
        Check(!GroundProjection.TryProjectLocal(GeoCalibration, GeoImage, new PointF(960, 540),
            GeoCamera(epoch, 45, -75, -1, 0, 0), 0, out _, out _, out _), "A shallow ray was projected");
        foreach (double target in new[] { 24.5, double.NaN, -200 })
        {
            Check(!GroundProjection.TryProjectLocal(GeoCalibration, GeoImage, new PointF(960, 540), nadir, target,
                out _, out _, out _), "Target height " + target + " was accepted");
        }
        Check(!GroundProjection.TryProjectLocal(GeoCalibration, GeoImage, new PointF(960, 540), null, 0, out _, out _,
            out _), "A missing camera pose was accepted");
    }
}
