// SPDX-License-Identifier: Apache-2.0
using System;
using System.Drawing;
using System.Drawing.Imaging;
using NOMAD.MissionPlanner;

namespace NOMAD.Testing
{
    // Ray-cast field (grass, dirt track, trees, rocks, one walking deer) on ground that rises north by slope, for
    // 3D map captures. A frame gives the camera pose, the rendered image and a model-like relative disparity
    // image, so captures go through the real pooling, scan and map code. Local frame: east, north, up metres
    // from HOME.
    internal static class SplatScene
    {
        internal const double HomeLatitude = 45, HomeLongitude = -73, HomeAltitude = 100;
        internal const int Width = 640, Height = 360, ModelWidth = 518, ModelHeight = 292;
        private const double Radius = 6378137, Radians = Math.PI / 180;
        private static readonly (double East, double North)[] Trees =
            { (-8, 20), (6, 32), (-3, 45), (15, 28), (12, 52), (-16, 38), (20, 44) };
        private static readonly (double East, double North, double Size)[] Rocks =
            { (5, 15, 1.5), (-14, 30, 1.8), (9, 40, 1.1) };

        internal sealed class Frame
        {
            internal GroundCameraEstimate Camera;
            internal Bitmap Image;
            internal float[] Disparity;
            // Image box of the walking deer, as a tracker would report it; null when out of view.
            internal RectangleF? Deer;
        }

        // Flight north at 15 m with the camera 30 degrees down; the heading sweeps and the deer walks east.
        // Ground height above HOME is slope times north metres.
        internal static Frame Render(object epoch, int index, int count, double slope = 0)
        {
            double t = count < 2 ? 0 : index / (double)(count - 1);
            double north = -14 + 22 * t, east = 3 * Math.Sin(t * 5), heading = 10 * Math.Sin(t * 3), pitch = -30;
            double deer = -10 + 20 * t;
            var camera = new GroundCameraEstimate(epoch, HomeLatitude + north / (Radians * Radius),
                HomeLongitude + east / (Radians * Radius * Math.Cos(HomeLatitude * Radians)), HomeAltitude + 15,
                HomeAltitude, pitch, 0, heading, index + 1, "synthetic", 0, HomeLatitude, HomeLongitude);
            var image = new Bitmap(Width, Height, PixelFormat.Format32bppArgb);
            var disparity = new float[ModelWidth * ModelHeight];
            double focal = Width / (2 * Math.Tan(Fov / 2 * Radians));
            var pixels = new int[Width * Height];
            var depths = new double[Width * Height];
            int left = Width, top = Height, right = -1, bottom = -1;
            // Model error: a smooth per-frame scale and tilt plus fine noise, as relative depth models show.
            var noise = new Random(index * 7919 + 1);
            double gain = 1 + .08 * Math.Sin(index * 1.7), tilt = .06 * Math.Cos(index * 2.3);
            for (int y = 0; y < Height; y++)
            {
                for (int x = 0; x < Width; x++)
                {
                    GroundProjection.Rotate(camera, 1, (x + .5 - Width / 2.0) / focal, (y + .5 - Height / 2.0) / focal,
                        out double n, out double e, out double d);
                    double depth = Cast(east, north, 15, e, n, -d, deer, slope, out int colour, out bool isDeer);
                    if (isDeer)
                    {
                        left = Math.Min(left, x); top = Math.Min(top, y);
                        right = Math.Max(right, x); bottom = Math.Max(bottom, y);
                    }
                    pixels[y * Width + x] = colour;
                    depths[y * Width + x] = depth;
                }
            }
            // The model sees the frame at its own input size (nearest pixel).
            for (int y = 0; y < ModelHeight; y++)
            {
                for (int x = 0; x < ModelWidth; x++)
                {
                    double depth = depths[y * Height / ModelHeight * Width + x * Width / ModelWidth];
                    double relative = double.IsInfinity(depth) ? 0 : 10 / depth;
                    double warp = 1 + tilt * (y / (double)ModelHeight - .5);
                    disparity[y * ModelWidth + x] = (float)(relative * gain * warp + .2 + (noise.NextDouble() - .5) * .01);
                }
            }
            var bits = image.LockBits(new Rectangle(0, 0, Width, Height), ImageLockMode.WriteOnly, image.PixelFormat);
            System.Runtime.InteropServices.Marshal.Copy(pixels, 0, bits.Scan0, pixels.Length);
            image.UnlockBits(bits);
            return new Frame { Camera = camera, Image = image, Disparity = disparity,
                Deer = right < 0 ? (RectangleF?)null : new RectangleF(left, top, right - left + 1, bottom - top + 1) };
        }

        internal const int Fov = 80;

        internal static VideoInputProfile Calibration() =>
            new VideoInputProfile { Name = "Synthetic", HorizontalFovDeg = Fov, PitchSign = 1, YawSign = 1 };

        // Forward depth along a ray with unit optical-axis component; infinity for sky. Each object stands on the
        // ground at its own north, so its heights are relative to that ground.
        private static double Cast(double ox, double oy, double oz, double dx, double dy, double dz, double deer,
            double slope, out int colour, out bool isDeer)
        {
            double best = double.PositiveInfinity; colour = Sky(dz); isDeer = false;
            if (dz - slope * dy < -1e-6)
            {
                double t = (slope * oy - oz) / (dz - slope * dy), x = ox + dx * t, y = oy + dy * t;
                if (t > 0 && t < 400) { best = t; colour = Ground(x, y); }
            }
            foreach (var tree in Trees)
            {
                double z = oz - slope * tree.North;
                if (Cylinder(ox - tree.East, oy - tree.North, dx, dy, .35, out double t) && t < best &&
                    z + dz * t > 0 && z + dz * t < 4.5)
                { best = t; colour = Shade(95, 68, 42, Hash(ox + dx * t, z + dz * t * 3)); }
                if (Sphere(ox - tree.East, oy - tree.North, z - 6.5, dx, dy, dz, 2.8, out t) && t < best)
                {
                    best = t; isDeer = false;
                    double h = Hash(Math.Floor((ox + dx * t) * 3),
                        Math.Floor((z + dz * t) * 3) + Math.Floor((oy + dy * t) * 3));
                    colour = Shade(40, 105, 42, h, 40);
                }
            }
            foreach (var rock in Rocks)
            {
                double z = oz - slope * rock.North;
                if (Sphere(ox - rock.East, oy - rock.North, z, dx, dy, dz, rock.Size, out double t) && t < best &&
                    z + dz * t >= 0)
                {
                    best = t;
                    colour = Shade(130, 127, 120, Hash(Math.Floor((ox + dx * t) * 4), Math.Floor((z + dz * t) * 4)), 25);
                }
            }
            if (Box(ox - deer, oy - 24, oz - slope * 24, dx, dy, dz, .7, .3, .6, 1.4, out double hit) && hit < best)
            { best = hit; colour = Shade(150, 100, 60, .5); isDeer = true; }
            return best;
        }

        private static int Ground(double x, double y)
        {
            double track = Math.Abs(x - (.3 * y - 5));
            double grain = Hash(Math.Floor(x * 4), Math.Floor(y * 4));
            double patch = Hash(Math.Floor(x / 3), Math.Floor(y / 3));
            if (track < 1.4) { return Shade(155, 125, 85, grain, 30); }
            return Shade((int)(70 + 35 * patch), (int)(125 + 20 * patch), 52, grain, 28);
        }

        private static int Sky(double up) => Shade((int)(150 + 60 * up), (int)(185 + 40 * up), 230, .5, 0);

        private static int Shade(int red, int green, int blue, double hash, int spread = 18)
        {
            int delta = (int)((hash - .5) * 2 * spread);
            return unchecked((int)0xFF000000) | Clamp(red + delta) << 16 | Clamp(green + delta) << 8 |
                Clamp(blue + delta);
        }

        private static int Clamp(int value) => Math.Max(0, Math.Min(255, value));

        private static double Hash(double a, double b)
        {
            double v = Math.Sin(a * 127.1 + b * 311.7) * 43758.5453;
            return v - Math.Floor(v);
        }

        private static bool Sphere(double ox, double oy, double oz, double dx, double dy, double dz, double r,
            out double t)
        {
            double a = dx * dx + dy * dy + dz * dz, b = 2 * (ox * dx + oy * dy + oz * dz);
            double c = ox * ox + oy * oy + oz * oz - r * r;
            double disc = b * b - 4 * a * c;
            t = disc < 0 ? double.PositiveInfinity : (-b - Math.Sqrt(disc)) / (2 * a);
            return t > 0 && !double.IsInfinity(t);
        }

        private static bool Cylinder(double ox, double oy, double dx, double dy, double r, out double t)
        {
            double a = dx * dx + dy * dy, b = 2 * (ox * dx + oy * dy), c = ox * ox + oy * oy - r * r;
            double disc = b * b - 4 * a * c;
            t = disc < 0 || a < 1e-12 ? double.PositiveInfinity : (-b - Math.Sqrt(disc)) / (2 * a);
            return t > 0 && !double.IsInfinity(t);
        }

        // Axis-aligned box: half sizes hx (east), hy (north); from bottom z0 up to z1.
        private static bool Box(double ox, double oy, double oz, double dx, double dy, double dz, double hx, double hy,
            double z0, double z1, out double t)
        {
            double near = 0, far = double.PositiveInfinity;
            t = double.PositiveInfinity;
            foreach (var (o, d, lo, hi) in new[] { (ox, dx, -hx, hx), (oy, dy, -hy, hy), (oz, dz, z0, z1) })
            {
                if (Math.Abs(d) < 1e-12) { if (o < lo || o > hi) { return false; } continue; }
                double a = (lo - o) / d, b = (hi - o) / d;
                near = Math.Max(near, Math.Min(a, b)); far = Math.Min(far, Math.Max(a, b));
                if (near > far) { return false; }
            }
            t = near;
            return near > 0;
        }
    }
}
