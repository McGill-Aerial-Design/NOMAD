// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System;
using System.Drawing;
using System.Drawing.Imaging;
using System.IO;
using System.Threading.Tasks;

namespace NOMAD.MissionPlanner
{
    // A pinhole view for one frame size. Each output pixel's ray goes through the forward lens model to a fisheye
    // pixel (no polynomial inversion). Bilinear sampling; rays outside the fisheye image are black.
    internal sealed class LensRectifier
    {
        private const int BandRows = 16;
        internal readonly int Width, Height;
        private readonly int[] _source;    // Index of the top-left source pixel, or -1 outside the fisheye image.
        private readonly ushort[] _weight; // Fractions in 1/256 pixel: x in the low byte, y in the high byte.

        internal LensRectifier(FisheyeLens lens, int fovDeg, int width, int height)
        {
            MediaWire.PixelBytes(width, height);
            if (Math.Abs(width / (double)height / (lens.Width / (double)lens.Height) - 1) > FisheyeLens.AspectTolerance)
            { throw new InvalidDataException(MediaWire.LensAspectMismatch); }
            string problem = lens.Problem(fovDeg, width, height);
            if (problem != null) { throw new InvalidDataException(problem); }
            Width = width; Height = height;
            _source = new int[width * height];
            _weight = new ushort[width * height];
            // The calibration scales by width. OpenCV puts pixel centres on integer coordinates.
            double scale = width / (double)lens.Width;
            double fx = lens.Fx * scale, fy = lens.Fy * scale;
            double cx = (lens.Cx + 0.5) * scale - 0.5, cy = (lens.Cy + 0.5) * scale - 0.5;
            // The output is the pinhole model of every consumer: focal from width and HFOV, centre at the middle.
            double focal = width / (2 * Math.Tan(fovDeg * Math.PI / 360));
            Parallel.For(0, height, row =>
            {
                double b = (row + 0.5 - height / 2.0) / focal;
                for (int column = 0; column < width; column++)
                {
                    double a = (column + 0.5 - width / 2.0) / focal, r = Math.Sqrt(a * a + b * b);
                    double radial = r < 1e-12 ? 1 : lens.Distort(Math.Atan(r)) / r;
                    double u = fx * radial * a + cx, v = fy * radial * b + cy;
                    int at = row * width + column;
                    if (!(u >= 0 && v >= 0 && u < width - 1 && v < height - 1)) { _source[at] = -1; continue; }
                    int x = (int)u, y = (int)v;
                    _source[at] = y * width + x;
                    _weight[at] = (ushort)((int)((u - x) * 256) | (int)((v - y) * 256) << 8);
                }
            });
        }

        // A new pooled frame; the caller still owns and disposes the source frame.
        internal Bitmap Rectify(Bitmap frame)
        {
            if (frame.Width != Width || frame.Height != Height)
            { throw new InvalidDataException("Media dimensions changed."); }
            var output = MediaPixels.Blank(Width, Height);
            var area = new Rectangle(0, 0, Width, Height);
            try
            {
                var from = frame.LockBits(area, ImageLockMode.ReadOnly, PixelFormat.Format32bppArgb);
                try
                {
                    var to = output.LockBits(area, ImageLockMode.WriteOnly, PixelFormat.Format32bppArgb);
                    try { Sample(from, to); }
                    finally { output.UnlockBits(to); }
                }
                finally { frame.UnlockBits(from); }
            }
            catch { MediaPixels.Dispose(output); throw; }
            return output;
        }

        private unsafe void Sample(BitmapData from, BitmapData to)
        {
            if (from.Stride != Width * 4 || to.Stride != Width * 4)
            { throw new InvalidDataException("Invalid media stride."); }
            IntPtr source = from.Scan0, target = to.Scan0;
            Parallel.For(0, (Height + BandRows - 1) / BandRows, band =>
            {
                uint* pixels = (uint*)source, output = (uint*)target;
                int end = Math.Min(Height, (band + 1) * BandRows) * Width;
                for (int at = band * BandRows * Width; at < end; at++)
                {
                    int index = _source[at];
                    if (index < 0) { output[at] = 0xFF000000u; continue; }
                    uint wx = _weight[at] & 0xFFu, wy = (uint)_weight[at] >> 8;
                    uint top = Blend(pixels[index], pixels[index + 1], wx);
                    uint bottom = Blend(pixels[index + Width], pixels[index + Width + 1], wx);
                    output[at] = Blend(top, bottom, wy);
                }
            });
        }

        // Each 8-bit channel of p and q blended; weight is q's share in 1/256 (0 to 255).
        private static uint Blend(uint p, uint q, uint weight)
        {
            uint keep = 256 - weight;
            uint blueRed = (((p & 0x00FF00FFu) * keep + (q & 0x00FF00FFu) * weight) >> 8) & 0x00FF00FFu;
            uint alphaGreen = ((p >> 8 & 0x00FF00FFu) * keep + (q >> 8 & 0x00FF00FFu) * weight) & 0xFF00FF00u;
            return blueRed | alphaGreen;
        }
    }
}
