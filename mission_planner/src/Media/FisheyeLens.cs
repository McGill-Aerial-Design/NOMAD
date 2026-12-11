// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System;
using System.Drawing;
using System.Drawing.Imaging;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Threading.Tasks;
using Newtonsoft.Json.Linq;

namespace NOMAD.MissionPlanner
{
    // An OpenCV fisheye (Kannala-Brandt) calibration. A ray at angle theta from the axis lands at radius
    // f * theta_d from (cx, cy), with theta_d = theta (1 + k1 t^2 + k2 t^4 + k3 t^6 + k4 t^8). The media worker
    // rectifies each frame once to a pinhole image, so every consumer keeps the pinhole model.
    internal sealed class FisheyeLens
    {
        internal const int MaximumFovDeg = 120;
        // The lens travels with the pipeline text: a shared receiver compares it, and the worker splits it off.
        private const string Marker = "\nlens:";
        internal readonly int Width, Height;
        internal readonly double Fx, Fy, Cx, Cy, K1, K2, K3, K4;

        internal FisheyeLens(int width, int height, double fx, double fy, double cx, double cy,
            double k1, double k2, double k3, double k4)
        {
            Width = width; Height = height; Fx = fx; Fy = fy; Cx = cx; Cy = cy; K1 = k1; K2 = k2; K3 = k3; K4 = k4;
        }

        internal double Distort(double theta)
        {
            double t2 = theta * theta;
            return theta * (1 + t2 * (K1 + t2 * (K2 + t2 * (K3 + t2 * K4))));
        }

        internal bool Same(FisheyeLens other) => other != null && Width == other.Width && Height == other.Height &&
            Fx == other.Fx && Fy == other.Fy && Cx == other.Cx && Cy == other.Cy &&
            K1 == other.K1 && K2 == other.K2 && K3 == other.K3 && K4 == other.K4;

        // Null when this lens makes a pinhole image of fovDeg for frames of this size; otherwise the reason.
        internal string Problem(int fovDeg, int width, int height)
        {
            if (Width < 1 || Height < 1 || Width > 16384 || Height > 16384 || width < 1 || height < 1)
            { return "The lens calibration size must be 1 to 16384 pixels."; }
            if (!(Fx > 0) || !(Fy > 0) || double.IsInfinity(Fx) || double.IsInfinity(Fy) ||
                !(Cx >= 0 && Cx <= Width) || !(Cy >= 0 && Cy <= Height))
            { return "Lens focal lengths must be more than 0, and the lens centre must be in the calibration image."; }
            if (new[] { K1, K2, K3, K4 }.Any(k => double.IsNaN(k) || double.IsInfinity(k)))
            { return "Lens distortion values must be finite numbers."; }
            if (fovDeg < 5 || fovDeg > MaximumFovDeg)
            { return "With a fisheye lens, the horizontal FOV must be 5 to " + MaximumFovDeg + " degrees."; }
            // The output corner has the largest angle. The forward model must increase up to it, or two angles
            // land on one fisheye pixel and the image folds back.
            double half = Math.Tan(fovDeg * Math.PI / 360);
            double corner = Math.Atan(half * Math.Sqrt(1 + (height / (double)width) * (height / (double)width)));
            for (int step = 0; step <= 1000; step++)
            {
                double t = corner * step / 1000, t2 = t * t;
                double slope = 1 + t2 * (3 * K1 + t2 * (5 * K2 + t2 * (7 * K3 + t2 * 9 * K4)));
                if (!(slope > 0))
                {
                    return "This lens profile folds back inside the output view. " +
                        "Use a lower horizontal FOV or a different lens.";
                }
            }
            return null;
        }

        internal static string Attach(string pipeline, FisheyeLens lens, int fovDeg)
        {
            if (lens == null) { return pipeline; }
            var values = new double[] { fovDeg, lens.Width, lens.Height, lens.Fx, lens.Fy, lens.Cx, lens.Cy,
                lens.K1, lens.K2, lens.K3, lens.K4 };
            return pipeline + Marker + string.Join(" ", values.Select(value =>
                value.ToString("R", CultureInfo.InvariantCulture)));
        }

        // The pipeline text without the lens. lens is null for a pinhole input.
        internal static string Detach(string text, out FisheyeLens lens, out int fovDeg)
        {
            lens = null; fovDeg = 0;
            int at = text?.IndexOf(Marker, StringComparison.Ordinal) ?? -1;
            if (at < 0) { return text; }
            var values = text.Substring(at + Marker.Length).Split(' ').Select(value =>
                double.Parse(value, NumberStyles.Float, CultureInfo.InvariantCulture)).ToArray();
            if (values.Length != 11 || values.Take(3).Any(value => value != Math.Floor(value) || Math.Abs(value) > 16384))
            { throw new InvalidDataException("Invalid lens."); }
            fovDeg = (int)values[0];
            lens = new FisheyeLens((int)values[1], (int)values[2], values[3], values[4], values[5], values[6],
                values[7], values[8], values[9], values[10]);
            if (lens.Problem(fovDeg, lens.Width, lens.Height) != null)
            { throw new InvalidDataException("Invalid lens."); }
            return text.Substring(0, at);
        }

        // A Gyroflow lens profile (JSON) with the OpenCV fisheye model. Other models are refused, not converted.
        internal static FisheyeLens FromGyroflow(string json)
        {
            const string Refused = "Use a Gyroflow lens profile with the OpenCV fisheye model.";
            JObject root;
            try { root = JObject.Parse(json); }
            catch (Newtonsoft.Json.JsonException) { throw new FormatException(Refused); }
            double Number(string path)
            {
                var token = root.SelectToken(path);
                if (token == null || (token.Type != JTokenType.Float && token.Type != JTokenType.Integer))
                { throw new FormatException(Refused); }
                return token.Value<double>();
            }
            // Gyroflow writes no model name (null) or model ID 0 for the OpenCV fisheye model.
            bool Has(string name) => root[name] != null && root[name].Type != JTokenType.Null;
            var coefficients = root.SelectToken("fisheye_params.distortion_coeffs") as JArray;
            if (Has("distortion_model") || (Has("distortion_model_id") && Number("distortion_model_id") != 0) ||
                (Has("asymmetrical") && root["asymmetrical"].Type != JTokenType.Boolean) ||
                (Has("asymmetrical") && (bool)root["asymmetrical"]) ||
                (Has("input_horizontal_stretch") && Number("input_horizontal_stretch") != 1) ||
                (Has("input_vertical_stretch") && Number("input_vertical_stretch") != 1) ||
                coefficients?.Count != 4)
            { throw new FormatException(Refused); }
            double width = Number("calib_dimension.w"), height = Number("calib_dimension.h");
            if (width != Math.Floor(width) || height != Math.Floor(height) || width < 1 || height < 1 ||
                width > 16384 || height > 16384)
            { throw new FormatException(Refused); }
            return new FisheyeLens((int)width, (int)height,
                Number("fisheye_params.camera_matrix[0][0]"), Number("fisheye_params.camera_matrix[1][1]"),
                Number("fisheye_params.camera_matrix[0][2]"), Number("fisheye_params.camera_matrix[1][2]"),
                Number("fisheye_params.distortion_coeffs[0]"), Number("fisheye_params.distortion_coeffs[1]"),
                Number("fisheye_params.distortion_coeffs[2]"), Number("fisheye_params.distortion_coeffs[3]"));
        }
    }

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
            if (Math.Abs(width / (double)height / (lens.Width / (double)lens.Height) - 1) > 0.01)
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
