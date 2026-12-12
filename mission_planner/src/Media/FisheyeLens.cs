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
        internal const double MaximumDistortion = 10;
        internal const double AspectTolerance = 0.01;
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

        // Null when the calibration values themselves are usable; does not depend on output FOV.
        internal string IntrinsicProblem()
        {
            if (Width < 1 || Height < 1 || Width > 16384 || Height > 16384)
            { return "The lens calibration size must be 1 to 16384 pixels."; }
            if (!(Fx > 0) || !(Fy > 0) || double.IsInfinity(Fx) || double.IsInfinity(Fy) ||
                !(Cx >= 0 && Cx <= Width) || !(Cy >= 0 && Cy <= Height))
            { return "Lens focal lengths must be more than 0, and the lens centre must be in the calibration image."; }
            if (new[] { K1, K2, K3, K4 }.Any(k => !(Math.Abs(k) <= MaximumDistortion)))
            { return "Lens distortion values must be finite numbers from -10 to 10."; }
            return null;
        }

        // Null when this lens makes a pinhole image of fovDeg for frames of this size; otherwise the reason.
        internal string Problem(int fovDeg, int width, int height)
        {
            string intrinsic = IntrinsicProblem();
            if (intrinsic != null) { return intrinsic; }
            if (width < 1 || height < 1)
            { return "The lens calibration size must be 1 to 16384 pixels."; }
            if (fovDeg < 5 || fovDeg > MaximumFovDeg)
            { return "With a fisheye lens, the horizontal FOV must be 5 to " + MaximumFovDeg + " degrees."; }
            // The output corner has the largest angle. The rectifier accepts frames up to 1% taller than the
            // calibration; validate at least up to that corner so a lens accepted in Settings cannot fail later.
            double tallAspect = Height / ((1 - AspectTolerance) * Width) * (1 + 1e-9);
            double aspect = Math.Max(height / (double)width, tallAspect);
            double half = Math.Tan(fovDeg * Math.PI / 360);
            double corner = Math.Atan(half * Math.Sqrt(1 + aspect * aspect));
            if (Folds(corner * corner))
            {
                return "This lens profile folds back inside the output view. " +
                    "Use a lower horizontal FOV or a different lens.";
            }
            if (!Covers(fovDeg, aspect))
            {
                double largest = Math.Floor(LargestFovDeg(aspect) * 2) / 2;
                return largest < 5 ? "This lens does not cover a 5° view for this video size."
                    : "At " + fovDeg + "° the rectified view goes outside the fisheye image. Use " +
                        largest.ToString("0.#", CultureInfo.InvariantCulture) + "° or less for this lens.";
            }
            return null;
        }

        // The largest horizontal FOV (5 to 120 degrees) whose rectified frame of this size stays inside the fisheye
        // image and does not fold; 0 when 5 degrees does not fit. Validated at the tallest accepted frame, as Problem.
        internal double LargestFovDeg(int width, int height) =>
            LargestFovDeg(Math.Max(height / (double)width, Height / ((1 - AspectTolerance) * Width) * (1 + 1e-9)));

        private double LargestFovDeg(double aspect)
        {
            Func<double, bool> fits = fov =>
            {
                double corner = Math.Atan(Math.Tan(fov * Math.PI / 360) * Math.Sqrt(1 + aspect * aspect));
                return !Folds(corner * corner) && Covers(fov, aspect);
            };
            if (!fits(5)) { return 0; }
            if (fits(MaximumFovDeg)) { return MaximumFovDeg; }
            double low = 5, high = MaximumFovDeg;
            for (int step = 0; step < 40; step++)
            {
                double mid = 0.5 * (low + high);
                if (fits(mid)) { low = mid; } else { high = mid; }
            }
            return low;
        }

        // True when every output border pixel centre samples inside the fisheye image, as LensRectifier maps it,
        // for a frame Width wide and aspect * Width high. 1024 points along each edge, corners included.
        private bool Covers(double fovDeg, double aspect)
        {
            double width = Width, height = aspect * Width, focal = width / (2 * Math.Tan(fovDeg * Math.PI / 360));
            const int Steps = 1024;
            for (int step = 0; step <= Steps; step++)
            {
                double x = 0.5 + (width - 1) * step / Steps, y = 0.5 + (height - 1) * step / Steps;
                if (!Inside(x, 0.5, width, height, focal) || !Inside(x, height - 0.5, width, height, focal) ||
                    !Inside(0.5, y, width, height, focal) || !Inside(width - 0.5, y, width, height, focal))
                { return false; }
            }
            return true;
        }

        private bool Inside(double x, double y, double width, double height, double focal)
        {
            double a = (x - width / 2) / focal, b = (y - height / 2) / focal, r = Math.Sqrt(a * a + b * b);
            double radial = r < 1e-12 ? 1 : Distort(Math.Atan(r)) / r;
            double u = Fx * radial * a + Cx, v = Fy * radial * b + Cy;
            return u >= 0 && v >= 0 && u < width - 1 && v < height - 1;
        }

        private double Slope(double u) => 1 + u * (3 * K1 + u * (5 * K2 + u * (7 * K3 + u * 9 * K4)));

        private double SlopeDerivative(double u) => 3 * K1 + u * (10 * K2 + u * (21 * K3 + u * 36 * K4));

        internal static bool IsPositiveFiniteSlope(double slope) => slope > 0 && !double.IsInfinity(slope);

        // True when d(theta_d)/d(theta) is not finite and positive on [0, maxU], with u = theta^2.
        // Splitting at the roots of p''(u) makes p'(u) monotonic on each interval, so bisection finds every minimum.
        private bool Folds(double maxU)
        {
            var points = new double[4];
            int count = 0;
            points[count++] = 0;
            double a = 108 * K4, b = 42 * K3, c = 10 * K2;
            if (a == 0)
            {
                if (b != 0)
                {
                    double root = -c / b;
                    if (root > 0 && root < maxU) { points[count++] = root; }
                }
            }
            else
            {
                double discriminant = b * b - 4 * a * c;
                if (discriminant > 0)
                {
                    double root = Math.Sqrt(discriminant);
                    double q = -0.5 * (b >= 0 ? b + root : b - root);
                    double first = q / a, second = c / q;
                    if (first > second) { double swap = first; first = second; second = swap; }
                    if (first > 0 && first < maxU) { points[count++] = first; }
                    if (second > 0 && second < maxU && second != first) { points[count++] = second; }
                }
            }
            points[count++] = maxU;
            for (int index = 0; index < count; index++)
            {
                if (!IsPositiveFiniteSlope(Slope(points[index]))) { return true; }
                if (index + 1 == count) { break; }
                double low = points[index], high = points[index + 1];
                if (!(SlopeDerivative(low) < 0 && SlopeDerivative(high) > 0)) { continue; }
                for (int step = 0; step < 64; step++)
                {
                    double mid = 0.5 * (low + high);
                    if (mid == low || mid == high) { break; }
                    if (SlopeDerivative(mid) < 0) { low = mid; } else { high = mid; }
                }
                if (!IsPositiveFiniteSlope(Slope(0.5 * (low + high)))) { return true; }
            }
            return false;
        }

        internal static string Attach(string pipeline, FisheyeLens lens, int fovDeg)
        {
            if (lens == null) { return pipeline; }
            var values = new double[] { fovDeg, lens.Width, lens.Height, lens.Fx, lens.Fy, lens.Cx, lens.Cy,
                lens.K1, lens.K2, lens.K3, lens.K4 };
            return pipeline + Marker + string.Join(" ", values.Select(value =>
                value.ToString("G17", CultureInfo.InvariantCulture)));
        }

        // The pipeline text without the lens. lens is null for a pinhole input.
        internal static string Detach(string text, out FisheyeLens lens, out int fovDeg)
        {
            lens = null; fovDeg = 0;
            int at = text?.LastIndexOf(Marker, StringComparison.Ordinal) ?? -1;
            if (at < 0) { return text; }
            string[] parts = text.Substring(at + Marker.Length).Split(' ');
            if (parts.Length != 11) { throw new InvalidDataException("Invalid lens."); }
            var values = new double[11];
            for (int index = 0; index < 11; index++)
            {
                if (!double.TryParse(parts[index], NumberStyles.Float, CultureInfo.InvariantCulture, out values[index]))
                { throw new InvalidDataException("Invalid lens."); }
            }
            if (values.Take(3).Any(value => double.IsNaN(value) || value != Math.Floor(value) || Math.Abs(value) > 16384))
            { throw new InvalidDataException("Invalid lens."); }
            var parsed = new FisheyeLens((int)values[1], (int)values[2], values[3], values[4], values[5], values[6],
                values[7], values[8], values[9], values[10]);
            int parsedFov = (int)values[0];
            if (parsed.Problem(parsedFov, parsed.Width, parsed.Height) != null)
            { throw new InvalidDataException("Invalid lens."); }
            fovDeg = parsedFov;
            lens = parsed;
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
                try
                {
                    double value = token.Value<double>();
                    if (double.IsNaN(value) || double.IsInfinity(value)) { throw new FormatException(Refused); }
                    return value;
                }
                catch (Exception error) when (error is InvalidCastException || error is OverflowException ||
                    error is FormatException)
                { throw new FormatException(Refused); }
            }
            bool Has(string name) => root[name] != null && root[name].Type != JTokenType.Null;
            bool HasNonEmpty(JToken token) => token != null && token.Type != JTokenType.Null &&
                (token.Type != JTokenType.String || (string)token != "");
            // Gyroflow writes absent, null, "" or "opencv_fisheye" (model ID 0) for the OpenCV fisheye model.
            var model = root["distortion_model"];
            bool badModel = HasNonEmpty(model) && (model.Type != JTokenType.String || (string)model != "opencv_fisheye");
            var coefficients = root.SelectToken("fisheye_params.distortion_coeffs") as JArray;
            if (badModel || HasNonEmpty(root["digital_lens"]) ||
                (Has("distortion_model_id") && Number("distortion_model_id") != 0) ||
                (Has("asymmetrical") && root["asymmetrical"].Type != JTokenType.Boolean) ||
                (Has("asymmetrical") && (bool)root["asymmetrical"]) ||
                (Has("input_horizontal_stretch") && Number("input_horizontal_stretch") != 1) ||
                (Has("input_vertical_stretch") && Number("input_vertical_stretch") != 1) ||
                Number("fisheye_params.camera_matrix[0][1]") != 0 ||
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
