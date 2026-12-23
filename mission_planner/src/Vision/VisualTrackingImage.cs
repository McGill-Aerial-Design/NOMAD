// SPDX-License-Identifier: Apache-2.0
using System;
using System.Drawing;
using System.Drawing.Imaging;
using OpenCvSharp;

namespace NOMAD.MissionPlanner
{
    internal static class VisualTrackingImage
    {
        internal static Mat Color(Bitmap frame, int maximumDimension = 640)
        {
            ValidateFrame(frame);
            if (maximumDimension < 1 || maximumDimension > 1280)
            { throw new ArgumentOutOfRangeException(nameof(maximumDimension)); }
            double scale = Math.Min(1, maximumDimension / (double)Math.Max(frame.Width, frame.Height));
            var size = new OpenCvSharp.Size(Math.Max(1, (int)(frame.Width * scale)),
                Math.Max(1, (int)(frame.Height * scale)));
            var result = new Mat();
            BitmapData bits = null;
            try
            {
                bool bgra = frame.PixelFormat == PixelFormat.Format32bppArgb || frame.PixelFormat == PixelFormat.Format32bppRgb;
                bits = frame.LockBits(new Rectangle(0, 0, frame.Width, frame.Height), ImageLockMode.ReadOnly,
                    bgra ? frame.PixelFormat : PixelFormat.Format24bppRgb);
                bool inverted = bits.Stride < 0;
                var start = inverted ? IntPtr.Add(bits.Scan0, bits.Stride * (frame.Height - 1)) : bits.Scan0;
                using (var source = Mat.FromPixelData(frame.Height, frame.Width, bgra ? MatType.CV_8UC4 : MatType.CV_8UC3,
                    start, Math.Abs(bits.Stride)))
                using (var resized = new Mat())
                {
                    // In-place BGRA->BGR makes OpenCV clone the source first (~1 ms per HD frame); convert across.
                    Cv2.Resize(source, bgra ? resized : result, size, interpolation: InterpolationFlags.Linear);
                    if (bgra) { Cv2.CvtColor(resized, result, ColorConversionCodes.BGRA2BGR); }
                    if (inverted) { Cv2.Flip(result, result, FlipMode.X); }
                }
                return result;
            }
            catch { result.Dispose(); throw; }
            finally { if (bits != null) { frame.UnlockBits(bits); } }
        }

        internal static Mat Gray(Bitmap frame)
        {
            using (var color = Color(frame))
            {
                var gray = new Mat();
                try
                {
                    Cv2.CvtColor(color, gray, ColorConversionCodes.BGR2GRAY);
                    return gray;
                }
                catch { gray.Dispose(); throw; }
            }
        }

        internal static void ValidateFrame(Bitmap frame)
        {
            if (frame == null) { throw new ArgumentNullException(nameof(frame)); }
            if (frame.Width < 1 || frame.Height < 1 || frame.Width > 16384 || frame.Height > 16384 ||
                (long)frame.Width * frame.Height > 64 * 1024 * 1024)
            { throw new SelectionRefusedException("Video frame exceeds visual tracking limits."); }
        }

        internal static void ValidateSelection(Bitmap frame, RectangleF bounds)
        {
            if (!VideoDetection.Finite(bounds.X) || !VideoDetection.Finite(bounds.Y) ||
                !VideoDetection.Finite(bounds.Width) || !VideoDetection.Finite(bounds.Height) ||
                bounds.X < 0 || bounds.Y < 0 || bounds.Right > frame.Width || bounds.Bottom > frame.Height ||
                bounds.Width < 1 || bounds.Height < 1)
            { throw new SelectionRefusedException("Select a region fully inside the current image."); }
        }
    }
    // Accepts a camera-turn shift only when the background motion measured between the same two frames agrees.
    // The target areas are masked out, so a moving target or a copy of it cannot vote. Otherwise the shift is
    // ignored: a wrong sign, a stale pose or a frame without background texture then changes nothing.
    internal sealed class ImageShiftCheck : IDisposable
    {
        // Phase correlation at quarter scale; tolerance in processing pixels: 4 quarter-scale pixels plus a quarter
        // of the shift, against fixture errors below 2 px. A lower response or deviation is not a measurement.
        private const int Scale = 4;
        private const double TolerancePixels = 16, ToleranceFraction = .25, MinimumResponse = .1, MinimumDeviation = 2;
        private Mat _previous;
        internal string Diagnostic { get; private set; }

        internal PointF Check(Mat image, Rect target, PointF shift)
        {
            var current = Small(image);
            try
            {
                Diagnostic = null;
                if (shift.IsEmpty || _previous == null || _previous.Size() != current.Size()) { return PointF.Empty; }
                using (var mask = new Mat(current.Size(), MatType.CV_8UC1, Scalar.All(255)))
                using (var before = _previous.Clone())
                using (var after = current.Clone())
                using (var window = new Mat())
                {
                    var moved = target; moved.X += (int)Math.Round(shift.X); moved.Y += (int)Math.Round(shift.Y);
                    foreach (var box in new[] { target, moved })
                    {
                        var small = new Rect((box.X - box.Width / 2) / Scale, (box.Y - box.Height / 2) / Scale,
                            box.Width * 2 / Scale + 1, box.Height * 2 / Scale + 1);
                        small = Rect.Intersect(small, new Rect(0, 0, current.Width, current.Height));
                        if (small.Width > 0 && small.Height > 0) { mask[small].SetTo(Scalar.All(0)); }
                    }
                    Cv2.MeanStdDev(before, out Scalar beforeMean, out Scalar beforeDeviation, mask);
                    Cv2.MeanStdDev(after, out Scalar afterMean, out Scalar afterDeviation, mask);
                    using (var hidden = new Mat()) { Cv2.BitwiseNot(mask, hidden); before.SetTo(beforeMean, hidden);
                        after.SetTo(afterMean, hidden); }
                    Cv2.CreateHanningWindow(window, current.Size(), MatType.CV_32F);
                    var measured = Cv2.PhaseCorrelate(before, after, window, out double response);
                    double dx = measured.X * Scale - shift.X, dy = measured.Y * Scale - shift.Y;
                    double length = Math.Sqrt(shift.X * shift.X + shift.Y * shift.Y);
                    bool agrees = Math.Min(beforeDeviation.Val0, afterDeviation.Val0) >= MinimumDeviation &&
                        response >= MinimumResponse && !double.IsNaN(dx + dy) && !double.IsInfinity(dx + dy) &&
                        Math.Sqrt(dx * dx + dy * dy) <= TolerancePixels + ToleranceFraction * length;
                    Diagnostic = "camera shift " + shift + " measured " + measured.X * Scale + "," + measured.Y * Scale +
                        " response=" + response.ToString("F2") + " deviation=" +
                        Math.Min(beforeDeviation.Val0, afterDeviation.Val0).ToString("F1") + (agrees ? " used" : " ignored");
                    return agrees ? shift : PointF.Empty;
                }
            }
            finally { _previous?.Dispose(); _previous = current; }
        }

        internal void Reset(Mat image) { _previous?.Dispose(); _previous = Small(image); }

        private static Mat Small(Mat image)
        {
            using (var gray = new Mat())
            using (var small = new Mat())
            {
                Cv2.CvtColor(image, gray, ColorConversionCodes.BGR2GRAY);
                Cv2.Resize(gray, small, new OpenCvSharp.Size(Math.Max(8, image.Width / Scale),
                    Math.Max(8, image.Height / Scale)), interpolation: InterpolationFlags.Area);
                var result = new Mat(); small.ConvertTo(result, MatType.CV_32F); return result;
            }
        }

        public void Dispose() { _previous?.Dispose(); _previous = null; }
    }
}
