// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Drawing.Imaging;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Runtime.InteropServices;
using System.Threading;
using System.Windows.Forms;
using Newtonsoft.Json.Linq;
using NOMAD.MissionPlanner;

internal static partial class VideoLifetimeTests
{
    // Gyroflow Walksnail Avatar V2 (CC0). Its centre is 49 px right of the middle, so a centre error shows.
    private static readonly FisheyeLens AvatarV2 = new FisheyeLens(1920, 1080,
        875.3796184509259, 875.4906107984406, 1008.826178978306, 525.375777452286,
        0.019818197451961703, 0.035909643954229624, -0.05088567446624148, 0.02384011192840562);

    // OpenCV's fisheye projection written out here, independent of FisheyeLens. Calibration pixels scale by width;
    // pixel centres are on integer coordinates.
    private static void FisheyePixel(FisheyeLens lens, int width, double a, double b, out double u, out double v)
    {
        double scale = width / (double)lens.Width, r = Math.Sqrt(a * a + b * b), theta = Math.Atan(r);
        double distorted = theta + lens.K1 * Math.Pow(theta, 3) + lens.K2 * Math.Pow(theta, 5) +
            lens.K3 * Math.Pow(theta, 7) + lens.K4 * Math.Pow(theta, 9);
        double x = r == 0 ? 0 : distorted / r * a, y = r == 0 ? 0 : distorted / r * b;
        u = lens.Fx * scale * x + (lens.Cx + 0.5) * scale - 0.5;
        v = lens.Fy * scale * y + (lens.Cy + 0.5) * scale - 0.5;
    }

    // Dots at known rays are rendered where the lens puts them. In the rectified image, each dot must be within
    // 0.5 px of where the consumers' pinhole model (VideoTrackingAngles) puts that ray.
    private static void LensRectificationGeometry()
    {
        // The widest view that stays inside the Avatar V2 image is 99.95 deg.
        foreach (var (width, height, fov) in new[] { (1920, 1080, 99), (1280, 720, 99), (1920, 1080, 60) })
        {
            const double Sigma = 1.5;
            const int Window = 18;
            double focal = width / (2 * Math.Tan(fov * Math.PI / 360));
            var dots = new List<(double X, double Y, double U, double V)>();
            for (double y = 40.3; y < height - 30; y += 97)
            {
                for (double x = 45.7; x < width - 30; x += 113)
                {
                    FisheyePixel(AvatarV2, width, (x - width / 2.0) / focal, (y - height / 2.0) / focal,
                        out double u, out double v);
                    if (u > 10 && v > 10 && u < width - 11 && v < height - 11) { dots.Add((x, y, u, v)); }
                }
            }
            Check(dots.Count >= 60, "Too few synthetic lens dots: " + dots.Count);
            var fisheye = new float[width * height];
            foreach (var dot in dots)
            {
                for (int row = (int)dot.V - 7; row <= (int)dot.V + 8; row++)
                {
                    for (int column = (int)dot.U - 7; column <= (int)dot.U + 8; column++)
                    {
                        double dx = column - dot.U, dy = row - dot.V;
                        fisheye[row * width + column] += (float)Math.Exp(-(dx * dx + dy * dy) / (2 * Sigma * Sigma));
                    }
                }
            }
            var rectifier = new LensRectifier(AvatarV2, fov, width, height);
            float[] rectified;
            using (var source = GrayBitmap(fisheye, width, height))
            {
                var output = rectifier.Rectify(source);
                try { rectified = GrayValues(output); }
                finally { MediaPixels.Dispose(output); }
            }
            double worst = 0;
            foreach (var dot in dots)
            {
                double sum = 0, sumX = 0, sumY = 0;
                for (int row = (int)dot.Y - Window; row <= (int)dot.Y + Window; row++)
                {
                    for (int column = (int)dot.X - Window; column <= (int)dot.X + Window; column++)
                    {
                        if (row < 0 || column < 0 || row >= height || column >= width) { continue; }
                        float value = rectified[row * width + column];
                        sum += value; sumX += value * (column + 0.5); sumY += value * (row + 0.5);
                    }
                }
                Check(sum > 0, "A rectified lens dot vanished at " + dot.X + ", " + dot.Y);
                double error = Math.Sqrt(Math.Pow(sumX / sum - dot.X, 2) + Math.Pow(sumY / sum - dot.Y, 2));
                worst = Math.Max(worst, error);
                Check(error <= 0.5, "Rectified ray at " + dot.X.ToString("F1") + ", " + dot.Y.ToString("F1") + " (" +
                    width + "x" + height + ", " + fov + " deg) is " + error.ToString("F2") +
                    " px from the pinhole position");
            }
            Console.WriteLine("  " + width + "x" + height + " at " + fov + " deg: " + dots.Count +
                " dots, worst error " + worst.ToString("F3") + " px");
        }
        LensRectificationTime();
    }

    // Reports the time to rectify one 1920x1080 frame. The video deadline cases check the whole pipeline.
    private static void LensRectificationTime()
    {
        var build = Stopwatch.StartNew();
        var rectifier = new LensRectifier(AvatarV2, 99, 1920, 1080);
        build.Stop();
        var times = new List<double>();
        using (var frame = new Bitmap(1920, 1080, PixelFormat.Format32bppArgb))
        {
            using (var graphics = Graphics.FromImage(frame)) { graphics.Clear(Color.Gray); }
            for (int index = 0; index < 65; index++)
            {
                var clock = Stopwatch.StartNew();
                var output = rectifier.Rectify(frame);
                clock.Stop();
                MediaPixels.Dispose(output);
                if (index >= 5) { times.Add(clock.Elapsed.TotalMilliseconds); }
            }
        }
        times.Sort();
        double p95 = times[(int)Math.Ceiling(0.95 * times.Count) - 1];
        Console.WriteLine("  1920x1080 rectification: map " + build.ElapsedMilliseconds + " ms, median " +
            times[times.Count / 2].ToString("F2") + " ms, p95 " + p95.ToString("F2") + " ms, maximum " +
            times[times.Count - 1].ToString("F2") + " ms");
        Check(p95 <= 33.3, "1920x1080 rectification p95 " + p95.ToString("F1") + " ms is more than one 30 FPS frame");
    }

    private static Bitmap GrayBitmap(float[] values, int width, int height)
    {
        var image = new Bitmap(width, height, PixelFormat.Format32bppArgb);
        var bits = image.LockBits(new Rectangle(0, 0, width, height), ImageLockMode.WriteOnly,
            PixelFormat.Format32bppArgb);
        var pixels = new int[width * height];
        for (int at = 0; at < pixels.Length; at++)
        {
            int gray = (int)Math.Round(255 * Math.Min(1, values[at]));
            pixels[at] = unchecked((int)0xFF000000) | gray << 16 | gray << 8 | gray;
        }
        try { Marshal.Copy(pixels, 0, bits.Scan0, pixels.Length); }
        finally { image.UnlockBits(bits); }
        return image;
    }

    private static float[] GrayValues(Bitmap image)
    {
        var bits = image.LockBits(new Rectangle(0, 0, image.Width, image.Height), ImageLockMode.ReadOnly,
            PixelFormat.Format32bppArgb);
        var pixels = new int[image.Width * image.Height];
        try { Marshal.Copy(bits.Scan0, pixels, 0, pixels.Length); }
        finally { image.UnlockBits(bits); }
        return pixels.Select(pixel => (float)(pixel >> 8 & 0xFF)).ToArray();
    }

    private static string GyroflowJson(FisheyeLens lens)
    {
        Func<double, string> number = value => value.ToString("G17", CultureInfo.InvariantCulture);
        return "{\"calib_dimension\":{\"w\":" + lens.Width + ",\"h\":" + lens.Height + "}," +
            "\"input_horizontal_stretch\":1.0,\"input_vertical_stretch\":1.0,\"asymmetrical\":false," +
            "\"distortion_model\":null,\"digital_lens\":null,\"fisheye_params\":{\"RMS_error\":0.46,\"camera_matrix\":[[" +
            number(lens.Fx) + ",0.0," + number(lens.Cx) + "],[0.0," + number(lens.Fy) + "," + number(lens.Cy) +
            "],[0.0,0.0,1.0]],\"distortion_coeffs\":[" + number(lens.K1) + "," + number(lens.K2) + "," +
            number(lens.K3) + "," + number(lens.K4) + "]}}";
    }

    private static void ExpectRefused(Action action, string expected, string diagnostic)
    {
        try { action(); }
        catch (Exception error) when (error is InvalidDataException || error is FormatException ||
            error is Newtonsoft.Json.JsonSerializationException)
        {
            Check(expected == null || error.Message == expected, diagnostic + ": " + error.Message);
            return;
        }
        Check(false, diagnostic);
    }

    private static void ExpectInvalidLensData(Action action, string diagnostic)
    {
        try { action(); }
        catch (InvalidDataException error)
        {
            Check(error.Message == "Invalid lens.", diagnostic + ": " + error.Message);
            return;
        }
        catch (Exception error)
        {
            Check(false, diagnostic + ": threw " + error.GetType().Name + " instead of InvalidDataException");
            return;
        }
        Check(false, diagnostic);
    }

    private static void LensProfileLimits()
    {
        // Slope 1 - 2.5 t^4 is negative past 45.6 deg. The corner of a 16:9 view is 48.9 deg at 90 deg HFOV
        // and 33.5 deg at 60 deg HFOV.
        var folding = new FisheyeLens(1920, 1080, 900, 900, 960, 540, 0, -0.5, 0, 0);
        Check(folding.Problem(90, 1920, 1080) != null && folding.Problem(60, 1920, 1080) == null,
            "The fold-back check did not stop at the corner angle of the output view");
        // Analytic fold check: a narrow dip strictly between steps 800 and 801 of a 1000-step grid must be caught.
        double corner90 = Math.Atan(Math.Sqrt(1 + Math.Pow(1080 / 1920.0, 2)));
        double tMid = corner90 * 800.5 / 1000, uMid = tMid * tMid;
        var narrowFold = new FisheyeLens(1920, 1080, 900, 900, 960, 540,
            -(2.0 + 1e-6) / (3 * uMid), 1.0 / (5 * uMid * uMid), 0, 0);
        Check(narrowFold.Problem(90, 1920, 1080) != null,
            "The fold-back check skipped a narrow interior fold between uniform sample points");
        // 1% taller corner check: a lens that folds between 1920x1080 and 1920x1090 (0.9% taller, accepted by the
        // rectifier) must already be refused at calibration size.
        double uCal = corner90 * corner90;
        double uTall = Math.Pow(Math.Atan(Math.Sqrt(1 + Math.Pow(1090 / 1920.0, 2))), 2);
        var tallBorderline = new FisheyeLens(1920, 1080, 900, 900, 960, 540, -1.0 / (3 * (0.5 * (uCal + uTall))), 0, 0, 0);
        Check(tallBorderline.Problem(90, 1920, 1080) != null,
            "A lens that folds at a 1% taller frame passed calibration-size validation");
        // Infinite and NaN slopes must be refused; distortion coefficients are bounded to |k| <= 10.
        Check(!FisheyeLens.IsPositiveFiniteSlope(double.PositiveInfinity) &&
            !FisheyeLens.IsPositiveFiniteSlope(double.NegativeInfinity) &&
            !FisheyeLens.IsPositiveFiniteSlope(double.NaN) &&
            FisheyeLens.IsPositiveFiniteSlope(1.0),
            "Non-finite slope was treated as monotonic");
        Check(new FisheyeLens(1920, 1080, 900, 900, 960, 540, 10, 0, 0, 0).IntrinsicProblem() == null,
            "Distortion boundary k = 10 was rejected");
        var input = new VideoInputProfile { Name = "Fisheye", Url = "rtsp://video.invalid/fisheye" };
        input.SetLens(folding);
        input.HorizontalFovDeg = 90;
        ExpectRefused(input.Validate, null, "A lens that folds back inside the view was accepted");
        // A centred equidistant lens of focal 500 covers a 120 deg rectified 16:9 view.
        input.SetLens(new FisheyeLens(1920, 1080, 500, 500, 959.5, 539.5, 0, 0, 0, 0));
        input.HorizontalFovDeg = FisheyeLens.MaximumFovDeg;
        input.Validate();
        input.HorizontalFovDeg = FisheyeLens.MaximumFovDeg + 1;
        ExpectRefused(input.Validate, null, "A fisheye output HFOV above 120 deg was accepted");

        // The rectified view must stay inside the fisheye image. The Walksnail HD Pro kit calibration (simulation
        // camera, centre above the middle) covers only about 95 deg at 16:9; the message names that limit.
        var walksnail = new FisheyeLens(1920, 1080, 935.3939323333592, 934.2672087818634, 955.5143236972532,
            513.9245517321203, -0.03817311058820049, 0.02516179054103001, -0.036065386971740554, 0.014329048010418037);
        double largest = walksnail.LargestFovDeg(1920, 1080);
        string limit = (Math.Floor(largest * 2) / 2).ToString("0.#", CultureInfo.InvariantCulture);
        string refusal = walksnail.Problem(100, 1920, 1080);
        Check(largest > 94 && largest < 96 && refusal != null && refusal.Contains("Use " + limit + "° or less"),
            "The Walksnail lens at 100 deg was not refused with its limit " + largest + ": " + refusal);
        Check(walksnail.Problem((int)Math.Floor(largest), 1920, 1080) == null &&
            walksnail.Problem((int)Math.Floor(largest) + 1, 1920, 1080) != null,
            "The Walksnail lens limit " + largest + " was not the boundary of accepted views");
        input.SetLens(walksnail);
        input.HorizontalFovDeg = 100;
        ExpectRefused(input.Validate, null, "A profile with a view outside the fisheye image was accepted");
        input.HorizontalFovDeg = (int)Math.Floor(largest);
        input.Validate();
        Check(new FisheyeLens(1920, 1080, 800, 800, 959.5, 539.5, 0, 0, 0, 0).Problem(100, 1920, 1080) == null,
            "A centred lens that covers the view was refused at 100 deg");
        // Strong positive distortion pushes the output corners out first: edge centres stay inside (0.90 and 0.42
        // of the half width and height), the corner reaches 1.06 of the half diagonal. The whole border is checked.
        Check(new FisheyeLens(1920, 1080, 100, 100, 959.5, 539.5, 10, 10, 0, 0).Problem(90, 1920, 1080) != null,
            "A rectified view whose corners leave the fisheye image was accepted");
        foreach (var bad in new[]
        {
            new FisheyeLens(1920, 1080, 0, 875, 1008, 525, 0, 0, 0, 0),
            new FisheyeLens(1920, 1080, 875, 875, 1921, 525, 0, 0, 0, 0),
            new FisheyeLens(1920, 1080, 875, 875, 1008, 525, double.NaN, 0, 0, 0),
            new FisheyeLens(1920, 1080, 875, 875, 1008, 525, 10.1, 0, 0, 0),
            new FisheyeLens(1920, 1080, 875, 875, 1008, 525, 0, 0, 0, -10.1),
            new FisheyeLens(0, 1080, 875, 875, 0, 525, 0, 0, 0, 0),
        })
        {
            input.SetLens(bad); input.HorizontalFovDeg = 90;
            ExpectRefused(input.Validate, null, "An invalid lens calibration was accepted");
        }
        input.LensModel = "Equidistant";
        ExpectRefused(input.Validate, null, "An unknown lens model was accepted");

        // A stored pinhole profile at the box number (160) still loads, and its pipeline has no lens.
        var pinhole = new VideoInputProfile
            { Name = "Pinhole", Url = "rtsp://video.invalid/pinhole", HorizontalFovDeg = 160 };
        pinhole.Validate();
        Check(!VideoPipeline.Build(pinhole).Contains("lens:"), "A pinhole pipeline carried a lens");
        pinhole.HorizontalFovDeg = 171;
        ExpectRefused(pinhole.Validate, null, "A pinhole HFOV above 170 deg was accepted");
        // LensFx..LensK4 must be finite for every LensModel, including Pinhole.
        foreach (string property in new[] { "LensFx", "LensFy", "LensCx", "LensCy", "LensK1", "LensK2", "LensK3", "LensK4" })
        {
            foreach (double nonFinite in new[] { double.NaN, double.PositiveInfinity, double.NegativeInfinity })
            {
                var badPinhole = new VideoInputProfile { Name = "Pinhole", Url = "rtsp://video.invalid/pinhole" };
                typeof(VideoInputProfile).GetProperty(property).SetValue(badPinhole, nonFinite);
                ExpectRefused(badPinhole.Validate, null,
                    "Pinhole profile accepted non-finite " + property + " = " + nonFinite);
            }
        }

        // The worker gets exactly the profile's lens and HFOV, with bit-exact G17 round-trip and LastIndexOf.
        input.SetLens(AvatarV2); input.HorizontalFovDeg = 99;
        string pipeline = VideoPipeline.Build(input);
        string gstreamer = FisheyeLens.Detach(pipeline, out var lens, out int fov);
        var plain = input.Copy();
        plain.SetLens(null);
        Check(gstreamer == VideoPipeline.Build(plain) && lens.Same(AvatarV2) && fov == 99,
            "The pipeline text lost the lens, its HFOV or the receiver settings");
        const double LossyUnderR = 0.84551240822557006;
        var exactLens = new FisheyeLens(1920, 1080, 875.5, 875.5, 960.5, 540.5, LossyUnderR, 0, 0, 0);
        string prefixed = FisheyeLens.Attach("prefix\nlens:earlier", exactLens, 60);
        string detachedPrefix = FisheyeLens.Detach(prefixed, out var roundTripped, out int roundTrippedFov);
        Check(detachedPrefix == "prefix\nlens:earlier" && roundTrippedFov == 60 && roundTripped.Same(exactLens),
            "Attach/Detach lost precision (G17) or failed on an earlier marker");
        foreach (string malformed in new[]
        {
            "fixture\nlens:100 1920 1080 0 875 1008 525 0 0 0 0",
            "fixture\nlens:100 1920 1080 abc 875 1008 525 0 0 0 0",
            "fixture\nlens:100 1920 1080 1e999 875 1008 525 0 0 0 0",
            "fixture\nlens:100 1920 1080",
        })
        {
            ExpectInvalidLensData(() => FisheyeLens.Detach(malformed, out _, out _),
                "Detach did not throw InvalidDataException(\"Invalid lens.\") for: " + malformed);
        }

        // Aspect: within 1% is accepted (1920x1088 is 0.7%); a 4:3 mode with a 16:9 calibration is refused.
        new LensRectifier(AvatarV2, 90, 1920, 1088);
        ExpectRefused(() => new LensRectifier(AvatarV2, 90, 1920, 1100), MediaWire.LensAspectMismatch,
            "A 1.8% aspect mismatch was accepted");
        var avatarWide = new FisheyeLens(1440, 1080, 652.5462578951696, 652.1078722448526, 751.0379724949595,
            565.6093500890229, 0.01451381388378404, 0.022806355496568793, -0.015484834647812822, 0.003492634794203228);
        ExpectRefused(() => new LensRectifier(avatarWide, 90, 1920, 1080), MediaWire.LensAspectMismatch,
            "A 4:3 calibration rectified 16:9 frames");
        Check(MediaWire.OperatorError(MediaWire.LensAspectMismatch) == MediaWire.LensAspectMismatch,
            "The operator does not see the aspect mismatch reason");

        // Gyroflow import: the OpenCV fisheye model only.
        Check(FisheyeLens.FromGyroflow(GyroflowJson(AvatarV2)).Same(AvatarV2), "A Gyroflow profile lost a value");
        var accepted = new List<Action<JObject>>
        {
            json => json.Remove("distortion_model"),
            json => json["distortion_model"] = JValue.CreateNull(),
            json => json["distortion_model"] = "",
            json => json["distortion_model"] = "opencv_fisheye",
            json => json.Remove("digital_lens"),
            json => json["digital_lens"] = JValue.CreateNull(),
            json => json["digital_lens"] = "",
        };
        foreach (var change in accepted)
        {
            var json = JObject.Parse(GyroflowJson(AvatarV2));
            change(json);
            Check(FisheyeLens.FromGyroflow(json.ToString()).Same(AvatarV2),
                "A valid OpenCV fisheye Gyroflow profile was refused: " + json);
        }
        var refusals = new List<Action<JObject>>
        {
            json => json["distortion_model"] = "poly3",
            json => json["distortion_model"] = 0,
            json => json["distortion_model_id"] = 3,
            json => json["digital_lens"] = "gopro_superview",
            json => json["digital_lens"] = 1,
            json => json["fisheye_params"]["camera_matrix"][0][1] = 0.01,
            json => json["fisheye_params"]["camera_matrix"][0][1] = -0.5,
            json => json["asymmetrical"] = true,
            json => json["input_horizontal_stretch"] = 1.2,
            json => ((JArray)json["fisheye_params"]["distortion_coeffs"]).Add(0.1),
            json => json["fisheye_params"]["camera_matrix"][0][0] = "875",
            json => json.Remove("calib_dimension"),
        };
        foreach (var change in refusals)
        {
            var json = JObject.Parse(GyroflowJson(AvatarV2));
            change(json);
            ExpectRefused(() => FisheyeLens.FromGyroflow(json.ToString()), null,
                "A non-fisheye Gyroflow profile was read: " + json);
        }
        // Integer beyond Int64 (BigInteger) must throw FormatException, never InvalidCastException.
        string bigIntJson = GyroflowJson(AvatarV2).Replace(
            AvatarV2.Fx.ToString("G17", CultureInfo.InvariantCulture), "999999999999999999999999999999");
        try { FisheyeLens.FromGyroflow(bigIntJson); Check(false, "A BigInteger Gyroflow profile was accepted"); }
        catch (FormatException) { }
        catch (Exception error)
        { Check(false, "A BigInteger Gyroflow profile threw " + error.GetType().Name + " instead of FormatException"); }
        ExpectRefused(() => FisheyeLens.FromGyroflow("not json"), null, "Text that is not JSON was read as a lens");
    }

    // A lens change starts a new pipeline with a new map. After the change, no frame from the old map reaches a
    // consumer. The fixture frame is a grey ramp, so the grey at the left edge of the output tells the two maps
    // apart: the long-focal lens at 60 deg reads source column 174 there, the Avatar V2 at 90 deg column 308.
    private static void LensChangeFencesOldFrames()
    {
        string directory = Path.Combine(Path.GetTempPath(), "NOMAD-media-lens-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(directory);
        MediaWorkerHost.FixtureMode = true; MediaWorkerHost.FixtureDirectory = directory;
        var longFocal = new FisheyeLens(1920, 1080, 1500, 1500, 959.5, 539.5, 0, 0, 0, 0);
        Func<FisheyeLens, int, Func<Image, bool>> madeBy = (lens, fov) =>
        {
            double focal = 1920 / (2 * Math.Tan(fov * Math.PI / 360));
            FisheyePixel(lens, 1920, (0.5 - 960) / focal, (540.5 - 540) / focal, out double u, out double v);
            return image => Math.Abs(((Bitmap)image).GetPixel(0, 540).R - u * 255 / 1919) <= 2;
        };
        Func<Image, bool> oldMap = madeBy(longFocal, 60), newMap = madeBy(AvatarV2, 90);
        try
        {
            MediaWorkerHost.RequestStart();
            using (var session = new VideoSession(MediaWorkerPipeline.Create))
            {
                session.Start(FisheyeLens.Attach("fixture", longFocal, 60));
                WaitMedia(() => session.State == VideoState.Streaming, "first lens stream", 120000);
                using (var frame = NextVideoFrame(session))
                {
                    Check(frame.Image.Width == 1920 && frame.Image.Height == 1080 && oldMap(frame.Image),
                        "The first lens did not rectify the 1920x1080 fixture frame");
                }
                long retired = session.Generation;
                session.Stop();
                var stopping = Stopwatch.StartNew();
                while (!session.Completion.IsCompleted && stopping.ElapsedMilliseconds < 10000)
                {
                    using (var late = session.TakeFrame())
                    { Check(late == null, "A frame of the old lens reached a consumer after Stop"); }
                    Application.DoEvents(); Thread.Sleep(2);
                }
                Wait(session.Completion, "old lens retirement");
                Check(session.Start(FisheyeLens.Attach("fixture", AvatarV2, 90)), "The new lens did not start");
                WaitMedia(() => session.State == VideoState.Streaming, "new lens stream", 120000);
                var clock = Stopwatch.StartNew();
                int frames = 0;
                while (clock.ElapsedMilliseconds < 600)
                {
                    using (var frame = session.TakeFrame())
                    {
                        if (frame != null)
                        {
                            frames++;
                            Check(frame.Generation != retired && newMap(frame.Image) && !oldMap(frame.Image),
                                "A frame rectified with the old lens map reached a consumer after the lens change");
                        }
                    }
                    Application.DoEvents(); Thread.Sleep(2);
                }
                Check(frames >= 5, "The new lens delivered only " + frames + " frames in 600 ms");
                session.Stop(); Wait(session.Completion, "new lens cleanup");
            }
        }
        finally
        {
            try { MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "lens fixture worker exit"); }
            finally { MediaWorkerHost.FixtureMode = false; MediaWorkerHost.FixtureDirectory = null; }
            MediaWorkerHost.RequestStart();
            DeleteFixtureDirectory(directory);
        }
    }

    // Settings: a stored 160 deg pinhole profile warns; a preset and an import save the lens; a refused or
    // cancelled import keeps the lens; a lens change clears the calibration confirmation.
    private static void LensSettings()
    {
        var config = VideoConfig();
        config.SelectedVideoInput.HorizontalFovDeg = 160;
        config.SelectedVideoInput.TrackingCalibrated = true;
        var profiles = new NOMADProfiles(config);
        string file = Path.Combine(Path.GetTempPath(), "NOMAD-lens-" + Guid.NewGuid().ToString("N") + ".json");
        var flags = BindingFlags.Instance | BindingFlags.NonPublic;
        try
        {
            using (var form = new NOMADSettingsForm(profiles))
            {
                Action save = () => typeof(NOMADSettingsForm).GetMethod("SaveVideoInput", flags).Invoke(form, null);
                var lens = GetField<System.Windows.Controls.ComboBox>(form, "_cmbLens");
                var importButton = GetField<System.Windows.Controls.Button>(form, "_btnLensImport");
                var warning = GetField<System.Windows.Controls.TextBlock>(form, "_lblLensWarning");
                var fov = GetField<WpfNumberBox>(form, "_numVisionFov");
                var calibrated = GetField<System.Windows.Controls.CheckBox>(form, "_chkTrackingCalibrated");
                Action clickImport = () => importButton.RaiseEvent(
                    new System.Windows.RoutedEventArgs(System.Windows.Controls.Primitives.ButtonBase.ClickEvent));
                Check(lens.SelectedItem.ToString() == "Pinhole (rectilinear)" && calibrated.IsChecked == true &&
                    warning.Visibility == System.Windows.Visibility.Visible && warning.Text.Contains("fisheye"),
                    "A stored 160 deg pinhole profile loaded without a fisheye warning: " + warning.Text);
                // Browsing every item in the lens combo must never open the file picker (no Import pseudo-item).
                int pickerCalls = 0;
                SetField(form, "_chooseLensFile", new Func<string>(() => { pickerCalls++; return null; }));
                for (int index = 0; index < lens.Items.Count; index++)
                {
                    Check(!lens.Items[index].ToString().Contains("Import"),
                        "Lens combo still contains an Import pseudo-item: " + lens.Items[index]);
                    lens.SelectedIndex = index;
                }
                Check(pickerCalls == 0, "Browsing the lens combo opened the file picker");
                // A preset starts at the widest view inside its image: 99.95 deg for the Avatar V2.
                lens.SelectedIndex = 2;
                Check(lens.SelectedItem.ToString().Contains("Avatar V2") && calibrated.IsChecked != true &&
                    fov.Value == 99 && warning.Visibility == System.Windows.Visibility.Collapsed,
                    "A lens preset kept the calibration or did not start at 99 deg: " + fov.Value + " " + warning.Text);
                fov.Value = 160;
                Check(warning.Text.Contains("120"), "A fisheye lens did not warn above 120 deg: " + warning.Text);
                try { save(); Check(false, "A fisheye lens saved at 160 deg"); }
                catch (TargetInvocationException error)
                    when (error.InnerException is Newtonsoft.Json.JsonSerializationException) { }
                fov.Value = 100;
                Check(warning.Text.Contains("Use 99.5° or less"), "The view outside the image did not warn: " +
                    warning.Text);
                try { save(); Check(false, "A fisheye view outside the image saved at 100 deg"); }
                catch (TargetInvocationException error)
                    when (error.InnerException is Newtonsoft.Json.JsonSerializationException) { }
                fov.Value = 99;
                Check(warning.Visibility == System.Windows.Visibility.Collapsed, "The warning stayed at 99 deg");
                save();
                var saved = form.Config.SelectedVideoInput;
                Check(saved.LensModel == "Fisheye" && saved.Lens.Same(AvatarV2) && saved.HorizontalFovDeg == 99 &&
                    form.Config.Clone().SelectedVideoInput.Lens.Same(AvatarV2), "The Avatar V2 preset did not save");

                // Import works even with an empty FOV box, selects the lens like a preset, and UpdateLensWarning
                // checks Problem live against the current FOV while blocking save.
                var folding = new FisheyeLens(1920, 1080, 900, 900, 960, 540, 0, -0.5, 0, 0);
                File.WriteAllText(file, GyroflowJson(folding));
                SetField(form, "_chooseLensFile", new Func<string>(() => file));
                fov.Text = "";
                clickImport();
                int foldingFov = (int)Math.Floor(folding.LargestFovDeg(1920, 1080));
                Check(lens.SelectedItem.ToString() == "Imported fisheye lens (1920x1080)" &&
                    GetField<FisheyeLens>(form, "_lens").Same(folding) && foldingFov > 60 && foldingFov < 90 &&
                    fov.Value == foldingFov && warning.Visibility == System.Windows.Visibility.Collapsed,
                    "Importing with an empty FOV box failed or did not start at the widest view: " + warning.Text);
                fov.Text = "";
                try { save(); Check(false, "Saved with an empty FOV box"); }
                catch (TargetInvocationException error) when (error.InnerException is FormatException) { }
                fov.Value = 90;
                Check(warning.Visibility == System.Windows.Visibility.Visible && warning.Text.Contains("folds back"),
                    "UpdateLensWarning did not report fold-back live at 90 deg: " + warning.Text);
                try { save(); Check(false, "Saved while lens folded back at 90 deg"); }
                catch (TargetInvocationException error)
                    when (error.InnerException is Newtonsoft.Json.JsonSerializationException) { }
                fov.Value = 60;
                Check(warning.Visibility == System.Windows.Visibility.Collapsed,
                    "Live fold-back warning did not clear at 60 deg: " + warning.Text);
                save();
                Check(form.Config.SelectedVideoInput.Lens.Same(folding), "The folding lens did not save at 60 deg");

                var custom = new FisheyeLens(1920, 1080, 900.25, 901.5, 950.125, 530.5, 0.01, 0.02, -0.03, 0.01);
                fov.Value = 100;
                File.WriteAllText(file, GyroflowJson(custom));
                clickImport();
                Check(lens.SelectedItem.ToString() == "Imported fisheye lens (1920x1080)" &&
                    GetField<FisheyeLens>(form, "_lens").Same(custom), "The Gyroflow import did not select its lens");
                // Every refusal message (parse, BigInteger, intrinsic failure) starts with "The lens profile was not imported."
                var json = JObject.Parse(GyroflowJson(AvatarV2)); json["distortion_model"] = "poly3";
                File.WriteAllText(file, json.ToString());
                clickImport();
                Check(lens.SelectedItem.ToString() == "Imported fisheye lens (1920x1080)" &&
                    GetField<FisheyeLens>(form, "_lens").Same(custom) &&
                    warning.Text.StartsWith("The lens profile was not imported.", StringComparison.Ordinal),
                    "A refused import changed the lens or lacked the prefix: " + warning.Text);
                var badIntrinsic = new FisheyeLens(1920, 1080, 0, 900, 960, 540, 0, 0, 0, 0);
                File.WriteAllText(file, GyroflowJson(badIntrinsic));
                clickImport();
                Check(GetField<FisheyeLens>(form, "_lens").Same(custom) &&
                    warning.Text.StartsWith("The lens profile was not imported.", StringComparison.Ordinal),
                    "An intrinsic refusal changed the lens or lacked the prefix: " + warning.Text);
                string bigIntFile = GyroflowJson(AvatarV2).Replace(
                    AvatarV2.Fx.ToString("G17", CultureInfo.InvariantCulture), "999999999999999999999999999999");
                File.WriteAllText(file, bigIntFile);
                clickImport();
                Check(GetField<FisheyeLens>(form, "_lens").Same(custom) &&
                    warning.Text.StartsWith("The lens profile was not imported.", StringComparison.Ordinal),
                    "A BigInteger import did not refuse cleanly: " + warning.Text);
                SetField(form, "_chooseLensFile", new Func<string>(() => null));
                clickImport();
                Check(GetField<FisheyeLens>(form, "_lens").Same(custom), "A cancelled import changed the lens");
                save();
                Check(form.Config.SelectedVideoInput.Lens.Same(custom), "The imported lens did not save");
                lens.SelectedIndex = 0;
                save();
                saved = form.Config.SelectedVideoInput;
                Check(saved.LensModel == "Pinhole" && saved.LensFx == 0 && saved.Lens == null,
                    "Pinhole kept the fisheye values");
            }
        }
        finally { File.Delete(file); }
    }
}
