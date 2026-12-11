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
        foreach (var (width, height, fov) in new[] { (1920, 1080, 100), (1280, 720, 120), (1920, 1080, 60) })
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
        var rectifier = new LensRectifier(AvatarV2, 100, 1920, 1080);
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
        Func<double, string> number = value => value.ToString("R", CultureInfo.InvariantCulture);
        return "{\"calib_dimension\":{\"w\":" + lens.Width + ",\"h\":" + lens.Height + "}," +
            "\"input_horizontal_stretch\":1.0,\"input_vertical_stretch\":1.0,\"asymmetrical\":false," +
            "\"distortion_model\":null,\"fisheye_params\":{\"RMS_error\":0.46,\"camera_matrix\":[[" +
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

    private static void LensProfileLimits()
    {
        // Slope 1 - 2.5 t^4 is negative past 45.6 deg. The corner of a 16:9 view is 48.9 deg at 90 deg HFOV
        // and 33.5 deg at 60 deg HFOV.
        var folding = new FisheyeLens(1920, 1080, 900, 900, 960, 540, 0, -0.5, 0, 0);
        Check(folding.Problem(90, 1920, 1080) != null && folding.Problem(60, 1920, 1080) == null,
            "The fold-back check did not stop at the corner angle of the output view");
        var input = new VideoInputProfile { Name = "Fisheye", Url = "rtsp://video.invalid/fisheye" };
        input.SetLens(folding);
        input.HorizontalFovDeg = 90;
        ExpectRefused(input.Validate, null, "A lens that folds back inside the view was accepted");
        input.SetLens(AvatarV2);
        input.HorizontalFovDeg = FisheyeLens.MaximumFovDeg;
        input.Validate();
        input.HorizontalFovDeg = FisheyeLens.MaximumFovDeg + 1;
        ExpectRefused(input.Validate, null, "A fisheye output HFOV above 120 deg was accepted");
        foreach (var bad in new[]
        {
            new FisheyeLens(1920, 1080, 0, 875, 1008, 525, 0, 0, 0, 0),
            new FisheyeLens(1920, 1080, 875, 875, 1921, 525, 0, 0, 0, 0),
            new FisheyeLens(1920, 1080, 875, 875, 1008, 525, double.NaN, 0, 0, 0),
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

        // The worker gets exactly the profile's lens and HFOV.
        input.SetLens(AvatarV2); input.HorizontalFovDeg = 100;
        string pipeline = VideoPipeline.Build(input);
        string gstreamer = FisheyeLens.Detach(pipeline, out var lens, out int fov);
        var plain = input.Copy();
        plain.SetLens(null);
        Check(gstreamer == VideoPipeline.Build(plain) && lens.Same(AvatarV2) && fov == 100,
            "The pipeline text lost the lens, its HFOV or the receiver settings");
        ExpectRefused(() => FisheyeLens.Detach("fixture\nlens:100 1920 1080 0 875 1008 525 0 0 0 0", out _, out _),
            null, "The worker accepted an invalid lens");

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
        var refusals = new List<Action<JObject>>
        {
            json => json["distortion_model"] = "poly3",
            json => json["distortion_model_id"] = 3,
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
        ExpectRefused(() => FisheyeLens.FromGyroflow("not json"), null, "Text that is not JSON was read as a lens");
    }

    // A lens change starts a new pipeline with a new map. After the change, no frame from the old map reaches a
    // consumer. The fixture frame is white: the long focal of lens A puts the output corner outside the fisheye
    // image (black); the Avatar V2 at 90 deg keeps it inside (white).
    private static void LensChangeFencesOldFrames()
    {
        string directory = Path.Combine(Path.GetTempPath(), "NOMAD-media-lens-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(directory);
        MediaWorkerHost.FixtureMode = true; MediaWorkerHost.FixtureDirectory = directory;
        var longFocal = new FisheyeLens(1920, 1080, 1500, 1500, 959.5, 539.5, 0, 0, 0, 0);
        Func<Image, bool> blackCorner = image => ((Bitmap)image).GetPixel(0, 0).ToArgb() == Color.Black.ToArgb() &&
            ((Bitmap)image).GetPixel(960, 540).ToArgb() == Color.White.ToArgb();
        Func<Image, bool> whiteCorner = image => ((Bitmap)image).GetPixel(0, 0).ToArgb() == Color.White.ToArgb() &&
            ((Bitmap)image).GetPixel(960, 540).ToArgb() == Color.White.ToArgb();
        try
        {
            MediaWorkerHost.RequestStart();
            using (var session = new VideoSession(MediaWorkerPipeline.Create))
            {
                session.Start(FisheyeLens.Attach("fixture", longFocal, 120));
                WaitMedia(() => session.State == VideoState.Streaming, "first lens stream", 120000);
                using (var frame = NextVideoFrame(session))
                {
                    Check(frame.Image.Width == 1920 && frame.Image.Height == 1080 && blackCorner(frame.Image),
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
                            Check(frame.Generation != retired && whiteCorner(frame.Image),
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
                var warning = GetField<System.Windows.Controls.TextBlock>(form, "_lblLensWarning");
                var fov = GetField<WpfNumberBox>(form, "_numVisionFov");
                var calibrated = GetField<System.Windows.Controls.CheckBox>(form, "_chkTrackingCalibrated");
                Check(lens.SelectedItem.ToString() == "Pinhole (rectilinear)" && calibrated.IsChecked == true &&
                    warning.Visibility == System.Windows.Visibility.Visible && warning.Text.Contains("fisheye"),
                    "A stored 160 deg pinhole profile loaded without a fisheye warning: " + warning.Text);
                lens.SelectedIndex = 2;
                Check(lens.SelectedItem.ToString().Contains("Avatar V2") && calibrated.IsChecked != true &&
                    warning.Text.Contains("120"), "A lens preset kept the calibration or did not warn above 120 deg");
                try { save(); Check(false, "A fisheye lens saved at 160 deg"); }
                catch (TargetInvocationException error)
                    when (error.InnerException is Newtonsoft.Json.JsonSerializationException) { }
                fov.Value = 100;
                Check(warning.Visibility == System.Windows.Visibility.Collapsed, "The warning stayed at 100 deg");
                save();
                var saved = form.Config.SelectedVideoInput;
                Check(saved.LensModel == "Fisheye" && saved.Lens.Same(AvatarV2) && saved.HorizontalFovDeg == 100 &&
                    form.Config.Clone().SelectedVideoInput.Lens.Same(AvatarV2), "The Avatar V2 preset did not save");

                var custom = new FisheyeLens(1920, 1080, 900.25, 901.5, 950.125, 530.5, 0.01, 0.02, -0.03, 0.01);
                File.WriteAllText(file, GyroflowJson(custom));
                SetField(form, "_chooseLensFile", new Func<string>(() => file));
                lens.SelectedIndex = lens.Items.Count - 1;
                Check(lens.SelectedItem.ToString() == "Imported fisheye lens (1920x1080)" &&
                    GetField<FisheyeLens>(form, "_lens").Same(custom), "The Gyroflow import did not select its lens");
                var json = JObject.Parse(GyroflowJson(AvatarV2)); json["distortion_model"] = "poly3";
                File.WriteAllText(file, json.ToString());
                lens.SelectedIndex = lens.Items.Count - 1;
                Check(lens.SelectedItem.ToString() == "Imported fisheye lens (1920x1080)" &&
                    GetField<FisheyeLens>(form, "_lens").Same(custom) && warning.Text.Contains("not imported"),
                    "A refused import changed the lens or did not say why");
                SetField(form, "_chooseLensFile", new Func<string>(() => null));
                lens.SelectedIndex = lens.Items.Count - 1;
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
