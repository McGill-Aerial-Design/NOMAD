// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Threading;
using NOMAD.MissionPlanner;

internal static partial class VisualTrackerTests
{
    // Opt-in: NOMAD_TEST_TAM_MODEL names the exported, hash-pinned EfficientTAM folder. Needs an NVIDIA DX12 GPU.
    internal static void GpuObjectTracker()
    {
        EfficientTamNumericParity();
        GpuTrackerSetting();
        GpuCropSize();
        string model = Environment.GetEnvironmentVariable("NOMAD_TEST_TAM_MODEL");
        if (string.IsNullOrEmpty(model))
        {
            Console.WriteLine("SKIP: GPU Object tracker checks (set NOMAD_TEST_TAM_MODEL to the exported model folder).");
            return;
        }
        GpuFactoryIncluded(model);
        using (var tracker = new EfficientTamVisualTracker(model, CancellationToken.None))
        {
            Console.WriteLine("GPU Object tracker provider: " + tracker.Provider);
            Check(tracker.Provider.Contains("NVIDIA"), "GPU tracker did not select the NVIDIA adapter: " + tracker.Provider);
            using (var first = TurningObject(false, 0)) { tracker.Initialize(first, new RectangleF(180, 105, 170, 200), CancellationToken.None); }
            int verified = 0;
            for (int frame = 1; frame <= 12; frame++)
            using (var image = TurningObject(false, frame))
            {
                var result = tracker.Update(image, CancellationToken.None);
                if (!result.Found) { continue; }
                verified++;
                Check(PointDistance(result.AimPoint.Value, new PointF(265 + frame * 3, 203)) < 15,
                    "GPU tracker aim left the turning face at frame " + frame + ": " + result.AimPoint + "; " + tracker.LastDiagnostic);
            }
            Check(verified >= 11, "GPU tracker lost a moving, turning face: " + verified + "/12; " + tracker.LastDiagnostic);

            // An occluder over the aiming point may leave the visible face verified, but never moves the aim onto it
            // or extends the box over the occluder.
            foreach (bool similar in new[] { false, true })
            for (int frame = 13; frame <= 16; frame++)
            using (var image = TurningObject(false, frame))
            using (var graphics = Graphics.FromImage(image))
            {
                var block = new RectangleF(265 + frame * 3 - 44, 300, 88, 90);
                using (var brush = new SolidBrush(similar ? Color.FromArgb(190, 143, 102) : Color.DarkSlateGray))
                { graphics.FillRectangle(brush, block); }
                var result = tracker.Update(image, CancellationToken.None);
                Check(!result.Found || (result.Bounds.Value.Bottom < block.Top + 8 &&
                    PointDistance(result.AimPoint.Value, new PointF(265 + frame * 3, 203)) < 25),
                    "GPU tracker accepted a " + (similar ? "similar-colour " : "") + "occluder beside the face: " +
                    result.Bounds + "; " + tracker.LastDiagnostic);
            }

            // An identical twin beside the tracked face must not take over the track or the memory.
            using (var twinned = Twin(TurningObject(false, 16), 260))
            {
                for (int frame = 0; frame < 4; frame++)
                {
                    var result = tracker.Update(twinned, CancellationToken.None);
                    Check(result.Found && PointDistance(result.AimPoint.Value, new PointF(313, 203)) < 25,
                        "GPU tracker left the selected face for its twin: " + result.AimPoint + "; " + tracker.LastDiagnostic);
                }
            }
            int committed = tracker.CommittedFrames;
            using (var empty = new Bitmap(640, 480))
            using (var graphics = Graphics.FromImage(empty))
            {
                graphics.Clear(Color.FromArgb(25, 25, 25));
                for (int frame = 0; frame < 5; frame++)
                {
                    Check(!tracker.Update(empty, CancellationToken.None).Found && tracker.CommittedFrames == committed,
                        "GPU tracker verified or learned an empty scene after the object was removed: " + tracker.LastDiagnostic);
                }
            }
            // Return to the last position needs three consecutive admissions before steering resumes.
            using (var back = TurningObject(false, 16))
            {
                var first = tracker.Update(back, CancellationToken.None, new VisualFrameContext(null, true));
                var second = tracker.Update(back, CancellationToken.None);
                int confirming = tracker.CommittedFrames;
                var third = tracker.Update(back, CancellationToken.None);
                Check(!first.Found && !second.Found && confirming == committed,
                    "GPU tracker resumed or learned before three confirmations: " + first.Status + " | " + second.Status +
                    " | committed " + committed + "->" + confirming + "; " + tracker.LastDiagnostic);
                Check(third.Found && tracker.CommittedFrames == committed + 1,
                    "GPU tracker did not resume after three consistent confirmations: " + third.Status + "; " + tracker.LastDiagnostic);
            }
            using (var other = new Bitmap(320, 240))
            {
                Check(tracker.Update(other, CancellationToken.None).State == VisualTrackingState.Lost,
                    "GPU tracker accepted a different image size without reselection");
            }
            // Reselection must discard the previous target's video memory.
            using (var pencil = TurningObject(true, 0))
            { tracker.Initialize(pencil, new RectangleF(225, 135, 80, 170), CancellationToken.None); }
            Check(tracker.CommittedFrames == 1, "Reselection kept the previous target's memory: " + tracker.CommittedFrames);
        }
        GpuSmallTurningObject(model);
        GpuApproachedObject(model);
    }

    // A car that gets 14 times larger, from 50 px to 700 px wide, and moves across the picture.
    private static void GpuApproachedObject(string model)
    {
        RectangleF Car(int frame)
        {
            float width = 50 * (float)Math.Pow(1.05, frame), x = 700 + frame * 6;
            return new RectangleF(x - width / 2, 520 - width / 4, width, width / 2);
        }
        Bitmap Picture(Bitmap field, int frame)
        {
            var image = new Bitmap(field);
            var car = Car(frame);
            using (var graphics = Graphics.FromImage(image))
            {
                graphics.FillRectangle(Brushes.DarkRed, car.X, car.Y + car.Height * .3f, car.Width, car.Height * .5f);
                graphics.FillRectangle(Brushes.Firebrick, car.X + car.Width * .2f, car.Y, car.Width * .55f, car.Height * .35f);
                graphics.FillRectangle(Brushes.LightSteelBlue, car.X + car.Width * .25f, car.Y + car.Height * .06f,
                    car.Width * .45f, car.Height * .2f);
                foreach (float wheel in new[] { .1f, .7f })
                {
                    graphics.FillEllipse(Brushes.Black, car.X + car.Width * wheel, car.Y + car.Height * .6f,
                        car.Width * .2f, car.Height * .4f);
                }
            }
            return image;
        }
        using (var field = SmallObjectField())
        using (var tracker = new EfficientTamVisualTracker(model, CancellationToken.None))
        {
            using (var first = Picture(field, 0)) { tracker.Initialize(first, Car(0), CancellationToken.None); }
            int verified = 0;
            for (int frame = 1; frame <= 54; frame++)
            using (var image = Picture(field, frame))
            {
                var result = tracker.Update(image, CancellationToken.None);
                if (!result.Found) { continue; }
                verified++;
                var truth = Car(frame);
                var centre = new PointF(truth.X + truth.Width / 2, truth.Y + truth.Height / 2);
                Check(PointDistance(result.AimPoint.Value, centre) <= Math.Max(8, truth.Width * .05) &&
                    BoxOverlap(result.Bounds.Value, truth) >= .8,
                    "GPU tracker did not grow with the target at frame " + frame + ": " + result.Bounds + " versus " + truth +
                    "; " + tracker.LastDiagnostic);
            }
            Check(verified >= 51, "GPU tracker lost a target that gets larger: " + verified + "/54; " + tracker.LastDiagnostic);
        }
    }

    // The crop grows with the target up to the short side of the picture, and goes back to its first size.
    private static void GpuCropSize()
    {
        var image = new Size(1920, 1080);
        foreach (var (width, height, side) in new[] { (50f, 25f, 256), (128f, 64f, 256), (341f, 170f, 682), (80f, 300f, 600),
            (900f, 450f, 1080), (60f, 30f, 256) })
        {
            int crop = EfficientTamVisualTracker.CropSide(256, image, new RectangleF(800, 400, width, height));
            Check(crop == side, "The crop for a " + width + " x " + height + " target is " + crop + " px, not " + side);
        }
    }

    // Same sub-patch animal blob as the CPU case: whole-object centre and box while it turns side-on to head-on.
    private static void GpuSmallTurningObject(string model)
    {
        using (var field = SmallObjectField())
        using (var first = SmallObjectFrame(field, 960, 44))
        using (var tracker = new EfficientTamVisualTracker(model, CancellationToken.None))
        {
            tracker.Initialize(first, new RectangleF(922, 502, 76, 76), CancellationToken.None);
            int verified = 0;
            for (int frame = 1; frame <= 40; frame++)
            {
                float cx = 960 + frame * 4, width = 44 - frame * .7f;
                using (var image = SmallObjectFrame(field, cx, width))
                {
                    var result = tracker.Update(image, CancellationToken.None);
                    if (!result.Found) { continue; }
                    verified++;
                    var truth = SmallObjectBounds(cx, width);
                    var centre = new PointF(truth.X + truth.Width / 2, truth.Y + truth.Height / 2);
                    Check(PointDistance(result.AimPoint.Value, centre) <= 8 && BoxOverlap(result.Bounds.Value, truth) >= .5,
                        "GPU small turning object left the whole object at frame " + frame + ": " + result.Bounds +
                        " versus " + truth + "; " + tracker.LastDiagnostic);
                }
            }
            Check(verified >= 38, "GPU tracker lost the small turning object: " + verified + "/40; " + tracker.LastDiagnostic);
            // After a long loss, a lone lookalike near the stale position must not be accepted by position alone.
            using (var empty = new Bitmap(field))
            {
                var states = new List<VisualTrackingState>();
                for (int frame = 0; frame < 20; frame++) { states.Add(tracker.Update(empty, CancellationToken.None).State); }
                Check(states.Take(16).All(state => state == VisualTrackingState.Searching) &&
                    states.Skip(16).All(state => state == VisualTrackingState.Lost),
                    "The GPU tracker does not report the end of its search: " + string.Join(",", states));
            }
            using (var lookalike = SmallObjectFrame(field, 960 + 160 + 40, 16))
            {
                for (int frame = 0; frame < 6; frame++)
                {
                    Check(!tracker.Update(lookalike, CancellationToken.None).Found,
                        "GPU tracker accepted a lookalike long after the selected object was lost: " + tracker.LastDiagnostic);
                }
            }
        }
    }

    // The setting selects the tracker, Area never changes, and a broken model folder fails instead of falling back.
    private static void GpuTrackerSetting()
    {
        using (var tracker = VisualTrackerFactory.Create(CancellationToken.None))
        { Check(tracker is ObjectVisualTracker, "The default Object tracker must stay on the CPU tracker"); }
        using (var area = VisualTrackerFactory.Create(CancellationToken.None, VisualTrackingMode.Area, true))
        { Check(area is AreaVisualTracker, "The GPU Object setting replaced the Area tracker"); }
        Throws<IOException>(() => new EfficientTamVisualTracker(
            Path.Combine(Path.GetTempPath(), "missing-" + Guid.NewGuid().ToString("N")), CancellationToken.None).Dispose(),
            "A missing GPU model folder did not fail");
    }

    // The embedded, hash-checked model (not a folder path) backs the GPU setting.
    private static void GpuFactoryIncluded(string model)
    {
        using (var tracker = VisualTrackerFactory.Create(CancellationToken.None, VisualTrackingMode.Object, true))
        { Check(tracker is EfficientTamVisualTracker, "The GPU setting did not create the GPU Object tracker"); }
    }

    private static Bitmap Twin(Bitmap source, int dx)
    {
        using (var copy = (Bitmap)source.Clone())
        using (var graphics = Graphics.FromImage(source))
        {
            var face = new Rectangle(255, 120, 116, 170);
            graphics.DrawImage(copy, new Rectangle(face.X + dx, face.Y, face.Width, face.Height), face, GraphicsUnit.Pixel);
        }
        return source;
    }

    // Compares each optimized EfficientTAM numeric helper bit-for-bit against the original reference formula.
    internal static void EfficientTamNumericParity()
    {
        var rng = new Random(2026);
        CheckNormalizeParity(rng);
        CheckUpsampleParity(rng);
        CheckTransposeParity(rng);
        CheckPreTransposedMemoryParity(rng);
    }

    private static void CheckNormalizeParity(Random rng)
    {
        float[] mean = { .485f, .456f, .406f }, dev = { .229f, .224f, .225f };
        int side = EfficientTamCore.Side, plane = side * side;
        var dst = new float[3 * plane];
        var bgrRow = new byte[side * 3];
        for (int pass = 0; pass < 2; pass++)
        {
            var rgb = new byte[plane * 3];
            rng.NextBytes(rgb);
            for (int v = 0; v < 256; v++)
            { byte b = (byte)(pass == 0 ? v : 255 - v); rgb[v * 3] = b; rgb[v * 3 + 1] = b; rgb[v * 3 + 2] = b; }
            var expected = new float[3 * plane];
            for (int i = 0; i < plane; i++)
            for (int c = 0; c < 3; c++)
            { expected[c * plane + i] = ((float)(rgb[i * 3 + c] / 255.0) - mean[c]) / dev[c]; }

            CheckBitExact(expected, EfficientTamCore.Normalize(rgb), expected.Length, "Normalize pass " + pass);
            for (int y = 0; y < side; y++)
            {
                for (int x = 0; x < side; x++)
                { int s = (y * side + x) * 3; bgrRow[x * 3] = rgb[s + 2]; bgrRow[x * 3 + 1] = rgb[s + 1]; bgrRow[x * 3 + 2] = rgb[s]; }
                EfficientTamCore.NormalizeBgrRow(bgrRow, y, dst);
            }
            CheckBitExact(expected, dst, expected.Length, "NormalizeBgrRow pass " + pass);
        }
    }

    private static void CheckUpsampleParity(Random rng)
    {
        int side = EfficientTamCore.Side, low = EfficientTamCore.Low;
        var reused = new float[side * side];
        for (int pass = 0; pass < 2; pass++)
        {
            var input = new float[low * low];
            for (int i = 0; i < input.Length; i++)
            { input[i] = pass == 0 ? (float)(rng.NextDouble() * 40.0 - 20.0) : (i % 7 == 0 ? 3.5f : -2.25f); }
            input[0] = float.NaN; input[17] = float.PositiveInfinity; input[33] = float.NegativeInfinity;
            var expected = ReferenceUpsample(input);
            EfficientTamCore.Upsample(input, reused);
            CheckBitExact(expected, reused, expected.Length, "Upsample pass " + pass);
        }
    }

    private static float[] ReferenceUpsample(float[] low)
    {
        int side = EfficientTamCore.Side, n = EfficientTamCore.Low;
        var result = new float[side * side];
        var index = new int[side * 2];
        var weight = new float[side];
        for (int d = 0; d < side; d++)
        {
            float source = Math.Max(0f, (d + .5f) * (n / (float)side) - .5f);
            int i0 = (int)source;
            index[d * 2] = i0; index[d * 2 + 1] = Math.Min(i0 + 1, n - 1); weight[d] = source - i0;
        }
        for (int y = 0; y < side; y++)
        {
            int r0 = index[y * 2] * n, r1 = index[y * 2 + 1] * n;
            float wy = weight[y];
            for (int x = 0; x < side; x++)
            {
                int c0 = index[x * 2], c1 = index[x * 2 + 1];
                float wx = weight[x];
                float top = low[r0 + c0] + (low[r0 + c1] - low[r0 + c0]) * wx;
                float bottom = low[r1 + c0] + (low[r1 + c1] - low[r1 + c0]) * wx;
                result[y * side + x] = top + (bottom - top) * wy;
            }
        }
        return result;
    }

    private static void CheckTransposeParity(Random rng)
    {
        var reused = new float[256 * 1024];
        // Larger even shapes first, then smaller odd shape into the same buffer.
        foreach (var shape in new[] { (256, 1024), (1024, 256), (17, 35) })
        {
            int rows = shape.Item1, cols = shape.Item2;
            var src = new float[rows * cols];
            for (int i = 0; i < src.Length; i++) { src[i] = i % 11 == 0 ? 2.5f : (float)(rng.NextDouble() * 100.0 - 50.0); }
            src[0] = float.NaN; src[3] = float.NegativeInfinity;
            var expected = new float[rows * cols];
            for (int r = 0; r < rows; r++)
            for (int c = 0; c < cols; c++) { expected[c * rows + r] = src[r * cols + c]; }
            EfficientTamCore.Transpose(src, reused, rows, cols);
            CheckBitExact(expected, reused, rows * cols, "Transpose " + rows + "x" + cols);
        }
    }

    private static void CheckPreTransposedMemoryParity(Random rng)
    {
        int tokens = EfficientTamCore.Tokens, channels = EfficientTamCore.MemoryChannels, size = tokens * channels;
        var temporal = new float[7 * channels];
        for (int i = 0; i < temporal.Length; i++) { temporal[i] = (float)(rng.NextDouble() * 4.0 - 2.0); }
        var memFeatures = new float[7 * size];
        var memPositions = new float[7 * size];
        var transposedFeat = new float[size];
        var transposedPos = new float[size];
        // Seven memories first, then two into the same buffers so stale tail data cannot leak into the prefix.
        foreach (int count in new[] { 7, 2 })
        {
            var expectedFeat = new float[count * size];
            var expectedPos = new float[count * size];
            for (int m = 0; m < count; m++)
            {
                int slot = m == 0 ? 6 : count - 1 - m;
                var rawFeat = new float[size];
                var rawPos = new float[size];
                for (int i = 0; i < size; i++)
                { rawFeat[i] = (float)(rng.NextDouble() * 20.0 - 10.0); rawPos[i] = (float)(rng.NextDouble() * 10.0 - 5.0); }
                rawPos[13] = float.NaN; rawFeat[7] = 1.5f; rawFeat[8] = 1.5f;
                var oldFeat = EfficientTamCore.Bfloat16((float[])rawFeat.Clone());
                for (int i = 0; i < tokens; i++)
                for (int c = 0; c < channels; c++)
                {
                    int at = (m * tokens + i) * channels + c, source = c * tokens + i;
                    expectedFeat[at] = oldFeat[source];
                    expectedPos[at] = rawPos[source] + temporal[slot * channels + c];
                }
                EfficientTamCore.Transpose(rawFeat, transposedFeat, channels, tokens);
                EfficientTamCore.Bfloat16(transposedFeat);
                EfficientTamCore.Transpose(rawPos, transposedPos, channels, tokens);
                Array.Copy(transposedFeat, 0, memFeatures, m * size, size);
                EfficientTamCore.AppendMemoryPosition(transposedPos, temporal, slot, memPositions, m * size);
            }
            CheckBitExact(expectedFeat, memFeatures, count * size, "Memory features count=" + count);
            CheckBitExact(expectedPos, memPositions, count * size, "Memory positions count=" + count);
        }
    }

    private static void CheckBitExact(float[] expected, float[] actual, int length, string name)
    {
        for (int i = 0; i < length; i++)
        {
            if (float.IsNaN(expected[i]) && float.IsNaN(actual[i])) { continue; }
            int eb = BitConverter.ToInt32(BitConverter.GetBytes(expected[i]), 0);
            int ab = BitConverter.ToInt32(BitConverter.GetBytes(actual[i]), 0);
            Check(eb == ab, name + " mismatch at index " + i + ": expected " + expected[i] + " got " + actual[i]);
        }
    }
}
