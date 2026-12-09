// SPDX-License-Identifier: Apache-2.0
using System;
using System.Drawing;
using System.Drawing.Imaging;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Threading;
using NOMAD.MissionPlanner;

// The embedded airframe model against independent semantic labels of the ArduPilot Iris, a shape it never saw in
// training: legs below the horizon (the old learner's blind spot) and legs with propellers against the sky.
internal static class AirframeSegmenterTests
{
    private const int Columns = MonocularDepth.GridColumns, Rows = MonocularDepth.GridRows;
    private const float Share = .1f; // AirframeLearner.AirframeShare (plugin side, not compiled here)

    internal static void Run(string negativeImage)
    {
        var pooled = AirframeSegmenter.Pool(Enumerable.Range(0, 40).Select(i => i % 4 == 0 ? 1f : 0f).ToArray(),
            8, 5, 2, 1);
        Check(pooled.Length == 2 && pooled.All(cell => Math.Abs(cell - .25f) < 1e-6),
            "Pool must give the share of airframe pixels per cell: " + string.Join(",", pooled));

        using (var model = AirframeSegmenter.Create(CancellationToken.None))
        using (var cpu = AirframeSegmenter.Create(CancellationToken.None, allowGpu: false))
        {
            foreach (string name in new[] { "down", "side" })
            {
                using (var frame = Fixture("airframe-iris-" + name + ".jpg"))
                using (var mask = Fixture("airframe-iris-" + name + "-mask.png"))
                {
                    var truth = Truth(mask);
                    var found = model.Estimate(frame, Columns, Rows, CancellationToken.None);
                    var onCpu = cpu.Estimate(frame, Columns, Rows, CancellationToken.None);
                    int both = Enumerable.Range(0, truth.Length).Count(i => truth[i] >= Share && found[i] >= Share);
                    int either = Enumerable.Range(0, truth.Length).Count(i => truth[i] >= Share || found[i] >= Share);
                    double iou = (double)both / either;
                    double gpuCpu = found.Zip(onCpu, (a, b) => Math.Abs(a - b)).Max();
                    Console.WriteLine("AIRFRAME: Iris " + name + " cell IoU " + iou.ToString("F2") + " (" + both +
                        " of " + truth.Count(cell => cell >= Share) + " true cells), GPU/CPU max difference " +
                        gpuCpu.ToString("F3"));
                    Check(iou >= .6, "Iris " + name + " cells must match the semantic labels: IoU " + iou);
                    Check(gpuCpu < .1, "DirectML and CPU must agree: " + gpuCpu);
                }
            }
            using (var image = new Bitmap(negativeImage))
            using (var frame = new Bitmap(image, 640, 480))
            {
                int marked = model.Estimate(frame, Columns, Rows, CancellationToken.None).Count(cell => cell >= Share);
                Console.WriteLine("AIRFRAME: photo with no aircraft, " + marked + " cells marked");
                // One frame only: a flat slab on the image edge can look like an airframe plate. The two-heading vote
                // removes it (fixed in the world); airframe_benchmark.py measures the learned mask on real backgrounds.
                Check(marked <= Columns * Rows / 32, "A photo with no aircraft must stay nearly unmarked: " + marked);
            }
        }
    }

    // Share of labelled pixels per cell, the same pooling the model output gets.
    private static float[] Truth(Bitmap mask)
    {
        var labels = new float[mask.Width * mask.Height];
        for (int y = 0; y < mask.Height; y++)
        {
            for (int x = 0; x < mask.Width; x++) { labels[y * mask.Width + x] = mask.GetPixel(x, y).R > 127 ? 1 : 0; }
        }
        return AirframeSegmenter.Pool(labels, mask.Width, mask.Height, Columns, Rows);
    }

    private static Bitmap Fixture(string name)
    {
        using (var stream = Assembly.GetExecutingAssembly().GetManifestResourceStream("NOMAD.Tests." + name))
        {
            if (stream == null) { throw new InvalidOperationException("FAIL: missing fixture " + name); }
            using (var image = new Bitmap(stream)) { return image.Clone(new Rectangle(Point.Empty, image.Size),
                PixelFormat.Format24bppRgb); }
        }
    }

    private static void Check(bool condition, string message)
    {
        if (!condition) { throw new InvalidOperationException("FAIL: " + message); }
    }
}
