// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Threading;
using NOMAD.MissionPlanner;

internal static class MonocularDepthTests
{
    internal static void Run(string fixtureImage)
    {
        // Pool keeps the nearest 90th percentile of each cell, so one thin near pole survives a far background.
        int width = MonocularDepth.GridColumns * 10, height = MonocularDepth.GridRows * 10;
        var disparity = Enumerable.Repeat(1f, width * height).ToArray();
        for (int y = 0; y < 10; y++) { disparity[y * width + 3] = 50f; disparity[y * width + 4] = 50f; }
        disparity[width * height - 1] = float.NaN;
        var grid = MonocularDepth.Pool(disparity, width, height);
        Check(grid.Length == MonocularDepth.GridColumns * MonocularDepth.GridRows, "Depth grid has fixed size.");
        Check(grid[0] == 50f && grid[1] == 1f, "Thin near column survives pooling; neighbours stay far.");
        Check(!float.IsNaN(grid[grid.Length - 1]), "One invalid pixel does not void its cell.");
        Check(MonocularDepth.InputHeight(new Size(1920, 1080)) == 294 &&
            MonocularDepth.InputHeight(new Size(640, 480)) % 14 == 0, "Input keeps aspect on the 14-pixel patch.");

        using (var image = new Bitmap(fixtureImage))
        using (var frame = new Bitmap(image, 1280, 720))
        using (var depth = MonocularDepth.Create(frame.Size, CancellationToken.None))
        {
            Throws<InvalidDataException>(() => { using (var other = new Bitmap(640, 640)) { depth.Estimate(other,
                CancellationToken.None); } }, "A frame with another aspect is refused by a fixed-shape session.");
            var values = depth.Estimate(frame, CancellationToken.None);
            // The plugin sends a large frame at the model input size: the model must get the same input.
            int inputHeight = DepthInput.Height(frame.Size);
            using (var input = DepthInput.Scaled(frame, DepthInput.Width, inputHeight))
            {
                Check(MonocularDepth.Normalized(input, DepthInput.Width, inputHeight).SequenceEqual(
                    MonocularDepth.Normalized(frame, DepthInput.Width, inputHeight)),
                    "A frame scaled before the worker call gives the model another input.");
            }
            Check(values.All(v => !float.IsNaN(v) && !float.IsInfinity(v)), "Embedded depth model returns a finite grid.");
            Check(values.Max() > values.Min(), "Embedded depth output varies across the scene.");
            var timings = new double[20];
            var watch = new Stopwatch();
            for (int i = 0; i < timings.Length; i++)
            {
                watch.Restart(); depth.Estimate(frame, CancellationToken.None);
                timings[i] = watch.Elapsed.TotalMilliseconds;
            }
            Array.Sort(timings);
            using (var cpu = MonocularDepth.Create(frame.Size, CancellationToken.None, allowGpu: false))
            {
                cpu.Estimate(frame, CancellationToken.None);
                watch.Restart(); cpu.Estimate(frame, CancellationToken.None);
                double cpuMs = watch.Elapsed.TotalMilliseconds;
                // The worker kills an operation after 2 s; the CPU fallback must stay well inside that budget.
                Check(cpuMs < 1500, "CPU depth inference took " + cpuMs.ToString("F0") + " ms.");
                Console.WriteLine("DEPTH: " + cpu.Identity + " end-to-end " + cpuMs.ToString("F0") + " ms.");
            }
            Console.WriteLine("DEPTH: " + depth.Identity + " 1280x720 end-to-end p50 " + timings[10].ToString("F1") +
                " ms, p95 " + timings[18].ToString("F1") + " ms, model " + depth.LastMilliseconds.ToString("F1") + " ms.");
        }
    }

    private static void Check(bool condition, string message)
    {
        if (!condition) { throw new InvalidOperationException("FAIL: " + message); }
    }

    private static void Throws<T>(Action action, string message) where T : Exception
    {
        try { action(); }
        catch (T) { return; }
        throw new InvalidOperationException("FAIL: " + message);
    }
}
