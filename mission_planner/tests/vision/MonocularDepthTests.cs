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
        CheckPoolParity();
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

    // Compares quickselect Pool against List.Sort on random, NaN/Inf, ties, even/odd counts, and a smaller input
    // after a larger one sharing the same scratch buffer so stale elements would show.
    internal static void CheckPoolParity()
    {
        var rng = new Random(1337);
        float[] reused = null;
        foreach (var item in new[] { (518, 294, "large"), (97, 73, "odd-even"), (64, 48, "small-ties") })
        {
            int width = item.Item1, height = item.Item2;
            var disparity = new float[width * height];
            for (int i = 0; i < disparity.Length; i++)
            {
                disparity[i] = item.Item3 == "large" ? 10000f + (float)(rng.NextDouble() * 5000.0) :
                    item.Item3 == "small-ties" ? (i % 4 == 0 ? 2.5f : 1.0f) : (float)(rng.NextDouble() * 80.0 - 40.0);
            }
            for (int i = 0; i < disparity.Length; i += 19)
            { disparity[i] = i % 57 == 0 ? float.NaN : (i % 38 == 0 ? float.PositiveInfinity : float.NegativeInfinity); }
            for (int y = 0; y < height / MonocularDepth.GridRows; y++)
            for (int x = 0; x < width / MonocularDepth.GridColumns; x++) { disparity[y * width + x] = float.NaN; }

            var expected = ReferencePool(disparity, width, height);
            var actual = MonocularDepth.Pool(disparity.AsSpan(), width, height, ref reused);
            for (int i = 0; i < expected.Length; i++)
            {
                if (float.IsNaN(expected[i]) && float.IsNaN(actual[i])) { continue; }
                int eb = BitConverter.ToInt32(BitConverter.GetBytes(expected[i]), 0);
                int ab = BitConverter.ToInt32(BitConverter.GetBytes(actual[i]), 0);
                Check(eb == ab, "Depth Pool mismatch (" + item.Item3 + ") at cell " + i + ": " + expected[i] + " vs " + actual[i]);
            }
        }
    }

    private static float[] ReferencePool(float[] disparity, int width, int height)
    {
        var grid = new float[MonocularDepth.GridColumns * MonocularDepth.GridRows];
        var cell = new System.Collections.Generic.List<float>();
        for (int row = 0; row < MonocularDepth.GridRows; row++)
        {
            for (int column = 0; column < MonocularDepth.GridColumns; column++)
            {
                cell.Clear();
                for (int y = row * height / MonocularDepth.GridRows; y < (row + 1) * height / MonocularDepth.GridRows; y++)
                {
                    for (int x = column * width / MonocularDepth.GridColumns; x < (column + 1) * width / MonocularDepth.GridColumns; x++)
                    {
                        float value = disparity[y * width + x];
                        if (!float.IsNaN(value) && !float.IsInfinity(value)) { cell.Add(value); }
                    }
                }
                if (cell.Count == 0) { grid[row * MonocularDepth.GridColumns + column] = float.NaN; continue; }
                cell.Sort();
                grid[row * MonocularDepth.GridColumns + column] = cell[Math.Min(cell.Count - 1, (int)(cell.Count * .9))];
            }
        }
        return grid;
    }
}
