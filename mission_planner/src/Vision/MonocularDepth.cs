// SPDX-License-Identifier: Apache-2.0
#if MEDIA_WORKER
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Drawing.Imaging;
using System.IO;
using System.Linq;
using System.Runtime.CompilerServices;
using System.Threading;
using Microsoft.ML.OnnxRuntime;
using Microsoft.ML.OnnxRuntime.Tensors;

namespace NOMAD.MissionPlanner
{
    // Embedded Depth Anything V2 Small fp16 (Apache-2.0, onnx-community export), extracted hash-verified.
    // The output is relative inverse depth (larger = nearer), pooled to a small grid: pixels never leave the worker.
    internal sealed class MonocularDepth : IDisposable
    {
        internal const int GridColumns = 32, GridRows = 24;
        // CPU only (no NVIDIA GPU): model input width and ORT intra-op threads.
        internal const int CpuInputWidth = DepthInput.Width, CpuThreads = 2;
        internal const string ModelHash = "2df6223f206b5164e21f664ace61dabeb9bb6a49b8b5a3e00510b4807d0f5b04";
        private static readonly float[] Mean = { .485f, .456f, .406f }, Deviation = { .229f, .224f, .225f };
        private readonly InferenceSession _session;
        private readonly string _input, _output;
        // Model input size; frameHeight: DepthInput.Height of the frame size that the session serves.
        private readonly int _width, _height, _frameHeight;
        internal string Identity { get; }
        internal double LastMilliseconds { get; private set; }

        // ORT types resolve only after the embedded runtime loader is installed (see VisionDetectorFactory).
        internal static MonocularDepth Create(Size frame, CancellationToken token, bool allowGpu = true,
            int cpuWidth = CpuInputWidth, int cpuThreads = CpuThreads)
        {
            token.ThrowIfCancellationRequested();
            if (frame.Width < 16 || frame.Height < 16 || frame.Width > 16384 || frame.Height > 16384)
            { throw new InvalidDataException("Depth frame size is invalid."); }
            string path = VisionRuntime.EnsureDepthModel(token);
            var adapter = allowGpu ? GpuAdapter.FindNvidia() : null;
            if (adapter != null) { VisionRuntime.EnsureDirectMlLoaded(token); }
            return CreateLoaded(path, "Depth Anything V2 Small", adapter, frame, cpuWidth, cpuThreads);
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        private static MonocularDepth CreateLoaded(string path, string name, GpuAdapter.Selection adapter, Size frame,
            int cpuWidth, int cpuThreads) => new MonocularDepth(path, name, adapter, frame, cpuWidth, cpuThreads);

        private MonocularDepth(string path, string name, GpuAdapter.Selection adapter, Size frame, int cpuWidth,
            int cpuThreads)
        {
            if (cpuWidth < 140 || cpuWidth > DepthInput.Width || cpuWidth % 14 != 0 || cpuThreads < 1)
            { throw new ArgumentOutOfRangeException(nameof(cpuWidth), "Depth CPU input or threads are invalid."); }
            _width = adapter != null ? DepthInput.Width : cpuWidth;
            _height = DepthInput.Height(frame, _width);
            _frameHeight = DepthInput.Height(frame);
            // ORT 1.24.4's CPU layer-norm fusion fails on the fp16 export; basic optimization loads both exports.
            var level = adapter != null ? GraphOptimizationLevel.ORT_ENABLE_ALL : GraphOptimizationLevel.ORT_ENABLE_BASIC;
            using (var options = new SessionOptions { GraphOptimizationLevel = level })
            {
                // DirectML compiles a much faster graph when every dimension is fixed (export names them so).
                options.AddFreeDimensionOverrideByName("batch_size", 1);
                options.AddFreeDimensionOverrideByName("height", _height);
                options.AddFreeDimensionOverrideByName("width", _width);
                if (adapter != null)
                {
                    options.EnableMemoryPattern = false;
                    options.ExecutionMode = ExecutionMode.ORT_SEQUENTIAL;
                    options.AppendExecutionProvider_DML(adapter.Index);
                }
                else { options.IntraOpNumThreads = cpuThreads; options.InterOpNumThreads = 1; }
                _session = new InferenceSession(path, options);
            }
            if (_session.InputMetadata.Count != 1 || _session.OutputMetadata.Count != 1)
            { _session.Dispose(); throw new InvalidDataException("Depth model needs one input and one output."); }
            _input = _session.InputMetadata.Keys.Single(); _output = _session.OutputMetadata.Keys.Single();
            Identity = name + (adapter != null ? " (DirectML " + adapter.Name + ")" : " (CPU)");
        }

        internal static int InputHeight(Size image) => DepthInput.Height(image);

        // Returns the obstacle grid.
        internal float[] Estimate(Bitmap frame, CancellationToken token)
        {
            token.ThrowIfCancellationRequested();
            int width = _width, height = _height;
            // The plugin may send the frame scaled to DepthInput.Width: that keeps DepthInput.Height.
            if (InputHeight(frame.Size) != _frameHeight) { throw new InvalidDataException("Depth frame size changed; reload."); }
            var data = Normalized(frame, width, height);
            var tensor = new DenseTensor<float>(data, new[] { 1, 3, height, width });
            var watch = Stopwatch.StartNew();
            using (var results = _session.Run(new[] { NamedOnnxValue.CreateFromTensor(_input, tensor) }))
            {
                LastMilliseconds = watch.Elapsed.TotalMilliseconds;
                var output = results.Single().AsTensor<float>();
                var shape = output.Dimensions.ToArray();
                int outHeight = shape[shape.Length - 2], outWidth = shape[shape.Length - 1];
                if (outHeight < GridRows || outWidth < GridColumns)
                { throw new InvalidDataException("Depth output is smaller than its grid."); }
                return Pool(output.ToArray(), outWidth, outHeight);
            }
        }

        // The frame scaled to width x height as ImageNet-normalised RGB planes (the layout both embedded models take).
        // A frame of that size is used as it is: the plugin scaled it with DepthInput.Scaled.
        internal static float[] Normalized(Bitmap frame, int width, int height)
        {
            var data = new float[3 * width * height];
            bool sized = frame.Width == width && frame.Height == height;
            using (var scaled = sized ? null : DepthInput.Scaled(frame, width, height))
            {
                var source = scaled ?? frame;
                var bits = source.LockBits(new Rectangle(0, 0, width, height), ImageLockMode.ReadOnly,
                    PixelFormat.Format24bppRgb);
                try
                {
                    var row = new byte[bits.Stride];
                    int plane = width * height;
                    for (int y = 0; y < height; y++)
                    {
                        System.Runtime.InteropServices.Marshal.Copy(bits.Scan0 + y * bits.Stride, row, 0, row.Length);
                        for (int x = 0; x < width; x++)
                        {
                            int index = y * width + x;
                            // GDI stores BGR; the models expect normalized RGB planes.
                            data[index] = (row[x * 3 + 2] / 255f - Mean[0]) / Deviation[0];
                            data[plane + index] = (row[x * 3 + 1] / 255f - Mean[1]) / Deviation[1];
                            data[2 * plane + index] = (row[x * 3] / 255f - Mean[2]) / Deviation[2];
                        }
                    }
                }
                finally { source.UnlockBits(bits); }
            }
            return data;
        }

        // Each cell keeps its nearest (largest) 90th-percentile disparity so thin obstacles are not averaged away.
        internal static float[] Pool(float[] disparity, int width, int height)
        {
            var grid = new float[GridColumns * GridRows];
            var cell = new List<float>();
            for (int row = 0; row < GridRows; row++)
            {
                for (int column = 0; column < GridColumns; column++)
                {
                    cell.Clear();
                    for (int y = row * height / GridRows; y < (row + 1) * height / GridRows; y++)
                    {
                        for (int x = column * width / GridColumns; x < (column + 1) * width / GridColumns; x++)
                        {
                            float value = disparity[y * width + x];
                            if (!float.IsNaN(value) && !float.IsInfinity(value)) { cell.Add(value); }
                        }
                    }
                    if (cell.Count == 0) { grid[row * GridColumns + column] = float.NaN; continue; }
                    cell.Sort();
                    grid[row * GridColumns + column] = cell[Math.Min(cell.Count - 1, (int)(cell.Count * .9))];
                }
            }
            return grid;
        }

        public void Dispose() { _session.Dispose(); }
    }
}
#endif
