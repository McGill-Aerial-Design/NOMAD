// SPDX-License-Identifier: Apache-2.0
#if MEDIA_WORKER
using System;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Runtime.CompilerServices;
using System.Threading;
using Microsoft.ML.OnnxRuntime;
using Microsoft.ML.OnnxRuntime.Tensors;

namespace NOMAD.MissionPlanner
{
    // Embedded NOMAD airframe model (LR-ASPP MobileNetV3-Large, trained on rendered multirotors by
    // scripts/simulation/train_airframe.py), extracted hash-verified. It marks the aircraft's own pixels (arms,
    // propellers, legs, payload) and returns, per depth-grid cell, the share of them: pixels never leave the worker.
    internal sealed class AirframeSegmenter : IDisposable
    {
        internal const int InputWidth = 640, InputHeight = 480;
        internal const string ModelHash = "8f0a063ca30e83bb77dd988a9bf13ed02575aeefa14fc72870db9412465e333d";
        private readonly InferenceSession _session;
        private readonly string _input;

        // ORT types resolve only after the embedded runtime loader is installed (see VisionDetectorFactory).
        internal static AirframeSegmenter Create(CancellationToken token, bool allowGpu = true)
        {
            token.ThrowIfCancellationRequested();
            string path = VisionRuntime.EnsureAirframeModel(token);
            var adapter = allowGpu ? GpuAdapter.FindNvidia() : null;
            if (adapter != null) { VisionRuntime.EnsureDirectMlLoaded(token); }
            return CreateLoaded(path, adapter);
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        private static AirframeSegmenter CreateLoaded(string path, GpuAdapter.Selection adapter) =>
            new AirframeSegmenter(path, adapter);

        private AirframeSegmenter(string path, GpuAdapter.Selection adapter)
        {
            using (var options = new SessionOptions { GraphOptimizationLevel = GraphOptimizationLevel.ORT_ENABLE_ALL })
            {
                if (adapter != null)
                {
                    options.EnableMemoryPattern = false;
                    options.ExecutionMode = ExecutionMode.ORT_SEQUENTIAL;
                    options.AppendExecutionProvider_DML(adapter.Index);
                }
                else { options.IntraOpNumThreads = 2; options.InterOpNumThreads = 1; }
                _session = new InferenceSession(path, options);
            }
            if (_session.InputMetadata.Count != 1 || _session.OutputMetadata.Count != 1)
            { _session.Dispose(); throw new InvalidDataException("Airframe model needs one input and one output."); }
            _input = _session.InputMetadata.Keys.Single();
        }

        // Share of airframe pixels (probability at least one half) in each cell of a columns x rows grid.
        internal float[] Estimate(Bitmap frame, int columns, int rows, CancellationToken token)
        {
            token.ThrowIfCancellationRequested();
            var tensor = new DenseTensor<float>(MonocularDepth.Normalized(frame, InputWidth, InputHeight),
                new[] { 1, 3, InputHeight, InputWidth });
            using (var results = _session.Run(new[] { NamedOnnxValue.CreateFromTensor(_input, tensor) }))
            {
                var output = results.Single().AsTensor<float>();
                if (output.Length != InputWidth * InputHeight)
                { throw new InvalidDataException("Airframe output does not match its input."); }
                return Pool(output.ToArray(), InputWidth, InputHeight, columns, rows);
            }
        }

        internal static float[] Pool(float[] probability, int width, int height, int columns, int rows)
        {
            var hits = new int[columns * rows];
            var counts = new int[columns * rows];
            for (int y = 0; y < height; y++)
            {
                int row = y * rows / height;
                for (int x = 0; x < width; x++)
                {
                    int cell = row * columns + x * columns / width;
                    counts[cell]++;
                    if (probability[y * width + x] >= .5f) { hits[cell]++; }
                }
            }
            return hits.Select((hit, cell) => (float)hit / counts[cell]).ToArray();
        }

        public void Dispose() { _session.Dispose(); }
    }
}
#endif
