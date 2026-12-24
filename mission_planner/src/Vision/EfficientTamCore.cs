// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using System.Threading;
using Microsoft.ML.OnnxRuntime;
using Microsoft.ML.OnnxRuntime.Tensors;

namespace NOMAD.MissionPlanner
{
    // EfficientTAM Ti512 video memory on four exported graphs. A prediction never changes memory; only Commit does,
    // so callers can reject an occluder or a lookalike before it is learned (upstream commits before yielding).
    internal sealed class EfficientTamCore : IDisposable
    {
        internal const int Side = 512, Grid = 32, Tokens = Grid * Grid, Channels = 256, MemoryChannels = 64, Low = 128;
        private const int SpatialMemories = 6, Pointers = 15, MemorySize = Tokens * MemoryChannels, TransposeTile = 16;
        private const float NoObjectScore = -1024f;
        private static readonly float[] Mean = { .485f, .456f, .406f }, Deviation = { .229f, .224f, .225f };
        // Precomputed exact lookup tables for 8-bit RGB normalization and 128->512 bilinear upsampling.
        private static readonly float[][] NormalizeLut = BuildNormalizeLut();
        private static readonly int[] UpsampleIndex = BuildUpsampleIndex();
        private static readonly float[] UpsampleWeight = BuildUpsampleWeight();
        internal static readonly (string Name, int Size, string Hash)[] Files =
        {
            ("encoder.onnx", 27882194, "9f1322591497f2cbf53eea72bbcc14fc1e0aef9803a3e65b5e02f7015910e901"),
            ("memory_attention.onnx", 33688876, "eddb65f3c0e8d4e1d3bbadc64748e4bbda37d97848cbd5d86837c6810a86a4db"),
            ("decoder.onnx", 20320233, "36ccefadc3922c66188e14d6ee91656e6699016f26d30b4d5ed4c08674f68980"),
            ("memory_encoder.onnx", 6308889, "a2a2969f2437457ee009c2ede7f5a1e07708c4918f98973cc939a7020e1401a5"),
            ("constants.bin", 2816, "44dbb6dadb89d28a6467776c5c2fb596b22e8da21289ff7df6e4dee5d1631565"),
        };

        // Borrows this core's scratch buffers until the next Prompt, Track or Reset call.
        internal sealed class Prediction
        {
            internal float[] LowRes;   // selected 128x128 logits, already forced to NoObjectScore when absent
            internal float[] Feature;  // raw encoder feature [256,32,32] for the memory encoder
            internal float[] Pointer;  // object pointer [256]
            internal float[] HighRes;  // upsampled 512x512 logits, computed once when Measure and Commit share it
            internal float ObjectScore, Iou;
            internal bool FromPrompt;
            internal int Epoch;
            internal bool Present => ObjectScore > 0;
        }

        // Stored already transposed as [Tokens, MemoryChannels] once on Commit so Attend copies sequentially.
        private sealed class Memory { internal float[] Feature, Position; }

        // Loaded sessions are shared per verified folder and kept for the process: building four DirectML sessions
        // takes seconds, so reselection must not rebuild them. Each core owns only its own memory bank.
        // ponytail: process-lifetime cache (~0.3 GB VRAM once opted in); add eviction if several models are offered.
        private sealed class Model
        {
            internal InferenceSession Encoder, Attention, Decoder, MemoryEncoder;
            internal readonly float[] Temporal = new float[7 * MemoryChannels], NoMemory = new float[Channels];
            internal string Provider;
        }

        private static readonly object CacheGate = new object();
        private static readonly Dictionary<string, Model> Cache = new Dictionary<string, Model>(StringComparer.OrdinalIgnoreCase);
        private readonly Model _model;
        private Memory _conditioning;
        private float[] _conditioningPointer;
        private readonly LinkedList<Memory> _recent = new LinkedList<Memory>();
        private readonly LinkedList<float[]> _recentPointers = new LinkedList<float[]>();
        private readonly Stack<Memory> _freeMemories = new Stack<Memory>(1 + SpatialMemories);
        // Per-core large scratch buffers (> 85 KB LOH): each core belongs to one tracker under Resource + GpuGate.
        private readonly float[] _feature = new float[Channels * Tokens];
        private readonly float[] _position = new float[Channels * Tokens];
        private readonly float[] _pix = new float[Channels * Tokens];
        private readonly float[] _curr = new float[Tokens * Channels];
        private readonly float[] _currPos = new float[Tokens * Channels];
        private readonly float[] _conditioned = new float[Tokens * Channels];
        private readonly float[] _memoryFeatures = new float[(1 + SpatialMemories) * MemorySize];
        private readonly float[] _memoryPositions = new float[(1 + SpatialMemories) * MemorySize];
        private readonly float[] _memoryRaw = new float[MemorySize];
        private readonly float[] _highRes = new float[Side * Side];
        private int _predictionEpoch;
        internal int CommittedFrames { get; private set; }
        internal string Provider => _model.Provider;
        // Milliseconds of the most recent call per stage: encoder, attention, decoder, memory encoder.
        internal readonly double[] StageMilliseconds = new double[4];

        internal EfficientTamCore(string directory, bool directMl, CancellationToken token)
        {
            string key = Path.GetFullPath(directory) + (directMl ? "|dml" : "|cpu");
            using (WorkerGate.Enter(CacheGate, token))
            {
                if (!Cache.TryGetValue(key, out _model)) { _model = Load(directory, directMl); Cache.Add(key, _model); }
            }
        }

        private static Model Load(string directory, bool directMl)
        {
            foreach (var file in Files)
            {
                string path = Path.Combine(directory, file.Name);
                if (Hash(path) != file.Hash)
                { throw new InvalidDataException("EfficientTAM model file checksum mismatch: " + file.Name); }
            }
            var model = new Model();
            byte[] constants = File.ReadAllBytes(Path.Combine(directory, "constants.bin"));
            if (constants.Length != (model.Temporal.Length + model.NoMemory.Length) * 4)
            { throw new InvalidDataException("EfficientTAM constants have an unexpected size."); }
            Buffer.BlockCopy(constants, 0, model.Temporal, 0, model.Temporal.Length * 4);
            Buffer.BlockCopy(constants, model.Temporal.Length * 4, model.NoMemory, 0, model.NoMemory.Length * 4);
            GpuAdapter.Selection adapter = null;
            if (directMl)
            {
                // Only the discrete NVIDIA GPU is qualified; never fall back to an integrated or software adapter.
                adapter = GpuAdapter.FindNvidia() ?? throw new NotSupportedException("No NVIDIA DirectX 12 adapter found.");
            }
            model.Provider = directMl ? "DirectML " + adapter.Name + " (adapter " + adapter.Index + ")" : "CPU";
            try
            {
                model.Encoder = Open(directory, "encoder.onnx", directMl, adapter);
                model.Attention = Open(directory, "memory_attention.onnx", directMl, adapter);
                // The prompt decoder is small: on the CPU it is faster than a GPU round trip and leaves the GPU to
                // the renderer/encoder it shares (measured 9 ms CPU versus 18-25 ms DirectML).
                model.Decoder = Open(directory, "decoder.onnx", false, null);
                model.MemoryEncoder = Open(directory, "memory_encoder.onnx", directMl, adapter);
            }
            catch
            {
                model.Encoder?.Dispose(); model.Attention?.Dispose(); model.Decoder?.Dispose(); model.MemoryEncoder?.Dispose();
                throw;
            }
            return model;
        }

        private static InferenceSession Open(string directory, string name, bool directMl, GpuAdapter.Selection adapter)
        {
            using (var options = new SessionOptions { GraphOptimizationLevel = GraphOptimizationLevel.ORT_ENABLE_ALL })
            {
                if (directMl)
                {
                    options.EnableMemoryPattern = false;
                    options.ExecutionMode = ExecutionMode.ORT_SEQUENTIAL;
                    options.AppendExecutionProvider_DML(adapter.Index);
                }
                else { options.IntraOpNumThreads = 2; options.InterOpNumThreads = 1; }
                return new InferenceSession(Path.Combine(directory, name), options);
            }
        }

        private static float[][] BuildNormalizeLut()
        {
            var lut = new float[3][];
            for (int c = 0; c < 3; c++)
            {
                lut[c] = new float[256];
                for (int value = 0; value < 256; value++)
                { lut[c][value] = ((float)(value / 255.0) - Mean[c]) / Deviation[c]; }
            }
            return lut;
        }

        private static int[] BuildUpsampleIndex()
        {
            var index = new int[Side * 2];
            for (int d = 0; d < Side; d++)
            {
                float source = Math.Max(0f, (d + .5f) * (Low / (float)Side) - .5f);
                int i0 = (int)source;
                index[d * 2] = i0; index[d * 2 + 1] = Math.Min(i0 + 1, Low - 1);
            }
            return index;
        }

        private static float[] BuildUpsampleWeight()
        {
            var weight = new float[Side];
            for (int d = 0; d < Side; d++)
            {
                float source = Math.Max(0f, (d + .5f) * (Low / (float)Side) - .5f);
                weight[d] = source - (int)source;
            }
            return weight;
        }

        // RGB bytes (row-major, 3 per pixel) of one Side x Side crop into normalized CHW floats.
        internal static float[] Normalize(byte[] rgb)
        {
            if (rgb == null || rgb.Length != Side * Side * 3) { throw new ArgumentException("Expected a 512x512 RGB crop."); }
            var image = new float[3 * Side * Side];
            float[] rLut = NormalizeLut[0], gLut = NormalizeLut[1], bLut = NormalizeLut[2];
            const int plane = Side * Side;
            for (int i = 0; i < plane; i++)
            {
                image[i] = rLut[rgb[i * 3]];
                image[plane + i] = gLut[rgb[i * 3 + 1]];
                image[2 * plane + i] = bLut[rgb[i * 3 + 2]];
            }
            return image;
        }

        // Converts one 24-bpp BGR scanline directly into the CHW RGB destination plane row.
        internal static void NormalizeBgrRow(byte[] bgrRow, int y, float[] destination)
        {
            if (bgrRow == null || bgrRow.Length < Side * 3 || destination == null ||
                destination.Length != 3 * Side * Side || (uint)y >= Side)
            { throw new ArgumentException("Expected a 512-pixel BGR row and 3x512x512 destination."); }
            float[] rLut = NormalizeLut[0], gLut = NormalizeLut[1], bLut = NormalizeLut[2];
            const int plane = Side * Side;
            for (int x = 0; x < Side; x++)
            {
                int i = y * Side + x;
                destination[i] = rLut[bgrRow[x * 3 + 2]];
                destination[plane + i] = gLut[bgrRow[x * 3 + 1]];
                destination[2 * plane + i] = bLut[bgrRow[x * 3]];
            }
        }

        // Conditioning frame: box corners in crop pixels; no memory (directly adds the no-memory embedding).
        internal Prediction Prompt(float[] image, float x1, float y1, float x2, float y2)
        {
            Reset();
            Encode(image, readPosition: false);
            for (int c = 0; c < Channels; c++)
            for (int i = 0; i < Tokens; i++) { _pix[c * Tokens + i] = _feature[c * Tokens + i] + _model.NoMemory[c]; }
            // Two prompt points exceed the multimask range: the single-mask output and its token, as upstream
            // with apply_postprocessing off (no stability fallback, no binarization, no hole filling).
            return DecodeAndSelect(new[] { x1, y1, x2, y2 }, new[] { 2, 3 }, true);
        }

        internal Prediction Track(float[] image)
        {
            if (_conditioning == null) { throw new InvalidOperationException("Prompt and commit a conditioning frame first."); }
            _predictionEpoch++;
            Encode(image, readPosition: true);
            Attend();
            return DecodeAndSelect(new[] { 0f, 0f }, new[] { -1 }, false);
        }

        // Computes the 512x512 mask once per prediction into this core's buffer so Measure and Commit share it.
        internal float[] Upsample(Prediction prediction)
        {
            if (prediction == null || prediction.LowRes == null) { throw new ArgumentNullException(nameof(prediction)); }
            if (prediction.Epoch != _predictionEpoch) { throw new InvalidOperationException("Prediction is stale."); }
            if (prediction.HighRes == null)
            {
                Upsample(prediction.LowRes, _highRes);
                prediction.HighRes = _highRes;
            }
            return prediction.HighRes;
        }

        // Writes memory for an admitted prediction; rejected predictions are simply dropped.
        internal void Commit(Prediction prediction)
        {
            if (prediction == null || prediction.LowRes == null) { throw new ArgumentNullException(nameof(prediction)); }
            if (prediction.Epoch != _predictionEpoch) { throw new InvalidOperationException("Prediction is stale."); }
            float[] high = Upsample(prediction);
            var feeds = new[]
            {
                NamedOnnxValue.CreateFromTensor("pix_feat", new DenseTensor<float>(prediction.Feature, new[] { 1, Channels, Grid, Grid })),
                NamedOnnxValue.CreateFromTensor("high_res_mask", new DenseTensor<float>(high, new[] { 1, 1, Side, Side })),
                NamedOnnxValue.CreateFromTensor("binarize", new DenseTensor<float>(new[] { 0f }, new[] { 1 })),
            };
            Memory memory;
            using (var results = Timed(3, () => _model.MemoryEncoder.Run(feeds)))
            {
                var features = TensorSpan(results, "features");
                var pos = TensorSpan(results, "pos");
                if (features.Length != MemorySize || pos.Length != MemorySize)
                { throw new InvalidDataException("EfficientTAM memory encoder output size changed."); }
                // Reuse the oldest recent memory only after encoder output succeeds and matches expected size.
                if (!prediction.FromPrompt && _recent.Count == SpatialMemories)
                { memory = _recent.First.Value; _recent.RemoveFirst(); }
                else if (_freeMemories.Count > 0) { memory = _freeMemories.Pop(); }
                else { memory = new Memory { Feature = new float[MemorySize], Position = new float[MemorySize] }; }
                // Store memory transposed once as [Tokens, MemoryChannels]; bfloat16 is elementwise and bit-identical.
                features.CopyTo(_memoryRaw);
                Transpose(_memoryRaw, memory.Feature, MemoryChannels, Tokens);
                Bfloat16(memory.Feature);
                pos.CopyTo(_memoryRaw);
                Transpose(_memoryRaw, memory.Position, MemoryChannels, Tokens);
            }
            if (prediction.FromPrompt) { _conditioning = memory; _conditioningPointer = prediction.Pointer; }
            else
            {
                _recent.AddLast(memory); _recentPointers.AddLast(prediction.Pointer);
                while (_recentPointers.Count > Pointers) { _recentPointers.RemoveFirst(); }
            }
            CommittedFrames++;
        }

        internal void Reset()
        {
            _predictionEpoch++;
            if (_conditioning != null) { _freeMemories.Push(_conditioning); _conditioning = null; }
            foreach (var memory in _recent) { _freeMemories.Push(memory); }
            _conditioningPointer = null; _recent.Clear(); _recentPointers.Clear(); CommittedFrames = 0;
        }

        private void Encode(float[] image, bool readPosition)
        {
            if (image == null || image.Length != 3 * Side * Side) { throw new ArgumentException("Expected a normalized 512x512 image."); }
            var feeds = new[] { NamedOnnxValue.CreateFromTensor("image", new DenseTensor<float>(image, new[] { 1, 3, Side, Side })) };
            using (var results = Timed(0, () => _model.Encoder.Run(feeds)))
            {
                if (readPosition) { TensorSpan(results, "pos").CopyTo(_position); }
                TensorSpan(results, "feat").CopyTo(_feature);
            }
        }

        // Upstream order: conditioning memory first (temporal slot 6), then oldest to newest recent memories,
        // newest using slot 0; pointers are conditioning then newest to oldest, four 64-wide tokens each.
        private void Attend()
        {
            var spatial = new List<Memory> { _conditioning };
            var slots = new List<int> { 6 };
            int age = _recent.Count;
            foreach (var memory in _recent) { spatial.Add(memory); slots.Add(age - 1); age--; }
            var pointers = new List<float[]> { _conditioningPointer };
            for (var node = _recentPointers.Last; node != null; node = node.Previous) { pointers.Add(node.Value); }
            for (int m = 0; m < spatial.Count; m++)
            {
                int destBase = m * MemorySize;
                Array.Copy(spatial[m].Feature, 0, _memoryFeatures, destBase, MemorySize);
                AppendMemoryPosition(spatial[m].Position, _model.Temporal, slots[m], _memoryPositions, destBase);
            }
            var pointerTokens = new float[pointers.Count * Channels];
            for (int p = 0; p < pointers.Count; p++) { Array.Copy(pointers[p], 0, pointerTokens, p * Channels, Channels); }
            Transpose(_feature, _curr, Channels, Tokens);
            Transpose(_position, _currPos, Channels, Tokens);
            int spatialLength = spatial.Count * MemorySize;
            var feeds = new[]
            {
                NamedOnnxValue.CreateFromTensor("curr", new DenseTensor<float>(_curr, new[] { Tokens, 1, Channels })),
                NamedOnnxValue.CreateFromTensor("curr_pos", new DenseTensor<float>(_currPos, new[] { Tokens, 1, Channels })),
                NamedOnnxValue.CreateFromTensor("spatial", new DenseTensor<float>(new Memory<float>(_memoryFeatures, 0, spatialLength), new[] { spatial.Count * Tokens, 1, MemoryChannels })),
                NamedOnnxValue.CreateFromTensor("spatial_pos", new DenseTensor<float>(new Memory<float>(_memoryPositions, 0, spatialLength), new[] { spatial.Count * Tokens, 1, MemoryChannels })),
                NamedOnnxValue.CreateFromTensor("ptr", new DenseTensor<float>(pointerTokens, new[] { pointers.Count * 4, 1, MemoryChannels })),
                NamedOnnxValue.CreateFromTensor("ptr_pos", new DenseTensor<float>(new float[pointers.Count * Channels], new[] { pointers.Count * 4, 1, MemoryChannels })),
            };
            using (var results = Timed(1, () => _model.Attention.Run(feeds)))
            { TensorSpan(results, "conditioned").CopyTo(_conditioned); }
            Transpose(_conditioned, _pix, Tokens, Channels);
        }

        // Adds one temporal slot embedding sequentially to a memory position already stored as [Tokens, MemoryChannels].
        internal static void AppendMemoryPosition(float[] transposedPosition, float[] temporal, int slot,
            float[] destination, int destinationOffset)
        {
            int temporalBase = slot * MemoryChannels;
            for (int i = 0; i < Tokens; i++)
            for (int c = 0; c < MemoryChannels; c++)
            { destination[destinationOffset + i * MemoryChannels + c] = transposedPosition[i * MemoryChannels + c] + temporal[temporalBase + c]; }
        }

        [System.Runtime.InteropServices.StructLayout(System.Runtime.InteropServices.LayoutKind.Explicit)]
        private struct Bits
        {
            [System.Runtime.InteropServices.FieldOffset(0)] internal float Value;
            [System.Runtime.InteropServices.FieldOffset(0)] internal uint Raw;
        }

        // float32 -> bfloat16 -> float32 with round-to-nearest-even (finite inputs).
        internal static float[] Bfloat16(float[] values)
        {
            var bits = new Bits();
            for (int i = 0; i < values.Length; i++)
            {
                bits.Value = values[i];
                uint raw = bits.Raw;
                bits.Raw = (raw + 0x7FFFu + ((raw >> 16) & 1u)) & 0xFFFF0000u;
                values[i] = bits.Value;
            }
            return values;
        }

        // Cache-friendly tiled transpose [rows, cols] -> [cols, rows] with sequential destination writes.
        internal static void Transpose(float[] source, float[] destination, int rows, int cols)
        {
            for (int c0 = 0; c0 < cols; c0 += TransposeTile)
            {
                int cEnd = Math.Min(c0 + TransposeTile, cols);
                for (int r0 = 0; r0 < rows; r0 += TransposeTile)
                {
                    int rEnd = Math.Min(r0 + TransposeTile, rows);
                    for (int c = c0; c < cEnd; c++)
                    {
                        int dstRow = c * rows;
                        for (int r = r0; r < rEnd; r++) { destination[dstRow + r] = source[r * cols + c]; }
                    }
                }
            }
        }

        private Prediction DecodeAndSelect(float[] points, int[] labels, bool prompt)
        {
            var feeds = new[]
            {
                NamedOnnxValue.CreateFromTensor("pix_feat", new DenseTensor<float>(_pix, new[] { 1, Channels, Grid, Grid })),
                NamedOnnxValue.CreateFromTensor("points", new DenseTensor<float>(points, new[] { 1, labels.Length, 2 })),
                NamedOnnxValue.CreateFromTensor("labels", new DenseTensor<int>(labels, new[] { 1, labels.Length })),
            };
            using (var results = Timed(2, () => _model.Decoder.Run(feeds)))
            {
                var masks = TensorSpan(results, "low_res_masks");
                var ious = TensorSpan(results, "ious");
                var pointers = TensorSpan(results, "obj_ptrs");
                float score = TensorSpan(results, "object_score")[0];
                int choice = prompt ? 0 : 1 + ArgMax(ious, 1);
                var low = new float[Low * Low];
                if (score > 0) { masks.Slice(choice * Low * Low, Low * Low).CopyTo(low); }
                else { for (int i = 0; i < low.Length; i++) { low[i] = NoObjectScore; } }
                var ptr = new float[Channels];
                pointers.Slice(choice * Channels, Channels).CopyTo(ptr);
                return new Prediction
                {
                    LowRes = low, Feature = _feature, Pointer = ptr, ObjectScore = score,
                    Iou = ious[choice], FromPrompt = prompt, Epoch = _predictionEpoch
                };
            }
        }

        private static int ArgMax(ReadOnlySpan<float> values, int start)
        {
            int best = start;
            for (int i = start + 1; i < values.Length; i++) { if (values[i] > values[best]) { best = i; } }
            return best - start;
        }

        // torch.nn.functional.interpolate(bilinear, align_corners=False) from 128 to 512.
        internal static float[] Upsample(float[] low)
        {
            var result = new float[Side * Side];
            Upsample(low, result);
            return result;
        }

        internal static void Upsample(float[] low, float[] result)
        {
            if (low == null || low.Length != Low * Low) { throw new ArgumentException("Expected a 128x128 mask."); }
            if (result == null || result.Length != Side * Side) { throw new ArgumentException("Expected a 512x512 output buffer."); }
            for (int y = 0; y < Side; y++)
            {
                int r0 = UpsampleIndex[y * 2] * Low, r1 = UpsampleIndex[y * 2 + 1] * Low;
                float wy = UpsampleWeight[y];
                for (int x = 0; x < Side; x++)
                {
                    int c0 = UpsampleIndex[x * 2], c1 = UpsampleIndex[x * 2 + 1];
                    float wx = UpsampleWeight[x];
                    float top = low[r0 + c0] + (low[r0 + c1] - low[r0 + c0]) * wx;
                    float bottom = low[r1 + c0] + (low[r1 + c1] - low[r1 + c0]) * wx;
                    result[y * Side + x] = top + (bottom - top) * wy;
                }
            }
        }

        private IDisposableReadOnlyCollection<DisposableNamedOnnxValue> Timed(int stage,
            Func<IDisposableReadOnlyCollection<DisposableNamedOnnxValue>> run)
        {
            var clock = System.Diagnostics.Stopwatch.StartNew();
            var results = run();
            StageMilliseconds[stage] = clock.Elapsed.TotalMilliseconds;
            return results;
        }

        private static ReadOnlySpan<float> TensorSpan(
            IDisposableReadOnlyCollection<DisposableNamedOnnxValue> results, string name)
        {
            foreach (var value in results)
            {
                if (value.Name != name) { continue; }
                var tensor = value.AsTensor<float>();
                return tensor is DenseTensor<float> dense ? dense.Buffer.Span : tensor.ToArray();
            }
            throw new InvalidOperationException("Missing ONNX output tensor: " + name);
        }

        private static string Hash(string path)
        {
            using (var sha = SHA256.Create())
            using (var stream = File.OpenRead(path))
            { return BitConverter.ToString(sha.ComputeHash(stream)).Replace("-", "").ToLowerInvariant(); }
        }

        // Releases this track's memory only; the shared sessions stay loaded for the next selection.
        public void Dispose()
        {
            Reset();
            _freeMemories.Clear();
        }
    }
}
