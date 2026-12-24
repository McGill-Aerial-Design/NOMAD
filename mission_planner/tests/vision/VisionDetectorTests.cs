// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Runtime.CompilerServices;
using System.Text.RegularExpressions;
using System.Threading;
using System.Threading.Tasks;
using Microsoft.ML.OnnxRuntime;
using Microsoft.ML.OnnxRuntime.Tensors;
using Newtonsoft.Json;
using NOMAD.MissionPlanner;

namespace NOMAD.MissionPlanner
{
    internal static class NOMADStorage
    {
        internal static string PluginsDirectory => Path.Combine(
            Environment.GetEnvironmentVariable("NOMAD_VISION_TEST_DATA"), "plugins");
    }
}

internal static class VisionDetectorTests
{
    private static int _checks;
    private static int Main(string[] args)
    {
        if (args.Length == 1 && args[0] == "--gdal-c-runtime") { return GdalCRuntimeFirst(); }
        if (args.Length == 2 && args[0] == "--held-extraction") { return VisionExtractionTests.HoldExtraction(args[1]); }
        if (args.Length == 2 && args[0] == "--load-vision") { return VisionExtractionTests.LoadVision(args[1]); }
        try
        {
            if (args.Length == 1 && args[0] == "--native-cancellation")
            {
                VisionRuntime.EnsureLoaded(CancellationToken.None);
                CheckNativeCancellation();
                Console.WriteLine("PASS: " + _checks + " native cancellation checks."); return 0;
            }
            if (args.Length == 1 && args[0] == "--tracking-benchmark")
            { VisualTrackerTests.BenchmarkCpu(); return 0; }
            if (args.Length == 1 && args[0] == "--cpu-depth-benchmark")
            { VisualTrackerTests.BenchmarkCpuDepth(DepthFixture()); return 0; }
            if (args.Length == 1 && args[0] == "--depth")
            {
                MonocularDepthTests.Run(DepthFixture()); AirframeSegmenterTests.Run(DepthFixture());
                Console.WriteLine("PASS: depth checks."); return 0;
            }
            VisionExtractionTests.Run();
            VisionExtractionTests.FirstTrackingCalls();
            VisualTrackerTests.Run();
            MonocularDepthTests.Run(DepthFixture());
            AirframeSegmenterTests.Run(DepthFixture());
            // The first factory call must work with only embedded ORT resources beside this executable.
            using (var detector = VisionDetectorFactory.Create("", CancellationToken.None))
            { Run(detector, args); }
            VisionExtractionTests.FoldersAreListed();
            Console.WriteLine("PASS: " + _checks + " vision checks.");
            return 0;
        }
        catch (Exception error) { Console.Error.WriteLine(error); return 1; }
    }

    private static string DepthFixture() => Path.Combine(Path.GetDirectoryName(typeof(VisionDetectorTests).Assembly.Location),
        "depth-fixture.png");

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Run(IVideoDetector detector, string[] args)
    {
        var profile = VisionModelProfile.Builtin();
        profile.Validate();
        Check(profile.Labels.Length == 80 && profile.Labels[2] == "car" && profile.Rows == 3549,
            "Builtin model has exact COCO labels and output grid.");
        using (var frame = new Bitmap(4, 2))
        {
            using (var graphics = Graphics.FromImage(frame)) { graphics.Clear(Color.FromArgb(30, 20, 10)); }
            float ratio;
            var pixels = YoloXVideoDetector.Preprocess(frame, 4, CancellationToken.None, out ratio);
            Check(ratio == 1 && pixels[0] == 10 && pixels[16] == 20 && pixels[32] == 30,
                "Preprocess preserves BGR planar 0..255 input.");
            Check(pixels[12] == 114 && pixels[28] == 114 && pixels[44] == 114,
                "Letterbox padding remains at bottom with value 114.");
            using (var canceled = new CancellationTokenSource())
            {
                canceled.Cancel();
                Throws<OperationCanceledException>(() => detector.Detect(frame, canceled.Token),
                    "Pre-canceled inference must stop.");
                Throws<OperationCanceledException>(() => VisionDetectorFactory.Create("", canceled.Token),
                    "Pre-canceled model creation must stop.");
            }
            Check(detector.Detect(frame, CancellationToken.None).Count == 0,
                "Actual model rejects a blank color frame.");
        }
        var values = new float[profile.Rows * 85];
        SetBox(values, 0, -1, -1, 2, 2, .9f);
        SetBox(values, 1, -2, -1, 2, 2, .8f);
        var boxes = YoloXVideoDetector.Decode(values, profile, new Size(100, 100), 1, CancellationToken.None);
        Check(boxes.Count == 1 && boxes[0].ClassId == 2 && boxes[0].Confidence > .89f &&
            boxes[0].Bounds.Left == 0 && boxes[0].Bounds.Top == 0 && boxes[0].Bounds.Right < 100,
            "Raw grid decode clips geometry and suppresses overlapping same-class boxes.");
        values[2] = float.PositiveInfinity;
        values[85 + 4] = float.NaN;
        Check(YoloXVideoDetector.Decode(values, profile, new Size(100, 100), 1, CancellationToken.None).Count == 0,
            "Nonfinite output is rejected.");
        Throws<FormatException>(() => YoloXVideoDetector.Decode(new float[1], profile,
            new Size(100, 100), 1, CancellationToken.None), "Wrong output dimensions fail.");
        CheckYoloXDecodeParity(profile);
        profile.ColorOrder = "RGB";
        Throws<FormatException>(() => profile.Validate(), "Unsupported input color order fails.");
        profile = VisionModelProfile.Builtin();
        profile.AllowedClasses = new[] { 80 };
        Throws<FormatException>(() => profile.Validate(), "Invalid class filtering fails.");
        profile = VisionModelProfile.Builtin();
        profile.ScoreThreshold = float.NaN;
        Throws<FormatException>(() => profile.Validate(), "Nonfinite profile scores fail.");
        CheckProfiles();
        if (args.Length == 1)
        {
            using (var frame = new Bitmap(args[0]))
            {
                var timer = System.Diagnostics.Stopwatch.StartNew();
                var detections = detector.Detect(frame, CancellationToken.None);
                Check(detections.Any(detection => detection.ClassId == 2 && detection.Confidence > .5f),
                    "Actual pinned YOLOX model must detect a car in the owned simulator fixture.");
                Check(detections.All(detection => detection.Bounds.Right <= frame.Width &&
                    detection.Bounds.Bottom <= frame.Height), "Actual detector output stays inside original frame.");
                Console.WriteLine("Owned image: " + detections.Count + " vehicles in " + timer.ElapsedMilliseconds + " ms.");
            }
        }
        else { Console.WriteLine("SKIPPED: owned simulator image check (supply -FixtureImage)."); }
        detector.Dispose();
        using (var frame = new Bitmap(4, 4))
        { Throws<ObjectDisposedException>(() => detector.Detect(frame, CancellationToken.None), "Disposed detector refuses work."); }
    }

    private static void CheckProfiles()
    {
        string directory = Path.Combine(Path.GetTempPath(), "NOMAD-vision-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(directory);
        try
        {
            string path = Path.Combine(directory, "model.json");
            var profile = VisionModelProfile.Builtin();
            string validJson = JsonConvert.SerializeObject(profile);
            File.WriteAllText(path, validJson);
            var loaded = VisionModelProfile.Load(path);
            Check(loaded.Model == Path.Combine(directory, "yolox_nano.onnx"), "Model paths resolve beside profile.");
            File.WriteAllText(loaded.Model, "invalid model");
            Throws<FormatException>(() => loaded.ReadModel(CancellationToken.None), "Model hash is checked before runtime parsing.");
            loaded.Sha256 = VisionModelProfile.Hash(File.ReadAllBytes(loaded.Model));
            try
            {
                VisionDetectorFactory.ValidateModel(loaded, CancellationToken.None);
                throw new Exception("Invalid ONNX bytes passed the model editor's real load test.");
            }
            catch (InvalidOperationException error)
            {
                Check(error.Message.Contains("ONNX weights could not load") && !error.Message.Contains(directory),
                    "Model test hid its actionable failure or exposed an operator path.");
            }
            foreach (string invalidJson in new[]
            {
                validJson.Replace("\"SchemaVersion\":1", "\"SchemaVersion\":1,\"Unexpected\":true"),
                validJson.Replace("\"SchemaVersion\":1", "\"SchemaVersion\":2,\"SchemaVersion\":1"),
                validJson.Replace("\"SchemaVersion\":1", "\"SchemaVersion\":\"1\""),
                validJson.Replace("\"SchemaVersion\":1", "\"schemaVersion\":1"),
                validJson.Replace("\"Strides\":[8,16,32]", "\"Strides\":[\"8\",16,32]"),
                validJson.Replace("\"person\"", "2"),
                validJson + "{}"
            })
            {
                File.WriteAllText(path, invalidJson);
                Throws<JsonException>(() => VisionModelProfile.Load(path),
                    "Unknown, duplicate, wrongly typed, mis-cased or trailing profile content must fail.");
            }
            profile.Model = VisionRuntime.BuiltinModelPath;
            profile.InputSize = 320;
            Throws<FormatException>(() => { using (new YoloXVideoDetector(profile, CancellationToken.None)) { } },
                "Actual tensor metadata must match the selected profile.");
            try
            {
                VisionDetectorFactory.ValidateModel(profile, CancellationToken.None);
                throw new Exception("Wrong tensor profile passed the editor model test.");
            }
            catch (InvalidOperationException error)
            { Check(error.Message.Contains("[1,3,320,320]"), "Model test did not identify the expected tensor shape."); }
        }
        finally { Directory.Delete(directory, true); }
    }

    // ONNX Runtime writes log lines from inside its native calls. An action on a chosen line comes while the call works,
    // on a processor of any speed.
    private static class NativeLog
    {
        private static readonly List<string> Lines = new List<string>();
        private static string _text;
        private static int _left;
        private static Action _action;
        // The native runtime keeps a pointer to this delegate until the process exits.
        internal static readonly DOrtLoggingFunction Line = (parameter, severity, category, id, location, message) =>
        {
            Action action = null;
            lock (Lines)
            {
                Lines.Add(message);
                if (_action != null && message.StartsWith(_text, StringComparison.Ordinal) && --_left == 0)
                { action = _action; _action = null; }
            }
            // The action runs on another thread, as a cancellation in NOMAD does. The native call waits for it here.
            if (action != null) { Task.Run(action).Wait(); }
        };

        // Forgets the lines until now, and runs the action once on the given occurrence of a line that starts with text.
        internal static void On(string text, int occurrence, Action action)
        { lock (Lines) { Lines.Clear(); _text = text; _left = occurrence; _action = action; } }

        internal static bool Has(string text)
        { lock (Lines) { return Lines.Any(line => line.StartsWith(text, StringComparison.Ordinal)); } }
    }

    // The log hook belongs to the process-wide ONNX Runtime environment, so this check has its own process.
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void CheckNativeCancellation()
    {
        var environment = new EnvironmentCreationOptions { logId = "NOMAD tests",
            logLevel = OrtLoggingLevel.ORT_LOGGING_LEVEL_INFO, loggingFunction = NativeLog.Line };
        OrtEnv.CreateInstanceWithOptions(ref environment);
        var model = File.ReadAllBytes(VisionRuntime.BuiltinModelPath);
        // The graph is ready at this line. The weights, the kernels and the end of the load still follow it.
        const string weights = "Saving initialized tensors", loaded = "Session successfully initialized";
        using (var options = new SessionOptions { IntraOpNumThreads = 1, InterOpNumThreads = 1,
            LogSeverityLevel = OrtLoggingLevel.ORT_LOGGING_LEVEL_INFO })
        using (var canceled = new CancellationTokenSource())
        using (canceled.Token.Register(() => options.SetLoadCancellationFlag(true)))
        {
            NativeLog.On(weights, 1, canceled.Cancel);
            CheckConcurrentNativeCancellation("model load", () =>
            {
                using (new InferenceSession(model, options)) { }
            }, canceled);
            Check(!NativeLog.Has(loaded), "A canceled native model load went on to its end.");
        }
        string profile = Path.Combine(Path.GetTempPath(), "NOMAD-cancellation-" + Guid.NewGuid().ToString("N"));
        using (var options = new SessionOptions
            { IntraOpNumThreads = 1, InterOpNumThreads = 1, GraphOptimizationLevel = GraphOptimizationLevel.ORT_DISABLE_ALL,
                LogSeverityLevel = OrtLoggingLevel.ORT_LOGGING_LEVEL_INFO,
                ProfileOutputPathPrefix = profile, EnableProfiling = true }) // EnableProfiling reads the prefix.
        using (var runOptions = new RunOptions())
        using (var canceled = new CancellationTokenSource())
        using (canceled.Token.Register(() => runOptions.Terminate = true))
        {
            var tensor = new DenseTensor<float>(new float[3 * 416 * 416], new[] { 1, 3, 416, 416 });
            NamedOnnxValue[] inputs;
            string[] outputs;
            int all;
            NativeLog.On(weights, 1, () => { });
            using (var session = new InferenceSession(model, options))
            {
                Check(NativeLog.Has(loaded), "A complete native model load must log its end.");
                inputs = new[] { NamedOnnxValue.CreateFromTensor(session.InputMetadata.Single().Key, tensor) };
                outputs = new[] { session.OutputMetadata.Single().Key };
                using (session.Run(inputs)) { }
                all = NodesRun(session);
            }
            using (var session = new InferenceSession(model, options))
            {
                // The first run of a session gets its memory while its nodes run. The first growth is for the first
                // node and the fourth is for the tenth node of this model.
                NativeLog.On("Extending BFCArena", 4, canceled.Cancel);
                CheckConcurrentNativeCancellation("inference", () =>
                {
                    using (session.Run(inputs, outputs, runOptions)) { }
                }, canceled);
                int ran = NodesRun(session);
                Check(ran > 1 && ran * 2 < all, "Native inference must stop between its nodes: " + ran + " of " + all + " ran.");
                Console.WriteLine("Native inference stopped after " + ran + " of " + all + " nodes.");
                using (var recovered = session.Run(inputs))
                { Check(recovered.Single().AsTensor<float>().Length == 3549 * 85, "Native inference recovers after cancellation."); }
            }
        }
    }

    // Ends the profile of a session and returns the number of graph nodes that ran.
    private static int NodesRun(InferenceSession session)
    {
        string path = session.EndProfiling();
        try { return Regex.Matches(File.ReadAllText(path), "_kernel_time\"").Count; }
        finally { File.Delete(path); }
    }

    private static void CheckConcurrentNativeCancellation(string operation, Action action, CancellationTokenSource canceled)
    {
        var task = Task.Factory.StartNew(() =>
        {
            try { action(); return (Exception)null; }
            catch (Exception error) { return error; }
        }, CancellationToken.None, TaskCreationOptions.LongRunning, TaskScheduler.Default);
        // The five seconds start at the cancellation, not at the work before it.
        SpinWait.SpinUntil(() => canceled.IsCancellationRequested || task.IsCompleted, TimeSpan.FromMinutes(1));
        Check(task.Wait(5000), "Native " + operation + " must complete within five seconds after cancellation.");
        Check(canceled.IsCancellationRequested, "Native " + operation + " did not log the line that cancels it.");
        Check(task.Result is OnnxRuntimeException &&
            (task.Result.Message.IndexOf("cancel", StringComparison.OrdinalIgnoreCase) >= 0 ||
             task.Result.Message.IndexOf("terminate", StringComparison.OrdinalIgnoreCase) >= 0),
            "Native " + operation + " must report native cancellation; " + (task.Result?.Message ?? "completed normally"));
        Console.WriteLine("Native " + operation + " canceled while it ran: " + task.Result.Message);
    }

    private static void SetBox(float[] output, int row, float x, float y, float width, float height, float score)
    {
        int offset = row * 85;
        output[offset] = x; output[offset + 1] = y;
        output[offset + 2] = width; output[offset + 3] = height;
        output[offset + 4] = score; output[offset + 7] = 1;
    }

    // Compares optimized YoloXVideoDetector.Decode against the old class-loop-first formula on random, NaN/Inf,
    // out-of-range, exact threshold boundary, ties, and two sequential calls with different data.
    private static void CheckYoloXDecodeParity(VisionModelProfile profile)
    {
        var rng = new Random(9001);
        int cols = profile.Labels.Length + 5;
        var frame = new Size(640, 480);
        for (int pass = 0; pass < 2; pass++)
        {
            var data = new float[profile.Rows * cols];
            for (int r = 0; r < profile.Rows; r++)
            {
                int o = r * cols;
                data[o] = (float)(rng.NextDouble() * 4.0 - 1.0); data[o + 1] = (float)(rng.NextDouble() * 4.0 - 1.0);
                data[o + 2] = (float)(rng.NextDouble() * 2.0 + 0.2); data[o + 3] = (float)(rng.NextDouble() * 2.0 + 0.2);
                data[o + 4] = (r % 25 == pass) ? (float)(0.30 + rng.NextDouble() * 0.70) : (float)(rng.NextDouble() * 0.40);
                for (int c = 0; c < profile.Labels.Length; c++) { data[o + 5 + c] = (float)(rng.NextDouble() * 0.99); }
            }
            // Invalid class with low/high objectness, invalid objectness, exact threshold boundary, and exact ties.
            data[0 * cols + 4] = 0.10f; data[0 * cols + 7] = float.NaN;
            data[1 * cols + 4] = 0.10f; data[1 * cols + 7] = 1.5f;
            data[2 * cols + 4] = 0.90f; data[2 * cols + 12] = float.NaN;
            data[3 * cols + 4] = 0.90f; data[3 * cols + 12] = float.PositiveInfinity;
            data[4 * cols + 4] = 0.90f; data[4 * cols + 12] = -0.01f;
            data[5 * cols + 4] = 0.90f; data[5 * cols + 12] = 1.01f;
            data[6 * cols + 4] = float.NaN; data[6 * cols + 7] = 0.95f;
            data[7 * cols + 4] = float.PositiveInfinity; data[7 * cols + 7] = 0.95f;
            data[8 * cols + 4] = -0.1f; data[8 * cols + 7] = 0.95f;
            data[9 * cols + 4] = 1.1f; data[9 * cols + 7] = 0.95f;
            data[10 * cols + 4] = profile.ScoreThreshold;
            for (int c = 0; c < profile.Labels.Length; c++) { data[10 * cols + 5 + c] = 0f; }
            data[10 * cols + 7] = 1.0f; data[10 * cols + 10] = 1.0f; // Boundary + tie: class 2 wins over class 5.
            data[11 * cols + 4] = 0.85f;
            for (int c = 0; c < profile.Labels.Length; c++) { data[11 * cols + 5 + c] = 0.75f; }

            float ratio = pass == 0 ? 0.65f : 1.0f;
            var expected = ReferenceDecodeYoloX(data, profile, frame, ratio);
            var actual = YoloXVideoDetector.Decode(data.AsSpan(), profile, frame, ratio, CancellationToken.None);
            CheckDetectionsEqual(expected, actual, "YoloX Decode pass " + pass);
        }
    }

    private static IReadOnlyList<VideoDetection> ReferenceDecodeYoloX(float[] values, VisionModelProfile profile,
        Size frame, float ratio)
    {
        int columns = profile.Labels.Length + 5;
        var candidates = new List<VideoDetection>();
        int row = 0;
        foreach (int stride in profile.Strides)
        {
            for (int y = 0; y < profile.InputSize / stride; y++)
            {
                for (int x = 0; x < profile.InputSize / stride; x++, row++)
                {
                    int offset = row * columns;
                    int label = 0;
                    bool invalid = false;
                    for (int c = 0; c < profile.Labels.Length; c++)
                    {
                        float p = values[offset + 5 + c];
                        if (!VideoDetection.Finite(p) || p < 0 || p > 1) { invalid = true; break; }
                        if (p > values[offset + 5 + label]) { label = c; }
                    }
                    if (invalid) { continue; }
                    float objectness = values[offset + 4];
                    float score = objectness * values[offset + 5 + label];
                    if (!VideoDetection.Finite(objectness) || objectness < 0 || objectness > 1 ||
                        score < profile.ScoreThreshold || !profile.AllowedClasses.Contains(label)) { continue; }
                    double cx = (values[offset] + x) * stride / ratio;
                    double cy = (values[offset + 1] + y) * stride / ratio;
                    double w = Math.Exp(values[offset + 2]) * stride / ratio;
                    double h = Math.Exp(values[offset + 3]) * stride / ratio;
                    if (double.IsNaN(cx) || double.IsInfinity(cx) || double.IsNaN(cy) || double.IsInfinity(cy) ||
                        double.IsNaN(w) || double.IsInfinity(w) || double.IsNaN(h) || double.IsInfinity(h)) { continue; }
                    float left = (float)Math.Max(0, Math.Min(frame.Width, cx - w / 2));
                    float top = (float)Math.Max(0, Math.Min(frame.Height, cy - h / 2));
                    float right = (float)Math.Max(0, Math.Min(frame.Width, cx + w / 2));
                    float bottom = (float)Math.Max(0, Math.Min(frame.Height, cy + h / 2));
                    if (right - left < 1 || bottom - top < 1) { continue; }
                    candidates.Add(new VideoDetection(label, profile.Labels[label], score,
                        RectangleF.FromLTRB(left, top, right, bottom)));
                }
            }
        }
        candidates.Sort((left, right) => right.Confidence.CompareTo(left.Confidence));
        var selected = new List<VideoDetection>();
        foreach (var candidate in candidates)
        {
            if (!selected.Any(item => item.ClassId == candidate.ClassId &&
                YoloXVideoDetector.IntersectionOverUnion(item.Bounds, candidate.Bounds) > profile.NmsThreshold))
            { selected.Add(candidate); }
            if (selected.Count == 100) { break; }
        }
        return selected.AsReadOnly();
    }

    private static void CheckDetectionsEqual(IReadOnlyList<VideoDetection> expected, IReadOnlyList<VideoDetection> actual,
        string name)
    {
        Check(expected.Count == actual.Count, name + " count mismatch: " + expected.Count + " vs " + actual.Count);
        for (int i = 0; i < expected.Count; i++)
        {
            VideoDetection a = expected[i], b = actual[i];
            Check(a.ClassId == b.ClassId && a.Label == b.Label &&
                FloatBits(a.Confidence) == FloatBits(b.Confidence) &&
                FloatBits(a.Bounds.X) == FloatBits(b.Bounds.X) &&
                FloatBits(a.Bounds.Y) == FloatBits(b.Bounds.Y) &&
                FloatBits(a.Bounds.Width) == FloatBits(b.Bounds.Width) &&
                FloatBits(a.Bounds.Height) == FloatBits(b.Bounds.Height),
                name + " detection mismatch at index " + i);
        }
    }

    private static int FloatBits(float value) => BitConverter.ToInt32(BitConverter.GetBytes(value), 0);

    [System.Runtime.InteropServices.DllImport("kernel32.dll", CharSet = System.Runtime.InteropServices.CharSet.Unicode)]
    private static extern IntPtr LoadLibraryEx(string path, IntPtr file, uint flags);

    // Fresh process: Mission Planner's GDAL loads a 2017 Visual C++ runtime before plugins start. With that copy
    // already loaded by name, ONNX Runtime must still load (in its own activation context) and run inference.
    private static int GdalCRuntimeFirst()
    {
        string gdal = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.ProgramFilesX86),
            "Mission Planner", "gdal", "x64");
        if (!File.Exists(Path.Combine(gdal, "msvcp140.dll")))
        { Console.WriteLine("SKIP: Mission Planner GDAL C runtime not installed."); return 0; }
        foreach (string name in new[] { "vcruntime140.dll", "msvcp140.dll" })
        {
            // LOAD_WITH_ALTERED_SEARCH_PATH, as GDAL resolves its own directory.
            if (LoadLibraryEx(Path.Combine(gdal, name), IntPtr.Zero, 8) == IntPtr.Zero)
            { Console.WriteLine("FAIL: could not load GDAL's " + name); return 1; }
        }
        try
        {
            using (var detector = VisionDetectorFactory.Create("", CancellationToken.None))
            using (var frame = new Bitmap(320, 240))
            { detector.Detect(frame, CancellationToken.None); }
            if (!string.IsNullOrEmpty(Environment.GetEnvironmentVariable("NOMAD_TEST_TAM_MODEL")))
            {
                using (var tracker = VisualTrackerFactory.Create(CancellationToken.None, VisualTrackingMode.Object, true))
                using (var frame = new Bitmap(640, 480))
                using (var graphics = Graphics.FromImage(frame))
                {
                    graphics.Clear(Color.DarkOliveGreen);
                    graphics.FillEllipse(Brushes.SaddleBrown, 280, 200, 80, 60);
                    tracker.Initialize(frame, new RectangleF(270, 190, 100, 80), CancellationToken.None);
                    tracker.Update(frame, CancellationToken.None);
                }
                Console.WriteLine("PASS: GPU Object tracker runs with GDAL's 2017 C runtime already loaded.");
            }
            Console.WriteLine("PASS: ONNX Runtime loads and infers with GDAL's 2017 C runtime already loaded.");
            return 0;
        }
        catch (Exception error)
        {
            Console.WriteLine("FAIL: ONNX Runtime beside GDAL's C runtime: " + error.Message);
            return 1;
        }
    }

    private static void Check(bool condition, string message)
    {
        if (!condition) { throw new Exception(message); }
        _checks++;
    }

    private static void Throws<T>(Action action, string message) where T : Exception
    {
        try { action(); } catch (T) { _checks++; return; }
        throw new Exception(message);
    }
}
