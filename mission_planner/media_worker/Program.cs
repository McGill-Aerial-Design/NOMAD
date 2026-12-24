// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Concurrent;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.IO.MemoryMappedFiles;
using System.IO.Pipes;
using System.Linq;
using System.Runtime.InteropServices;
using System.Security.AccessControl;
using System.Security.Principal;
using System.Text;
using System.Threading;
using System.Threading.Tasks;

namespace NOMAD.MissionPlanner
{
    internal static class NOMADStorage
    { internal static string PluginsDirectory => Path.Combine(MediaServer.CacheRoot, "plugins"); }

    internal static class MediaServer
    {
        internal static string CacheRoot;
        private static string _pipe, _secret, _prefix, _gst;
        private static int _parent;
        private static long _epoch, _next;
        private static bool _fixture;
        private static readonly ConcurrentDictionary<long, Resource> Resources = new ConcurrentDictionary<long, Resource>();
        private static readonly object GpuGate = new object();

        [DllImport("kernel32.dll", SetLastError = true)]
        private static extern bool GetNamedPipeClientProcessId(Microsoft.Win32.SafeHandles.SafePipeHandle pipe, out uint id);

        private static int Main(string[] args)
        {
            if (args.Length != 7 || !int.TryParse(args[2], out _parent) || !long.TryParse(args[3], out _epoch)) { return 64; }
            _pipe = args[0]; _secret = args[1]; CacheRoot = Path.GetFullPath(args[4]); _gst = args[5];
            _fixture = args[6] == "fixture"; _prefix = "Local\\NOMAD.Media." + _secret + ".";
            // NOMAD_FIXTURE_START_MS: a fixture start takes this long, as on a stopped disk or a full CPU.
            if (_fixture && int.TryParse(Environment.GetEnvironmentVariable("NOMAD_FIXTURE_START_MS"), out int startMs))
            { Thread.Sleep(startMs); }
            // Exit with Mission Planner, not with its heartbeat: Windows can suspend a live Mission Planner for
            // seconds (a crash report dump took 3 s), and the job object already kills this worker on a host crash.
            Process parent;
            try { parent = Process.GetProcessById(_parent); }
            catch (ArgumentException) { return 71; }
            Task.Factory.StartNew(() => { parent.WaitForExit(); Environment.Exit(71); },
                TaskCreationOptions.LongRunning);
            Task.Factory.StartNew(Watch, TaskCreationOptions.LongRunning);
            VisualTrackerFactory.LoadNotice = text => StartLog(() => WriteLog(text + Environment.NewLine));
            Record("Listener", () =>
            {
                while (true)
                {
                    var security = new PipeSecurity();
                    security.SetAccessRuleProtection(true, false);
                    security.AddAccessRule(new PipeAccessRule(WindowsIdentity.GetCurrent().User,
                        PipeAccessRights.FullControl, AccessControlType.Allow));
                    var stream = new NamedPipeServerStream(_pipe, PipeDirection.InOut, 64, PipeTransmissionMode.Byte,
                        PipeOptions.Asynchronous, 65536, 65536, security);
                    stream.WaitForConnection();
                    if (!GetNamedPipeClientProcessId(stream.SafePipeHandle, out uint client) || client != _parent)
                    { Refuse("it is not from the Mission Planner of this worker."); stream.Dispose(); continue; }
                    if (Resources.Count >= 60)
                    { Refuse("60 resources are open."); stream.Dispose(); continue; }
                    Task.Factory.StartNew(() => Serve(stream), TaskCreationOptions.LongRunning);
                }
            });
            return 70;
        }

        private static void Watch()
        {
            while (true)
            {
                long now = Stopwatch.GetTimestamp();
                foreach (var resource in Resources.Values)
                {
                    long closing = Interlocked.Read(ref resource.Closing);
                    if (closing != 0 && Seconds(now - closing) > 2) { Environment.Exit(72); }
                    int budget = Volatile.Read(ref resource.Budget);
                    long active = Interlocked.Read(ref resource.Active);
                    if (active != 0 && Seconds(now - active) * 1000 > budget)
                    { Environment.Exit(73); }
                }
                Thread.Sleep(50);
            }
        }

        private static double Seconds(long ticks) => ticks / (double)Stopwatch.Frequency;

        // The last line of defense for work of this process that no request waits for.
        private static void Record(string name, Action work)
        {
            try { work(); }
            catch (Exception error) { LogError(name, error); }
        }

        private static readonly object LogGate = new object();
        private const long MaxLogBytes = 1024 * 1024;
        private static int _lostErrors;

        // The worker does not contain Log.cs, so it has its own file beside nomad.log. The text has no message of the error,
        // because that can have a camera address or a path of the operator.
        private static void LogError(string name, Exception error)
        {
            string text = "";
            for (var cause = error; cause != null; cause = cause.InnerException)
            {
                text += (text == "" ? "" : "caused by ") + cause.GetType().FullName + " 0x" + cause.HResult.ToString("X8") +
                    Environment.NewLine + cause.StackTrace + Environment.NewLine;
            }
            WriteLog(name + " failed: " + text);
        }

        // On its own thread: the disk can be slow, and the parent stops this worker 200 ms after the end of a connection.
        // An error that leaves this thread ends the worker. WriteLog handles IOException, with its path and folder types, and
        // UnauthorizedAccessException. The path is valid, because Main made it with GetFullPath, so no other error can come.
        private static Thread StartLog(Action write)
        {
            var thread = new Thread(() => write()) { IsBackground = true };
            thread.Start();
            return thread;
        }

        private static readonly FailureLimit Refusals = new FailureLimit();

        // For a connection that this worker does not serve. The secret is not in the text. A program that tries again and
        // again gets one line for each reason in 30 s.
        private static void Refuse(string reason)
        {
            if (!Refusals.Allow("Connection", new IOException(reason), FailureLimit.WindowSeconds, out int count)) { return; }
            StartLog(() => WriteLog("Connection refused" + FailureLimit.Times(count) + ": " + reason + Environment.NewLine));
        }

        private static void WriteLog(string text)
        {
            string path = Path.Combine(NOMADStorage.PluginsDirectory, "NOMAD", "media-worker.log");
            lock (LogGate)
            {
                string line = DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss.fff") + " " + text;
                if (_lostErrors > 0) { line = _lostErrors + " errors before this one were lost." + Environment.NewLine + line; }
                // NOMAD_FIXTURE_LOG_MS: each write takes this long, as on a slow disk.
                if (_fixture && int.TryParse(Environment.GetEnvironmentVariable("NOMAD_FIXTURE_LOG_MS"), out int slowMs))
                { Thread.Sleep(slowMs); }
                for (int attempt = 1; ; attempt++)
                {
                    try { AppendLog(path, line); _lostErrors = 0; return; }
                    // A second worker can move the full file now, so try again. A folder without write access stays an
                    // error: the next line and the next ping have the number.
                    catch (Exception failure) when (failure is IOException || failure is UnauthorizedAccessException)
                    {
                        if (attempt == 2) { _lostErrors++; return; }
                        Thread.Sleep(50);
                    }
                }
            }
        }

        private static void AppendLog(string path, string line)
        {
            Directory.CreateDirectory(Path.GetDirectoryName(path));
            // debt: two workers that reach 1 MB at the same moment lose one old log; revisit when an operator needs two
            // windows with full logs; then roll over under a named mutex
            var info = new FileInfo(path);
            if (info.Exists && info.Length >= MaxLogBytes)
            {
                File.Delete(path + ".old");
                File.Move(path, path + ".old");
            }
            // As in Log.cs: the worker of a second Mission Planner can write this file at the same time.
            byte[] bytes = Encoding.UTF8.GetBytes(line);
            using (var file = new FileStream(path, FileMode.Append, FileSystemRights.AppendData,
                FileShare.ReadWrite | FileShare.Delete, bytes.Length, FileOptions.None))
            { file.Write(bytes, 0, bytes.Length); }
        }

        // For nomad.log, through the ping. Null when there is no problem.
        private static string Warning()
        {
            int lost = Volatile.Read(ref _lostErrors);
            string log = lost == 0 ? null : "The media worker cannot write media-worker.log. Errors that are lost: " + lost + ".";
            return VisionRuntime.HoldWarning == null || log == null ? VisionRuntime.HoldWarning ?? log :
                VisionRuntime.HoldWarning + " " + log;
        }

        private static void Serve(NamedPipeServerStream stream)
        {
            Resource resource = null;
            Exception cleanup = null;
            try
            {
                var hello = MediaWire.Read(stream);
                if (hello.Operation != "hello" || hello.Secret != _secret || hello.Epoch != _epoch)
                { Refuse("a wrong first message, secret or epoch."); return; }
                bool control = hello.Text == "control";
                if (!control)
                {
                    resource = new Resource(Interlocked.Increment(ref _next));
                    if (!Resources.TryAdd(resource.Id, resource)) { Refuse("the number of the resource is in use."); return; }
                    if (_fixture && hello.Text == "fixture:held-hello")
                    { resource.LastOperation = "held hello"; Thread.Sleep(Timeout.Infinite); }
                }
                MediaWire.Write(stream, new MediaMessage
                { Request = hello.Request, Resource = resource?.Id ?? 0, Epoch = _epoch, Text = NomadRelease.SourceSha });
                while (stream.IsConnected)
                {
                    var request = MediaWire.Read(stream);
                    if (request.Epoch != _epoch || request.Resource != (resource?.Id ?? 0))
                    { Refuse("a request for a different epoch or resource."); return; }
                    var reply = new MediaMessage { Request = request.Request, Resource = request.Resource, Epoch = _epoch };
                    if (control)
                    {
                        if (request.Operation == "ping")
                        {
                            reply.Warning = Warning();
                            reply.Text = string.Join(",", Resources.Values.Select(value => value.LastOperation + ":" +
                                (value.Active == 0 ? "idle" :
                                    Seconds(Stopwatch.GetTimestamp() - value.Started).ToString("F1"))));
                        }
                        else if (request.Operation == "vision-folders") { reply.Text = string.Join("|", VisionRuntime.Folders); }
                        else if (request.Operation == "closed") { reply.End = !Resources.ContainsKey(request.Ticks); }
                        else if (_fixture && request.Operation == "stats")
                        {
                            reply.Width = Resources.Values.Count(value => value.Kind == "pipeline");
                            reply.Height = Resources.Values.Count(value => value.Kind == "tracker");
                            reply.Mode = Resources.Values.Count(value => value.Kind == "detector");
                            reply.Ticks = MediaPixels.AllocatedBytes;
                            reply.Text = string.Join(",", Resources.Values.Where(value => Interlocked.Read(ref value.Active) != 0)
                                .Select(value => value.LastOperation));
                        }
                        else if (request.Operation == "cancel")
                        {
                            if (Resources.TryGetValue(request.Ticks, out var canceled)) { canceled.Cancel(); }
                        }
                        else if (request.Operation == "stop") { Environment.Exit(0); }
                        else if (_fixture && request.Operation == "crash") { Environment.Exit(74); }
                        else { throw new InvalidDataException(); }
                    }
                    else
                    {
                        try { resource.Execute(request, reply); }
                        catch (Exception error)
                        {
                            reply.Refused = error is SelectionRefusedException;
                            reply.Error = error is OperationCanceledException ? "canceled" : reply.Refused ? error.Message :
                                MediaWire.OperatorError(error.GetBaseException().Message);
                            reply.Detail = Detail(request.Operation, error);
                            reply.Code = error.GetBaseException().HResult;
                        }
                        finally { Interlocked.Exchange(ref resource.Active, 0); NativeProgress.Current = null; }
                    }
                    MediaWire.Write(stream, reply);
                    if (resource?.Cancellation.IsCancellationRequested == true) { break; }
                }
            }
            // The parent closed the pipe: the usual end.
            catch (IOException) { return; }
            // The cause is only here, and the parent stops this worker 200 ms after the end of the pipe. So the pipe stays
            // open until the log has the cause, but not longer than 1 s. If the disk is slower, the cause can be lost. If
            // two connections fail on a slow disk, normally only the first cause is in the log.
            catch (Exception error) { StartLog(() => LogError("Connection", error)).Join(1000); }
            finally
            {
                stream.Dispose();
                if (resource != null)
                {
                    try { resource.Dispose(); }
                    catch (Exception error) { cleanup = error; }
                    Resources.TryRemove(resource.Id, out _);
                }
                // Only now: Watch and the parent end the worker when this cleanup takes 2 s, and a disk can be slow.
                if (cleanup != null) { LogError("Cleanup", cleanup); }
            }
        }

        // The text for the log of the parent. Only the operations on image data give the message: the messages of the
        // others can contain a camera address or a path of the operator. "estimate-airframe" also loads its model.
        private static string Detail(string operation, Exception error)
        {
            bool images = operation == "initialize" || operation == "track" || operation == "detect" || operation == "estimate";
            string text = "";
            for (var cause = error; cause != null; cause = cause.InnerException)
            {
                text += (cause == error ? "" : Environment.NewLine + "caused by ") + cause.GetType().Name + " 0x" +
                    cause.HResult.ToString("X8") + (images && cause.InnerException == null ? ": " + cause.Message : "");
                // Only types and methods: the file information of a stack has paths.
                foreach (var frame in new StackTrace(cause, false).GetFrames() ?? Array.Empty<StackFrame>())
                {
                    var method = frame.GetMethod();
                    text += Environment.NewLine + "   at " + method?.DeclaringType?.FullName + "." + method?.Name;
                }
            }
            return text;
        }

        private sealed class Resource : IDisposable
        {
            internal readonly long Id;
            internal readonly CancellationTokenSource Cancellation = new CancellationTokenSource();
            // Active is the start of the budget: a step or a wait sets it again. Started stays, for the log of NOMAD.
            internal long Active, Started, Closing;
            internal int Budget = 2000;
            private IVideoPipeline _pipeline;
            private IVideoDetector _detector;
            private IVisualTracker _tracker;
            private MonocularDepth _depth;
            private AirframeSegmenter _airframe;
            private bool _gpu, _fixtureDetector, _fixtureTracker, _fixtureDepth;
            private string _fixtureModel, _fixtureLoad, _kind;
            private int _fixturePeriod = 33, _fixtureDepthMs;
            private FisheyeLens _lens;
            private int _lensFovDeg;
            private LensRectifier _rectifier;
            internal string LastOperation;
            private Bitmap _pending;
            private long _ticks;
            private DateTime _utc;
            // Owned by the Serve thread of this resource: kept open while mapping name, capacity and access stay equal.
            private MemoryMappedFile _mappingFile;
            private MemoryMappedViewAccessor _mappingView;
            private string _mappingName;
            private int _mappingCapacity;
            private bool _mappingWritable;

            internal string Kind => _kind;
            internal Resource(long id) { Id = id; }
            internal void Begin(int budget)
            { Interlocked.Exchange(ref Active, Stopwatch.GetTimestamp()); Volatile.Write(ref Budget, budget); }
            private void Start(string operation)
            {
                LastOperation = operation;
                Interlocked.Exchange(ref Started, Stopwatch.GetTimestamp());
                Begin(2000);
            }
            internal void Cancel()
            {
                if (Interlocked.CompareExchange(ref Closing, Stopwatch.GetTimestamp(), 0) != 0) { return; }
                Task.Run(() => Record("Cancel", () =>
                {
                    try { Cancellation.Cancel(); }
                    // The resource is gone already, so no work is left to cancel.
                    catch (ObjectDisposedException) { return; }
                }));
            }

            private void HoldFixture()
            {
                LastOperation = "held " + LastOperation;
                Thread.Sleep(Timeout.Infinite);
            }

            private void WaitForFixtureLoad(CancellationToken token)
            {
                LastOperation = "loading"; // For the test: only now this operation has the GPU.
                using (var loaded = EventWaitHandle.OpenExisting(_fixtureLoad))
                { WaitHandle.WaitAny(new[] { loaded, token.WaitHandle }); }
                token.ThrowIfCancellationRequested();
            }

            internal void Execute(MediaMessage request, MediaMessage reply)
            {
                var token = Cancellation.Token; token.ThrowIfCancellationRequested();
                Start(request.Operation);
                NativeProgress.Current = () => Interlocked.Exchange(ref Active, Stopwatch.GetTimestamp());
                if (request.Operation == "pipeline" || request.Operation == "detector" || request.Operation == "tracker" ||
                    request.Operation == "depth")
                { if (_kind != null) { throw new InvalidDataException(); } _kind = request.Operation; }
                switch (request.Operation)
                {
                    case "pipeline":
                        Begin(120000);
                        if (!_fixture) { GStreamerNative.Configure(_gst); _pipeline = new GStreamerVideoPipeline(); }
                        break;
                    case "start":
                        string pipeline = FisheyeLens.Detach(request.Text, out _lens, out _lensFovDeg);
                        if (_fixture)
                        {
                            _fixtureModel = pipeline;
                            _fixturePeriod = pipeline == "fixture:120" ? 8 : pipeline == "fixture:60" ? 16 : 33;
                            if (_fixtureModel == "fixture:hang-start") { HoldFixture(); }
                        }
                        else { _pipeline.Start(pipeline, token); }
                        break;
                    case "read":
                        if (_pending != null) { throw new InvalidDataException(); }
                        if (_fixture)
                        {
                            if (_fixtureModel == "fixture:hang-read") { HoldFixture(); }
                            Thread.Sleep(_fixturePeriod); token.ThrowIfCancellationRequested();
                            _pending = _lens == null ? new Bitmap(64, 48) : FixtureLensFrame(_lens.Width, _lens.Height);
                            _ticks = Stopwatch.GetTimestamp(); _utc = DateTime.UtcNow;
                        }
                        else { _pending = _pipeline.ReadFrame(token, out _ticks, out _utc); }
                        if (_pending == null) { reply.End = true; break; }
                        if (_lens != null) { var fisheye = _pending; _pending = null; _pending = Rectified(fisheye); }
                        Deliver(request, reply);
                        break;
                    case "fetch":
                        if (_pending == null) { throw new InvalidDataException(); }
                        Deliver(request, reply);
                        break;
                    case "detector":
                        Begin(120000); _fixtureModel = request.Model;
                        if (_fixture && request.Model == "fixture:no-nvidia")
                        { throw new InvalidOperationException("Tracker load failed", new NotSupportedException(MediaWire.NvidiaUnavailable)); }
                        if (_fixture && request.Model == "fixture:vc-runtime")
                        { throw new InvalidOperationException(MediaWire.VisualCppRequired); }
                        if (_fixture && request.Model == "fixture:private-error")
                        { throw new IOException("private model path and camera credentials"); }
                        if (_fixture && request.Model == "fixture:hang-load") { HoldFixture(); }
                        if (_fixture && request.Model.StartsWith("fixture:", StringComparison.Ordinal))
                        { _fixtureDetector = true; reply.Text = "fixture"; }
                        else { _detector = VisionDetectorFactory.Create(request.Model, token); reply.Text = _detector.Identity; }
                        break;
                    case "detect":
                        var frame = MediaPixels.Read(request, _prefix, OpenView(request, false));
                        try
                        {
                            if (_fixtureDetector)
                            {
                                if (_fixtureModel == "fixture:hang") { HoldFixture(); }
                                reply.Detections = Array.Empty<MediaDetection>();
                            }
                            else { reply.Detections = _detector.Detect(frame, token).Select(MediaDetection.From).ToArray(); }
                        }
                        finally { MediaPixels.Dispose(frame); }
                        break;
                    case "tracker":
                        Begin(120000); _gpu = request.Gpu; _fixtureTracker = _fixture;
                        if (_fixture && _gpu && request.Mode == (int)VisualTrackingMode.Object) { HoldFixture(); }
                        if (!_fixtureTracker) { _tracker = VisualTrackerFactory.Create(token, (VisualTrackingMode)request.Mode, _gpu); }
                        reply.Text = (_tracker as EfficientTamVisualTracker)?.Provider ?? "CPU";
                        break;
                    case "initialize":
                    case "track":
                        var trackingFrame = MediaPixels.Read(request, _prefix, OpenView(request, false));
                        try
                        {
                            Action run = () =>
                            {
                                Begin(request.Operation == "initialize" ? 5000 : 2000);
                                token.ThrowIfCancellationRequested();
                                var context = new VisualFrameContext(request.Hint, request.Discontinuous);
                                if (_fixtureTracker && request.Operation == "initialize")
                                {
                                    _fixtureModel = request.Bounds?.X == 14 ? "fixture:hang-track" : "";
                                    if (request.Bounds?.X == 13) { HoldFixture(); }
                                    if (request.Bounds?.X == 15) { throw new SelectionRefusedException("Drag a tighter outline."); }
                                    if (request.Bounds?.X == 16) { throw new InvalidOperationException("Tracker fixture cause"); }
                                }
                                if (_fixtureTracker && request.Operation == "track" && _fixtureModel == "fixture:hang-track")
                                { HoldFixture(); }
                                if (_fixtureTracker)
                                { reply.State = (int)VisualTrackingState.Verified; reply.Bounds = new RectangleF(8, 8, 16, 16);
                                  reply.Aim = new PointF(16, 16); reply.Text = "Verified fixture"; }
                                else if (request.Operation == "initialize")
                                { _tracker.Initialize(trackingFrame, request.Bounds.Value, token, context); }
                                else
                                {
                                    var result = _tracker.Update(trackingFrame, token, context);
                                    reply.State = (int)result.State; reply.Bounds = result.Bounds;
                                    reply.Aim = result.AimPoint; reply.Hint = result.MotionSearchHint; reply.Text = result.Status;
                                }
                            };
                            if (_gpu) { Begin(120000); using (WorkerGate.Enter(GpuGate, token)) { run(); } } else { run(); }
                        }
                        finally { MediaPixels.Dispose(trackingFrame); }
                        break;
                    case "depth":
                        Begin(120000);
                        if (_fixture)
                        {
                            // NOMAD_FIXTURE_DEPTH_LOAD: each fixture estimate first waits for this event, as the first
                            // estimate with the airframe model waits for the load of this model.
                            // NOMAD_FIXTURE_DEPTH_MS: then it takes this long, as the CPU model does. Only this time
                            // counts for the 2 s of an estimate.
                            _fixtureLoad = Environment.GetEnvironmentVariable("NOMAD_FIXTURE_DEPTH_LOAD");
                            int.TryParse(Environment.GetEnvironmentVariable("NOMAD_FIXTURE_DEPTH_MS"), out _fixtureDepthMs);
                            _fixtureDepth = true; reply.Text = "fixture"; break;
                        }
                        _depth = MonocularDepth.Create(new Size(request.Width, request.Height), token);
                        reply.Text = _depth.Identity;
                        break;
                    case "estimate":
                    case "estimate-airframe":
                        if (_depth == null && !_fixtureDepth) { throw new InvalidDataException(); }
                        if (_fixtureDepth && request.Operation != "estimate") { throw new InvalidDataException(); }
                        var depthFrame = MediaPixels.Read(request, _prefix, OpenView(request, false));
                        // DirectML sessions share the GPU with EfficientTAM; serialize them like the tracker.
                        try
                        {
                            Begin(120000);
                            using (WorkerGate.Enter(GpuGate, token))
                            {
                                bool airframe = request.Operation == "estimate-airframe";
                                if (airframe && _airframe == null) { _airframe = AirframeSegmenter.Create(token); }
                                if (_fixtureDepth && _fixtureLoad != null) { WaitForFixtureLoad(token); }
                                Begin(2000);
                                if (_fixtureDepth && _fixtureDepthMs > 0) { Thread.Sleep(_fixtureDepthMs); }
                                reply.Depth = _fixtureDepth ? FixtureDepth(depthFrame) :
                                    _depth.Estimate(depthFrame, token);
                                if (airframe)
                                {
                                    reply.Airframe = _airframe.Estimate(depthFrame, 2 * MonocularDepth.GridColumns,
                                        2 * MonocularDepth.GridRows, token);
                                }
                            }
                        }
                        finally { MediaPixels.Dispose(depthFrame); }
                        reply.Width = MonocularDepth.GridColumns; reply.Height = MonocularDepth.GridRows;
                        break;
                    case "builtin":
                        Begin(120000); VisionRuntime.EnsureLoaded(token); reply.Text = VisionRuntime.BuiltinModelPath;
                        break;
                    case "validate":
                        Begin(120000);
                        var profile = Newtonsoft.Json.JsonConvert.DeserializeObject<VisionModelProfile>(request.Text);
                        VisionDetectorFactory.ValidateModel(profile, token);
                        break;
                    default: throw new InvalidDataException("Unknown media operation.");
                }
            }

            // Every consumer gets its pixels after this point, so all of them see the pinhole image. The map belongs
            // to this resource, which one pipeline start owns: a lens change starts a new pipeline and a new map.
            private Bitmap Rectified(Bitmap frame)
            {
                try
                {
                    if (_rectifier == null || _rectifier.Width != frame.Width || _rectifier.Height != frame.Height)
                    {
                        Begin(10000);
                        _rectifier = new LensRectifier(_lens, _lensFovDeg, frame.Width, frame.Height);
                        Begin(2000);
                    }
                    return _rectifier.Rectify(frame);
                }
                finally { MediaPixels.Dispose(frame); }
            }

            // Fixture only: a horizontal grey ramp (column x is grey 255 x / (width - 1)), so a test can tell which
            // lens map made a rectified pixel.
            private static Bitmap FixtureLensFrame(int width, int height)
            {
                var frame = new Bitmap(width, height, System.Drawing.Imaging.PixelFormat.Format32bppArgb);
                var bits = frame.LockBits(new Rectangle(0, 0, width, height),
                    System.Drawing.Imaging.ImageLockMode.WriteOnly, System.Drawing.Imaging.PixelFormat.Format32bppArgb);
                var row = new int[width];
                for (int x = 0; x < width; x++)
                {
                    int grey = x * 255 / Math.Max(1, width - 1);
                    row[x] = unchecked((int)0xFF000000) | grey << 16 | grey << 8 | grey;
                }
                for (int y = 0; y < height; y++) { Marshal.Copy(row, 0, bits.Scan0 + y * bits.Stride, width); }
                frame.UnlockBits(bits);
                return frame;
            }

            // Fixture only: each cell's mean brightness (0-1) on the depth model's grid, a cheap deterministic model.
            private static float[] FixtureDepth(Bitmap frame)
            {
                int width = frame.Width, height = frame.Height;
                int columns = MonocularDepth.GridColumns, rows = MonocularDepth.GridRows;
                var bits = frame.LockBits(new Rectangle(0, 0, width, height),
                    System.Drawing.Imaging.ImageLockMode.ReadOnly, System.Drawing.Imaging.PixelFormat.Format32bppArgb);
                var bytes = new byte[bits.Stride * height];
                try { Marshal.Copy(bits.Scan0, bytes, 0, bytes.Length); }
                finally { frame.UnlockBits(bits); }
                var grid = new float[columns * rows];
                for (int cell = 0; cell < grid.Length; cell++)
                {
                    int row = cell / columns, column = cell % columns;
                    double sum = 0; int count = 0;
                    for (int y = row * height / rows; y < (row + 1) * height / rows; y++)
                    {
                        for (int x = column * width / columns; x < (column + 1) * width / columns; x++)
                        { int at = y * bits.Stride + x * 4; sum += bytes[at] + bytes[at + 1] + bytes[at + 2]; count++; }
                    }
                    grid[cell] = count == 0 ? float.NaN : (float)(sum / (3 * 255.0 * count));
                }
                return grid;
            }

            private MemoryMappedViewAccessor OpenView(MediaMessage request, bool write)
            {
                MediaPixels.Validate(request, _prefix);
                if (_mappingView != null && _mappingName == request.Mapping &&
                    _mappingCapacity == request.Capacity && _mappingWritable == write)
                { return _mappingView; }
                DisposeMapping();
                var file = MemoryMappedFile.OpenExisting(request.Mapping,
                    write ? MemoryMappedFileRights.ReadWrite : MemoryMappedFileRights.Read);
                try
                {
                    var view = file.CreateViewAccessor(0, request.Capacity,
                        write ? MemoryMappedFileAccess.Write : MemoryMappedFileAccess.Read);
                    _mappingFile = file; _mappingView = view;
                    _mappingName = request.Mapping; _mappingCapacity = request.Capacity; _mappingWritable = write;
                    return view;
                }
                catch { file.Dispose(); throw; }
            }

            private void DisposeMapping()
            {
                try { _mappingView?.Dispose(); }
                finally
                {
                    _mappingView = null; _mappingFile?.Dispose(); _mappingFile = null;
                    _mappingName = null; _mappingCapacity = 0; _mappingWritable = false;
                }
            }

            private void Deliver(MediaMessage request, MediaMessage reply)
            {
                reply.Width = _pending.Width; reply.Height = _pending.Height; reply.Ticks = _ticks;
                reply.UtcTicks = _utc.Ticks;
                int bytes = MediaWire.PixelBytes(reply.Width, reply.Height);
                if (request.Mapping == null || request.Capacity < bytes)
                { DisposeMapping(); reply.NeedBuffer = true; return; }
                request.Width = reply.Width; request.Height = reply.Height;
                MediaPixels.Write(_pending, request, _prefix, OpenView(request, true));
                MediaPixels.Dispose(_pending); _pending = null;
            }

            public void Dispose()
            {
                Start("dispose");
                Cancel();
                try
                {
                    if (_fixture && _fixtureModel == "fixture:hang-dispose") { HoldFixture(); }
                    if (_fixture && _fixtureModel == "fixture:slow-dispose") { Thread.Sleep(1000); }
                    if (_fixture && _fixtureModel == "fixture:fail-dispose") { throw new InvalidOperationException("private path"); }
                    _tracker?.Dispose(); _detector?.Dispose(); _depth?.Dispose(); _airframe?.Dispose(); _pipeline?.Dispose();
                }
                finally { DisposeMapping(); MediaPixels.Dispose(_pending); _pending = null; Cancellation.Dispose(); }
            }
        }
    }
}
