// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.IO.MemoryMappedFiles;
using System.Linq;
using System.Runtime.InteropServices;
using System.Text;
using System.Text.RegularExpressions;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;
using NOMAD.MissionPlanner;

internal static partial class VideoLifetimeTests
{
    private static void VideoThreadPoolAvailability()
    {
        ThreadPool.GetMinThreads(out int minimum, out int minimumIo);
        ThreadPool.GetMaxThreads(out int maximum, out int maximumIo);
        var pipeline = new FakeVideoPipeline();
        VideoSession first = null, second = null;
        try
        {
            Check(ThreadPool.SetMinThreads(2, minimumIo) && ThreadPool.SetMaxThreads(2, maximumIo),
                "Could not establish the two-worker thread-pool fixture");
            first = new VideoSession(() => pipeline); second = new VideoSession(() => pipeline);
            first.Start("fixture", "thread-pool-fixture"); second.Start("fixture", "thread-pool-fixture");
            Check(SpinWait.SpinUntil(() => first.State == VideoState.Streaming &&
                second.State == VideoState.Streaming, TimeSpan.FromSeconds(3)),
                "Shared video startup exhausted the two-worker thread pool");
            pipeline.Frames.Add(SolidVideoImage(Color.Blue));
            using (var a = NextVideoFrame(first))
            using (var b = NextVideoFrame(second))
            { Check(a.Fresh && b.Fresh, "Shared video did not deliver fresh frames with a bounded thread pool"); }
            var work = Task.Run(() => 1);
            Check(work.Wait(1000) && work.Result == 1, "Live video prevented unrelated thread-pool work");
        }
        finally
        {
            ThreadPool.SetMaxThreads(maximum, maximumIo);
            ThreadPool.SetMinThreads(minimum, minimumIo);
            first?.Dispose(); second?.Dispose();
            if (first != null) { Wait(first.Completion, "first bounded-pool video cleanup"); }
            if (second != null) { Wait(second.Completion, "second bounded-pool video cleanup"); }
        }
        CheckClean(pipeline);
    }

    // The first message compiles the JSON code, which can take a large part of the 2 s limits of the worker connection on a
    // slow PC. The worker cases do that before their first start.
    private static void CompileWorkerMessages()
    {
        using (var stream = new MemoryStream())
        {
            MediaWire.Write(stream, new MediaMessage { Operation = "ping" });
            stream.Position = 0; MediaWire.Read(stream);
        }
    }

    // The first start in a new folder also writes and scans the 255 MB worker file. It must not need a pool thread for
    // any of this. A start that needs one never ends while the pool is occupied, so the limit only has to be far above
    // the slowest disk and scan (56 s measured). It is not a limit for the speed of a start: the warm case has that.
    private static void MediaWorkerColdStartWithoutPool()
    {
        CompileWorkerMessages();
        ThreadPool.GetMinThreads(out int minimum, out int minimumIo);
        ThreadPool.GetMaxThreads(out int maximum, out int maximumIo);
        string directory = Path.Combine(Path.GetTempPath(), "NOMAD-media-cold-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(directory);
        MediaWorkerHost.FixtureMode = true; MediaWorkerHost.FixtureDirectory = directory;
        using (var occupied = new CountdownEvent(2))
        using (var release = new ManualResetEventSlim())
        {
            Task<MediaWorkerDetector> startup = null;
            var workers = new Task[0];
            try
            {
                Check(ThreadPool.SetMinThreads(2, minimumIo) && ThreadPool.SetMaxThreads(2, maximumIo),
                    "Could not limit the pool to two workers");
                workers = new[] { Task.Run(() => { occupied.Signal(); release.Wait(); }),
                    Task.Run(() => { occupied.Signal(); release.Wait(); }) };
                Check(occupied.Wait(5000), "Both pool workers were not occupied");
                MediaWorkerHost.RequestStart();
                startup = Task.Factory.StartNew(() => new MediaWorkerDetector("fixture:ok", CancellationToken.None),
                    CancellationToken.None, TaskCreationOptions.LongRunning, TaskScheduler.Default);
                bool ended = SpinWait.SpinUntil(() => startup.IsCompleted, TimeSpan.FromMinutes(3));
                Check(ended, "The first start in a new folder waits for an occupied pool");
                using (startup.GetAwaiter().GetResult()) { }
            }
            // The cleanup below can fail too, and its error would replace this one.
            catch (Exception error) { Console.Error.WriteLine("Before the cleanup: " + error); throw; }
            finally
            {
                release.Set();
                ThreadPool.SetMaxThreads(maximum, maximumIo); ThreadPool.SetMinThreads(minimum, minimumIo);
                try
                {
                    Wait(Task.WhenAll(workers), "occupied pool worker release");
                    // A start that waited for the pool unpacks only now, and the shutdown needs its end.
                    if (startup != null) { SpinWait.SpinUntil(() => startup.IsCompleted, TimeSpan.FromMinutes(1)); }
                    MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "cold fixture worker exit");
                }
                finally { MediaWorkerHost.FixtureMode = false; MediaWorkerHost.FixtureDirectory = null; }
                MediaWorkerHost.RequestStart();
                DeleteFixtureDirectory(directory);
            }
        }
    }

    private static void MediaWorkerPoolStarvation()
    {
        CompileWorkerMessages();
        ThreadPool.GetMinThreads(out int minimum, out int minimumIo);
        ThreadPool.GetMaxThreads(out int maximum, out int maximumIo);
        string directory = Path.Combine(Path.GetTempPath(), "NOMAD-media-pool-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(directory);
        MediaWorkerHost.FixtureMode = true; MediaWorkerHost.FixtureDirectory = directory;
        using (var occupied = new CountdownEvent(2))
        using (var release = new ManualResetEventSlim())
        {
            Task first = null, second = null;
            Task<MediaWorkerDetector> startup = null;
            Task<MediaWorkerDetector> handshake = null;
            try
            {
                // The first start in a folder writes and scans the 255 MB worker file. On a busy PC this takes longer than
                // the 10 s below, also with a free pool. Do it first, so that the time below shows only a start that waits
                // for the pool. The cold case checks the first start.
                MediaWorkerHost.RequestStart();
                using (new MediaWorkerDetector("fixture:ok", CancellationToken.None)) { }
                MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "worker exit before the pool is occupied");
                Check(ThreadPool.SetMinThreads(2, minimumIo) && ThreadPool.SetMaxThreads(2, maximumIo),
                    "Could not establish the two-worker heartbeat fixture");
                first = Task.Run(() => { occupied.Signal(); release.Wait(); });
                second = Task.Run(() => { occupied.Signal(); release.Wait(); });
                Check(occupied.Wait(5000), "Both fixture pool workers were not occupied");
                MediaWorkerHost.RequestStart();
                startup = Task.Factory.StartNew(() => new MediaWorkerDetector("fixture:ok", CancellationToken.None),
                    CancellationToken.None, TaskCreationOptions.LongRunning, TaskScheduler.Default);
                WaitUi(() => startup.IsCompleted, "native startup without an available pool worker");
                var detector = startup.GetAwaiter().GetResult();
                long epoch = MediaWorkerHost.WorkerEpoch;
                var worker = CurrentMediaWorker();
                Thread.Sleep(2500);
                Check(!worker.Process.HasExited && MediaWorkerHost.WorkerEpoch == epoch,
                    "An exhausted parent pool killed the native worker heartbeat");
                Check(GetField<string>(worker, "_lastPing") != "no ping yet",
                    "The worker supervision waits for the exhausted parent pool");
                using (var image = new Bitmap(64, 48))
                { Check(detector.Detect(image, CancellationToken.None).Count == 0,
                    "Native operations failed while the parent pool remained occupied"); }
                MediaWorkerHost.FixtureHoldResourceHello = true;
                handshake = Task.Factory.StartNew(() => new MediaWorkerDetector("fixture:ok", CancellationToken.None),
                    CancellationToken.None, TaskCreationOptions.LongRunning, TaskScheduler.Default);
                WaitUi(() => handshake.IsCompleted, "stalled resource handshake retirement without a pool worker");
                Check(handshake.IsFaulted && handshake.Exception.GetBaseException() is MediaWorkerException &&
                    MediaWorkerHost.CanRecover, "A stalled handshake did not enter the one-recovery failure path");
                MediaWorkerHost.FixtureHoldResourceHello = false;
                var recovery = Task.Factory.StartNew(() => new MediaWorkerDetector("fixture:ok", CancellationToken.None),
                    CancellationToken.None, TaskCreationOptions.LongRunning, TaskScheduler.Default);
                WaitUi(() => recovery.IsCompleted, "native handshake recovery without a pool worker");
                using (var recovered = recovery.GetAwaiter().GetResult())
                { Check(MediaWorkerHost.WorkerEpoch > epoch, "Handshake recovery reused the failed child"); }
            }
            finally
            {
                release.Set();
                MediaWorkerHost.FixtureHoldResourceHello = false;
                ThreadPool.SetMaxThreads(maximum, maximumIo); ThreadPool.SetMinThreads(minimum, minimumIo);
                if (first != null) { Wait(first, "first occupied pool worker release"); }
                if (second != null) { Wait(second, "second occupied pool worker release"); }
                if (startup != null)
                {
                    WaitUi(() => startup.IsCompleted, "starved native startup retirement");
                    if (startup.Status == TaskStatus.RanToCompletion) { startup.Result.Dispose(); }
                }
                if (handshake != null)
                {
                    WaitUi(() => handshake.IsCompleted, "stalled resource handshake cleanup");
                    if (handshake.Status == TaskStatus.RanToCompletion) { handshake.Result.Dispose(); }
                }
                try { MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "pool fixture worker exit"); }
                finally { MediaWorkerHost.FixtureMode = false; MediaWorkerHost.FixtureDirectory = null; }
                MediaWorkerHost.RequestStart();
                DeleteFixtureDirectory(directory);
            }
        }
    }

    private static MediaWorkerHost.Worker CurrentMediaWorker() => (MediaWorkerHost.Worker)
        typeof(MediaWorkerHost).GetField("_current", System.Reflection.BindingFlags.Static |
            System.Reflection.BindingFlags.NonPublic).GetValue(null);

    // Windows suspends Mission Planner while it writes a crash report dump (3 s seen live). The worker must outlive
    // a suspended parent: it exits only when the parent process ends.
    private static void MediaWorkerSuspendedParent()
    {
        string directory = Path.Combine(Path.GetTempPath(), "NOMAD-media-suspend-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(directory);
        MediaWorkerHost.FixtureMode = true; MediaWorkerHost.FixtureDirectory = directory;
        try
        {
            MediaWorkerHost.RequestStart();
            using (var detector = new MediaWorkerDetector("fixture:ok", CancellationToken.None))
            {
                var worker = CurrentMediaWorker();
                long epoch = MediaWorkerHost.WorkerEpoch;
                string suspend = "$n = Add-Type -Name N -Namespace S -PassThru -MemberDefinition '" +
                    "[DllImport(\"ntdll.dll\")] public static extern int NtSuspendProcess(IntPtr h); " +
                    "[DllImport(\"ntdll.dll\")] public static extern int NtResumeProcess(IntPtr h);'; " +
                    "$p = Get-Process -Id " + Process.GetCurrentProcess().Id + "; " +
                    "$s = $n::NtSuspendProcess($p.Handle); Start-Sleep -Milliseconds 3000; " +
                    "$r = $n::NtResumeProcess($p.Handle); exit $(if ($s -eq 0 -and $r -eq 0) { 0 } else { 1 })";
                double gap = SuspendParent(suspend);
                Check(gap > 2.5, "The parent was not suspended for 2.5 s: longest gap " + gap + " s");
                Thread.Sleep(500);
                Check(!worker.Process.HasExited && !worker.IsFailed && MediaWorkerHost.WorkerEpoch == epoch,
                    "A 3 s parent suspension stopped the media worker: " + MediaWorkerHost.LastFailure);
                using (var image = new Bitmap(64, 48))
                { Check(detector.Detect(image, CancellationToken.None).Count == 0,
                    "The media worker did not answer after the parent resumed"); }
            }
        }
        finally
        {
            try { MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "suspension fixture worker exit"); }
            finally { MediaWorkerHost.FixtureMode = false; MediaWorkerHost.FixtureDirectory = null; }
            MediaWorkerHost.RequestStart();
            DeleteFixtureDirectory(directory);
        }
    }

    // Runs the suspension helper and returns the longest gap, in seconds, that a ticker in this process saw.
    private static double SuspendParent(string script)
    {
        long gap = 0, last = Stopwatch.GetTimestamp();
        using (var stop = new ManualResetEventSlim())
        {
            var ticker = Task.Factory.StartNew(() =>
            {
                // Windows gives an interrupted wait its remaining time after the resume. The helper can exit before
                // that time ends, so the sample after the stop signal also counts: it can hold the suspension.
                bool stopped;
                do
                {
                    stopped = stop.Wait(20);
                    long now = Stopwatch.GetTimestamp();
                    gap = Math.Max(gap, now - last); last = now;
                }
                while (!stopped);
            }, TaskCreationOptions.LongRunning);
            var start = new ProcessStartInfo("powershell.exe",
                "-NoProfile -NonInteractive -Command \"" + script.Replace("\"", "\\\"") + "\"")
            { UseShellExecute = false, CreateNoWindow = true };
            using (var helper = Process.Start(start))
            {
                Check(helper.WaitForExit(60000) && helper.ExitCode == 0, "The parent suspension helper failed");
            }
            stop.Set(); Wait(ticker, "suspension gap ticker");
        }
        return gap / (double)Stopwatch.Frequency;
    }

    private static void MediaWorkerShutdownHandles()
    {
        string directory = Path.Combine(Path.GetTempPath(), "NOMAD-media-handles-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(directory);
        MediaWorkerHost.FixtureMode = true; MediaWorkerHost.FixtureDirectory = directory;
        MediaWorkerHost.Worker worker = null, stalled = null;
        try
        {
            MediaWorkerHost.RequestStart();
            using (var detector = new MediaWorkerDetector("fixture:ok", CancellationToken.None)) { }
            worker = CurrentMediaWorker();
            var handle = worker.Process.SafeHandle;
            using (var observer = Process.GetProcessById(worker.Id))
            {
                MediaWorkerHost.Shutdown();
                Wait(MediaWorkerHost.ShutdownCompletion, "shutdown with no subsequent Open");
                Check(observer.WaitForExit(2000), "Shutdown completed before the owned child exited");
                Check(handle.IsClosed && MediaWorkerHost.WorkerEpoch == 0,
                    "Shutdown retained the retired process handle or current-worker reference");
            }
            // A power loss can leave zeros in a cached worker file. The next start must replace the file, not fail.
            string cached = Directory.GetFiles(directory, "NOMADMediaWorker.exe.config", SearchOption.AllDirectories).Single();
            byte[] content = File.ReadAllBytes(cached);
            File.WriteAllBytes(cached, new byte[content.Length]);
            MediaWorkerHost.RequestStart();
            // A second Mission Planner that reads the damaged file blocks the replacement: one clear error, no loop.
            using (File.Open(cached, FileMode.Open, FileAccess.Read, FileShare.Read))
            {
                string held = "no error";
                try { using (MediaWorkerHost.Open(CancellationToken.None)) { } }
                catch (IOException error) { held = error.Message; }
                Check(held.Contains("NOMADMediaWorker.exe.config") && held.Contains("Close any other Mission Planner"),
                    "A held damaged worker file did not give the operator a clear error: " + held);
            }
            File.SetAttributes(cached, FileAttributes.ReadOnly);
            // A shutdown whose exit wait times out still closes the process handle once the child exits.
            using (var detector = new MediaWorkerDetector("fixture:ok", CancellationToken.None)) { }
            stalled = CurrentMediaWorker();
            Check(File.ReadAllBytes(cached).SequenceEqual(content), "A damaged cached worker file was not replaced");
            var stalledHandle = stalled.Process.SafeHandle;
            MediaWorkerHost.FixtureStallExit = true;
            MediaWorkerHost.Shutdown();
            var completion = MediaWorkerHost.ShutdownCompletion;
            Check(SpinWait.SpinUntil(() => completion.IsCompleted, 10000) && completion.IsFaulted &&
                completion.Exception.GetBaseException().Message == "Owned media worker did not exit.",
                "A stalled exit did not report the timeout: " + completion.Status);
            Check(SpinWait.SpinUntil(() => stalledHandle.IsClosed, 5000),
                "A shutdown that timed out kept the process handle after the child exited");
        }
        finally
        {
            MediaWorkerHost.FixtureStallExit = false;
            try { MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "handle fixture worker exit"); }
            finally
            {
                worker?.Dispose(); stalled?.Dispose();
                MediaWorkerHost.FixtureMode = false; MediaWorkerHost.FixtureDirectory = null;
            }
            MediaWorkerHost.RequestStart();
            DeleteFixtureDirectory(directory);
        }
    }

    // A start that fails after the child process started (here the job attach) must not leave the child running:
    // outside the job it would wait for a connection until Mission Planner exits.
    private static void MediaWorkerFailedStart()
    {
        string directory = Path.Combine(Path.GetTempPath(), "NOMAD-media-attach-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(directory);
        MediaWorkerHost.FixtureMode = true; MediaWorkerHost.FixtureDirectory = directory;
        try
        {
            MediaWorkerHost.RequestStart();
            MediaWorkerHost.FixtureFailAttach = true;
            Exception failure = null;
            try { using (new MediaWorkerDetector("fixture:ok", CancellationToken.None)) { } }
            catch (Exception error) { failure = error; }
            Check(failure is System.ComponentModel.Win32Exception, "The job attach fixture did not fail: " + failure);
            var clock = Stopwatch.StartNew();
            while (LiveWorkersUnder(directory).Count > 0 && clock.ElapsedMilliseconds < 2000) { Thread.Sleep(20); }
            var live = LiveWorkersUnder(directory);
            Check(live.Count == 0, "A failed worker start left its child running: process " + string.Join(", ", live));
            Check(MediaWorkerHost.WorkerEpoch == 0, "A failed worker start became the current worker");
        }
        finally
        {
            MediaWorkerHost.FixtureFailAttach = false;
            // Keep later cases clean when the check above fails.
            foreach (int id in LiveWorkersUnder(directory))
            { using (var orphan = Process.GetProcessById(id)) { orphan.Kill(); orphan.WaitForExit(2000); } }
            try { MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "attach fixture cleanup"); }
            finally { MediaWorkerHost.FixtureMode = false; MediaWorkerHost.FixtureDirectory = null; }
            MediaWorkerHost.RequestStart();
            DeleteFixtureDirectory(directory);
        }
    }

    // Windows can give a folder as a short 8.3 path (RUNNER~1), for example the temporary folder of an operator with a
    // long user name. The worker must start from it. Other drives than the system drive often have no short names.
    private static void MediaWorkerShortPath()
    {
        string data = Environment.GetFolderPath(Environment.SpecialFolder.CommonApplicationData);
        var name = new StringBuilder(1024);
        Check(GetShortPathName(data, name, name.Capacity) > 0, "Windows gave no short path for " + data);
        string root = name.ToString();
        Check(root.Contains("~"), "This computer has no short name for " + data + "; this case needs one: " + root);
        string directory = Path.Combine(root, "NOMAD-media-short-" + Guid.NewGuid().ToString("N"));
        MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "worker exit before the short path");
        try
        {
            Directory.CreateDirectory(directory);
            MediaWorkerHost.FixtureMode = true; MediaWorkerHost.FixtureDirectory = directory;
            MediaWorkerHost.RequestStart();
            using (new MediaWorkerDetector("fixture:ok", CancellationToken.None))
            {
                Check(LiveWorkersUnder(directory).Contains(CurrentMediaWorker().Id),
                    "The worker does not run from the short path " + directory);
            }
        }
        finally
        {
            try { MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "short path worker exit"); }
            finally { MediaWorkerHost.FixtureMode = false; MediaWorkerHost.FixtureDirectory = null; }
            MediaWorkerHost.RequestStart();
            DeleteFixtureDirectory(directory);
        }
    }

    // The operator gets the text of a refused region, and the log gets the cause of a tracker error.
    private static void CheckWorkerFailures(string directory)
    {
        var path = typeof(Log).GetField("_logPath", System.Reflection.BindingFlags.Static | System.Reflection.BindingFlags.NonPublic);
        var previous = path.GetValue(null); string log = Path.Combine(directory, "worker-failures.log");
        var wrong = new List<string>();
        Log.Flush(5000); path.SetValue(null, log);
        try
        {
            using (var tracker = new MediaWorkerTracker(CancellationToken.None, VisualTrackingMode.Object, false))
            using (var image = new Bitmap(64, 48))
            using (var canceled = new CancellationTokenSource())
            {
                Exception Initialize(float x, CancellationToken token)
                {
                    try { tracker.Initialize(image, new RectangleF(x, 8, 16, 16), token); return null; }
                    catch (Exception error) { return error; }
                }
                var refused = Initialize(15, CancellationToken.None); var broken = Initialize(16, CancellationToken.None);
                if (!(refused is SelectionRefusedException) || refused.Message != "Drag a tighter outline.")
                { wrong.Add("The worker did not give the text of a refused region: " + refused); }
                Check(broken is InvalidOperationException && broken.Message == MediaWire.OperationUnavailable,
                    "The worker showed its own error to the operator: " + broken);
                Initialize(16, CancellationToken.None); Initialize(16, CancellationToken.None);
                tracker.Dispose(); canceled.Cancel();
                var late = Initialize(8, canceled.Token);
                if (!(late is OperationCanceledException)) { wrong.Add("Canceled work on a closed channel is a fault: " + late); }
            }
            try { new MediaWorkerDetector("fixture:private-error", CancellationToken.None).Dispose(); }
            catch (InvalidOperationException error) { Log.Info("Fixture: " + error.Message); }
            Check(Log.Flush(30000), "The log did not finish.");
            string text = File.ReadAllText(log);
            if (!text.Contains("initialize failed: InvalidOperationException") || !text.Contains("Tracker fixture cause") ||
                !text.Contains("detector failed: IOException"))
            { wrong.Add("The log does not have the cause of a worker error: " + text); }
            int entries = text.Split(new[] { "initialize failed" }, StringSplitOptions.None).Length - 1;
            if (entries != 1) { wrong.Add("Three equal failures have " + entries + " entries in the log, not 1."); }
            string[] stack = text.Split('\n').Where(line => line.StartsWith("   at ")).ToArray();
            // The method that failed, and the method that called it: the full stack.
            if (!stack.Any(line => line.Contains("MediaServer+Resource.Execute")) ||
                !stack.Any(line => line.Contains("MediaServer.Serve")))
            { wrong.Add("The log does not have the stack of a worker error: " + text); }
            Check(!stack.Any(line => line.Contains(":") || line.Contains("\\")), "The stack in the log has a path: " + text);
            Check(!text.Contains("private model path"), "The log has a private text of the worker.");
            Check(wrong.Count == 0, string.Join(Environment.NewLine, wrong));
        }
        finally { Log.Flush(5000); path.SetValue(null, previous); }
    }

    // A failed depth estimate and a failed detection: each turns off only itself, and the log has the cause. The newest error
    // comes first, and the end of the media worker replaces the text of an old target.
    private static void AnalysisFailures()
    {
        const string old = "Old tracker text.";
        string directory = Path.Combine(Path.GetTempPath(), "NOMAD-media-analysis-" + Guid.NewGuid().ToString("N"));
        string log = Path.Combine(directory, "analysis.log");
        var path = typeof(Log).GetField("_logPath", System.Reflection.BindingFlags.Static | System.Reflection.BindingFlags.NonPublic);
        MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "worker exit before the analysis failures");
        Log.Flush(5000); var previous = path.GetValue(null);
        try
        {
            Directory.CreateDirectory(directory); path.SetValue(null, log);
            MediaWorkerHost.FixtureMode = true; MediaWorkerHost.FixtureDirectory = directory;
            using (var session = new VideoSession(MediaWorkerPipeline.Create, (model, token) => new FakeDetector
                { Fail = true, Cause = "Analysis cause" }))
            {
                void Until(Func<bool> ready, string name) => Check(SpinWait.SpinUntil(ready, 30000), "Timed out waiting for " + name +
                    ": " + session.State + "; " + session.DepthStatus + "; " + session.AnalysisError);
                session.MarkAirframe = true; // The fixture worker refuses this estimate.
                session.ConfigureDepth(true); session.Start("fixture");
                Until(() => !session.DepthEnabled, "the depth failure");
                const string depth = "Depth off: " + MediaWire.OperationUnavailable;
                Check(session.DepthStatus == depth && session.AnalysisError == depth && session.State == VideoState.Streaming,
                    "A depth failure shows: " + session.DepthStatus + "; " + session.AnalysisError);
                typeof(VideoSession).GetMethod("SetTrackerError", Private).Invoke(session, new object[] { old });
                Check(session.AnalysisError == old + " " + depth, "A later error is not first: " + session.AnalysisError);
                session.MarkAirframe = false; session.ConfigureDepth(true);
                Until(() => session.TakeDepthSample() != null, "depth after its failure");
                session.ConfigureDetection(true, "");
                Until(() => session.VisionError != null, "the detection failure");
                Check(session.AnalysisError == "Selected model unavailable. Video continues. Review the model or press Detect to " +
                    "retry. " + old && !session.DetectionEnabled, "The newest error is not first: " + session.AnalysisError);
                session.TakeDepthSample();
                Until(() => session.TakeDepthSample() != null, "depth after a detection failure");
                MediaWorkerHost.CrashFixture();
                Until(() => session.TargetFault != null, "the end of the media worker");
                Check(session.AnalysisError.StartsWith("Media worker stopped (it exited with code 74)", StringComparison.Ordinal) &&
                    !session.AnalysisError.Contains(old) && session.TargetFault.Contains("it exited with code 74") &&
                    session.DepthStatus == "Depth off: the media worker stopped (it exited with code 74).",
                    "After the end of the media worker: " + session.AnalysisError + " / " + session.TargetFault + " / " +
                    session.DepthStatus);
                session.Stop(); Wait(session.Completion, "stop after the end of the media worker");
                Check(session.Start("fixture") && session.AnalysisError == null, "The next start shows: " + session.AnalysisError);
            }
            Check(Log.Flush(30000), "The log did not finish.");
            string text = File.ReadAllText(log);
            Check(text.Contains("Depth failed") && text.Contains("Detection failed") && text.Contains("Analysis cause") &&
                text.Contains("estimate-airframe failed: InvalidDataException 0x80131501" + Environment.NewLine),
                "The log does not have the causes, or it has the message of a model load: " + text);
        }
        finally
        {
            Log.Flush(5000); path.SetValue(null, previous);
            try { MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "analysis failure worker exit"); }
            finally { MediaWorkerHost.FixtureMode = false; MediaWorkerHost.FixtureDirectory = null; }
            MediaWorkerHost.RequestStart();
            DeleteFixtureDirectory(directory);
        }
    }

    // The real worker process dies while fly follow flies. Then the video recovers, and a new target clears the old text.
    private static void WorkerDeathDuringFlyFollow()
    {
        string directory = Path.Combine(Path.GetTempPath(), "NOMAD-media-death-" + Guid.NewGuid().ToString("N"));
        MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "worker exit before the worker death");
        try
        {
            Directory.CreateDirectory(directory);
            MediaWorkerHost.FixtureMode = true; MediaWorkerHost.FixtureDirectory = directory; MediaWorkerHost.RequestStart();
            var profile = new VideoInputProfile { Name = "Worker death", Url = OwnAddress(), TrackingCalibrated = true };
            int holds = 0, moves = 0;
            using (var peer = new TrackingPeer())
            using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
                Location = new Point(-2000, -2000), Size = new Size(800, 600) })
            using (var player = new EmbeddedVideoPlayer(profile, true, CancellationToken.None, MediaWorkerPipeline.Create, peer.Config))
            {
                foreach (var (name, value) in new[] { ("PRX1_TYPE", 2.0), ("AVOID_ENABLE", 2.0), ("GUID_TIMEOUT", .5) })
                { peer.Connection.MAV.param[name] = new MAVLink.MAVLinkParam(name, value, MAVLink.MAV_PARAM_TYPE.REAL32, null); }
                peer.Observer = (packet, ticks) =>
                {
                    if (packet.msgid != (uint)MAVLink.MAVLINK_MSG_ID.SET_POSITION_TARGET_LOCAL_NED) { return; }
                    var sent = packet.ToStructure<MAVLink.mavlink_set_position_target_local_ned_t>();
                    if (sent.vx == 0 && sent.vy == 0 && sent.vz == 0) { Interlocked.Increment(ref holds); }
                    else { Interlocked.Increment(ref moves); }
                };
                var session = GetField<VideoSession>(player, "_session");
                var follow = GetField<TargetFollowController>(player, "_flightFollow");
                void Select(string name)
                {
                    var clock = Stopwatch.StartNew();
                    while (!player.RegionReady)
                    {
                        Check(clock.ElapsedMilliseconds < 60000, "No target " + name + ": " + player.TrackingStatus + "; " +
                            session.State + "; " + session.AnalysisError);
                        if (!player.SelectedRegion.HasValue) { player.SelectRegion(new RectangleF(20, 8, 16, 16)); }
                        peer.Pump(5); Tick(player);
                    }
                }
                form.Controls.Add(WpfUi.Host(player)); form.Show(); player.StartStream();
                Select("before the worker death");
                peer.ReadyToFly();
                Check(follow.Start() == null, "Fly follow did not start: " + follow.Status);
                SetField(player, "_flyFollowRevision", GetField<long>(player, "_regionRevision"));
                MediaWorkerHost.CrashFixture();
                Tick(player);
                peer.Until(() => Volatile.Read(ref holds) > 0 && FlightCommand.ActiveName == null, "the hold: " + follow.Status);
                peer.Until(() => follow.Status == "Fly follow stopped: the media worker stopped (it exited with code 74)" +
                    FlightCommand.HoldWritten + ".", "the cause of the end: " + follow.Status);
                Check(!follow.Active && Volatile.Read(ref moves) == 0, "The aircraft got " + moves + " velocities");
                Check(session.AnalysisError?.StartsWith("Media worker stopped (it exited with code 74)") == true,
                    "The operator reads: " + session.AnalysisError);
                Select("after the recovery");
                Check(session.AnalysisError == null, "The new target kept the old error: " + session.AnalysisError);
                player.StopStream();
            }
        }
        finally
        {
            try { MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "worker death fixture exit"); }
            finally { MediaWorkerHost.FixtureMode = false; MediaWorkerHost.FixtureDirectory = null; }
            MediaWorkerHost.RequestStart();
            DeleteFixtureDirectory(directory);
        }
    }

    // A tracking call has 2 s. Windows reads code from the disk at its first use, so a disk that stops for 3.8 s
    // ends a worker in its first tracking calls. The load of the tracker has 120 s and must read that code. A new
    // folder makes the files of the worker new for Windows too. Without this load, Object waited for the disk 7570 times
    // and Area 260 times.
    private static void TrackerLoadsItsCode()
    {
        string directory = Path.Combine(Path.GetTempPath(), "NOMAD-media-code-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(directory);
        MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "worker exit before the new folder");
        MediaWorkerHost.FixtureDirectory = directory;
        try
        {
            MediaWorkerHost.RequestStart();
            var late = new List<string>();
            using (MediaWorkerHost.Open(CancellationToken.None)) { } // The load below is without the worker start.
            var load = Stopwatch.StartNew();
            using (new MediaWorkerTracker(CancellationToken.None, VisualTrackingMode.Object, false))
            { Console.WriteLine("  first load of a tracker: " + load.ElapsedMilliseconds + " ms"); }
            using (var texture = AreaSurfaceImage())
            using (var image = new Bitmap(1920, 1440))
            using (var blank = new Bitmap(1920, 1440))
            foreach (var mode in new[] { VisualTrackingMode.Object, VisualTrackingMode.Area })
            using (var tracker = new MediaWorkerTracker(CancellationToken.None, mode, false))
            {
                var target = new RectangleF(660, 510, 540, 420);
                using (var graphics = Graphics.FromImage(image))
                {
                    // An area needs texture in the complete picture. An object must be different from its ground.
                    graphics.DrawImage(texture, new Rectangle(Point.Empty, image.Size));
                    if (mode == VisualTrackingMode.Object)
                    {
                        graphics.Clear(Color.FromArgb(40, 40, 40));
                        graphics.DrawImage(texture, target, new RectangleF(0, 0, 180, 140), GraphicsUnit.Pixel);
                    }
                }
                int worker = CurrentMediaWorker().Id;
                long before = StallWitness.PageReads(worker);
                VisualTrackingResult seen = null;
                void Step(string name, Action call)
                {
                    var clock = Stopwatch.StartNew(); call();
                    long now = StallWitness.PageReads(worker);
                    string text = mode + " " + name + ": " + (now - before) + " page reads, " + clock.ElapsedMilliseconds + " ms";
                    Console.WriteLine("  " + text);
                    if (now - before > 50) { late.Add(text); }
                    before = now;
                }
                Step("selection", () => tracker.Initialize(image, target, CancellationToken.None));
                Step("first frames", () => { for (int frame = 0; frame < 4; frame++) { seen = tracker.Update(image, CancellationToken.None); } });
                Check(seen.Found, mode + " did not follow the image: " + seen.Status);
                Step("camera turn", () => tracker.Update(image, CancellationToken.None, new VisualFrameContext(new PointF(6, 0))));
                Step("lost target", () => seen = tracker.Update(blank, CancellationToken.None));
                Check(!seen.Found, mode + " found its target in an empty image");
                Step("search after a gap", () => tracker.Update(image, CancellationToken.None, new VisualFrameContext(null, true)));
            }
            Check(late.Count == 0, "Timed calls still load code from the disk: " + string.Join("; ", late));
        }
        finally
        {
            MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "worker exit from the new folder");
            MediaWorkerHost.FixtureDirectory = null; MediaWorkerHost.RequestStart();
            DeleteFixtureDirectory(directory);
        }
    }

    private static void MediaWorkerIsolation()
    {
        VideoTrackingSample lastTracking = null;
        ThreadPool.GetMinThreads(out int minimum, out int minimumIo);
        ThreadPool.GetMaxThreads(out int maximum, out int maximumIo);
        string directory = Path.Combine(Path.GetTempPath(), "NOMAD-media-fixture-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(directory);
        var modules = Process.GetCurrentProcess().Modules.Cast<ProcessModule>()
            .Select(module => module.ModuleName).ToArray();
        MediaWorkerHost.FixtureMode = true; MediaWorkerHost.FixtureDirectory = directory;
        try
        {
            Check(ThreadPool.SetMinThreads(2, minimumIo) && ThreadPool.SetMaxThreads(2, maximumIo),
                "Could not establish the two-worker native media fixture");
            MediaWorkerHost.RequestStart();
            // First: an equal cause that the log has already gets no second entry in 30 s.
            CheckWorkerFailures(directory);
            foreach (var prerequisite in new[]
            {
                ("fixture:no-nvidia", MediaWire.NvidiaUnavailable),
                ("fixture:vc-runtime", MediaWire.VisualCppRequired),
                ("fixture:private-error", MediaWire.OperationUnavailable),
            })
            {
                string diagnostic = null;
                try { using (var unavailable = new MediaWorkerDetector(prerequisite.Item1, CancellationToken.None)) { } }
                catch (InvalidOperationException error) { diagnostic = error.Message; }
                Check(diagnostic == prerequisite.Item2,
                    "Real media worker lost a safe prerequisite or exposed a private error: " + diagnostic);
            }
            bool rejected = false;
            try { MediaWire.PixelBytes(16385, 1); } catch (InvalidDataException) { rejected = true; }
            Check(rejected, "Transport accepted an oversized frame");
            using (var session = new VideoSession(MediaWorkerPipeline.Create,
                createTracker: (token, mode) => VisualTrackerFactory.Create(token, mode)))
            using (var second = new VideoSession(MediaWorkerPipeline.Create))
            {
                session.Start("fixture", "owned-media-fixture");
                second.Start("fixture", "owned-media-fixture");
                WaitMedia(() => session.TrackerReady && session.State == VideoState.Streaming &&
                    second.State == VideoState.Streaming, "shared worker startup", 120000);
                long original = MediaWorkerHost.WorkerEpoch;
                using (var frame = NextVideoFrame(session))
                { Check(session.RequestRegion(frame, new RectangleF(8, 8, 16, 16)) != 0, "Worker selection refused"); }
                WaitMedia(() =>
                {
                    var sample = session.TakeTrackingSample();
                    if (sample != null) { lastTracking = sample; }
                    // A Lost selection (for example "Selection expired") never becomes Found: report it at once.
                    Check(sample?.Region?.State != VisualTrackingState.Lost,
                        "The native tracking selection was lost: " + sample?.Region?.Status);
                    return sample?.Region?.Found == true;
                }, "independent native tracking sample");
                // Throughput and fault recovery retain their normal-pool budget after constrained startup is proven.
                ThreadPool.SetMaxThreads(maximum, maximumIo);
                ThreadPool.SetMinThreads(minimum, minimumIo);
                var stats = MediaWorkerHost.FixtureStats();
                Check(stats.Width == 1, "Shared viewers opened more than one child capture");
                session.ConfigureDetection(true, "fixture:hang");
                var elapsed = Stopwatch.StartNew();
                var gaps = new FrameGapMeter();
                int uiTicks = 0, trackingSamples = 0;
                using (var timer = new System.Windows.Forms.Timer { Interval = 15 })
                {
                    timer.Tick += (sender, args) => uiTicks++;
                    timer.Start();
                    while (elapsed.ElapsedMilliseconds < 1400)
                    {
                        Application.DoEvents();
                        if (session.TakeTrackingSample()?.Region?.Found == true) { trackingSamples++; }
                        using (var frame = session.TakeFrame()) { gaps.Poll(frame != null); }
                        Thread.Sleep(2);
                    }
                    timer.Stop();
                }
                int frames = gaps.Frames; long maximumGap = gaps.Maximum;
                Check(frames >= 20 && maximumGap <= 250 && uiTicks >= 20 && trackingSamples >= 10,
                    "Held inference blocked live video or UI: frames=" + frames + ", gap=" + maximumGap + ", ticks=" + uiTicks + ", tracking samples=" + trackingSamples);
                Console.WriteLine("  Held inference: frames=" + frames + ", maximum gap=" + maximumGap +
                    " ms, UI ticks=" + uiTicks + ", independent tracking samples=" + trackingSamples);
                WaitMedia(() => MediaWorkerHost.WorkerEpoch > original && session.State == VideoState.Streaming &&
                    second.State == VideoState.Streaming, "one plain-video recovery", 10000);
                Check(!session.DetectionEnabled && !session.HasRegion(2),
                    "Worker restart restored detection or selection authority");
                stats = MediaWorkerHost.FixtureStats();
                Check(stats.Width == 1 && stats.Height == 0 && stats.Mode == 0,
                    "Plain recovery reconstructed a detector/tracker or duplicate capture");
                long replacement = MediaWorkerHost.WorkerEpoch;
                MediaWorkerHost.CrashFixture();
                WaitMedia(() => session.State == VideoState.Stopped && second.State == VideoState.Stopped,
                    "second fault reaches stopped state");
                Check(MediaWorkerHost.LastFailure == "it exited with code 74",
                    "A worker exit did not record its exit code: " + MediaWorkerHost.LastFailure);
                Thread.Sleep(400);
                Check(MediaWorkerHost.WorkerEpoch == replacement && !MediaWorkerHost.CanRecover,
                    "Second fault restarted the worker without operator retry");
                var stop = Stopwatch.StartNew(); session.Stop(); second.Stop(); stop.Stop();
                Check(stop.ElapsedMilliseconds < 100, "Stop waited for a media process");
                Wait(session.Completion, "faulted session cleanup"); Wait(second.Completion, "faulted shared cleanup");
            }
            MediaWorkerHost.RequestStart();
            using (var detector = new MediaWorkerDetector("fixture:ok", CancellationToken.None))
            using (var image = new Bitmap(64, 48))
            {
                for (int index = 0; index < 150; index++) { detector.Detect(image, CancellationToken.None); }
                Check(MediaWorkerHost.FixtureStats().Ticks <= 128 * 1024,
                    "Native image transfers leaked an allocation on each inference");
            }
            MediaWorkerHost.Shutdown(); MediaWorkerHost.Shutdown(); MediaWorkerHost.RequestStart();
            using (var restarted = new VideoSession(MediaWorkerPipeline.Create))
            {
                restarted.Start("fixture");
                WaitMedia(() => restarted.State == VideoState.Streaming, "start fenced behind chained unload cleanup");
                using (var frame = NextVideoFrame(restarted)) { Check(frame.Fresh, "Reload produced stale pixels"); }
                Thread.Sleep(300);
                Check(restarted.State == VideoState.Streaming, "An old shutdown killed the replacement media worker");
                restarted.Stop(); Wait(restarted.Completion, "reloaded source cleanup");
            }
            using (var detector = new MediaWorkerDetector("", CancellationToken.None))
            using (var image = new Bitmap(Path.GetFullPath(Path.Combine(AppDomain.CurrentDomain.BaseDirectory,
                "..", "..", "vision", "vehicle.png"))))
            { Check(detector.Detect(image, CancellationToken.None).Count > 0,
                "Embedded worker CPU model/private dependencies did not detect the vehicle fixture"); }
            var workerAssembly = System.Reflection.Assembly.ReflectionOnlyLoadFrom(
                Path.GetFullPath(Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "..", "..", "..", "media_worker",
                    "bin", "Release", "NOMADMediaWorker.exe")));
            Check(workerAssembly.GetReferencedAssemblies().All(reference =>
                !reference.Name.StartsWith("MissionPlanner", StringComparison.OrdinalIgnoreCase) &&
                reference.Name != "MAVLink" && reference.Name != "NOMADPlugin"),
                "Media worker acquired a Mission Planner/aircraft dependency");
            Check(Process.GetCurrentProcess().Modules.Cast<ProcessModule>().All(module =>
                modules.Contains(module.ModuleName) || (!module.ModuleName.StartsWith("onnxruntime", StringComparison.OrdinalIgnoreCase) &&
                !module.ModuleName.StartsWith("OpenCvSharpExtern", StringComparison.OrdinalIgnoreCase) &&
                !module.ModuleName.StartsWith("libgstreamer", StringComparison.OrdinalIgnoreCase))),
                "NOMAD loaded native media libraries in the parent");
        }
        catch (Exception error)
        {
            Console.Error.WriteLine("Media fixture failure: " + error + "; last tracking=" +
                lastTracking?.Region?.Status + "; worker=" + MediaWorkerHost.DiagnosticStatus);
            throw;
        }
        finally
        {
            ThreadPool.SetMaxThreads(maximum, maximumIo);
            ThreadPool.SetMinThreads(minimum, minimumIo);
            MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "owned media process exit");
            MediaWorkerHost.FixtureMode = false; MediaWorkerHost.FixtureDirectory = null;
            MediaWorkerHost.RequestStart();
            DeleteFixtureDirectory(directory);
        }
    }


    // The first estimate with the airframe model loads this model, and all other work on the GPU waits for it. The
    // operator can stop each of these operations during the load. Then the worker must not stop, because it has all
    // video, and the other operations must complete.
    private static void CanceledWaitForTheGpu()
    {
        string directory = Path.Combine(Path.GetTempPath(), "NOMAD-media-gpu-" + Guid.NewGuid().ToString("N"));
        string load = "NOMAD-fixture-load-" + Guid.NewGuid().ToString("N");
        Directory.CreateDirectory(directory);
        MediaWorkerHost.FixtureMode = true; MediaWorkerHost.FixtureDirectory = directory;
        Environment.SetEnvironmentVariable("NOMAD_FIXTURE_DEPTH_LOAD", load);
        try
        {
            using (var loaded = new EventWaitHandle(false, EventResetMode.ManualReset, load))
            {
                foreach (string canceled in new[] { "track", "estimate", "load" }) { CancelOneOfThree(canceled, loaded); }
            }
            // A load can be long, but an estimate has 2 s. The worker reads its environment when it starts.
            MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "worker exit before the slow estimate");
            Environment.SetEnvironmentVariable("NOMAD_FIXTURE_DEPTH_LOAD", null);
            Environment.SetEnvironmentVariable("NOMAD_FIXTURE_DEPTH_MS", "10000");
            MediaWorkerHost.RequestStart();
            using (var image = new Bitmap(64, 48))
            using (var depth = new MediaWorkerDepth(image.Size, CancellationToken.None))
            {
                Exception failure = null;
                try { depth.Estimate(image, false, CancellationToken.None, out _); }
                catch (Exception error) { failure = error; }
                Check(failure is MediaWorkerException && MediaWorkerHost.LastFailure ==
                    "a video, depth, detection or tracking call took longer than its time budget",
                    "The worker did not stop a slow estimate: " + failure + "; " + MediaWorkerHost.LastFailure);
            }
        }
        finally
        {
            Environment.SetEnvironmentVariable("NOMAD_FIXTURE_DEPTH_LOAD", null);
            Environment.SetEnvironmentVariable("NOMAD_FIXTURE_DEPTH_MS", null);
            MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "GPU gate worker exit");
            MediaWorkerHost.FixtureMode = false; MediaWorkerHost.FixtureDirectory = null;
            MediaWorkerHost.RequestStart();
            DeleteFixtureDirectory(directory);
        }
    }

    // One estimate loads a model and holds the GPU. A tracker and a second estimate wait. One of the three is canceled.
    // The load of the fixture sees its cancel, so "load" checks only that the lock is free after it. The real load of a
    // model does not see a cancel while it builds its session.
    private static void CancelOneOfThree(string canceled, EventWaitHandle loaded)
    {
        loaded.Reset();
        using (Bitmap first = new Bitmap(64, 48), second = new Bitmap(64, 48), third = new Bitmap(64, 48))
        using (var loading = new MediaWorkerDepth(first.Size, CancellationToken.None))
        using (var tracker = new MediaWorkerTracker(CancellationToken.None, VisualTrackingMode.Area, true))
        using (var depth = new MediaWorkerDepth(third.Size, CancellationToken.None))
        using (var cancel = new CancellationTokenSource())
        {
            var worker = CurrentMediaWorker();
            CancellationToken Token(string operation) => operation == canceled ? cancel.Token : CancellationToken.None;
            var tasks = new Dictionary<string, Task<bool>>();
            tasks["load"] = Task.Factory.StartNew(() => loading.Estimate(first, false, Token("load"), out _).Length > 0,
                TaskCreationOptions.LongRunning);
            // "estimate" starts before it has the GPU. A tracker that gets the GPU first is done at once and never waits.
            WaitMedia(() => ActiveOperations("loading") == 1, "the load that holds the GPU");
            tasks["track"] = Task.Factory.StartNew(() => tracker.Update(second, Token("track")).Found,
                TaskCreationOptions.LongRunning);
            tasks["estimate"] = Task.Factory.StartNew(() =>
                depth.Estimate(third, false, Token("estimate"), out _).Length > 0, TaskCreationOptions.LongRunning);
            WaitMedia(() => ActiveOperations("track") == 1 && ActiveOperations("estimate") == 1,
                "two operations that wait for the GPU");
            // NOMAD writes this text to its log when the worker stops.
            WaitMedia(() => Regex.IsMatch(GetField<string>(worker, "_lastPing"), @"\btrack:[1-9]"),
                "the time of the waiting tracker in the last state");
            cancel.Cancel();
            // Waits until the worker closed the operation, or stops the worker.
            (canceled == "load" ? loading : canceled == "track" ? (IDisposable)tracker : depth).Dispose();
            Exception failure = null;
            try { tasks[canceled].Wait(); } catch (AggregateException error) { failure = error.GetBaseException(); }
            Check(!worker.IsFailed && failure is OperationCanceledException, "The cancel of " + canceled +
                " did not end it, or stopped the worker: " + failure + "; " + MediaWorkerHost.LastFailure);
            tasks.Remove(canceled);
            Check(canceled == "load" || tasks.Values.All(task => !task.IsCompleted),
                "Work on the GPU did not wait for the load after the cancel of " + canceled);
            loaded.Set();
            foreach (var task in tasks)
            {
                Check(task.Value.Wait(20000) && task.Value.Result,
                    task.Key + " gave no result after the cancel of " + canceled);
            }
            Check(CurrentMediaWorker() == worker && !worker.IsFailed, "The worker stopped after the cancel of " + canceled);
        }
    }

    private static int ActiveOperations(string name) =>
        (MediaWorkerHost.FixtureStats().Text ?? "").Split(',').Count(operation => operation == name);

    // One kept view per channel serves repeated frames, drops the old mapping on growth, reuses it on shrink,
    // rejects headers wider than the view, and releases mapping handles and pixel storage after channel close.
    private static void MediaSharedViewResizeAndClose()
    {
        string directory = Path.Combine(Path.GetTempPath(), "NOMAD-media-view-" + Guid.NewGuid().ToString("N"));
        MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "worker exit before shared view check");
        long allocatedBefore = MediaPixels.AllocatedBytes;
        Directory.CreateDirectory(directory);
        MediaWorkerHost.FixtureMode = true; MediaWorkerHost.FixtureDirectory = directory;
        try
        {
            MediaWorkerHost.RequestStart();
            string firstMapping, secondMapping, pipeMapping;
            using (var depth = new MediaWorkerDepth(new Size(64, 48), CancellationToken.None))
            {
                var channel = GetField<MediaChannel>(depth, "_channel");
                CheckQuadrants(depth, 64, 48, 30, 90, 150, 210);
                firstMapping = GetField<string>(channel, "_mapping");
                var firstView = GetField<MemoryMappedViewAccessor>(channel, "_view");
                Check(firstMapping != null && firstView != null, "Channel did not keep its mapping and view");

                CheckQuadrants(depth, 64, 48, 60, 120, 180, 240);
                Check(GetField<string>(channel, "_mapping") == firstMapping &&
                    ReferenceEquals(GetField<MemoryMappedViewAccessor>(channel, "_view"), firstView),
                    "Same-size frame replaced the kept mapping or view");

                CheckQuadrants(depth, 640, 480, 240, 180, 120, 60);
                secondMapping = GetField<string>(channel, "_mapping");
                var secondView = GetField<MemoryMappedViewAccessor>(channel, "_view");
                Check(secondMapping != null && secondMapping != firstMapping && secondView != null &&
                    !ReferenceEquals(secondView, firstView), "Larger frame did not replace the mapping and view");
                CheckMappingGone(firstMapping, "old mapping after frame growth");

                CheckQuadrants(depth, 128, 96, 51, 204, 102, 153);
                Check(GetField<string>(channel, "_mapping") == secondMapping &&
                    ReferenceEquals(GetField<MemoryMappedViewAccessor>(channel, "_view"), secondView),
                    "Smaller frame replaced the kept mapping or view");
            }
            CheckMappingGone(secondMapping, "mapping after depth channel close");

            using (var pipeline = MediaWorkerPipeline.Create())
            {
                pipeline.Start("fixture", CancellationToken.None);
                MediaPixels.Dispose(pipeline.ReadFrame(CancellationToken.None, out _, out _));
                var channel = GetField<MediaChannel>(pipeline, "_channel");
                pipeMapping = GetField<string>(channel, "_mapping");
                var pipeView = GetField<MemoryMappedViewAccessor>(channel, "_view");
                MediaPixels.Dispose(pipeline.ReadFrame(CancellationToken.None, out _, out _));
                Check(pipeMapping != null && GetField<string>(channel, "_mapping") == pipeMapping &&
                    ReferenceEquals(GetField<MemoryMappedViewAccessor>(channel, "_view"), pipeView),
                    "Pipeline did not keep its mapping and view across frames");
            }
            CheckMappingGone(pipeMapping, "mapping after pipeline channel close");

            string prefix = "Local\\NOMAD.Media.Test." + Guid.NewGuid().ToString("N") + ".";
            using (var map = MediaPixels.Create(prefix + "cap", 4096))
            using (var view = map.CreateViewAccessor(0, 4096, MemoryMappedFileAccess.ReadWrite))
            {
                bool rejected = false;
                try
                {
                    MediaPixels.Read(new MediaMessage
                    { Mapping = prefix + "cap", Width = 16, Height = 16, Capacity = 8192 }, prefix, view);
                }
                catch (InvalidDataException) { rejected = true; }
                Check(rejected, "Kept view accepted a header capacity larger than the view");
            }
        }
        finally
        {
            try { MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "shared view fixture worker exit"); }
            finally { MediaWorkerHost.FixtureMode = false; MediaWorkerHost.FixtureDirectory = null; }
            MediaWorkerHost.RequestStart();
            DeleteFixtureDirectory(directory);
        }
        Check(MediaPixels.AllocatedBytes == allocatedBefore,
            "MediaPixels.AllocatedBytes did not return after shutdown: " + MediaPixels.AllocatedBytes +
            " != " + allocatedBefore);
    }

    private static void CheckQuadrants(MediaWorkerDepth depth, int width, int height, int q0, int q1, int q2, int q3)
    {
        using (var image = new Bitmap(width, height, System.Drawing.Imaging.PixelFormat.Format32bppArgb))
        using (var graphics = Graphics.FromImage(image))
        {
            int halfW = width / 2, halfH = height / 2;
            using (var b0 = new SolidBrush(Color.FromArgb(255, q0, q0, q0)))
            using (var b1 = new SolidBrush(Color.FromArgb(255, q1, q1, q1)))
            using (var b2 = new SolidBrush(Color.FromArgb(255, q2, q2, q2)))
            using (var b3 = new SolidBrush(Color.FromArgb(255, q3, q3, q3)))
            {
                graphics.FillRectangle(b0, 0, 0, halfW, halfH);
                graphics.FillRectangle(b1, halfW, 0, width - halfW, halfH);
                graphics.FillRectangle(b2, 0, halfH, halfW, height - halfH);
                graphics.FillRectangle(b3, halfW, halfH, width - halfW, height - halfH);
            }
            float[] grid = depth.Estimate(image, false, CancellationToken.None, out _);
            for (int row = 0; row < MediaWorkerDepth.Rows; row++)
            {
                for (int col = 0; col < MediaWorkerDepth.Columns; col++)
                {
                    int grey = row < MediaWorkerDepth.Rows / 2 ? (col < MediaWorkerDepth.Columns / 2 ? q0 : q1)
                        : (col < MediaWorkerDepth.Columns / 2 ? q2 : q3);
                    float expected = grey / 255f;
                    float actual = grid[row * MediaWorkerDepth.Columns + col];
                    Check(Math.Abs(actual - expected) < 1e-4f, "Wrong pixels at " + width + "x" + height +
                        " cell (" + col + "," + row + "): got " + actual + ", expected " + expected);
                }
            }
        }
    }

    private static void CheckMappingGone(string name, string label)
    {
        // The worker closes its side a moment after the host.
        bool Gone()
        {
            try { using (MemoryMappedFile.OpenExisting(name, MemoryMappedFileRights.Read)) { return false; } }
            catch (FileNotFoundException) { return true; }
        }
        Check(SpinWait.SpinUntil(Gone, 5000), "Mapping handle remained open for " + label + ": " + name);
    }

    private static void MediaWorkerHeldOperations()
    {
        string directory = Path.Combine(Path.GetTempPath(), "NOMAD-media-held-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(directory);
        MediaWorkerHost.FixtureMode = true; MediaWorkerHost.FixtureDirectory = directory;
        try
        {
            foreach (string stage in new[] { "model load", "tracker load", "initialize", "track", "start", "read", "dispose" })
            {
                Func<CancellationToken, VisualTrackingMode, IVisualTracker> tracker = null;
                if (stage == "tracker load" || stage == "initialize" || stage == "track")
                { tracker = (token, mode) => VisualTrackerFactory.Create(token, mode, stage == "tracker load"); }
                using (var session = new VideoSession(MediaWorkerPipeline.Create, createTracker: tracker))
                {
                    if (stage == "model load") { session.ConfigureDetection(true, "fixture:hang-load"); }
                    string pipeline = stage == "start" ? "fixture:hang-start" :
                        stage == "read" ? "fixture:hang-read" : stage == "dispose" ? "fixture:hang-dispose" : "fixture";
                    long priorWorker = MediaWorkerHost.WorkerEpoch;
                    session.Start(pipeline);
                    WaitMedia(() => MediaWorkerHost.WorkerEpoch > priorWorker, "fresh held-operation worker for " + stage +
                        " after epoch " + priorWorker, 120000);
                    var heldWorker = CurrentMediaWorker();
                    if (stage == "initialize" || stage == "track")
                    {
                        WaitMedia(() => session.TrackerReady, "tracker before held " + stage);
                        using (var frame = NextVideoFrame(session))
                        { Check(session.RequestRegion(frame, new RectangleF(stage == "initialize" ? 13 : 14, 8, 16, 16)) > 0,
                            "Held tracking selection was refused"); }
                    }
                    string operation = stage == "model load" ? "detector" : stage == "tracker load" ? "tracker" : stage;
                    // Only reaching the held call matters here, not its speed: a fresh below-normal worker on a
                    // loaded host took over 7 s. The 30 s deadline still fails a call that never arrives.
                    if (stage != "dispose")
                    { WaitMedia(() => (MediaWorkerHost.FixtureStats().Text ?? "").Split(',').Contains("held " + operation),
                        "native entry for held " + stage, 30000); }
                    if (stage == "dispose") { WaitMedia(() => session.State == VideoState.Streaming, "capture before disposal"); }
                    var timer = Stopwatch.StartNew();
                    session.Stop();
                    Check(timer.ElapsedMilliseconds < 100, "Stop waited for held " + stage);
                    if (stage == "dispose")
                    { WaitMedia(() => (MediaWorkerHost.FixtureStats().Text ?? "").Split(',').Contains("held dispose"),
                        "held capture disposal"); }
                    Check(!session.Completion.IsCompleted, "Held " + stage + " falsely reported completed cleanup");
                    Wait(session.Completion, "held " + stage + " process cleanup");
                    Check(session.State == VideoState.Stopped, "Held " + stage + " did not finish retirement");
                    // The next stage waits for a fresh worker: a held worker must be retired here, not found later.
                    Check(heldWorker.IsFailed && heldWorker.WaitForExit(2000), "Held " + stage +
                        " finished cleanup but its worker epoch " + heldWorker.Epoch + " still runs");
                }
                Console.WriteLine("  PASS: held " + stage + " retired without a UI wait");
            }
            // The rectified cases send 1920x1080 frames through the Avatar V2 lens map in the worker.
            foreach (var (rate, rectified) in new[] { (30, false), (60, false), (120, false), (60, true), (120, true) })
            {
                using (var session = new VideoSession(MediaWorkerPipeline.Create))
                {
                    session.ConfigureDetection(true, "fixture:hang");
                    string pipeline = rate == 30 ? "fixture" : "fixture:" + rate;
                    session.Start(rectified ? FisheyeLens.Attach(pipeline, AvatarV2, 99) : pipeline);
                    WaitMedia(() => session.State == VideoState.Streaming, "alignment source at " + rate);
                    var clock = Stopwatch.StartNew();
                    var gaps = new FrameGapMeter();
                    long previous = 0;
                    while (clock.ElapsedMilliseconds < 650)
                    {
                        using (var frame = session.TakeFrame())
                        {
                            gaps.Poll(frame != null);
                            if (frame != null)
                            {
                                Check(frame.Sequence > previous && frame.Detections.Count == 0,
                                    "Late analysis rewound or annotated an already emitted frame");
                                Check(!rectified || (frame.Image.Width == 1920 && frame.Image.Height == 1080),
                                    "The rectified case did not deliver 1920x1080 frames");
                                previous = frame.Sequence;
                            }
                        }
                        Application.DoEvents(); Thread.Sleep(2);
                    }
                    int frames = gaps.Frames; long maximumGap = gaps.Maximum;
                    Check(frames >= 8 && maximumGap <= 250,
                        "Alignment window starved plain output at " + rate + ": frames=" + frames + ", gap=" + maximumGap);
                    session.Stop(); Wait(session.Completion, "alignment source cleanup");
                    Console.WriteLine("  PASS: " + rate + " FPS input" + (rectified ? ", 1920x1080 rectified" : "") +
                        ", frames=" + frames + ", maximum gap=" + maximumGap + " ms");
                }
            }
        }
        finally
        {
            MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "held fixture worker exit");
            MediaWorkerHost.FixtureMode = false; MediaWorkerHost.FixtureDirectory = null; MediaWorkerHost.RequestStart();
            DeleteFixtureDirectory(directory);
        }
    }


    // A live media worker started from the fixture directory is a product leak: it fails at once, with no retry.
    // Any other holder of a file (a virus scanner on a CI runner) gets up to 5 s, then the error names the files left.
    private static void DeleteFixtureDirectory(string directory)
    {
        var live = LiveWorkersUnder(directory);
        Check(live.Count == 0, "A media worker still runs from the fixture directory " + directory + ": process " +
            string.Join(", ", live));
        var clock = Stopwatch.StartNew();
        while (true)
        {
            try { Directory.Delete(directory, true); return; }
            catch (Exception error) when (error is IOException || error is UnauthorizedAccessException)
            {
                if (clock.ElapsedMilliseconds < 5000) { Thread.Sleep(100); continue; }
                var left = Directory.Exists(directory) ? Directory.GetFiles(directory, "*", SearchOption.AllDirectories)
                    .Select(file => file.Substring(directory.Length).TrimStart('\\')) : Enumerable.Empty<string>();
                throw new InvalidOperationException("The fixture directory stayed held for 5 s; files left: " +
                    string.Join(", ", left) + ". " + error.Message, error);
            }
        }
    }

    // Process ids of running NOMADMediaWorker processes whose executable lies under directory (long paths compared).
    private static List<int> LiveWorkersUnder(string directory)
    {
        string root = LongPath(directory).TrimEnd('\\') + "\\";
        var live = new List<int>();
        foreach (var process in Process.GetProcessesByName("NOMADMediaWorker"))
        {
            using (process)
            {
                IntPtr handle = OpenProcess(0x1000, false, process.Id); // PROCESS_QUERY_LIMITED_INFORMATION
                if (handle == IntPtr.Zero) { continue; }
                try
                {
                    var image = new StringBuilder(1024);
                    int size = image.Capacity;
                    if (GetExitCodeProcess(handle, out uint code) && code == 259 && // STILL_ACTIVE
                        QueryFullProcessImageName(handle, 0, image, ref size) &&
                        LongPath(image.ToString()).StartsWith(root, StringComparison.OrdinalIgnoreCase))
                    { live.Add(process.Id); }
                }
                finally { CloseHandle(handle); }
            }
        }
        return live;
    }

    // The temporary folder can be a short 8.3 path (RUNNER~1); the image path of a process may not be.
    private static string LongPath(string path)
    {
        var full = new StringBuilder(1024);
        return GetLongPathName(Path.GetFullPath(path), full, full.Capacity) > 0 ? full.ToString() : Path.GetFullPath(path);
    }

    [DllImport("kernel32.dll", SetLastError = true)]
    private static extern IntPtr OpenProcess(int access, bool inherit, int id);
    [DllImport("kernel32.dll", SetLastError = true)]
    private static extern bool GetExitCodeProcess(IntPtr process, out uint code);
    [DllImport("kernel32.dll", SetLastError = true, CharSet = CharSet.Unicode)]
    private static extern bool QueryFullProcessImageName(IntPtr process, int flags, StringBuilder name, ref int size);
    [DllImport("kernel32.dll", SetLastError = true, CharSet = CharSet.Unicode)]
    private static extern int GetLongPathName(string path, StringBuilder full, int size);
    [DllImport("kernel32.dll", SetLastError = true, CharSet = CharSet.Unicode)]
    private static extern int GetShortPathName(string path, StringBuilder name, int size);
    [DllImport("kernel32.dll")]
    private static extern bool CloseHandle(IntPtr handle);

    // The delete helper itself: it waits for a file that another program holds without delete sharing, and it
    // fails at once, without a retry, while a worker from the directory still runs.
    private static void FixtureDirectoryCleanup()
    {
        string held = Path.Combine(Path.GetTempPath(), "NOMAD-media-held-file-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(held);
        string file = Path.Combine(held, "NOMADMediaWorker.exe");
        File.WriteAllBytes(file, new byte[16]);
        var holder = new FileStream(file, FileMode.Open, FileAccess.Read, FileShare.Read);
        var release = Task.Delay(1000).ContinueWith(_ => holder.Dispose());
        var clock = Stopwatch.StartNew();
        try { DeleteFixtureDirectory(held); }
        finally { Wait(release, "held file release"); }
        Check(clock.ElapsedMilliseconds >= 900 && !Directory.Exists(held),
            "The delete did not wait for a held file: " + clock.ElapsedMilliseconds + " ms");

        string directory = Path.Combine(Path.GetTempPath(), "NOMAD-media-tripwire-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(directory);
        MediaWorkerHost.FixtureMode = true; MediaWorkerHost.FixtureDirectory = directory;
        try
        {
            MediaWorkerHost.RequestStart();
            using (var detector = new MediaWorkerDetector("fixture:ok", CancellationToken.None))
            {
                string message = null;
                clock.Restart();
                try { DeleteFixtureDirectory(directory); }
                catch (InvalidOperationException error) { message = error.Message; }
                Check(message != null && message.StartsWith("A media worker still runs") &&
                    message.Contains(CurrentMediaWorker().Id.ToString()) && clock.ElapsedMilliseconds < 1000 &&
                    Directory.Exists(directory), "A live worker did not fail the delete at once: " + message +
                    " after " + clock.ElapsedMilliseconds + " ms");
            }
        }
        finally
        {
            try { MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "tripwire fixture worker exit"); }
            finally { MediaWorkerHost.FixtureMode = false; MediaWorkerHost.FixtureDirectory = null; }
            MediaWorkerHost.RequestStart();
            DeleteFixtureDirectory(directory);
        }
    }

    // The longest time the test looked for a frame and found none since the previous frame. A product that
    // publishes nothing is seen by many empty polls; a test thread that the host did not schedule makes no poll,
    // so its own stall does not count as a product gap.
    private sealed class FrameGapMeter
    {
        private readonly Stopwatch _clock = Stopwatch.StartNew();
        private long _last;
        internal int Frames { get; private set; }
        internal long Maximum { get; private set; }
        internal void Poll(bool frame)
        {
            long now = _clock.ElapsedMilliseconds;
            if (frame) { Frames++; _last = now; }
            else { Maximum = Math.Max(Maximum, now - _last); }
        }
    }

    private static void WaitMedia(Func<bool> ready, string diagnostic, int milliseconds = 7000)
    {
        var deadline = Stopwatch.StartNew();
        while (deadline.ElapsedMilliseconds < milliseconds)
        {
            if (ready()) { return; }
            Application.DoEvents(); Thread.Sleep(5);
        }
        throw new InvalidOperationException("Timed out waiting for " + diagnostic);
    }
}
