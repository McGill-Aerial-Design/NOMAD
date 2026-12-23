// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Pipes;
using System.Linq;
using System.Text;
using System.Threading;
using NOMAD.MissionPlanner;

internal static partial class VideoLifetimeTests
{
    // A failure of the media worker must leave its cause in a log, and the operator must get the first cause.
    private static void MediaWorkerErrors()
    {
        CompileWorkerMessages();
        string directory = Path.Combine(Path.GetTempPath(), "NOMAD-media-errors-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(directory);
        var failures = new List<string>();
        void Case(string name, Action test)
        {
            var previous = NotificationService.Shared; var clock = System.Diagnostics.Stopwatch.StartNew();
            using (var service = NotificationService.Shared = new NotificationService())
            {
                try { MediaWorkerHost.RequestStart(); test(); }
                catch (Exception error) { failures.Add(name + ": " + error.Message); }
                finally { NotificationService.Shared = previous; Console.WriteLine("  " + name + ": " + clock.ElapsedMilliseconds + " ms"); }
            }
        }
        MediaWorkerHost.FixtureMode = true; MediaWorkerHost.FixtureDirectory = directory;
        try
        {
            string log = Path.Combine(directory, "plugins", "NOMAD", "media-worker.log");
            Case("worker log", () => WorkerLog(log));
            Case("shared and full log", () => WorkerLogFile(log));
            Case("read-only log", () => ReadOnlyWorkerLog(log));
            Case("slow log", () => SlowWorkerLog(log));
            Case("failed connection", FailedWorkerConnection);
            Case("first cause", FirstWorkerCause);
            Case("video recovery", () => VideoRecoveryAfterFailedCleanup(null));
            Case("video recovery with a tracker",
                () => VideoRecoveryAfterFailedCleanup((token, mode) => VisualTrackerFactory.Create(token, mode)));
            Case("worker that does not end", () => WorkerAfterKill(false));
            Case("worker that ends late", () => WorkerAfterKill(true));
            Case("frame during a failure", () => FrameDuringFailure(false));
            Case("frame during a crash", () => FrameDuringFailure(true));
            Case("second failure", SecondWorkerFailure);
            Case("failed video", FailedVideoAfterWorker);
            Case("late exit", LateWorkerExit);
            Case("suspended worker", () => WorkerStopNamesItsLimit(false));
            Case("stale control reply", () => WorkerStopNamesItsLimit(true));
            Case("closed job", ClosedJobGivesTheLimit);
            Case("canceled start that does not end", () => CanceledStartThatDoesNotEnd(directory));
            Case("shutdown during a start", () => ShutdownDuringStart(directory));
            Case("start that never answers", () => StartThatNeverAnswers(directory));
            Case("stopped video during a slow start", () => StoppedVideoDuringStart(directory));
            Check(failures.Count == 0, "Media worker errors:" + Environment.NewLine + string.Join(Environment.NewLine, failures));
        }
        finally
        {
            MediaWorkerHost.FixtureFailCleanup = MediaWorkerHost.FixtureStallExit = MediaWorkerHost.FixtureNoKill = false;
            try { MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "error fixture worker exit"); }
            finally { MediaWorkerHost.FixtureMode = false; MediaWorkerHost.FixtureDirectory = null; }
            MediaWorkerHost.RequestStart();
            DeleteFixtureDirectory(directory);
        }
    }

    private static void WorkerLog(string path)
    {
        string Text() => ReadShared(path);
        int Count(string text) => Text().Split('\n').Count(line => line.Contains(text));
        using (new MediaWorkerDetector("fixture:fail-dispose", CancellationToken.None)) { }
        WaitMedia(() => Text().Contains("Cleanup failed: System.InvalidOperationException"), "the failed cleanup in the worker log");
        using (var pipe = new NamedPipeClientStream(".", CurrentMediaWorker().Pipe, PipeDirection.InOut))
        {
            pipe.Connect(5000);
            var writer = new BinaryWriter(pipe); writer.Write(5); writer.Write(Encoding.UTF8.GetBytes("wrong")); writer.Flush();
            WaitMedia(() => Text().Contains("Connection failed: System.IO.InvalidDataException"), "the bad message in the worker log");
        }
        // Two times, but one line: a refused program can try again and again.
        for (int attempt = 0; attempt < 2; attempt++)
        {
            using (var pipe = new NamedPipeClientStream(".", CurrentMediaWorker().Pipe, PipeDirection.InOut))
            {
                pipe.Connect(5000);
                MediaWire.Write(pipe, new MediaMessage { Operation = "hello", Secret = "fixture-secret", Text = "resource" });
                Check(pipe.ReadByte() < 0, "The worker did not close a refused connection");
            }
        }
        WaitMedia(() => Text().Contains("Connection refused: a wrong first message, secret or epoch."), "the refused connection");
        // A program that is not the parent of the worker.
        var other = System.Diagnostics.Process.Start(new System.Diagnostics.ProcessStartInfo("powershell",
            "-NoProfile -Command \"(New-Object IO.Pipes.NamedPipeClientStream('.', '" + CurrentMediaWorker().Pipe +
            "', 'InOut')).Connect(10000)\"") { UseShellExecute = false, CreateNoWindow = true });
        using (other)
        {
            WaitMedia(() => Text().Contains("Connection refused: it is not from the Mission Planner of this worker."),
                "the refused program", 30000);
            Check(other.WaitForExit(30000), "The other program did not end");
        }
        // The normal end gives no line. The failed cleanup after it shows that a late line had its time.
        using (new MediaWorkerDetector("fixture:ok", CancellationToken.None)) { }
        using (new MediaWorkerDetector("fixture:fail-dispose", CancellationToken.None)) { }
        WaitMedia(() => Count("Cleanup failed: ") == 2, "the second failed cleanup in the worker log");
        Check(!Text().Contains("private path") && !Text().Contains("fixture-secret"),
            "The worker log has the message of an error or a secret");
        Check(Count("Connection ") == 3, "The worker log has a normal end as a failure or a refusal two times: " + Text());
    }

    // The worker of a second Mission Planner has the file open. Then the file is full, and one old file stays.
    private static void WorkerLogFile(string path)
    {
        File.Delete(path);
        using (new FileStream(path, FileMode.Create, FileAccess.Write, FileShare.ReadWrite | FileShare.Delete))
        {
            using (new MediaWorkerDetector("fixture:fail-dispose", CancellationToken.None)) { }
            WaitMedia(() => ReadShared(path).Contains("Cleanup failed: "), "the error in a log that a second worker has open");
        }
        File.WriteAllText(path, new string('x', 1024 * 1024));
        using (new MediaWorkerDetector("fixture:fail-dispose", CancellationToken.None)) { }
        WaitMedia(() => ReadShared(path).Contains("Cleanup failed: ") && ReadShared(path).Length < 100000,
            "a new worker log after a full one", 30000);
        Check(File.Exists(path + ".old") && new FileInfo(path + ".old").Length == 1024 * 1024, "The full worker log is lost");
    }

    // The worker cannot tell the operator itself, so nomad.log has the number of lost errors.
    private static void ReadOnlyWorkerLog(string path)
    {
        File.WriteAllText(path, "");
        File.SetAttributes(path, FileAttributes.ReadOnly);
        try
        {
            using (new MediaWorkerDetector("fixture:fail-dispose", CancellationToken.None)) { }
            WaitMedia(() => ReadHostLog().Contains("cannot write media-worker.log. Errors that are lost: 1."),
                "the lost error in nomad.log", 30000);
        }
        finally { File.SetAttributes(path, FileAttributes.Normal); }
        using (new MediaWorkerDetector("fixture:fail-dispose", CancellationToken.None)) { }
        WaitMedia(() => ReadShared(path).Contains("1 errors before this one were lost."), "the number in the worker log", 30000);
    }

    // The parent stops the worker 200 ms after the end of the pipe, so the pipe must stay open while the worker writes the
    // cause, at most 1 s. Here a write takes 4 s, so this does not depend on the disk: the parent sees the end after 1 s.
    private static void FailedWorkerConnection()
    {
        MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "worker exit before the failed connection");
        Environment.SetEnvironmentVariable("NOMAD_FIXTURE_LOG_MS", "4000");
        try { BreakWorkerConnection(); }
        finally { Environment.SetEnvironmentVariable("NOMAD_FIXTURE_LOG_MS", null); }
    }

    private static void BreakWorkerConnection()
    {
        MediaWorkerHost.RequestStart();
        int start = ReadHostLog().Length;
        using (var detector = new MediaWorkerDetector("fixture:slow-dispose", CancellationToken.None))
        {
            var worker = CurrentMediaWorker();
            var channel = GetField<MediaChannel>(detector, "_channel");
            var writer = new BinaryWriter(GetField<NamedPipeClientStream>(channel, "_pipe"));
            var clock = System.Diagnostics.Stopwatch.StartNew();
            writer.Write(5); writer.Write(Encoding.UTF8.GetBytes("wrong")); writer.Flush();
            bool failed = false; long open = 0;
            using (var image = new System.Drawing.Bitmap(64, 48))
            {
                try { detector.Detect(image, CancellationToken.None); }
                catch (IOException) { failed = true; open = clock.ElapsedMilliseconds; }
            }
            Check(open >= 900, "The worker closed the pipe after " + open + " ms, before the log had the cause");
            Check(failed && worker.WaitForExit(10000), "The parent did not stop a worker with a broken connection");
        }
        string host = ReadHostLog().Substring(start);
        Check(host.Contains("The connection to the media worker failed"),
            "nomad.log does not have the broken connection: " + host);
    }

    // A slow disk must not end the worker, because the worker has all videos.
    private static void SlowWorkerLog(string path)
    {
        MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "worker exit before the slow log");
        Environment.SetEnvironmentVariable("NOMAD_FIXTURE_LOG_MS", "4000");
        try
        {
            File.Delete(path);
            MediaWorkerHost.RequestStart();
            using (new MediaWorkerDetector("fixture:ok", CancellationToken.None))
            {
                var worker = CurrentMediaWorker();
                using (new MediaWorkerDetector("fixture:fail-dispose", CancellationToken.None)) { }
                WaitMedia(() => worker.IsFailed || ReadShared(path).Contains("Cleanup failed: "), "the slow line in the worker log", 30000);
                Check(!worker.IsFailed && !worker.WaitForExit(0), "A slow log ended the worker: " + MediaWorkerHost.LastFailure);
            }
        }
        finally
        {
            Environment.SetEnvironmentVariable("NOMAD_FIXTURE_LOG_MS", null);
            // The next case needs a worker with a fast log.
            MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "worker exit after the slow log");
            MediaWorkerHost.RequestStart();
        }
    }

    // The worker stops and its cleanup fails too. The session must still see a worker failure and start the video again.
    private static void VideoRecoveryAfterFailedCleanup(Func<CancellationToken, VisualTrackingMode, IVisualTracker> tracker)
    {
        using (var session = new VideoSession(MediaWorkerPipeline.Create, createTracker: tracker))
        {
            session.Start("fixture");
            WaitMedia(() => session.State == VideoState.Streaming && (tracker == null || session.TrackerReady),
                "the video before the worker stops", 30000);
            long first = MediaWorkerHost.WorkerEpoch;
            MediaWorkerHost.FixtureFailCleanup = true;
            try
            {
                MediaWorkerHost.CrashFixture();
                WaitMedia(() => session.State == VideoState.Stopped ||
                    (session.State == VideoState.Streaming && MediaWorkerHost.WorkerEpoch > first), "the end of the recovery", 30000);
                Check(session.State == VideoState.Streaming, "The video did not start again: " + session.Error);
                // A cleanup that fails after a normal Stop has no earlier error, so the operator must see it.
                session.Stop(); Wait(session.Completion, "the stop with a failed cleanup");
                Check(session.Error == "Media cleanup did not complete.", "A failed cleanup is hidden: " + session.Error);
            }
            finally { MediaWorkerHost.FixtureFailCleanup = false; }
        }
        MediaWorkerHost.RequestStart();
    }

    // A driver can hold the process after its kill. Here the process really stays, and all waits are the real ones. If it
    // ends late, the video must recover. If it does not end, the video must stop with a text, not connect without an end.
    private static void WorkerAfterKill(bool endsLate)
    {
        using (var session = new VideoSession(MediaWorkerPipeline.Create))
        {
            session.Start("fixture");
            WaitMedia(() => session.State == VideoState.Streaming, "the video before the failure", 30000);
            var worker = CurrentMediaWorker();
            MediaWorkerHost.FixtureNoKill = true;
            try
            {
                worker.Fail("a test limit");
                bool stopped = SpinWait.SpinUntil(() => session.State == VideoState.Stopped, endsLate ? 6000 : 30000);
                Check(!worker.WaitForExit(0), "The fixture worker ended, so this case shows nothing");
                Check(stopped != endsLate, "After the wait the video is " + session.State + " with: " + session.Error);
                Check(endsLate || session.Error == "The stopped media worker did not end. Start the video again. " +
                    "If this continues, restart Mission Planner after landing.", "The operator gets: " + session.Error);
            }
            finally { MediaWorkerHost.FixtureNoKill = false; worker.Stop(); }
            if (!endsLate)
            {
                Wait(session.Completion, "the end of the video work");
                Check(session.Start("fixture"), "The video did not accept a new start");
            }
            WaitMedia(() => session.State == VideoState.Streaming && MediaWorkerHost.WorkerEpoch != worker.Epoch,
                "the video after the worker ended", 30000);
        }
        MediaWorkerHost.RequestStart();
    }

    // The worker fails after its reply and before NOMAD reads the pixels: the video must start again on a new worker.
    private static void FrameDuringFailure(bool crash)
    {
        int failed = 0;
        using (var session = new VideoSession(MediaWorkerPipeline.Create))
        {
            session.Start("fixture");
            WaitMedia(() => session.State == VideoState.Streaming, "the video before the failure", 30000);
            var worker = CurrentMediaWorker();
            MediaWorkerHost.FixtureFrameReply = () =>
            {
                if (Interlocked.Exchange(ref failed, 1) != 0) { return; }
                if (crash) { MediaWorkerHost.CrashFixture(); }
                else { worker.Fail("a test limit"); }
                SpinWait.SpinUntil(() => worker.Channels.IsEmpty, 10000);
            };
            try
            {
                WaitMedia(() => session.State == VideoState.Stopped || (session.State == VideoState.Streaming &&
                    MediaWorkerHost.WorkerEpoch > worker.Epoch), "the end of the recovery", 30000);
                Check(session.State == VideoState.Streaming, "The video did not start again: " + session.Error);
                Check(worker.Channels.IsEmpty, "The failure did not close the video, so this case shows nothing");
            }
            finally { MediaWorkerHost.FixtureFrameReply = null; }
        }
        MediaWorkerHost.RequestStart();
    }

    // The second failure stops the video. The HUD shows only this text.
    private static void SecondWorkerFailure()
    {
        using (var session = new VideoSession(MediaWorkerPipeline.Create))
        {
            session.Start("fixture");
            WaitMedia(() => session.State == VideoState.Streaming, "the video before the first failure", 30000);
            long first = MediaWorkerHost.WorkerEpoch;
            MediaWorkerHost.CrashFixture();
            WaitMedia(() => session.State == VideoState.Streaming && MediaWorkerHost.WorkerEpoch > first, "the recovery", 30000);
            MediaWorkerHost.CrashFixture();
            WaitMedia(() => session.State == VideoState.Stopped, "the end after the second failure", 30000);
            Check(session.Error != null && session.Error.Contains("it exited with code 74"),
                "The video does not tell why the worker stopped: " + session.Error);
        }
    }

    // The cleanup fails too, and its error must not replace the reason that the operator needs.
    private static void FirstWorkerCause()
    {
        MediaWorkerHost.FixtureFailCleanup = true;
        string shown = null;
        try { using (new MediaWorkerDetector("fixture:vc-runtime", CancellationToken.None)) { } }
        catch (Exception error) { shown = error.Message; }
        finally { MediaWorkerHost.FixtureFailCleanup = false; }
        Check(shown == MediaWire.VisualCppRequired, "The operator gets a different reason: " + shown);
        Check(ReadHostLog().Contains("Media cleanup did not complete."), "The log does not have the failed cleanup");
    }

    private static void FailedVideoAfterWorker()
    {
        int others = 0;
        Action bad = () => throw new InvalidOperationException("Video fixture cause"), good = () => Interlocked.Increment(ref others);
        using (new MediaWorkerDetector("fixture:ok", CancellationToken.None)) { }
        MediaWorkerHost.Failed += bad; MediaWorkerHost.Failed += good;
        try
        {
            MediaWorkerHost.CrashFixture();
            WaitMedia(() => Volatile.Read(ref others) == 1, "the second video after the worker failure");
            WaitMedia(() => NotificationService.Shared.Notifications.Any(note => note.Message.Contains("Video fixture cause")),
                "a notification for the video that kept the failed worker");
        }
        finally { MediaWorkerHost.Failed -= bad; MediaWorkerHost.Failed -= good; }
    }

    private static void LateWorkerExit()
    {
        using (new MediaWorkerDetector("fixture:ok", CancellationToken.None)) { }
        int start = ReadHostLog().Length;
        MediaWorkerHost.FixtureStallExit = true;
        MediaWorkerHost.Shutdown();
        var late = MediaWorkerHost.ShutdownCompletion;
        Check(SpinWait.SpinUntil(() => late.IsCompleted, 10000) && late.IsFaulted, "The late exit fixture did not fail: " + late.Status);
        MediaWorkerHost.FixtureStallExit = false;
        WaitMedia(() => ReadHostLog().Substring(start).Contains("Owned media worker did not exit."),
            "the cause of the failed cleanup in the log");
        MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "the second cleanup");
    }

    // No video is open: a model alone gets only an exception, and only the log can tell why the worker stopped.
    private static void WorkerStopNamesItsLimit(bool stale)
    {
        MediaWorkerHost.LastFailure = null;
        using (new MediaWorkerDetector("fixture:ok", CancellationToken.None))
        {
            var worker = CurrentMediaWorker();
            WaitMedia(() => GetField<string>(worker, "_lastPing").Contains("detector:idle"), "a ping of the detector");
            // The answer to an open ping can be on its way. The next ping then has the changed epoch, and the worker ends the
            // connection. So the suspension starts without an open ping, and the next one waits for the worker.
            for (int attempt = 1; ; attempt++)
            {
                Check(NtSuspendProcess(worker.Process.Handle) == 0, "The worker was not suspended");
                if (!stale || Interlocked.Read(ref worker.ControlStarted) == 0) { break; }
                Check(NtResumeProcess(worker.Process.Handle) == 0 && attempt < 50, "Each suspension found an open ping");
                Thread.Sleep(20);
            }
            if (stale)
            {
                // A changed epoch makes the reply to this ping a stale one.
                WaitMedia(() => Interlocked.Read(ref worker.ControlStarted) != 0, "a ping that waits for the suspended worker");
                SetField(worker, "Epoch", worker.Epoch + 1000);
                Check(NtResumeProcess(worker.Process.Handle) == 0, "The worker was not resumed");
            }
            WaitMedia(() => worker.IsFailed, "the end of the worker", 10000);
            Check(worker.WaitForExit(2000), "NOMAD did not stop the worker");
            CheckWorkerStop(stale ? "its control channel failed" : "it did not answer a control request within 2 s", "detector:idle");
            Check(!stale || ReadHostLog().Contains("The connection to the media worker failed: " +
                "System.IO.InvalidDataException: Stale media reply."), "The log does not have the control error");
        }
    }

    // A stop can close the job while a failure still looks for its reason.
    private static void ClosedJobGivesTheLimit()
    {
        using (new MediaWorkerDetector("fixture:ok", CancellationToken.None)) { }
        var worker = CurrentMediaWorker(); worker.Stop();
        Check(worker.WaitForExit(5000), "The worker did not end");
        object reason = typeof(MediaWorkerHost.Worker).GetMethod("StopReason", Private).Invoke(worker, new object[] { "a test limit" });
        Check((string)reason == "a test limit, so NOMAD stopped it", "A worker that NOMAD stopped has the reason: " + reason);
    }

    // On a stopped disk or a full CPU, a new worker needs seconds before its first answer. Each start in the test takes
    // this long.
    private static void WithSlowStart(int milliseconds, Action test)
    {
        MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "worker exit before a slow start");
        Environment.SetEnvironmentVariable("NOMAD_FIXTURE_START_MS", milliseconds.ToString());
        MediaWorkerHost.RequestStart(); MediaWorkerHost.LastFailure = null;
        try { test(); }
        finally { Environment.SetEnvironmentVariable("NOMAD_FIXTURE_START_MS", null); }
    }

    // Returns when the process of the new worker runs. The task gives true when the start failed or was canceled.
    private static System.Threading.Tasks.Task<bool> StartingWorker(string directory, out int id, CancellationToken token = default)
    {
        var open = System.Threading.Tasks.Task.Run(() =>
        {
            try { using (MediaWorkerHost.Open(token)) { return false; } }
            catch (Exception error) when (error is IOException || error is OperationCanceledException) { return true; }
        });
        List<int> live = null;
        WaitMedia(() => (live = LiveWorkersUnder(directory)).Count == 1, "the process of a slow start");
        id = live[0];
        return open;
    }

    // A driver holds the process after its kill. NOMAD must keep this worker, so that no second one starts beside it.
    private static void CanceledStartThatDoesNotEnd(string directory) => WithSlowStart(60000, () =>
    {
        using (var stop = new CancellationTokenSource())
        {
            var open = StartingWorker(directory, out int id, stop.Token);
            MediaWorkerHost.FixtureNoKill = true;
            try
            {
                stop.Cancel();
                Check(open.Wait(5000) && open.Result, "A stop waited for a start");
                Check(CurrentMediaWorker()?.Id == id && CurrentMediaWorker().IsFailed, "NOMAD forgot a worker that did not end");
            }
            finally
            {
                MediaWorkerHost.FixtureNoKill = false; CurrentMediaWorker()?.Stop();
                foreach (int left in LiveWorkersUnder(directory))
                { using (var process = System.Diagnostics.Process.GetProcessById(left)) { process.Kill(); process.WaitForExit(5000); } }
            }
        }
    });

    private static void ShutdownDuringStart(string directory) => WithSlowStart(60000, () =>
    {
        var open = StartingWorker(directory, out _);
        MediaWorkerHost.Shutdown();
        bool ended = MediaWorkerHost.ShutdownCompletion.Wait(5000);
        open.Wait(20000);
        Check(ended, "A shutdown waited for a start for more than 5 s");
        Check(open.Result && LiveWorkersUnder(directory).Count == 0, "A shutdown did not end the start");
    });

    private static void StartThatNeverAnswers(string directory) => WithSlowStart(60000, () =>
    {
        int limit = MediaWorkerHost.StartSeconds;
        Check(limit == 10, "The limit of a start changed: " + limit);
        MediaWorkerHost.StartSeconds = 3; // This case does not need the full time.
        try
        {
            var open = StartingWorker(directory, out _);
            Check(open.Wait(20000) && open.Result && LiveWorkersUnder(directory).Count == 0, "A worker that never answers was not stopped");
            CheckWorkerStop("it did not start within 3 s", "no ping yet");
        }
        finally { MediaWorkerHost.StartSeconds = limit; }
    });

    // The operator stops one of two videos that wait for the same start. The other one needs a second start, and each start
    // takes longer than the 2 s of a request.
    private static void StoppedVideoDuringStart(string directory) => WithSlowStart(2500, () =>
    {
        using (var stopped = new VideoSession(MediaWorkerPipeline.Create))
        using (var other = new VideoSession(MediaWorkerPipeline.Create))
        {
            stopped.Start("fixture");
            List<int> live = null;
            WaitMedia(() => (live = LiveWorkersUnder(directory)).Count == 1, "the start of the first video");
            // A child gets the priority of its parent only below the normal one.
            var own = Priority(System.Diagnostics.Process.GetCurrentProcess().Id);
            var expected = own == System.Diagnostics.ProcessPriorityClass.Idle ||
                own == System.Diagnostics.ProcessPriorityClass.BelowNormal ? own : System.Diagnostics.ProcessPriorityClass.Normal;
            var starting = Priority(live[0]);
            Check(starting == expected, "The worker starts at priority " + starting + ", and this program has " + own);
            other.Start("fixture"); stopped.Stop();
            WaitMedia(() => other.State == VideoState.Streaming || other.State == VideoState.Stopped, "the second video", 30000);
            Check(other.State == VideoState.Streaming && other.Error == null && other.AnalysisError == null &&
                MediaWorkerHost.LastFailure == null && LiveWorkersUnder(directory).Count == 1,
                "After the stop of the first video, the second one shows: " + other.State + "; " + other.Error + "; " + other.AnalysisError);
            var running = Priority(CurrentMediaWorker().Id);
            Check(running == System.Diagnostics.ProcessPriorityClass.BelowNormal, "The worker runs at priority " + running);
        }
    });

    // From Windows: the Process of the worker keeps the value that NOMAD set.
    private static System.Diagnostics.ProcessPriorityClass Priority(int id)
    { using (var process = System.Diagnostics.Process.GetProcessById(id)) { return process.PriorityClass; } }

    private static void CheckWorkerStop(string limit, string state)
    {
        string reason = limit + ", so NOMAD stopped it";
        string last = ReadHostLog().Split('\n').LastOrDefault(line => line.Contains("Media worker stopped: "));
        Check(MediaWorkerHost.LastFailure == reason && last?.Contains(reason + ". Last state: ") == true && last.Contains(state),
            "The stop has no true reason: " + MediaWorkerHost.LastFailure + "; log: " + last);
    }

    [System.Runtime.InteropServices.DllImport("ntdll.dll")]
    private static extern int NtSuspendProcess(IntPtr process);
    [System.Runtime.InteropServices.DllImport("ntdll.dll")]
    private static extern int NtResumeProcess(IntPtr process);

    private static string ReadHostLog()
    {
        Check(Log.Flush(30000), "The log did not finish");
        return ReadShared(Path.Combine(NOMADStorage.PluginsDirectory, "NOMAD", "nomad.log"));
    }

    // The program that owns the log can write or move it while this reads. No file is no text.
    private static string ReadShared(string path)
    {
        try
        {
            using (var file = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.ReadWrite | FileShare.Delete))
            using (var reader = new StreamReader(file)) { return reader.ReadToEnd(); }
        }
        catch (Exception error) when (error is FileNotFoundException || error is DirectoryNotFoundException) { return ""; }
    }
}
