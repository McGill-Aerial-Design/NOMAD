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
            var previous = NotificationService.Shared;
            using (var service = NotificationService.Shared = new NotificationService())
            {
                try { MediaWorkerHost.RequestStart(); test(); }
                catch (Exception error) { failures.Add(name + ": " + error.Message); }
                finally { NotificationService.Shared = previous; }
            }
        }
        MediaWorkerHost.FixtureMode = true; MediaWorkerHost.FixtureDirectory = directory;
        try
        {
            Case("worker log", () => WorkerLog(Path.Combine(directory, "plugins", "NOMAD", "media-worker.log")));
            Case("shared and full log", () => WorkerLogFile(Path.Combine(directory, "plugins", "NOMAD", "media-worker.log")));
            Case("slow log", () => SlowWorkerLog(Path.Combine(directory, "plugins", "NOMAD", "media-worker.log")));
            Case("first cause", FirstWorkerCause);
            Case("video recovery", VideoRecoveryAfterFailedCleanup);
            Case("failed video", FailedVideoAfterWorker);
            Case("late exit", LateWorkerExit);
            Check(failures.Count == 0, "Media worker errors:" + Environment.NewLine + string.Join(Environment.NewLine, failures));
        }
        finally
        {
            MediaWorkerHost.FixtureFailCleanup = MediaWorkerHost.FixtureStallExit = false;
            try { MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "error fixture worker exit"); }
            finally { MediaWorkerHost.FixtureMode = false; MediaWorkerHost.FixtureDirectory = null; }
            MediaWorkerHost.RequestStart();
            DeleteFixtureDirectory(directory);
        }
    }

    private static void WorkerLog(string path)
    {
        string Text() => File.Exists(path) ? ReadShared(path) : "";
        using (new MediaWorkerDetector("fixture:fail-dispose", CancellationToken.None)) { }
        WaitMedia(() => Text().Contains("Cleanup failed: System.InvalidOperationException"), "the failed cleanup in the worker log");
        using (var pipe = new NamedPipeClientStream(".", CurrentMediaWorker().Pipe, PipeDirection.InOut))
        {
            pipe.Connect(5000);
            var writer = new BinaryWriter(pipe); writer.Write(5); writer.Write(Encoding.UTF8.GetBytes("wrong")); writer.Flush();
            WaitMedia(() => Text().Contains("Connection failed: System.IO.InvalidDataException"), "the bad message in the worker log");
        }
        using (new MediaWorkerDetector("fixture:ok", CancellationToken.None)) { }
        Check(!Text().Contains("private path"), "The worker log has the message of an error");
        Check(Text().Split('\n').Count(line => line.Contains(" failed: ")) == 2, "The worker log has a normal end as a failure: " + Text());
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
        WaitMedia(() => File.Exists(path) && ReadShared(path).Contains("Cleanup failed: ") && new FileInfo(path).Length < 100000,
            "a new worker log after a full one");
        Check(File.Exists(path + ".old") && new FileInfo(path + ".old").Length == 1024 * 1024, "The full worker log is lost");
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
                WaitMedia(() => worker.IsFailed || File.Exists(path), "the slow line in the worker log", 15000);
                Check(!worker.IsFailed && !worker.WaitForExit(0), "A slow log ended the worker: " + MediaWorkerHost.LastFailure);
                Check(ReadShared(path).Contains("Cleanup failed: "), "The slow log has no error: " + ReadShared(path));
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
    private static void VideoRecoveryAfterFailedCleanup()
    {
        using (var session = new VideoSession(MediaWorkerPipeline.Create))
        {
            session.Start("fixture");
            WaitMedia(() => session.State == VideoState.Streaming, "the video before the worker stops", 30000);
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
        MediaWorkerHost.FixtureStallExit = true;
        MediaWorkerHost.Shutdown();
        var late = MediaWorkerHost.ShutdownCompletion;
        Check(SpinWait.SpinUntil(() => late.IsCompleted, 10000) && late.IsFaulted, "The late exit fixture did not fail: " + late.Status);
        MediaWorkerHost.FixtureStallExit = false;
        WaitMedia(() => ReadHostLog().Contains("Owned media worker did not exit."), "the cause of the failed cleanup in the log");
        MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "the second cleanup");
    }

    private static string ReadHostLog()
    {
        Check(Log.Flush(30000), "The log did not finish");
        return ReadShared(Path.Combine(NOMADStorage.PluginsDirectory, "NOMAD", "nomad.log"));
    }

    // The program that owns the log can write while this reads.
    private static string ReadShared(string path)
    {
        using (var file = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.ReadWrite | FileShare.Delete))
        using (var reader = new StreamReader(file)) { return reader.ReadToEnd(); }
    }
}
