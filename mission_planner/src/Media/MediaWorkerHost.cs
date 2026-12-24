// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.IO.MemoryMappedFiles;
using System.IO.Pipes;
using System.Linq;
using System.Reflection;
using System.Runtime.InteropServices;
using System.Security.Cryptography;
using System.Threading;
using System.Threading.Tasks;
using Newtonsoft.Json;

namespace NOMAD.MissionPlanner
{
    internal sealed class MediaWorkerException : IOException
    { internal MediaWorkerException() : base("NOMAD media worker stopped; tracking was retired.") { } }

    // Only background media owners call Open. UI retirement never waits for a channel or native call.
    internal static class MediaWorkerHost
    {
        // A camera or GPU driver can hold a process after its kill.
        private const int EndSeconds = 12;
        // A new worker loads its code from the disk before it can answer. No video runs in this time, so this wait keeps
        // no old picture or target. The 2 s limits below are for a worker that has answered and then hangs.
        internal static int StartSeconds = 10; // Only a test changes it.
        private static readonly SemaphoreSlim Launch = new SemaphoreSlim(1, 1);
        private static readonly object Lifecycle = new object();
        private static bool _startRequested;
        private static Task _shutdownCompletion = Task.CompletedTask;
        private static volatile Worker _current;
        private static FileStream _folderHold;
        private static int _failures, _shutdown;
        private static long _nextEpoch;
        internal static bool FixtureMode;
        internal static bool FixtureHoldResourceHello, FixtureFailAttach, FixtureStallExit;
        internal static bool FixtureFailCleanup, FixtureNoKill;
        internal static string FixtureDirectory;
        internal static Action FixtureFrameReply; // Runs between the reply with a frame and the read of its pixels.
        internal static long WorkerEpoch => _current?.Epoch ?? 0;
        internal static Task ShutdownCompletion => Volatile.Read(ref _shutdownCompletion);
        internal static string DiagnosticStatus
        {
            get
            {
                var current = _current;
                if (current == null || current.IsFailed || current.Control == null) { return "Starting worker"; }
                try { return current.Control.Call(new MediaMessage { Operation = "ping" }, CancellationToken.None).Text; }
                catch (IOException) { return "Worker restarting"; }
            }
        }
        internal static MediaMessage FixtureStats()
        {
            if (!FixtureMode || _current == null) { throw new InvalidOperationException(); }
            return _current.Control.Call(new MediaMessage { Operation = "stats" }, CancellationToken.None);
        }
        internal static event Action Failed;
        // Why the last worker stopped, for the operator status and the log.
        internal static volatile string LastFailure;
        internal static bool CanRecover => Volatile.Read(ref _failures) == 1 && Volatile.Read(ref _shutdown) == 0;
        internal static void RequestStart()
        {
            lock (Lifecycle)
            {
                _startRequested = true; Interlocked.Exchange(ref _failures, 0);
                if (ShutdownCompletion.IsCompleted) { Volatile.Write(ref _shutdown, 0); }
            }
        }

        internal static MediaChannel Open(CancellationToken token)
        {
            while (true)
            {
                token.ThrowIfCancellationRequested();
                var shutdown = ShutdownCompletion;
                Task.WaitAny(new[] { shutdown }, token);
                Launch.Wait(token);
                try
                {
                    lock (Lifecycle)
                    {
                        if (!ReferenceEquals(shutdown, ShutdownCompletion)) { continue; }
                        if (Volatile.Read(ref _shutdown) != 0 && _startRequested) { Volatile.Write(ref _shutdown, 0); }
                        if (Volatile.Read(ref _shutdown) != 0 || Volatile.Read(ref _failures) > 1)
                        { throw new MediaWorkerException(); }
                    }
                    var current = _current;
                    if (current == null || current.IsFailed)
                    {
                        if (current != null)
                        {
                            var ending = Stopwatch.StartNew();
                            while (!current.WaitForExit(250))
                            {
                                token.ThrowIfCancellationRequested();
                                // Not a MediaWorkerException: the video would try again without an end and without a text.
                                if (ending.Elapsed.TotalSeconds > EndSeconds)
                                { throw new IOException(MediaWire.WorkerDidNotEnd); }
                            }
                            current.Dispose();
                        }
                        _current = current = StartWorker(token);
                    }
                    MediaPixels.EnablePooling();
                    var channel = new MediaChannel(current, false, token);
                    lock (Lifecycle)
                    {
                        if (ReferenceEquals(shutdown, ShutdownCompletion) && Volatile.Read(ref _shutdown) == 0)
                        { return channel; }
                    }
                    channel.Dispose();
                }
                finally { Launch.Release(); }
            }
        }

        private static Worker StartWorker(CancellationToken token)
        {
            string bundle;
            try { bundle = ExtractBundle(); }
            catch (Exception error) when (MediaWorkerFolders.IsFileError(error))
            {
                // Another Mission Planner can remove this folder just before the hold. Then extract the files again.
                Log.Warn("Media worker files are not ready, NOMAD tries again: " + error.Message);
                Thread.Sleep(200);
                bundle = ExtractBundle();
            }
            string secret;
            using (var random = RandomNumberGenerator.Create())
            { var bytes = new byte[24]; random.GetBytes(bytes); secret = BitConverter.ToString(bytes).Replace("-", ""); }
            string pipe = "NOMAD.Media." + secret;
            string data = FixtureDirectory ?? Path.GetDirectoryName(NOMADStorage.PluginsDirectory);
            string gst = FixtureMode ? "" : global::MissionPlanner.Utilities.Settings.Instance["gstlaunchexe"] ?? "";
            var start = new ProcessStartInfo(Path.Combine(bundle, "NOMADMediaWorker.exe"))
            {
                UseShellExecute = false, CreateNoWindow = true, WorkingDirectory = bundle,
                WindowStyle = ProcessWindowStyle.Hidden
            };
            long epoch = Interlocked.Increment(ref _nextEpoch);
            start.Arguments = string.Join(" ", new[] { pipe, secret, Process.GetCurrentProcess().Id.ToString(),
                epoch.ToString(), data, gst, FixtureMode ? "fixture" : "production" }.Select(Quote));
            var job = new NOMAD.Simulation.OwnedProcessJob();
            Process process = null;
            Worker worker = null;
            try
            {
                process = Process.Start(start);
                // Fixture: a closed job makes the real attach fail after the child has started.
                if (FixtureMode && FixtureFailAttach) { job.Dispose(); }
                job.Attach(process);
                // The start has the priority of Mission Planner. Below it, other programs that fill the CPU leave the worker no time:
                // it did not open its pipe in 20 s.
                worker = new Worker(process, job, pipe, secret, epoch);
                worker.Control = new MediaChannel(worker, true, token);
                // Then the aircraft link, the setpoints and the UI go before the video work.
                Guard.Try("Priority of the media worker",
                    () => process.PriorityClass = ProcessPriorityClass.BelowNormal, Guard.LogOnly);
                // Native calls must not occupy the pool needed to keep their worker alive.
                Task.Factory.StartNew(worker.Supervise, CancellationToken.None,
                    TaskCreationOptions.LongRunning, TaskScheduler.Default);
                Task.Factory.StartNew(() => RemoveOldFolders(worker, bundle, data), CancellationToken.None,
                    TaskCreationOptions.LongRunning, TaskScheduler.Default);
                return worker;
            }
            catch (Exception error)
            {
                if (worker == null)
                {
                    // A child outside the job waits for a connection until Mission Planner exits: stop it here.
                    try { if (process != null && !process.HasExited) { process.Kill(); } }
                    catch (InvalidOperationException) { }
                    catch (System.ComponentModel.Win32Exception) { }
                    job.Dispose(); process?.Dispose();
                }
                else
                {
                    worker.Stop();
                    bool exited = worker.WaitForExit(2000);
                    worker.Dispose();
                    // Open waits for this worker, so that no second one runs beside it.
                    if (!exited)
                    { _current = worker; throw new IOException("Media worker startup cleanup did not complete.", error); }
                }
                throw;
            }
        }

        // The worker owns the names of the vision folders that this version uses.
        private static void RemoveOldFolders(Worker worker, string bundle, string data)
        {
            MediaWorkerFolders.RemoveOldVersions(bundle);
            MediaMessage reply;
            try { reply = worker.Control.Call(new MediaMessage { Operation = "vision-folders" }, CancellationToken.None); }
            catch (IOException error) { Log.Warn("Old vision folders were not checked: " + error.Message); return; }
            MediaWorkerFolders.RemoveOldVision(Path.Combine(data, "vision"), reply.Text.Split('|'));
        }

        private static string Quote(string value)
        {
            if (value.IndexOf('"') >= 0 || value.IndexOf('\0') >= 0) { throw new InvalidDataException("Invalid media path."); }
            return "\"" + value.TrimEnd('\\') + "\"";
        }

        internal static void Shutdown()
        {
            lock (Lifecycle)
            {
                _startRequested = false; Volatile.Write(ref _shutdown, 1);
                var prior = ShutdownCompletion;
                _shutdownCompletion = Task.Run(() =>
                {
                    Task.WaitAny(prior);
                    Launch.Wait();
                    try
                    {
                        var current = _current;
                        if (current == null) { return; }
                        current.Stop();
                        bool exited = !(FixtureMode && FixtureStallExit) && current.WaitForExit(2000);
                        // Dispose does not wait: it closes the process handle when the child exits, also after a
                        // timeout. Until then _current keeps Open from starting a second worker beside this one.
                        current.Dispose();
                        if (!exited) { throw new InvalidOperationException("Owned media worker did not exit."); }
                        _current = null;
                    }
                    finally { MediaPixels.ReleasePool(); _folderHold?.Dispose(); Launch.Release(); }
                });
                // Only the log: the next video waits again for this worker, and it shows an error if the worker does not end.
                _shutdownCompletion.ContinueWith(failed => Log.Error("The media cleanup failed", failed.Exception),
                    CancellationToken.None, TaskContinuationOptions.OnlyOnFaulted, TaskScheduler.Default);
            }
        }

        internal static void CrashFixture()
        {
            if (!FixtureMode || _current == null) { throw new InvalidOperationException(); }
            // This worker always exits, but a loaded PC can need more than 200 ms for it.
            _current.ExitWaitMs = 5000;
            try { _current.Control.Call(new MediaMessage { Operation = "crash" }, CancellationToken.None); }
            catch (IOException error) { Log.Info("The fixture worker ended: " + error.Message); }
        }

        internal sealed class Worker : IDisposable
        {
            internal readonly Process Process;
            internal readonly int Id;
            private readonly Task _exited;
            private readonly TaskCompletionSource<bool> _retired =
                new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            internal readonly string Pipe, Secret, Prefix;
            internal readonly long Epoch;
            internal readonly ConcurrentDictionary<long, MediaChannel> Channels = new ConcurrentDictionary<long, MediaChannel>();
            internal readonly ConcurrentDictionary<MediaChannel, long> Handshakes =
                new ConcurrentDictionary<MediaChannel, long>();
            internal readonly ConcurrentQueue<long> Cancellations = new ConcurrentQueue<long>();
            // Null until the first answer of the worker: the end of its start.
            internal MediaChannel Control;
            internal long ControlStarted;
            private readonly long _created = Stopwatch.GetTimestamp();
            // Each resource's last operation and how long it has run, from the last ping (250 ms).
            private volatile string _lastPing = "no ping yet";
            private readonly NOMAD.Simulation.OwnedProcessJob _job;
            private int _failed, _disposed, _jobClosed;
            internal bool IsFailed => Volatile.Read(ref _failed) == 2;
            internal Worker(Process process, NOMAD.Simulation.OwnedProcessJob job, string pipe, string secret, long epoch)
            {
                Process = process; Id = process.Id; _job = job; Pipe = pipe; Secret = secret; Epoch = epoch;
                Prefix = "Local\\NOMAD.Media." + secret + ".";
                _exited = Task.Factory.StartNew(MonitorExit, CancellationToken.None,
                    TaskCreationOptions.LongRunning, TaskScheduler.Default);
            }
            internal bool WaitForExit(int milliseconds) => _exited.Wait(milliseconds);

            internal int ExitWaitMs = 200;

            // The worker's own watchdog exit codes (media_worker Program.Watch), or the limit that NOMAD saw.
            private string StopReason(string limit)
            {
                try
                {
                    // A broken pipe can arrive just before the exit: give the process a moment to report its code.
                    // A process that ends with its job has the exit code 0.
                    if (!Process.WaitForExit(ExitWaitMs) || Volatile.Read(ref _jobClosed) != 0)
                    { return limit + ", so NOMAD stopped it"; }
                    switch (Process.ExitCode)
                    {
                        case 71: return "it lost its Mission Planner process";
                        case 72: return "a cancel took longer than 2 s";
                        case 73: return "a video, depth, detection or tracking call took longer than its time budget";
                        default: return "it exited with code " + Process.ExitCode;
                    }
                }
                catch (InvalidOperationException) { return "its process is gone"; }
            }
            private void CloseJob()
            {
                // Fixture: the process stays, as with a driver that holds it. A later Stop ends it.
                if (FixtureMode && FixtureNoKill) { return; }
                if (Interlocked.Exchange(ref _jobClosed, 1) == 0) { _job.Dispose(); }
            }

            private void MonitorExit()
            {
                while (!Process.WaitForExit(50))
                {
                    long started = Interlocked.Read(ref ControlStarted);
                    long now = Stopwatch.GetTimestamp();
                    if (Control == null)
                    {
                        // Shutdown waits for the end of this start, so the start must end at once.
                        if (Volatile.Read(ref _shutdown) != 0) { Stop(); }
                        else if ((now - _created) / (double)Stopwatch.Frequency > StartSeconds)
                        { Fail("it did not start within " + StartSeconds + " s"); }
                        continue;
                    }
                    if (started != 0 && (now - started) / (double)Stopwatch.Frequency > 2 &&
                        Interlocked.Read(ref ControlStarted) == started)
                    { Fail("it did not answer a control request within 2 s"); }
                    foreach (var hello in Handshakes)
                    {
                        if ((now - hello.Value) / (double)Stopwatch.Frequency > 2 && Handshakes.TryRemove(hello.Key, out _))
                        { Fail("it did not answer a new connection within 2 s"); hello.Key.CloseTransport(); }
                    }
                }
            }

            internal void Supervise()
            {
                string warning = null;
                try
                {
                    while (!IsFailed && Volatile.Read(ref _shutdown) == 0)
                    {
                        while (Cancellations.TryDequeue(out long resource))
                        { Control.Call(new MediaMessage { Operation = "cancel", Ticks = resource }, CancellationToken.None); }
                        var reply = Control.Call(new MediaMessage { Operation = "ping" }, CancellationToken.None);
                        _lastPing = reply.Text;
                        // The log of the worker is only for its own errors, and the operator can do something about this.
                        if (reply.Warning != null && reply.Warning != warning) { Log.Warn(reply.Warning); }
                        warning = reply.Warning;
                        Thread.Sleep(250);
                    }
                }
                catch (Exception error) { if (Volatile.Read(ref _shutdown) == 0) { Fail("its control channel failed", error); } }
            }

            // The limit and the error are what the caller saw. Only the first caller gives a cause, and a worker that ended
            // by itself gives its exit code in place of the limit.
            internal void Fail(string limit, Exception error = null)
            {
                if (Interlocked.CompareExchange(ref _failed, 1, 0) != 0)
                {
                    if (Volatile.Read(ref _failed) == 1) { _retired.Task.Wait(2000); }
                    return;
                }
                Action handlers = null;
                bool unexpected = false;
                lock (Lifecycle)
                {
                    if (Volatile.Read(ref _shutdown) == 0 && Volatile.Read(ref _failed) == 1)
                    { unexpected = true; Interlocked.Increment(ref _failures); handlers = Failed; }
                }
                // Also without a video: a model can use the worker alone.
                if (unexpected)
                {
                    if (error != null) { Log.Error("The connection to the media worker failed", error); }
                    LastFailure = StopReason(limit);
                    Log.Error("Media worker stopped: " + LastFailure + ". Last state: " + _lastPing);
                }
                if (handlers != null)
                {
                    // Each video must leave the failed worker, also when one of them cannot.
                    foreach (Action handler in handlers.GetInvocationList())
                    { Guard.Try("Video after a media worker failure", handler, Guard.Notify); }
                }
                Volatile.Write(ref _failed, 2); _retired.TrySetResult(true);
                CloseJob();
                foreach (var channel in Channels.Values) { channel.CloseTransport(); }
                foreach (var channel in Handshakes.Keys) { channel.CloseTransport(); }
                Control?.CloseTransport();
            }

            internal void Stop() { Interlocked.Exchange(ref _failed, 2); _retired.TrySetResult(true); CloseJob();
                foreach (var channel in Channels.Values) { channel.CloseTransport(); }
                foreach (var channel in Handshakes.Keys) { channel.CloseTransport(); }
                Control?.CloseTransport(); }
            public void Dispose()
            {
                if (Interlocked.Exchange(ref _disposed, 1) != 0) { return; }
                Stop();
                _exited.ContinueWith(_ => Process.Dispose(), CancellationToken.None,
                    TaskContinuationOptions.ExecuteSynchronously, TaskScheduler.Default);
            }
        }

        private static string ExtractBundle()
        {
            var assembly = typeof(MediaWorkerHost).Assembly;
            string text;
            using (var stream = assembly.GetManifestResourceStream("NOMAD.Media.bundle.json"))
            {
                if (stream == null || stream.Length > 65536) { throw new IOException("Media bundle is missing."); }
                using (var reader = new StreamReader(stream)) { text = reader.ReadToEnd(); }
            }
            var files = JsonConvert.DeserializeObject<Dictionary<string, string>>(text);
            if (files == null || files.Count != 7 || !files.ContainsKey("NOMADMediaWorker.exe"))
            { throw new IOException("Media bundle is invalid."); }
            if (files.Keys.Any(name => !MediaWorkerFolders.BundleFiles.Contains(name)) || files.Values.Any(hash =>
                hash == null || hash.Length != 64 || hash.Any(c => !Uri.IsHexDigit(c))))
            { throw new IOException("Media bundle is invalid."); }
            string root = FixtureDirectory ?? Path.GetDirectoryName(NOMADStorage.PluginsDirectory);
            string identity;
            using (var sha = SHA256.Create())
            { identity = BitConverter.ToString(sha.ComputeHash(System.Text.Encoding.UTF8.GetBytes(text))).Replace("-", ""); }
            string directory = Path.Combine(root, "media", identity);
            GuardPath(directory); Directory.CreateDirectory(directory); GuardPath(directory);
            _folderHold?.Dispose(); _folderHold = MediaWorkerFolders.Hold(directory, out var failure);
            if (failure != null) { Log.Warn("Media worker folder is not held: " + failure.Message); }
            foreach (var entry in files)
            {
                if (Path.GetFileName(entry.Key) != entry.Key || entry.Value.Length != 64 ||
                    entry.Value.Any(c => !Uri.IsHexDigit(c))) { throw new IOException("Media bundle is invalid."); }
                string path = Path.Combine(directory, entry.Key); GuardPath(path);
                if (File.Exists(path) && SameHash(path, entry.Value)) { continue; }
                string temporary = Path.Combine(directory, Guid.NewGuid().ToString("N") + ".tmp");
                try
                {
                    using (var resource = assembly.GetManifestResourceStream("NOMAD.Media." + entry.Key))
                    using (var output = new FileStream(temporary, FileMode.CreateNew, FileAccess.Write, FileShare.None))
                    { if (resource == null) { throw new IOException("Media bundle asset is missing."); }
                      resource.CopyTo(output); }
                    if (!SameHash(temporary, entry.Value)) { throw new IOException("Media bundle checksum mismatch."); }
                    GuardPath(path);
                    // No flush to the disk: 255 MB took 24 to 56 s on a busy disk, and video waited for it. A power
                    // loss can leave a damaged file here. Each start checks the hash and replaces such a file.
                    try
                    {
                        if (File.Exists(path) && !SameHash(path, entry.Value))
                        {
                            // Windows does not delete a read-only file.
                            File.SetAttributes(path, FileAttributes.Normal); File.Delete(path);
                        }
                        File.Move(temporary, path);
                    }
                    catch (Exception error) when (error is IOException || error is UnauthorizedAccessException)
                    {
                        // A second Mission Planner can write the same file first. Its good file is as good as this one.
                        if (!File.Exists(path) || !SameHash(path, entry.Value))
                        { throw new IOException("NOMAD could not write its media file " + entry.Key + ". Close any other " +
                            "Mission Planner, then start the video again. " + error.Message, error); }
                    }
                }
                finally { if (File.Exists(temporary)) { File.Delete(temporary); } }
            }
            return directory;
        }

        private static bool SameHash(string path, string expected)
        {
            GuardPath(path);
            using (var input = File.OpenRead(path))
            using (var sha = SHA256.Create())
            { return BitConverter.ToString(sha.ComputeHash(input)).Replace("-", "").Equals(expected, StringComparison.OrdinalIgnoreCase); }
        }

        internal static void GuardPath(string path)
        {
            for (string current = Path.GetFullPath(path); current != null; current = Path.GetDirectoryName(current))
            { if ((File.Exists(current) || Directory.Exists(current)) &&
                (File.GetAttributes(current) & FileAttributes.ReparsePoint) != 0)
              { throw new IOException("Media cache cannot use a reparse point."); } }
        }
    }

    internal sealed class MediaChannel : IDisposable
    {
        private readonly object _callGate = new object();
        private readonly object _bufferGate = new object();
        private readonly MediaWorkerHost.Worker _owner;
        private static readonly FailureLimit Failures = new FailureLimit();
        private readonly NamedPipeClientStream _pipe;
        private readonly bool _control;
        private MemoryMappedFile _buffer;
        private MemoryMappedViewAccessor _view;
        private string _mapping;
        private int _capacity, _disposed;
        private long _request, _resource;
        internal string Prefix => _owner.Prefix;
        [DllImport("kernel32.dll", SetLastError = true)]
        private static extern bool GetNamedPipeServerProcessId(Microsoft.Win32.SafeHandles.SafePipeHandle pipe, out uint id);

        internal MediaChannel(MediaWorkerHost.Worker owner, bool control, CancellationToken token)
        {
            _owner = owner;
            _control = control;
            _pipe = new NamedPipeClientStream(".", owner.Pipe, PipeDirection.InOut, PipeOptions.Asynchronous);
            try
            {
                var connecting = Stopwatch.StartNew();
                // Framework ConnectAsync queues pool work even when its caller already owns a dedicated thread.
                while (true)
                {
                    token.ThrowIfCancellationRequested();
                    try
                    {
                        _pipe.Connect(50);
                        break;
                    }
                    // The worker itself limits its start, and an ended worker never opens the pipe.
                    catch (TimeoutException) when (control ? !owner.IsFailed && !owner.WaitForExit(0) :
                        connecting.ElapsedMilliseconds < 2000) { }
                }
                if (!GetNamedPipeServerProcessId(_pipe.SafePipeHandle, out uint server) || server != owner.Id)
                { throw new IOException("Unexpected media process."); }
                owner.Handshakes.TryAdd(this, Stopwatch.GetTimestamp());
                try
                {
                    var hello = Call(new MediaMessage { Operation = "hello", Secret = owner.Secret,
                        Text = control ? "control" : MediaWorkerHost.FixtureMode && MediaWorkerHost.FixtureHoldResourceHello
                            ? "fixture:held-hello" : "resource" }, token);
                    if (hello.Text != NomadRelease.SourceSha || (control ? hello.Resource != 0 : hello.Resource <= 0))
                    { throw new IOException("Media worker version mismatch."); }
                    _resource = hello.Resource;
                    if (!control && !owner.Channels.TryAdd(_resource, this))
                    { throw new IOException("Duplicate media resource."); }
                    token.ThrowIfCancellationRequested();
                    if (owner.IsFailed || Volatile.Read(ref _disposed) != 0) { throw new MediaWorkerException(); }
                }
                finally { owner.Handshakes.TryRemove(this, out _); }
            }
            catch (TimeoutException)
            {
                CloseTransport(); owner.Fail(control ? "it ended before it answered" : "it did not accept a connection within 2 s");
                throw new MediaWorkerException();
            }
            catch { CloseTransport(); throw; }
        }

        // A camera that starts again can fail each few seconds, so an equal cause has one entry in 30 s, with its count.
        private static void LogFailure(string work, MediaMessage reply)
        {
            var cause = new COMException(reply.Detail, reply.Code);
            if (Failures.Allow(work, cause, FailureLimit.WindowSeconds, out int count))
            { Log.Error(work + " failed" + FailureLimit.Times(count) + ": " + reply.Detail); }
        }

        internal MediaMessage Call(MediaMessage request, CancellationToken token)
        {
            token.ThrowIfCancellationRequested();
            lock (_callGate)
            {
                if (Volatile.Read(ref _disposed) != 0 || _owner.IsFailed) { throw new MediaWorkerException(); }
                request.Request = ++_request; request.Resource = _resource; request.Epoch = _owner.Epoch;
                using (token.Register(Dispose))
                {
                    try
                    {
                        if (_control) { Interlocked.Exchange(ref _owner.ControlStarted, Stopwatch.GetTimestamp()); }
                        using (var deadline = new Timer(_ => _owner.Fail("it did not read a request within 2 s"), null,
                            2000, Timeout.Infinite))
                        { MediaWire.Write(_pipe, request); deadline.Change(Timeout.Infinite, Timeout.Infinite); }
                        var reply = MediaWire.Read(_pipe);
                        if (reply.Request != request.Request || reply.Epoch != _owner.Epoch ||
                            (request.Operation != "hello" && reply.Resource != _resource))
                        { throw new InvalidDataException("Stale media reply."); }
                        token.ThrowIfCancellationRequested();
                        if (reply.Error != null)
                        { if (reply.Error == "canceled") { throw new OperationCanceledException(token); }
                          if (reply.Refused) { throw new SelectionRefusedException(reply.Error); }
                          LogFailure("Media worker operation " + request.Operation, reply);
                          throw new InvalidOperationException(MediaWire.OperatorError(reply.Error)); }
                        return reply;
                    }
                    catch (IOException error)
                    {
                        token.ThrowIfCancellationRequested();
                        if (Volatile.Read(ref _disposed) == 0) { _owner.Fail("its connection ended", error); }
                        throw new MediaWorkerException();
                    }
                    catch (ObjectDisposedException)
                    { token.ThrowIfCancellationRequested(); throw new MediaWorkerException(); }
                    finally { if (_control) { Interlocked.Exchange(ref _owner.ControlStarted, 0); } }
                }
            }
        }

        // Caller holds _bufferGate.
        private void DisposeBuffer()
        {
            try { _view?.Dispose(); }
            finally { _view = null; _buffer?.Dispose(); _buffer = null; _mapping = null; _capacity = 0; }
        }

        // Caller holds _bufferGate. One kept view avoids per-frame map/unmap page faults.
        private void EnsureBuffer(MediaMessage message, int width, int height)
        {
            if (_owner.IsFailed || Volatile.Read(ref _disposed) != 0) { throw new MediaWorkerException(); }
            int bytes = MediaWire.PixelBytes(width, height);
            if (_buffer == null || _view == null || _capacity < bytes)
            {
                DisposeBuffer();
                string mapping = Prefix + Guid.NewGuid().ToString("N");
                var buffer = MediaPixels.Create(mapping, bytes);
                try
                {
                    _view = buffer.CreateViewAccessor(0, bytes, MemoryMappedFileAccess.ReadWrite);
                    _buffer = buffer; _mapping = mapping; _capacity = bytes;
                }
                catch { buffer.Dispose(); throw; }
            }
            message.Mapping = _mapping; message.Capacity = _capacity; message.Width = width; message.Height = height;
        }

        internal void Buffer(MediaMessage message, int width, int height)
        { lock (_bufferGate) { EnsureBuffer(message, width, height); } }

        internal MediaMessage ImageCall(string operation, System.Drawing.Bitmap image, CancellationToken token,
            System.Drawing.RectangleF? bounds = null, VisualFrameContext context = default)
        {
            var message = new MediaMessage { Operation = operation, Bounds = bounds, Hint = context.SearchHint,
                Discontinuous = context.Discontinuous, Ticks = MediaPixels.ReceivedTicks(image) };
            token.ThrowIfCancellationRequested();
            if (_owner.IsFailed || Volatile.Read(ref _disposed) != 0) { throw new MediaWorkerException(); }
            try
            {
                lock (_bufferGate)
                {
                    EnsureBuffer(message, image.Width, image.Height);
                    MediaPixels.Write(image, message, Prefix, _view);
                }
                return Call(message, token);
            }
            catch (IOException error)
            {
                token.ThrowIfCancellationRequested();
                if (!_owner.IsFailed && Volatile.Read(ref _disposed) == 0)
                { _owner.Fail("NOMAD could not give it a frame", error); }
                throw new MediaWorkerException();
            }
            catch (ObjectDisposedException)
            { token.ThrowIfCancellationRequested(); throw new MediaWorkerException(); }
        }

        internal System.Drawing.Bitmap ReadFrame(CancellationToken token, out long ticks, out DateTime utc)
        {
            string mapping; int capacity;
            lock (_bufferGate) { mapping = _mapping; capacity = _capacity; }
            var request = new MediaMessage { Operation = "read", Mapping = mapping, Capacity = capacity };
            var reply = Call(request, token);
            if (reply.End) { ticks = 0; utc = default; return null; }
            if (reply.NeedBuffer)
            { request = new MediaMessage { Operation = "fetch" }; Buffer(request, reply.Width, reply.Height); reply = Call(request, token); }
            if (reply.NeedBuffer || reply.Ticks <= 0 || reply.Ticks > Stopwatch.GetTimestamp() || reply.UtcTicks < 0 ||
                reply.UtcTicks > DateTime.MaxValue.Ticks)
            { _owner.Fail("it sent a frame with invalid data"); throw new MediaWorkerException(); }
            if (MediaWorkerHost.FixtureMode) { MediaWorkerHost.FixtureFrameReply?.Invoke(); }
            // The failure of the worker closes this channel on a different thread, and its buffer then goes away.
            lock (_bufferGate)
            {
                token.ThrowIfCancellationRequested();
                if (_buffer == null || _view == null) { throw new MediaWorkerException(); }
                reply.Mapping = _mapping; reply.Capacity = _capacity;
                ticks = reply.Ticks; utc = new DateTime(reply.UtcTicks, DateTimeKind.Utc);
                try { return MediaPixels.Read(reply, Prefix, _view); }
                catch (ObjectDisposedException)
                { token.ThrowIfCancellationRequested(); throw new MediaWorkerException(); }
            }
        }

        // Opens a channel for one model and sends its first request.
        internal static MediaChannel OpenFor(MediaMessage first, CancellationToken token, out MediaMessage reply)
        {
            var channel = MediaWorkerHost.Open(token);
            try { reply = channel.Call(first, token); return channel; }
            catch
            {
                // The caller shows the first error. StopAndWait itself stops a worker that does not clean up.
                Guard.Try("Cleanup after a failed media request", channel.StopAndWait, Guard.LogOnly);
                throw;
            }
        }

        internal void StopAndWait()
        {
            Dispose();
            if (MediaWorkerHost.FixtureMode && MediaWorkerHost.FixtureFailCleanup)
            { throw new IOException("Media cleanup did not complete."); }
            if (_resource == 0) { return; }
            var deadline = Stopwatch.StartNew();
            while (!_owner.IsFailed && deadline.ElapsedMilliseconds < 2500)
            {
                try
                {
                    var reply = _owner.Control.Call(new MediaMessage { Operation = "closed", Ticks = _resource },
                        CancellationToken.None);
                    if (reply.End) { return; }
                }
                catch (IOException) { break; }
                Thread.Sleep(20);
            }
            if (!_owner.IsFailed) { _owner.Fail("it did not end a closed resource within 2.5 s"); }
            if (!_owner.WaitForExit(2000)) { throw new IOException("Media cleanup did not complete."); }
        }

        internal void CloseTransport()
        {
            if (Interlocked.Exchange(ref _disposed, 1) != 0) { return; }
            // The pixel buffer below must go in each case. The operator cannot do anything about a handle.
            Guard.Try("Close of a media channel", _pipe.Dispose, Guard.LogOnly);
            lock (_bufferGate) { DisposeBuffer(); }
            var registration = new KeyValuePair<long, MediaChannel>(_resource, this);
            ((ICollection<KeyValuePair<long, MediaChannel>>)_owner.Channels).Remove(registration);
        }
        public void Dispose()
        {
            if (Volatile.Read(ref _disposed) != 0) { return; }
            if (_resource != 0 && !_owner.IsFailed) { _owner.Cancellations.Enqueue(_resource); }
            CloseTransport();
        }
    }
}
