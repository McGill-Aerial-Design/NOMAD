// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using Newtonsoft.Json.Linq;
using NOMAD.Simulation;

namespace NOMAD.MissionPlanner
{
    internal sealed class SimulationEndpoint
    {
        internal IPAddress Host;
        internal string ScenarioHash;
        internal int MavlinkPort, SystemId, VideoTcpPort, VideoPort, CameraFov;
        internal string VideoUrl => VideoPort == 0 ? "" : "udp://127.0.0.1:" + VideoPort;

        internal static SimulationEndpoint Parse(string line)
        {
            if (line == null || line.Length > 32768) { throw new InvalidDataException("No simulator readiness record."); }
            var data = JObject.Parse(line);
            if ((string)data["event"] != "ready" || (int?)data["schema"] != 1 ||
                !IPAddress.TryParse((string)data["host"], out IPAddress host) || host.AddressFamily != AddressFamily.InterNetwork)
            { throw new InvalidDataException("Invalid simulator readiness record."); }
            int port = (int?)data["mavlink_port"] ?? 0, system = (int?)data["system_id"] ?? 0;
            int video = (int?)data["video_tcp_port"] ?? 0;
            if (port < 1 || port > 65535 || system < 1 || system > 254 || video < 0 || video > 65535)
            { throw new InvalidDataException("Invalid simulator endpoint."); }
            return new SimulationEndpoint { Host = host, MavlinkPort = port, SystemId = system,
                ScenarioHash = (string)data["scenario_sha256"], VideoTcpPort = video,
                CameraFov = Math.Max(5, Math.Min(170, (int)Math.Round((double?)data["camera_hfov"] ?? 90))) };
        }
    }

    internal sealed class SimulationStatus
    {
        internal string Phase, Message, Directory, Name, VideoUrl;
        internal bool Active, CanConnect;
        internal int CameraFov;
    }

    internal sealed class SimulationSession : IDisposable
    {
        private sealed class Run
        {
            internal readonly CancellationTokenSource Cancellation = new CancellationTokenSource();
            internal readonly TaskCompletionSource<bool> Stopped = new TaskCompletionSource<bool>(
                TaskCreationOptions.RunContinuationsAsynchronously);
            internal readonly TaskCompletionSource<bool> Started = new TaskCompletionSource<bool>(
                TaskCreationOptions.RunContinuationsAsynchronously);
            internal Process Process;
            internal readonly OwnedProcessJob Job = new OwnedProcessJob();
            internal Task<string> Errors;
            internal Task NativeConnect = Task.CompletedTask;
            internal SimulationEndpoint Endpoint;
            internal RtpBridge Video;
            internal string Directory, Name, Failure;
            internal bool Stopping, Connecting;
        }

        private readonly object _gate = new object();
        private readonly ISimulationConnection _native;
        private readonly Func<SimulationPreferences, SimulationScenario, string, Task<ProcessStartInfo>> _command;
        private Run _run;
        private string _phase = "Stopped", _message = "Review WSL, the prepared simulator folder and scenario, then Start.";
        private string _lastDirectory, _lastName;
        private bool _disposed;
        internal event Action Changed;

        internal SimulationSession() : this(new NativeSimulationConnection(), BuildCommandAsync) { }
        internal SimulationSession(ISimulationConnection native,
            Func<SimulationPreferences, SimulationScenario, string, Task<ProcessStartInfo>> command)
        { _native = native; _command = command; _latest = this; }

        // ponytail: the plugin owns one session; the Video page reads the newest one without a reference to it.
        private static SimulationSession _latest;

        // The camera field of view of the running simulation with video, or 0.
        internal static int RunningCameraFov
        { get { var status = _latest?.Status; return status?.Active == true && status.VideoUrl != "" ? status.CameraFov : 0; } }

        // A warning when the simulation camera and the video profile disagree by more than 2°, else null. Depth,
        // tracking and airframe learning use the profile value, not the simulation value.
        internal static string CameraFovWarning(int cameraFov, VideoInputProfile input)
        {
            if (cameraFov <= 0 || input == null || Math.Abs(cameraFov - input.HorizontalFovDeg) <= 2) { return null; }
            return "The simulation camera field of view is " + cameraFov + "°, but video profile \"" + input.Name +
                "\" uses " + input.HorizontalFovDeg + "°. Depth, tracking and airframe learning use the wrong " +
                "geometry. Set the camera field of view to " + cameraFov + "° in the video profile.";
        }

        internal SimulationStatus Status
        {
            get
            {
                lock (_gate)
                {
                    bool connected = _native.IsConnected;
                    return new SimulationStatus { Phase = _phase == "Connected" && !connected ? "Running" : _phase,
                    Message = _phase == "Connected" && !connected ? "Simulator active; its native link is not selected or connected." : _message,
                    Active = _run != null, Directory = _run?.Directory ?? _lastDirectory, Name = _run?.Name ?? _lastName,
                    CanConnect = _run?.Endpoint != null && _run.Started.Task.IsCompleted && !_run.Stopping &&
                        !_run.Connecting && !connected,
                    VideoUrl = _run?.Stopping != false ? "" : _run.Endpoint?.VideoUrl ?? "",
                    CameraFov = _run?.Endpoint?.CameraFov ?? 90 }; }
            }
        }

        private void Update(Run run, string phase, string message)
        {
            bool notify;
            lock (_gate)
            {
                // Once Stop owns the run, a late Running, Connecting or Connected must not replace Stopping.
                if (!ReferenceEquals(_run, run) || run.Stopping) { return; }
                _phase = phase; _message = message; notify = !_disposed;
            }
            if (notify) { Changed?.Invoke(); }
        }

        internal async Task StartAsync(SimulationPreferences options, SimulationScenario scenario)
        {
            options = options.Copy();
            options.Validate();
            if (SimulationScenario.Load(scenario.Path).Hash != scenario.Hash)
            { throw new InvalidOperationException("Scenario changed; reload it before starting."); }
            if (options.WorldPath.Length > 0 && scenario.Backend != "gazebo")
            { throw new InvalidOperationException("World files require a Gazebo scenario; last_letter is a separate headless backend."); }
            if (!_native.CanStart(out string reason)) { throw new InvalidOperationException(reason); }
            Run run;
            lock (_gate)
            {
                if (_disposed || _run != null || _phase == "Cleanup failed")
                { throw new InvalidOperationException("The simulation owner is busy, retired, or has an unresolved cleanup failure."); }
                run = new Run { Name = scenario.Name, Directory = Path.Combine(NOMADStorage.PluginsDirectory,
                    "simulation", "run-" + Guid.NewGuid().ToString("N")) };
                _run = run;
                _lastDirectory = run.Directory; _lastName = run.Name;
            }
            Update(run, "Starting", "Checking configured simulator builds and starting the scenario…");
            try
            {
                Directory.CreateDirectory(run.Directory);
                File.WriteAllText(Path.Combine(run.Directory, "run.id"), Path.GetFileName(run.Directory));
                var command = await _command(options, scenario, run.Directory).ConfigureAwait(false);
                run.Cancellation.Token.ThrowIfCancellationRequested();
                run.Process = Process.Start(command);
                run.Job.Attach(run.Process);
                run.Errors = run.Process.StandardError.ReadToEndAsync();
                var read = run.Process.StandardOutput.ReadLineAsync();
                if (await Task.WhenAny(read, Task.Delay(100000, run.Cancellation.Token)).ConfigureAwait(false) != read)
                { run.Cancellation.Token.ThrowIfCancellationRequested(); throw new TimeoutException("Simulator startup timed out."); }
                string ready = await read.ConfigureAwait(false);
                if (ready == null)
                {
                    string detail = "Open the session logs for details.";
                    if (await Task.WhenAny(run.Errors, Task.Delay(1000)).ConfigureAwait(false) == run.Errors)
                    {
                        string error = (await run.Errors.ConfigureAwait(false)).Trim();
                        if (error.Length > 0)
                        { detail = error.Substring(error.LastIndexOf('\n') + 1).Trim(); }
                    }
                    throw new IOException("Simulator launcher exited before it was ready. " + detail);
                }
                run.Endpoint = SimulationEndpoint.Parse(ready);
                if (!string.Equals(run.Endpoint.ScenarioHash, scenario.Hash, StringComparison.OrdinalIgnoreCase) ||
                    run.Endpoint.SystemId != scenario.SystemId)
                { throw new InvalidDataException("The launched scenario changed; reload it before connecting."); }
                run.Cancellation.Token.ThrowIfCancellationRequested();
                if (run.Endpoint.VideoTcpPort != 0)
                {
                    using (var available = new UdpClient(new IPEndPoint(IPAddress.Loopback, 0)))
                    { run.Endpoint.VideoPort = ((IPEndPoint)available.Client.LocalEndPoint).Port; }
                    run.Video = new RtpBridge(run.Endpoint.Host, run.Endpoint.VideoTcpPort, run.Endpoint.VideoPort);
                }
                Update(run, "Running", "Simulator ready. Flight and setup use Mission Planner's normal pages.");
                _ = Task.Run(async () =>
                {
                    try
                    {
                        while (!run.Process.WaitForExit(250))
                        {
                            if (run.Stopping) { return; }
                            if (run.Video?.Error != null)
                            { lock (_gate) { if (!run.Stopping) { run.Failure = "Simulator video relay failed: " + run.Video.Error.Message; } } break; }
                        }
                        if (!run.Stopping)
                        {
                            if (run.Process.HasExited && run.Process.ExitCode != 0) { run.Failure = "Simulator failed; inspect the session logs."; }
                            Update(run, "Ended", run.Failure ?? "Simulator ended; closing its owned connection.");
                            await StopAsync(run).ConfigureAwait(false);
                        }
                    }
                    catch (Exception error) when (error is ObjectDisposedException || error is InvalidOperationException)
                    { if (!run.Stopping) { run.Failure = error.Message; await StopAsync(run).ConfigureAwait(false); } }
                });
                run.Started.TrySetResult(true);
                if (options.AutoConnect) { await ConnectAsync().ConfigureAwait(false); }
            }
            catch (Exception error)
            {
                // A timeout can also arrive as a cancellation, so only Stop makes this a normal end.
                bool canceled = run.Stopping;
                if (canceled) { Log.Info("Simulation start stopped: " + error.Message); }
                else
                {
                    run.Failure = error.Message;
                    Log.Error("Simulation start failed", error);
                    Update(run, "Failed", error.Message + " Open the session logs for details.");
                }
                run.Started.TrySetResult(true);
                // The stop starts first: the text of an error reads symbols from the disk.
                var stopped = StopAsync(run);
                if (!canceled)
                {
                    try { File.WriteAllText(Path.Combine(run.Directory, "startup-error.log"), error.ToString()); }
                    catch (Exception logError) when (logError is IOException || logError is UnauthorizedAccessException)
                    { Log.Error("startup-error.log was not written", logError); }
                }
                await stopped.ConfigureAwait(false);
                if (!canceled) { throw; }
            }
        }

        internal async Task ConnectAsync()
        {
            Run run;
            lock (_gate)
            {
                run = _run;
                if (run?.Endpoint == null || run.Stopping || run.Connecting || _disposed || _native.IsConnected) { return; }
                run.Connecting = true;
                run.NativeConnect = _native.ConnectAsync(run.Endpoint, run.Directory, run.Cancellation.Token);
            }
            Update(run, "Connecting", "Waiting for Mission Planner's native simulator handshake…");
            await Guard.TryAsync("Simulator connection", async () =>
            {
                try
                {
                    await run.NativeConnect.ConfigureAwait(false);
                    Update(run, "Connected", "Connected to the owned simulator. Parameters remain available through MP setup.");
                }
                catch (OperationCanceledException) when (run.Stopping) { Log.Info("Simulator connection stopped."); }
            }, (name, error) => Update(run, "Running", "Simulator ready; native connection: " + error.Message))
                .ConfigureAwait(false);
            lock (_gate) { run.Connecting = false; }
            Changed?.Invoke();
        }

        internal Task StopAsync() => StopAsync(null);

        private Task StopAsync(Run expected)
        {
            Run run;
            bool notify;
            lock (_gate)
            {
                run = _run;
                if (run == null) { return Task.CompletedTask; }
                if (expected != null && !ReferenceEquals(run, expected)) { return Task.CompletedTask; }
                if (run.Stopping) { return run.Stopped.Task; }
                run.Stopping = true; run.Cancellation.Cancel();
                _phase = "Stopping"; _message = "Stopping owned processes; a dispatched native helper may still finish.";
                notify = !_disposed;
            }
            if (notify) { Changed?.Invoke(); }
            _ = FinishStopAsync(run);
            return run.Stopped.Task;
        }

        private async Task FinishStopAsync(Run run)
        {
            string failure = null;
            // Each step runs, also after a failure. The page shows the first one, and the log has all.
            void Keep(string name, Exception error) => failure = failure ?? error.Message;
            Guard.Try("Stop of the simulator link", _native.CloseTransport, Keep);
            SignalStop(run.Process);
            // Guard continues in the context of its caller. At unload the UI thread can be gone, so use the pool.
            await Task.Run(async () =>
            {
                await Guard.TryAsync("Stop of the simulator", () => StopLauncherAsync(run), Keep)
                    .ConfigureAwait(false);
                Guard.Try("Stop of the simulator link", _native.CloseTransport, Keep);
                // Wait for a native helper that MP started. ConnectAsync reports its error.
                await Task.WhenAny(run.NativeConnect).ConfigureAwait(false);
                Guard.Try("Close of the simulator link", _native.CloseOwned, Keep);
                Guard.Try("Close of the simulator video", () => run.Video?.Dispose(), Keep);
                Guard.Try("Close of the simulator job", run.Job.Dispose, Keep);
                Guard.Try("Close of the simulator process", () => run.Process?.Dispose(), Keep);
                if (run.Errors == null) { return; }
                await Guard.TryAsync("Save of the simulator log", async () =>
                {
                    // A program that the launcher started can keep this stream open.
                    if (await Task.WhenAny(run.Errors, Task.Delay(2000)).ConfigureAwait(false) != run.Errors)
                    { Log.Warn("A program still has the error output of the simulator. NOMAD did not write launcher-errors.log."); return; }
                    File.WriteAllText(Path.Combine(run.Directory, "launcher-errors.log"), await run.Errors.ConfigureAwait(false));
                }, Keep).ConfigureAwait(false);
            }).ConfigureAwait(false);
            lock (_gate)
            {
                if (ReferenceEquals(_run, run))
                { _run = null; _phase = failure != null ? "Cleanup failed" : run.Failure != null ? "Failed" : "Stopped";
                    _message = failure ?? run.Failure ?? "Owned simulator stopped. Session logs are retained."; }
            }
            run.Cancellation.Dispose(); run.Stopped.TrySetResult(true); Changed?.Invoke();
        }

        private static async Task StopLauncherAsync(Run run)
        {
            // A stop during preparation must fence a process that has not yet been assigned.
            await run.Started.Task.ConfigureAwait(false);
            if (run.Process == null) { return; }
            SignalStop(run.Process);
            if (!await Task.Run(() => run.Process.WaitForExit(30000)).ConfigureAwait(false))
            {
                run.Job.Dispose();
                if (!await Task.Run(() => run.Process.WaitForExit(3000)).ConfigureAwait(false))
                { throw new TimeoutException("Owned simulator launcher did not exit."); }
            }
            string record = Path.Combine(run.Directory, "session.json");
            if (File.Exists(record))
            {
                var data = JObject.Parse(File.ReadAllText(record));
                if (!(data["cleanup_errors"] is JArray errors) || errors.Count != 0)
                { throw new IOException("Linux reported incomplete simulator cleanup. Inspect session.json."); }
            }
            else if (run.Endpoint != null) { throw new IOException("Simulator cleanup acknowledgement is missing."); }
        }

        private static void SignalStop(Process process)
        {
            if (process == null) { return; }
            try { process.StandardInput.WriteLine("STOP"); process.StandardInput.Close(); }
            // The launcher has the command or ended already. The stop waits for its exit and checks its result.
            catch (Exception error) when (error is IOException || error is ObjectDisposedException || error is InvalidOperationException)
            { Log.Info("The simulator input is closed: " + error.Message); }
        }

        internal static Task<string> QueryAsync(string distribution, params string[] arguments)
        {
            string prefix = string.IsNullOrWhiteSpace(distribution) ? "" : "-d " + SimulationPreferences.Argument(distribution) + " ";
            return WslQueryAsync(prefix + "--exec " + string.Join(" ", arguments.Select(SimulationPreferences.Argument)));
        }

        internal static async Task<string> WslQueryAsync(string arguments, string program = "wsl.exe")
        {
            var start = new ProcessStartInfo(program, arguments)
            { UseShellExecute = false, CreateNoWindow = true, RedirectStandardOutput = true, RedirectStandardError = true };
            using (var process = Process.Start(start))
            {
                var output = ReadQueryAsync(process.StandardOutput.BaseStream);
                var errors = ReadQueryAsync(process.StandardError.BaseStream);
                if (!await Task.Run(() => process.WaitForExit(10000)).ConfigureAwait(false))
                { process.Kill(); throw new TimeoutException("WSL path lookup timed out."); }
                // A program that wsl.exe started can keep these streams open.
                var both = Task.WhenAll(output, errors);
                if (await Task.WhenAny(both, Task.Delay(2000)).ConfigureAwait(false) != both)
                {
                    _ = both.ContinueWith(read => read.Exception, TaskContinuationOptions.OnlyOnFaulted);
                    throw new TimeoutException("WSL ended, but its output stayed open.");
                }
                string stdout = await output.ConfigureAwait(false), stderr = await errors.ConfigureAwait(false);
                if (process.ExitCode != 0)
                { throw new IOException("WSL exited " + process.ExitCode + ": " + (stderr + " " + stdout).Trim()); }
                return stdout;
            }
        }

        private static async Task<string> ReadQueryAsync(Stream stream)
        {
            using (var bytes = new MemoryStream())
            {
                await stream.CopyToAsync(bytes).ConfigureAwait(false);
                byte[] data = bytes.ToArray();
                // WSL writes Windows-side errors as UTF-16LE, but Linux command output as UTF-8.
                bool unicode = data.Length >= 2 && ((data[0] == 255 && data[1] == 254) ||
                    (data.Length % 2 == 0 && Array.IndexOf(data, (byte)0) >= 0));
                return (unicode ? Encoding.Unicode : Encoding.UTF8).GetString(data).Trim('\uFEFF', '\0', ' ', '\r', '\n');
            }
        }

        private static async Task<ProcessStartInfo> BuildCommandAsync(SimulationPreferences options,
            SimulationScenario scenario, string directory)
        {
            string script = await QueryAsync(options.Distribution, "wslpath", "-a", Path.Combine(options.ToolsDirectory, "interactive.py"));
            string run = await QueryAsync(options.Distribution, "wslpath", "-a", directory);
            string file = await QueryAsync(options.Distribution, "wslpath", "-a", scenario.Path);
            var arguments = new System.Collections.Generic.List<string> { options.PythonExecutable, script, "--run", run,
                "--scenario", file, "--duration-seconds", (options.DurationMinutes * 60).ToString() };
            if (options.Workspace.Length > 0) { arguments.AddRange(new[] { "--workspace", options.Workspace }); }
            if (!options.Visible) { arguments.Add("--no-gui"); }
            if (options.WorldPath.Length > 0)
            { arguments.Add("--world"); arguments.Add(await QueryAsync(options.Distribution, "wslpath", "-a", options.WorldPath)); }
            string prefix = options.Distribution.Length == 0 ? "" : "-d " + SimulationPreferences.Argument(options.Distribution) + " ";
            return new ProcessStartInfo("wsl.exe", prefix + "--exec " + string.Join(" ", arguments.Select(SimulationPreferences.Argument)))
            { UseShellExecute = false, CreateNoWindow = true, RedirectStandardInput = true,
                RedirectStandardOutput = true, RedirectStandardError = true, WorkingDirectory = directory };
        }

        public void Dispose()
        {
            lock (_gate) { _disposed = true; }
            _ = StopAsync();
        }
    }
}
