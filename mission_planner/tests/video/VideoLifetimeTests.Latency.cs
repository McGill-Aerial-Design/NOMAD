// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Drawing.Imaging;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;
using NOMAD.MissionPlanner;

// Obstacle pipeline latency: a 30 Hz synthetic camera, depth in the real media worker (fixture model: mean cell
// brightness), the real UI, obstacle memory, fly follow and planner, and the MAVLink wire. Each step paints a pole into
// flat ground. With fly follow off, the step ends at the first OBSTACLE_DISTANCE_3D point at the pole (the path that
// protects manual flight); with fly follow on, at the first changed setpoint, and no obstacle message may reach the
// wire. The case checks both p95 limits and that the points go out again at once when fly follow or fly to here
// stops; the report has the stages, the floor of each and the terms that this case cannot see.
internal static partial class VideoLifetimeTests
{
    private const int LatencySteps = 20, LatencyWidth = 640, LatencyHeight = 480;
    private const double LatencyPointLimitMs = 300, LatencySetpointLimitMs = 550;
    // A batch in a write when the planner starts can still decode after it; the next is never written.
    private const double LatencyWithheldGraceMs = 50;
    // One depth scan: the points must go out again within this after NOMAD's planner stops commanding.
    private const double LatencyResumeLimitMs = 250;
    // NOMAD_LATENCY_FPS sets the synthetic camera rate (default 30) to check UI load at 60 and 120 FPS.
    private static readonly int LatencyFps =
        int.TryParse(Environment.GetEnvironmentVariable("NOMAD_LATENCY_FPS"), out int fps) && fps > 0 ? fps : 30;
    private const BindingFlags Private = BindingFlags.Instance | BindingFlags.NonPublic;

    // Holds NOMAD's log file until it is disposed, as a blocked disk does. The limit only ends a test that hangs: it is
    // longer than all waits inside one block, and Holds() fails when it passed.
    private sealed class BlockedLog : IDisposable
    {
        private readonly ManualResetEventSlim _held = new ManualResetEventSlim(), _release = new ManualResetEventSlim();
        private readonly Thread _holder;
        private volatile bool _early;

        internal BlockedLog()
        {
            object file = typeof(Log).GetField("_fileLock", BindingFlags.Static | BindingFlags.NonPublic).GetValue(null);
            _holder = new Thread(() => { lock (file) { _held.Set(); _early = !_release.Wait(30000); } })
            { IsBackground = true };
            _holder.Start(); _held.Wait();
            Log.Info("The test blocks the log file"); // The writer waits with this line, so the later ones stay queued.
        }

        internal void Holds() => Check(!_early, "The test released the log file too early, so this case proves nothing");

        // The text of an error reads symbols from the disk, 0.5 s on a slow one. The UI thread sends the obstacles after a
        // fault, so the thread of the log must make the text.
        internal void ErrorWithoutText(string way)
        {
            Holds();
            var queue = (Queue<(DateTime Time, string Message, Exception Error)>)typeof(Log)
                .GetField("_waiting", BindingFlags.Static | BindingFlags.NonPublic).GetValue(null);
            lock (queue)
            {
                Check(!queue.Any(line => line.Message.Contains("   at ")), way + ": the UI thread made the text of the " +
                    "error: " + string.Join(" | ", queue.Select(line => line.Message)));
                Check(queue.Any(line => line.Error?.StackTrace.Contains("ObstacleMemory.Near") == true), way +
                    ": the log did not get the error with the place of the fault: " +
                    string.Join(" | ", queue.Select(line => line.Message + " " + line.Error?.StackTrace)));
            }
        }

        public void Dispose() { _release.Set(); _holder.Join(); _held.Dispose(); _release.Dispose(); }
    }

    private sealed class LatencyStep
    {
        internal long Start, Confirmed, ConfirmSend, ObstacleWire, SetpointWire;
        internal uint ObstacleBatch;
        internal VideoDepthSample ConfirmSample;
        internal string Status;
    }

    // fault: instead of the latency steps, break the fly follow update and check what goes on.
    // depthMs: each fixture depth frame takes this long in the worker, as the CPU model does (0.6-0.7 s).
    // clockLoss: instead of the latency steps, the autopilot stops answering TIMESYNC.
    private static void ObstaclePipelineLatency(bool fault, int depthMs = 0, bool clockLoss = false)
    {
        string directory = Path.Combine(Path.GetTempPath(), "NOMAD-media-latency-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(directory);
        // An earlier case can leave a production worker running; depth must run in the fixture worker.
        MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "worker exit before the latency fixture");
        MediaWorkerHost.FixtureMode = true; MediaWorkerHost.FixtureDirectory = directory;
        // The worker reads its environment when it starts.
        Environment.SetEnvironmentVariable("NOMAD_FIXTURE_DEPTH_MS", depthMs > 0 ? depthMs.ToString() : null);
        try { MediaWorkerHost.RequestStart(); MeasureObstacleLatency(fault, depthMs, clockLoss); }
        // The cleanup below can fail too, and its error would replace this one.
        catch (Exception error)
        {
            Console.Error.WriteLine("Before the cleanup: " + error);
            string log = Path.Combine(directory, "plugins", "NOMAD", "media-worker.log");
            // A log that cannot be read must not replace the real error.
            try { if (File.Exists(log)) { Console.Error.WriteLine("media-worker.log: " + ReadShared(log)); } }
            catch (IOException failure) { Console.Error.WriteLine("media-worker.log cannot be read: " + failure.Message); }
            throw;
        }
        finally
        {
            Environment.SetEnvironmentVariable("NOMAD_FIXTURE_DEPTH_MS", null);
            try { MediaWorkerHost.Shutdown(); Wait(MediaWorkerHost.ShutdownCompletion, "latency fixture worker exit"); }
            finally { MediaWorkerHost.FixtureMode = false; MediaWorkerHost.FixtureDirectory = null; }
            MediaWorkerHost.RequestStart();
            DeleteFixtureDirectory(directory);
        }
    }

    private static void MeasureObstacleLatency(bool fault, int depthMs, bool clockLoss)
    {
        var clock = Stopwatch.StartNew();
        var size = new Size(LatencyWidth, LatencyHeight);
        var profile = new VideoInputProfile { Name = "Latency camera", Url = OwnAddress(), TrackingCalibrated = true,
            HorizontalFovDeg = 90, TrackingMaxRateDegSec = 60, DropOldFrames = true, QueueMaxBuffers = 1 };
        var flat = Enumerable.Repeat(.1f, DepthColumns * DepthRows).ToArray();
        var camera = new SyntheticCamera(LatencyPixels(flat, out _));
        var wire = new ConcurrentQueue<(long Ticks, bool Obstacle, float X, float Y, uint Batch, int Bytes)>();
        LatencyProbe probe = null;
        try
        {
            using (var peer = new TrackingPeer())
            using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
                Location = new Point(-2000, -2000), Size = new Size(800, 600) })
            using (var player = new EmbeddedVideoPlayer(profile, true, CancellationToken.None, () => camera,
                peer.Config, createTracker: (token, mode) => new FakeVisualTracker()))
            {
                // MNT1_TYPE 6 is a gimbal with attitude feedback: its report is the camera pose (a servo mount is not).
                foreach (var (name, value) in new[] { ("PRX1_TYPE", 2.0), ("AVOID_ENABLE", 2.0), ("GUID_TIMEOUT", .5),
                    ("MNT1_TYPE", 6.0) })
                {
                    peer.Connection.MAV.param[name] = new MAVLink.MAVLinkParam(name, value,
                        MAVLink.MAV_PARAM_TYPE.REAL32, null);
                }
                peer.Observer = (packet, ticks) =>
                {
                    if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.OBSTACLE_DISTANCE_3D)
                    {
                        var point = packet.ToStructure<MAVLink.mavlink_obstacle_distance_3d_t>();
                        wire.Enqueue((ticks, true, point.x, point.y, point.time_boot_ms, packet.buffer.Length));
                    }
                    else if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.SET_POSITION_TARGET_LOCAL_NED)
                    {
                        var setpoint = packet.ToStructure<MAVLink.mavlink_set_position_target_local_ned_t>();
                        wire.Enqueue((ticks, false, setpoint.vx, setpoint.vy, 0, packet.buffer.Length));
                    }
                };
                var session = GetField<VideoSession>(player, "_session");
                var map = GetField<ObstacleMemory>(player, "_map");
                var follow = GetField<TargetFollowController>(player, "_flightFollow");
                var lastDepth = typeof(EmbeddedVideoPlayer).GetField("_lastDepth", Private);
                probe = new LatencyProbe(player, session, follow);

                long lastPose = 0, clearTicks = 0, lastObstacleTicks = 0;
                double latitude = 45;
                bool lastObstacleZero = false;
                int emptyAfterPole = 0;
                var setpoints = new List<(long Ticks, float North, float East)>();
                var obstacles = new List<(long Ticks, uint Batch, int Bytes)>();
                (float North, float East) baseline = (float.NaN, float.NaN);
                LatencyStep step = null;
                double Moved(float north, float east) => Math.Sqrt(Math.Pow(north - baseline.North, 2) +
                    Math.Pow(east - baseline.East, 2));
                // One UI pass: MP's message pump (the real 33 ms video timer fires in it), then the observations.
                void Pump()
                {
                    peer.Pump(1, true, true);
                    long now = Stopwatch.GetTimestamp();
                    double seconds = now / (double)Stopwatch.Frequency;
                    if (step != null && step.Confirmed == 0 && map.Obstacles(seconds).Count > 0)
                    {
                        step.Confirmed = now; step.ConfirmSample = (VideoDepthSample)lastDepth.GetValue(player);
                        step.ConfirmSend = GetField<long>(player, "_lastObstacleSendTicks");
                    }
                    // Position, GPS, HOME and the mount report expire after 0.5-1.5 s; the peer streams only attitude.
                    if (now - lastPose >= Stopwatch.Frequency / 10)
                    {
                        lastPose = now;
                        peer.MotionPosition(latitude, 0, 150, 100); peer.MotionMount(1, yawDegrees: 0, pitchDegrees: -30);
                    }
                    while (wire.TryDequeue(out var message))
                    {
                        if (message.Obstacle)
                        {
                            lastObstacleTicks = message.Ticks; lastObstacleZero = message.X == 0 && message.Y == 0;
                            if (lastObstacleZero && step != null && step.ObstacleWire != 0) { emptyAfterPole++; }
                            obstacles.Add((message.Ticks, message.Batch, message.Bytes));
                            bool pole = message.X > 10 && message.X < 30 && Math.Abs(message.Y) < 3;
                            if (step != null && step.ObstacleWire == 0 && pole && message.Ticks > step.Start)
                            { step.ObstacleWire = message.Ticks; step.ObstacleBatch = message.Batch; }
                            continue;
                        }
                        setpoints.Add((message.Ticks, message.X, message.Y));
                        if (step != null && step.SetpointWire == 0 && message.Ticks > step.Start &&
                            Moved(message.X, message.Y) > .1)
                        { step.SetpointWire = message.Ticks; step.Status = follow.Status; }
                    }
                }
                void PumpUntil(Func<bool> done, double seconds, Func<string> diagnostic)
                {
                    long deadline = Stopwatch.GetTimestamp() + (long)(seconds * Stopwatch.Frequency);
                    while (!done())
                    {
                        Check(Stopwatch.GetTimestamp() < deadline, "Timed out waiting for " + diagnostic());
                        Pump();
                    }
                }
                string LastSetpoint() => setpoints.Count == 0 ? "none" :
                    setpoints.Last().North.ToString("F2") + " N, " + setpoints.Last().East.ToString("F2") + " E";
                bool SetpointsSteady(int count, long since) => setpoints.Count >= count &&
                    setpoints.Skip(setpoints.Count - count).All(value => value.Ticks > since &&
                        Moved(value.North, value.East) < .05);

                form.Controls.Add(WpfUi.Host(player)); form.Show(); player.StartStream();
                PumpUntil(() => player.DisplayedVideoFrame?.Motion?.IsCurrent == true &&
                    player.DisplayedVideoFrame.Motion.Camera != null &&
                    player.DisplayedVideoFrame.Motion.Aircraft != null, 10,
                    () => "a camera pose: " + (player.DisplayedVideoFrame?.Motion?.CameraGap ?? "no frame"));

                // Paint the ground this pose predicts; the pole is two cells 20 m ahead, as in DepthObstacleGeometry.
                var motion = player.DisplayedVideoFrame.Motion;
                var ground = GroundDisparity(profile, size, motion.Camera);
                var pole = (float[])ground.Clone();
                foreach (int row in new[] { 2, 3 }) { pole[row * DepthColumns + 16] = (float)(2.0 / 20 + .1); }
                var groundPixels = LatencyPixels(ground, out var groundGrid);
                var polePixels = LatencyPixels(pole, out var poleGrid);
                double heading = motion.Aircraft.HeadingDegrees;
                Check(DepthObstacles.Scan(groundGrid, DepthColumns, DepthRows, size, profile, motion.Camera, heading,
                    out var clearScan) == null && !clearScan.Hits.Any(hit => hit), "Painted ground did not scan clear");
                Check(DepthObstacles.Scan(poleGrid, DepthColumns, DepthRows, size, profile, motion.Camera, heading,
                    out var poleScan) == null && poleScan.NearestMeters > 15 && poleScan.NearestMeters < 25 &&
                    (poleScan.NearestBodyBearingDegrees < 5 || poleScan.NearestBodyBearingDegrees > 355),
                    "Painted pole did not scan 20 m ahead: " + poleScan?.NearestMeters);
                camera.PoleImage = polePixels; camera.Ground = groundPixels;

                // Depth runs only in the media child; this in-process camera stands in for its pipeline.
                session.GetType().GetField("_isolated", Private).SetValue(session, true);
                typeof(EmbeddedVideoPlayer).GetMethod("EnableDepth", Private).Invoke(player, new object[] { true });
                PumpUntil(() => GetField<DepthObstacleScan>(player, "_lastScan") != null, depthMs > 0 ? 15 : 60,
                    () => "a depth scan: " +
                    session.DepthStatus + "; " + GetField<string>(player, "_depthRefusal"));
                Check(session.DepthStatus == "Depth: fixture", "Depth did not run in the fixture worker: " +
                    session.DepthStatus);

                var steps = new List<LatencyStep>();
                var random = new Random(20261210);
                // One step response per pass: known state (no pole in the frames or the depth lane, an empty map, the
                // follow setpoint back when following), then the pole, until its point or changed setpoint is sent.
                void Steps(bool following)
                {
                    for (int index = 0; index < LatencySteps; index++)
                    {
                        if (index > 0)
                        {
                            long removed = Interlocked.Read(ref camera.FirstClearTicks);
                            PumpUntil(() => probe.Applied.Keys.Count(key => camera.Pulled.TryGetValue(key,
                                out var frame) && frame.Enqueued >= removed) >= 2, 3,
                                () => "two depth samples without the pole");
                        }
                        map.Clear(); clearTicks = Stopwatch.GetTimestamp();
                        PumpUntil(() => (following ? SetpointsSteady(3, clearTicks) :
                            lastObstacleZero && lastObstacleTicks > clearTicks) &&
                            map.Obstacles(Stopwatch.GetTimestamp() / (double)Stopwatch.Frequency).Count == 0, 5,
                            () => "a settled state: empty obstacle batch " + lastObstacleZero + ", setpoint " +
                                LastSetpoint());
                        // Random phase against the 200 ms depth gate and the 33 ms UI timer.
                        long phase = Stopwatch.GetTimestamp() + random.Next(400) * Stopwatch.Frequency / 1000;
                        PumpUntil(() => Stopwatch.GetTimestamp() >= phase, 1, () => "the step phase");
                        Interlocked.Exchange(ref camera.FirstPoleTicks, 0); camera.Pole = true;
                        PumpUntil(() => Interlocked.Read(ref camera.FirstPoleTicks) != 0, 1, () => "the first pole frame");
                        step = new LatencyStep { Start = Interlocked.Read(ref camera.FirstPoleTicks) };
                        PumpUntil(() => following ? step.SetpointWire != 0 : step.ObstacleWire != 0, 5, () => "step " +
                            index + (following ? ": setpoint changed " + (step.SetpointWire != 0) + " (" +
                            LastSetpoint() + "); " + follow.Status : ": obstacle point sent " + (step.ObstacleWire != 0)) +
                            "; " + GetField<string>(player, "_depthRefusal"));
                        steps.Add(step); step = null;
                        Interlocked.Exchange(ref camera.FirstClearTicks, 0); camera.Pole = false;
                        PumpUntil(() => Interlocked.Read(ref camera.FirstClearTicks) != 0, 1,
                            () => "a frame without the pole");
                    }
                }
                // Obstacle messages decoded after the planner started (less the grace), and the first one after it
                // stopped, in ms from the stop.
                int Withheld(long started, long stopped) => obstacles.Count(message => message.Ticks > started +
                    LatencyWithheldGraceMs / 1000 * Stopwatch.Frequency && message.Ticks <= stopped);
                double Resumed(long stopped)
                {
                    PumpUntil(() => lastObstacleTicks > stopped, LatencyResumeLimitMs / 1000 * 4,
                        () => "an obstacle batch after the stop");
                    return (obstacles.First(message => message.Ticks > stopped).Ticks - stopped) * 1000.0 /
                        Stopwatch.Frequency;
                }

                var box = new RectangleF(300, 220, 40, 40);
                PumpUntil(() => player.SelectRegion(box), 5, () => "a selection: " + player.TrackingStatus);
                PumpUntil(() => player.StartTracking(), 5, () => "gimbal tracking: " + player.TrackingStatus);
                if (depthMs > 0)
                {
                    // Slow (CPU) depth: each scan reaches the obstacle memory and ArduPilot, the status says how often
                    // NOMAD scans, and fly follow refuses to start at that rate.
                    // The median of 5 intervals: the first frame after loading can be seconds older.
                    PumpUntil(() => GetField<double>(player, "_scanSeconds") < 1, 10, () => "a scan interval under 1 s: " +
                        GetField<double>(player, "_scanSeconds") + " s");
                    double interval = GetField<double>(player, "_scanSeconds");
                    Check(interval >= depthMs / 1000.0 - .05, "The scan interval is too short: " + interval + " s");
                    // Frames more than 1 s apart cannot get 3 scans within 2 s: the tooltip must say so.
                    string rate = EmbeddedVideoPlayer.ScanRateText(session.DepthStatus, interval);
                    Check(rate == "Depth: fixture: one depth frame every " + interval.ToString("0.00") + " s." &&
                        EmbeddedVideoPlayer.ScanRateText("Depth: x (CPU)", 1.01).Contains("Too slow to confirm"),
                        "The Depth tooltip must show the provider, the frame interval and a confirmation limit: " + rate);
                    step = new LatencyStep { Start = Stopwatch.GetTimestamp() };
                    camera.Pole = true;
                    PumpUntil(() => step.ObstacleWire != 0, 10, () => "a confirmed pole point on the wire at " + depthMs +
                        " ms a depth frame; " + GetField<string>(player, "_depthRefusal"));
                    long confirmed = step.ObstacleWire;
                    PumpUntil(() => Stopwatch.GetTimestamp() - confirmed > 2 * Stopwatch.Frequency, 3, () => "2 s");
                    Check(emptyAfterPole == 0, emptyAfterPole + " empty obstacle batches followed the confirmed pole: a " +
                        "late depth frame must not send its stale pose as no pose");
                    typeof(EmbeddedVideoPlayer).GetMethod("StartFlyFollow", Private).Invoke(player, null);
                    Check(!follow.Active && player.TrackingStatus.Contains("depth scan"),
                        "Fly follow started on slow depth: " + follow.Status + "; " + player.TrackingStatus);
                    Console.WriteLine("  slow depth: one scan every " + interval.ToString("F2") + " s; pole on the " +
                        "wire after " + ((confirmed - step.Start) * 1000.0 / Stopwatch.Frequency).ToString("F0") +
                        " ms; fly follow: " + player.TrackingStatus);
                    return;
                }
                // The scan rate needs 3 intervals: the first ones after Depth starts include worker start-up.
                PumpUntil(() => GetField<double>(player, "_scanSeconds") <= FollowPreflight.MaximumDepthScanSeconds, 10,
                    () => "a measured depth scan rate that fly follow accepts: " +
                        GetField<double>(player, "_scanSeconds") + " s");
                if (!fault && !clockLoss) { Steps(false); }
                // Quiet start: no motion setpoint on the wire until QuietStartSeconds after the last obstacle point;
                // the status says so. Returns ms from the last point to the first setpoint.
                var quiets = new List<double>();
                double QuietStart(long started, Func<string> status)
                {
                    PumpUntil(() => status().Contains("s for ArduPilot to clear NOMAD's points"), 1,
                        () => "the quiet start status: " + status());
                    PumpUntil(() => setpoints.Any(value => value.Ticks > started),
                        TargetFollowController.QuietStartSeconds + 3, () => "the first setpoint after the quiet start: " +
                        status());
                    long lastPoint = obstacles.Where(message => message.Ticks <= started).Select(message => message.Ticks)
                        .DefaultIfEmpty(0).Max();
                    long first = setpoints.First(value => value.Ticks > started).Ticks;
                    double quiet = (first - lastPoint) * 1000.0 / Stopwatch.Frequency;
                    double late = (first - started) * 1000.0 / Stopwatch.Frequency;
                    Check(lastPoint != 0 && quiet >= TargetFollowController.QuietStartSeconds * 1000 - 50 &&
                        late <= TargetFollowController.QuietStartSeconds * 1000 + 500, "The first setpoint came " +
                        quiet.ToString("F0") + " ms after the last obstacle point and " + late.ToString("F0") +
                        " ms after the start; the quiet start is " + TargetFollowController.QuietStartSeconds + " s. It was " +
                        setpoints.First(value => value.Ticks == first).North + " N, and the status is: " + status());
                    quiets.Add(quiet);
                    return quiet;
                }
                // Fly follow, as the operator starts it: when its preflight passes. After Depth starts, and after the
                // stale frames of CaptureTimeGates, the scan rate is unknown until new depth frames arrive: up to 3 s.
                // At the other starts nothing may block fly follow for longer than 0.2 s.
                var preflight = typeof(EmbeddedVideoPlayer).GetMethod("FlyFollowPreflight", Private);
                string FollowRefusal() => FollowPreflight.Refusal((List<PreflightItem>)preflight.Invoke(player, null));
                long StartFollow(double seconds = .2)
                {
                    // A stop of the computer over 0.5 s ends the gimbal tracking, and only the operator starts it again. The
                    // depth scans then need up to 3 s, as after Depth starts.
                    void Ready(double limit) => PumpUntil(() => FollowRefusal() == null || !player.IsTracking, limit,
                        () => "fly follow ready: " + FollowRefusal() + "; " + player.TrackingStatus);
                    Pump(); // NOMAD sees a stop in the first pass after it.
                    Ready(seconds);
                    if (!player.IsTracking)
                    {
                        Check(player.TrackingStatus.EndsWith("stood still. Click Start tracking."),
                            "The gimbal tracking ended without a stop of the computer: " + player.TrackingStatus);
                        Console.WriteLine("  " + player.TrackingStatus);
                        PumpUntil(() => player.StartTracking(), 5, () => "gimbal tracking: " + player.TrackingStatus);
                        Ready(3);
                    }
                    typeof(EmbeddedVideoPlayer).GetMethod("StartFlyFollow", Private).Invoke(player, null);
                    Check(follow.Active, "Fly follow did not start: " + follow.Status + "; " + player.TrackingStatus);
                    return Stopwatch.GetTimestamp();
                }
                // Runs stop and returns the last time that the command was active, not the time that this loop saw the
                // end: one pass of the message pump can run both the UI pass that ends the command and the one that
                // sends the points again.
                long LastActive(string way, Action stop, Func<bool> stopped, Func<string> status)
                {
                    long ended = Stopwatch.GetTimestamp();
                    stop();
                    PumpUntil(() =>
                    {
                        long now = Stopwatch.GetTimestamp();
                        if (stopped()) { return true; }
                        ended = now; return false;
                    }, 3, () => way + " to end NOMAD's command: " + status());
                    return ended;
                }
                // The end hold of a command goes out before the obstacle points come back: the last setpoint before the
                // first obstacle message is zero.
                void HoldFirst(string way, long ended)
                {
                    long resumed = obstacles.First(message => message.Ticks > ended).Ticks;
                    var last = setpoints.Last(value => value.Ticks < resumed);
                    Check(last.North == 0 && last.East == 0, way + ": an obstacle message went out before the hold; the " +
                        "last setpoint was " + last.North + " N, " + last.East + " E");
                }
                long followStarted = StartFollow(3);
                QuietStart(followStarted, () => follow.Status);
                PumpUntil(() =>
                {
                    if (setpoints.Count >= 5) { baseline = (setpoints.Last().North, setpoints.Last().East); }
                    return SetpointsSteady(5, 0);
                }, 5, () => "a steady follow setpoint: " + LastSetpoint() + "; " + follow.Status);
                Check(Moved(0, 0) > 1, "The follow setpoint does not fly toward the target: " + LastSetpoint());
                long measured = Stopwatch.GetTimestamp();
                var goToController = GetField<PlannedGoToController>(player, "_goTo");
                if (clockLoss)
                {
                    const string Cause = "no answer to TIMESYNC";
                    void Forget() => typeof(AutopilotClock).GetField("_target", BindingFlags.Static |
                        BindingFlags.NonPublic).SetValue(null, null);
                    // One loss: a hold with the cause at once. The clock comes back within 3 s, and the command goes on.
                    // The second time it stays away, and the command stops.
                    void Lose(Func<bool> active, Func<string> status, double seconds)
                    {
                        PumpUntil(Holds, seconds, () => "a hold without the clock: " + LastSetpoint() + "; " + status());
                        Check(active() && status().Contains(Cause), "The hold does not name the cause: " + status());
                        peer.AnswerClock = true;
                        PumpUntil(() => !Holds(), 3, () => "a velocity after the clock came back: " + status());
                        Check(active(), "The command ended: " + status());
                        peer.AnswerClock = false; Forget();
                        PumpUntil(() => !active(), 6, () => "the end of the command: " + status());
                        PumpUntil(Holds, 1, () => "the hold at the end: " + LastSetpoint());
                        Check(status().Contains("stopped: ") && status().Contains(Cause),
                            "The stop does not name the cause: " + status());
                        peer.AnswerClock = true;
                        long back = Stopwatch.GetTimestamp();
                        PumpUntil(() => Stopwatch.GetTimestamp() - back > 3 * Stopwatch.Frequency, 4, () => "3 s");
                        Check(!active() && Holds(), "The clock came back and the command started by itself: " + status());
                    }
                    // The last answer counts for SampleSeconds.
                    peer.AnswerClock = false;
                    long asked = Stopwatch.GetTimestamp();
                    PumpUntil(() => Stopwatch.GetTimestamp() - asked > (AutopilotClock.SampleSeconds - 2) *
                        Stopwatch.Frequency, AutopilotClock.SampleSeconds, () => "the last answer to get old");
                    Check(follow.Active && !Holds(), "Fly follow must go on with the last answer: " + follow.Status);
                    Lose(() => follow.Active, () => follow.Status, 4);

                    EmbeddedVideoPlayer.RunInputAction(NomadActions.StopFollowing, null);
                    PumpUntil(() => player.GoToRefusal() == null, 3, () => "fly to here ready: " + player.GoToRefusal());
                    string refusedGoTo = player.StartGoTo(45 + 30 / 111132.0, 0);
                    Check(refusedGoTo == null, "Fly to here did not start: " + refusedGoTo);
                    PumpUntil(() => !Holds(), 6, () => "a velocity of fly to here: " + goToController.Status);
                    peer.AnswerClock = false; Forget();
                    Lose(() => goToController.Active, () => goToController.Status, 2);
                    return;
                }
                if (fault)
                {
                    // An obstacle memory in the map's frame whose cells are gone: Near throws inside the follow update.
                    var broken = new ObstacleMemory();
                    var epoch = typeof(ObstacleMemory).GetField("_epoch", Private);
                    epoch.SetValue(broken, epoch.GetValue(map));
                    typeof(ObstacleMemory).GetField("_cells", Private).SetValue(broken, null);
                    long faulted = Stopwatch.GetTimestamp();
                    long stopped;
                    using (var log = new BlockedLog())
                    {
                        stopped = LastActive("fly follow fault", () => follow.Map = broken, () => !follow.Active,
                            () => follow.Status);
                        PumpUntil(() => setpoints.Any(value => value.Ticks > faulted && value.North == 0 &&
                            value.East == 0) && lastObstacleTicks > stopped, 3,
                            () => "the hold and the points while the log file is blocked: " + follow.Status);
                        log.ErrorWithoutText("fly follow fault");
                    }
                    Check(Withheld(followStarted, stopped) == 0, "Obstacle messages reached the wire during fly " +
                        "follow: " + Withheld(followStarted, stopped));
                    double resumed = Resumed(stopped);
                    HoldFirst("fly follow fault", stopped);
                    Check(resumed <= LatencyResumeLimitMs, "The points did not go out again within one scan after " +
                        "the fault: " + resumed.ToString("F0") + " ms");
                    var shown = player.DisplayedVideoFrame;
                    PumpUntil(() => lastObstacleTicks > stopped && probe.Applied.Values.Any(applied => applied > stopped) &&
                        !ReferenceEquals(player.DisplayedVideoFrame, shown), 3, () => "video, depth and obstacle " +
                        "output after the fault: obstacle sent " + (lastObstacleTicks > stopped) + ", video " +
                        session.State + ", " + player.TrackingStatus);
                    var after = setpoints.Where(value => value.Ticks > faulted).ToList();
                    Check(follow.Status.StartsWith("Fly follow stopped: fault in the follow update") &&
                        after.Count > 0 && after.Last().North == 0 && after.Last().East == 0,
                        "A follow fault did not stop fly follow with a hold: " + follow.Status + "; setpoints after " +
                        "the fault: " + string.Join("; ", after.Select(value => value.North + " N " + value.East + " E")));
                    Check(session.State == VideoState.Streaming && player.IsTracking && player.DisplayedVideoFrame.Fresh,
                        "A follow fault stopped video or tracking: " + session.State + ", " + player.TrackingStatus);
                    return;
                }

                Steps(true);
                Check(follow.Active && player.IsTracking, "Fly follow or tracking ended: " + follow.Status);
                long finished = Stopwatch.GetTimestamp();
                CaptureTimeGates(player, follow, lastDepth, PumpUntil);
                // Each way out of NOMAD's command: none reached the wire while it ran (its holds included: the stale
                // scan hold of CaptureTimeGates), and one batch of the remembered points within one scan after.
                var ways = new List<(string Way, int During, double Resume)>();
                void WayOut(string way, long started, Func<bool> stopped, Action stop, bool holds = false,
                    bool error = false)
                {
                    // A stop and its hold never wait for the log file: the disk can block for seconds.
                    using (var log = new BlockedLog())
                    {
                        long ended = LastActive(way, stop, stopped, () => follow.Status + "; " + goToController.Status);
                        ways.Add((way, Withheld(started, ended), Resumed(ended)));
                        if (holds) { HoldFirst(way, ended); }
                        if (error) { log.ErrorWithoutText(way); }
                    }
                }
                bool Holds() => setpoints.Last().North == 0 && setpoints.Last().East == 0;
                WayOut("fly follow operator stop", followStarted, () => !follow.Active, () => typeof(EmbeddedVideoPlayer)
                    .GetMethod("StopFlyFollow", Private).Invoke(player, new object[] { "test", false }));
                // A stop in the quiet start sends its one zero-velocity hold and no motion setpoint.
                long restarted = StartFollow(3);
                PumpUntil(() => Stopwatch.GetTimestamp() - restarted > Stopwatch.Frequency / 2, 2, () => "0.5 s of follow");
                WayOut("fly follow stop in the quiet start", restarted, () => !follow.Active, () => typeof(EmbeddedVideoPlayer)
                    .GetMethod("StopFlyFollow", Private).Invoke(player, new object[] { "test", false }));
                var inQuiet = setpoints.Where(value => value.Ticks > restarted).ToList();
                Check(inQuiet.Count <= 1 && inQuiet.All(value => value.North == 0 && value.East == 0),
                    "A stop in the quiet start sent a motion setpoint: " + string.Join("; ", inQuiet.Select(value =>
                    value.North + " N " + value.East + " E")) + "; " + follow.Status);
                restarted = StartFollow();
                QuietStart(restarted, () => follow.Status);
                WayOut("fly follow pilot mode change", restarted, () => !follow.Active, () => peer.Heartbeat(5));
                peer.Heartbeat(4);
                PumpUntil(() => peer.Latest(MAVLink.MAVLINK_MSG_ID.HEARTBEAT)
                    .ToStructure<MAVLink.mavlink_heartbeat_t>().custom_mode == 4, 3, () => "GUIDED in Mission Planner");
                restarted = StartFollow();
                QuietStart(restarted, () => follow.Status);
                WayOut("fly follow joystick stop", restarted, () => !follow.Active,
                    () => EmbeddedVideoPlayer.RunInputAction(NomadActions.StopFollowing, null));
                PumpUntil(Holds, 3, () => "the hold of the joystick stop");
                Check(!player.IsTracking, "The joystick stop left gimbal tracking on");
                // Fly to here 30 m north: stop, a fault, arrival and the end of the video.
                long GoTo()
                {
                    PumpUntil(() => player.GoToRefusal() == null, 3, () => "fly to here ready: " + player.GoToRefusal());
                    string refused = player.StartGoTo(45 + 30 / 111132.0, 0);
                    Check(refused == null, "Fly to here did not start: " + refused);
                    long started = Stopwatch.GetTimestamp();
                    QuietStart(started, () => goToController.Status);
                    long moving = Stopwatch.GetTimestamp();
                    PumpUntil(() => Stopwatch.GetTimestamp() - moving > Stopwatch.Frequency / 2, 2, () => "0.5 s of go-to");
                    Check(goToController.Active, "Fly to here ended early: " + goToController.Status);
                    return started;
                }
                // A newer Video page must not hide the page that flies the aircraft.
                using (new EmbeddedVideoPlayer(new VideoInputProfile { Name = "Second", Url = "udp://@:5601" }, true,
                    CancellationToken.None, () => new FakeVideoPipeline(), peer.Config, createTracker: (token, mode) => new FakeVisualTracker()))
                {
                    WayOut("fly to here joystick stop", GoTo(), () => !goToController.Active,
                        () => EmbeddedVideoPlayer.RunInputAction(NomadActions.StopFollowing, null));
                    PumpUntil(Holds, 3, () => "the hold of the joystick stop");
                }
                // The fault of the fly follow fault case: a map in the same frame whose cells are gone.
                var emptied = new ObstacleMemory();
                var epochField = typeof(ObstacleMemory).GetField("_epoch", Private);
                long faultStarted = GoTo();
                epochField.SetValue(emptied, epochField.GetValue(map));
                typeof(ObstacleMemory).GetField("_cells", Private).SetValue(emptied, null);
                WayOut("fly to here fault", faultStarted, () => !goToController.Active, () => follow.Map = emptied,
                    holds: true, error: true);
                Check(goToController.Status.StartsWith("GO TO stopped: fault", StringComparison.Ordinal),
                    "The go-to did not stop on the fault: " + goToController.Status);
                follow.Map = map;
                WayOut("fly to here arrival", GoTo(), () => !goToController.Active, () => latitude = 45 + 30 / 111132.0,
                    holds: true);
                Check(goToController.Status.StartsWith("GO TO: arrived", StringComparison.Ordinal),
                    "The go-to did not arrive: " + goToController.Status);
                // Without video there are no updates, so the last setpoint must be a hold.
                latitude = 45; PumpUntil(() => player.GoToSummary(45 + 30 / 111132.0, 0)?.StartsWith("30 m") == true, 3, () => "the return to the start");
                GoTo(); Check(!Holds(), "The aircraft did not move before the video stopped");
                EmbeddedVideoPlayer.RunInputAction("nomad:play", false);
                PumpUntil(() => !goToController.Active && Holds(), 3, () => "a hold after the video stopped: " + goToController.Status);
                var transfer = Task.Run(PixelRoundTrips);
                PumpUntil(() => transfer.IsCompleted, 30, () => "the pixel round trips");
                probe.Stop(); camera.Stop();
                string report = LatencyReport(steps, camera, probe, measured, finished, clock.Elapsed) +
                    WireRates(setpoints.Select(value => value.Ticks), obstacles, measured, finished) +
                    "Planner authority (obstacle messages while NOMAD commanded; first batch after it ended, limit " +
                    LatencyResumeLimitMs + " ms):\n" + string.Concat(ways.Select(way => "  " + way.Way.PadRight(52) +
                    way.During + " messages, " + way.Resume.ToString("F1") + " ms\n")) +
                    "Quiet start, last obstacle point to first setpoint (ms): " +
                    string.Join(", ", quiets.Select(value => value.ToString("F0"))) + "\n" +
                    "Obstacle memory: " + map.Scans + " scans since the last Clear, " + map.TurningScans + " turning\n" +
                    transfer.GetAwaiter().GetResult();
                Console.Write(report);
                string path = Environment.GetEnvironmentVariable("NOMAD_LATENCY_REPORT");
                if (!string.IsNullOrEmpty(path)) { File.WriteAllText(path, report); }
                // About 2 times the p95 measured on an idle machine on 2026-12-11 (point 143-145 ms, setpoint 267-268 ms;
                // before the changes 611-672 ms and 700-738 ms): CI runners and loaded machines are slower.
                var point = steps.Select(s => (s.ObstacleWire - s.Start) * 1000.0 / Stopwatch.Frequency).ToList();
                var command = steps.Select(s => (s.SetpointWire - s.Start) * 1000.0 / Stopwatch.Frequency).ToList();
                Check(Percentile(point, .95) <= LatencyPointLimitMs && Percentile(command, .95) <= LatencySetpointLimitMs,
                    "Obstacle pipeline latency regressed: p95 to the obstacle point " +
                    Percentile(point, .95).ToString("F1") + " ms (limit " + LatencyPointLimitMs + "), to the changed " +
                    "setpoint " + Percentile(command, .95).ToString("F1") + " ms (limit " + LatencySetpointLimitMs +
                    "). The report above has the stages.");
                foreach (var way in ways)
                {
                    Check(way.During == 0 && way.Resume <= LatencyResumeLimitMs, way.Way + ": " + way.During +
                        " obstacle messages while NOMAD commanded, first batch " + way.Resume.ToString("F0") +
                        " ms after it ended (limit " + LatencyResumeLimitMs + " ms)");
                }
            }
        }
        finally { probe?.Stop(); camera.Stop(); }
    }

    // One image call to the fixture worker and back, with no inference (fixture tracker): the pixel copies and IPC that
    // each depth frame pays on top of the model.
    private static string PixelRoundTrips()
    {
        var text = new StringBuilder("Pixel round trip to the worker (fixture tracker, no inference, ms):\n");
        using (var tracker = new MediaWorkerTracker(CancellationToken.None, VisualTrackingMode.Object, false))
        {
            foreach (var size in new[] { new Size(64, 48), new Size(LatencyWidth, LatencyHeight), new Size(1920, 1080) })
            using (var image = new Bitmap(size.Width, size.Height, PixelFormat.Format32bppArgb))
            {
                tracker.Initialize(image, new RectangleF(8, 8, 16, 16), CancellationToken.None);
                var times = new List<double>();
                for (int call = 0; call < 45; call++)
                {
                    var clock = Stopwatch.StartNew();
                    tracker.Update(image, CancellationToken.None);
                    if (call >= 5) { times.Add(clock.Elapsed.TotalMilliseconds); }
                }
                text.AppendLine("  " + (size.Width + "x" + size.Height).PadRight(52) + Stats(times));
            }
        }
        return text.ToString();
    }

    // Depth, map and follow ages count from capture: receipt less the profile's camera delay. With 250 ms, the scan
    // time is 250 ms before receipt; with 600 ms, a frame still scans; with 2100 ms, every depth frame is older than
    // 2 s, and fly follow holds.
    private static void CaptureTimeGates(EmbeddedVideoPlayer player, TargetFollowController follow, FieldInfo lastDepth,
        Action<Func<bool>, double, Func<string>> pumpUntil)
    {
        var input = GetField<VideoInputProfile>(player, "_input");
        VideoDepthSample Applied() => (VideoDepthSample)lastDepth.GetValue(player);
        // The next depth frame. The UI thread of this test sends the gimbal reports, so a computer that stops it for 0.5 s
        // also stops the reports, and NOMAD correctly refuses the frames of that time. The UI gets only the newest depth
        // frame, and at most two older ones are in the lanes: more than 3 refused frames are a fault of NOMAD.
        void NextFrame(string name)
        {
            for (int missing = 0; ;)
            {
                var before = Applied();
                pumpUntil(() => !ReferenceEquals(Applied(), before), 2, () => name);
                string refusal = GetField<string>(player, "_depthRefusal");
                if (refusal?.StartsWith("no gimbal attitude report", StringComparison.Ordinal) != true) { return; }
                Check(++missing <= 3, name + ": " + missing + " depth frames without a gimbal report: " + refusal);
            }
        }
        try
        {
            input.CameraDelayEstimateMs = 250;
            var before = Applied();
            pumpUntil(() => !ReferenceEquals(Applied(), before), 2, () => "a depth frame with a 250 ms camera delay");
            NextFrame("a second depth frame");
            long expected = Applied().ReceivedTicks - Stopwatch.Frequency / 4;
            Check(GetField<string>(player, "_depthRefusal") == null && Math.Abs(follow.ObstacleTicks - expected) <= 1,
                "The scan time must be the receipt less the 250 ms camera delay: off by " +
                (follow.ObstacleTicks - expected) + " ticks; " + GetField<string>(player, "_depthRefusal"));
            // A frame captured 0.6 s ago still scans with its own pose (CPU depth frames are that old).
            input.CameraDelayEstimateMs = 600;
            before = Applied();
            pumpUntil(() => !ReferenceEquals(Applied(), before), 2, () => "a depth frame with a 600 ms camera delay");
            NextFrame("a second 600 ms depth frame");
            Check(GetField<string>(player, "_depthRefusal") == null,
                "A frame captured 0.6 s ago was not scanned: " + GetField<string>(player, "_depthRefusal"));
            // Older than DepthAliveSeconds (2 s): no scan, and fly follow holds.
            input.CameraDelayEstimateMs = 2100;
            before = Applied();
            pumpUntil(() => !ReferenceEquals(Applied(), before), 2, () => "a depth frame with a 2100 ms camera delay");
            Check(GetField<string>(player, "_depthRefusal") == "depth frame is stale",
                "A frame captured more than 2 s ago was scanned: " + GetField<string>(player, "_depthRefusal"));
            pumpUntil(() => follow.Status.StartsWith("Follow holding: no fresh obstacle scan (depth frame is stale)",
                StringComparison.Ordinal), 2, () => "fly follow to hold without a fresh scan: " + follow.Status);
        }
        finally { input.CameraDelayEstimateMs = 0; }
    }

    // BGRA pixels whose cells average exactly to grey = 20 + (disparity - 0.1) * 2000, an affine map that the scan
    // ignores. The rounding remainder spreads one grey level over part of the cell. pooled: the fixture model's grid.
    private static byte[] LatencyPixels(float[] disparity, out float[] pooled)
    {
        int cellWidth = LatencyWidth / DepthColumns, cellHeight = LatencyHeight / DepthRows;
        int area = cellWidth * cellHeight;
        var pixels = new byte[LatencyWidth * LatencyHeight * 4];
        pooled = new float[disparity.Length];
        for (int cell = 0; cell < disparity.Length; cell++)
        {
            int total = (int)Math.Round((20 + (disparity[cell] - .1) * 2000) * area);
            pooled[cell] = (float)(total / (255.0 * area));
            for (int index = 0; index < area; index++)
            {
                int x = cell % DepthColumns * cellWidth + index % cellWidth;
                int y = cell / DepthColumns * cellHeight + index / cellWidth;
                int at = (y * LatencyWidth + x) * 4;
                pixels[at] = pixels[at + 1] = pixels[at + 2] = (byte)(total / area + (index < total % area ? 1 : 0));
                pixels[at + 3] = 255;
            }
        }
        return pixels;
    }

    // A camera behind GStreamer's appsink with max-buffers=1 and drop: a 30 Hz thread replaces the one waiting
    // frame (newest wins), and ReadFrame stamps a frame when it pulls it, as GStreamerVideoPipeline does.
    private sealed class SyntheticCamera : IVideoPipeline
    {
        private readonly object _gate = new object();
        private readonly Thread _producer;
        private volatile bool _stopping, _disposed;
        private Bitmap _waiting;
        private long _waitingTicks;
        private bool _waitingPole;
        internal volatile byte[] Ground, PoleImage;
        internal volatile bool Pole;
        // Enqueue time of the first frame after Pole was set or cleared.
        internal long FirstPoleTicks, FirstClearTicks;
        // Pull time -> enqueue time and whether the frame had the pole.
        internal readonly ConcurrentDictionary<long, (long Enqueued, bool Pole)> Pulled =
            new ConcurrentDictionary<long, (long, bool)>();
        // Producer thread only; read after Stop.
        internal readonly List<long> Enqueued = new List<long>();
        internal int Dropped;

        internal SyntheticCamera(byte[] ground)
        {
            Ground = ground;
            _producer = new Thread(Produce) { IsBackground = true, Name = "Synthetic camera" };
            _producer.Start();
        }

        private void Produce()
        {
            long period = Stopwatch.Frequency / LatencyFps, next = Stopwatch.GetTimestamp();
            bool painted = false;
            while (!_stopping)
            {
                long wait = next - Stopwatch.GetTimestamp();
                // Sleep(1) can take a 15.6 ms timer quantum: sleep only while that cannot pass the frame time.
                if (wait > Stopwatch.Frequency / 50) { Thread.Sleep(1); continue; }
                if (wait > 0) { Thread.Yield(); continue; }
                next = Math.Max(next + period, Stopwatch.GetTimestamp());
                bool pole = Pole;
                byte[] pixels = pole ? PoleImage : Ground;
                var image = new Bitmap(LatencyWidth, LatencyHeight, PixelFormat.Format32bppArgb);
                var bits = image.LockBits(new Rectangle(0, 0, LatencyWidth, LatencyHeight), ImageLockMode.WriteOnly,
                    PixelFormat.Format32bppArgb);
                try { Marshal.Copy(pixels, 0, bits.Scan0, pixels.Length); }
                finally { image.UnlockBits(bits); }
                long ticks = Stopwatch.GetTimestamp();
                if (pole && !painted) { Interlocked.Exchange(ref FirstPoleTicks, ticks); }
                if (!pole && painted) { Interlocked.Exchange(ref FirstClearTicks, ticks); }
                painted = pole;
                Enqueued.Add(ticks);
                lock (_gate)
                {
                    if (_disposed) { image.Dispose(); continue; }
                    if (_waiting != null) { _waiting.Dispose(); Dropped++; }
                    _waiting = image; _waitingTicks = ticks; _waitingPole = pole;
                    Monitor.PulseAll(_gate);
                }
            }
        }

        public void Start(string pipeline, CancellationToken cancellation) { }

        public Bitmap ReadFrame(CancellationToken cancellation, out long receivedTicks, out DateTime receivedUtc)
        {
            lock (_gate)
            {
                while (_waiting == null) { cancellation.ThrowIfCancellationRequested(); Monitor.Wait(_gate, 50); }
                var image = _waiting; _waiting = null;
                receivedTicks = Stopwatch.GetTimestamp(); receivedUtc = DateTime.UtcNow;
                Pulled[receivedTicks] = (_waitingTicks, _waitingPole);
                return image;
            }
        }

        internal void Stop()
        {
            _stopping = true;
            Check(_producer.Join(2000), "The synthetic camera did not stop");
        }

        public void Dispose() { lock (_gate) { _disposed = true; _waiting?.Dispose(); _waiting = null; } }
    }

    // Watches product fields from its own thread every 0.1 ms (Thread.Yield, no 15.6 ms sleep quantum): when a depth
    // result is published and applied, each UI timer tick, and the fly follow send queue.
    private sealed class LatencyProbe
    {
        private readonly TargetFollowController _follow;
        private readonly EmbeddedVideoPlayer _player;
        private readonly VideoSession _session;
        private readonly FieldInfo _ready = typeof(VideoSession).GetField("_pendingDepth", Private);
        private readonly FieldInfo _applied = typeof(EmbeddedVideoPlayer).GetField("_lastDepth", Private);
        private readonly FieldInfo _tick = typeof(EmbeddedVideoPlayer).GetField("_lastFrameTickTicks", Private);
        private readonly Thread _thread;
        private volatile bool _stopping;
        // Frame pull time -> first time seen.
        internal readonly ConcurrentDictionary<long, long> Ready = new ConcurrentDictionary<long, long>();
        internal readonly ConcurrentDictionary<long, long> Applied = new ConcurrentDictionary<long, long>();
        // Probe thread only; read after Stop.
        internal readonly List<long> UiTicks = new List<long>();
        internal int MostSends;
        internal long Polls, BusyPolls;

        internal LatencyProbe(EmbeddedVideoPlayer player, VideoSession session, TargetFollowController follow)
        {
            _player = player; _session = session; _follow = follow;
            _thread = new Thread(Run) { IsBackground = true, Name = "Latency probe" };
            _thread.Start();
        }

        private void Run()
        {
            VideoDepthSample lastReady = null, lastApplied = null;
            long lastTick = 0, next = Stopwatch.GetTimestamp();
            while (!_stopping)
            {
                if (Stopwatch.GetTimestamp() < next) { Thread.Yield(); continue; }
                next = Stopwatch.GetTimestamp() + Stopwatch.Frequency / 10000;
                var ready = (VideoDepthSample)_ready.GetValue(_session);
                var applied = (VideoDepthSample)_applied.GetValue(_player);
                long tick = (long)_tick.GetValue(_player), now = Stopwatch.GetTimestamp();
                // Publication is the sample's own stamp: a fast UI pass can take it before this poll sees it.
                if (ready != null && !ReferenceEquals(ready, lastReady))
                { lastReady = ready; Ready.TryAdd(ready.ReceivedTicks, ready.PublishedTicks); }
                if (applied != null && !ReferenceEquals(applied, lastApplied))
                {
                    lastApplied = applied; Applied.TryAdd(applied.ReceivedTicks, now);
                    Ready.TryAdd(applied.ReceivedTicks, applied.PublishedTicks);
                }
                if (tick != lastTick) { lastTick = tick; UiTicks.Add(tick); }
                int sends = _follow.PendingSends;
                MostSends = Math.Max(MostSends, sends);
                Polls++;
                if (sends > 0) { BusyPolls++; }
            }
        }

        internal void Stop()
        {
            _stopping = true;
            Check(_thread.Join(2000), "The latency probe did not stop");
        }
    }

    private static string LatencyReport(List<LatencyStep> steps, SyntheticCamera camera, LatencyProbe probe,
        long measured, long finished, TimeSpan elapsed)
    {
        double Ms(long ticks) => ticks * 1000.0 / Stopwatch.Frequency;
        double Since(long start, long ticks) => ticks == 0 ? double.NaN : Ms(ticks - start);
        // Earliest stamp of a pole frame enqueued at or after start (and within 5 s).
        long FirstPole(IEnumerable<KeyValuePair<long, long>> stamps, long start) => stamps
            .Where(pair => camera.Pulled.TryGetValue(pair.Key, out var frame) && frame.Pole &&
                frame.Enqueued >= start && frame.Enqueued - start < 5 * Stopwatch.Frequency)
            .Select(pair => pair.Value).DefaultIfEmpty(0).Min();
        var pulls = camera.Pulled.Select(pair => new KeyValuePair<long, long>(pair.Key, pair.Key)).ToList();
        // The UI applies the confirming depth sample and sends in one call: its apply time (probe) is the confirmation.
        long Confirmed(LatencyStep s) => s.ConfirmSample != null &&
            probe.Applied.TryGetValue(s.ConfirmSample.ReceivedTicks, out long applied) ? applied : 0;
        long ConfirmFrame(LatencyStep s) => s.ConfirmSample != null &&
            camera.Pulled.TryGetValue(s.ConfirmSample.ReceivedTicks, out var frame) ? frame.Enqueued : 0;
        // Batch time_boot_ms minus the confirming tick's send time (both Stopwatch milliseconds of this process).
        double BatchOffset(LatencyStep s) => s.ObstacleWire == 0 ? double.NaN :
            (int)(s.ObstacleBatch - (uint)(s.ConfirmSend * 1000 / Stopwatch.Frequency));
        var text = new StringBuilder();
        void Line(string name, IEnumerable<double> values) => text.AppendLine("  " + name.PadRight(52) + Stats(values));

        text.AppendLine("NOMAD obstacle pipeline latency");
        text.AppendLine("Date: " + DateTime.Now.ToString("yyyy-MM-dd HH:mm") + "; logical processors: " +
            Environment.ProcessorCount + "; steps: " + steps.Count + "; case time: " +
            elapsed.TotalSeconds.ToString("F1") + " s");
        text.AppendLine("t0 = enqueue time of the first camera frame with the pole. " +
            "Wire = time the loopback peer decoded the message.");
        text.AppendLine("Not measured: exposure, encoding, network and decoding before the appsink; the real depth " +
            "model (the fixture model is mean cell brightness); ArduPilot's response; other Mission Planner UI load. " +
            "The UI loop, the probe and the camera thread spin with Thread.Yield; this process keeps the default " +
            "Windows timer resolution.");
        text.AppendLine();
        text.AppendLine("Step response from t0 (ms):");
        Line("t0 -> first obstacle point (fly follow off)", steps.Select(s => Since(s.Start, s.ObstacleWire)));
        Line("t0 -> first changed setpoint (fly follow on)", steps.Select(s => Since(s.Start, s.SetpointWire)));
        text.AppendLine("Step stages from t0 (ms):");
        Line("first pole frame pulled", steps.Select(s => Since(s.Start, FirstPole(pulls, s.Start))));
        Line("first pole depth result published (_pendingDepth)", steps.Select(s =>
            Since(s.Start, FirstPole(probe.Ready, s.Start))));
        Line("first pole depth result applied on UI (_lastDepth)", steps.Select(s =>
            Since(s.Start, FirstPole(probe.Applied, s.Start))));
        Line("obstacle confirmed in the map (confirming scan)", steps.Select(s => Since(s.Start, Confirmed(s))));
        Line("confirmed -> obstacle point on the wire", steps.Select(s => Since(Confirmed(s), s.ObstacleWire)));
        Line("confirmed -> changed setpoint on the wire", steps.Select(s => Since(Confirmed(s), s.SetpointWire)));

        text.AppendLine("Per depth sample after follow started (ms):");
        var hops = probe.Applied.Where(pair => pair.Key >= measured && pair.Key <= finished &&
                camera.Pulled.ContainsKey(pair.Key))
            .Select(pair => (Pull: pair.Key, Enqueued: camera.Pulled[pair.Key].Enqueued, Applied: pair.Value,
                Ready: probe.Ready.TryGetValue(pair.Key, out long ready) ? ready : 0)).ToList();
        Line("enqueue -> pull (appsink wait)", hops.Select(h => Ms(h.Pull - h.Enqueued)));
        Line("pull -> result published (lane, IPC, fixture model)", hops.Where(h => h.Ready != 0)
            .Select(h => Ms(h.Ready - h.Pull)));
        Line("published -> applied on UI (timer wait)", hops.Where(h => h.Ready != 0)
            .Select(h => Ms(h.Applied - h.Ready)));
        Line("enqueue -> applied on UI", hops.Select(h => Ms(h.Applied - h.Enqueued)));
        text.AppendLine("  samples whose publication the probe missed: " + hops.Count(h => h.Ready == 0) + " of " +
            hops.Count + "; applied per second: " + (hops.Count / Math.Max(1e-9, Ms(hops.Select(h => h.Applied)
            .DefaultIfEmpty(measured).Max() - measured) / 1000)).ToString("F1"));
        var ticks = probe.UiTicks.Where(tick => tick >= measured && tick <= finished).ToList();
        Line("UI timer tick gap (33 ms interval)", ticks.Skip(1).Select((tick, index) => Ms(tick - ticks[index])));
        var frames = camera.Enqueued.Where(tick => tick >= measured && tick <= finished).ToList();
        Line("camera frame period (" + LatencyFps + " Hz target)", frames.Skip(1).Select((tick, index) => Ms(tick - frames[index])));
        text.AppendLine("  camera frames replaced before a pull (whole run): " + camera.Dropped);
        text.Append(FloorTable(
            frames.Skip(1).Select((tick, index) => Ms(tick - frames[index])).ToList(),
            hops.Select(h => Ms(h.Pull - h.Enqueued)).ToList(),
            hops.Where(h => h.Ready != 0).Select(h => Ms(h.Ready - h.Pull)).ToList(),
            hops.Where(h => h.Ready != 0).Select(h => Ms(h.Applied - h.Ready)).ToList(),
            steps.Select(s => Since(Confirmed(s), s.ObstacleWire)).ToList(),
            steps.Select(s => Since(Confirmed(s), s.SetpointWire)).ToList(),
            steps.Select(s => Since(s.Start, s.ObstacleWire)).ToList(),
            steps.Select(s => Since(s.Start, s.SetpointWire)).ToList(),
            steps.Select(s => Since(s.Start, FirstPole(probe.Applied, s.Start))).ToList()));

        text.AppendLine("Data age at send (wire minus enqueue of the depth frame that confirmed the obstacle, ms):");
        // The batch comes from the confirming UI tick when its time is 0-15 ms after that tick's send time (map
        // integration runs between them); any other tick sends 30 ms or more away.
        var exact = steps.Where(s => ConfirmFrame(s) != 0 && BatchOffset(s) >= 0 && BatchOffset(s) <= 15).ToList();
        Line("obstacle point", exact.Select(s => Ms(s.ObstacleWire - ConfirmFrame(s))));
        text.AppendLine("  attributed to the confirming tick (batch 0-15 ms after its send): " + exact.Count + " of " +
            steps.Count(s => s.ObstacleWire != 0) + "; others are left out, not guessed");
        Line("changed setpoint (tracking frame is newer)", steps.Where(s => s.SetpointWire != 0 && ConfirmFrame(s) != 0)
            .Select(s => Ms(s.SetpointWire - ConfirmFrame(s))));
        text.AppendLine("Send queue (TargetFollowController.PendingSends, read every 0.1 ms):");
        text.AppendLine("  most posts queued or running: " + probe.MostSends + "; polls with a post pending: " +
            (100.0 * probe.BusyPolls / Math.Max(1, probe.Polls)).ToString("F1") + "%");
        text.AppendLine("Follow status at the first changed setpoint: " +
            steps.FirstOrDefault(s => s.Status != null)?.Status);
        text.AppendLine();
        text.AppendLine("step,obstacle_ms,setpoint_ms,pulled_ms,published_ms,applied_ms,confirmed_ms," +
            "confirm_frame_ms,batch_offset_ms");
        foreach (var s in steps)
        {
            text.AppendLine(string.Join(",", new[] { Since(s.Start, s.ObstacleWire), Since(s.Start, s.SetpointWire),
                Since(s.Start, FirstPole(pulls, s.Start)), Since(s.Start, FirstPole(probe.Ready, s.Start)),
                Since(s.Start, FirstPole(probe.Applied, s.Start)), Since(s.Start, Confirmed(s)),
                Since(s.Start, ConfirmFrame(s)), BatchOffset(s) }
                .Select(value => value.ToString("F1", System.Globalization.CultureInfo.InvariantCulture))
                .Prepend(steps.IndexOf(s).ToString())));
        }
        return text.ToString();
    }

    // The floor of the step response: each term is this run's p50, or the confirmation rule on this run's frame period.
    // The gap to the measured response is frame quantization and scheduling.
    private static string FloorTable(List<double> period, List<double> pull, List<double> lane, List<double> apply,
        List<double> pointWire, List<double> setpointWire, List<double> point, List<double> setpoint,
        List<double> single)
    {
        double P50(List<double> values) => Percentile(values, .5);
        double frame = P50(period);
        double span = Math.Max((ObstacleMemory.ConfirmScans - 1) * frame, ObstacleMemory.MinimumSpanSeconds * 1000);
        double common = span + P50(pull) + P50(lane) + P50(apply);
        var text = new StringBuilder("Floor of the step response (each term this run's p50, ms):\n");
        void Row(string name, double value, string note = "") =>
            text.AppendLine("  " + name.PadRight(52) + value.ToString("F1").PadLeft(7) + note);
        Row("confirmation: " + ObstacleMemory.ConfirmScans + " scans, first to last >= " +
            (ObstacleMemory.MinimumSpanSeconds * 1000).ToString("F0") + " ms", span,
            "  (frame period " + frame.ToString("F1") + " ms)");
        Row("enqueue -> pull", P50(pull));
        Row("pull -> published (lane, IPC, fixture model)", P50(lane));
        Row("published -> applied on UI", P50(apply));
        Row("confirmed -> obstacle point on the wire", P50(pointWire));
        Row("sum of floors, obstacle point", common + P50(pointWire), "  measured step response p50 " +
            P50(point).ToString("F1") + ", p95 " + Percentile(point, .95).ToString("F1"));
        Row("confirmed -> changed setpoint on the wire", P50(setpointWire));
        Row("sum of floors, changed setpoint", common + P50(setpointWire), "  measured step response p50 " +
            P50(setpoint).ToString("F1") + ", p95 " + Percentile(setpoint, .95).ToString("F1"));
        text.AppendLine("  The gap is frame quantization: frames " + frame.ToString("F1") + " ms apart put the confirming " +
            "frame at the span or one frame later, by jitter.");
        text.AppendLine("Not seen by this case (measured elsewhere, ms):");
        Row("before t0: wait for the next frame (half a period)", frame / 2, "  (this run)");
        text.AppendLine("  camera exposure, encoding, link, decoding: the profile's CameraDelayEstimateMs; not measured");
        Row("real depth model per scan in place of the fixture", 26.2, "  DirectML, 1920x1080 with IPC, p50; p95 " +
            "29.2 (\"native tracking latency under depth load\", 2026-12-11, RTX 3060 Laptop GPU)");
        Row("CPU depth model per scan", 616, "  1280x720 (vision gate, 2026-12-11): CPU scans reach the map, but " +
            "fly follow refuses that rate (case \"slow depth:\")");
        text.AppendLine("  ArduPilot's response to the point or the setpoint: not measured");
        Row("one unconfirmed scan (first pole result applied)", P50(single), "  p95 " +
            Percentile(single, .95).ToString("F1") + "; not used: it needs a measured false-hit rate");
        return text.ToString();
    }

    private static double Percentile(List<double> values, double share)
    {
        var sorted = values.Where(value => !double.IsNaN(value)).OrderBy(value => value).ToList();
        return sorted.Count == 0 ? double.NaN : sorted[Math.Max(0, (int)Math.Ceiling(sorted.Count * share) - 1)];
    }

    // Message rates on the wire after follow started: mean, and the most in any 1 s window.
    private static string WireRates(IEnumerable<long> setpoints, List<(long Ticks, uint Batch, int Bytes)> obstacles,
        long from, long to)
    {
        double seconds = (to - from) / (double)Stopwatch.Frequency;
        string Rate(List<long> ticks) => (ticks.Count / seconds).ToString("F1") + " per s, most in 1 s " +
            ticks.Select(start => ticks.Count(tick => tick >= start && tick - start < Stopwatch.Frequency))
                .DefaultIfEmpty(0).Max();
        var sent = obstacles.Where(message => message.Ticks >= from && message.Ticks <= to).ToList();
        var batches = sent.GroupBy(message => message.Batch).Select(batch => batch.Min(message => message.Ticks)).ToList();
        return "Wire after follow started (" + seconds.ToString("F1") + " s):\n" +
            "  setpoints: " + Rate(setpoints.Where(tick => tick >= from && tick <= to).ToList()) + "\n" +
            "  obstacle batches: " + Rate(batches) + "; messages " + sent.Count + ", bytes " +
            (sent.Sum(message => message.Bytes) / seconds).ToString("F0") + " per s, largest batch " +
            sent.GroupBy(message => message.Batch).Select(batch => batch.Count()).DefaultIfEmpty(0).Max() +
            " messages of " + sent.Select(message => message.Bytes).DefaultIfEmpty(0).Max() + " bytes\n";
    }

    private static string Stats(IEnumerable<double> values)
    {
        var sorted = values.Where(value => !double.IsNaN(value)).ToList();
        if (sorted.Count == 0) { return "no samples"; }
        return "p50 " + Percentile(sorted, .5).ToString("F1").PadLeft(7) + "  p95 " +
            Percentile(sorted, .95).ToString("F1").PadLeft(7) + "  max " + sorted.Max().ToString("F1").PadLeft(7) +
            "  (n=" + sorted.Count + ")";
    }
}
