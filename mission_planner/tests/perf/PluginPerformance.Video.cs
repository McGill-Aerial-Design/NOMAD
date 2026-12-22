// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System;
using System.Diagnostics;
using System.Drawing;
using System.Linq;
using System.Runtime.CompilerServices;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;
using MissionPlanner;
using Newtonsoft.Json.Linq;
using NOMAD.MissionPlanner;

internal static partial class PluginPerformance
{
    // The Video page shows about 21 of 30 frames each second on the reference laptop. A frozen picture shows none.
    private const int InjectedMs = 200, MinimumShownFps = 15;
    private static readonly string[] Pages = { "Boundaries", "Controls", "Links", "Simulation", "Video" };

    // The production media worker with GStreamer's test source in place of the camera: decoded 1920x1080 BGRA frames at
    // 30 FPS. The network receive and the H.264 decode in front of the appsink are the only parts of the path left out.
    private sealed class SyntheticPipeline : IVideoPipeline
    {
        private const string Source = "videotestsrc is-live=true pattern=ball ! " +
            "video/x-raw,format=BGRA,width=1920,height=1080,framerate=30/1 ! " +
            "queue max-size-buffers=1 max-size-bytes=0 max-size-time=0 leaky=downstream ! appsink name=outsink sync=false";
        internal static long Frames;
        private readonly IVideoPipeline _worker = MediaWorkerPipeline.Create();
        public void Start(string pipeline, CancellationToken token) => _worker.Start(Source, token);
        public Bitmap ReadFrame(CancellationToken token, out long ticks, out DateTime utc)
        {
            var frame = _worker.ReadFrame(token, out ticks, out utc);
            Check(frame != null && frame.Width == 1920 && frame.Height == 1080, "The synthetic source is not 1920x1080");
            Interlocked.Increment(ref Frames);
            return frame;
        }
        public void Dispose() => _worker.Dispose();
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void MeasureWorker(JObject result)
    {
        MediaWorkerHost.RequestStart();
        MediaChannel channel = null;
        result["request_to_ready_ms"] = Time(() => channel = MediaWorkerHost.Open(CancellationToken.None));
        using (var pipeline = new SyntheticPipeline())
        {
            result["ready_to_first_1080p_frame_ms"] = Time(() =>
            {
                pipeline.Start("", CancellationToken.None);
                MediaPixels.Dispose(pipeline.ReadFrame(CancellationToken.None, out _, out _));
            });
        }
        MediaWorkerTracker tracker = null;
        result["object_tracker_load_ms"] = Time(() => tracker =
            new MediaWorkerTracker(CancellationToken.None, VisualTrackingMode.Object, false));
        tracker.Dispose(); channel.Dispose();
        // Part of every request_to_ready: with the files in place it hashes each of them again.
        result["of_ready_verify_files_ms"] = Time(() =>
            typeof(MediaWorkerHost).GetMethod("ExtractBundle", Hidden).Invoke(null, null));
        MediaWorkerHost.Shutdown();
        Check(MediaWorkerHost.ShutdownCompletion.Wait(10000), "The media worker did not stop");
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void MeasureStalls(JObject result) => RunScenario(180, async (scenario, beat) =>
    {
        beat.Phase("1080p30 video on the Video page");
        result["video"] = await scenario.VideoRate(Task.Delay(20000));
        foreach (string page in new[] { "Dashboard", "Video" })
        { beat.Phase("reopen " + page + " with video"); scenario.Click(page); await Task.Delay(2000); }
        beat.Phase("injected stall");
        Thread.Sleep(InjectedMs);
        await Task.Delay(500);
        beat.Stop();
        var injected = beat.Report("injected stall");
        double seen = (double)injected["gap_ms"]["max"];
        string stack = (string)injected["worst"].FirstOrDefault()?["stack"] ?? "";
        Check((int)injected["over_50_ms"] >= 1 && seen >= InjectedMs && seen < InjectedMs + 60 && stack.Contains("Sleep"),
            "The detector did not report the injected " + InjectedMs + " ms stall: " + injected);
        result["detector_check"] = new JObject { ["injected_ms"] = InjectedMs, ["reported_ms"] = seen, ["stack"] = stack };
        result["all_pages_and_video"] = beat.Report(name => name != "injected stall" && name != "idle window");
        result["phases"] = new JObject(beat.Phases.Where(name => name != "injected stall")
            .Select(name => new JProperty(name, beat.Report(name))));
        result["excluded"] = "The 1600x900 window is off-screen. Mission Planner's own pages, map and HUD paint are not in it.";
    });

    // The parent samples this process and its worker from outside until it sends a line.
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void RunSoak(JObject result) => RunScenario(MaxSoakMinutes * 60, async (scenario, beat) =>
    {
        beat.Phase("soak");
        var worker = (MediaWorkerHost.Worker)typeof(MediaWorkerHost).GetField("_current", Hidden).GetValue(null);
        Console.WriteLine("ready " + worker.Id);
        result["video"] = await scenario.VideoRate(Task.Run(() => Console.In.ReadLine()));
        beat.Stop();
        result["ui"] = beat.Report("soak");
    });

    private static void RunScenario(int seconds, Func<Scenario, Heartbeat, Task> measure)
    {
        Exception failure = null;
        using (var host = new FakeHost())
        using (var beat = new Heartbeat(seconds))
        {
            host.Window.BeginInvoke((Action)(async () =>
            {
                try
                {
                    var scenario = new Scenario(host, beat);
                    await scenario.OpenVideoPage();
                    await measure(scenario, beat);
                    await scenario.Close();
                }
                catch (Exception error) { failure = error; }
                finally { Application.ExitThread(); }
            }));
            Application.Run();
        }
        if (failure != null) { throw new InvalidOperationException("The UI scenario failed: " + failure, failure); }
    }

    // One operator session: start the plugin, open every NOMAD page once, and play the camera on the Video page.
    private sealed class Scenario
    {
        private readonly FakeHost _host;
        private readonly Heartbeat _beat;
        private readonly ManualResetEventSlim _sourceOwned = new ManualResetEventSlim();
        private NOMADPlugin _plugin;
        private NOMADMainScreen _screen;
        private EmbeddedVideoPlayer _player;
        private IVideoPipeline _source;
        private System.Threading.Timer _loop;
        private VideoFrame _lastShown;
        private long _shown;

        internal Scenario(FakeHost host, Heartbeat beat) { _host = host; _beat = beat; }

        private static T Get<T>(object owner, string field) => (T)owner.GetType().GetField(field, Hidden).GetValue(owner);

        internal void Click(string page) => Get<System.Windows.Controls.Button>(_screen, "_btn" + page)
            .RaiseEvent(new System.Windows.RoutedEventArgs(System.Windows.Controls.Primitives.ButtonBase.ClickEvent));

        internal async Task OpenVideoPage()
        {
            _beat.Phase("idle window");
            await Task.Delay(5000);
            // NOMAD's HUD, Dashboard and Video viewers of one camera share one receiver. This extra viewer creates it
            // first, so all of them get the synthetic source and none opens the configured port.
            var input = NOMADProfiles.Load().Selected.Config.SelectedVideoInput;
            _source = SharedVideoCapture.Create(VideoPipeline.ShareKey(input), () =>
            { _sourceOwned.Set(); return new SyntheticPipeline(); });
            var started = Task.Run(() => _source.Start(VideoPipeline.Build(input), CancellationToken.None));
            Check(_sourceOwned.Wait(5000), "The synthetic source did not start");

            _beat.Phase("Init and Loaded");
            _plugin = _host.CreatePlugin();
            Check(_plugin.Init() && _plugin.Loaded(), "The plugin did not start");
            _host.CheckStarted();
            // Without a session, the Simulation page does not start WSL to look for its tools.
            NOMADMainScreen.SetSimulationFactory(null);
            _loop = new System.Threading.Timer(_ => _plugin.Loop(), null, 1000, 1000);
            await Task.Delay(2000);

            _beat.Phase("open NOMAD (Dashboard)");
            typeof(NOMADPlugin).GetMethod("ShowMainScreen", Hidden).Invoke(_plugin, null);
            _screen = MainV2.View.current?.Control as NOMADMainScreen;
            Check(_screen != null, "Mission Planner's switcher did not show the NOMAD screen");
            await Task.Delay(3000);
            foreach (string page in Pages)
            {
                _beat.Phase("open " + page); Click(page);
                Check(Get<UserControl>(_screen, "_currentView").Visible, "The " + page + " page is not visible");
                await Task.Delay(3000);
            }
            await started;
            _player = Get<VideoInputPlayer>(Get<NOMADVideoView>(_screen, "_videoView"), "_videoHost").Player;
            _beat.OnBeat = CountShownFrame;
            _beat.Phase("start video");
            _player.StartStream();
            var clock = Stopwatch.StartNew();
            while (_shown == 0)
            {
                Check(clock.ElapsedMilliseconds < 30000, "No video on the Video page: " +
                    Get<VideoSession>(_player, "_session").Error);
                await Task.Delay(20);
            }
            await Task.Delay(3000);
        }

        private void CountShownFrame()
        {
            var frame = _player.DisplayedVideoFrame;
            if (frame != null && !ReferenceEquals(frame, _lastShown)) { _lastShown = frame; _shown++; }
        }

        internal async Task<JObject> VideoRate(Task until)
        {
            long shown = _shown, received = Interlocked.Read(ref SyntheticPipeline.Frames);
            double lowest = double.MaxValue;
            var clock = Stopwatch.StartNew();
            // In windows of 10 s, so that a long soak cannot hide a picture that freezes near its end.
            while (!until.IsCompleted)
            {
                long before = _shown;
                var window = Stopwatch.StartNew();
                await Task.WhenAny(until, Task.Delay(10000));
                if (window.Elapsed.TotalSeconds >= 5)
                { lowest = Math.Min(lowest, (_shown - before) / window.Elapsed.TotalSeconds); }
            }
            await until;
            double seconds = clock.Elapsed.TotalSeconds;
            double receivedRate = (Interlocked.Read(ref SyntheticPipeline.Frames) - received) / seconds;
            Check(receivedRate > 27, "The source gave only " + receivedRate.ToString("F1") + " of 30 FPS");
            double shownRate = (_shown - shown) / seconds;
            lowest = Math.Min(lowest, shownRate);
            Check(lowest >= MinimumShownFps, "The Video page showed only " + lowest.ToString("F1", Invariant) +
                " FPS for 10 s. The minimum is " + MinimumShownFps);
            return new JObject { ["seconds"] = Math.Round(seconds, 1), ["received_fps"] = Math.Round(receivedRate, 1),
                ["shown_fps"] = Math.Round(shownRate, 1), ["lowest_shown_fps"] = Math.Round(lowest, 1) };
        }

        internal async Task Close()
        {
            _loop.Dispose(); _plugin.Exit(); _source.Dispose();
            await MediaWorkerHost.ShutdownCompletion;
        }
    }
}
