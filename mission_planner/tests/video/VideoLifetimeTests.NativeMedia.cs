// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.Collections.Generic;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;
using NOMAD.MissionPlanner;

internal static partial class VideoLifetimeTests
{
    private static void NativeCpuTrackingLatency()
    {
        MediaWorkerHost.RequestStart();
        using (var texture = AreaSurfaceImage())
        foreach (var mode in new[] { VisualTrackingMode.Object, VisualTrackingMode.Area })
        using (var low = new Bitmap(640, 480))
        using (var image = new Bitmap(1920, 1440))
        using (var tracker = VisualTrackerFactory.Create(CancellationToken.None, mode))
        {
            var selection = mode == VisualTrackingMode.Object ? new RectangleF(200, 200, 144, 144) :
                new RectangleF(220, 170, 180, 140);
            using (var graphics = Graphics.FromImage(low))
            {
                graphics.Clear(Color.FromArgb(40, 40, 40));
                if (mode == VisualTrackingMode.Area) { graphics.DrawImageUnscaled(texture, 0, 0); }
                else { graphics.DrawImage(texture, selection, new RectangleF(0, 0, 144, 144), GraphicsUnit.Pixel); }
            }
            using (var graphics = Graphics.FromImage(image)) { graphics.DrawImage(low, 0, 0, image.Width, image.Height); }
            var selected = new RectangleF(selection.X * 3, selection.Y * 3, selection.Width * 3, selection.Height * 3);
            var aim = new PointF(selected.X + selected.Width / 2, selected.Y + selected.Height / 2);
            tracker.Initialize(image, selected, CancellationToken.None);
            var timings = new List<double>();
            for (int frame = 0; frame < 68; frame++)
            {
                var clock = Stopwatch.StartNew();
                var result = tracker.Update(image, CancellationToken.None);
                double milliseconds = clock.Elapsed.TotalMilliseconds;
                if (frame < 8) { continue; }
                Check(result.Found && Math.Abs(result.AimPoint.Value.X - aim.X) < 8 &&
                    Math.Abs(result.AimPoint.Value.Y - aim.Y) < 8,
                    "Real CPU worker lost the independently rendered " + mode + " target: " + result.Status);
                timings.Add(milliseconds);
            }
            timings.Sort(); double p95 = timings[(int)Math.Ceiling(timings.Count * .95) - 1];
            Console.WriteLine("  Native CPU " + mode + " 1920x1440, includes IPC: p50=" +
                timings[timings.Count / 2].ToString("F2") + " ms, p95=" + p95.ToString("F2") +
                " ms, max=" + timings.Last().ToString("F2") + " ms; 60/60 verified");
            Check(timings.Last() < 1000, "CPU tracking exceeded the native worker progress deadline");
        }
    }

    // Report only, opt-in (NOMAD_DEPTH_LOAD=1; about 1 minute): Object tracker update time in the production worker,
    // with IPC, at 30 updates a second while the real depth model runs on the same 1920x1080 view at 0, 5, 10, 15 and
    // 30 Hz (back to back when it is slower). The CPU tracker always; the GPU tracker with NOMAD_TEST_TAM_MODEL.
    private static void TrackingUnderDepthLoad()
    {
        if (Environment.GetEnvironmentVariable("NOMAD_DEPTH_LOAD") != "1")
        { Console.WriteLine("tracking under depth load: unavailable (set NOMAD_DEPTH_LOAD=1)"); return; }
        MediaWorkerHost.RequestStart();
        var cohorts = new List<bool> { false };
        if (!string.IsNullOrEmpty(Environment.GetEnvironmentVariable("NOMAD_TEST_TAM_MODEL"))) { cohorts.Add(true); }
        else { Console.WriteLine("  GPU tracker: unavailable (NOMAD_TEST_TAM_MODEL not set)"); }
        var selection = new RectangleF(200, 150, 144, 144);
        var selected = new RectangleF(selection.X * 3, selection.Y * 3, selection.Width * 3, selection.Height * 3);
        using (var texture = AreaSurfaceImage())
        using (var low = new Bitmap(640, 360))
        using (var view = new Bitmap(1920, 1080))
        {
            using (var graphics = Graphics.FromImage(low))
            {
                graphics.Clear(Color.FromArgb(40, 40, 40));
                graphics.DrawImage(texture, selection, new RectangleF(0, 0, 144, 144), GraphicsUnit.Pixel);
            }
            using (var graphics = Graphics.FromImage(view)) { graphics.DrawImage(low, 0, 0, view.Width, view.Height); }
            // Each call locks its own bitmap.
            using (var depthView = new Bitmap(view))
            using (var depth = new MediaWorkerDepth(view.Size, CancellationToken.None))
            {
                Console.WriteLine("  Depth alone, 1920x1080, back to back, with IPC: " + DepthAlone(depth, depthView));
                foreach (bool gpu in cohorts)
                using (var tracker = new MediaWorkerTracker(CancellationToken.None, VisualTrackingMode.Object, gpu))
                {
                    Console.WriteLine("  " + depth.Identity + "; tracker " + tracker.Provider);
                    tracker.Initialize(view, selected, CancellationToken.None);
                    foreach (int rate in new[] { 0, 5, 10, 15, 30 })
                    {
                        var estimates = new List<double>();
                        int stop = 0;
                        var load = rate == 0 ? Task.CompletedTask : Task.Run(() =>
                        {
                            long next = Stopwatch.GetTimestamp();
                            while (Volatile.Read(ref stop) == 0)
                            {
                                WaitUntil(next);
                                next = Math.Max(next + Stopwatch.Frequency / rate, Stopwatch.GetTimestamp());
                                var clock = Stopwatch.StartNew();
                                depth.Estimate(depthView, false, CancellationToken.None, out _);
                                lock (estimates) { estimates.Add(clock.Elapsed.TotalMilliseconds); }
                            }
                        });
                        var updates = new List<double>();
                        int found = 0;
                        long frame = Stopwatch.GetTimestamp(), started = frame;
                        for (int index = 0; index < 98; index++)
                        {
                            WaitUntil(frame);
                            frame += Stopwatch.Frequency / 30;
                            var clock = Stopwatch.StartNew();
                            var result = tracker.Update(view, CancellationToken.None);
                            if (index < 8) { continue; }
                            updates.Add(clock.Elapsed.TotalMilliseconds);
                            if (result.Found) { found++; }
                        }
                        double seconds = (Stopwatch.GetTimestamp() - started) / (double)Stopwatch.Frequency;
                        Volatile.Write(ref stop, 1);
                        Wait(load, "depth load at " + rate + " Hz");
                        Console.WriteLine("  " + (gpu ? "GPU" : "CPU") + " tracker, depth " + rate.ToString().PadLeft(2) +
                            " Hz: update " + Stats(updates) + ", found " + found + "/90; depth " + Stats(estimates) + ", " +
                            (estimates.Count / seconds).ToString("F1") + " per s");
                    }
                }
            }
        }
    }

    private static string DepthAlone(MediaWorkerDepth depth, Bitmap view)
    {
        var times = new List<double>();
        for (int index = 0; index < 45; index++)
        {
            var clock = Stopwatch.StartNew();
            depth.Estimate(view, false, CancellationToken.None, out _);
            if (index >= 5) { times.Add(clock.Elapsed.TotalMilliseconds); }
        }
        return Stats(times);
    }

    private static void WaitUntil(long ticks)
    {
        while (true)
        {
            long wait = ticks - Stopwatch.GetTimestamp();
            if (wait <= 0) { return; }
            if (wait > Stopwatch.Frequency / 50) { Thread.Sleep(1); } else { Thread.Yield(); }
        }
    }

    private static void NativeRtspDiscovery(bool skipOptions)
    {
        var listener = new TcpListener(IPAddress.Loopback, 0);
        listener.Start();
        try
        {
            int port = ((IPEndPoint)listener.LocalEndpoint).Port;
            var request = Task.Run(() =>
            {
                using (var client = listener.AcceptTcpClient())
                {
                    client.ReceiveTimeout = 3000;
                    using (var reader = new StreamReader(client.GetStream()))
                    { return reader.ReadLine(); }
                }
            });
            MediaWorkerHost.RequestStart();
            using (var session = new VideoSession(MediaWorkerPipeline.Create))
            {
                session.Start(VideoPipeline.Build(new VideoInputProfile
                {
                    Name = "Loopback receiver", Url = "rtsp://127.0.0.1:" + port + "/",
                    RtspTransport = "UDP", RtspSkipOptions = skipOptions,
                }));
                WaitMedia(() => request.IsCompleted || session.State == VideoState.Stopped,
                    "native RTSP discovery", 120000);
                Check(request.IsCompleted, "RTSP discovery stopped before reaching the receiver: " + session.Error);
                string first = request.GetAwaiter().GetResult();
                session.Stop();
                Wait(session.Completion, "native RTSP discovery cleanup");
                string method = skipOptions ? "DESCRIBE " : "OPTIONS ";
                Check(first?.StartsWith(method, StringComparison.Ordinal) == true,
                    "RTSP discovery did not honor the receiver's OPTIONS setting. Received: " + first);
            }
        }
        finally { listener.Stop(); }
    }

    private static void NativeMediaTransport()
    {
        MediaWorkerHost.RequestStart();
        using (var session = new VideoSession(MediaWorkerPipeline.Create))
        {
            const string pipeline = "videotestsrc is-live=true pattern=ball ! " +
                "video/x-raw,width=1920,height=1080,framerate=30/1 ! videoconvert ! " +
                "video/x-raw,format=BGRA ! appsink name=outsink sync=false";
            session.Start(pipeline);
            var startup = Stopwatch.StartNew(); long nextDiagnostic = 6000;
            WaitMedia(() =>
            {
                if (startup.ElapsedMilliseconds >= nextDiagnostic)
                { Console.WriteLine("  Native startup: " + session.State + ", " + MediaWorkerHost.DiagnosticStatus);
                  nextDiagnostic += 5000; }
                return session.State == VideoState.Streaming || session.State == VideoState.Stopped;
            }, "native synthetic media startup", 120000);
            Check(session.State == VideoState.Streaming, "Native synthetic media failed: " + session.Error);
            using (var first = NextVideoFrame(session))
            { Check(first.Image.Size == new Size(1920, 1080), "Native transport changed the frame dimensions"); }
            var clock = Stopwatch.StartNew();
            int frames = 0, ticks = 0; long previous = 0, last = 0, maximumGap = 0;
            using (var timer = new System.Windows.Forms.Timer { Interval = 15 })
            {
                timer.Tick += (sender, args) => ticks++;
                timer.Start();
                while (clock.ElapsedMilliseconds < 2200)
                {
                    using (var frame = session.TakeFrame())
                    {
                        if (frame != null)
                        {
                            Check(frame.Sequence > previous && frame.Fresh, "Native transport reordered or freshened old frames");
                            previous = frame.Sequence; frames++;
                            maximumGap = Math.Max(maximumGap, clock.ElapsedMilliseconds - last);
                            last = clock.ElapsedMilliseconds;
                        }
                    }
                    Application.DoEvents(); Thread.Sleep(2);
                }
                timer.Stop();
            }
            Check(frames >= 44 && maximumGap <= 250 && ticks >= 40,
                "Native 1080p transport missed responsiveness/cadence budget: frames=" + frames +
                ", gap=" + maximumGap + ", UI ticks=" + ticks);
            Console.WriteLine("  Native synthetic 1080p transport: " + (frames / clock.Elapsed.TotalSeconds).ToString("F1") +
                " FPS, maximum gap=" + maximumGap + " ms, UI ticks=" + ticks);
            if (!string.IsNullOrEmpty(Environment.GetEnvironmentVariable("NOMAD_TEST_TAM_MODEL")))
            {
                var loading = Task.Run(() => new MediaWorkerTracker(CancellationToken.None, VisualTrackingMode.Object, true));
                WaitMedia(() => loading.IsCompleted, "isolated GPU model load", 120000);
                using (var tracker = loading.GetAwaiter().GetResult())
                using (var frame = NextVideoFrame(session))
                {
                    Check(tracker.Provider?.Contains("NVIDIA") == true, "Worker GPU tracker did not select NVIDIA");
                    var request = Task.Run(() =>
                    {
                        tracker.Initialize(frame.Image, new RectangleF(700, 300, 240, 300), CancellationToken.None);
                        return tracker.Update(frame.Image, CancellationToken.None);
                    });
                    WaitMedia(() => request.IsCompleted, "isolated GPU prompt/update", 15000);
                    Check(Enum.IsDefined(typeof(VisualTrackingState), request.GetAwaiter().GetResult().State),
                        "GPU worker returned invalid tracking state");
                    Console.WriteLine("  Worker GPU native load/prompt/update: " + tracker.Provider +
                        "; this check does not establish scene accuracy");
                }
            }
            else { Console.WriteLine("SKIP: worker GPU model/prompt (NOMAD_TEST_TAM_MODEL not set)"); }
            session.Stop(); Wait(session.Completion, "native media cleanup");
        }
    }

    // The surface goes out of the picture at the right edge, in a video size that the tracker does not scale exactly.
    private static void NativeAreaAtTheEdge()
    {
        MediaWorkerHost.RequestStart();
        using (var texture = AreaSurfaceImage())
        using (var scene = new Bitmap(1280, 480))
        using (var tracker = VisualTrackerFactory.Create(CancellationToken.None, VisualTrackingMode.Area))
        {
            using (var graphics = Graphics.FromImage(scene))
            { graphics.Clear(Color.FromArgb(90, 105, 80)); graphics.DrawImageUnscaled(texture, 400, 0); }
            var frame = new Size(848, 480);
            var selection = new RectangleF(620, 170, 180, 140);
            int edge = 0, lost = 0; string error = null;
            for (int shift = -6; shift <= 126; shift += 3)
            using (var image = new Bitmap(frame.Width, frame.Height))
            {
                int move = Math.Max(0, shift);
                using (var graphics = Graphics.FromImage(image)) { graphics.DrawImageUnscaled(scene, move, 0); }
                if (shift == -6) { tracker.Initialize(image, selection, CancellationToken.None); }
                try
                {
                    var result = tracker.Update(image, CancellationToken.None);
                    if (!result.Found) { lost++; }
                    else if (result.Bounds.Value.Right >= frame.Width - .5f) { edge++; }
                }
                catch (InvalidDataException failure) { error = failure.Message + " Shift " + move + " px."; break; }
            }
            Check(error == null, "A good target at the edge was refused: " + error);
            // The tracker loses the target when much of it is outside. Only results at the edge show the rounding.
            Check(edge >= 5, "The case has too few results at the edge: " + edge + ", and " + lost + " not verified");
        }
    }

    // The object goes away, and two copies of it are at the same distance to its left and right.
    private static void NativeEqualObjects()
    {
        MediaWorkerHost.RequestStart();
        using (var texture = AreaSurfaceImage())
        using (var tracker = VisualTrackerFactory.Create(CancellationToken.None, VisualTrackingMode.Object))
        {
            VisualTrackingResult Update(bool two, bool first = false)
            {
                using (var image = new Bitmap(640, 480))
                {
                    using (var graphics = Graphics.FromImage(image))
                    {
                        graphics.Clear(Color.FromArgb(120, 125, 120));
                        var part = new RectangleF(100, 100, 24, 24);
                        foreach (int x in two ? new[] { 282, 318 } : new[] { 300 })
                        { graphics.DrawImage(texture, new RectangleF(x, 220, 24, 24), part, GraphicsUnit.Pixel); }
                    }
                    if (first) { tracker.Initialize(image, new RectangleF(300, 220, 24, 24), CancellationToken.None); }
                    return tracker.Update(image, CancellationToken.None);
                }
            }
            var result = Update(false, true);
            for (int index = 0; index < 10; index++) { result = Update(false); }
            Check(result.Found, "One object was not verified: " + result.Status);
            for (int index = 0; index < 10 && result.State != VisualTrackingState.IdentityLost; index++) { result = Update(true); }
            Check(result.State == VisualTrackingState.IdentityLost, "Two equal objects gave " + result.State + ": " + result.Status);
        }
    }
}
