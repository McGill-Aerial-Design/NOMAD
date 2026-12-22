// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Linq;
using System.Reflection;
using System.Threading;
using System.Windows.Forms;
using NOMAD.MissionPlanner;

// Two video windows with Depth on, and the obstacle points that a loopback aircraft received.
// ArduPilot keeps one distance for each 45 degree sector: a batch replaces the distances of the batch before it.
internal static partial class VideoLifetimeTests
{
    // A video window that plays, with Depth on. Its map holds three obstacle cells side by side, so a batch has three
    // points, all at about this distance north.
    private sealed class DepthWindow : IDisposable
    {
        internal const int BatchPoints = 3;
        internal readonly EmbeddedVideoPlayer Player;
        internal readonly double Metres;
        private readonly VideoSession _session;
        private readonly object _epoch = new object();

        internal DepthWindow(TrackingPeer peer, double metres)
        {
            Metres = metres;
            var input = new VideoInputProfile
            { Name = "Depth", Url = "udp://@:5600", TrackingCalibrated = true, HorizontalFovDeg = 90 };
            Player = new EmbeddedVideoPlayer(input, true, CancellationToken.None, () => new FakeVideoPipeline(), peer.Config,
                createTracker: (token, mode) => new FakeVisualTracker());
            _session = GetField<VideoSession>(Player, "_session");
            Player.StartStream();
            // Two windows with one address share one source, so only the first pipeline runs.
            Check(SpinWait.SpinUntil(() => _session.State == VideoState.Streaming, 10000), "The depth window does not play: " +
                _session.State);
            SetField(_session, "_depthEnabled", true);  // Without the depth model.
            var points = new[] { -.8, .2, 1.2 }.Select(east => new[] { metres + .2, east, 0.0 }).ToList();
            double now = Stopwatch.GetTimestamp() / (double)Stopwatch.Frequency;
            for (int scan = 0; scan < 3; scan++)
            { GetField<ObstacleMemory>(Player, "_map").Integrate(MapCamera(_epoch, 0), PointScan(points), now - .6 + scan * .2); }
            DepthFrame(true);
        }

        // A new video frame and depth frame. scans: the depth frame placed its points in the world.
        internal void DepthFrame(bool scans)
        {
            long now = Stopwatch.GetTimestamp();
            var motion = new VideoMotionSnapshot(_epoch, null, _ => true, MapCamera(_epoch, 0),
                body: new BodyAttitude(0, 0, 0), aircraft: new AircraftFix(_epoch, MapHomeLatitude, MapHomeLongitude, 10, 0));
            GetField<VideoFrame>(Player, "_displayedVideoFrame")?.Dispose();
            var frame = new VideoFrame(new Bitmap(64, 48), null, 1, _session.Generation, now, DateTime.UtcNow, "test",
                motion: motion);
            SetField(Player, "_displayedVideoFrame", frame);
            SetField(Player, "_displayFrame", frame.Image);
            DepthAge(0);
            if (scans) { SetField(Player, "_lastScanTicks", now); }
        }

        internal void DepthAge(double seconds) => SetField(Player, "_lastDepth", new VideoDepthSample(new float[1], null,
            new Size(64, 48), _session.Generation, Stopwatch.GetTimestamp() - (long)(seconds * Stopwatch.Frequency), null));

        // One pass of the video window, now. True when it sent a batch.
        internal bool Pass()
        {
            long before = GetField<long>(Player, "_lastObstacleSendTicks");
            typeof(EmbeddedVideoPlayer).GetMethod("SendObstaclesWhenDue", Private)
                .Invoke(Player, new object[] { null, false });
            return GetField<long>(Player, "_lastObstacleSendTicks") != before;
        }

        // This window sends now. No timer runs, so no other window can take the points first.
        internal void Own() => Check(SpinWait.SpinUntil(Pass, 5000), "The first window sent nothing");

        // Every batch of this window is on the link. Runs no timer.
        internal void Settle() => Check(SpinWait.SpinUntil(() =>
            GetField<TargetFollowController>(Player, "_flightFollow").PendingSends == 0, 5000), "A batch did not go out");

        internal void DepthOff() =>
            typeof(EmbeddedVideoPlayer).GetMethod("EnableDepth", Private).Invoke(Player, new object[] { false });

        internal string DepthTip
        {
            get
            {
                typeof(EmbeddedVideoPlayer).GetMethod("UpdateVisionStatus", Private).Invoke(Player, null);
                return (string)Player.VideoControls.DepthButton.ToolTip;
            }
        }

        internal string StatusLine => GetField<System.Windows.Controls.TextBlock>(Player, "_lblVisionStatus").Text;

        public void Dispose() => Player.Dispose();
    }

    // The aircraft and what it received: for each obstacle message its batch time and distance.
    private sealed class PointsPeer : IDisposable
    {
        internal readonly TrackingPeer Peer = new TrackingPeer();
        internal readonly FaultLink Link;
        internal readonly ConcurrentQueue<(uint Batch, double Metres)> Wire = new ConcurrentQueue<(uint, double)>();

        internal PointsPeer()
        {
            Link = new FaultLink(Peer.Connection.BaseStream);
            SetField(Peer.Connection, "_baseStream", Link.GetTransparentProxy());
            Peer.Observer = (packet, ticks) =>
            {
                if (packet.msgid != (uint)MAVLink.MAVLINK_MSG_ID.OBSTACLE_DISTANCE_3D) { return; }
                var point = packet.ToStructure<MAVLink.mavlink_obstacle_distance_3d_t>();
                Wire.Enqueue((point.time_boot_ms, Math.Sqrt(point.x * point.x + point.y * point.y)));
            };
        }

        // The messages in runs of one batch time, as ArduPilot reads them: a new time ends the batch before it.
        internal List<(int Points, double Metres)> Batches(int skip = 0)
        {
            var runs = new List<(int Points, double Metres)>();
            uint last = 0;
            foreach (var point in Wire.Skip(skip))
            {
                if (runs.Count == 0 || point.Batch != last) { runs.Add((0, double.MaxValue)); }
                last = point.Batch;
                runs[runs.Count - 1] = (runs.Last().Points + 1, Math.Min(runs.Last().Metres, point.Metres));
            }
            return runs;
        }

        // Runs the timers of the windows. Each live window gets new frames.
        internal void Run(int milliseconds, params DepthWindow[] live)
        {
            var clock = Stopwatch.StartNew();
            while (clock.ElapsedMilliseconds < milliseconds)
            { foreach (var window in live) { window.DepthFrame(true); } Peer.Pump(20); }
        }

        internal static string Show(IEnumerable<(int Points, double Metres)> batches) =>
            string.Join(", ", batches.Select(batch => batch.Points + " at " + batch.Metres.ToString("0") + " m"));

        public void Dispose() { Link.Stall = false; Link.Release.Set(); Peer.Dispose(); }
    }

    private static bool From(DepthWindow window, (int Points, double Metres) batch) =>
        batch.Points == DepthWindow.BatchPoints && Math.Abs(batch.Metres - window.Metres) < 1;

    private const string OtherWindowSends =
        "ArduPilot does not get this window's obstacles: another NOMAD window sends its own";
    private const string ThisWindowSends = "This window sends its obstacles to ArduPilot";

    private static void OneWindowSendsThePoints()
    {
        using (var aircraft = new PointsPeer())
        using (var near = new DepthWindow(aircraft.Peer, 4))
        {
            aircraft.Run(500, near);
            using (var far = new DepthWindow(aircraft.Peer, 12))
            {
                aircraft.Run(1500, near, far);
                var batches = aircraft.Batches();
                Check(batches.Count >= 5 && batches.All(batch => From(near, batch)),
                    "The first window must send all points: " + PointsPeer.Show(batches));
                Check(near.DepthTip.Contains(ThisWindowSends) && !near.DepthTip.Contains(OtherWindowSends) &&
                    !near.StatusLine.Contains(OtherWindowSends), "The sending window says: " + near.DepthTip);
                Check(far.DepthTip.Contains(OtherWindowSends) && !far.DepthTip.Contains(ThisWindowSends) &&
                    far.StatusLine.Contains(OtherWindowSends),
                    "The other window says: " + far.StatusLine + "\n" + far.DepthTip);
            }
        }
    }

    // The first window stops; the first pass of the second one after that sends its points. No timer runs between the
    // stop and that pass, so the check does not depend on the speed of the computer.
    private static void AnotherWindowTakesOver(string end, Action<DepthWindow> stop)
    {
        using (var aircraft = new PointsPeer())
        using (var near = new DepthWindow(aircraft.Peer, 4))
        {
            aircraft.Run(300, near);
            using (var far = new DepthWindow(aircraft.Peer, 12))
            {
                aircraft.Run(500, near, far);
                far.DepthFrame(true);
                Check(!far.Pass(), "The second window sent points while the first one was alive");
                near.Settle();
                stop(near);
                Check(far.Pass(), "The next frame of the second window sent nothing after " + end);
                aircraft.Peer.Until(() => aircraft.Batches().Any(batch => From(far, batch)), "the points of the second window");
                int sent = aircraft.Wire.Count;
                aircraft.Run(1000, far);
                var later = aircraft.Batches(sent);
                Check(later.Count >= 3 && later.All(batch => From(far, batch)),
                    "After " + end + " the second window must send all points: " + PointsPeer.Show(later));
                Check(aircraft.Batches().All(batch => batch.Points == DepthWindow.BatchPoints),
                    "A part of a batch reached the aircraft: " + PointsPeer.Show(aircraft.Batches()));
            }
        }
    }

    // The first window comes back; the second one keeps the points, so they do not change between two views.
    private static void TheOwnerKeepsThePoints()
    {
        using (var aircraft = new PointsPeer())
        using (var near = new DepthWindow(aircraft.Peer, 4))
        using (var far = new DepthWindow(aircraft.Peer, 12))
        {
            near.Own();
            aircraft.Run(300, near, far);
            near.Settle(); near.DepthAge(3); far.DepthFrame(true);
            Check(far.Pass(), "The second window did not take over");
            aircraft.Run(300, far, near);
            int sent = aircraft.Wire.Count;
            aircraft.Run(1000, near, far);
            // The first run can start inside a batch.
            var later = aircraft.Batches(sent).Skip(1).ToList();
            Check(later.Count >= 3 && later.All(batch => Math.Abs(batch.Metres - far.Metres) < 1),
                "The first window took the points back: " + PointsPeer.Show(later));
        }
    }

    // A window that sees a clear way sends no obstacle, but it does scan: it keeps the points.
    private static void AClearWindowKeepsThePoints()
    {
        using (var aircraft = new PointsPeer())
        using (var clear = new DepthWindow(aircraft.Peer, 4))
        using (var far = new DepthWindow(aircraft.Peer, 12))
        {
            GetField<ObstacleMemory>(clear.Player, "_map").Clear();
            clear.DepthFrame(true); far.DepthFrame(true);
            clear.Own(); clear.Settle();
            Check(!far.Pass() && !WaitedPass(far), "A window with a clear way lost the points");
        }
    }

    // NOMAD cannot place some depth frames in the world (no pose, no ground in view). Alone, such a window still sends,
    // so that the aircraft can arm. It must not keep the points from a window that can place its depth frames.
    private static void AWindowWithoutScansGivesWay()
    {
        using (var aircraft = new PointsPeer())
        using (var blind = new DepthWindow(aircraft.Peer, 4))
        {
            aircraft.Run(300, blind);
            SetField(blind.Player, "_lastScanTicks", Stopwatch.GetTimestamp() - 3 * Stopwatch.Frequency);
            blind.DepthFrame(false);
            Check(WaitedPass(blind), "A window without scans sent nothing when it was alone");
            using (var far = new DepthWindow(aircraft.Peer, 12))
            {
                blind.DepthFrame(false); blind.Settle();
                Check(far.Pass(), "A window without scans kept the points");
                blind.DepthFrame(true);
                Check(!WaitedPass(blind), "The first window took the points back");
            }
        }
    }

    // A pass when the send interval has passed; no timer runs in the wait.
    private static bool WaitedPass(DepthWindow window) { Thread.Sleep(250); return window.Pass(); }

    // The link stalls in the first message of a batch and the window closes. The next window has a pass in the stall and
    // then one after each frame: it must not send into the batch that waits.
    private static void ASwitchSendsWholeBatches()
    {
        for (int round = 0; round < 5; round++)
        {
            using (var aircraft = new PointsPeer())
            using (var near = new DepthWindow(aircraft.Peer, 4))
            using (var far = new DepthWindow(aircraft.Peer, 12))
            {
                near.Own();
                aircraft.Run(300, near);
                Thread.Sleep(250);
                int sent = aircraft.Wire.Count;
                near.DepthFrame(true); far.DepthFrame(true);
                aircraft.Link.Entered.Reset(); aircraft.Link.Stall = true;
                Check(near.Pass() && aircraft.Link.Entered.Wait(5000), "The batch did not reach the link");
                near.Dispose();
                Check(typeof(EmbeddedVideoPlayer).GetField("_pointsOwner", BindingFlags.Static | BindingFlags.NonPublic)
                    .GetValue(null) == null, "The closed window stays the owner, so it stays in memory");
                far.Pass();
                Thread.Sleep(100);
                aircraft.Link.Stall = false; aircraft.Link.Release.Set();
                aircraft.Peer.Until(() =>
                {
                    far.DepthFrame(true); far.Pass();
                    return aircraft.Wire.Count >= sent + 2 * DepthWindow.BatchPoints;
                }, "both batches");
                var batches = aircraft.Batches(sent);
                Check(From(near, batches[0]) && From(far, batches[1]),
                    "The switch cut a batch: " + PointsPeer.Show(batches));
            }
        }
    }

    // The operator closes the pop-out window: its video stops. The window that Mission Planner or a page change hides
    // keeps its video and its obstacle points.
    private static void AClosedPopOutStopsItsVideo()
    {
        var plugin = new NOMADPlugin();
        using (var peer = new TrackingPeer())
        using (var shutdown = new CancellationTokenSource())
        using (var loading = new ManualResetEventSlim())
        using (var loaded = new ManualResetEventSlim())
        {
            SetField(plugin, "_videoShutdown", shutdown);
            SetField(plugin, "_config", new NOMADConfig());  // No video input, so no real video source starts.
            var show = typeof(NOMADPlugin).GetMethod("ShowPopOutWindow", Private);
            show.Invoke(plugin, null);
            var form = GetField<Form>(plugin, "_popOutForm");
            var pipeline = new FakeVideoPipeline();
            peer.Config.VideoInputs.Add(new VideoInputProfile { Name = "Pop-out", Url = "udp://@:5600" });
            peer.Config.SelectedVideoInputName = "Pop-out";
            try
            {
                var screen = form.Controls.OfType<NOMADMainScreen>().Single();
                var view = new NOMADVideoView(peer.Config, shutdown.Token, () => pipeline);
                SetField(screen, "_videoView", view);
                var player = GetField<VideoInputPlayer>(view, "_videoHost").Player;
                var session = GetField<VideoSession>(player, "_session");
                // The tracker still loads when the window closes: the real one reads its files from the disk for
                // seconds, and a cancel does not stop that. The close must not wait for it.
                SetField(session, "_createTracker", (Func<CancellationToken, VisualTrackingMode, IVisualTracker>)
                    ((token, mode) => { loading.Set(); loaded.Wait(10000); return new FakeVisualTracker(); }));
                player.StartStream();
                Wait(pipeline.ReadEntered, "the source of the pop-out"); Wait(loading, "the load of the tracker");
                form.Hide(); Application.DoEvents();
                Check(session.IsActive, "A hide without a close stopped the video");
                show.Invoke(plugin, null);
                form.Close();
                Check(!session.Completion.IsCompleted, "The close waited for the load of the tracker");
                loaded.Set();
                Check(!form.IsDisposed && !form.Visible && !session.IsActive, "The closed pop-out still plays: disposed " +
                    form.IsDisposed + ", visible " + form.Visible + ", video " + session.State);
                show.Invoke(plugin, null);
                Check(form.Visible && ReferenceEquals(form, GetField<Form>(plugin, "_popOutForm")),
                    "The pop-out did not open again");
                WaitUi(() => session.Completion.IsCompleted, "the end of the video");
                pipeline.ReadEntered.Reset();
                player.StartStream();
                Wait(pipeline.ReadEntered, "the video after Play");
            }
            finally { loaded.Set(); form.Dispose(); }
        }
    }
}
