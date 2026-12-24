// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Reflection;
using System.Threading;
using System.Windows.Forms;
using NOMAD.MissionPlanner;

// The gimbal moves only for a request of the operator that is still valid.
internal static partial class VideoLifetimeTests
{
    // A Video page with an aircraft, one detection on each frame and a tracker that verifies each selection.
    private sealed class FollowRig : IDisposable
    {
        internal readonly TrackingPeer Peer = new TrackingPeer();
        internal readonly FakeDetector Detector = new FakeDetector();
        internal readonly Form Form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new Point(-2000, -2000), Size = new Size(800, 600) };
        internal readonly EmbeddedVideoPlayer Player;
        internal readonly VideoSession Session;
        internal volatile FakeVideoPipeline Pipeline;
        internal volatile FakeVisualTracker Tracker;
        // The session makes a tracker before the first selection, so this also changes the present one.
        private volatile bool _refuse;
        // Each refusal ends the tracker, and the next selection makes a new one.
        private int _trackers;
        internal int Trackers => Volatile.Read(ref _trackers);
        private static Exception Refusal => new SelectionRefusedException("no texture");
        internal void Refuse(bool refuse)
        {
            _refuse = refuse; var tracker = Tracker;
            if (tracker != null) { tracker.InitializeFault = refuse ? Refusal : null; }
        }

        internal FollowRig()
        {
            Player = NewPlayer(() => Pipeline = new FakeVideoPipeline(), () =>
            {
                Interlocked.Increment(ref _trackers);
                return Tracker = new FakeVisualTracker { InitializeFault = _refuse ? Refusal : null };
            });
            Session = GetField<VideoSession>(Player, "_session");
            Form.Controls.Add(WpfUi.Host(Player)); Form.Show();
            Play();
        }

        internal EmbeddedVideoPlayer NewPlayer(Func<IVideoPipeline> pipeline, Func<IVisualTracker> tracker) =>
            new EmbeddedVideoPlayer(new VideoInputProfile { Name = "Follow", Url = "udp://@:5600", TrackingCalibrated = true },
                true, CancellationToken.None, pipeline, Peer.Config, createDetector: (path, token) => Detector,
                createTracker: (token, mode) => tracker());

        internal void Play()
        {
            var before = Pipeline;
            Player.StartStream();
            WaitUi(() => !ReferenceEquals(Pipeline, before) && Pipeline.ReadEntered.IsSet, "follow source");
        }

        internal void Frames(int count)
        { for (int index = 0; index < count; index++) { Peer.Pump(5); PlayerVisionFrame(Player, Pipeline, Color.Red); } }

        internal void Until(Func<bool> done, string what)
        {
            try { FrameUntil(Peer, Player, Pipeline, done, what); }
            catch (InvalidOperationException error) { throw new InvalidOperationException(what + ": " + error.Message, error); }
        }

        internal void ShowDetection()
        {
            if (!Session.DetectionEnabled) { Player.EnableDetection(true); }
            Until(() => Player.DisplayedVideoFrame?.Detections.Count == 1, "a detection");
        }

        internal void AutoFollow()
        {
            ShowDetection();
            Player.SetAutoFollow(true);
            Until(() => Player.IsTracking, "Auto follow");
        }

        internal Point Middle(out Size viewport)
        {
            viewport = Player.DisplayedVideoFrame.Image.Size;
            return new Point(viewport.Width / 2, viewport.Height / 2);
        }

        internal void Call(string method, params object[] values) =>
            typeof(EmbeddedVideoPlayer).GetMethod(method, Private).Invoke(Player, values);

        // The usual loss: the target is gone, and nothing else changed.
        internal void LoseTarget() { Tracker.Found = false; Play(3); }

        // Auto follow can select the next target at once, from a frame that the tracker already had. So this does not wait for
        // a result of each frame.
        internal void Play(int frames)
        {
            for (int index = 0; index < frames; index++)
            { Pipeline.Frames.Add(SolidVideoImage(Color.Red)); Peer.Pump(40); Tick(Player); }
        }

        // While the tracker refuses each target, Auto follow selects again and again. A selection drops the frame that waits
        // for the screen, so one frame is not sufficient: the video must go on.
        internal void PlayUntil(Func<bool> done, string what)
        {
            for (int index = 0; index < 100 && !done(); index++) { Play(1); }
            Check(done(), "Timed out waiting for " + what + ": " + Player.TrackingStatus);
        }

        public void Dispose() { Player.Dispose(); Form.Dispose(); Peer.Dispose(); }
    }

    private static void FollowRequestsEnd()
    {
        var faults = new List<string>();
        // After "end", the video shows a detection again and the operator made no new request.
        void After(string name, Action<FollowRig> end, bool frames = true)
        {
            using (var rig = new FollowRig())
            {
                rig.AutoFollow();
                end(rig);
                if (frames) { rig.ShowDetection(); rig.Frames(10); }
                if (rig.Player.AutoFollow) { faults.Add(name + ": Auto follow is still on"); }
                if (rig.Player.IsTracking) { faults.Add(name + ": the gimbal follows a target again"); }
            }
        }
        After("video ended", rig =>
        {
            rig.Pipeline.Frames.Add(null); Wait(rig.Session.Completion, "the end of the stream");
            Tick(rig.Player); rig.Play();
        });
        After("view failed", rig =>
        {
            rig.Call("Guarded", new Action(() => throw new InvalidOperationException("injected view fault")));
            rig.Play();
        });
        After("media worker failed, then Detect", rig =>
        {
            typeof(VideoSession).GetMethod("OnMediaWorkerFailed", Private).Invoke(rig.Session, null);
            rig.Player.EnableDetection(true); Tick(rig.Player);
        }, frames: false);
        After("Detect off and on", rig =>
        { rig.Player.EnableDetection(false); rig.Player.EnableDetection(true); rig.Frames(3); rig.LoseTarget(); });
        After("detector failed, then Detect", rig =>
        {
            rig.Detector.Fail = true; rig.Until(() => !rig.Session.DetectionEnabled, "the detector failure");
            rig.Detector.Fail = false; rig.Player.EnableDetection(true); rig.Frames(3); rig.LoseTarget();
        });
        After("model changed", rig => { rig.Player.UpdateDetectionModel(""); rig.Frames(3); rig.LoseTarget(); });
        After("page hidden and shown", rig => { rig.Form.Hide(); rig.Frames(2); rig.Form.Show(); });
        After("telemetry lost and back", rig =>
        {
            rig.Peer.StreamAttitude = false;
            // The video goes on, so only the telemetry can end the tracking.
            for (var lost = Stopwatch.StartNew(); lost.ElapsedMilliseconds < 700;) { rig.Frames(1); }
            string cause = GetField<string>(rig.Player, "_trackingEnd") ?? "no cause";
            if (!cause.Contains("no new heading")) { faults.Add("telemetry lost: " + cause); }
            rig.Peer.StreamAttitude = true; rig.Peer.Pump(300); rig.LoseTarget();
        });
        After("gimbal request not confirmed", rig => rig.Call("RetireTrackingRequest",
            GetField<long>(rig.Player, "_trackingRevision"), "Gimbal request not confirmed", "test"));
        After("tracking started in a second window", rig =>
        { GimbalController.ClaimTracking(); rig.Frames(2); rig.LoseTarget(); });
        // A request that did not move the gimbal, for example in the simulation preview, does not stop this window.
        using (var rig = new FollowRig())
        {
            rig.AutoFollow();
            using (var other = rig.NewPlayer(() => new FakeVideoPipeline(), () => new FakeVisualTracker()))
            { other.SetAutoFollow(true); rig.Frames(3); }
            Check(rig.Player.AutoFollow && rig.Player.IsTracking, "Auto follow in a second window stops this one: " +
                rig.Player.TrackingStatus);
        }
        using (var rig = new FollowRig())
        {
            rig.ShowDetection(); rig.Player.SetAutoFollow(true);
            rig.Until(() => rig.Tracker != null && rig.Player.SelectedRegion.HasValue, "a target that is not verified");
            rig.Tracker.State = VisualTrackingState.Searching;
            if (rig.Player.IsTracking) { rig.Player.StopTracking(); rig.Player.SetAutoFollow(true); }
            rig.Player.SetAutoFollow(false);
            rig.Tracker.State = VisualTrackingState.Verified; rig.Frames(5);
            if (rig.Player.IsTracking) { faults.Add("Auto follow off before the target was verified: the gimbal starts"); }
        }
        using (var rig = new FollowRig())
        {
            rig.ShowDetection();
            var surface = GetField<VideoSurface>(rig.Player, "_surface");
            rig.Player.UpdateLayout();
            var middle = new Point(surface.Viewport.Width / 2, surface.Viewport.Height / 2);
            rig.Player.SelectionDown(surface, System.Windows.Input.MouseButton.Left, middle, 1);
            rig.Player.SelectionUp(surface, System.Windows.Input.MouseButton.Left, middle);
            rig.Player.StopTracking();
            rig.Call("SelectPendingClick");
            Check(rig.Player.SelectedRegion.HasValue, "The click before Stop selected nothing: " + rig.Player.TrackingStatus);
            rig.Frames(10);
            if (rig.Player.IsTracking) { faults.Add("Stop in the double-click time: the gimbal follows the click"); }
        }
        using (var rig = new FollowRig())
        {
            rig.ShowDetection();
            rig.Tracker.State = VisualTrackingState.Searching;
            Check(rig.Player.SelectTargetAt(rig.Middle(out var viewport), viewport), "The click on a detection selected nothing");
            rig.Frames(3);
            Check(rig.Player.SelectedRegion.HasValue && !rig.Player.RegionReady, "The target is not searching");
            SetField(rig.Player, "_selectionStartedTicks", Stopwatch.GetTimestamp() - 6 * Stopwatch.Frequency);
            rig.Frames(1);
            rig.Tracker.State = VisualTrackingState.Verified; rig.Frames(5);
            Check(rig.Player.RegionReady || rig.Player.IsTracking, "The target was not verified: " + rig.Player.TrackingStatus);
            if (rig.Player.IsTracking) { faults.Add("click 6 s ago: the gimbal starts now"); }
        }
        Check(faults.Count == 0, "An old request moves the gimbal. " + string.Join("; ", faults));
        // The usual loss does not end a request: the same class near the last position is selected again.
        using (var rig = new FollowRig())
        {
            rig.ShowDetection();
            Check(rig.Player.SelectTargetAt(rig.Middle(out var viewport), viewport), "The click on a detection selected nothing");
            rig.Until(() => rig.Player.IsTracking, "a clicked detection");
            rig.LoseTarget(); rig.Until(() => rig.Player.IsTracking, "the target after a usual loss");
        }
        // The view sees the end before the last sample, and the last result is already older than 0.5 s.
        using (var rig = new FollowRig())
        using (var release = new ManualResetEventSlim())
        {
            rig.AutoFollow();
            rig.Tracker.DisposeGate = release; rig.Tracker.Found = false;
            rig.Pipeline.Frames.Add(SolidVideoImage(Color.Red));
            Check(SpinWait.SpinUntil(() => !GetField<bool>(rig.Session, "_selectionActive"), 5000), "The target did not end");
            rig.Peer.Pump(600); Tick(rig.Player); release.Set();
            Check(rig.Player.AutoFollow, "A usual loss after a delay ends Auto follow: " + rig.Player.TrackingStatus);
            rig.Until(() => rig.Player.IsTracking, "the next target after a delay");
        }
        // A detection that the tracker cannot use is not the end of Auto follow.
        using (var rig = new FollowRig())
        {
            rig.ShowDetection(); rig.Refuse(true);
            int before = rig.Trackers;
            rig.Player.SetAutoFollow(true);
            rig.PlayUntil(() => rig.Trackers >= before + 2, "two refused detections");
            rig.Play(3);
            Check(rig.Player.AutoFollow, "A refused detection ends Auto follow");
            rig.Refuse(false); rig.PlayUntil(() => rig.Player.IsTracking, "a target after a refused one");
        }
    }

    private static void TargetNotFoundAgain()
    {
        // The tracker searches for longer than NOMAD remembers the target, and then it reports the end.
        using (var rig = new FollowRig())
        {
            rig.ShowDetection();
            Check(rig.Player.SelectTargetAt(rig.Middle(out var viewport), viewport), "The click on a detection selected nothing");
            rig.Until(() => rig.Player.IsTracking, "a clicked detection");
            int before = rig.Trackers;
            rig.Tracker.State = VisualTrackingState.Searching;
            for (var search = Stopwatch.StartNew(); search.ElapsedMilliseconds < 5500;) { rig.Play(1); }
            Check(rig.Trackers == before && rig.Player.SelectedRegion.HasValue, "NOMAD ended the search after a click");
            rig.LoseTarget();
            rig.PlayUntil(() => rig.Player.IsTracking && rig.Trackers > before, "the same class after a long search");
        }
        // NOMAD refused the gimbal for a click. The end of that target 3 s later is not a new request.
        using (var rig = new FollowRig())
        {
            rig.ShowDetection();
            rig.Tracker.State = VisualTrackingState.Searching;
            Check(rig.Player.SelectTargetAt(rig.Middle(out var viewport), viewport), "The click on a detection selected nothing");
            rig.Peer.StreamAttitude = false;
            for (var lost = Stopwatch.StartNew(); lost.ElapsedMilliseconds < 1500;) { rig.Play(1); }
            rig.Tracker.State = VisualTrackingState.Verified;
            rig.PlayUntil(() => rig.Player.RegionReady && !GetField<bool>(rig.Player, "_followWhenReady"), "a refused request");
            Check(!rig.Player.IsTracking, "The gimbal started without telemetry");
            rig.Peer.StreamAttitude = true;
            for (var wait = Stopwatch.StartNew(); wait.ElapsedMilliseconds < 3500;) { rig.Play(1); }
            Check(rig.Player.SelectedRegion.HasValue && !rig.Player.IsTracking, "The refused target: " + rig.Player.TrackingStatus);
            rig.LoseTarget(); rig.Play(15);
            Check(!rig.Player.IsTracking, "The gimbal starts for a request that NOMAD refused");
        }
        // The tracker searches without an end: Auto follow goes on after 5 s, and not before.
        using (var rig = new FollowRig())
        {
            rig.AutoFollow();
            int before = rig.Trackers;
            rig.Tracker.State = VisualTrackingState.Searching;
            for (var search = Stopwatch.StartNew(); search.ElapsedMilliseconds < 4000;) { rig.Play(1); }
            Check(rig.Trackers == before, "Auto follow left the target before 5 s");
            for (var search = Stopwatch.StartNew(); search.ElapsedMilliseconds < 4000 && rig.Trackers == before;) { rig.Play(1); }
            Check(rig.Player.AutoFollow && rig.Trackers > before, "Auto follow stays with a target that is gone: " + rig.Player.TrackingStatus);
            rig.PlayUntil(() => rig.Player.IsTracking, "the next target");
        }
    }

    private static void SlowAnalysis()
    {
        var pipeline = new FakeVideoPipeline();
        var detector = new FakeDetector();
        FakeVisualTracker visual = null;
        using (var player = new EmbeddedVideoPlayer(new VideoInputProfile { Name = "Slow", Url = OwnAddress() }, true,
            CancellationToken.None, () => pipeline, createDetector: (path, token) => detector,
            createTracker: (token, mode) => visual = new FakeVisualTracker()))
        {
            string Status() => GetField<System.Windows.Controls.TextBlock>(player, "_lblVisionStatus").Text;
            // 30 pictures each second. Returns the share of the shown pictures that have boxes.
            double Boxes(int frames)
            {
                int shown = 0, boxes = 0; long last = -1;
                for (int index = 0; index < frames; index++)
                {
                    pipeline.Frames.Add(SolidVideoImage(Color.Red));
                    for (var wait = Stopwatch.StartNew(); wait.ElapsedMilliseconds < 33; Thread.Sleep(5))
                    {
                        Tick(player);
                        var frame = player.DisplayedVideoFrame;
                        if (frame == null || frame.Sequence == last) { continue; }
                        last = frame.Sequence; shown++; boxes += frame.Detections.Count > 0 ? 1 : 0;
                    }
                }
                return boxes / (double)Math.Max(1, shown);
            }
            player.StartStream(); Wait(pipeline.ReadEntered, "slow analysis source");
            player.EnableDetection(true); Boxes(20);
            double share = Boxes(30);
            Check(share > .8 && !Status().Contains("too slow"), "A fast detector: boxes on " + share.ToString("P0") + ", " + Status());
            detector.DelayMs = 160; Boxes(20);
            Check(Status().Contains("too slow to show boxes"), "Nothing says why there are no boxes: " + Status());
            detector.DelayMs = 0; Boxes(10);
            Check(!Status().Contains("too slow"), "The detector is fast again, and the text says: " + Status());
            Check(player.SelectRegion(new RectangleF(20, 20, 20, 15)), "The selection was refused"); Boxes(5);
            visual.DelayMs = 130; Boxes(10);
            share = Boxes(30);
            Check(share > .8 && !Status().Contains("too slow"), "A slow tracker leaves boxes on " + share.ToString("P0") + " of the pictures");
        }
    }

    private static void LostIdentityNeedsTheOperator()
    {
        var faults = new List<string>();
        foreach (bool automatic in new[] { false, true })
        foreach (bool viewFirst in new[] { false, true })
        using (var rig = new FollowRig())
        using (var release = new ManualResetEventSlim())
        {
            if (automatic) { rig.AutoFollow(); }
            else
            {
                rig.ShowDetection();
                Check(rig.Player.SelectTargetAt(rig.Middle(out var viewport), viewport), "The click selected nothing");
                rig.Until(() => rig.Player.IsTracking, "a clicked detection");
            }
            string name = (automatic ? "Auto follow" : "click") + (viewFirst ? ", the view sees the end first" : "");
            if (viewFirst)
            {
                // The release of the tracker holds the sample back, and the view already sees that the target ended.
                rig.Tracker.DisposeGate = release;
                rig.Tracker.State = VisualTrackingState.IdentityLost;
                rig.Pipeline.Frames.Add(SolidVideoImage(Color.Red));
                Check(SpinWait.SpinUntil(() => !GetField<bool>(rig.Session, "_selectionActive"), 5000), "The target did not end");
                Tick(rig.Player); release.Set();
            }
            else { rig.Tracker.State = VisualTrackingState.IdentityLost; }
            rig.Frames(6);
            if (rig.Player.SelectedRegion.HasValue || rig.Player.IsTracking) { faults.Add(name + ": NOMAD selected a target"); }
            if (rig.Player.AutoFollow) { faults.Add(name + ": Auto follow is still on"); }
            if (!rig.Player.TrackingStatus.Contains("identity lost"))
            { faults.Add(name + ": the status hides the loss: " + rig.Player.TrackingStatus); }
        }
        Check(faults.Count == 0, "After a lost identity: " + string.Join("; ", faults));
    }
}
