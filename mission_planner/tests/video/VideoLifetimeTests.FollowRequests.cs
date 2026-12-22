// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Reflection;
using System.Threading;
using System.Threading.Tasks;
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

        internal FollowRig()
        {
            Player = NewPlayer(() => Pipeline = new FakeVideoPipeline(), () => Tracker = new FakeVisualTracker());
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

        internal void Until(Func<bool> done, string what) => FrameUntil(Peer, Player, Pipeline, done, what);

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
        internal void LoseTarget() { Tracker.Found = false; Frames(3); }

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
        { rig.Player.EnableDetection(false); rig.Player.EnableDetection(true); rig.LoseTarget(); });
        After("detector failed, then Detect", rig =>
        {
            rig.Detector.Fail = true; rig.Until(() => !rig.Session.DetectionEnabled, "the detector failure");
            rig.Detector.Fail = false; rig.Player.EnableDetection(true); rig.LoseTarget();
        });
        After("model changed", rig => { rig.Player.UpdateDetectionModel(""); rig.LoseTarget(); });
        After("page hidden and shown", rig => { rig.Form.Hide(); rig.Frames(2); rig.Form.Show(); });
        After("telemetry lost and back", rig =>
        {
            rig.Peer.StreamAttitude = false; rig.Peer.Pump(700); rig.Frames(2);
            rig.Peer.StreamAttitude = true; rig.Peer.Pump(300); rig.LoseTarget();
        });
        After("gimbal request not confirmed", rig => rig.Call("RetireTrackingRequest",
            GetField<long>(rig.Player, "_trackingRevision"), "Gimbal request not confirmed"));
        After("Auto follow on in a second window", rig =>
        {
            using (var other = rig.NewPlayer(() => new FakeVideoPipeline(), () => new FakeVisualTracker()))
            { other.SetAutoFollow(true); rig.Frames(2); rig.LoseTarget(); }
        });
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
            if (!viewFirst && !rig.Player.TrackingStatus.Contains("IdentityLost"))
            { faults.Add(name + ": the status hides the loss: " + rig.Player.TrackingStatus); }
        }
        Check(faults.Count == 0, "After a lost identity: " + string.Join("; ", faults));
    }

    private static void AirframeSweepEndsWithTheAircraft()
    {
        using (var rig = new FollowRig())
        {
            rig.Frames(1);
            var learner = new AirframeLearner();
            // No frame comes after this, so no depth model loads.
            SetField(rig.Player, "_learner", learner); SetField(rig.Session, "_depthEnabled", true);
            var sweep = (Task)typeof(EmbeddedVideoPlayer).GetMethod("SweepAsync", Private).Invoke(rig.Player,
                new object[] { learner, new List<(float Pitch, float Yaw)> { (-40, 0) } });
            rig.Peer.Until(() => rig.Peer.MountTargets > 1, "the learning sweep");
            OutputController.UpdateSettings(rig.Peer.Config);
            // One command can be on the wire at the change.
            rig.Peer.Pump(150);
            int moved = rig.Peer.MountTargets;
            rig.Peer.Pump(600);
            Check(rig.Peer.MountTargets == moved, "The airframe sweep moved the gimbal " + (rig.Peer.MountTargets - moved) +
                " times after an aircraft change");
            Check(sweep.IsCompleted, "The sweep did not end");
        }
    }
}
