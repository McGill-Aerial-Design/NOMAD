// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading.Tasks;

namespace NOMAD.MissionPlanner
{
    // Learns the airframe mask: sweeps the gimbal at two aircraft headings while AirframeLearner collects the votes.
    public partial class EmbeddedVideoPlayer
    {
        private const string LearningHint = "Learning: keep the aircraft still. NOMAD sweeps the gimbal at two " +
            "aircraft headings and keeps the directions that the airframe model marks at both.";
        private const string TurnHint = "First heading done. Turn the aircraft about 90° (60° or more), keep it " +
            "still, then click Continue. Save mask or Cancel stops learning.";
        private const string LearningGap = "learning the airframe mask; new obstacles are not added";
        private AirframeLearner _learner;
        // Frames captured from here on vote: the start of the current hold, or never while the gimbal moves.
        private long _learnFrom = long.MaxValue;
        // The heading pass that votes now (AirframeLearner.Pass); waiting for the turn between the two sweeps.
        private int _learnPass;
        private bool _learnTurnWait, _learnServo;
        private string _learnView = "", _learnGap;

        // Starts or stops learning. NOMAD sweeps the gimbal slowly while the disarmed aircraft stands still, and every depth scan
        // taken while the gimbal holds still votes. The unmasked airframe would read as an obstacle, so the obstacle
        // memory takes no scans until learning stops.
        internal void ToggleAirframeLearning()
        {
            ValidateUiThread();
            if (_airframeDraft == null) { return; }
            if (_learner != null && !_learnTurnWait) { StopAirframeLearning(null); return; }
            var frame = _displayedVideoFrame;
            var motion = frame?.Fresh == true && frame.Motion?.IsCurrent == true ? frame.Motion : null;
            string refusal = !_session.DepthEnabled ? "Turn on Depth before learning the airframe." :
                motion?.Orientation == null || motion.Body == null ? "Learning needs the aircraft attitude and the " +
                    "gimbal angle: connect the aircraft and use a gimbal that reports its angle, or command it from " +
                    "NOMAD." : motion.Armed ? "Learn the airframe on the ground: disarm the aircraft first." : null;
            if (refusal == null && _learnTurnWait && _learner.Pass(motion.Body.YawDegrees) != 1)
            {
                refusal = TurnHint + "\nTurn more: the heading is " + motion.Body.YawDegrees.ToString("0") +
                    "°; it must be " + AirframeLearner.TurnDegrees + "° or more from the first heading.";
            }
            if (refusal != null) { VideoControls.AirframeHint.Text = refusal; return; }
            RetireTracking("Learning the airframe mask");
            if (_learnTurnWait) { _learnTurnWait = false; _learnPass = 1; }
            else { _learner = new AirframeLearner(); _learnPass = 0; }
            VideoControls.AirframeLearnButton.Content = "Stop learning";
            _ = SweepAsync(_learner, AirframeLearner.SweepTargets(_input, frame.Image.Size));
        }

        // Between the sweeps: the operator turns the aircraft, then clicks Continue.
        private void AwaitTurn()
        {
            _learnTurnWait = true;
            VideoControls.AirframeLearnButton.Content = "Continue";
            VideoControls.AirframeHint.Text = TurnHint;
        }

        // The learned airframe joins the draft, for review: erase wrong cells, then Save mask.
        private void StopAirframeLearning(string note)
        {
            var learner = _learner;
            if (learner == null) { return; }
            _learner = null;
            _learnTurnWait = false;
            VideoControls.AirframeLearnButton.Content = "Learn automatically";
            var proposal = learner.Proposal();
            _airframeDraft?.Add(proposal);
            VideoControls.AirframeHint.Text = (note == null ? "" : note + ". ") + (proposal.IsEmpty
                ? "No airframe found at both headings (" + learner.Found(0) + " and " + learner.Found(1) +
                  " directions, none the same). Paint it by hand, or learn again."
                : "Learned airframe is shown in magenta. Check it at several gimbal angles, right-drag to erase " +
                  "wrong cells, then Save mask.");
            _surface.InvalidateVisual();
        }

        // One pass over the sweep targets at the profile's tracking rate (the rate that the gimbal pose model trusts),
        // holding at each target, then the gimbal goes back where it was. After the first pass NOMAD waits for the
        // turn; after the second the result shows. Manual gimbal input, video or Depth off, a refused command or
        // arming stops learning.
        private async Task SweepAsync(AirframeLearner learner, List<(float Pitch, float Yaw)> targets)
        {
            float startPitch = GimbalController.TargetPitchDeg, roll = GimbalController.TargetRollDeg;
            float startYaw = GimbalController.TargetYawDeg;
            float pitch = startPitch, yaw = startYaw;
            long manual = GimbalController.ManualRevision;
            _learnGeneration = OutputController.Generation;
            string stop = null;
            bool restore = true;
            try
            {
                for (int index = 0; index < targets.Count && stop == null; index++)
                {
                    var target = targets[index];
                    _learnView = "view " + (index + 1) + " of " + targets.Count + ", tilt " +
                        target.Pitch.ToString("0") + "°, yaw " + target.Yaw.ToString("0") + "°";
                    ShowLearning("gimbal moving");
                    while (stop == null && (pitch != target.Pitch || yaw != target.Yaw))
                    {
                        float step = _input.TrackingMaxRateDegSec * SweepStepMilliseconds / 1000f;
                        pitch = Toward(pitch, target.Pitch, step); yaw = Toward(yaw, target.Yaw, step);
                        long before = GimbalController.ManualRevision;
                        var result = await GimbalController.RequestScreenTargetAsync(pitch, roll, yaw);
                        ValidateUiThread();
                        // The sweep's own command adds at most one manual revision; anything more is operator input.
                        if (before == manual && GimbalController.ManualRevision - before <= 1)
                        { manual = GimbalController.ManualRevision; }
                        stop = SweepStop(learner, manual, result);
                        if (stop == null) { await Task.Delay(SweepStepMilliseconds); }
                    }
                    if (stop == null) { stop = await HoldAsync(learner, manual); }
                }
                // After manual input or a refused command, NOMAD leaves the gimbal where it is.
                restore = stop != "manual gimbal input" &&
                    stop?.StartsWith("gimbal command", StringComparison.Ordinal) != true;
                if (_learner == learner && stop == null && _learnPass == 0) { AwaitTurn(); }
                else if (_learner == learner)
                { StopAirframeLearning(stop == null ? "Sweep finished" : "Sweep stopped: " + stop); }
            }
            finally
            {
                if (restore && !IsDisposed && OutputController.Generation == _learnGeneration)
                { _ = GimbalController.RequestScreenTargetAsync(startPitch, roll, startYaw); }
            }
        }

        // The aircraft and connection that the operator started the sweep for.
        private long _learnGeneration;
        private const int SweepStepMilliseconds = 100;
        private const double SweepHoldSeconds = 5;

        // Holds the gimbal until enough frames voted, so the sweep skips no view. After a telemetry gap the gimbal
        // pose comes back only after a full travel time. Returns why the sweep must stop, or null.
        private async Task<string> HoldAsync(AirframeLearner learner, long manual)
        {
            string stop = null;
            int holds = learner.Holds;
            learner.BeginHold();
            _learnFrom = Stopwatch.GetTimestamp();
            double limit = VideoMotionHistory.DemandFollower.FullTravelSeconds(_input) + SweepHoldSeconds;
            var waited = Stopwatch.StartNew();
            while (stop == null && learner.Holds == holds)
            {
                await Task.Delay(50);
                ValidateUiThread();
                stop = SweepStop(learner, manual, null);
                if (stop == null && waited.Elapsed.TotalSeconds > limit)
                { stop = "no usable video frames: " + (_learnGap ?? "Depth is slow"); }
            }
            _learnFrom = long.MaxValue;
            return stop;
        }

        private static float Toward(float from, float to, float step) =>
            Math.Abs(to - from) <= step ? to : from + Math.Sign(to - from) * step;

        // Why the sweep must stop now; null to go on.
        private string SweepStop(AirframeLearner learner, long manual, GimbalRequestResult result)
        {
            if (_learner != learner || IsDisposed) { return "learning stopped"; }
            if (OutputController.Generation != _learnGeneration) { return "the aircraft or connection changed"; }
            if (result != null && !result.Submitted) { return "gimbal command " + result.Message; }
            if (GimbalController.ManualRevision != manual) { return "manual gimbal input"; }
            if (_session.State != VideoState.Streaming || !_session.DepthEnabled) { return "video or Depth is off"; }
            return null;
        }

        // Votes one unmasked depth grid into the learner; returns why it was not used, or null.
        private string LearnAirframe(VideoDepthSample depth, VideoMotionSnapshot motion)
        {
            var body = motion.Body;
            var camera = motion.Orientation;
            if (body == null || camera == null) { return "no aircraft attitude, or the gimbal is still moving"; }
            if (camera.CaptureTicks < _learnFrom) { return "gimbal moving"; }
            _learnServo = camera.Source?.Contains("servo") == true;
            if (depth.Airframe == null) { return "the airframe model is loading"; }
            if (motion.Armed) { StopAirframeLearning("Learning stopped: the aircraft armed"); return "armed"; }
            if (_learner.Pass(body.YawDegrees) != _learnPass)
            { return _learnPass == 0 ? "keep the aircraft heading" : "the aircraft turned back"; }
            _learner.Vote(new AirframeView(depth.ImageSize, _input, camera, body), depth.Airframe,
                MediaWorkerDepth.AirframeColumns, MediaWorkerDepth.AirframeRows, _learnPass);
            return null;
        }

        private void ShowLearning(string gap)
        {
            _learnGap = gap;
            if (_learner == null || _learnTurnWait) { return; }
            VideoControls.AirframeHint.Text = "Learning airframe: " + _learnView + " (heading " + (_learnPass + 1) +
                " of 2). Airframe directions found: " + _learner.Found(_learnPass) +
                (gap == null ? "" : "  · waiting: " + gap) + "\n" + LearningHint + (_learnServo ? " The gimbal angle " +
                "is the commanded angle (servo mount): NOMAD cannot see a stuck gimbal. Watch that it moves." : "");
        }
    }
}
