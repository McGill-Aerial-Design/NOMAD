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
        private const string AirframeSweep = "Airframe sweep";
        private const string LearningGap = "learning the airframe mask; new obstacles are not added";
        private AirframeLearner _learner;
        // Frames captured from here on vote: the start of the current hold, or never while the gimbal moves.
        private long _learnFrom = long.MaxValue;
        // The heading pass that votes now (AirframeLearner.Pass); waiting for the turn between the two sweeps.
        private int _learnPass;
        private bool _learnTurnWait, _learnServo;
        // From the first command of a sweep until the end of its return.
        private bool _sweeping;
        // The connection and the gimbal profile of the first sweep: the second one must be for the same aircraft.
        private long _learnGeneration, _learnBinding;
        // A field, so that a test can hold the pause between two steps.
        private Func<int, Task> _sweepPause = Task.Delay;
        private string _learnView = "", _learnGap;

        // Starts or stops learning. NOMAD sweeps the gimbal slowly while the disarmed aircraft stands still, and every depth scan
        // taken while the gimbal holds still votes. The unmasked airframe would read as an obstacle, so the obstacle
        // memory takes no scans until learning stops.
        internal void ToggleAirframeLearning()
        {
            ValidateUiThread();
            if (_airframeDraft == null) { return; }
            if (_learner != null && !_learnTurnWait) { StopAirframeLearning(null); return; }
            if (_learner != null && (_learnGeneration != OutputController.Generation ||
                _learnBinding != GimbalController.BindingRevision))
            {
                StopAirframeLearning("Learning stopped: the aircraft, its connection or the saved settings changed after " +
                    "the first heading. A reconnect of the same aircraft also counts. Start again");
                return;
            }
            if (_sweeping)
            {
                VideoControls.AirframeHint.Text = "Wait: the last gimbal command of the sweep has not ended. Then click again.";
                return;
            }
            var frame = _displayedVideoFrame;
            var motion = frame?.Fresh == true && frame.Motion?.IsCurrent == true ? frame.Motion : null;
            // The sweep starts from the last angle that NOMAD sent, and goes back to it.
            string refusal = !GimbalController.TryWrittenTarget(out _, out _, out _, out string unknown) ? unknown :
                !_session.DepthEnabled ? "Turn on Depth before learning the airframe." :
                motion?.Orientation == null || motion.Body == null ? "Learning needs the aircraft attitude and the " +
                    "gimbal angle: connect the aircraft and use a gimbal that reports its angle, or command it from " +
                    "NOMAD." : motion.Armed ? "Learn the airframe on the ground: disarm the aircraft first." : null;
            if (refusal == null && _learnTurnWait && _learner.Pass(motion.Body.YawDegrees) != 1)
            {
                refusal = TurnHint + "\nTurn more: the heading is " + motion.Body.YawDegrees.ToString("0") +
                    "°; it must be " + AirframeLearner.TurnDegrees + "° or more from the first heading.";
            }
            if (refusal != null) { VideoControls.AirframeHint.Text = refusal; return; }
            var check = TryStartCheck(true, out refusal);
            if (check == null) { VideoControls.AirframeHint.Text = "Learning did not start: " + refusal; return; }
            CancelFollow();
            RetireTracking("Learning the airframe mask");
            if (_learnTurnWait) { _learnTurnWait = false; _learnPass = 1; }
            else { _learner = new AirframeLearner(); _learnPass = 0; }
            VideoControls.AirframeLearnButton.Content = "Stop learning";
            var targets = AirframeLearner.SweepTargets(_input, frame.Image.Size);
            UiAsync.Run(null, () => SweepAsync(_learner, targets, check), "Airframe learning");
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
        // turn; after the second the result shows. Each reason of the check (TryStartCheck), video or Depth off, or a
        // command that was not accepted stops learning.
        private async Task SweepAsync(AirframeLearner learner, List<(float Pitch, float Yaw)> targets,
            GimbalController.OperatorCheck check)
        {
            float pitch = check.Pitch, yaw = check.Yaw;
            if (_learnPass == 0)
            { _learnGeneration = OutputController.Generation; _learnBinding = GimbalController.BindingRevision; }
            string stop = null;
            // away: the gimbal is off its start angle. unsure: nobody knows if the last command moved it.
            bool away = false, unsure = false, ended = false;
            // Why NOMAD or Mission Planner refused a step.
            string refused = null;
            _sweeping = true;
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
                        var result = await SendWhenFreeAsync(check, pitch, yaw, () => SweepStop(learner, check, null));
                        ValidateUiThread();
                        if (result?.Submitted == true) { away = pitch != check.Pitch || yaw != check.Yaw; }
                        unsure = result?.Outcome == GimbalRequestOutcome.Unknown;
                        if (result?.Outcome == GimbalRequestOutcome.NotSent) { refused = result.Message; }
                        stop = SweepStop(learner, check, result);
                        if (stop == null) { await _sweepPause(SweepStepMilliseconds); }
                    }
                    if (stop == null) { stop = await HoldAsync(learner, check); }
                }
                if (_learner == learner && stop == null && _learnPass == 0) { AwaitTurn(); }
                else if (_learner == learner)
                { StopAirframeLearning(stop == null ? "Sweep finished" : "Sweep stopped: " + stop); }
                ended = true;
            }
            finally
            {
                // After a fault, the caller shows the error. The obstacle memory must take scans again.
                if (!ended && _learner == learner) { StopAirframeLearning("Sweep stopped after a fault"); }
                try
                {
                    string outside = check.Stopped;
                    if (outside != null)
                    { if (stop != null || away || unsure) { TellStopped(AirframeSweep, outside, "", away, unsure); } }
                    // After a refused step, NOMAD sends nothing more: the gimbal stays where it is.
                    else if (refused != null)
                    { if (away) { WarnGimbal(AirframeSweep + " return", AirframeSweep + NotBack, refused); } }
                    else if (away || unsure) { await ReturnGimbalAsync(AirframeSweep, check); }
                }
                finally { _sweeping = false; }
            }
        }

        private const int SweepStepMilliseconds = 100;
        private const double SweepHoldSeconds = 5;

        // Holds the gimbal until enough frames voted, so the sweep skips no view. After a telemetry gap the gimbal
        // pose comes back only after a full travel time. Returns why the sweep must stop, or null.
        private async Task<string> HoldAsync(AirframeLearner learner, GimbalController.OperatorCheck check)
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
                stop = SweepStop(learner, check, null);
                if (stop == null && waited.Elapsed.TotalSeconds > limit)
                { stop = "no usable video frames: " + (_learnGap ?? "Depth is slow"); }
            }
            _learnFrom = long.MaxValue;
            return stop;
        }

        private static float Toward(float from, float to, float step) =>
            Math.Abs(to - from) <= step ? to : from + Math.Sign(to - from) * step;

        // Why the sweep must stop now; null to go on.
        private string SweepStop(AirframeLearner learner, GimbalController.OperatorCheck check,
            GimbalRequestResult result)
        {
            LookAtPage();
            if (_learner != learner || IsDisposed) { return "learning stopped"; }
            string outside = check.Stopped;
            if (outside != null) { return outside; }
            if (_session.State != VideoState.Streaming || !_session.DepthEnabled) { return "video or Depth is off"; }
            if (result != null && !result.Submitted) { return "gimbal command " + result.Message; }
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
            if (motion.Armed) { return AircraftArmed; }  // The sweep stops itself.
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
