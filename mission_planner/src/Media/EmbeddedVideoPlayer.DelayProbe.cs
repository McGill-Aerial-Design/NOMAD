// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using System.Threading;
using System.Threading.Tasks;

namespace NOMAD.MissionPlanner
{
    // Camera delay check: tilts the gimbal in small steps and gives each picture and each gimbal report to
    // CameraDelayProbe, which finds the delay between them.
    public partial class EmbeddedVideoPlayer
    {
        private const double SettleTimeoutSeconds = 10, ChangeTimeoutSeconds = 3;
        private const string DelayCheck = "Camera delay check";
        private const string FlightActive = "a NOMAD flight command is active", PageHidden = "the Video page is hidden";
        private const string AircraftArmed = "the aircraft is armed";
        private const string DisarmUnknown = "NOMAD does not know if the aircraft is disarmed";
        private const string NotBack = ": the gimbal did not go back";
        // How long a command of the sweep or of a return waits for a busy link. A field, so that a test does not depend on
        // the speed of the computer.
        private double _busySeconds = 2;
        // The picture of the movement before a trial can arrive this late, or the gimbal can still move slowly. As the first
        // change, it would give a delay that has nothing to do with the command. A field for the tests, as above.
        private double _earlierPictureSeconds = ChangeTimeoutSeconds;
        private bool _measuringDelay;
        // The video of the running check, and whether it ended.
        private long _delayVideo, _delaySequence;
        private bool _delayVideoLost, _delayStopped;

        internal bool MeasuringDelay => _measuringDelay;

        // Starts a gimbal movement of NOMAD: the camera delay check or the airframe sweep. Both stop for the same reasons:
        // those of OperatorCheck (aircraft, connection, profile, other gimbal input), a flight command and a page that is
        // left. onGround: also for an aircraft that is not known to be disarmed. Returns null with the reason when the
        // movement cannot start.
        private GimbalController.OperatorCheck TryStartCheck(bool onGround, out string refusal)
        {
            // Before the first look: what happens after this line stops the movement.
            long flights = FlightCommand.Starts, page = Interlocked.Read(ref _pageLeft);
            var aircraft = onGround ? OutputController.CaptureTarget(_aircraft) : null;
            string Outside() => FlightCommand.Commanding || flights != FlightCommand.Starts ? FlightActive :
                page != Interlocked.Read(ref _pageLeft) ? PageHidden : onGround ? NotDisarmed(aircraft) : null;
            LookAtPage();
            refusal = Outside();
            return refusal == null ? GimbalController.OperatorCheck.TryStart(Outside, out refusal) : null;
        }

        // Any thread. Null when the newest heartbeat of the present aircraft says that it is disarmed. After a lost downlink,
        // an old heartbeat says nothing: the pilot can arm by radio.
        private static string NotDisarmed(OutputController.NativeTarget aircraft)
        {
            var heartbeat = aircraft?.IsCurrent == true ? aircraft.Connection.MAVlist[aircraft.System, aircraft.Component]?
                .getPacketLast((uint)MAVLink.MAVLINK_MSG_ID.HEARTBEAT) : null;
            if (heartbeat == null || heartbeat.rxtime.Kind != DateTimeKind.Utc) { return DisarmUnknown; }
            double age = (DateTime.UtcNow - heartbeat.rxtime).TotalSeconds;
            if (age < 0 || age > 3.5) { return DisarmUnknown; }
            return (heartbeat.ToStructure<MAVLink.mavlink_heartbeat_t>().base_mode &
                (byte)MAVLink.MAV_MODE_FLAG.SAFETY_ARMED) != 0 ? AircraftArmed : null;
        }

        // The operator ends the check; the gimbal then goes back.
        internal void StopCameraDelayCheck() { ValidateUiThread(); _delayStopped = true; }

        // Returns the delay, or null after showing why the check stopped.
        internal async Task<CameraDelay> MeasureCameraDelayAsync()
        {
            ValidateUiThread();
            if (_measuringDelay) { return null; }
            if (_session.State != VideoState.Streaming || _displayedVideoFrame?.Fresh != true)
            { SetTrackingStatus("Play live video before measuring camera delay"); return null; }
            var check = TryStartCheck(false, out string refusal);
            if (check == null) { SetTrackingStatus("Camera delay not measured: " + refusal); return null; }
            CancelFollow();
            RetireTracking("Measuring camera delay");
            _measuringDelay = true; _delayVideo = _session.Generation; _delayVideoLost = _delayStopped = false;
            // away: the gimbal is, or can be, off its start angle. unsure: nobody knows if the last command moved it.
            // told: the operator knows that it does not go back.
            bool away = false, unsure = false, told = false;
            CameraDelay Stop(string reason)
            {
                string outside = check.Stopped;
                if (outside != null)
                {
                    reason = outside; told = true;
                    TellStopped(DelayCheck, outside, "The camera delay did not change. ", away, unsure);
                }
                else if (_delayStopped) { reason = "you stopped it"; }
                else if (_delayVideoLost) { reason = "no live video"; }
                SetTrackingStatus("Camera delay check stopped: " + reason);
                return null;
            }
            float moved = CameraDelayProbe.StepTarget(check.Pitch, _input.PitchMinDeg, _input.PitchMaxDeg);
            var probe = new CameraDelayProbe(acknowledged: _input.ServoGimbalAxes.Count > 0);
            try
            {
                for (int step = 0; step < CameraDelayProbe.Steps; step++)
                {
                    SetTrackingStatus("Measuring camera delay, step " + (step + 1) + " of " + CameraDelayProbe.Steps +
                        "; keep the scene still");
                    var before = await StillSceneAsync(check, probe);
                    if (before == null || check.Stopped != null) { return Stop(CameraDelayProbe.Moving); }
                    var aircraft = OutputController.CaptureTarget(_aircraft);
                    if (aircraft == null || !AutopilotClock.TryLeft(aircraft, Stopwatch.GetTimestamp(), out _))
                    { return Stop(VideoMotionHistory.NoClock); }
                    if (!probe.HasReport) { return Stop(CameraDelayProbe.NoReport); }
                    float target = step % 2 == 0 ? moved : check.Pitch;
                    // After a lost acknowledgement or a fault, the gimbal can be at the old or at the new angle.
                    bool wasAway = away; away = true;
                    LookAtPage();
                    long sent = Stopwatch.GetTimestamp();
                    var sending = check.SendAsync(target, check.Roll, check.Yaw);
                    // The pictures count also while Mission Planner waits for the acknowledgement.
                    var after = await MovedSceneAsync(check, probe, before, sent, sending);
                    var result = await sending;
                    ValidateUiThread();
                    unsure = result.Outcome == GimbalRequestOutcome.Unknown;
                    if (result.Submitted) { away = target != check.Pitch; }
                    else if (!unsure) { away = wasAway; }
                    if (!result.Submitted) { return Stop(result.Message); }
                    // Another input can also change the scene, so its picture does not count.
                    if (after == null || check.Stopped != null)
                    {
                        return Stop(probe.FirstChange(before, sent) == null ? CameraDelayProbe.NoChange :
                            CameraDelayProbe.Moving);
                    }
                    long? acknowledged = null;
                    if (result.AcknowledgedTicks.HasValue)
                    {
                        if (!AutopilotClock.TryLeft(aircraft, result.AcknowledgedTicks.Value, out long left))
                        { return Stop(VideoMotionHistory.NoClock); }
                        acknowledged = left;
                    }
                    string bad = probe.Step(before, after, sent, acknowledged);
                    if (bad != null) { return Stop(bad); }
                }
                string why = probe.Result(out var delay);
                if (why != null) { return Stop(why); }
                // The two values together show a jump between two measurements.
                SetTrackingStatus("Camera delay measured: " + (delay.LessExact ? VideoInputProfile.ProbablyLess(delay.PoseMs) :
                    delay.PoseMs + " ms") + ". Before: " + _input.CameraDelayText);
                return delay;
            }
            finally
            {
                try { if (away && !told) { await ReturnGimbalAsync(DelayCheck, check); } }
                finally { _measuringDelay = false; }
            }
        }

        // Sends one target of a movement. While Mission Planner or a different gimbal command is busy, it tries again for a
        // time. stop: why nothing more may go out, or null; it runs directly before each try. Returns null when it gave a
        // reason before the first one.
        private async Task<GimbalRequestResult> SendWhenFreeAsync(GimbalController.OperatorCheck check, float pitch,
            float yaw, Func<string> stop)
        {
            GimbalRequestResult result = null;
            var clock = Stopwatch.StartNew();
            while (stop() == null)
            {
                result = await check.SendAsync(pitch, check.Roll, yaw);
                if (result.Outcome != GimbalRequestOutcome.Busy || clock.Elapsed.TotalSeconds >= _busySeconds) { break; }
                await Task.Delay(100);
            }
            return result;
        }

        // Puts the gimbal back after the check or the airframe sweep. After a change from outside this sends nothing: the
        // gimbal then belongs to somebody else. The page can close during the wait: the command then still ends, and its
        // result is only a notification, which needs no control of the page.
        private Task ReturnGimbalAsync(string work, GimbalController.OperatorCheck check)
        {
            string unknown = work + ": NOMAD does not know if the gimbal went back";
            return Guard.TryAsync("Gimbal return: " + work, async () =>
            {
                var back = await SendWhenFreeAsync(check, check.Pitch, check.Yaw,
                    () => { LookAtPage(); return check.Stopped; });
                if (back?.Submitted == true) { return; }
                WarnGimbal(work + " return", back?.Outcome == GimbalRequestOutcome.Unknown ? unknown : work + NotBack,
                    check.Stopped ?? back.Message);
            }, (name, error) => WarnGimbal(work + " return", unknown, error.GetType().Name + ": " + error.Message));
        }

        // Tells why a change from outside stopped the check or the airframe sweep, and what NOMAD knows of the gimbal.
        // away: it is off its start angle. unsure: nobody knows if the last command moved it.
        private static void TellStopped(string work, string outside, string result, bool away, bool unsure) =>
            WarnGimbal(work, work + " stopped: " + outside, result + "NOMAD stopped its gimbal commands" + (unsure ?
                ". NOMAD does not know if the gimbal moved." : away ? ", so the gimbal did not go back." : "."));

        // The next gimbal input clears the status bar, so this is also a notification. It shows each time: an equal text
        // again in 30 s is another movement of the gimbal.
        // work: a newer notice of the same work takes the place of the older one.
        private static void WarnGimbal(string work, string title, string message)
        {
            Log.Warn(title + ". " + message);
            NotificationService.Shared?.ShowFailure(work, title, message);
        }

        // The camera delay of the saved profile, after a measurement in this or in another window.
        internal void ApplyCameraDelay(VideoInputProfile saved)
        {
            ValidateUiThread();
            if (_input.SameCameraDelay(saved)) { return; }
            _input.CopyCameraDelay(saved);
            _session.ConfigureTracking(_input);
        }

        // The still scene before a step; null when it does not come to rest. It must stay equal for this time. A slow
        // movement changes the scene of 0.5 s only a little, so the first still scene counts too.
        private async Task<CameraDelayProbe.Scene> StillSceneAsync(GimbalController.OperatorCheck check,
            CameraDelayProbe probe)
        {
            Stopwatch clock = Stopwatch.StartNew(), equal = Stopwatch.StartNew();
            CameraDelayProbe.Scene first = null;
            while (clock.Elapsed.TotalSeconds < SettleTimeoutSeconds + _earlierPictureSeconds &&
                await AddFrameAsync(check, probe))
            {
                var still = probe.Still(0);
                if (still == null || first?.Shows(still) != true) { first = still; equal.Restart(); }
                else if (equal.Elapsed.TotalSeconds >= _earlierPictureSeconds) { return still; }
            }
            return null;
        }

        // The still scene after a step; null when the picture did not change or does not come to rest.
        private async Task<CameraDelayProbe.Scene> MovedSceneAsync(GimbalController.OperatorCheck check,
            CameraDelayProbe probe, CameraDelayProbe.Scene before, long sent, Task<GimbalRequestResult> sending)
        {
            var clock = Stopwatch.StartNew();
            long? changed = null;
            while (await AddFrameAsync(check, probe))
            {
                if (!sending.IsCompleted) { clock.Restart(); }
                else if (sending.Status != TaskStatus.RanToCompletion || !sending.Result.Submitted) { return null; }
                changed = changed ?? probe.FirstChange(before, sent);
                var still = changed.HasValue && sending.IsCompleted ? probe.Still(changed.Value, before) : null;
                if (still != null) { return still; }
                if (clock.Elapsed.TotalSeconds > (changed.HasValue ? SettleTimeoutSeconds : ChangeTimeoutSeconds))
                { return null; }
            }
            return null;
        }

        private async Task<bool> AddFrameAsync(GimbalController.OperatorCheck check, CameraDelayProbe probe)
        {
            var frame = await NextFrameAsync(check, _delaySequence);
            if (frame == null) { return false; }
            _delaySequence = frame.Sequence;
            probe.Add(frame.ReceivedTicks, CameraDelayProbe.Sample(frame.Image), frame.Motion?.Gimbal);
            return true;
        }

        // The next fresh displayed frame, or null when the check or the video stops. Frames are only read on the UI
        // thread, where they are replaced.
        private async Task<VideoFrame> NextFrameAsync(GimbalController.OperatorCheck check, long afterSequence)
        {
            var clock = Stopwatch.StartNew();
            while (clock.Elapsed.TotalSeconds < 1)
            {
                await Task.Delay(5);
                ValidateUiThread();
                LookAtPage();
                if (check.Stopped != null || _delayStopped) { return null; }
                if (IsDisposed || _session.State != VideoState.Streaming || _session.Generation != _delayVideo) { break; }
                var frame = _displayedVideoFrame;
                if (frame?.Fresh == true && frame.Sequence > afterSequence) { return frame; }
            }
            _delayVideoLost = true;
            return null;
        }
    }
}
