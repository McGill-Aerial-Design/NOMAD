// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading;
using System.Threading.Tasks;

namespace NOMAD.MissionPlanner
{
    // Camera delay check: tilt the gimbal a small step and time how long the still scene takes to change on video.
    // The result includes command transit and mount response, which also delay what tracking sees.
    public partial class EmbeddedVideoPlayer
    {
        private const double SettleTimeoutSeconds = 5, ChangeTimeoutSeconds = 3;
        private const int StillFrames = 8;
        private const float StillNoiseLimit = 8;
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
        private long _delayVideo;
        private bool _delayVideoLost;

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

        // Returns the delay in milliseconds, or null after showing why the check stopped.
        internal async Task<int?> MeasureCameraDelayAsync()
        {
            ValidateUiThread();
            if (_measuringDelay) { return null; }
            if (_session.State != VideoState.Streaming || _displayedVideoFrame?.Fresh != true)
            { SetTrackingStatus("Play live video before measuring camera delay"); return null; }
            var check = TryStartCheck(false, out string refusal);
            if (check == null) { SetTrackingStatus("Camera delay not measured: " + refusal); return null; }
            CancelFollow();
            RetireTracking("Measuring camera delay");
            _measuringDelay = true; _delayVideo = _session.Generation; _delayVideoLost = false;
            // away: the gimbal is, or can be, off its start angle. unsure: nobody knows if the last command moved it.
            // told: the operator knows that it does not go back.
            bool away = false, unsure = false, told = false;
            int? Stop(string reason)
            {
                string outside = check.Stopped;
                if (outside != null)
                {
                    reason = outside; told = true;
                    TellStopped(DelayCheck, outside, "The camera delay did not change. ", away, unsure);
                }
                else if (_delayVideoLost) { reason = "no live video"; }
                SetTrackingStatus("Camera delay check stopped: " + reason);
                return null;
            }
            float moved = CameraDelayProbe.StepTarget(check.Pitch, _input.PitchMinDeg, _input.PitchMaxDeg);
            var trials = new List<double>();
            try
            {
                for (int trial = 0; trial < CameraDelayProbe.Trials; trial++)
                {
                    SetTrackingStatus("Measuring camera delay " + (trial + 1) + "/" + CameraDelayProbe.Trials +
                        "; keep the scene still");
                    var still = await StillSceneAsync(check);
                    if (still.Baseline == null || check.Stopped != null) { return Stop("the scene is not still"); }
                    float target = trial % 2 == 0 ? moved : check.Pitch;
                    long sent = Stopwatch.GetTimestamp();
                    // After a lost acknowledgement or a fault, the gimbal can be at the old or at the new angle.
                    bool before = away; away = true;
                    LookAtPage();
                    var result = await check.SendAsync(target, check.Roll, check.Yaw);
                    ValidateUiThread();
                    unsure = result.Outcome == GimbalRequestOutcome.Unknown;
                    if (result.Submitted) { away = target != check.Pitch; }
                    else if (!unsure) { away = before; }
                    if (!result.Submitted) { return Stop(result.Message); }
                    long? changed = await FirstChangeAsync(check, still.Baseline, still.Threshold, sent);
                    // Another input can also change the scene, so its picture does not count.
                    if (!changed.HasValue || check.Stopped != null)
                    { return Stop("no scene change within 3 s; check that the gimbal moves this camera"); }
                    trials.Add((changed.Value - sent) / (double)Stopwatch.Frequency);
                }
                int delay = CameraDelayProbe.Estimate(trials, _input.LatencyMs);
                SetTrackingStatus("Camera delay measured: " + delay + " ms");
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

        internal void ApplyCameraDelay(int milliseconds)
        {
            ValidateUiThread();
            _input.CameraDelayEstimateMs = milliseconds;
            _session.ConfigureTracking(_input);
        }

        // Waits for consecutive quiet frames that also last this time, then returns the last one as the baseline and a
        // noise-based threshold. A slow movement changes each frame only a little, so the first quiet frame counts too.
        private async Task<(float[] Baseline, float Threshold)> StillSceneAsync(GimbalController.OperatorCheck check)
        {
            double seconds = _earlierPictureSeconds;
            var quiet = new Queue<float>();
            float[] previous = null, first = null;
            long sequence = -1;
            Stopwatch clock = Stopwatch.StartNew(), still = Stopwatch.StartNew();
            while (clock.Elapsed.TotalSeconds < SettleTimeoutSeconds + seconds)
            {
                var frame = await NextFrameAsync(check, sequence);
                if (frame == null) { break; }
                sequence = frame.Sequence;
                var sample = CameraDelayProbe.Sample(frame.Image);
                if (previous != null)
                {
                    float difference = CameraDelayProbe.Difference(previous, sample);
                    if (difference > StillNoiseLimit || CameraDelayProbe.Difference(first, sample) > StillNoiseLimit)
                    { quiet.Clear(); still.Restart(); first = sample; }
                    else { quiet.Enqueue(difference); }
                    if (quiet.Count > StillFrames) { quiet.Dequeue(); }
                    if (quiet.Count == StillFrames && still.Elapsed.TotalSeconds >= seconds)
                    { return (sample, CameraDelayProbe.ChangeThreshold(quiet.ToArray())); }
                }
                previous = sample; first = first ?? sample;
            }
            return (null, 0);
        }

        private async Task<long?> FirstChangeAsync(GimbalController.OperatorCheck check, float[] baseline, float threshold,
            long sentTicks)
        {
            long sequence = _displayedVideoFrame?.Sequence ?? -1;
            var clock = Stopwatch.StartNew();
            while (clock.Elapsed.TotalSeconds < ChangeTimeoutSeconds)
            {
                var frame = await NextFrameAsync(check, sequence);
                if (frame == null) { return null; }
                sequence = frame.Sequence;
                if (frame.ReceivedTicks > sentTicks &&
                    CameraDelayProbe.Difference(baseline, CameraDelayProbe.Sample(frame.Image)) > threshold)
                { return frame.ReceivedTicks; }
            }
            return null;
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
                if (check.Stopped != null) { return null; }
                if (IsDisposed || _session.State != VideoState.Streaming || _session.Generation != _delayVideo) { break; }
                var frame = _displayedVideoFrame;
                if (frame?.Fresh == true && frame.Sequence > afterSequence) { return frame; }
            }
            _delayVideoLost = true;
            return null;
        }
    }
}
