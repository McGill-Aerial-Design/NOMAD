// SPDX-License-Identifier: Apache-2.0
using System.Collections.Generic;
using System.Diagnostics;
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
        private bool _measuringDelay;

        internal bool MeasuringDelay => _measuringDelay;

        // Returns the delay in milliseconds, or null after showing why the check stopped.
        internal async Task<int?> MeasureCameraDelayAsync()
        {
            ValidateUiThread();
            if (_measuringDelay) { return null; }
            if (_session.State != VideoState.Streaming || _displayedVideoFrame?.Fresh != true)
            { SetTrackingStatus("Play live video before measuring camera delay"); return null; }
            CancelFollow();
            RetireTracking("Measuring camera delay");
            var check = new GimbalController.OperatorCheck();
            _measuringDelay = true;
            int? Stop(string reason)
            {
                string outside = check.Stopped;
                if (outside != null)
                {
                    reason = "Camera delay check stopped: " + outside;
                    // The next stick sample clears the status bar, so the reason is also a notification.
                    Log.Warn(reason);
                    NotificationService.Shared?.AddNotification(NotificationSeverity.Warning, NotificationCategory.System,
                        reason, "The camera delay did not change. NOMAD sends no more commands of this check.");
                }
                SetTrackingStatus(reason);
                return null;
            }
            float pitch = GimbalController.TargetPitchDeg, roll = GimbalController.TargetRollDeg;
            float yaw = GimbalController.TargetYawDeg, current = pitch;
            float moved = CameraDelayProbe.StepTarget(pitch, _input.PitchMinDeg, _input.PitchMaxDeg);
            var trials = new List<double>();
            try
            {
                for (int trial = 0; trial < CameraDelayProbe.Trials; trial++)
                {
                    SetTrackingStatus("Measuring camera delay " + (trial + 1) + "/" + CameraDelayProbe.Trials +
                        "; keep the scene still");
                    var still = await StillSceneAsync(check);
                    if (still.Baseline == null || check.Stopped != null)
                    { return Stop("Camera delay check stopped: the scene or video is not still"); }
                    float target = trial % 2 == 0 ? moved : pitch;
                    long sent = Stopwatch.GetTimestamp();
                    var result = await check.SendAsync(target, roll, yaw);
                    ValidateUiThread();
                    if (!result.Submitted) { return Stop("Camera delay check stopped: " + result.Message); }
                    current = target;
                    long? changed = await FirstChangeAsync(check, still.Baseline, still.Threshold, sent);
                    // Another input can also change the scene, so its picture does not count.
                    if (!changed.HasValue || check.Stopped != null)
                    { return Stop("No scene change within 3 s; check that the gimbal moves this camera"); }
                    trials.Add((changed.Value - sent) / (double)Stopwatch.Frequency);
                }
                int delay = CameraDelayProbe.Estimate(trials) - _input.LatencyMs;
                if (delay > VideoInputProfile.MaximumCameraDelayMs)
                {
                    return Stop("Camera delay not saved: " + delay + " ms is more than " +
                        VideoInputProfile.MaximumCameraDelayMs + " ms. Use a smaller jitter buffer");
                }
                SetTrackingStatus("Camera delay measured: " + delay + " ms");
                return delay;
            }
            finally
            {
                _measuringDelay = false;
                // After a change from outside this sends nothing: the gimbal then belongs to somebody else.
                if (current != pitch) { _ = check.SendAsync(pitch, roll, yaw); }
            }
        }

        internal void ApplyCameraDelay(int milliseconds)
        {
            ValidateUiThread();
            _input.SetMeasuredCameraDelay(milliseconds);
            _session.ConfigureTracking(_input);
        }

        // Waits for consecutive quiet frames, then returns the last as the baseline and a noise-based threshold.
        private async Task<(float[] Baseline, float Threshold)> StillSceneAsync(GimbalController.OperatorCheck check)
        {
            var quiet = new Queue<float>();
            float[] previous = null;
            long sequence = -1;
            var clock = Stopwatch.StartNew();
            while (clock.Elapsed.TotalSeconds < SettleTimeoutSeconds)
            {
                var frame = await NextFrameAsync(check, sequence);
                if (frame == null) { break; }
                sequence = frame.Sequence;
                var sample = CameraDelayProbe.Sample(frame.Image);
                if (previous != null)
                {
                    float difference = CameraDelayProbe.Difference(previous, sample);
                    if (difference > StillNoiseLimit) { quiet.Clear(); }
                    else { quiet.Enqueue(difference); }
                    if (quiet.Count == StillFrames) { return (sample, CameraDelayProbe.ChangeThreshold(quiet.ToArray())); }
                }
                previous = sample;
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

        // The next fresh displayed frame, or null when the video or the check stops. Frames are only read on the UI
        // thread, where they are replaced.
        private async Task<VideoFrame> NextFrameAsync(GimbalController.OperatorCheck check, long afterSequence)
        {
            var clock = Stopwatch.StartNew();
            while (clock.Elapsed.TotalSeconds < 1)
            {
                await Task.Delay(5);
                ValidateUiThread();
                if (IsDisposed || check.Stopped != null || _session.State != VideoState.Streaming) { return null; }
                var frame = _displayedVideoFrame;
                if (frame?.Fresh == true && frame.Sequence > afterSequence) { return frame; }
            }
            return null;
        }
    }
}
