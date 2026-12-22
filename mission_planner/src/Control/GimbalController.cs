// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
// ============================================================
// NOMAD Gimbal Controller (Mission Planner host)
// ============================================================
// The floating window and physical DirectInput stick share one target-angle
// integrator. Target requests use the selected Mission Planner connection.
// ============================================================

using System;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    /// <summary>
    /// Shared gimbal input state and native Mission Planner command helpers.
    /// All state is static so multiple input sources see the same target.
    /// </summary>
    public static class GimbalController
    {
        // Mount limits — single source of truth in GimbalCommand; re-exposed here
        // so existing callers (joystick window, services) keep their references.
        public const float PITCH_MIN_DEG = GimbalCommand.PITCH_MIN_DEG;
        public const float PITCH_MAX_DEG = GimbalCommand.PITCH_MAX_DEG;
        public const float ROLL_MIN_DEG = GimbalCommand.ROLL_MIN_DEG;
        public const float ROLL_MAX_DEG = GimbalCommand.ROLL_MAX_DEG;
        public const float YAW_MIN_DEG = GimbalCommand.YAW_MIN_DEG;
        public const float YAW_MAX_DEG = GimbalCommand.YAW_MAX_DEG;

        // Integrated target angles in deg. Visible to UI components that want
        // to display the current target alongside their own controls.
        public static float TargetPitchDeg
        {
            get; private set;
        }
        public static float TargetRollDeg
        {
            get; private set;
        }
        public static float TargetYawDeg
        {
            get; private set;
        }

        // The mode that NOMAD sent last to this aircraft, or the profile preset before that. It is never an observed mode.
        public static MountMode SelectedMode
        {
            get; private set;
        } = MountMode.MavlinkTargeting;

        // Shared rate limit for ALL stick-driven inputs (floating window + physical
        // joystick service). Lives here so changing it in one UI is immediately
        // honored by the other — no code duplication and no config round-trip.
        public const float DEFAULT_MAX_RATE_DEG_SEC = GimbalCommand.DEFAULT_MAX_RATE_DEG_SEC;
        public const float MIN_MAX_RATE_DEG_SEC = GimbalCommand.MIN_MAX_RATE_DEG_SEC;
        public const float MAX_MAX_RATE_DEG_SEC = GimbalCommand.MAX_MAX_RATE_DEG_SEC;
        private static float _maxRateDegSec = DEFAULT_MAX_RATE_DEG_SEC;
        public static float MaxRateDegSec
        {
            get => _maxRateDegSec;
            set
            {
                float v = GimbalCommand.ClampRate(value);
                if (Math.Abs(_maxRateDegSec - v) < 0.001f) return;
                _maxRateDegSec = v;
                MaxRateChanged?.Invoke(v);
            }
        }
        public static event Action<float> MaxRateChanged;

        /// <summary>
        /// Fires whenever an input source moves the integrated target. Subscribers
        /// (e.g. GimbalJoystickWindow) update their on-screen readouts.
        /// </summary>
        public static event Action<float, float> TargetChanged;

        internal static string ScreenHorizontalAxis { get; private set; } = "Yaw";
        internal static string ScreenVerticalAxis { get; private set; } = "Pitch";
        internal static bool ScreenHorizontalInverted { get; private set; }
        internal static bool ScreenVerticalInverted { get; private set; }

        /// <summary>Fires when the desired mount mode preset changes; vehicle acceptance is separate.</summary>
        public static event Action<MountMode> ModeChanged;

        private static MountMode _presetMode = MountMode.MavlinkTargeting;

        private static readonly object SendGate = new object();
        // 1 while a request is in progress or an operator request waits for it.
        private static int _inflight;
        // The newest operator request during a request that is in progress. A newer one replaces it.
        private static Request _waiting;
        private static Request _newestManual;
        // The last angles that NOMAD sent. The screen goes back to them when a newer request is not sent.
        private static Tuple<float, float, float> _commanded = Tuple.Create(0f, 0f, 0f);
        // An older movement would surprise the operator.
        private const double MaximumWaitSeconds = 3;
        // A pause of one joystick sample, so that a payload command can use the link while the stick is held.
        private const int StickPauseMilliseconds = 50;
        private sealed class Request
        {
            internal MountMode Mode;
            internal float? Pitch, Roll;
            internal float Yaw;
            internal long Generation, Revision;
            internal readonly long Binding = BindingRevision, Ticks = Stopwatch.GetTimestamp();
            internal bool Stick;
            internal Func<bool> InputStillCurrent;
            internal string VideoInputName;
            internal long? TrackingClaim;
            internal readonly TaskCompletionSource<GimbalRequestResult> Result =
                new TaskCompletionSource<GimbalRequestResult>(TaskCreationOptions.RunContinuationsAsynchronously);
            internal bool Current() => Revision == Interlocked.Read(ref _modeRevision) &&
                InputStillCurrent?.Invoke() != false && (!TrackingClaim.HasValue || TrackingClaim.Value == CurrentTrackingClaim);
        }
        private static long _modeRevision;
        private static long _rateRevision = -1;
        private static long _manualRevision;
        private static long _bindingRevision;
        internal static long BindingRevision => Interlocked.Read(ref _bindingRevision);
        private static long _trackingClaim;
        internal sealed class SubmittedPose
        {
            internal long Generation { get; }
            internal float Pitch { get; }
            internal float Roll { get; }
            internal float Yaw { get; }
            internal long SubmittedTicks { get; }
            internal long Revision { get; }
            internal SubmittedPose(long generation, float pitch, float roll, float yaw, long ticks, long revision)
            {
                Generation = generation; Pitch = pitch; Roll = roll; Yaw = yaw;
                SubmittedTicks = ticks; Revision = revision;
            }
        }
        private static SubmittedPose _lastSubmittedPose;
        internal static SubmittedPose LastSubmittedPose
        {
            get
            {
                var pose = Volatile.Read(ref _lastSubmittedPose);
                return pose?.Revision == Interlocked.Read(ref _modeRevision) ? pose : null;
            }
        }
        internal static long CurrentTrackingClaim => Interlocked.Read(ref _trackingClaim);
        internal static long ClaimTracking() => Interlocked.Increment(ref _trackingClaim);
        internal static long ManualRevision => Interlocked.Read(ref _manualRevision);
        internal static event Action ManualInput;
        internal static string LastCommandStatus
        {
            get; private set;
        } = "Idle";
        internal static void ApplyProfile(NOMADConfig config)
        {
            _presetMode = config.SelectedGimbalAxes?.Count > 0 ? MountMode.MavlinkTargeting : (MountMode)config.GimbalMountMode;
            InvalidateInput();
            MaxRateDegSec = config.JoystickGimbalMaxRateDegSec;
            ScreenHorizontalAxis = config.JoystickGimbalHorizontalAxis;
            ScreenVerticalAxis = config.JoystickGimbalVerticalAxis;
            ScreenHorizontalInverted = config.JoystickGimbalHorizontalInverted;
            ScreenVerticalInverted = config.JoystickGimbalVerticalInverted;
        }
        // A new aircraft, connection or camera: nothing that NOMAD sent before applies to it.
        internal static void InvalidateInput()
        {
            Interlocked.Increment(ref _bindingRevision);
            Interlocked.Exchange(ref _lastSubmittedPose, null);
            Interlocked.Increment(ref _modeRevision);
            SetCommandedAngles(0, 0, 0);
            SelectedMode = _presetMode;
            LastCommandStatus = "Idle";
            ModeChanged?.Invoke(SelectedMode);
            ManualInput?.Invoke();
        }
        private static float ClampTarget(string name, float value)
        {
            var axes = OutputController.GimbalAxes;
            if (axes?.Count > 0)
            {
                var axis = axes.FirstOrDefault(item => item.Axis == name);
                return axis == null ? 0 : GimbalCommand.Clamp(value, (float)axis.MinimumAngleDeg, (float)axis.MaximumAngleDeg);
            }
            return name == "Pitch" ? GimbalCommand.ClampPitch(value) : name == "Roll" ? GimbalCommand.ClampRoll(value) :
                GimbalCommand.Clamp(value, YAW_MIN_DEG, YAW_MAX_DEG);
        }
        internal static void NotifyServoInput(NOMADConfig config, int channel, int pwm)
        {
            if (!OutputController.IsCurrentProfile(config)) { return; }
            var axis = config.SelectedGimbalAxes?.FirstOrDefault(item => item.Channel == channel);
            if (axis == null || !axis.TryAngle(pwm, out float angle)) { return; }
            RecordManualInput();
            SetCommandedAngles(axis.Axis == "Pitch" ? angle : TargetPitchDeg,
                axis.Axis == "Roll" ? angle : TargetRollDeg, axis.Axis == "Yaw" ? angle : TargetYawDeg);
        }
        public static void SetTargetAngles(float pitchDeg, float rollDeg)
        {
            if (!Finite(pitchDeg) || !Finite(rollDeg))
            {
                return;
            }
            RecordManualInput();
            SetCommandedAngles(ClampTarget("Pitch", pitchDeg), ClampTarget("Roll", rollDeg), 0);
        }
        private static void SetCommandedAngles(float pitch, float roll, float yaw)
        {
            _commanded = Tuple.Create(pitch, roll, yaw);
            SetTargetAnglesCore(pitch, roll, yaw);
        }
        private static void SetTargetAnglesCore(float pitch, float roll, float yaw)
        {
            TargetPitchDeg = pitch;
            TargetRollDeg = roll;
            TargetYawDeg = yaw;
            TargetChanged?.Invoke(TargetPitchDeg, TargetRollDeg);
        }
        public static void NudgeTarget(float pitchDeltaDeg, float rollDeltaDeg)
        {
            _ = SetModeAndTargetAsync(MountMode.MavlinkTargeting, TargetPitchDeg + pitchDeltaDeg, TargetRollDeg + rollDeltaDeg);
        }
        public static void ApplyStick(float stickX, float stickY, float dt, bool send) =>
            ApplyStick(stickX, stickY, _maxRateDegSec, dt, send);
        public static void ApplyStick(float stickX, float stickY, float rate, float dt, bool send)
            => ApplyStick(stickX, stickY, rate, dt, send, OutputController.Generation, BindingRevision);
        internal static void ApplyStick(float stickX, float stickY, float rate, float dt, bool send,
            long generation, long binding)
        {
            if (!Finite(stickX) || !Finite(stickY) || !Finite(rate) || !Finite(dt) ||
                Math.Abs(stickX) > 1 || Math.Abs(stickY) > 1 || dt <= 0 || dt > 0.5f ||
                (stickX == 0 && stickY == 0))
                {
                    return;
                }
            if (generation != OutputController.Generation || binding != BindingRevision) { return; }
            long revision = RecordManualInput(rate: true);
            if (!CanMoveIn(SelectedMode)) { return; }
            GimbalCommand.IntegrateStick(TargetPitchDeg, TargetRollDeg, stickX, stickY,
                GimbalCommand.ClampRate(rate), dt, out float pitch, out float roll);
            if (OutputController.GimbalAxes?.Count > 0)
            {
                pitch = ClampTarget("Pitch", TargetPitchDeg + stickY * GimbalCommand.ClampRate(rate) * dt);
                roll = ClampTarget("Roll", TargetRollDeg - stickX * GimbalCommand.ClampRate(rate) * dt);
            }
            float yaw = ClampTarget("Yaw", TargetYawDeg);
            if (OutputController.GimbalAxes?.Count > 0 && pitch == TargetPitchDeg && roll == TargetRollDeg && yaw == TargetYawDeg)
            { return; }
            SetTargetAnglesCore(pitch, roll, yaw);
            if (send)
            {
                _ = SendAsync(new Request { Mode = SelectedMode, Pitch = pitch, Roll = roll, Yaw = yaw, Stick = true,
                    Generation = generation, Revision = revision, InputStillCurrent = () => binding == BindingRevision });
            }
        }
        // The other modes ignore angles, so a movement would change only the numbers on the screen.
        private static bool CanMoveIn(MountMode mode)
        {
            if (mode == MountMode.MavlinkTargeting) { return true; }
            LastCommandStatus = "Select MAVLink Tgt first; the gimbal was not moved.";
            return false;
        }
        public static void SetMode(MountMode mode)
        {
            _ = SetModeAsync(mode);
        }
        internal static void ApplyScreenStick(float x, float y, float dt, bool send)
        {
            if (!Finite(dt) || dt <= 0 || dt > .5f) { return; }
            MoveScreenTarget(x, y, _maxRateDegSec * dt, SelectedMode, send, rate: true);
        }
        internal static void NudgeScreenTarget(float x, float y, float degrees) =>
            MoveScreenTarget(x, y, degrees, MountMode.MavlinkTargeting, true);
        private static void MoveScreenTarget(float x, float y, float amount, MountMode mode, bool send, bool rate = false)
        {
            if (!Finite(amount) || amount <= 0 || amount > MAX_MAX_RATE_DEG_SEC ||
                !GimbalCommand.TryMapScreenAxes(ScreenHorizontalAxis, ScreenVerticalAxis,
                    ScreenHorizontalInverted, ScreenVerticalInverted, x, y, out float dp, out float dr, out float dy) ||
                (dp == 0 && dr == 0 && dy == 0)) { return; }
            long generation = OutputController.Generation;
            long revision = RecordManualInput(rate);
            if (!CanMoveIn(mode)) { return; }
            float pitch = ClampTarget("Pitch", TargetPitchDeg + dp * amount);
            float roll = ClampTarget("Roll", TargetRollDeg + dr * amount);
            float yaw = ClampTarget("Yaw", TargetYawDeg + dy * amount);
            if (OutputController.GimbalAxes?.Count > 0 && pitch == TargetPitchDeg && roll == TargetRollDeg && yaw == TargetYawDeg)
            { return; }
            SetTargetAnglesCore(pitch, roll, yaw);
            if (send)
            {
                _ = SendAsync(new Request { Mode = mode, Pitch = pitch, Roll = roll, Yaw = yaw, Stick = rate,
                    Generation = generation, Revision = revision });
            }
        }
        internal static Task<GimbalRequestResult> RequestScreenTargetAsync(float pitch, float roll, float yaw) =>
            SendManualAsync(MountMode.MavlinkTargeting, pitch, roll, yaw);
        // Straight down, or as far down as this gimbal goes. Roll and yaw stay.
        internal static Task<GimbalRequestResult> LookDownAsync() =>
            RequestScreenTargetAsync(ClampTarget("Pitch", -90), TargetRollDeg, TargetYawDeg);
        internal static Task<GimbalRequestResult> SetModeAsync(MountMode mode) => SendManualAsync(mode, null, null);
        public static void RequestPitchRollTarget(float pitchDeg, float rollDeg)
        {
            _ = RequestPitchRollTargetAsync(pitchDeg, rollDeg);
        }
        internal static Task<GimbalRequestResult> RequestPitchRollTargetAsync(float pitch, float roll) =>
            SendManualAsync(SelectedMode, pitch, roll);
        internal static Task<GimbalRequestResult> SetModeAndTargetAsync(MountMode mode, float pitch, float roll) =>
            SendManualAsync(mode, pitch, roll);
        internal static Task<GimbalRequestResult> RequestTrackingTargetAsync(float pitch, float yaw,
            long generation, long manualRevision, Func<bool> inputStillCurrent, string videoInputName = null) =>
            SendAsync(new Request { Mode = MountMode.MavlinkTargeting, Pitch = pitch, Roll = 0, Yaw = yaw,
                Generation = generation, Revision = Interlocked.Read(ref _modeRevision),
                InputStillCurrent = () => manualRevision == ManualRevision && inputStillCurrent?.Invoke() == true,
                VideoInputName = videoInputName, TrackingClaim = CurrentTrackingClaim });
        private static long RecordManualInput(bool rate = false)
        {
            Interlocked.Increment(ref _manualRevision);
            long revision = Interlocked.Read(ref _modeRevision);
            // Continuous samples must let an admitted pose finish its remaining servo axes.
            if (!rate || revision != Interlocked.Read(ref _rateRevision))
            {
                revision = Interlocked.Increment(ref _modeRevision);
                if (rate) { Interlocked.Exchange(ref _rateRevision, revision); }
            }
            ManualInput?.Invoke();
            return revision;
        }
        private static Task<GimbalRequestResult> SendManualAsync(MountMode mode, float? pitch, float? roll, float yaw = 0)
        {
            long generation = OutputController.Generation;
            long revision = RecordManualInput();
            // The next small movement starts from this pose, also if it comes before this request is sent.
            if (pitch.HasValue) { SetTargetAnglesCore(pitch.Value, roll.Value, yaw); }
            return SendAsync(new Request { Mode = mode, Pitch = pitch, Roll = roll, Yaw = yaw,
                Generation = generation, Revision = revision });
        }
        // One request at a time. During it, the newest operator request waits; a tracking request does not, because the
        // next video frame makes a better one.
        private static Task<GimbalRequestResult> SendAsync(Request request)
        {
            if (!request.Current())
            {
                return Task.FromResult(new GimbalRequestResult(GimbalRequestOutcome.NotSent,
                    "Gimbal input was retired; no command was sent."));
            }
            bool start = false;
            Request replaced = null;
            lock (SendGate)
            {
                bool tracking = request.TrackingClaim.HasValue;
                if (tracking && _inflight != 0)
                {
                    return Task.FromResult(new GimbalRequestResult(GimbalRequestOutcome.Busy,
                        "A gimbal command is already in progress."));
                }
                if (!tracking) { _newestManual = request; }
                if (_inflight == 0) { _inflight = 1; start = true; }
                else { replaced = _waiting; _waiting = request; }
            }
            replaced?.Result.TrySetResult(new GimbalRequestResult(GimbalRequestOutcome.NotSent,
                "A newer gimbal input replaced this command; it was not sent."));
            if (start) { _ = RunAsync(request); }
            else if (!request.Stick) { LastCommandStatus = "Waiting for the gimbal command in progress."; }
            return request.Result.Task;
        }
        private static async Task RunAsync(Request request)
        {
            while (request != null)
            {
                GimbalRequestResult result = null;
                Exception failure = null;
                try { result = await DispatchAsync(request).ConfigureAwait(false); }
                catch (Exception error)
                {
                    failure = error;
                    LastCommandStatus = "Gimbal request failed: " + error.Message;
                    Log.Warn(LastCommandStatus);
                }
                bool stickWaits, more;
                lock (SendGate)
                {
                    more = _waiting != null;
                    stickWaits = _waiting?.Stick == true;
                    if (!more) { _inflight = 0; }
                }
                if (failure != null) { request.Result.TrySetException(failure); }
                else { request.Result.TrySetResult(result); }
                if (!more) { return; }
                if (stickWaits) { await Task.Delay(StickPauseMilliseconds).ConfigureAwait(false); }
                lock (SendGate) { request = _waiting; _waiting = null; }
            }
        }
        private static async Task<GimbalRequestResult> DispatchAsync(Request request)
        {
            GimbalRequestResult result;
            if (request.Pitch.HasValue && request.Mode != MountMode.MavlinkTargeting)
            { result = new GimbalRequestResult(GimbalRequestOutcome.NotSent, "Angle targets require MAVLink targeting."); }
            else if (Stopwatch.GetTimestamp() - request.Ticks > MaximumWaitSeconds * Stopwatch.Frequency)
            {
                result = new GimbalRequestResult(GimbalRequestOutcome.NotSent,
                    "The gimbal command before this one took too long; this one was not sent.");
            }
            else
            {
                result = await OutputController.SendGimbalTargetAsync((int)request.Mode, request.Pitch, request.Roll,
                    request.Yaw, request.Generation, request.Current, request.VideoInputName, request.TrackingClaim)
                    .ConfigureAwait(false);
            }
            bool accepted = result.Submitted && request.Generation == OutputController.Generation && request.Current();
            if (result.Outcome != GimbalRequestOutcome.Busy)
            {
                Interlocked.Exchange(ref _lastSubmittedPose, accepted && request.Pitch.HasValue
                    ? new SubmittedPose(request.Generation, request.Pitch.Value, request.Roll.Value, request.Yaw,
                        Stopwatch.GetTimestamp(), request.Revision) : null);
                if (!result.Submitted) { Log.Warn(result.Message); }
            }
            // An answer about the aircraft or camera before a change says nothing about the new one.
            if (request.Binding != BindingRevision) { return result; }
            LastCommandStatus = result.Message;
            if (accepted)
            {
                if (request.Pitch.HasValue)
                { _commanded = Tuple.Create(request.Pitch.Value, request.Roll.Value, request.Yaw); }
                SelectedMode = request.Mode;
                ModeChanged?.Invoke(request.Mode);
            }
            // Newer operator input has its own request, and that request sets the angles on the screen.
            if (request.TrackingClaim.HasValue ? request.Current() : ReferenceEquals(request, _newestManual))
            { SetTargetAnglesCore(_commanded.Item1, _commanded.Item2, _commanded.Item3); }
            return result;
        }
        private static bool Finite(float value) => !float.IsNaN(value) && !float.IsInfinity(value);
    }
}
