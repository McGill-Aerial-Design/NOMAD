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

        // Desired input preset, not an observed or confirmed vehicle mount mode.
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

        private static int _inflight;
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
            InvalidateInput();
            SelectedMode = config.SelectedGimbalAxes?.Count > 0 ? MountMode.MavlinkTargeting : (MountMode)config.GimbalMountMode;
            MaxRateDegSec = config.JoystickGimbalMaxRateDegSec;
            ScreenHorizontalAxis = config.JoystickGimbalHorizontalAxis;
            ScreenVerticalAxis = config.JoystickGimbalVerticalAxis;
            ScreenHorizontalInverted = config.JoystickGimbalHorizontalInverted;
            ScreenVerticalInverted = config.JoystickGimbalVerticalInverted;
            SetTargetAnglesCore(0, 0, 0);
            ModeChanged?.Invoke(SelectedMode);
        }
        internal static void InvalidateInput()
        {
            Interlocked.Increment(ref _bindingRevision);
            Interlocked.Exchange(ref _lastSubmittedPose, null);
            Interlocked.Increment(ref _modeRevision);
            TargetPitchDeg = 0;
            TargetRollDeg = 0;
            TargetYawDeg = 0;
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
            SetTargetAnglesCore(axis.Axis == "Pitch" ? angle : TargetPitchDeg,
                axis.Axis == "Roll" ? angle : TargetRollDeg, axis.Axis == "Yaw" ? angle : TargetYawDeg);
        }
        public static void SetTargetAngles(float pitchDeg, float rollDeg)
        {
            if (!Finite(pitchDeg) || !Finite(rollDeg))
            {
                return;
            }
            RecordManualInput();
            SetTargetAnglesCore(ClampTarget("Pitch", pitchDeg), ClampTarget("Roll", rollDeg), 0);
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
            GimbalCommand.IntegrateStick(TargetPitchDeg, TargetRollDeg, stickX, stickY,
                GimbalCommand.ClampRate(rate), dt, out float pitch, out float roll);
            if (OutputController.GimbalAxes?.Count > 0)
            {
                pitch = ClampTarget("Pitch", TargetPitchDeg + stickY * GimbalCommand.ClampRate(rate) * dt);
                roll = ClampTarget("Roll", TargetRollDeg - stickX * GimbalCommand.ClampRate(rate) * dt);
            }
            float yaw = OutputController.GimbalAxes?.Count > 0 ? ClampTarget("Yaw", TargetYawDeg) : 0;
            if (OutputController.GimbalAxes?.Count > 0 && pitch == TargetPitchDeg && roll == TargetRollDeg && yaw == TargetYawDeg)
            { return; }
            SetTargetAnglesCore(pitch, roll, yaw);
            if (send)
            {
                _ = SendAsync(SelectedMode, pitch, roll, yaw, generation, revision, () => binding == BindingRevision);
            }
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
            float pitch = ClampTarget("Pitch", TargetPitchDeg + dp * amount);
            float roll = ClampTarget("Roll", TargetRollDeg + dr * amount);
            float yaw = ClampTarget("Yaw", TargetYawDeg + dy * amount);
            if (OutputController.GimbalAxes?.Count > 0 && pitch == TargetPitchDeg && roll == TargetRollDeg && yaw == TargetYawDeg)
            { return; }
            SetTargetAnglesCore(pitch, roll, yaw);
            if (send) { _ = SendAsync(mode, pitch, roll, yaw, generation, revision, null); }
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
            SendAsync(MountMode.MavlinkTargeting, pitch, 0, yaw, generation, Interlocked.Read(ref _modeRevision),
                () => manualRevision == ManualRevision && inputStillCurrent?.Invoke() == true, videoInputName,
                CurrentTrackingClaim);
        // A gimbal check that the operator started, for one aircraft, one gimbal profile and no other gimbal input.
        // When one of them changes, it sends nothing more. The start is an operator input, so tracking and learning stop.
        internal sealed class OperatorCheck
        {
            private readonly long _generation = OutputController.Generation, _binding = BindingRevision;
            private readonly long _claim = CurrentTrackingClaim, _revision, _manual;

            internal OperatorCheck()
            {
                _revision = RecordManualInput();
                _manual = ManualRevision;
            }

            // Why the check must stop; null while nothing changed from outside.
            internal string Stopped => _generation != OutputController.Generation ? "the aircraft or its connection changed" :
                _binding != BindingRevision ? "the gimbal profile changed" :
                _manual != ManualRevision ? "manual gimbal input" :
                _claim != CurrentTrackingClaim ? "gimbal tracking started" : null;

            // The aircraft, the profile and the inputs are checked again just before each command goes to the link.
            internal Task<GimbalRequestResult> SendAsync(float pitch, float roll, float yaw) =>
                GimbalController.SendAsync(MountMode.MavlinkTargeting, pitch, roll, yaw, _generation, _revision,
                    () => _binding == BindingRevision && _manual == ManualRevision && _claim == CurrentTrackingClaim);
        }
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
            return SendAsync(mode, pitch, roll, yaw, generation, revision, null);
        }
        private static async Task<GimbalRequestResult> SendAsync(MountMode mode, float? pitch, float? roll,
            float yaw, long generation, long revision, Func<bool> inputStillCurrent, string videoInputName = null,
            long? trackingClaim = null)
        {
            bool Current() => revision == Interlocked.Read(ref _modeRevision) && inputStillCurrent?.Invoke() != false &&
                (!trackingClaim.HasValue || trackingClaim.Value == CurrentTrackingClaim);
            if (!Current())
            {
                return new GimbalRequestResult(GimbalRequestOutcome.NotSent, "Gimbal input was retired; no command was sent.");
            }
            if (Interlocked.Exchange(ref _inflight, 1) != 0)
            {
                return new GimbalRequestResult(GimbalRequestOutcome.Busy, "A gimbal command is already in progress.");
            }
            try
            {
                if (pitch.HasValue && mode != MountMode.MavlinkTargeting)
                {
                    return new GimbalRequestResult(GimbalRequestOutcome.NotSent, "Angle targets require MAVLink targeting.");
                }
                long manualRevision = ManualRevision;
                var result = await OutputController.SendGimbalTargetAsync((int)mode, pitch, roll, yaw, generation,
                    Current, videoInputName, trackingClaim).ConfigureAwait(false);
                if (result.Outcome != GimbalRequestOutcome.Busy)
                {
                    SubmittedPose submitted = null;
                    if (result.Submitted && pitch.HasValue && mode == MountMode.MavlinkTargeting &&
                        generation == OutputController.Generation && Current())
                    {
                        submitted = new SubmittedPose(generation, pitch.Value, roll.Value, yaw, Stopwatch.GetTimestamp(),
                            revision);
                    }
                    Interlocked.Exchange(ref _lastSubmittedPose, submitted);
                }
                LastCommandStatus = result.Message;
                if (!result.Submitted)
                {
                    if (result.Outcome != GimbalRequestOutcome.Busy) { Log.Warn(result.Message); }
                }
                else if (generation == OutputController.Generation && Current())
                {
                    SelectedMode = mode;
                    if (pitch.HasValue && manualRevision == ManualRevision)
                    {
                        SetTargetAnglesCore(pitch.Value, roll.Value, yaw);
                    }
                    ModeChanged?.Invoke(mode);
                }
                return result;
            }
            finally
            {
                Interlocked.Exchange(ref _inflight, 0);
            }
        }
        private static bool Finite(float value) => !float.IsNaN(value) && !float.IsInfinity(value);
    }
}
