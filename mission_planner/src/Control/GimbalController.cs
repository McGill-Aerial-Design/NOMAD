// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
// ============================================================
// NOMAD Gimbal Controller (Mission Planner host)
// ============================================================
// The floating window and physical DirectInput stick share one target-angle
// integrator. Target requests use the selected Mission Planner connection.
// ============================================================

using System;
using System.Collections.Generic;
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

        // One lock holds all that NOMAD knows about the gimbal. It is the innermost lock: no event, no input check and
        // no call to OutputController in it.
        private static readonly object StateGate = new object();
        // What NOMAD wrote last on this binding. The aircraft can have refused it or lost it, and it is never measured.
        private sealed class Written
        {
            internal readonly MountMode Mode;
            internal readonly float Pitch, Roll, Yaw;
            internal readonly bool Angles;
            internal Written(MountMode mode, float pitch, float roll, float yaw, bool angles)
            { Mode = mode; Pitch = pitch; Roll = roll; Yaw = yaw; Angles = angles; }
            internal Written With(GimbalDispatch sent) => new Written((MountMode)(sent.Mode ?? (int)Mode),
                (float)(sent.Pitch ?? Pitch), (float)(sent.Roll ?? Roll), (float)(sent.Yaw ?? Yaw),
                Angles || sent.Pitch.HasValue || sent.Roll.HasValue || sent.Yaw.HasValue);
        }
        // Before the first command, the mode is the preset of the profile.
        private static Written _written = new Written(MountMode.MavlinkTargeting, 0, 0, 0, false);
        private static MountMode _presetMode = MountMode.MavlinkTargeting;
        // The request that is being sent, and the newest operator request that waits for its end.
        private static Request _running, _waiting;
        // 1 while a request runs or waits.
        private static int _inflight;

        private sealed class Request
        {
            internal MountMode Mode = MountMode.MavlinkTargeting;
            internal float? Pitch, Roll;
            internal float Yaw;
            internal long Generation, Revision, Binding;
            // A click is a mode, Center or Look Down. A movement (stick or arrow key) never replaces it.
            internal bool Click, Stick;
            internal Func<bool> InputStillCurrent;
            internal string VideoInputName;
            internal long? TrackingClaim;
            // The state around the last write, to take it back if the aircraft refuses it.
            internal Written Before, After;
            internal readonly TaskCompletionSource<GimbalRequestResult> Result =
                new TaskCompletionSource<GimbalRequestResult>(TaskCreationOptions.RunContinuationsAsynchronously);
            internal bool Current() => Revision == Interlocked.Read(ref _modeRevision) &&
                InputStillCurrent?.Invoke() != false && (!TrackingClaim.HasValue || TrackingClaim.Value == CurrentTrackingClaim);
        }

        // The target on the screen: that of the newest operator request that runs or waits, or else the last command.
        public static float TargetPitchDeg { get { lock (StateGate) { return Target().Pitch; } } }
        public static float TargetRollDeg { get { lock (StateGate) { return Target().Roll; } } }
        public static float TargetYawDeg { get { lock (StateGate) { return Target().Yaw; } } }
        // False until NOMAD writes an angle to this aircraft and camera. The target is then only a start value.
        internal static bool AnglesWritten { get { lock (StateGate) { return _written.Angles; } } }
        // The mode that NOMAD wrote last, or the preset of the profile. It is never an observed mode.
        public static MountMode SelectedMode { get { lock (StateGate) { return _written.Mode; } } }

        // The last angles that NOMAD wrote, for work that starts from them. False while an operator request runs or waits.
        internal static bool TryWrittenTarget(out float pitch, out float roll, out float yaw)
        {
            lock (StateGate)
            {
                pitch = _written.Pitch; roll = _written.Roll; yaw = _written.Yaw;
                return _waiting == null && (_running == null || _running.TrackingClaim.HasValue);
            }
        }
        private static bool LiveInput(Request request) => request != null && !request.TrackingClaim.HasValue &&
            request.Revision == _modeRevision;
        private static (float Pitch, float Roll, float Yaw) Target()
        {
            var newest = LiveInput(_waiting) ? _waiting : LiveInput(_running) ? _running : null;
            return newest?.Pitch != null ? (newest.Pitch.Value, newest.Roll.Value, newest.Yaw) :
                (_written.Pitch, _written.Roll, _written.Yaw);
        }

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

        /// <summary>Fires when NOMAD writes a different mode or goes back to the preset; vehicle acceptance is separate.</summary>
        public static event Action<MountMode> ModeChanged;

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
        // The result of the last gimbal request, also of tracking.
        internal static string LastCommandStatus
        {
            get; private set;
        } = "Idle";
        // The result of the last click or movement of the operator, or why it was not sent.
        internal static string LastInputStatus
        {
            get; private set;
        } = "Idle";
        private static void SetInputStatus(string status) => LastCommandStatus = LastInputStatus = status;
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
        // A new aircraft, connection or camera: nothing that NOMAD wrote before applies to it.
        internal static void InvalidateInput()
        {
            Request retired;
            lock (StateGate)
            {
                Interlocked.Increment(ref _bindingRevision);
                Interlocked.Exchange(ref _lastSubmittedPose, null);
                Interlocked.Increment(ref _modeRevision);
                _written = new Written(_presetMode, 0, 0, 0, false);
                retired = _waiting; _waiting = null;
                SetInputStatus("Idle");
            }
            Retire(retired);
            ModeChanged?.Invoke(SelectedMode);
            RaiseTargetChanged();
            ManualInput?.Invoke();
        }
        private static void Retire(Request request) => request?.Result.TrySetResult(new GimbalRequestResult(
            GimbalRequestOutcome.NotSent, "Gimbal input was retired; no command was sent."));
        private static void RaiseTargetChanged()
        {
            if (TargetChanged == null) { return; }
            float pitch, roll;
            lock (StateGate) { var target = Target(); pitch = target.Pitch; roll = target.Roll; }
            TargetChanged?.Invoke(pitch, roll);
        }
        private static float ClampTarget(string name, float value) => ClampTarget(OutputController.GimbalAxes, name, value);
        private static float ClampTarget(IReadOnlyList<ServoGimbalAxis> axes, string name, float value)
        {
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
            SetWrittenAngles(new GimbalDispatch(axis.Axis, angle));
        }
        public static void SetTargetAngles(float pitchDeg, float rollDeg)
        {
            if (!Finite(pitchDeg) || !Finite(rollDeg))
            {
                return;
            }
            SetWrittenAngles(new GimbalDispatch(null, ClampTarget("Pitch", pitchDeg), ClampTarget("Roll", rollDeg), 0));
        }
        // A command of a different NOMAD control moves these axes. It ends each gimbal request before it.
        private static void SetWrittenAngles(GimbalDispatch angles)
        {
            Request retired;
            lock (StateGate)
            {
                Interlocked.Increment(ref _manualRevision);
                NextRevision(false);
                _written = _written.With(angles);
                retired = _waiting; _waiting = null;
            }
            Retire(retired);
            ManualInput?.Invoke();
            RaiseTargetChanged();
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
            if (generation != OutputController.Generation) { return; }
            float degrees = GimbalCommand.ClampRate(rate) * dt;
            var axes = OutputController.GimbalAxes;
            Move(from =>
            {
                GimbalCommand.IntegrateStick(from.Pitch, from.Roll, stickX, stickY, GimbalCommand.ClampRate(rate), dt,
                    out float pitch, out float roll);
                if (axes?.Count > 0)
                {
                    pitch = ClampTarget(axes, "Pitch", from.Pitch + stickY * degrees);
                    roll = ClampTarget(axes, "Roll", from.Roll - stickX * degrees);
                }
                return (pitch, roll, ClampTarget(axes, "Yaw", from.Yaw));
            }, true, axes?.Count > 0, send, generation, binding);
        }
        public static void SetMode(MountMode mode)
        {
            _ = SetModeAsync(mode);
        }
        internal static void ApplyScreenStick(float x, float y, float dt, bool send)
        {
            if (!Finite(dt) || dt <= 0 || dt > .5f) { return; }
            MoveScreenTarget(x, y, _maxRateDegSec * dt, true, send);
        }
        internal static void NudgeScreenTarget(float x, float y, float degrees) =>
            MoveScreenTarget(x, y, degrees, false, true);
        private static void MoveScreenTarget(float x, float y, float amount, bool stick, bool send)
        {
            if (!Finite(amount) || amount <= 0 || amount > MAX_MAX_RATE_DEG_SEC ||
                !GimbalCommand.TryMapScreenAxes(ScreenHorizontalAxis, ScreenVerticalAxis,
                    ScreenHorizontalInverted, ScreenVerticalInverted, x, y, out float dp, out float dr, out float dy) ||
                (dp == 0 && dr == 0 && dy == 0)) { return; }
            long generation = OutputController.Generation, binding = BindingRevision;
            var axes = OutputController.GimbalAxes;
            Move(from => (ClampTarget(axes, "Pitch", from.Pitch + dp * amount), ClampTarget(axes, "Roll", from.Roll + dr * amount),
                ClampTarget(axes, "Yaw", from.Yaw + dy * amount)), stick, axes?.Count > 0, send, generation, binding);
        }
        // A movement always stops tracking, but it can be refused. A refused one changes no request and no target.
        // A stick needs MAVLink targeting; an arrow key selects it. Without send, it only stops tracking.
        private static void Move(Func<(float Pitch, float Roll, float Yaw), (float Pitch, float Roll, float Yaw)> step,
            bool stick, bool servo, bool send, long generation, long binding)
        {
            Request request = null, replaced = null;
            bool start = false;
            lock (StateGate)
            {
                if (binding != _bindingRevision) { return; }
                Interlocked.Increment(ref _manualRevision);
                var from = Target();
                var to = step(from);
                if (!send) { }
                else if ((LiveInput(_waiting) && _waiting.Click) || (LiveInput(_running) && _running.Click))
                { SetInputStatus("A gimbal click is in progress; the movement was not sent."); }
                else if (stick && _written.Mode != MountMode.MavlinkTargeting)
                { SetInputStatus("Select MAVLink Tgt first; the gimbal was not moved."); }
                // A servo gimbal at its limit has the command already.
                else if (!servo || !to.Equals(from))
                {
                    request = new Request { Pitch = to.Pitch, Roll = to.Roll, Yaw = to.Yaw, Stick = stick,
                        Generation = generation, Binding = binding, Revision = NextRevision(stick) };
                    start = Enqueue(request, out replaced);
                }
            }
            Begin(request, replaced, start);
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
            long generation, long manualRevision, Func<bool> inputStillCurrent, string videoInputName = null)
        {
            var request = new Request { Pitch = pitch, Roll = 0, Yaw = yaw, Generation = generation, Binding = BindingRevision,
                Revision = Interlocked.Read(ref _modeRevision), VideoInputName = videoInputName, TrackingClaim = CurrentTrackingClaim,
                InputStillCurrent = () => manualRevision == ManualRevision && inputStillCurrent?.Invoke() == true };
            if (!request.Current()) { Retire(request); return request.Result.Task; }
            lock (StateGate)
            {
                // The next video frame makes a better target, so this one does not wait.
                if (_inflight != 0)
                {
                    return Task.FromResult(new GimbalRequestResult(GimbalRequestOutcome.Busy,
                        "A gimbal command is already in progress."));
                }
                _inflight = 1; _running = request;
            }
            _ = RunAsync(request);
            return request.Result.Task;
        }
        // In StateGate.
        private static long NextRevision(bool stick)
        {
            // Continuous samples must let an admitted pose finish its remaining servo axes.
            if (stick && _modeRevision == _rateRevision) { return _modeRevision; }
            long revision = Interlocked.Increment(ref _modeRevision);
            if (stick) { _rateRevision = revision; }
            return revision;
        }
        private static Task<GimbalRequestResult> SendManualAsync(MountMode mode, float? pitch, float? roll, float yaw = 0)
        {
            var request = new Request { Mode = mode, Pitch = pitch, Roll = roll, Yaw = yaw, Click = true,
                Generation = OutputController.Generation };
            Request replaced;
            bool start;
            lock (StateGate)
            {
                Interlocked.Increment(ref _manualRevision);
                request.Binding = _bindingRevision;
                request.Revision = NextRevision(false);
                start = Enqueue(request, out replaced);
                if (!start) { SetInputStatus("Waiting for the gimbal command in progress."); }
            }
            Begin(request, replaced, start);
            return request.Result.Task;
        }
        // In StateGate. One request at a time: during it, only the newest operator request waits.
        private static bool Enqueue(Request request, out Request replaced)
        {
            replaced = _waiting;
            if (_inflight != 0) { _waiting = request; return false; }
            _inflight = 1; _running = request;
            return true;
        }
        private static void Begin(Request request, Request replaced, bool start)
        {
            replaced?.Result.TrySetResult(new GimbalRequestResult(GimbalRequestOutcome.NotSent,
                "A newer gimbal input replaced this command; it was not sent."));
            try { ManualInput?.Invoke(); }
            finally
            {
                if (start) { _ = RunAsync(request); }
                else if (request != null) { _ = ExpireAsync(request); }
            }
            if (request != null) { RaiseTargetChanged(); }
        }
        // The operator does not expect a movement from an old click or stick.
        private const int MaximumWaitMilliseconds = 3000;
        private static async Task ExpireAsync(Request request)
        {
            await Task.Delay(MaximumWaitMilliseconds).ConfigureAwait(false);
            var result = new GimbalRequestResult(GimbalRequestOutcome.NotSent,
                "The gimbal command before this one took more than 3 s; this one was not sent.");
            lock (StateGate)
            {
                if (!ReferenceEquals(_waiting, request)) { return; }
                _waiting = null;
                SetInputStatus(result.Message);
            }
            Log.Warn(result.Message);
            request.Result.TrySetResult(result);
            RaiseTargetChanged();
        }
        // A pause of one joystick sample, so that a payload command can use the link while the stick is held.
        private const int StickPauseMilliseconds = 50;
        private static async Task RunAsync(Request request)
        {
            while (request != null)
            {
                GimbalRequestResult result;
                bool accepted = false;
                try
                {
                    result = request.Pitch.HasValue && request.Mode != MountMode.MavlinkTargeting
                        ? new GimbalRequestResult(GimbalRequestOutcome.NotSent, "Angle targets require MAVLink targeting.")
                        : await OutputController.SendGimbalTargetAsync((int)request.Mode, request.Pitch, request.Roll, request.Yaw,
                            request.Generation, request.Current, request.VideoInputName, request.TrackingClaim,
                            (sent, written) => OnWritten(request, sent, written)).ConfigureAwait(false);
                    accepted = result.Submitted && request.Generation == OutputController.Generation && request.Current();
                }
                catch (Exception error)
                { result = new GimbalRequestResult(GimbalRequestOutcome.Unknown, "Gimbal request failed: " + error.Message); }
                if (!result.Submitted && result.Outcome != GimbalRequestOutcome.Busy) { Log.Warn(result.Message); }
                bool more, pause;
                lock (StateGate)
                {
                    // An answer about the aircraft or camera before a change says nothing about the new one.
                    if (request.Binding == _bindingRevision) { Finish(request, result, accepted); }
                    _running = null;
                    more = _waiting != null;
                    pause = _waiting?.Stick == true;
                    if (!more) { _inflight = 0; }
                }
                request.Result.TrySetResult(result);
                RaiseTargetChanged();
                if (!more) { return; }
                if (pause) { await Task.Delay(StickPauseMilliseconds).ConfigureAwait(false); }
                lock (StateGate)
                {
                    request = _running = _waiting;
                    _waiting = null;
                    if (request == null) { _inflight = 0; }
                }
            }
        }
        // In StateGate.
        private static void Finish(Request request, GimbalRequestResult result, bool accepted)
        {
            if (result.Outcome != GimbalRequestOutcome.Busy)
            {
                Interlocked.Exchange(ref _lastSubmittedPose, accepted && request.Pitch.HasValue
                    ? new SubmittedPose(request.Generation, request.Pitch.Value, request.Roll.Value, request.Yaw,
                        Stopwatch.GetTimestamp(), request.Revision) : null);
            }
            LastCommandStatus = result.Message;
            // A newer click or movement has its own answer.
            if (LiveInput(request) && _waiting == null) { LastInputStatus = result.Message; }
        }
        // written is false when the aircraft or Mission Planner refused the command that was written just before.
        private static void OnWritten(Request request, GimbalDispatch sent, bool written)
        {
            bool modeChanged;
            lock (StateGate)
            {
                if (request.Binding != _bindingRevision) { return; }
                var before = _written;
                if (written) { request.Before = before; request.After = _written = before.With(sent); }
                else if (ReferenceEquals(before, request.After)) { _written = request.Before; }
                modeChanged = before.Mode != _written.Mode;
            }
            if (modeChanged) { ModeChanged?.Invoke(SelectedMode); }
        }
        private static bool Finite(float value) => !float.IsNaN(value) && !float.IsInfinity(value);
    }
}
