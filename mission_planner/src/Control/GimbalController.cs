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
        // What NOMAD wrote last on this binding. The aircraft can have lost it, and it is never measured. An angle is NaN
        // while nobody knows it: NOMAD did not write it yet, a different mode moved the gimbal, or a payload moved the output
        // outside the calibration.
        private sealed class Written
        {
            private readonly MountMode _preset;
            // The last command for the mode and for each axis. Null before the first one on this connection.
            private readonly GimbalDispatch _mode, _pitch, _roll, _yaw;
            internal MountMode Mode => (MountMode)(_mode?.Mode ?? (int)_preset);
            internal float Pitch => (float)(_pitch?.Pitch ?? double.NaN);
            internal float Roll => (float)(_roll?.Roll ?? double.NaN);
            internal float Yaw => (float)(_yaw?.Yaw ?? double.NaN);
            internal Written(MountMode preset, GimbalDispatch mode = null, GimbalDispatch pitch = null,
                GimbalDispatch roll = null, GimbalDispatch yaw = null)
            { _preset = preset; _mode = mode; _pitch = pitch; _roll = roll; _yaw = yaw; }
            // In each other mode the autopilot or the RC transmitter moves the gimbal, so no angle is known after it.
            internal Written With(GimbalDispatch sent)
            {
                bool all = sent.Mode.HasValue && sent.Mode != (int)MountMode.MavlinkTargeting;
                return new Written(_preset, sent.Mode.HasValue ? sent : _mode, all || sent.Pitch.HasValue ? sent : _pitch,
                    all || sent.Roll.HasValue ? sent : _roll, all || sent.Yaw.HasValue ? sent : _yaw);
            }
            internal bool Has(GimbalDispatch sent) => sent != null && (_pitch == sent || _yaw == sent);
            // Takes back a refused command, but not an axis that a different command wrote after it.
            internal Written Without(GimbalDispatch sent, Written before) => new Written(_preset,
                _mode == sent ? before._mode : _mode, _pitch == sent ? before._pitch : _pitch,
                _roll == sent ? before._roll : _roll, _yaw == sent ? before._yaw : _yaw);
        }
        // Before the first command: the mode of the profile, and 0 for an axis that this gimbal does not have.
        private static Written _start = new Written(MountMode.MavlinkTargeting);
        private static Written _written = _start;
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
            // A click is a mode, Center or Look Down. A movement (stick or arrow key) never replaces it. Automatic is
            // tracking or an OperatorCheck: it never waits.
            internal bool Click, Stick, Automatic;
            internal Func<bool> InputStillCurrent;
            internal string VideoInputName;
            internal long? TrackingClaim;
            // Sent, and nothing changed before the answer.
            internal bool Accepted;
            internal SubmittedPose PoseBefore;
            internal long Began;
            // Ends when the operator does not expect a movement from this input any more.
            internal Task Deadline;
            internal readonly TaskCompletionSource<GimbalRequestResult> Result =
                new TaskCompletionSource<GimbalRequestResult>(TaskCreationOptions.RunContinuationsAsynchronously);
            internal bool Current() => Revision == Interlocked.Read(ref _modeRevision) &&
                InputStillCurrent?.Invoke() != false && (!TrackingClaim.HasValue || TrackingClaim.Value == CurrentTrackingClaim);
        }

        // The target on the screen: that of the newest operator request that runs or waits, or else the last command.
        public static float TargetPitchDeg { get { lock (StateGate) { return Target().Pitch; } } }
        public static float TargetRollDeg { get { lock (StateGate) { return Target().Roll; } } }
        public static float TargetYawDeg { get { lock (StateGate) { return Target().Yaw; } } }
        // The mode that NOMAD wrote last, or the preset of the profile. It is never an observed mode.
        public static MountMode SelectedMode { get { lock (StateGate) { return _written.Mode; } } }

        internal const string UnknownAngle = "The gimbal angle is not known. Click Center or Look Down first.";
        // The last angles that NOMAD wrote, for work that starts from them. Returns false with the reason while an operator
        // request runs or waits, and while an angle is not known.
        internal static bool TryWrittenTarget(out float pitch, out float roll, out float yaw, out string refusal)
        {
            lock (StateGate)
            {
                pitch = _written.Pitch; roll = _written.Roll; yaw = _written.Yaw;
                bool input = _waiting != null || (_running != null && !_running.Automatic);
                refusal = input ? "Wait for the end of the gimbal command, then try again." :
                    float.IsNaN(pitch + roll + yaw) ? UnknownAngle :
                    Ticks() < _awayUntil ? AwayFromCommand : null;
                return refusal == null;
            }
        }
        // More than the error of a mount that holds its command. A smaller limit would let that error change the command.
        internal const float AwayDegrees = 5;
        // The last change of the written angles, and the end of the time in which a report shows the mount away from them.
        private static long _changed, _awayUntil;
        private static GimbalDispatch _report;
        private const string AwayFromCommand =
            "The gimbal is not at its last command. Wait some seconds, or click Center.";
        // The newest report, and the one at the last command. The aircraft does not acknowledge a mount command, so nothing
        // tells how late the reports are. A mount that still stands where it was at the command did not get it yet. After
        // 5 s, which is longer than the delay of a usable link, the command was lost or the mount cannot go there.
        private static (float Pitch, float? Yaw)? _seen, _before;
        private static bool Near((float Pitch, float? Yaw) at, float pitch, float? yaw) =>
            Math.Abs(at.Pitch - pitch) <= AwayDegrees && (at.Yaw == null || yaw == null || Math.Abs(GeoMath.Wrap(at.Yaw.Value - yaw.Value)) <= AwayDegrees);
        internal static bool FromReport { get { lock (StateGate) { return _written.Has(_report); } } }
        // A fresh attitude report of an autopilot mount, in the frames of DO_MOUNT_CONTROL. It did not change since the given
        // time, or this time is null. The RC transmitter, a mission or a different station can move the mount, so a mount
        // that stands away from the last command gives the angles for the next movement. Without a yaw (straight down), only
        // the pitch counts, and the last yaw stays. A known roll stays: a mount without a roll axis reports the roll of the aircraft.
        // limit: -1 or 1 when the mount is at its lower or upper pitch limit. A command beyond it has its effect then.
        internal static void Observe(long binding, long? since, float pitch, float? yaw, int limit = 0)
        {
            lock (StateGate)
            {
                if (binding != _bindingRevision) { return; }
                if (limit != 0 && limit * (_written.Pitch - pitch) > 0) { pitch = _written.Pitch; }
                _seen = (pitch, yaw);
                if (_before.HasValue && !Near(_before.Value, pitch, yaw)) { _before = null; }
                if (_running != null || _waiting != null || _written.Mode != MountMode.MavlinkTargeting) { return; }
                bool near = Near((_written.Pitch, _written.Yaw), pitch, yaw);
                // The mount can also end an earlier travel first.
                if (near || since == null || since < _changed + Stopwatch.Frequency ||
                    (_before.HasValue && Ticks() < _changed + 5 * Stopwatch.Frequency))
                { _awayUntil = near ? 0 : Ticks() + Stopwatch.Frequency / 2; return; }
                _awayUntil = 0;
                _report = new GimbalDispatch(null, pitch, float.IsNaN(_written.Roll) ? 0 : _written.Roll, yaw ?? _written.Yaw);
                _written = _written.With(_report);
            }
            RaiseTargetChanged();
        }
        private static bool LiveInput(Request request) => request != null && !request.Automatic &&
            request.Revision == _modeRevision;
        // In StateGate. A click or an arrow key that has no answer yet.
        private static bool LivePress() => (LiveInput(_waiting) && !_waiting.Stick) || (LiveInput(_running) && !_running.Stick);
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
            // The time is that of the acknowledgement. Without it, the time of the write: a stream of servo positions waits for none.
            internal bool Acknowledged { get; }
            internal SubmittedPose(long generation, float pitch, float roll, float yaw, long ticks, long revision, bool acknowledged)
            {
                Generation = generation; Pitch = pitch; Roll = roll; Yaw = yaw;
                SubmittedTicks = ticks; Revision = revision; Acknowledged = acknowledged;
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
        // The reason when a click or a key was not sent or has no good answer, and one time for each held stick.
        internal static event Action<string> InputRefused;
        private static long _stickTicks;
        private static bool _stickReported;
        // In StateGate. True when the operator gets a notification.
        private static bool MustReport(bool stick)
        {
            if (!stick) { return true; }
            bool first = !_stickReported;
            _stickReported = true;
            return first;
        }
        internal static void ApplyProfile(NOMADConfig config)
        {
            var axes = config.SelectedGimbalAxes;
            bool servo = axes?.Count > 0;
            GimbalDispatch Missing(string name) => servo && !axes.Any(axis => axis.Axis == name) ? new GimbalDispatch(name, 0) : null;
            _start = new Written(servo ? MountMode.MavlinkTargeting : (MountMode)config.GimbalMountMode, null,
                Missing("Pitch"), Missing("Roll"), Missing("Yaw"));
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
            bool lost;
            lock (StateGate)
            {
                lost = LivePress();
                Interlocked.Increment(ref _bindingRevision);
                Interlocked.Increment(ref _takenRevision);
                Interlocked.Exchange(ref _lastSubmittedPose, null);
                Interlocked.Increment(ref _modeRevision);
                _written = _start; _changed = Ticks(); _awayUntil = 0; _seen = _before = null;
                retired = _waiting; _waiting = null;
                SetInputStatus("Idle");
            }
            Retire(retired);
            RaiseModeChanged();
            RaiseTargetChanged();
            if (lost) { RaiseRefused("The aircraft, connection or settings changed during a gimbal command. Check the gimbal."); }
            RaiseManualInput();
        }
        private static void Retire(Request request) => request?.Result.TrySetResult(new GimbalRequestResult(
            GimbalRequestOutcome.NotSent, "Gimbal input was retired; no command was sent."));
        private static void RaiseManualInput() => Raise(() => ManualInput?.Invoke());
        private static void RaiseRefused(string reason) => Raise(() => InputRefused?.Invoke(reason));
        private static void RaiseTargetChanged() => Raise(() =>
        {
            float pitch, roll;
            lock (StateGate) { var target = Target(); pitch = target.Pitch; roll = target.Roll; }
            TargetChanged?.Invoke(pitch, roll);
        });
        private static void RaiseModeChanged() => Raise(() => ModeChanged?.Invoke(SelectedMode));
        // A subscriber that fails must not stop the requests that wait, or change the result of a command that was sent.
        private static void Raise(Action raise)
        {
            try { raise(); }
            catch (Exception error) { Log.Warn("A gimbal event failed: " + error.Message); }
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
        // The operator used a payload control on a gimbal output. This ends each gimbal request at once. The angle on the
        // screen changes when the command goes out (RecordServoWrite), because it can still be refused.
        internal static void NotifyServoInput(NOMADConfig config, int channel, int pwm)
        {
            if (!OutputController.IsCurrentProfile(config) ||
                config.SelectedGimbalAxes?.Any(item => item.Channel == channel) != true) { return; }
            EndInput();
        }
        // A payload command went out. The result takes it back, for a command that the aircraft refuses.
        internal static Action RecordServoWrite(NOMADConfig config, long binding, int channel, int pwm)
        {
            var axis = config.SelectedGimbalAxes?.FirstOrDefault(item => item.Channel == channel);
            if (axis == null) { return null; }
            // A payload Safe can be outside the calibration of the axis. It still moves the gimbal.
            var refused = Record(binding, new GimbalDispatch(axis.Axis, axis.TryAngle(pwm, out float angle) ? angle : double.NaN));
            if (refused == null) { return null; }
            // Tracking that started after the click on the payload started from the angle before this command.
            Interlocked.Increment(ref _manualRevision);
            Interlocked.Exchange(ref _lastSubmittedPose, null);
            RaiseManualInput();
            RaiseTargetChanged();
            return () => { refused(); RaiseTargetChanged(); };
        }
        // Changes when a payload control takes the gimbal, and for a new aircraft, connection or camera. A held stick or pad
        // must then go to its center first.
        internal static long TakenRevision => Interlocked.Read(ref _takenRevision);
        private static long _takenRevision;
        // The operator released a stick, or its input was lost. Its movement that still waits does not go out.
        internal static void EndStick()
        {
            Request retired = null;
            lock (StateGate)
            {
                if (_waiting?.Stick == true) { retired = _waiting; _waiting = null; }
                // Without an operator command in progress, no result comes for the line.
                if ((LastInputStatus == Waiting || LastInputStatus == NoAnswerYet) && !LiveInput(_running) && !LiveInput(_waiting))
                { SetInputStatus("The stick was released; its last movement was not sent."); }
            }
            if (retired == null) { return; }
            Retire(retired);
            RaiseTargetChanged();
        }
        // A payload control takes the gimbal.
        internal static void EndInput()
        {
            const string taken = "A payload control took a gimbal output. The gimbal command before it was stopped.";
            Request retired;
            bool lost;
            lock (StateGate)
            {
                lost = LivePress();
                // Also for a held stick: no result of its command comes for the line.
                if (LiveInput(_waiting) || LiveInput(_running)) { SetInputStatus(taken); }
                Interlocked.Increment(ref _takenRevision);
                Interlocked.Increment(ref _manualRevision);
                NextRevision(false);
                retired = _waiting; _waiting = null;
            }
            Retire(retired);
            RaiseManualInput();
            if (lost) { RaiseRefused(taken); }
            RaiseTargetChanged();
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
            bool start = false, report = false;
            string refusal = null;
            lock (StateGate)
            {
                if (binding != _bindingRevision) { return; }
                Interlocked.Increment(ref _manualRevision);
                var from = Target();
                var to = step(from);
                if (stick)
                {
                    // A stick that was still for 0.5 s starts a new movement.
                    long now = Ticks();
                    if (now - _stickTicks > Stopwatch.Frequency / 2) { _stickReported = false; }
                    _stickTicks = now;
                }
                if (send)
                {
                    // Arrow keys add to each other. A stick would take the place of a key, and its release would then delete both.
                    refusal = (stick ? LivePress() : (LiveInput(_waiting) && _waiting.Click) || (LiveInput(_running) && _running.Click))
                        ? "A gimbal click or key is in progress; the movement was not sent."
                        : stick && _written.Mode != MountMode.MavlinkTargeting
                        ? "Select MAVLink Tgt first; the gimbal was not moved."
                        : float.IsNaN(to.Pitch + to.Roll + to.Yaw) ? UnknownAngle : null;
                    if (refusal != null) { SetInputStatus(refusal); report = MustReport(stick); }
                    // An ACK that is lost can hold the link for 8 s. A stick that goes on in this time would move the target
                    // far from the gimbal, and the gimbal would then go the whole way at once.
                    else if (stick && _running != null && Ticks() - _running.Began > Stopwatch.Frequency / 5)
                    { SetInputStatus(NoAnswerYet); }
                    // NOMAD does not know that the gimbal is there, so it does not say so.
                    else if (servo && to.Equals(from))
                    { SetInputStatus("The last command is already at the limit. Move back from the limit to send it again."); }
                    else
                    {
                        request = new Request { Pitch = to.Pitch, Roll = to.Roll, Yaw = to.Yaw, Stick = stick,
                            Generation = generation, Binding = binding };
                        start = Enqueue(request, out replaced);
                    }
                }
            }
            Begin(request, replaced, start);
            if (report) { RaiseRefused(refusal); }
        }
        internal static Task<GimbalRequestResult> RequestScreenTargetAsync(float pitch, float roll, float yaw) =>
            SendManualAsync(MountMode.MavlinkTargeting, pitch, roll, yaw);
        // Straight down, or as far down as this gimbal goes. Roll and yaw stay; one that is not known goes to 0.
        internal static Task<GimbalRequestResult> LookDownAsync()
        {
            float roll = TargetRollDeg, yaw = TargetYawDeg;
            return RequestScreenTargetAsync(ClampTarget("Pitch", -90), float.IsNaN(roll) ? 0 : roll, float.IsNaN(yaw) ? 0 : yaw);
        }
        internal static Task<GimbalRequestResult> SetModeAsync(MountMode mode) => SendManualAsync(mode, null, null);
        internal static Task<GimbalRequestResult> RequestPitchRollTargetAsync(float pitch, float roll) =>
            SendManualAsync(SelectedMode, pitch, roll);
        internal static Task<GimbalRequestResult> SetModeAndTargetAsync(MountMode mode, float pitch, float roll) =>
            SendManualAsync(mode, pitch, roll);
        internal static Task<GimbalRequestResult> RequestTrackingTargetAsync(float pitch, float yaw,
            long generation, long manualRevision, Func<bool> inputStillCurrent, string videoInputName = null)
        {
            return SendIfIdle(new Request { Pitch = pitch, Roll = 0, Yaw = yaw, Automatic = true, Generation = generation,
                Binding = BindingRevision, Revision = Interlocked.Read(ref _modeRevision), VideoInputName = videoInputName,
                TrackingClaim = CurrentTrackingClaim,
                InputStillCurrent = () => manualRevision == ManualRevision && inputStillCurrent?.Invoke() == true });
        }
        // A movement that the operator starts and NOMAD drives in steps: the camera delay check and the airframe learning.
        // Its start is an operator input, so tracking stops. A later gimbal input, or a new aircraft, camera or tracking,
        // ends it: then it sends nothing more.
        internal sealed class OperatorCheck
        {
            private readonly long _generation, _binding, _claim, _revision, _manual;
            private readonly Func<string> _outside;
            private string _first;
            // The last target before the start, to go back to it.
            internal float Pitch { get; }
            internal float Roll { get; }
            internal float Yaw { get; }

            // outside: one more reason to stop, or null. Any thread calls it.
            // Returns null with the reason while a click or movement runs or waits, or while an angle is not known.
            internal static OperatorCheck TryStart(Func<string> outside, out string refusal)
            {
                long generation = OutputController.Generation;
                OperatorCheck check;
                lock (StateGate)
                {
                    if (!TryWrittenTarget(out float pitch, out float roll, out float yaw, out refusal)) { return null; }
                    check = new OperatorCheck(generation, pitch, roll, yaw, outside);
                }
                RaiseManualInput();
                return check;
            }
            private OperatorCheck(long generation, float pitch, float roll, float yaw, Func<string> outside)
            {
                Pitch = pitch; Roll = roll; Yaw = yaw; _outside = outside; _generation = generation;
                _binding = _bindingRevision; _claim = CurrentTrackingClaim;
                _manual = Interlocked.Increment(ref _manualRevision);
                _revision = NextRevision(false);
            }

            // The first reason that ended the movement, or null.
            internal string Stopped
            {
                get
                {
                    string reason = Volatile.Read(ref _first) ?? Reason();
                    return reason == null ? null : Interlocked.CompareExchange(ref _first, reason, null) ?? reason;
                }
            }
            private string Reason() => _generation != OutputController.Generation ?
                "the aircraft, its connection or the saved settings changed" :
                _binding != BindingRevision ? "the gimbal profile changed" :
                _manual != ManualRevision ? "manual gimbal input" :
                _claim != CurrentTrackingClaim ? "gimbal tracking started" : _outside?.Invoke();

            // Never waits. NotSent after the end of the movement, Busy during a different command.
            internal Task<GimbalRequestResult> SendAsync(float pitch, float roll, float yaw) => SendIfIdle(new Request
            {
                Pitch = pitch, Roll = roll, Yaw = yaw, Automatic = true, Generation = _generation, Binding = _binding,
                Revision = _revision, InputStillCurrent = () => Stopped == null,
            });
        }
        private static Task<GimbalRequestResult> SendIfIdle(Request request)
        {
            if (!request.Current()) { Retire(request); return request.Result.Task; }
            lock (StateGate)
            {
                // The next video frame or step makes a better target, so this one does not wait.
                if (_inflight != 0)
                {
                    return Task.FromResult(new GimbalRequestResult(GimbalRequestOutcome.Busy,
                        "A gimbal command is already in progress."));
                }
                _inflight = 1; SetRunning(request);
            }
            _run = RunAsync(request);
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
                start = Enqueue(request, out replaced);
            }
            Begin(request, replaced, start);
            return request.Result.Task;
        }
        // In StateGate. One request at a time: during it, only the newest operator request waits.
        private static bool Enqueue(Request request, out Request replaced)
        {
            long before = _modeRevision;
            request.Revision = NextRevision(request.Stick);
            request.Deadline = Pause(MaximumWaitMilliseconds);
            replaced = _waiting;
            bool start = _inflight == 0;
            // The later samples of a held stick keep the result of the sample before them.
            if (request.Revision != before) { SetInputStatus(start ? Sending : Waiting); }
            if (start) { _inflight = 1; SetRunning(request); } else { _waiting = request; }
            return start;
        }
        // In StateGate.
        private static void SetRunning(Request request)
        {
            _running = request;
            if (request != null) { request.Began = Ticks(); }
        }
        private const string Sending = "Sending the gimbal command.";
        private const string Waiting = "Waiting for the gimbal command in progress.";
        private const string NoAnswerYet = "The last gimbal command has no answer yet; the stick waits.";
        // The request that runs, up to its last notification. A test waits for it.
        private static Task _run = Task.CompletedTask;
        private static void Begin(Request request, Request replaced, bool start)
        {
            replaced?.Result.TrySetResult(new GimbalRequestResult(GimbalRequestOutcome.NotSent,
                "A newer gimbal input replaced this command; it was not sent."));
            RaiseManualInput();
            if (start) { _run = RunAsync(request); }
            else if (request != null) { _ = ExpireAsync(request); }
            if (request != null) { RaiseTargetChanged(); }
        }
        private const int MaximumWaitMilliseconds = 3000;
        // A test has its own clock.
        internal static Func<int, Task> Pause = milliseconds => Task.Delay(milliseconds);
        internal static Func<long> Ticks = Stopwatch.GetTimestamp;
        private static async Task ExpireAsync(Request request)
        {
            await request.Deadline.ConfigureAwait(false);
            var result = new GimbalRequestResult(GimbalRequestOutcome.NotSent,
                "The gimbal command before this one took more than 3 s; this one was not sent.");
            bool report;
            lock (StateGate)
            {
                if (!ReferenceEquals(_waiting, request)) { return; }
                _waiting = null;
                SetInputStatus(result.Message);
                report = MustReport(request.Stick);
            }
            Log.Warn(result.Message);
            request.Result.TrySetResult(result);
            if (report) { RaiseRefused(result.Message); }
            RaiseTargetChanged();
        }
        // A pause of one joystick sample before a request that waited, so that a payload command can use the link.
        private const int PauseMilliseconds = 50;
        // A click or an arrow key waits for a free link. After a stick sample comes the next one, so it does not wait.
        private static async Task<GimbalRequestResult> SendAsync(Request request)
        {
            while (true)
            {
                try
                {
                    var result = request.Pitch.HasValue && request.Mode != MountMode.MavlinkTargeting
                        ? new GimbalRequestResult(GimbalRequestOutcome.NotSent, "Angle targets require MAVLink targeting.")
                        : await OutputController.SendGimbalTargetAsync((int)request.Mode, request.Pitch, request.Roll, request.Yaw,
                            request.Generation, request.Current, request.VideoInputName, request.TrackingClaim,
                            sent => Record(request.Binding, sent)).ConfigureAwait(false);
                    request.Accepted = result.Submitted && request.Generation == OutputController.Generation && request.Current();
                    if (result.Outcome != GimbalRequestOutcome.Busy || request.Stick || request.Automatic || !request.Current())
                    { return result; }
                }
                catch (Exception error)
                { return new GimbalRequestResult(GimbalRequestOutcome.Unknown, "Gimbal request failed: " + error.Message); }
                if (request.Deadline.IsCompleted)
                {
                    return new GimbalRequestResult(GimbalRequestOutcome.Busy,
                        "Mission Planner was busy for 3 s; the gimbal command was not sent.");
                }
                lock (StateGate)
                { if (LiveInput(request)) { SetInputStatus("Mission Planner is busy; the gimbal command waits."); } }
                await Pause(PauseMilliseconds).ConfigureAwait(false);
            }
        }
        private static async Task RunAsync(Request request)
        {
            while (request != null)
            {
                // From here to the answer nobody knows the pose. Tracking makes small steps without an answer, so its last
                // pose stays.
                if (!request.TrackingClaim.HasValue)
                { request.PoseBefore = Interlocked.Exchange(ref _lastSubmittedPose, null); }
                var result = await SendAsync(request).ConfigureAwait(false);
                if (!result.Submitted && result.Outcome != GimbalRequestOutcome.Busy) { Log.Warn(result.Message); }
                bool more, report;
                lock (StateGate)
                {
                    // An answer about the aircraft or camera before a change says nothing about the new one.
                    report = request.Binding == _bindingRevision && Finish(request, result);
                    _running = null;
                    more = _waiting != null;
                    if (!more) { _inflight = 0; }
                }
                request.Result.TrySetResult(result);
                if (report) { RaiseRefused(result.Message); }
                RaiseTargetChanged();
                if (!more) { return; }
                await Pause(PauseMilliseconds).ConfigureAwait(false);
                lock (StateGate)
                {
                    request = _waiting;
                    _waiting = null;
                    SetRunning(request);
                    if (request == null) { _inflight = 0; }
                    else if (LiveInput(request) && !request.Stick) { SetInputStatus(Sending); }
                }
            }
        }
        // In StateGate. True when the operator gets a notification.
        private static bool Finish(Request request, GimbalRequestResult result)
        {
            if (result.Outcome != GimbalRequestOutcome.Busy)
            {
                Interlocked.Exchange(ref _lastSubmittedPose, request.Accepted && request.Pitch.HasValue
                    ? new SubmittedPose(request.Generation, request.Pitch.Value, request.Roll.Value, request.Yaw,
                        Stopwatch.GetTimestamp(), request.Revision, result.AcknowledgedTicks.HasValue) : null);
            }
            // Nothing went out, so the pose before it is still true.
            else if (request.PoseBefore != null)
            { Interlocked.CompareExchange(ref _lastSubmittedPose, request.PoseBefore, null); }
            LastCommandStatus = result.Message;
            // A newer input has its own answer.
            if (!LiveInput(request)) { return false; }
            LastInputStatus = result.Message;
            return !result.Submitted && MustReport(request.Stick);
        }
        // Records a command that went out. The result takes it back, for a command that was refused.
        internal static Action Record(long binding, GimbalDispatch sent)
        {
            Written before = null;
            void Change(Func<Written, Written> next)
            {
                bool modeChanged;
                lock (StateGate)
                {
                    if (binding != _bindingRevision) { return; }
                    before = before ?? _written;
                    var changed = next(_written);
                    modeChanged = changed.Mode != _written.Mode;
                    _written = changed; _changed = Ticks(); _awayUntil = 0; _before = _seen;
                }
                if (modeChanged) { RaiseModeChanged(); }
            }
            Change(written => written.With(sent));
            return before == null ? (Action)null : () => Change(written => written.Without(sent, before));
        }
        private static bool Finite(float value) => !float.IsNaN(value) && !float.IsInfinity(value);
    }
}
