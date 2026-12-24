// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using NOMAD.MissionPlanner;

// Native host doubles exercise dispatch and identity fences without aircraft or MP application state.
public class MAVLink
{
    public enum MAV_CMD { DO_MOUNT_CONFIGURE, DO_SET_SERVO }
}
namespace MissionPlanner
{
    public static class MainV2 { public static MAVLinkInterface comPort; }
    public sealed class TestStream { public bool IsOpen = true; }
    public sealed class MAVLinkInterface
    {
        public TestStream BaseStream = new TestStream();
        public int sysidcurrent = 4, compidcurrent = 2;
        public bool ReadOnly, logreadmode, giveComport;
        public event EventHandler MavChanged;
        public event EventHandler CommsClose;
        public Func<Task<bool>> Configure = () => Task.FromResult(true);
        public readonly ManualResetEventSlim ConfigureEntered = new ManualResetEventSlim();
        public int Modes, Targets;
        // Each mount command in its order: the mode, or -1 for angles.
        public readonly List<int> Mounts = new List<int>();
        public readonly List<(int Channel, int Pwm)> ServoTargets = new List<(int Channel, int Pwm)>();
        public readonly List<bool> ServoAcknowledgements = new List<bool>();
        public byte LastSystem, LastComponent;
        public double Pitch, Roll, Yaw;
        public Action TargetDispatched;
        public bool AcknowledgementRequested;
        public void Close() { CommsClose?.Invoke(this, EventArgs.Empty); }
        public void Select() { MavChanged?.Invoke(this, EventArgs.Empty); }
        public Task<bool> doCommandAsync(byte system, byte component, MAVLink.MAV_CMD command,
            float p1, float p2, float p3, float p4, float p5, float p6, float p7, bool requireack)
        {
            if (command == MAVLink.MAV_CMD.DO_SET_SERVO)
            { ServoTargets.Add(((int)p1, (int)p2)); ServoAcknowledgements.Add(requireack); }
            else { Modes++; Mounts.Add((int)p1); }
            LastSystem = system;
            LastComponent = component;
            AcknowledgementRequested = requireack;
            ConfigureEntered.Set();
            // Mission Planner clears the flag after a command without ACK, also when another request set it.
            if (!requireack) { giveComport = false; }
            if (command == MAVLink.MAV_CMD.DO_SET_SERVO && !requireack) { return Task.FromResult(true); }
            return Configure();
        }
        public void setMountControl(byte system, byte component, double pitch, double roll, double yaw, bool coordinates)
        {
            Targets++; Mounts.Add(-1);
            LastSystem = system;
            LastComponent = component;
            Pitch = pitch;
            Roll = roll;
            Yaw = yaw;
            TargetDispatched?.Invoke();
        }
    }
}
namespace NOMAD.MissionPlanner
{
    public sealed class NOMADConfig
    {
        public int GimbalMountMode = 2;
        public float JoystickGimbalMaxRateDegSec = 60;
        public string JoystickGimbalHorizontalAxis = "Yaw", JoystickGimbalVerticalAxis = "Pitch";
        public bool JoystickGimbalHorizontalInverted, JoystickGimbalVerticalInverted;
        public bool GimbalArrowKeysEnabled;
        public string SelectedVideoInputName = "";
        public IReadOnlyList<ServoGimbalAxis> SelectedGimbalAxes { get; set; }
    }
    public sealed class NOMADProfiles
    {
        public sealed class Profile { public NOMADConfig Config = new NOMADConfig(); }
        public Profile Selected = new Profile();
        // Like the real one: a failed write does not throw. It gives a report.
        public Action Write = () => { };
        public string Report = "";
        public void SaveChoice(string done)
        {
            try { Write(); Report = ""; }
            catch (System.IO.IOException error) { Report = done + " " + error.Message; }
        }
    }
    internal static class TerminationController { internal static bool FirstFrameWaits => false; }
    public static class Log { public static void Warn(string message) { } }
}
internal static class NativeOutputTests
{
    private static MissionPlanner.MAVLinkInterface Reset()
    {
        OutputController.Shutdown();
        var connection = new MissionPlanner.MAVLinkInterface();
        MissionPlanner.MainV2.comPort = connection;
        var config = new NOMADConfig();
        OutputController.Initialize(config);
        GimbalController.ApplyProfile(config);
        return connection;
    }
    // NOMAD knows the angles, as after Center. Sends nothing.
    private static void Known() => GimbalController.Record(GimbalController.BindingRevision, new GimbalDispatch(null, 0, 0, 0));
    // An operator input that sends nothing.
    private static void OperatorInput() => GimbalController.ApplyStick(1, 0, .05f, false);
    // The pauses, the deadlines and the time of the gimbal requests go on when the test says so, not with the speed of the PC.
    private sealed class TestClock : IDisposable
    {
        private readonly List<(int Milliseconds, TaskCompletionSource<bool> End)> _pauses =
            new List<(int, TaskCompletionSource<bool>)>();
        private readonly Func<int, Task> _before = GimbalController.Pause;
        private long _now = Stopwatch.GetTimestamp();
        internal TestClock() { GimbalController.Pause = Wait; GimbalController.Ticks = () => _now; }
        internal void Advance(int milliseconds) => _now += milliseconds * Stopwatch.Frequency / 1000;
        // Ends each pause until no request runs or waits.
        internal void Drain()
        {
            var inflight = typeof(GimbalController).GetField("_inflight",
                System.Reflection.BindingFlags.Static | System.Reflection.BindingFlags.NonPublic);
            Require(SpinWait.SpinUntil(() => { End(50); return (int)inflight.GetValue(null) == 0; }, 5000),
                "The gimbal requests did not end");
            DrainGimbal();
        }
        private Task Wait(int milliseconds)
        {
            // The work after the pause runs in End, so that a deadline is complete, with its notification, when End returns.
            var end = new TaskCompletionSource<bool>();
            lock (_pauses) { _pauses.Add((milliseconds, end)); }
            return end.Task;
        }
        internal int Count(int milliseconds)
        { lock (_pauses) { return _pauses.Count(pause => pause.Milliseconds == milliseconds); } }
        internal void Expect(int milliseconds, string diagnostic) =>
            Require(SpinWait.SpinUntil(() => Count(milliseconds) > 0, 5000), diagnostic);
        internal void End(int milliseconds)
        {
            List<TaskCompletionSource<bool>> ends;
            lock (_pauses)
            {
                ends = _pauses.Where(pause => pause.Milliseconds == milliseconds).Select(pause => pause.End).ToList();
                _pauses.RemoveAll(pause => pause.Milliseconds == milliseconds);
            }
            ends.ForEach(end => end.SetResult(true));
        }
        internal void EndOldest(int milliseconds)
        {
            TaskCompletionSource<bool> end;
            lock (_pauses)
            {
                int index = _pauses.FindIndex(pause => pause.Milliseconds == milliseconds);
                Require(index >= 0, "The test clock has no pause of " + milliseconds + " ms");
                end = _pauses[index].End; _pauses.RemoveAt(index);
            }
            end.SetResult(true);
        }
        public void Dispose()
        { GimbalController.Pause = _before; GimbalController.Ticks = Stopwatch.GetTimestamp; End(3000); End(50); }
    }
    private static GimbalRequestResult Send(long? generation = null, Func<bool> current = null,
        double pitch = -12, double roll = 7) => Complete(OutputController.SendGimbalTargetAsync(2, pitch, roll, 0,
            generation ?? OutputController.Generation, current));
    private static void Require(bool condition, string diagnostic)
    {
        if (!condition) { throw new Exception(diagnostic); }
    }
    private static GimbalRequestResult Complete(Task<GimbalRequestResult> task)
    {
        Require(task.Wait(TimeSpan.FromSeconds(2)), "Gimbal request did not finish within two seconds");
        return task.GetAwaiter().GetResult();
    }
    // Null if the request did not end in this time.
    private static GimbalRequestResult Complete(Task<GimbalRequestResult> task, int milliseconds) =>
        task.Wait(milliseconds) ? task.Result : null;
    private static void WaitForConfigure(MissionPlanner.MAVLinkInterface connection) =>
        Require(connection.ConfigureEntered.Wait(2000), "Native configure did not enter within two seconds");
    private static void DrainGimbal()
    {
        var inflight = typeof(GimbalController).GetField("_inflight",
            System.Reflection.BindingFlags.Static | System.Reflection.BindingFlags.NonPublic);
        Require(SpinWait.SpinUntil(() => (int)inflight.GetValue(null) == 0, 2000),
            "Fire-and-forget gimbal request did not finish within two seconds");
        // The notification comes after the result.
        var run = (Task)typeof(GimbalController).GetField("_run",
            System.Reflection.BindingFlags.Static | System.Reflection.BindingFlags.NonPublic).GetValue(null);
        Require(run.Wait(2000), "The notification of a gimbal request did not end within two seconds");
    }
    private static void BlockingNativeHelpers()
    {
        foreach (bool mount in new[] { false, true })
        {
            var connection = Reset();
            int caller = Thread.CurrentThread.ManagedThreadId;
            using (var entered = new ManualResetEventSlim())
            using (var release = new ManualResetEventSlim())
            {
                Action block = () =>
                {
                    Require(Thread.CurrentThread.ManagedThreadId != caller, "Native helper ran on its caller thread");
                    entered.Set();
                    Require(release.Wait(5000), "Blocking native fixture was not released");
                };
                if (mount) { connection.TargetDispatched = block; }
                else { connection.Configure = () => { block(); return Task.FromResult(true); }; }
                var watch = Stopwatch.StartNew();
                var pending = Track();
                Require(watch.ElapsedMilliseconds < 500, "Native helper blocked the gimbal request caller");
                try
                {
                    Require(entered.Wait(2000), "Blocking native helper did not enter");
                    var state = Task.Run(() => { OutputController.RefreshConnection(); return OutputController.Generation; });
                    Require(state.Wait(500), "Native helper held the UI-visible output lock");
                    Require(Send().Outcome == GimbalRequestOutcome.Busy, "Blocked native helper allowed another request");
                    OperatorInput();
                    OutputController.Shutdown();
                    OutputController.Initialize(new NOMADConfig());
                    Require(Send().Outcome == GimbalRequestOutcome.Busy,
                        "Retirement released a reservation still owned by a native helper");
                }
                finally { release.Set(); }
                var result = Complete(pending);
                Require(result.Outcome == (mount ? GimbalRequestOutcome.Submitted : GimbalRequestOutcome.Unknown) &&
                    connection.Targets == (mount ? 1 : 0) && GimbalController.LastSubmittedPose == null,
                    "Retired native completion replayed, published stale pose or claimed cancellation");
                Require(Send().Submitted, "Completed native helper retained its reservation");
            }
        }
    }
    private static void RefusesChangedTarget(Action<MissionPlanner.MAVLinkInterface> change, string scenario)
    {
        var connection = Reset();
        long captured = OutputController.Generation;
        change(connection);
        var result = Send(captured);
        Require(result.Outcome == GimbalRequestOutcome.NotSent && connection.Modes == 0 && connection.Targets == 0,
            scenario + " allowed retired input to dispatch");
    }
    private static Task<GimbalRequestResult> Track(float pitch = -12, float yaw = 7,
        Func<bool> current = null, long? generation = null, long? manualRevision = null) =>
        GimbalController.RequestTrackingTargetAsync(pitch, yaw, generation ?? OutputController.Generation,
            manualRevision ?? GimbalController.ManualRevision, current ?? (() => true));
    private static void TrackingAngles()
    {
        var connection = Reset();
        long revision = GimbalController.ManualRevision;
        var result = Complete(Track());
        Require(result.Submitted && connection.Pitch == -1200 && connection.Roll == 0 && connection.Yaw == 700 &&
            GimbalController.TargetPitchDeg == -12 && GimbalController.TargetRollDeg == 0 &&
            GimbalController.TargetYawDeg == 7 && GimbalController.ManualRevision == revision,
            "Tracking did not preserve explicit pitch/yaw centidegrees and zero roll");
        foreach (float limit in new[] { -90f, 90f })
        {
            Require(Complete(Track(limit, limit)).Submitted && connection.Pitch == limit * 100 &&
                connection.Yaw == limit * 100 && connection.Roll == 0, "Tracking boundary target was rejected or remapped");
        }
        foreach (float yaw in new[] { -180f, -170f, 170f, 180f })
        {
            Require(Complete(Track(yaw: yaw)).Submitted && connection.Yaw == yaw * 100,
                "Calibrated wider-travel mount yaw was rejected or remapped");
        }
        result = Complete(GimbalController.RequestPitchRollTargetAsync(-8, 4));
        Require(result.Submitted && connection.Pitch == -800 && connection.Roll == 400 && connection.Yaw == 0 &&
            GimbalController.TargetYawDeg == 0, "Manual roll was reinterpreted as tracking yaw");
        GimbalController.ApplyStick(1, 0, 10, 0.1f, true);
        DrainGimbal();
        Require(connection.Roll == 300 && connection.Yaw == 0, "Manual stick roll convention changed");
    }
    private static void MalformedTargets()
    {
        foreach (double invalid in new[] { double.NaN, double.NegativeInfinity, double.PositiveInfinity, -180.01, 180.01 })
        {
            var connection = Reset();
            var result = Complete(OutputController.SendGimbalTargetAsync(2, 0, 0, invalid,
                OutputController.Generation, null));
            Require(!result.Submitted && connection.Modes == 0 && connection.Targets == 0,
                "Invalid yaw reached a native command");
            Require(!Complete(Track(yaw: (float)invalid)).Submitted && connection.Modes == 0,
                "Tracking accepted invalid yaw");
        }
        foreach (double invalid in new[] { double.NaN, double.NegativeInfinity, double.PositiveInfinity, -30.01, 30.01 })
        {
            var connection = Reset();
            Require(!Send(roll: invalid).Submitted && connection.Modes == 0, "Invalid roll emitted a command");
        }
        foreach (var target in new (int Mode, double? Pitch, double? Roll, double Yaw)[]
        {
            (-1, 0, 0, 0), (4, 0, 0, 0), (3, 0, 0, 0), (2, null, 0, 0),
            (2, 0, null, 0), (2, null, null, 7)
        })
        {
            var connection = Reset();
            var result = Complete(OutputController.SendGimbalTargetAsync(target.Mode, target.Pitch, target.Roll, target.Yaw,
                OutputController.Generation, null));
            Require(!result.Submitted && connection.Modes == 0 && connection.Targets == 0,
                "Malformed gimbal target emitted a command");
        }
    }

    private static void ScreenAxisTargets()
    {
        var connection = Reset();
        Require(Complete(GimbalController.RequestScreenTargetAsync(-8, 4, 12)).Submitted,
            "Manual three-axis screen target failed");
        GimbalController.MaxRateDegSec = 10;
        GimbalController.ApplyScreenStick(1, 0, .1f, true);
        DrainGimbal();
        Require(connection.Pitch == -800 && connection.Roll == 400 && connection.Yaw == 1300,
            "Default screen horizontal input changed roll or lost the other target axes");
        GimbalArrowKeyFilter.TryHandleKey(System.Windows.Forms.Keys.Up);
        DrainGimbal();
        Require(connection.Pitch == -600 && connection.Roll == 400 && connection.Yaw == 1300,
            "Screen arrow mapping disagrees with the pad or erased an unmapped axis");
        Require(Complete(GimbalController.RequestScreenTargetAsync(-90, 4, 13)).Submitted &&
            connection.Pitch == -9000 && connection.Roll == 400 && connection.Yaw == 1300,
            "Look Down target erased roll or yaw");
        Require(Complete(GimbalController.RequestScreenTargetAsync(0, 4, 13)).Submitted && Complete(GimbalController.LookDownAsync()).Submitted &&
            connection.Pitch == -9000 && connection.Roll == 400 && connection.Yaw == 1300,
            "The look down action erased roll or yaw");

        var config = new NOMADConfig { JoystickGimbalHorizontalAxis = "Roll", JoystickGimbalVerticalAxis = "Yaw",
            JoystickGimbalHorizontalInverted = true, JoystickGimbalVerticalInverted = true };
        OutputController.Initialize(config); GimbalController.ApplyProfile(config); Known();
        GimbalController.MaxRateDegSec = 10;
        GimbalController.ApplyScreenStick(1, .5f, .1f, true);
        DrainGimbal();
        Require(connection.Pitch == 0 && connection.Roll == -100 && connection.Yaw == -50,
            "Configured screen axes or independent inversion was ignored");
        GimbalArrowKeyFilter.TryHandleKey(System.Windows.Forms.Keys.Left);
        DrainGimbal();
        Require(connection.Roll == 100 && connection.Yaw == -50,
            "Configured arrow axis or inversion was ignored");
        config.JoystickGimbalHorizontalInverted = config.JoystickGimbalVerticalInverted = false;
        GimbalController.ApplyProfile(config);
        Require(Complete(GimbalController.RequestScreenTargetAsync(89, 29, 179)).Submitted,
            "Screen boundary fixture did not initialize");
        GimbalController.ApplyScreenStick(1, 1, .5f, true);
        DrainGimbal();
        Require(connection.Pitch == 8900 && connection.Roll == 3000 && connection.Yaw == 18000,
            "Mapped screen target crossed an axis limit or changed the unselected pitch axis");

        config.JoystickGimbalHorizontalAxis = "None"; config.JoystickGimbalVerticalAxis = "Pitch";
        GimbalController.ApplyProfile(config); Known();
        int targets = connection.Targets;
        GimbalController.ApplyScreenStick(1, 0, .1f, true);
        Require(connection.Targets == targets, "Disabled screen axis dispatched a native request");
        GimbalController.ApplyScreenStick(0, 1, .1f, true);
        DrainGimbal();
        Require(connection.Pitch == 600 && connection.Roll == 0 && connection.Yaw == 0,
            "One-axis gimbal configuration did not retain its enabled axis");
        foreach (float invalid in new[] { float.NaN, float.PositiveInfinity, 0, -.1f, .51f })
        {
            targets = connection.Targets;
            GimbalController.ApplyScreenStick(0, 1, invalid, true);
            Require(connection.Targets == targets, "Invalid screen dt dispatched");
        }
        connection = Reset(); Known(); connection.ReadOnly = true;
        GimbalController.ApplyScreenStick(1, 0, .1f, true);
        Require(connection.Targets == 0 && connection.Modes == 0, "Screen input bypassed native read-only admission");
    }
    private static void TrackingRetirement()
    {
        var connection = Reset();
        long revision = GimbalController.ManualRevision, generation = OutputController.Generation;
        OperatorInput();
        Require(!Complete(Track(manualRevision: revision)).Submitted && connection.Modes == 0,
            "Stale manual revision admitted tracking");
        OutputController.Initialize(new NOMADConfig());
        Require(!Complete(Track(generation: generation)).Submitted && connection.Modes == 0,
            "Stale aircraft generation admitted tracking");
        Require(!Complete(Track(current: () => false)).Submitted && connection.Modes == 0,
            "Retired tracking source emitted a command");
        var noSource = Complete(GimbalController.RequestTrackingTargetAsync(0, 0, OutputController.Generation,
            GimbalController.ManualRevision, null));
        Require(!noSource.Submitted && connection.Modes == 0, "Tracking without a current-input fence emitted a command");
        foreach (string retired in new[] { "source", "profile", "readonly", "nativebusy", "stream", "system" })
        {
            connection = Reset();
            var held = new TaskCompletionSource<bool>();
            connection.Configure = () => held.Task;
            bool current = true;
            var pending = Track(current: () => current);
            WaitForConfigure(connection);
            if (retired == "source") { current = false; }
            if (retired == "profile") { OutputController.Initialize(new NOMADConfig()); }
            if (retired == "readonly") { connection.ReadOnly = true; }
            if (retired == "nativebusy") { connection.giveComport = true; }
            if (retired == "stream") { connection.BaseStream = new MissionPlanner.TestStream(); }
            if (retired == "system") { connection.sysidcurrent = 8; }
            held.SetResult(true);
            var result = Complete(pending);
            Require(result.Outcome == GimbalRequestOutcome.Unknown && connection.Modes == 1 && connection.Targets == 0 &&
                GimbalController.TargetYawDeg != 7, retired + " post-configure tracking sent or published a target");
        }
    }
    // targets, modes: the native commands after the tracking request ends. The operator's request goes out then.
    private static void ManualOverride(Action manual, string scenario, int targets = 1, int modes = 1)
    {
        long now = Stopwatch.GetTimestamp();
        GimbalController.Ticks = () => now;
        try { OverrideTracking(manual, scenario, targets, modes); }
        finally { GimbalController.Ticks = Stopwatch.GetTimestamp; }
    }
    private static void OverrideTracking(Action manual, string scenario, int targets, int modes)
    {
        var connection = Reset(); Known();
        var held = new TaskCompletionSource<bool>();
        connection.Configure = () => held.Task;
        var pending = Track();
        WaitForConfigure(connection);
        long revision = GimbalController.ManualRevision;
        Require(!Complete(Track()).Submitted && connection.Modes == 1 && connection.Targets == 0,
            "Concurrent tracking request dispatched while another was pending");
        int overrides = 0;
        Action onManual = () => overrides++;
        GimbalController.ManualInput += onManual;
        try { manual(); }
        finally { GimbalController.ManualInput -= onManual; }
        Require(overrides == 1 && GimbalController.ManualRevision > revision,
            scenario + " did not invalidate tracking before busy admission");
        held.SetResult(true);
        var result = Complete(pending);
        DrainGimbal();
        Require(result.Outcome == GimbalRequestOutcome.Unknown && connection.Pitch != -1200,
            scenario + " allowed a pending tracking target through");
        Require(connection.Modes == modes && connection.Targets == targets,
            scenario + " during a tracking request was lost: " + connection.Modes + " modes, " + connection.Targets + " targets");
    }
    private static void NeutralAndDispatchedTracking()
    {
        var connection = Reset();
        var held = new TaskCompletionSource<bool>();
        connection.Configure = () => held.Task;
        var pending = Track();
        long revision = GimbalController.ManualRevision;
        int overrides = 0;
        Action onManual = () => overrides++;
        GimbalController.ManualInput += onManual;
        try { GimbalController.ApplyStick(0, 0, 0.05f, true); }
        finally { GimbalController.ManualInput -= onManual; }
        held.SetResult(true);
        Require(Complete(pending).Submitted && overrides == 0 &&
            GimbalController.ManualRevision == revision && connection.Targets == 1,
            "Neutral background stick sample retired or duplicated tracking");
        connection = Reset();
        bool current = true;
        connection.TargetDispatched = () => current = false;
        var result = Complete(Track(current: () => current));
        Require(result.Submitted && connection.Targets == 1 && GimbalController.TargetYawDeg == 7,
            "Already-dispatched native target was claimed cancelled or is not the last command on the screen");
    }
    private static void PendingManualRetirement()
    {
        var connection = Reset();
        var held = new TaskCompletionSource<bool>();
        connection.Configure = () => held.Task;
        var pending = GimbalController.RequestPitchRollTargetAsync(-10, 3);
        WaitForConfigure(connection);
        GimbalController.SetMode(MountMode.Neutral);
        held.SetResult(true);
        Require(Complete(pending).Outcome == GimbalRequestOutcome.Unknown && connection.Targets == 0,
            "New manual mode input failed to retire a pending manual target");
        DrainGimbal();
        Require(connection.Modes == 2 && GimbalController.SelectedMode == MountMode.Neutral,
            "A mode click during a gimbal request was lost");
        Require(float.IsNaN(GimbalController.TargetPitchDeg) && float.IsNaN(GimbalController.TargetRollDeg),
            "The screen shows a target that was never sent");
    }
    private static void RepeatedModeIsSentAgain()
    {
        var connection = Reset();
        foreach (var mode in new[] { MountMode.Retract, MountMode.Neutral, MountMode.RcTargeting, MountMode.MavlinkTargeting })
        {
            int before = connection.Modes;
            Require(Complete(GimbalController.SetModeAsync(mode)).Submitted &&
                Complete(GimbalController.SetModeAsync(mode)).Submitted, mode + " was refused");
            Require(connection.Modes == before + 2, "A second click on " + mode + " said that it was sent, but sent nothing");
        }
    }
    private static void ClickDuringARequestIsSent()
    {
        foreach (bool late in new[] { false, true })
        using (var clock = new TestClock())
        {
            var connection = ResetServo(out _);
            var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            connection.Configure = () => held.Task;
            var first = GimbalController.RequestScreenTargetAsync(45, 0, 90);
            WaitForConfigure(connection);
            Task<GimbalRequestResult> replaced = null, last = null;
            var reasons = Refusals(() =>
            {
                replaced = GimbalController.RequestScreenTargetAsync(20, 0, 20);
                last = GimbalController.RequestScreenTargetAsync(-45, 0, 0);
                Require(GimbalController.LastInputStatus.StartsWith("Waiting"),
                    "The line does not show that the newest click waits: " + GimbalController.LastInputStatus);
                // The answer to a click must not need the end of the command before it.
                if (late)
                {
                    // The deadlines of the click that runs and of the replaced click are not that of the newest click.
                    clock.EndOldest(3000); clock.EndOldest(3000);
                    Require(!last.IsCompleted && GimbalController.LastInputStatus.StartsWith("Waiting"),
                        "The newest click ended at the deadline of an older one: " + GimbalController.LastInputStatus);
                    clock.EndOldest(3000);
                    Require(last.IsCompleted, "The newest click did not end at its own deadline");
                }
                held.SetResult(true);
                Complete(first);
                if (!late)
                {
                    clock.Expect(50, "A click that waited gave a payload command no time on the link");
                    clock.End(50);
                }
                Complete(last);
                DrainGimbal();
            });
            var result = last.Result;
            var refused = Complete(replaced);
            Require(!refused.Submitted && refused.Message.Contains("newer"), "A replaced click gave no reason: " + refused.Message);
            Require(GimbalController.LastInputStatus == result.Message && reasons.SequenceEqual(late ? new[] { result.Message } :
                new string[0]), "The line or the notification is not that of the newest click: " +
                GimbalController.LastInputStatus + " / " + string.Join(" | ", reasons));
            if (late)
            {
                // The aircraft has the pitch of the first click, but no yaw.
                Require(!result.Submitted && connection.ServoTargets.Count == 1 && GimbalController.TargetPitchDeg == 45 &&
                    float.IsNaN(GimbalController.TargetYawDeg),
                    "A click of more than 3 s before was sent, or the screen shows a yaw that was not sent");
                continue;
            }
            Require(result.Submitted && connection.ServoTargets.Skip(1).SequenceEqual(new[] { (14, 1250), (15, 1500) }),
                "The last click during a gimbal request was not sent to each axis: " + result.Message);
            Require(GimbalController.TargetPitchDeg == -45 && GimbalController.TargetYawDeg == 0, "The screen shows an old target");
        }
    }
    private static MissionPlanner.MAVLinkInterface ResetServo(out NOMADConfig config)
    {
        var connection = Reset();
        config = new NOMADConfig { SelectedGimbalAxes = new[]
        {
            new ServoGimbalAxis { Axis = "Pitch", Channel = 14 }, new ServoGimbalAxis { Axis = "Yaw", Channel = 15 },
        } };
        OutputController.Initialize(config); GimbalController.ApplyProfile(config);
        return connection;
    }
    // A command that went out stays the last command, also if a newer click retired it and was then refused itself.
    private static void SentCommandIsNotForgotten()
    {
        foreach (string answer in new[] { "acknowledged", "timed out", "refused by the aircraft" })
        {
            var connection = ResetServo(out _);
            Require(Complete(GimbalController.RequestScreenTargetAsync(10, 0, 20)).Submitted, "The fixture target was refused");
            var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            connection.ConfigureEntered.Reset(); connection.Configure = () => held.Task;
            var down = GimbalController.RequestScreenTargetAsync(-90, 0, 40);
            WaitForConfigure(connection);
            // Outside the calibration of the pitch axis.
            var refused = GimbalController.RequestScreenTargetAsync(170, 0, 0);
            if (answer == "timed out") { held.SetException(new TimeoutException("Timeout on read - doCommand")); }
            else { held.SetResult(answer == "acknowledged"); }
            Complete(down);
            Require(!Complete(refused).Submitted, "The fixture did not refuse the second click");
            DrainGimbal();
            float expected = answer == "refused by the aircraft" ? 10 : -90;
            Require(GimbalController.TargetPitchDeg == expected && GimbalController.TargetYawDeg == 20,
                "Look Down was " + answer + ", but the last command on the screen is " + GimbalController.TargetPitchDeg +
                " / " + GimbalController.TargetYawDeg);
            connection.Configure = () => Task.FromResult(true);
            GimbalController.NudgeScreenTarget(1, 0, 2); DrainGimbal();
            Require(connection.ServoTargets[connection.ServoTargets.Count - 2] == (14, expected == 10 ? 1556 : 1000),
                "A yaw key moved the pitch to " + connection.ServoTargets[connection.ServoTargets.Count - 2].Pwm + " us");
        }
        var native = Reset();
        var configure = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        native.Configure = () => configure.Task;
        var retract = GimbalController.SetModeAsync(MountMode.Retract);
        WaitForConfigure(native);
        // Angles are possible only with MAVLink targeting.
        var neutral = GimbalController.SetModeAndTargetAsync(MountMode.Neutral, 0, 0);
        configure.SetResult(true);
        Complete(retract);
        Require(!Complete(neutral).Submitted && GimbalController.SelectedMode == MountMode.Retract,
            "Retract was sent and Neutral was refused, but the mode on the screen is " + GimbalController.SelectedMode);
        // The helper can end before NOMAD looks at its task. Only its own timeout says that the write went out.
        foreach (var (error, sent) in new (Exception, bool)[] { (new TimeoutException("Timeout on read - doCommand"), true),
            (new TimeoutException("The write timed out."), false), (new System.IO.IOException("The port is closed."), false) })
        {
            native = Reset();
            native.Configure = () => Task.FromException<bool>(error);
            Require(!Complete(GimbalController.SetModeAsync(MountMode.Retract)).Submitted &&
                GimbalController.SelectedMode == (sent ? MountMode.Retract : MountMode.MavlinkTargeting),
                "A mode command that ended with '" + error.Message + "' shows " + GimbalController.SelectedMode);
        }
        foreach (bool timedOut in new[] { false, true })
        {
            native = Reset();
            configure = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            native.Configure = () => configure.Task;
            retract = GimbalController.SetModeAsync(MountMode.Retract);
            WaitForConfigure(native);
            if (timedOut) { configure.SetException(new TimeoutException("Timeout on read - doCommand")); }
            else { configure.SetResult(false); }
            var result = Complete(retract);
            Require(result.Outcome == (timedOut ? GimbalRequestOutcome.Unknown : GimbalRequestOutcome.NotSent) &&
                GimbalController.SelectedMode == (timedOut ? MountMode.Retract : MountMode.MavlinkTargeting),
                (timedOut ? "A mode without an answer" : "A refused mode") + " shows " + GimbalController.SelectedMode +
                " with the result: " + result.Message);
        }
    }
    // A payload command on a gimbal output: the click, then the write.
    private static Action SendPayload(NOMADConfig config, int channel, int pwm)
    {
        GimbalController.NotifyServoInput(config, channel, pwm);
        return GimbalController.RecordServoWrite(config, GimbalController.BindingRevision, channel, pwm);
    }
    // The notifications of the operator during an action.
    private static List<string> Refusals(Action action)
    {
        var reasons = new List<string>();
        Action<string> onRefused = reason => { lock (reasons) { reasons.Add(reason); } };
        GimbalController.InputRefused += onRefused;
        try { action(); }
        finally { GimbalController.InputRefused -= onRefused; }
        lock (reasons) { return reasons.ToList(); }
    }
    private static void RefusedAxisGoesBackAlone()
    {
        foreach (bool timedOut in new[] { false, true })
        {
            var connection = ResetServo(out _);
            Require(Complete(GimbalController.RequestScreenTargetAsync(10, 0, 20)).Submitted, "The fixture target was refused");
            int calls = 0;
            var second = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            connection.Configure = () => ++calls == 1 ? Task.FromResult(true) : second.Task;
            var down = GimbalController.RequestScreenTargetAsync(-90, 0, 40);
            Require(SpinWait.SpinUntil(() => Volatile.Read(ref calls) == 2, 2000), "The second axis was not sent");
            if (timedOut) { second.SetException(new TimeoutException("Timeout on read - doCommand")); }
            else { second.SetResult(false); }
            Require(!Complete(down).Submitted && GimbalController.TargetPitchDeg == -90 &&
                GimbalController.TargetYawDeg == (timedOut ? 40 : 20),
                "The yaw " + (timedOut ? "had no answer" : "was refused") + ", but the last command on the screen is " +
                GimbalController.TargetPitchDeg + " / " + GimbalController.TargetYawDeg);
        }
        // 1000 us is the pitch of Look Down: the newer command stays, also with the same angle.
        foreach (var (channel, pwm) in new[] { (14, 1750), (15, 1750), (14, 1000) })
        {
            var connection = ResetServo(out var config);
            Require(Complete(GimbalController.RequestScreenTargetAsync(10, 0, 20)).Submitted, "The fixture target was refused");
            var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            connection.ConfigureEntered.Reset(); connection.Configure = () => held.Task;
            var down = GimbalController.RequestScreenTargetAsync(-90, 0, 40);
            WaitForConfigure(connection);
            SendPayload(config, channel, pwm);
            held.SetResult(false); Complete(down);
            Require(GimbalController.TargetPitchDeg == (channel == 15 ? 10 : pwm == 1000 ? -90 : 45) &&
                GimbalController.TargetYawDeg == (channel == 15 ? 45 : 20),
                "The aircraft refused the pitch of Look Down, and a payload moved the output " + channel + " to " + pwm + " us. " +
                "The screen shows " + GimbalController.TargetPitchDeg + " / " + GimbalController.TargetYawDeg);
        }
    }
    // The pose is not known between a write and its answer, also if two commands have one revision.
    private static void PoseIsNotKnownBeforeTheAnswer()
    {
        foreach (bool stick in new[] { true, false })
        {
            var connection = ResetServo(out _); Known();
            GimbalController.OperatorCheck check = null;
            Func<Task> step = () =>
            {
                if (!stick) { return check.SendAsync(connection.ServoTargets.Count == 0 ? 10 : 20, 0, 0); }
                GimbalController.ApplyScreenStick(0, 1, .05f, true);
                return Task.CompletedTask;
            };
            if (!stick) { check = GimbalController.OperatorCheck.TryStart(null, out _); }
            step(); DrainGimbal();
            var first = GimbalController.LastSubmittedPose;
            Require(first != null, "The first command gave no pose");
            var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            connection.ConfigureEntered.Reset(); connection.Configure = () => held.Task;
            step(); WaitForConfigure(connection);
            Require(GimbalController.LastSubmittedPose == null, (stick ? "The held stick" : "The check") +
                " sent a new angle, but the pose before it is still in use without an answer");
            held.SetResult(true); DrainGimbal();
            Require(GimbalController.LastSubmittedPose?.Revision == first.Revision &&
                GimbalController.LastSubmittedPose.Pitch > first.Pitch, "The accepted command gave no new pose");
        }
    }
    private static void BusyClickWaits()
    {
        using (var clock = new TestClock())
        {
            var connection = Reset(); Known();
            GimbalController.ApplyScreenStick(0, 1, .05f, true); DrainGimbal();
            connection.giveComport = true;
            var retract = GimbalController.SetModeAsync(MountMode.Retract);
            clock.Expect(50, "Retract on a busy link was dropped: " + GimbalController.LastInputStatus);
            for (int index = 0; index < 5; index++) { GimbalController.ApplyScreenStick(0, 1, .05f, true); }
            connection.giveComport = false; clock.End(50);
            Require(Complete(retract).Submitted && connection.Mounts.Last() == (int)MountMode.Retract,
                "Retract was lost when the link was free again: " + retract.Result.Message);

            Require(Complete(GimbalController.SetModeAsync(MountMode.MavlinkTargeting)).Submitted, "The fixture mode was refused");
            Known();
            int targets = connection.Targets;
            connection.giveComport = true;
            GimbalController.NudgeScreenTarget(0, 1, 2);
            clock.Expect(50, "An arrow key on a busy link was dropped");
            connection.giveComport = false; clock.End(50); DrainGimbal();
            Require(connection.Targets == targets + 1, "An arrow key on a busy link was not sent later");

            // A held stick does not wait, and its target does not grow while nothing goes out.
            float pitch = GimbalController.TargetPitchDeg;
            connection.giveComport = true;
            for (int index = 0; index < 60; index++) { GimbalController.ApplyScreenStick(0, 1, .05f, true); DrainGimbal(); }
            connection.giveComport = false;
            Require(clock.Count(50) == 0 && connection.Targets == targets + 1 && GimbalController.TargetPitchDeg == pitch,
                "A held stick on a busy link waited, or moved its target to " + GimbalController.TargetPitchDeg + " deg");
            GimbalController.ApplyScreenStick(0, 1, .05f, true); DrainGimbal();
            Require(connection.Pitch == (pitch + 3) * 100, "After a busy link, the held stick jumped to " + connection.Pitch / 100);

            connection.giveComport = true;
            GimbalRequestResult late = null;
            var reasons = Refusals(() =>
            {
                var neutral = GimbalController.SetModeAsync(MountMode.Neutral);
                clock.Expect(50, "Neutral on a busy link was dropped");
                clock.End(3000); clock.End(50);
                late = Complete(neutral); DrainGimbal();
            });
            Require(late.Outcome == GimbalRequestOutcome.Busy && !connection.Mounts.Contains((int)MountMode.Neutral) &&
                GimbalController.LastInputStatus == late.Message && reasons.SequenceEqual(new[] { late.Message }),
                "A click on a link that stays busy did not end after 3 s with one notification: " + late.Message + " / " +
                string.Join(" | ", reasons));
        }
    }
    private static void LinkThatGetsBusyIsBusy()
    {
        var connection = Reset();
        long generation = OutputController.Generation;
        int reads = 0;
        // The first read admits the request, the second one is just before the write.
        OutputController.CurrentConnection = () => { if (++reads == 2) { connection.giveComport = true; } return connection; };
        try
        {
            var result = Complete(OutputController.SendGimbalTargetAsync(2, -12, 7, 0, generation, null));
            Require(result.Outcome == GimbalRequestOutcome.Busy && connection.Modes == 0,
                "A link that got busy before the write gave " + result.Outcome + ": " + result.Message);
        }
        finally { OutputController.CurrentConnection = () => MissionPlanner.MainV2.comPort; }
    }
    private static void RefusedInputGivesANotification()
    {
        var connection = Reset();
        var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        connection.Configure = () => held.Task;
        var retract = GimbalController.SetModeAsync(MountMode.Retract);
        WaitForConfigure(connection);
        Require(GimbalController.LastInputStatus.StartsWith("Sending"),
            "During Retract, the line shows the result of a different command: " + GimbalController.LastInputStatus);
        var reasons = Refusals(() => GimbalController.NudgeScreenTarget(0, 1, 2));
        held.SetResult(true);
        Require(Complete(retract).Submitted && reasons.Count == 1 && reasons[0].Contains("in progress"),
            "An arrow key during a click was refused without a notification");
        DrainGimbal();
        s_now = Stopwatch.GetTimestamp() + Stopwatch.Frequency;
        GimbalController.Ticks = () => s_now;
        try { StickNotifications(); }
        finally { GimbalController.Ticks = Stopwatch.GetTimestamp; }
    }
    private static long s_now;
    private static void StickNotifications()
    {
        List<string> reasons;
        Action hold = () => { for (int index = 0; index < 10; index++) { GimbalController.ApplyScreenStick(0, 1, .05f, true); } };
        reasons = Refusals(hold);
        Require(reasons.Count == 1 && reasons[0].Contains("MAVLink Tgt"),
            "A held stick gave " + reasons.Count + " notifications in the mode Retract");
        s_now += Stopwatch.Frequency;
        Require(Refusals(hold).Count == 1, "The next movement of the stick gave no notification");
        Action refused = () => { Complete(GimbalController.SetModeAndTargetAsync(MountMode.Neutral, 0, 0)); DrainGimbal(); };
        Require(Refusals(() => { refused(); refused(); }).Count == 2, "The second refused click gave no notification");
        Require(Refusals(() => { Complete(GimbalController.SetModeAsync(MountMode.Neutral)); DrainGimbal(); }).Count == 0,
            "A click that was sent gave a notification");
    }
    private static void PayloadEndsAClickWithAReason()
    {
        foreach (bool waits in new[] { false, true })
        {
            var connection = ResetServo(out var config);
            var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            connection.Configure = () => held.Task;
            var last = GimbalController.RequestScreenTargetAsync(10, 0, 20);
            WaitForConfigure(connection);
            if (waits) { last = GimbalController.RequestScreenTargetAsync(0, 0, 0); }
            var reasons = Refusals(() => GimbalController.NotifyServoInput(config, 14, 1750));
            string line = GimbalController.LastInputStatus;
            held.SetResult(true);
            Require(!Complete(last).Submitted && connection.ServoTargets.Count == 1, "The slider did not end the click");
            DrainGimbal();
            Require(line.Contains("payload") && GimbalController.LastInputStatus == line && reasons.SequenceEqual(new[] { line }),
                "A slider ended a click that " + (waits ? "waited" : "ran") + ", but the line shows: " + line + " / " +
                GimbalController.LastInputStatus);
        }
    }
    // The click on a payload can end without a command: a confirmation, a busy link, no aircraft.
    private static void PayloadClickAloneMovesNoAngle()
    {
        var connection = ResetServo(out var config);
        Require(Complete(GimbalController.RequestScreenTargetAsync(10, 0, 20)).Submitted, "The fixture target was refused");
        long manual = GimbalController.ManualRevision;
        GimbalController.NotifyServoInput(config, 14, 1750);
        Require(!Complete(Track(manualRevision: manual)).Submitted, "The click on the payload did not stop tracking");
        Require(GimbalController.TargetPitchDeg == 10 && GimbalController.TargetYawDeg == 20,
            "The payload sent nothing, but the screen shows " + GimbalController.TargetPitchDeg + " deg");
        manual = GimbalController.ManualRevision;
        var refused = GimbalController.RecordServoWrite(config, GimbalController.BindingRevision, 14, 1750);
        Require(GimbalController.TargetPitchDeg == 45 && !Complete(Track(manualRevision: manual)).Submitted,
            "Tracking that started before the payload command went on from the old angle");
        refused();
        Require(GimbalController.TargetPitchDeg == 10, "The aircraft refused the payload command, but its angle stays");
        long old = GimbalController.BindingRevision;
        GimbalController.InvalidateInput();
        Require(GimbalController.RecordServoWrite(config, old, 14, 1750) == null && float.IsNaN(GimbalController.TargetPitchDeg),
            "A payload command for the aircraft before the change gave an angle to the new one");
    }
    // The camera delay check and the airframe learning: the operator starts them, and they send several targets.
    private static void AutomaticWorkGivesWay()
    {
        var connection = ResetServo(out _);
        var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        connection.Configure = () => held.Task;
        var click = GimbalController.RequestScreenTargetAsync(10, 0, 20);
        WaitForConfigure(connection);
        Require(GimbalController.OperatorCheck.TryStart(null, out string refusal) == null && refusal.Contains("Wait"),
            "A check started during a click");
        held.SetResult(true); Complete(click); DrainGimbal();

        long manual = GimbalController.ManualRevision;
        var check = GimbalController.OperatorCheck.TryStart(null, out refusal);
        Require(check != null && check.Pitch == 10 && check.Yaw == 20 && check.Stopped == null,
            "A check did not start from the last command: " + refusal);
        Require(!Complete(Track(manualRevision: manual)).Submitted, "The start of a check did not stop tracking");
        Require(Complete(check.SendAsync(20, 0, 20)).Submitted && Complete(check.SendAsync(30, 0, 20)).Submitted &&
            check.Stopped == null, "A check could not send two targets: " + check.Stopped);
        // A click during a step: the click is sent, and the check ends.
        held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        connection.ConfigureEntered.Reset();
        int commands = connection.ServoTargets.Count;
        var step = check.SendAsync(40, 0, 30);
        WaitForConfigure(connection);
        click = GimbalController.RequestScreenTargetAsync(0, 0, 0);
        var late = check.SendAsync(50, 0, 30);
        Require(late.Wait(500) && !late.Result.Submitted, "A step of the check waited behind a click");
        held.SetResult(true);
        Require(!Complete(step).Submitted && Complete(click).Submitted, "The click during a check was lost");
        late = check.SendAsync(50, 0, 30);
        Require(!Complete(late).Submitted && check.Stopped == "manual gimbal input" &&
            connection.ServoTargets.Skip(commands + 1).SequenceEqual(new[] { (14, 1500), (15, 1500) }),
            "The check sent a target after the click: " + string.Join(" ", connection.ServoTargets.Skip(commands)));
        Require(GimbalController.LastInputStatus == click.Result.Message, "The check wrote its result over that of the click");
    }
    // A reason from outside stops a check between the write and the ACK. The command is still on its way to the aircraft.
    private static void StoppedStepStaysTheLastCommand()
    {
        var connection = ResetServo(out _);
        Require(Complete(GimbalController.RequestScreenTargetAsync(10, 0, 20)).Submitted, "The fixture target was refused");
        string outside = null;
        var check = GimbalController.OperatorCheck.TryStart(() => Volatile.Read(ref outside), out _);
        var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        connection.ConfigureEntered.Reset(); connection.Configure = () => held.Task;
        var step = check.SendAsync(-40, 0, 60);
        WaitForConfigure(connection);
        Volatile.Write(ref outside, "the page closed");
        held.SetResult(true);
        Require(!Complete(step).Submitted && check.Stopped == "the page closed", "The check did not stop: " + check.Stopped);
        DrainGimbal();
        Require(GimbalController.TryWrittenTarget(out float pitch, out _, out float yaw, out _) && pitch == -40 && yaw == 20,
            "The pitch of the stopped check went out, but the last command is " + pitch + " / " + yaw);
        GimbalController.NudgeScreenTarget(1, 0, 2); DrainGimbal();
        Require(connection.ServoTargets.Skip(connection.ServoTargets.Count - 2).SequenceEqual(new[] { (14, 1278), (15, 1622) }),
            "The next arrow key moved the pitch back");
    }
    private static void LimitIsSentOneTime()
    {
        var connection = Reset();
        var config = new NOMADConfig { SelectedGimbalAxes = new[] { new ServoGimbalAxis { Axis = "Pitch", Channel = 14 } } };
        OutputController.Initialize(config); GimbalController.ApplyProfile(config);
        // This gimbal has only a pitch axis, so NOMAD needs no other angle.
        Require(Complete(GimbalController.RequestScreenTargetAsync(-89, 0, 0)).Submitted, "The fixture target was refused");
        for (int index = 0; index < 3; index++) { GimbalController.NudgeScreenTarget(0, -1, 2); DrainGimbal(); }
        Require(connection.ServoTargets.Count == 2 && connection.ServoTargets.Last() == (14, 1000) &&
            GimbalController.LastInputStatus.Contains("limit"),
            "The limit was sent again, or no reason was given: " + GimbalController.LastInputStatus);
    }
    // An angle that NOMAD did not send on this connection is not known. It is not 0 deg.
    private static void MovementNeedsAKnownAngle()
    {
        foreach (bool servo in new[] { false, true })
        foreach (string before in new[] { "a new connection", "Retract", "a payload on the pitch output" })
        {
            NOMADConfig config = null;
            var connection = servo ? ResetServo(out config) : Reset();
            if (before == "Retract")
            {
                if (servo) { continue; }
                Require(Complete(GimbalController.RequestScreenTargetAsync(-30, 0, 20)).Submitted &&
                    Complete(GimbalController.SetModeAsync(MountMode.Retract)).Submitted, "The fixture was refused");
                GimbalController.InvalidateInput();
            }
            if (before.StartsWith("a payload"))
            {
                if (!servo) { continue; }
                SendPayload(config, 14, 1750);
                Require(GimbalController.TargetPitchDeg == 45 && float.IsNaN(GimbalController.TargetYawDeg),
                    "A payload on the pitch output made the yaw known: " + GimbalController.TargetYawDeg);
            }
            int targets = connection.Targets;
            Action nothingSent = () => { DrainGimbal(); Require(connection.Targets == targets && connection.ServoTargets.Count == 0 &&
                GimbalController.LastInputStatus.Contains("not known"), "After " + before +
                ", a movement started from an angle that NOMAD did not send: " + GimbalController.LastInputStatus); };
            GimbalController.NudgeScreenTarget(0, 1, 2); nothingSent();
            GimbalController.ApplyScreenStick(1, 0, .05f, true); nothingSent();
            GimbalController.ApplyStick(0, 1, .05f, true); nothingSent();
            Require(!GimbalController.TryWrittenTarget(out _, out _, out _, out string refusal) && refusal.Contains("not known") &&
                GimbalController.OperatorCheck.TryStart(null, out _) == null, "Tracking or a check can start after " + before);
            Require(Complete(GimbalController.LookDownAsync()).Submitted && GimbalController.TargetPitchDeg == -90 &&
                GimbalController.TargetRollDeg == 0 && GimbalController.TargetYawDeg == 0,
                "Look Down after " + before + " did not go to roll 0 and yaw 0");
            GimbalController.NudgeScreenTarget(0, 1, 2); DrainGimbal();
            Require(GimbalController.TargetPitchDeg == -88, "The arrow key does not move after Look Down");
        }
    }
    private static void FailedDisplayDoesNotStopTheGimbal()
    {
        var connection = ResetServo(out _);
        var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        connection.Configure = () => held.Task;
        var first = GimbalController.RequestScreenTargetAsync(45, 0, 90);
        WaitForConfigure(connection);
        var last = GimbalController.RequestScreenTargetAsync(-45, 0, 0);
        Action<float, float> onTarget = (pitch, roll) => throw new InvalidOperationException("injected display fault");
        Action<MountMode> onMode = mode => throw new InvalidOperationException("injected display fault");
        GimbalController.TargetChanged += onTarget; GimbalController.ModeChanged += onMode;
        try
        {
            held.SetResult(true);
            Complete(first);
            Require(last.Wait(2000) && last.Result.Submitted && connection.ServoTargets.Last() == (15, 1500),
                "A display fault stopped the click that waited");
            Require(Complete(GimbalController.RequestScreenTargetAsync(0, 0, 0)).Submitted, "A display fault closed the gimbal");
            Reset();
            var mode = Complete(GimbalController.SetModeAsync(MountMode.Retract));
            Require(mode.Submitted, "A display fault changed the result of a mode that was sent: " + mode.Message);
            // A payload Safe calls this before it sends.
            Action onManual = () => throw new InvalidOperationException("injected page fault");
            string fault = null;
            GimbalController.ManualInput += onManual;
            try { GimbalController.EndInput(); }
            catch (InvalidOperationException error) { fault = error.Message; }
            finally { GimbalController.ManualInput -= onManual; }
            Require(fault == null, "A fault of a video page stopped a payload command: " + fault);
        }
        finally { GimbalController.TargetChanged -= onTarget; GimbalController.ModeChanged -= onMode; }
    }
    // A payload Safe can move a shared output to a PWM that is no angle of the gimbal axis.
    private static void PayloadOutsideTheCalibrationMakesTheAngleUnknown()
    {
        var connection = ResetServo(out var config);
        Require(Complete(GimbalController.RequestScreenTargetAsync(30, 0, 40)).Submitted, "The fixture target was refused");
        // The gimbal has no other axis than pitch and yaw, so its roll is always 0.
        Require(GimbalController.TargetRollDeg == 0, "An axis that the gimbal does not have is not known");
        long manual = GimbalController.ManualRevision;
        int inputs = 0, commands = connection.ServoTargets.Count;
        Action onManual = () => inputs++;
        GimbalController.ManualInput += onManual;
        try { SendPayload(config, 14, 900); }
        finally { GimbalController.ManualInput -= onManual; }
        Require(inputs > 0 && !Complete(Track(manualRevision: manual)).Submitted && connection.ServoTargets.Count == commands,
            "A payload Safe outside the calibration did not stop tracking");
        Require(!GimbalController.TryWrittenTarget(out _, out _, out _, out string refusal) && refusal.Contains("not known"),
            "Tracking can start from the angle before the payload Safe");
        foreach (var move in new Action[] { () => GimbalController.ApplyScreenStick(1, 0, .05f, true),
            () => GimbalController.ApplyStick(0, 1, .05f, true), () => GimbalController.NudgeScreenTarget(0, 1, 2) })
        {
            move(); DrainGimbal();
            Require(connection.ServoTargets.Count == commands && GimbalController.LastInputStatus.Contains("not known"),
                "A movement started from the angle before the payload Safe: " + GimbalController.LastInputStatus);
        }
        Require(Complete(GimbalController.LookDownAsync()).Submitted &&
            connection.ServoTargets.Skip(commands).SequenceEqual(new[] { (14, 1000), (15, 1722) }),
            "Look Down was refused, or did not keep the yaw that is known");
        SendPayload(config, 15, 2100);
        commands = connection.ServoTargets.Count;
        Require(Complete(GimbalController.LookDownAsync()).Submitted &&
            connection.ServoTargets.Skip(commands).SequenceEqual(new[] { (14, 1000), (15, 1500) }),
            "Look Down with an unknown yaw did not go to yaw 0");
        GimbalController.ApplyScreenStick(0, 1, .05f, true); DrainGimbal();
        Require(GimbalController.TargetPitchDeg == -87, "The pad does not move after Look Down: " + GimbalController.LastInputStatus);
    }
    private static void OldAircraftGetsAndGivesNothing()
    {
        var connection = ResetServo(out _);
        // The fake reports a command before NOMAD records its angle, so the old angles must be there from the start.
        Known();
        OutputController.ConnectionChanged += GimbalController.InvalidateInput;
        try
        {
            var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            connection.Configure = () => held.Task;
            var running = GimbalController.RequestScreenTargetAsync(45, 0, 90);
            WaitForConfigure(connection);
            var waiting = GimbalController.RequestScreenTargetAsync(-45, 0, 0);
            Require(!GimbalController.TryWrittenTarget(out _, out _, out _, out _), "Tracking could start from a target that waits");
            connection.sysidcurrent = 8;
            OutputController.RefreshConnection();
            Require(!Complete(waiting).Submitted, "The click for the old aircraft was not refused");
            held.SetResult(true); Complete(running); DrainGimbal();
            Require(connection.ServoTargets.Count == 1 && float.IsNaN(GimbalController.TargetPitchDeg) &&
                GimbalController.LastInputStatus == "Idle" &&
                GimbalController.LastCommandStatus == "Idle",
                "The new aircraft got a command or shows a result of the old one: " + GimbalController.LastCommandStatus);
            Require(!GimbalController.TryWrittenTarget(out _, out _, out _, out string refusal) && refusal.Contains("not known"),
                "Tracking can start from an angle of the aircraft before the change: " + refusal);
        }
        finally { OutputController.ConnectionChanged -= GimbalController.InvalidateInput; }
    }
    private static void HeldStickDoesNotReplaceAClick()
    {
        foreach (bool screen in new[] { true, false })
        foreach (string phase in new[] { "no request", "a stick request", "the pause after a stick request", "its own request" })
        using (var clock = new TestClock())
        {
            var connection = Reset(); Known();
            Action sample = () =>
            {
                if (screen) { GimbalController.ApplyScreenStick(0, 1, .05f, true); }
                else { GimbalController.ApplyStick(0, 1, .05f, true); }
            };
            string scenario = "Retract during " + phase + (screen ? " of the pad" : " of the stick");
            var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            bool stickRequest = phase.Contains("a stick");
            if (stickRequest) { connection.Configure = () => held.Task; }
            sample();
            if (stickRequest) { WaitForConfigure(connection); sample(); } else { DrainGimbal(); }
            if (phase.StartsWith("the pause"))
            {
                held.SetResult(true);
                clock.Expect(50, scenario + ": there is no pause");
            }
            if (phase == "its own request") { connection.ConfigureEntered.Reset(); connection.Configure = () => held.Task; }
            var retract = GimbalController.SetModeAsync(MountMode.Retract);
            if (phase == "its own request") { WaitForConfigure(connection); }
            for (int index = 0; index < 5; index++) { sample(); }
            held.TrySetResult(true);
            if (stickRequest)
            {
                clock.Expect(50, scenario + ": there is no pause before the click");
                for (int index = 0; index < 5; index++) { sample(); }
                clock.End(50);
            }
            var result = Complete(retract);
            // The stick is still held after the click.
            for (int index = 0; index < 15; index++) { sample(); clock.Drain(); }
            Require(result.Submitted && connection.Mounts.Last() == (int)MountMode.Retract,
                scenario + " was lost: " + result.Message + " Mount commands: " + string.Join(" ", connection.Mounts));
            Require(GimbalController.SelectedMode == MountMode.Retract, scenario + " is not the mode on the screen");
        }
        using (var clock = new TestClock())
        {
            // The reverse case: the stick is held in the mode Retract, and the operator selects MAVLink targeting.
            var native = Reset(); Known();
            Require(Complete(GimbalController.SetModeAsync(MountMode.Retract)).Submitted, "The fixture mode was refused");
            var configure = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            native.ConfigureEntered.Reset(); native.Configure = () => configure.Task;
            GimbalController.ApplyScreenStick(0, 1, .05f, true);
            var select = GimbalController.SetModeAsync(MountMode.MavlinkTargeting);
            WaitForConfigure(native);
            for (int index = 0; index < 5; index++) { GimbalController.ApplyScreenStick(0, 1, .05f, true); }
            configure.SetResult(true);
            var selected = Complete(select);
            Require(selected.Submitted && native.Mounts.SequenceEqual(new[] { 0, 2 }) && float.IsNaN(GimbalController.TargetPitchDeg),
                "The held pad retired the click on MAVLink Tgt, or moved the gimbal before it: " + selected.Message);
            var servo = ResetServo(out _); Known();
            var first = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            servo.Configure = () => first.Task;
            GimbalController.ApplyScreenStick(1, 1, .05f, true); WaitForConfigure(servo);
            var center = GimbalController.RequestScreenTargetAsync(0, 0, 0);
            for (int index = 0; index < 5; index++) { GimbalController.ApplyScreenStick(1, 1, .05f, true); }
            first.SetResult(true);
            clock.Expect(50, "There is no pause before Center"); clock.End(50);
            Require(Complete(center).Submitted && servo.ServoTargets.Skip(1).SequenceEqual(new[] { (14, 1500), (15, 1500) }),
                "Center during a held pad was lost: " + center.Result.Message);
            DrainGimbal();
            GimbalController.ApplyScreenStick(1, 1, .05f, true); DrainGimbal();
            Require(servo.ServoTargets.Count == 5 && servo.ServoTargets.Last() == (15, 1517),
                "The held pad did not go on from the center after the click");
        }
    }
    private static void FailedRequestStaysOffTheScreen()
    {
        var connection = Reset();
        Require(Complete(GimbalController.RequestScreenTargetAsync(-20, 0, 10)).Submitted, "The fixture target was refused");
        int reads = 0;
        // The second read is the one of the request itself.
        OutputController.CurrentConnection = () => ++reads == 2 ? throw new InvalidOperationException("injected fault") : connection;
        try { GimbalController.ApplyScreenStick(0, 1, .05f, true); DrainGimbal(); }
        finally { OutputController.CurrentConnection = () => MissionPlanner.MainV2.comPort; }
        Require(connection.Targets == 1 && GimbalController.TargetPitchDeg == -20 &&
            GimbalController.LastCommandStatus.Contains("injected fault"),
            "A request that failed left " + GimbalController.TargetPitchDeg + " deg on the screen: " +
            GimbalController.LastCommandStatus);
        Require(Complete(GimbalController.RequestScreenTargetAsync(0, 0, 0)).Submitted, "No request was possible after a fault");
    }
    private static void RefusedMovementStaysOffTheScreen()
    {
        var connection = Reset();
        Require(Complete(GimbalController.RequestScreenTargetAsync(-20, 0, 10)).Submitted, "The fixture target was refused");
        connection.giveComport = true;
        for (int sample = 0; sample < 5; sample++) { GimbalController.ApplyScreenStick(1, 1, .05f, true); DrainGimbal(); }
        Require(GimbalController.TargetPitchDeg == -20 && GimbalController.TargetYawDeg == 10 &&
            GimbalController.LastCommandStatus.Contains("busy"),
            "The screen moved to " + GimbalController.TargetPitchDeg + " deg, but nothing was sent on a busy link");
        connection.giveComport = false;
        GimbalController.ApplyScreenStick(0, 1, .05f, true); DrainGimbal();
        Require(connection.Pitch == -1700 && connection.Yaw == 1000, "The refused movements were added to the next one");
    }
    private static void PitchStickKeepsYaw()
    {
        var connection = Reset();
        Require(Complete(GimbalController.RequestScreenTargetAsync(0, 0, 40)).Submitted, "The fixture yaw was refused");
        GimbalController.ApplyStick(0, 1, 10, .1f, true); DrainGimbal();
        Require(connection.Pitch == 100 && connection.Yaw == 4000,
            "A pitch stick turned the yaw of a native mount from 40 deg to " + connection.Yaw / 100 + " deg");
    }
    private static void MovementNeedsMavlinkTargeting()
    {
        foreach (var mode in new[] { MountMode.Retract, MountMode.Neutral, MountMode.RcTargeting })
        {
            var connection = Reset();
            Require(Complete(GimbalController.RequestScreenTargetAsync(-20, 0, 10)).Submitted &&
                Complete(GimbalController.SetModeAsync(mode)).Submitted, "The fixture mode was refused");
            foreach (bool screen in new[] { true, false })
            {
                if (screen) { GimbalController.ApplyScreenStick(1, 1, .1f, true); }
                else { GimbalController.ApplyStick(1, 1, .1f, true); }
                DrainGimbal();
                Require(float.IsNaN(GimbalController.TargetPitchDeg) && float.IsNaN(GimbalController.TargetYawDeg) &&
                    connection.Targets == 1, "A stick moved the gimbal in the mode " + mode +
                    ", or the screen shows an angle: " + GimbalController.TargetPitchDeg);
                Require(GimbalController.LastCommandStatus.Contains("MAVLink Tgt"), "No reason was given in the mode " + mode);
            }
        }
    }
    // In each other mode the autopilot or the RC transmitter moves the gimbal. The angle from before is then not known.
    private static void ADifferentModeMakesTheAnglesUnknown()
    {
        foreach (var mode in new[] { MountMode.Retract, MountMode.Neutral, MountMode.RcTargeting })
        {
            var connection = Reset();
            Require(Complete(GimbalController.RequestScreenTargetAsync(-30, 0, 20)).Submitted, "The fixture target was refused");
            connection.Configure = () => Task.FromResult(false);
            Require(!Complete(GimbalController.SetModeAsync(mode)).Submitted && GimbalController.TargetPitchDeg == -30 &&
                GimbalController.TargetYawDeg == 20, "A refused " + mode + " made the angles unknown");
            connection.Configure = () => Task.FromResult(true);
            Require(Complete(GimbalController.SetModeAsync(mode)).Submitted, "The fixture mode was refused");
            Require(!GimbalController.TryWrittenTarget(out float pitch, out _, out _, out string refusal) &&
                refusal == GimbalController.UnknownAngle, "Tracking can start after " + mode + " from the old pitch " + pitch);
            Require(Complete(GimbalController.SetModeAsync(MountMode.MavlinkTargeting)).Submitted, "The fixture mode was refused");
            int targets = connection.Targets;
            GimbalController.NudgeScreenTarget(0, 1, 2); DrainGimbal();
            Require(connection.Targets == targets && GimbalController.LastInputStatus == GimbalController.UnknownAngle,
                "After " + mode + " and MAVLink Tgt, an arrow key moved the gimbal from the old angle");
            Require(Complete(GimbalController.RequestScreenTargetAsync(0, 0, 0)).Submitted &&
                GimbalController.TryWrittenTarget(out _, out _, out _, out _), "Center after " + mode + " does not make the angles known");
        }
    }
    // The ACK of the first sample is lost. Without a limit, 1.9 s of a held stick go out as one movement.
    private static void HeldStickWaitsForAnAnswer()
    {
        using (var clock = new TestClock())
        {
            var connection = ResetServo(out _); Known();
            var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            connection.Configure = () => held.Task;
            GimbalController.ApplyScreenStick(0, 1, .05f, true); WaitForConfigure(connection);
            clock.Advance(50); GimbalController.ApplyScreenStick(0, 1, .05f, true);
            Require(GimbalController.TargetPitchDeg == 6, "A stick does not go on during a short command");
            clock.Advance(200);
            for (int index = 0; index < 35; index++) { clock.Advance(50); GimbalController.ApplyScreenStick(0, 1, .05f, true); }
            Require(GimbalController.TargetPitchDeg == 6 && GimbalController.LastInputStatus.Contains("no answer yet"),
                "Without an answer for 2 s, the held stick moved the target to " + GimbalController.TargetPitchDeg + " deg");
            held.SetResult(true); clock.Drain();
            Require(connection.ServoTargets.SequenceEqual(new[] { (14, 1517), (15, 1500), (14, 1533), (15, 1500) }),
                "After the late answer the gimbal got " + string.Join(" ", connection.ServoTargets));
            GimbalController.ApplyScreenStick(0, 1, .05f, true); clock.Drain();
            Require(GimbalController.TargetPitchDeg == 9, "The held stick does not go on after the answer");
        }
    }
    // Three axes, and each ACK comes after 0.15 s. The movement of the whole command must not collect in one step.
    private static void SlowAnswersDoNotCollectMovement()
    {
        using (var clock = new TestClock())
        {
            var connection = Reset();
            var config = new NOMADConfig { SelectedGimbalAxes = new[] { new ServoGimbalAxis { Axis = "Pitch", Channel = 14 },
                new ServoGimbalAxis { Axis = "Yaw", Channel = 15 }, new ServoGimbalAxis { Axis = "Roll", Channel = 16 } } };
            OutputController.Initialize(config); GimbalController.ApplyProfile(config); Known();
            TaskCompletionSource<bool> answer = null;
            connection.Configure = () =>
            {
                var next = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
                Volatile.Write(ref answer, next);
                return next.Task;
            };
            GimbalController.ApplyScreenStick(0, 1, .05f, true);
            for (int axis = 0; axis < 3; axis++)
            {
                Require(SpinWait.SpinUntil(() => Volatile.Read(ref answer) != null, 5000), "Axis " + axis + " was not sent");
                for (int index = 0; index < 3; index++) { clock.Advance(50); GimbalController.ApplyScreenStick(0, 1, .05f, true); }
                if (axis == 2) { connection.Configure = () => Task.FromResult(true); }
                Interlocked.Exchange(ref answer, null).SetResult(true);
            }
            clock.Drain();
            // One sample at the start, and four in 0.2 s.
            Require(connection.ServoTargets.Count == 6 && connection.ServoTargets[3] == (14, 1583) &&
                GimbalController.TargetPitchDeg == 15, "Three slow answers collected a movement to " +
                GimbalController.TargetPitchDeg + " deg: " + string.Join(" ", connection.ServoTargets));
        }
    }
    // The operator presses an arrow key and also holds a stick.
    private static void ArrowKeySurvivesAStick()
    {
        foreach (bool waits in new[] { false, true })
        using (var clock = new TestClock())
        {
            var connection = ResetServo(out _); Known();
            var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            connection.Configure = () => held.Task;
            if (waits) { GimbalController.ApplyScreenStick(0, 1, .05f, true); WaitForConfigure(connection); }
            GimbalController.NudgeScreenTarget(1, 0, 2);
            if (!waits) { WaitForConfigure(connection); }
            for (int index = 0; index < 5; index++) { GimbalController.ApplyScreenStick(0, 1, .05f, true); }
            GimbalController.EndStick();
            held.SetResult(true); clock.Drain();
            Require(connection.ServoTargets.Skip(waits ? 1 : 0).SequenceEqual(new[] { (14, waits ? 1517 : 1500), (15, 1511) }) &&
                GimbalController.LastInputStatus.StartsWith("Servo targets acknowledged"),
                "A held stick deleted an arrow key that " + (waits ? "waited" : "ran") + ": " +
                string.Join(" ", connection.ServoTargets) + " / " + GimbalController.LastInputStatus);
        }
    }
    private static void PadReleaseLeavesTheOtherStick()
    {
        using (var clock = new TestClock())
        {
            var connection = ResetServo(out _); Known();
            var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            connection.Configure = () => held.Task;
            var pad = new GimbalInputState(GimbalController.EndStick);
            pad.CanMove(true, 0, 0, 1, 1);
            Require(pad.CanMove(true, 1, 0, 1, 1), "The fixture pad does not move");
            GimbalController.ApplyStick(0, 1, .05f, true); WaitForConfigure(connection);
            GimbalController.ApplyStick(0, 1, .05f, true);
            pad.CanMove(true, 0, 0, 1, 1);
            GimbalController.ApplyStick(0, 1, .05f, true);
            held.SetResult(true); clock.Drain();
            Require(connection.ServoTargets.SequenceEqual(new[] { (14, 1517), (15, 1500), (14, 1533), (15, 1500) }),
                "After the release of the pad, the other stick does not go on: " + string.Join(" ", connection.ServoTargets));
        }
    }
    private static void PayloadTellsAHeldStick()
    {
        foreach (bool waits in new[] { false, true })
        using (var clock = new TestClock())
        {
            var connection = ResetServo(out var config); Known();
            var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            connection.Configure = () => held.Task;
            GimbalController.ApplyScreenStick(0, 1, .05f, true); WaitForConfigure(connection);
            if (waits) { GimbalController.ApplyScreenStick(0, 1, .05f, true); }
            var reasons = Refusals(() => { GimbalController.NotifyServoInput(config, 14, 1750); GimbalController.EndStick(); });
            held.SetResult(true); clock.Drain();
            Require(GimbalController.LastInputStatus.Contains("payload") && reasons.Count == 0 && connection.ServoTargets.Count == 1,
                "A payload stopped a held stick, but the line shows: " + GimbalController.LastInputStatus + ", with " +
                reasons.Count + " notifications");
        }
    }
    // The end of a movement calls EndStick one time, also when the input goes away.
    private static void EndOfAMovementIsReportedOneTime()
    {
        int ended = 0;
        var input = new GimbalInputState(() => ended++);
        foreach (var (name, end) in new (string, Action)[] { ("a release", () => input.CanMove(true, 0, 0, 1, 1)),
            ("a lost input", () => input.CanMove(false, 1, 0, 1, 1)), ("a reset", () => input.Reset()),
            ("a new aircraft", () => input.CanMove(true, 1, 0, 2, 1)), ("a payload on the gimbal", () => input.CanMove(true, 1, 0, 1, 2)) })
        {
            input.CanMove(true, 0, 0, 1, 1); ended = 0;
            Require(input.CanMove(true, 1, 0, 1, 1) && input.CanMove(true, 1, 0, 1, 1) && ended == 0, "The fixture does not move");
            end(); end();
            Require(ended == 1, "After " + name + ", the end of the movement came " + ended + " times");
        }
    }
    // The operator selects a different aircraft and comes back during a command.
    // An attitude report of the mount that stands still since the given time.
    private static void Report(float pitch, float? yaw = 0, long? since = null, bool moves = false) => GimbalController.Observe(
        GimbalController.BindingRevision, moves ? (long?)null : since ?? GimbalController.Ticks(), pitch, yaw);
    private static string StartRefusal()
    { GimbalController.TryWrittenTarget(out _, out _, out _, out string refusal); return refusal; }
    private static void MountReportGivesTheAngles()
    {
        using (var clock = new TestClock())
        {
            var connection = Reset(); clock.Advance(1100);
            Report(-60, moves: true);
            Require(StartRefusal() == GimbalController.UnknownAngle, "A mount that moves gave its angles: " + StartRefusal());
            Report(-60, 20);
            Require(GimbalController.TargetPitchDeg == -60 && GimbalController.TargetRollDeg == 0 &&
                GimbalController.TargetYawDeg == 20 && StartRefusal() == null && GimbalController.FromReport,
                "After a new connection, the report of the mount did not give the angles: " + GimbalController.TargetPitchDeg);
            GimbalController.NudgeScreenTarget(0, 1, 2); clock.Drain();
            Require(connection.Pitch == -5800 && connection.Yaw == 2000 && !GimbalController.FromReport,
                "An arrow key did not start from the reported angles: " + connection.Pitch + " / " + connection.Yaw);
            // The pilot turns the camera with the transmitter.
            clock.Advance(1100);
            Report(-30, 20, moves: true);
            Require(StartRefusal()?.Contains("not at its last command") == true,
                "Tracking can start while the pilot moves the camera: " + StartRefusal());
            clock.Advance(600);
            Require(StartRefusal() == null, "Without new reports, tracking stays refused: " + StartRefusal());
            Report(-10, 20);
            GimbalController.NudgeScreenTarget(0, 1, 2); clock.Drain();
            Require(connection.Pitch == -800, "After the pilot moved the camera, an arrow key sent " + connection.Pitch);
            // The normal error of a mount does not change the command.
            clock.Advance(1100); Report(-11, 23);
            Require(GimbalController.TargetPitchDeg == -8 && GimbalController.TargetYawDeg == 20, "A small error of the mount changed " +
                "the command to " + GimbalController.TargetPitchDeg + " / " + GimbalController.TargetYawDeg);
            // Straight down, the report has no exact yaw. The last one stays, so the arrow keys still work.
            Report(-90, null);
            Require(GimbalController.TargetPitchDeg == -90 && GimbalController.TargetYawDeg == 20 && StartRefusal() == null,
                "Straight down, NOMAD forgot the yaw: " + GimbalController.TargetYawDeg + ", " + StartRefusal());
        }
        using (var clock = new TestClock())
        {
            Reset(); long old = GimbalController.BindingRevision;
            Reset(); clock.Advance(1100);
            Report(-90, null);
            Require(GimbalController.TargetPitchDeg == -90 && StartRefusal() == GimbalController.UnknownAngle,
                "Straight down, NOMAD knows a yaw that nobody reported: " + GimbalController.TargetYawDeg);
            Reset(); old = GimbalController.BindingRevision; Reset(); clock.Advance(1100);
            GimbalController.Observe(old, GimbalController.Ticks(), -60, 0);
            Require(float.IsNaN(GimbalController.TargetPitchDeg), "The mount of the aircraft before gave the angles");
            Require(Complete(GimbalController.SetModeAsync(MountMode.RcTargeting)).Submitted, "The fixture mode was refused");
            clock.Advance(1100); Report(-60);
            Require(float.IsNaN(GimbalController.TargetPitchDeg), "In RC mode, a report gave the start of a movement");
        }
    }
    // The mount turns 30 deg/s and its report comes late. Arrow keys before and during the travel count from the command.
    private static void SlowMountKeepsTheCommand()
    {
        foreach (int late in new[] { 700, 2500 })
        using (var clock = new TestClock())
        {
            var connection = Reset(); Known(); clock.Advance(1100); Report(0);
            var command = GimbalController.RequestScreenTargetAsync(-60, 0, 0); clock.Drain(); Complete(command);
            for (int time = 0; time <= late + 3300; time += 50)
            {
                double mount = time < late ? 0 : Math.Max(-62, -.03 * (time - late));
                Report((float)mount, 0, GimbalController.Ticks() - Stopwatch.Frequency / 2, mount < 0 && mount > -62);
                Require(GimbalController.TargetPitchDeg <= -60, "A report that is " + late + " ms late set the command back to " +
                    GimbalController.TargetPitchDeg + " deg");
                if (time == 500 || time == late + 800) { GimbalController.NudgeScreenTarget(0, -1, 1); clock.Drain(); }
                clock.Advance(50);
            }
            Require(connection.Pitch == -6200 && GimbalController.TargetPitchDeg == -62 && StartRefusal() == null,
                "Two arrow keys during the travel to -60 deg gave " + connection.Pitch + ", not -62 deg");
            Report(0);
            Require(GimbalController.TargetPitchDeg == 0, "After the pilot moved the mount back to its old place, the angle is " +
                GimbalController.TargetPitchDeg);
            // A new command comes during a travel, and the report shows the end of that travel first.
            Report(-40, moves: true);
            command = GimbalController.RequestScreenTargetAsync(10, 0, 0); clock.Drain(); Complete(command);
            clock.Advance(600); Report(-60, 0, GimbalController.Ticks() - Stopwatch.Frequency / 2);
            Require(GimbalController.TargetPitchDeg == 10, "The end of an earlier travel changed the new command to " +
                GimbalController.TargetPitchDeg);
        }
    }
    // A mount at its mechanical limit gets Look Down again, and a command that the link lost.
    private static void CommandWithoutMovementEnds()
    {
        foreach (var (stands, command) in new[] { (-80, -90), (0, -60) })
        using (var clock = new TestClock())
        {
            var connection = Reset(); clock.Advance(1100); Report(stands);
            var sent = GimbalController.RequestScreenTargetAsync(command, 0, 0); clock.Drain(); Complete(sent);
            clock.Advance(4900); Report(stands, 0, GimbalController.Ticks() - Stopwatch.Frequency / 2);
            Require(GimbalController.TargetPitchDeg == command && StartRefusal()?.Contains("not at its last command") == true,
                "Before 5 s, a mount at " + stands + " deg gave the angle " + GimbalController.TargetPitchDeg);
            clock.Advance(200); Report(stands, 0, GimbalController.Ticks() - Stopwatch.Frequency / 2);
            Require(GimbalController.TargetPitchDeg == stands && StartRefusal() == null, "5 s after a command to " + command +
                " deg that did not move the mount, the angle is " + GimbalController.TargetPitchDeg + ": " + StartRefusal());
            GimbalController.NudgeScreenTarget(0, 1, 2); clock.Drain();
            Require(connection.Pitch == (stands + 2) * 100, "The next arrow key sent " + connection.Pitch);
        }
    }
    private static void SameAircraftAgainStartsNew()
    {
        var connection = ResetServo(out _);
        // The fake reports a command before NOMAD records its angle, so the old angles must be there from the start.
        Known();
        OutputController.ConnectionChanged += GimbalController.InvalidateInput;
        try
        {
            var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            connection.Configure = () => held.Task;
            var running = GimbalController.RequestScreenTargetAsync(45, 0, 90);
            WaitForConfigure(connection);
            var waiting = GimbalController.RequestScreenTargetAsync(-45, 0, 0);
            foreach (int system in new[] { 8, 4 }) { connection.sysidcurrent = system; OutputController.RefreshConnection(); }
            held.SetResult(true);
            Require(!Complete(waiting).Submitted && !Complete(running).Submitted, "A click from before the change was sent");
            DrainGimbal();
            Require(connection.ServoTargets.Count == 1 && GimbalController.LastInputStatus == "Idle" &&
                !GimbalController.TryWrittenTarget(out float pitch, out _, out _, out string refusal) && float.IsNaN(pitch) &&
                refusal == GimbalController.UnknownAngle, "The first aircraft came back with the command from before: " +
                GimbalController.TargetPitchDeg + " deg, " + GimbalController.LastInputStatus);
        }
        finally { OutputController.ConnectionChanged -= GimbalController.InvalidateInput; }
    }
    private static void ModeOfTheOldAircraftIsForgotten()
    {
        var connection = Reset();
        MountMode? shown = null;
        Action<MountMode> onMode = mode => shown = mode;
        OutputController.ConnectionChanged += GimbalController.InvalidateInput;
        GimbalController.ModeChanged += onMode;
        try
        {
            Require(Complete(GimbalController.SetModeAsync(MountMode.Retract)).Submitted && shown == MountMode.Retract,
                "The fixture mode was refused");
            connection.sysidcurrent = 8;
            OutputController.RefreshConnection();
            Require(GimbalController.SelectedMode == MountMode.MavlinkTargeting && shown == MountMode.MavlinkTargeting,
                "A new aircraft shows the mode of the aircraft before: " + GimbalController.SelectedMode);
            Require(GimbalController.LastCommandStatus == "Idle",
                "A new aircraft shows the last status of the aircraft before: " + GimbalController.LastCommandStatus);
        }
        finally
        {
            GimbalController.ModeChanged -= onMode;
            OutputController.ConnectionChanged -= GimbalController.InvalidateInput;
        }
    }
    private static void SharedTrackingClaim()
    {
        var connection = Reset();
        var held = new TaskCompletionSource<bool>();
        connection.Configure = () => held.Task;
        long first = GimbalController.ClaimTracking();
        var pending = Track(current: () => first == GimbalController.CurrentTrackingClaim);
        WaitForConfigure(connection);
        long second = GimbalController.ClaimTracking();
        held.SetResult(true);
        Require(second > first && Complete(pending).Outcome == GimbalRequestOutcome.Unknown && connection.Targets == 0,
            "New video owner allowed the previous owner's pending target through");
        Require(Complete(Track(current: () => second == GimbalController.CurrentTrackingClaim)).Submitted &&
            connection.Targets == 1 && GimbalController.CurrentTrackingClaim == second,
            "Retired owner completion invalidated the new tracking claim");
    }
    private static void ServoGimbalTargets()
    {
        foreach (bool reversed in new[] { false, true })
        {
            var fractionalConnection = Reset();
            var axis = new ServoGimbalAxis { MinimumAngleDeg = -30.1, MaximumAngleDeg = 30.1, Reversed = reversed };
            var fractionalConfig = new NOMADConfig { SelectedGimbalAxes = new[] { axis } };
            OutputController.Initialize(fractionalConfig); GimbalController.ApplyProfile(fractionalConfig);
            foreach (int endpoint in new[] { 1000, 2000 })
            {
                Require(axis.TryAngle(endpoint, out float angle) && axis.TryPwm(angle, out int pwm) && pwm == endpoint,
                    "A fractional calibration endpoint could not round-trip its PWM: " + endpoint);
                Require(Complete(GimbalController.RequestScreenTargetAsync(angle, 0, 0)).Submitted &&
                    fractionalConnection.ServoTargets.Last() == (1, endpoint),
                    "A fractional calibration endpoint did not reach the native servo helper");
            }
            Require(Complete(GimbalController.LookDownAsync()).Submitted && fractionalConnection.ServoTargets.Last() == (1, reversed ? 2000 : 1000),
                "Look down did not stop at the limit of a servo gimbal");
            int before = fractionalConnection.ServoTargets.Count;
            foreach (float angle in new[] { -30.10001f, 30.10001f })
            { Require(!Complete(GimbalController.RequestScreenTargetAsync(angle, 0, 0)).Submitted,
                "A target outside the fractional calibration was accepted"); }
            Require(fractionalConnection.ServoTargets.Count == before, "An invalid fractional target reached a servo");
        }
        var connection = Reset();
        var config = new NOMADConfig { SelectedVideoInputName = "Camera A", SelectedGimbalAxes = new[]
        {
            new ServoGimbalAxis { Axis = "Pitch", Channel = 14, MaximumPwm = 1800 },
            new ServoGimbalAxis { Axis = "Yaw", Channel = 15, MinimumAngleDeg = -180, MaximumAngleDeg = 180, Reversed = true },
            new ServoGimbalAxis { Axis = "Roll", Channel = 16, MinimumPwm = 1100, MaximumPwm = 1900 },
        } };
        OutputController.Initialize(config); GimbalController.ApplyProfile(config);
        var result = Complete(GimbalController.RequestScreenTargetAsync(45, -45, 90));
        Require(result.Submitted && connection.Modes == 0 && connection.Targets == 0 &&
            connection.ServoTargets.Count == 3 && connection.ServoTargets[0] == (14, 1600) &&
            connection.ServoTargets[1] == (15, 1250) && connection.ServoTargets[2] == (16, 1300) &&
            connection.AcknowledgementRequested && connection.LastSystem == 4 && connection.LastComponent == 2,
            "Custom gimbal did not send three calibrated, reversed, ACK-requested servo targets to the captured aircraft");
        int commands = connection.ServoTargets.Count;
        Require(!Complete(GimbalController.RequestScreenTargetAsync(180, 0, 0)).Submitted &&
            connection.ServoTargets.Count == commands, "An out-of-calibration gimbal target reached a servo");
        foreach (int count in new[] { 1, 2 })
        {
            config.SelectedGimbalAxes = new[]
            {
                new ServoGimbalAxis { Axis = "Pitch", Channel = 14 },
                new ServoGimbalAxis { Axis = "Yaw", Channel = 15 },
            }.Take(count).ToArray();
            GimbalController.ApplyProfile(config);
            commands = connection.ServoTargets.Count;
            Require(Complete(GimbalController.RequestScreenTargetAsync(0, 0, 0)).Submitted &&
                connection.ServoTargets.Count == commands + count, "One/two-axis gimbal dispatched the wrong outputs");
        }
        var input = new GimbalInputState();
        input.CanMove(true, 0, 0, 1, 1);
        Require(input.CanMove(true, 1, 0, 1, 1) && !input.CanMove(true, 1, 0, 1, 2),
            "Changing camera gimbal bindings retained a held joystick input");
        foreach (string change in new[] { "camera", "calibration", "slider" })
        {
            connection = Reset();
            config = new NOMADConfig { SelectedVideoInputName = "Camera A", SelectedGimbalAxes = new[]
            {
                new ServoGimbalAxis { Axis = "Pitch", Channel = 14 },
                new ServoGimbalAxis { Axis = "Yaw", Channel = 15 },
            } };
            OutputController.Initialize(config); GimbalController.ApplyProfile(config);
            var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            connection.Configure = () => held.Task;
            var pending = GimbalController.RequestScreenTargetAsync(10, 0, 20);
            WaitForConfigure(connection);
            if (change == "camera") { config.SelectedVideoInputName = "Camera B"; }
            else if (change == "calibration") { config.SelectedGimbalAxes[1].MaximumPwm = 1900; }
            else { GimbalController.NotifyServoInput(config, 14, 1800); }
            held.SetResult(true);
            result = Complete(pending);
            Require(!result.Submitted && connection.ServoTargets.Count == 1,
                "A changed " + change + " dispatched the remaining axes of a retired gimbal pose");
        }
    }
    private static void ContinuousManualServoTargets()
    {
        foreach (bool screen in new[] { false, true })
        foreach (string interruption in new[] { "none", "release", "slider", "mode", "arrow" })
        using (var clock = new TestClock())
        {
            var connection = Reset();
            var config = new NOMADConfig { SelectedGimbalAxes = new[]
            {
                new ServoGimbalAxis { Axis = "Pitch", Channel = 14 },
                new ServoGimbalAxis { Axis = "Yaw", Channel = 15 },
                new ServoGimbalAxis { Axis = "Roll", Channel = 16 },
            } };
            OutputController.Initialize(config); GimbalController.ApplyProfile(config); Known();
            var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            connection.Configure = () => held.Task;
            Action sample = () =>
            {
                if (screen) { GimbalController.ApplyScreenStick(1, 1, .05f, true); }
                else { GimbalController.ApplyStick(1, 1, .05f, true); }
            };
            sample(); WaitForConfigure(connection);
            try
            {
                sample(); sample();
                if (interruption == "release") { GimbalController.EndStick(); }
                if (interruption == "slider") { GimbalController.NotifyServoInput(config, 14, 1800); }
                if (interruption == "mode") { GimbalController.SetMode(MountMode.Neutral); }
                if (interruption == "arrow") { GimbalController.NudgeScreenTarget(1, 0, 2); }
            }
            finally { held.SetResult(true); }
            clock.Drain();
            int[] channels = { 14, 15, 16 };
            int[] Poses(int skip) => connection.ServoTargets.Skip(skip).Select(target => target.Channel).ToArray();
            int Pwm(int index) => connection.ServoTargets[index].Pwm;
            if (interruption == "arrow")
            {
                Require(Poses(1).SequenceEqual(channels) && Pwm(1) == 1500 + (int)Math.Round(GimbalController.TargetPitchDeg * 1000 / 180),
                    "An arrow key during a stick request was lost");
                continue;
            }
            if (interruption == "release")
            {
                Require(connection.ServoTargets.Count == 3 && Pwm(0) == 1517 && GimbalController.TargetPitchDeg == 3 &&
                    GimbalController.LastInputStatus.StartsWith("Servo targets acknowledged"),
                    "A movement that waited went out after the release of the stick: " + string.Join(" ", connection.ServoTargets) +
                    " / " + GimbalController.TargetPitchDeg + " / " + GimbalController.LastInputStatus);
                continue;
            }
            if (interruption != "none")
            {
                Require(connection.ServoTargets.Count == 1,
                    interruption + " did not retire the remaining axes of a continuous manual pose");
                continue;
            }
            Require(Poses(0).Take(3).SequenceEqual(channels) &&
                connection.ServoAcknowledgements.All(ack => ack),
                "Continuous manual samples starved later servo axes while the first ACK was pending");
            Require(GimbalController.TargetPitchDeg == 9 && GimbalController.TargetYawDeg == (screen ? 9 : 0) &&
                GimbalController.TargetRollDeg == (screen ? 0 : -9),
                "An older manual command completion overwrote newer integrated input");
            // The stick is still held: the gimbal goes to the last target.
            Require(Poses(3).SequenceEqual(channels) && Pwm(3) == 1550 && Pwm(4) == (screen ? 1550 : 1500) &&
                Pwm(5) == (screen ? 1500 : 1450),
                "The screen shows 9 deg, but the last pitch output was " + connection.ServoTargets.Last(item => item.Channel == 14).Pwm);
        }
    }
    private static void ServoTrackingStream()
    {
        var connection = Reset();
        var config = new NOMADConfig { SelectedGimbalAxes = new[]
        {
            new ServoGimbalAxis { Axis = "Pitch", Channel = 14 },
            new ServoGimbalAxis { Axis = "Yaw", Channel = 15, Reversed = true },
        } };
        OutputController.Initialize(config); GimbalController.ApplyProfile(config); GimbalController.ClaimTracking();
        Require(Complete(Track()).Submitted && connection.ServoAcknowledgements.SequenceEqual(new[] { true, true }),
            "First tracking pose did not confirm both configured servo outputs");
        // The link can continue writing while ACKs are delayed or absent.
        var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        connection.Configure = () => held.Task;
        for (int frame = 0; frame < 30; frame++)
        {
            var result = Complete(Track(-12 + frame * .1f, 7 + frame * .1f));
            Require(result.Submitted && !result.Message.Contains("acknowledged"),
                "Continuous servo tracking waited on an ACK or claimed acceptance");
        }
        Require(connection.ServoTargets.Count == 62 && connection.ServoAcknowledgements.Skip(2).All(ack => !ack),
            "Fresh servo targets were queued behind acknowledgements or emitted native retries");
        int commands = connection.ServoTargets.Count;
        Require(Complete(Track(current: () => false)).Outcome == GimbalRequestOutcome.NotSent &&
            connection.ServoTargets.Count == commands, "A retired tracking sample entered the servo stream");
        GimbalController.ClaimTracking(); connection.ConfigureEntered.Reset();
        var pending = Track(); WaitForConfigure(connection);
        GimbalController.NotifyServoInput(config, 14, 1500); held.SetResult(true);
        Require(Complete(pending).Outcome == GimbalRequestOutcome.Unknown &&
            connection.ServoTargets.Count == commands + 1 && connection.ServoAcknowledgements.Last(),
            "A new claim skipped confirmation or manual override let its remaining servo axes through");
        connection.Configure = () => Task.FromResult(true);
        Require(Complete(Track()).Submitted && connection.ServoAcknowledgements.Skip(commands).All(ack => ack),
            "Partially retired servo setup incorrectly enabled streaming");
        config.SelectedGimbalAxes[0].MaximumPwm = 1900;
        Require(Complete(Track()).Submitted && connection.ServoAcknowledgements.Last(),
            "Changed calibration reused a previous servo stream's confirmation");
        Require(Complete(Track()).Submitted && !connection.ServoAcknowledgements.Last(),
            "Confirmed replacement calibration did not enable fresh streaming");
        Require(Complete(GimbalController.RequestScreenTargetAsync(0, 0, 0)).Submitted &&
            connection.ServoAcknowledgements.Last(), "A manual servo target lost native ACK/retry semantics");
        Require(Complete(Track()).Submitted && connection.ServoAcknowledgements.Last(),
            "Manual control did not invalidate the continuous servo confirmation");
        GimbalController.ClaimTracking(); connection.Configure = () => Task.FromResult(false);
        for (int attempt = 0; attempt < 2; attempt++)
        {
            commands = connection.ServoTargets.Count;
            Require(Complete(Track()).Outcome == GimbalRequestOutcome.Unknown &&
                connection.ServoTargets.Count == commands + 1 && connection.ServoAcknowledgements.Last(),
                "A rejected setup enabled servo streaming or dispatched its remaining axes");
        }
        connection.Configure = () => Task.FromResult(true);
        Require(Complete(Track()).Submitted && Complete(Track()).Submitted && !connection.ServoAcknowledgements.Last(),
            "Fresh confirmation after a rejected setup did not restore the servo stream");
        connection.sysidcurrent = 8;
        Require(Complete(Track()).Submitted && connection.LastSystem == 8 && connection.ServoAcknowledgements.Last(),
            "New aircraft identity reused the previous servo stream's confirmation");
    }

    // The operator needs the arrow keys also when the file cannot have the choice.
    private static void ArrowKeysWithFailedSave()
    {
        var profiles = new NOMADProfiles();
        int writes = 0, changes = 0;
        void Changed(bool enabled) => changes++;
        profiles.Write = () => { writes++; throw new System.IO.IOException("Disk is full"); };
        using (new GimbalArrowKeyFilter(profiles))
        {
            GimbalArrowKeyFilter.EnabledChanged += Changed;
            try
            {
                GimbalArrowKeyFilter.SetEnabled(true);
                Require(GimbalArrowKeyFilter.Enabled && profiles.Selected.Config.GimbalArrowKeysEnabled && changes == 1,
                    "A failed save refused the arrow keys");
                Require(writes == 1 && profiles.Report == "Arrow keys changed. Disk is full",
                    "A failed save of the arrow keys gave no report: " + profiles.Report);
                profiles.Write = () => writes++;
                GimbalArrowKeyFilter.SetEnabled(false);
                Require(!GimbalArrowKeyFilter.Enabled && writes == 2 && changes == 2 && profiles.Report == "",
                    "The next save of the arrow keys did not end the report");
            }
            finally { GimbalArrowKeyFilter.EnabledChanged -= Changed; }
        }
    }

    // Independent cases: one failure does not hide the others.
    private static void OperatorInputCases()
    {
        var failures = new List<string>();
        foreach (var test in new Action[] { RepeatedModeIsSentAgain, ClickDuringARequestIsSent,
            SentCommandIsNotForgotten, FailedDisplayDoesNotStopTheGimbal, PayloadOutsideTheCalibrationMakesTheAngleUnknown,
            RefusedAxisGoesBackAlone, PoseIsNotKnownBeforeTheAnswer, BusyClickWaits, LinkThatGetsBusyIsBusy,
            RefusedInputGivesANotification, PayloadEndsAClickWithAReason, PayloadClickAloneMovesNoAngle, AutomaticWorkGivesWay,
            StoppedStepStaysTheLastCommand, LimitIsSentOneTime, MovementNeedsAKnownAngle, ADifferentModeMakesTheAnglesUnknown,
            HeldStickWaitsForAnAnswer, SlowAnswersDoNotCollectMovement, ArrowKeySurvivesAStick, PadReleaseLeavesTheOtherStick,
            PayloadTellsAHeldStick, EndOfAMovementIsReportedOneTime, SameAircraftAgainStartsNew,
            MountReportGivesTheAngles, SlowMountKeepsTheCommand, CommandWithoutMovementEnds,
            OldAircraftGetsAndGivesNothing,
            HeldStickDoesNotReplaceAClick, FailedRequestStaysOffTheScreen, RefusedMovementStaysOffTheScreen,
            PitchStickKeepsYaw, MovementNeedsMavlinkTargeting, ModeOfTheOldAircraftIsForgotten, PendingManualRetirement,
            ContinuousManualServoTargets })
        {
            try { test(); }
            catch (Exception error) { failures.Add(test.Method.Name + ": " + error.Message); }
        }
        Require(failures.Count == 0, string.Join(Environment.NewLine, failures));
    }

    private static int Main()
    {
        var connection = Reset();
        var result = Send();
        Require(result.Submitted && result.Message.Contains("not confirmed"), "Submission claimed vehicle acceptance");
        Require(connection.Modes == 1 && connection.Targets == 1 && connection.LastSystem == 4 &&
            connection.LastComponent == 2 && connection.Pitch == -1200 && connection.Roll == 700 && connection.Yaw == 0 &&
            !connection.AcknowledgementRequested, "Host target IDs/centidegrees/ACK policy changed");
        Send();
        Require(connection.Modes == 1 && connection.Targets == 2, "Repeated target reconfigured mount mode");
        TrackingAngles();
        ScreenAxisTargets();
        MalformedTargets();
        ArrowKeysWithFailedSave();
        TrackingRetirement();
        BlockingNativeHelpers();
        OperatorInputCases();
        ManualOverride(() => { _ = GimbalController.RequestPitchRollTargetAsync(0, 0); }, "Manual angle request");
        ManualOverride(() => GimbalController.SetMode(MountMode.Neutral), "Manual mode request", 0, 2);
        ManualOverride(() => { _ = GimbalController.SetModeAndTargetAsync(MountMode.MavlinkTargeting, 0, 0); }, "Snap target");
        ManualOverride(() => GimbalController.ApplyStick(1, 0, 0.05f, true), "Sending manual stick");
        ManualOverride(() => GimbalController.ApplyStick(1, 0, 0.05f, false), "Local manual stick", 0);
        ManualOverride(() => GimbalController.ApplyScreenStick(1, 0, .05f, true), "Mapped screen stick");
        ManualOverride(() => GimbalController.NudgeScreenTarget(1, 0, 2), "Mapped screen arrow");
        ManualOverride(() => { _ = GimbalController.RequestScreenTargetAsync(0, 0, 0); }, "Mapped screen preset");
        NeutralAndDispatchedTracking();
        SharedTrackingClaim();
        ServoGimbalTargets();
        ServoTrackingStream();
        RefusesChangedTarget(c => c.sysidcurrent = 8, "system selection");
        RefusesChangedTarget(c => c.compidcurrent = 9, "component selection");
        RefusesChangedTarget(c => c.BaseStream = new MissionPlanner.TestStream(), "stream replacement");
        RefusesChangedTarget(c => MissionPlanner.MainV2.comPort = new MissionPlanner.MAVLinkInterface(), "connection replacement");
        RefusesChangedTarget(c => OutputController.Initialize(new NOMADConfig()), "profile replacement");
        RefusesChangedTarget(c => c.Close(), "disconnect/reconnect on same stream");
        RefusesChangedTarget(c => c.Select(), "selection round trip");
        foreach (string unavailable in new[] { "closed", "readonly", "playback", "nativebusy" })
        {
            connection = Reset();
            connection.BaseStream.IsOpen = unavailable != "closed";
            connection.ReadOnly = unavailable == "readonly";
            connection.logreadmode = unavailable == "playback";
            connection.giveComport = unavailable == "nativebusy";
            Require(!Send().Submitted && connection.Modes == 0 && connection.Targets == 0,
                unavailable + " connection emitted a command");
            Require(!Complete(Track()).Submitted && connection.Modes == 0 && connection.Targets == 0,
                unavailable + " connection admitted tracking");
            if (unavailable == "nativebusy")
            {
                Require(Send().Outcome == GimbalRequestOutcome.Busy && connection.Modes == 0,
                    "Known native busy must be distinguished before any dispatch");
                connection.giveComport = false;
                Require(Send().Submitted && connection.Modes == 1 && connection.Targets == 1,
                    "A fresh request after native busy did not resume normally");
            }
        }
        foreach (double invalid in new[] { double.NaN, double.PositiveInfinity, -91, 91 })
        {
            connection = Reset();
            Require(!Send(pitch: invalid).Submitted && connection.Modes == 0, "Invalid pitch emitted a command");
        }
        connection = Reset();
        Require(!Send(current: () => false).Submitted && connection.Modes == 0, "Retired input callback dispatched");
        connection.Configure = () => Task.FromResult(false);
        Require(!Send().Submitted && connection.Targets == 0, "Rejected native configure allowed target");
        connection = Reset();
        var held = new TaskCompletionSource<bool>();
        connection.Configure = () => held.Task;
        var pending = OutputController.SendGimbalTargetAsync(2, -12, 7, 0, OutputController.Generation, null);
        WaitForConfigure(connection);
        var replacement = new MissionPlanner.MAVLinkInterface();
        MissionPlanner.MainV2.comPort = replacement;
        held.SetResult(true);
        result = Complete(pending);
        Require(result.Outcome == GimbalRequestOutcome.Unknown && connection.Targets == 0 && replacement.Modes == 0 &&
            replacement.Targets == 0, "Pending original command retargeted a new connection");
        connection = Reset();
        connection.Configure = () => throw new InvalidOperationException("injected write fault");
        result = Send();
        Require(result.Outcome == GimbalRequestOutcome.Unknown && connection.Modes == 1 && connection.Targets == 0,
            "Write exception was retried or presented as definite success");
        var input = new GimbalInputState();
        Require(!input.CanMove(false, 0, 0, 1), "Invalid sample was accepted");
        Require(!input.CanMove(true, 1, 0, 1), "Invalid sample falsely armed held deflection");
        Require(!input.CanMove(true, 0, 0, 1), "Centered stick moved the gimbal");
        Require(input.CanMove(true, 1, 0, 1), "Fresh motion after real center was blocked");
        Require(!input.CanMove(true, 1, 0, 2), "Held deflection crossed aircraft generation");
        connection = Reset();
        var repeated = System.Windows.Forms.Message.Create(IntPtr.Zero, 0x0100,
            (IntPtr)System.Windows.Forms.Keys.Up, (IntPtr)(1L << 30));
        OutputController.Initialize(new NOMADConfig()); Known();
        Require(GimbalArrowKeyFilter.TryHandleMessage(ref repeated), "The focused control gets the repeats of a held arrow key");
        DrainGimbal();
        Require(connection.Modes == 0 && connection.Targets == 0, "Held arrow repeated into new profile");
        MissionPlanner.MainV2.comPort = new MissionPlanner.MAVLinkInterface();
        OutputController.RefreshConnection(); Known();
        GimbalArrowKeyFilter.TryHandleMessage(ref repeated); DrainGimbal();
        Require(MissionPlanner.MainV2.comPort.Modes == 0 && MissionPlanner.MainV2.comPort.Targets == 0,
            "Held arrow repeated into new selected aircraft");
        var pressed = System.Windows.Forms.Message.Create(IntPtr.Zero, 0x0100, (IntPtr)System.Windows.Forms.Keys.Up, IntPtr.Zero);
        Require(GimbalArrowKeyFilter.TryHandleMessage(ref pressed), "The fixture key was not handled"); DrainGimbal();
        Require(MissionPlanner.MainV2.comPort.Targets == 1, "The first message of an arrow key did not move the gimbal");
        var other = System.Windows.Forms.Message.Create(IntPtr.Zero, 0x0100, (IntPtr)System.Windows.Forms.Keys.A, (IntPtr)(1L << 30));
        Require(!GimbalArrowKeyFilter.TryHandleMessage(ref other), "NOMAD took a key that is not an arrow key");
        int reads = 0;
        OutputController.CurrentConnection = () => { reads++; return connection; };
        OutputController.Shutdown();
        OutputController.RefreshConnection();
        long inactive = OutputController.Generation;
        Require(reads == 0, "Shutdown output owner resurrected host subscriptions");
        Require(!Send(inactive).Submitted && reads == 0, "Shutdown owner allowed native dispatch");
        OutputController.CurrentConnection = () => MissionPlanner.MainV2.comPort;
        Console.WriteLine("Native output tests passed (identity, profile, tracking, manual override, units and faults).");
        return 0;
    }
}
