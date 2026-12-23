// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Reflection;
using System.Threading;
using System.Threading.Tasks;
using Newtonsoft.Json.Linq;
using NOMAD.MissionPlanner;

// A payload Safe goes out at once, also on a busy link, and its status tells what happened.
internal static partial class PayloadTests
{
    private const string Sent = "Safe sent, not confirmed", Changed = "Aircraft or link changed";
    private static readonly (string Name, Action Run)[] SafeCases =
    {
        ("busy link without an answer", SafeOnBusyLink),
        ("stalled write", SafeWriteStalls),
        ("no other request waits", SafeHoldsNoOtherRequest),
        ("servo gimbal tracking", SafeDuringServoTracking),
        ("gimbal with ACK stops between its axes", SafeStopsGimbalBetweenAxes),
        ("activation of a servo stops at its Safe", () => ActivationStopsAtSafe("servo")),
        ("activation of a relay stops at its Safe", () => ActivationStopsAtSafe("lamp")),
        ("relay pulse stops at its Safe", () => ActivationStopsAtSafe("pump")),
        ("servo repeat stops at its Safe", () => ActivationStopsAtSafe("winch")),
        ("repeats of an activation", ActivationRepeats),
        ("termination during an activation and Safes without an answer", TerminationAtOnce),
        ("ACK rejected", SafeRejected),
        ("no answer, end of the Safe", SafeWithoutAnswerEnds),
        ("result of each payload until its accepted Safe", OwnResults),
        ("lock of each aircraft after a Safe without an answer", () => LockOfEachAircraft("safe")),
        ("lock of each aircraft after a rejected Safe", () => LockOfEachAircraft("rejected")),
        ("lock of each aircraft after an activation without an answer", () => LockOfEachAircraft("activation")),
        ("lock after new settings", LockAfterNewSettings),
        ("relay initialization in doubt", RelayInitializationInDoubt),
        ("request without an answer on a different connection", RequestOnOtherConnection),
        ("held gimbal stick after a Safe of its servo", SafeRetiresGimbalStick),
        ("age of each action of one sample", EachActionIsNotLate),
        ("pulse retired after its relay OFF", PulseRetiredAfterRelayOff),
        ("write fault", SafeWriteFault),
        ("aircraft change", () => SafeEndsOnChange("aircraft")),
        ("link change", () => SafeEndsOnChange("stream")),
        ("link closed before the write", SafeOnClosedLink),
        ("new aircraft while the old Safe waits", SafeForNewAircraft),
        ("three payloads without an answer", ThreeSafesWithoutAnswer),
        ("two payloads on a free link", TwoSafesOnFreeLink),
        ("input lost", () => AutomaticSafeOnBusyLink("lost")),
        ("conflict", () => AutomaticSafeOnBusyLink("conflict")),
        ("release", () => AutomaticSafeOnBusyLink("release")),
        ("Settings opens", () => AutomaticSafeOnBusyLink("settings")),
        ("exit", () => WithLongExit(() => AutomaticSafeOnBusyLink("exit"))),
        ("exit with a held axis", () => WithLongExit(ExitOnFreeLink)),
        ("exit with a stalled write", ExitWithStalledWrite),
        ("exit with a latched payload", ExitKeepsLatchedPayload),
        ("late activation", ActivationIsNotLate),
        ("target after an activation timeout", TargetAfterActivationTimeout),
        ("target after a command that was not sent", TargetAfterUnsentCommand),
        ("target during a Safe", TargetDuringSafe),
        ("quiet link, first ACK counts", FirstAckCountsOnQuietLink),
        ("late ACK of the gimbal stream", () => AckOfDifferentCommand("stream")),
        ("late ACK of the activation of a different payload", () => AckOfDifferentCommand("activation")),
        ("late ACK of the Safe of a different payload", () => AckOfDifferentCommand("Safe")),
        ("late ACK of a command of Mission Planner itself", () => AckOfDifferentCommand("Mission Planner")),
        ("ACK of a stopped activation after more than 2 s", () => LateAckOfStoppedActivation(MAVLink.MAV_RESULT.ACCEPTED)),
        ("rejection of a stopped activation after more than 2 s", () => LateAckOfStoppedActivation(MAVLink.MAV_RESULT.DENIED)),
        ("two payloads on a slow radio with lost frames", TwoSafesOnSlowRadio),
        ("one rejected and one accepted Safe with lost frames", RejectedAndAcceptedSafe),
        ("late ACK of the same Safe", AckOfSameSafe),
        ("ACK to a different station, aircraft or command", ForeignAcks),
        ("no late ACK on a new link", NoLateAckOnNewLink),
        ("termination before the other gimbal axes", () => TerminationBeforeGimbal(false)),
        ("termination waits for a gimbal axis without an answer", () => TerminationBeforeGimbal(true)),
        ("termination before an activation that starts", TerminationBeforeActivation),
        ("activation gets the ACK of a different Safe", ActivationInDoubt),
        ("axis positions during the gimbal stream", AxisDuringServoStream),
        ("lost position during the gimbal stream", LostPositionLocks),
        ("position in doubt", () => PositionInDoubt(false)),
        ("hazardous position in doubt", () => PositionInDoubt(true)),
        ("pulse with an ACK in doubt", PulseInDoubt),
        ("positions after a lost ACK", PositionsAfterLostAck),
        ("held axis after a Safe", SafeRetiresAxis),
        ("switch from activate to Safe", () => SwitchToSafe("AxisSwitch3", true)),
        ("button pair from activate to Safe", () => SwitchToSafe("ButtonPair", true)),
        ("switch to Safe that was never at its center", () => SwitchToSafe("AxisSwitch3", false)),
        ("switch to the Safe of a different payload", SwitchToOtherSafe),
        ("switch at Safe at the start", SwitchStartsAtSafe),
        ("switch to Safe while its device is lost", SwitchToSafeWhileLost),
        ("switch to Safe during a conflict", SwitchToSafeInConflict),
        ("switch to Safe without an aircraft", SwitchToSafeWithoutAircraft),
        ("centered axis after a Safe", () => CenteredAxisKeepsSafe("click")),
        ("centered axis after a held Safe button", () => CenteredAxisKeepsSafe("button")),
        ("centered axis after a lost input", () => CenteredAxisKeepsSafe("lost")),
        ("centered axis after Settings", () => CenteredAxisKeepsSafe("settings")),
        ("centered axis after a failed tick", () => CenteredAxisKeepsSafe("fault")),
        ("lost axis that stayed at its center", () => CenteredAxisLost(false)),
        ("Settings with an axis that stayed at its center", () => CenteredAxisLost(true)),
        ("centered axis at the start", () => CenteredAxisKeepsSafe("start")),
        ("write fault in each native request", FaultFreesLink),
        ("tick during the exit", TickDuringExit),
        ("winch after its repeat window", WinchAfterRepeatWindow),
        ("exit keeps the link open after a Safe", () => WithLongExit(ExitKeepsLinkOpen, 3000)),
    };

    private static void SafeTests()
    {
        // Each case has its own fixture, so one run shows all failures.
        var failures = new List<string>();
        foreach (var item in SafeCases)
        {
            // The timed action of the case before holds the shared repeat slot for its hold time.
            try { PayloadController.Shutdown(); WaitNoWork(); item.Run(); }
            catch (Exception error)
            { failures.Add("Safe, " + item.Name + ": " + ((error as AggregateException)?.InnerException ?? error)); }
        }
        failures.ForEach(Console.WriteLine);
        Check(failures.Count == 0, failures.Count + " of " + SafeCases.Length + " Safe cases failed");
    }

    private static int DirectCount(MissionPlanner.MAVLinkInterface connection)
    { lock (connection.Commands) { return connection.Direct.Count; } }
    // Each case holds the link busy until this returns, so the deadline only ends a failed test.
    private static void WaitDirect(MissionPlanner.MAVLinkInterface connection, int expected, string diagnostic) =>
        Check(SpinWait.SpinUntil(() => DirectCount(connection) >= expected, 15000), diagnostic);
    private static void WaitStatus(PayloadController owner, string id, string text) =>
        Check(SpinWait.SpinUntil(() => owner.Status(id).Contains(text), 30000),
            "The status did not become \"" + text + "\": " + owner.Status(id));
    // The Safe of a different payload can end later.
    private static void WaitNoWork() =>
        Check(SpinWait.SpinUntil(() => !PayloadController.HasPendingWork, 30000), "The payload work did not end");
    private static void CheckLocked(PayloadController owner, MissionPlanner.MAVLinkInterface connection, string id)
    {
        int before = connection.Commands.Count;
        Act(owner, id, "activate");
        Check(connection.Commands.Count == before, "An activation went out before an accepted Safe");
    }
    private static NativeSafe Last(MissionPlanner.MAVLinkInterface connection, int channel)
    {
        lock (connection.Commands)
        {
            var frame = connection.Wire.Last(command => command.First == channel);
            return new NativeSafe { Pwm = frame.Second, Ack = frame.Ack };
        }
    }
    private struct NativeSafe { internal float Pwm; internal bool Ack; }
    private static (NOMADConfig Config, MissionPlanner.MAVLinkInterface Connection, PayloadController Owner) Activated()
    {
        var fixture = Reset(Definition("servo", "ServoToggle", 8), Definition("other", "ServoToggle", 9));
        Check(Act(fixture.Owner, "servo", "activate").Contains("Command accepted"), "The fixture did not activate its payload");
        return fixture;
    }

    private static readonly Func<MissionPlanner.NativeCommand, Task<bool>> Lost = command => MissionPlanner.MAVLinkInterface.Lost,
        Accept = command => Task.FromResult(true);
    private const string Unanswered = "servo: Safe sent, not confirmed. NOMAD sends it again until the aircraft answers.";
    // The time until NOMAD takes an ACK as lost. A short time makes a case without answers fast.
    private static void WithAckWait(int milliseconds, Action test)
    {
        int time = OutputController.AckWaitMs;
        OutputController.AckWaitMs = milliseconds;
        try { test(); }
        finally { OutputController.AckWaitMs = time; }
    }
    private static int Count(MissionPlanner.MAVLinkInterface connection, Func<MissionPlanner.NativeCommand, bool> kind)
    { lock (connection.Commands) { return connection.Commands.Count(kind); } }
    private static int Count(MissionPlanner.MAVLinkInterface connection, int channel, float value) =>
        Count(connection, command => command.First == channel && command.Second == value);
    private static void WaitCount(MissionPlanner.MAVLinkInterface connection, int channel, float value, string diagnostic) =>
        Check(SpinWait.SpinUntil(() => Count(connection, channel, value) > 0, 10000), diagnostic);

    // Mission Planner holds the link all the time. A Safe does not need the link for itself, so it goes on and ends.
    private static void SafeOnBusyLink()
    {
        var fixture = Activated(); var connection = fixture.Connection;
        var target = OutputController.CaptureTarget(fixture.Config);
        int caller = Thread.CurrentThread.ManagedThreadId; string fault = null;
        connection.OnDirect = command =>
        {
            if (Thread.CurrentThread.ManagedThreadId == caller) { fault = "The Safe ran on its caller thread"; }
            if (!Task.Run(() => target.NativeRequestBusy).Wait(10000)) { fault = "The Safe held the output lock"; }
        };
        connection.giveComport = true; connection.Send = Lost;
        var watch = Stopwatch.StartNew();
        var safe = fixture.Owner.ActAsync("servo", "safe");
        WaitDirect(connection, 2, "No Safe went out on the busy link: " + fixture.Owner.Status("servo"));
        WaitStatus(fixture.Owner, "servo", Sent);
        CheckLocked(fixture.Owner, connection, "servo");
        Check(fixture.Owner.Status("servo") == Unanswered, "A refused activation hid the Safe status: " + fixture.Owner.Status("servo"));
        WaitDirect(connection, 4, "The Safe was not sent again each second");
        Check(watch.ElapsedMilliseconds >= 1900, "The Safe was sent more than once each second");
        Check(fault == null, fault);
        Check(!safe.IsCompleted && connection.giveComport && PayloadController.HasPendingWork,
            "The Safe changed giveComport or ended without an answer");
        Check(connection.Direct.Skip(1).All(command => command.Kind == MAVLink.MAV_CMD.DO_SET_SERVO && command.First == 8 &&
            command.Second == 1000 && command.System == 4 && command.Component == 2), "The Safe had the wrong output or aircraft");
        // Settings awaits this task before its window opens.
        Check(fixture.Owner.WaitForPendingAsync(200).Wait(8000), "A Safe without an answer holds the Settings window for ever");
        connection.Send = Accept; Wait(safe);
        Check(safe.Result == "servo: Safe accepted." && connection.giveComport && !PayloadController.HasPendingWork,
            "The answer on the busy link did not end the Safe: " + safe.Result);
        connection.giveComport = false;
        Act(fixture.Owner, "servo", "activate");
        Check(Last(connection, 8).Pwm == 2000, "The accepted Safe did not unlock the payload");
    }

    private static void SafeWriteStalls()
    {
        var fixture = Activated(); var connection = fixture.Connection;
        using (var entered = new ManualResetEventSlim())
        using (var release = new ManualResetEventSlim())
        {
            connection.OnDirect = command => { if (command.First == 8) { entered.Set(); release.Wait(20000); } };
            var safe = fixture.Owner.ActAsync("servo", "safe");
            Task<string> other = null;
            try
            {
                Check(entered.Wait(10000), "No Safe entered the stalled link");
                Check(fixture.Owner.Status("servo").Contains("Nothing sent yet"),
                    "The status claimed a Safe that the link did not take: " + fixture.Owner.Status("servo"));
                CheckLocked(fixture.Owner, connection, "servo");
                other = fixture.Owner.ActAsync("other", "safe");
                WaitCount(connection, 9, 1000, "A stalled write of one payload held the Safe of another payload");
                Check(Task.Run(() => PayloadController.HasPendingWork && OutputController.CaptureTarget(fixture.Config) != null)
                    .Wait(10000), "A stalled write blocked the user interface");
                // The stalled frame can still go out, so this ACK does not tell which of the two Safes the aircraft got.
                Check(!SpinWait.SpinUntil(() => other.IsCompleted, 300), "An ACK during a stalled write counted for a Safe: " +
                    fixture.Owner.Status("other"));
            }
            finally { release.Set(); }
            Wait(safe); Wait(other); WaitNoWork();
            Check(safe.Result.Contains("Safe accepted") && other.Result.Contains("Safe accepted"),
                "The Safes did not end after the link moved again: " + safe.Result);
            Check(Last(connection, 8).Pwm == 1000, "An action from the stall went out after the Safe");
        }
    }

    // A Safe without an answer holds no other request. Only its own payload and the servo gimbal wait.
    private static void SafeHoldsNoOtherRequest()
    {
        var fixture = ServoGimbal(); var connection = fixture.Connection;
        connection.Send = command => command.First == 8 ? MissionPlanner.MAVLinkInterface.Lost : Task.FromResult(true);
        var target = OutputController.CaptureTarget(fixture.Config);
        var safe = fixture.Owner.ActAsync("servo", "safe");
        WaitStatus(fixture.Owner, "servo", Sent);
        Check(!target.NativeRequestBusy && !OutputController.BeginTermination(), "A Safe without an answer holds the link");
        Check(target.SendAsync(MAVLink.MAV_CMD.DO_SET_MODE, 1, 29, first: true).Wait(5000), "A termination did not go out during a Safe");
        OutputController.EndTermination();
        Check(target.ReadParameterAsync("SERVO8_TRIM").Wait(5000) && connection.Reads == 1, "A parameter read did not go out during a Safe");
        connection.Write = () => Task.FromResult(true);
        Check(target.WriteParameterAsync("SERVO8_TRIM", 1000, () => true).Wait(5000), "A parameter write did not go out during a Safe");
        var gimbal = Track(1); Wait(gimbal);
        Check(gimbal.Result.Outcome == GimbalRequestOutcome.Busy && OutputController.ServoGimbalWaits &&
            GimbalController.LastCommandStatus == OutputController.GimbalWaitText,
            "The servo gimbal does not say why it waits: " + GimbalController.LastCommandStatus);
        CheckLocked(fixture.Owner, connection, "servo");
        var other = fixture.Owner.ActAsync("other", "activate");
        WaitCount(connection, 9, 2000, "The Safe of one payload refused the activation of another one");
        // A mount gimbal uses a different command.
        var axes = fixture.Config.SelectedGimbalAxes; fixture.Config.SelectedGimbalAxes = null;
        Check(!OutputController.ServoGimbalWaits, "A mount gimbal waits for a servo Safe");
        fixture.Config.SelectedGimbalAxes = axes;
        connection.Send = Accept; Wait(safe); Wait(other);
        Check(safe.Result.Contains("Safe accepted") && !target.NativeRequestBusy && !OutputController.ServoGimbalWaits,
            "The Safe did not end: " + safe.Result);
    }

    private static void SafeDuringServoTracking()
    {
        var fixture = ServoGimbal(); var connection = fixture.Connection;
        Wait(Track(0)); Wait(Track(1));
        Check(!connection.Commands.Last().Ack, "The fixture did not start the servo stream");
        using (var entered = new ManualResetEventSlim())
        using (var release = new ManualResetEventSlim())
        {
            var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            connection.Send = command =>
            {
                if (command.First == 14) { entered.Set(); release.Wait(5000); }
                return command.First == 8 ? held.Task : Task.FromResult(true);
            };
            var frame = Track(2);
            Check(entered.Wait(5000), "The servo stream did not write");
            var safe = fixture.Owner.ActAsync("servo", "safe");
            try { WaitCount(connection, 8, 1000, "Servo tracking kept the Safe from the link"); }
            finally { release.Set(); }
            Wait(frame);
            Check(frame.Result.Submitted, "The Safe stopped a servo target half way, and tracking ended: " + frame.Result.Message);
            int before = Count(connection, command => command.First >= 14);
            float pitch = GimbalController.TargetPitchDeg;
            long claim = GimbalController.ManualRevision;
            for (int next = 3; next < 33; next++)
            {
                var result = Track(next); Wait(result);
                Check(result.Result.Outcome == GimbalRequestOutcome.Busy, "Servo tracking sent a target during a Safe");
                GimbalController.ApplyStick(0, 1, .05f, true); GimbalController.NudgeScreenTarget(0, 1, 5);
            }
            Check(Count(connection, command => command.First >= 14) == before && !safe.IsCompleted, "The servo gimbal sent a command during a Safe");
            Check(GimbalController.TargetPitchDeg == pitch && GimbalController.ManualRevision == claim,
                "The gimbal target moved during the wait, so the gimbal jumps after it: " + GimbalController.TargetPitchDeg);
            connection.Send = Accept; held.SetResult(true); Wait(safe);
            Check(safe.Result.Contains("Safe accepted"), "Servo tracking changed the Safe result: " + safe.Result);
            var after = Track(33); Wait(after);
            Check(after.Result.Submitted, "Servo tracking did not go on after the Safe");
        }
    }

    // The first axis waits for its ACK in the helper of Mission Planner. So the first ACK does not tell which command it answers.
    private static void SafeStopsGimbalBetweenAxes()
    {
        var fixture = ServoGimbal(); var connection = fixture.Connection;
        var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        connection.Send = command => command.First == 14 ? held.Task : command.First == 8 ? MissionPlanner.MAVLinkInterface.Lost :
            Task.FromResult(true);
        var gimbal = GimbalController.RequestScreenTargetAsync(5, 0, 5);
        WaitCommands(connection, 2, "First gimbal axis");
        var safe = fixture.Owner.ActAsync("servo", "safe");
        WaitCount(connection, 8, 1000, "A gimbal axis that waits for its ACK held the Safe");
        held.SetResult(true); Wait(gimbal);
        Check(gimbal.Result.Outcome == GimbalRequestOutcome.Unknown && Count(connection, command => command.First == 15) == 0,
            "The next gimbal axis went before the Safe: " + gimbal.Result.Message);
        Check(!SpinWait.SpinUntil(() => safe.IsCompleted, 300), "The ACK of a gimbal axis can count for a Safe");
        connection.Send = Accept; Wait(safe);
        Check(safe.Result.Contains("Safe accepted"), "The Safe did not end after the gimbal axis: " + safe.Result);
    }

    // The Safe ends the repeats of its activation, and nobody sends the activation after it.
    private static void ActivationStopsAtSafe(string id)
    {
        var fixture = Reset(Definition("servo", "ServoToggle", 8), Definition("lamp", "RelayToggle", 2),
            Definition("pump", "RelayPulse", 1), Definition("winch", "ServoBidirectional", 10, 1500));
        var connection = fixture.Connection;
        bool Active(MissionPlanner.NativeCommand command) => command.Kind == MAVLink.MAV_CMD.DO_REPEAT_RELAY ||
            command.Kind == MAVLink.MAV_CMD.DO_REPEAT_SERVO || command.Second == 2000 || (command.First == 2 && command.Second == 1);
        connection.Send = command => Active(command) ? MissionPlanner.MAVLinkInterface.Lost : Task.FromResult(true);
        var activation = fixture.Owner.ActAsync(id, id == "winch" ? "positive" : "activate");
        Check(SpinWait.SpinUntil(() => Count(connection, Active) == 2, 5000), "The activation without an answer was not sent again");
        var safe = fixture.Owner.ActAsync(id, "safe");
        Wait(activation); Wait(safe);
        Check(!activation.Result.Contains("Command accepted") && safe.Result.Contains("Safe accepted") &&
            fixture.Owner.Status(id).Contains("Safe accepted") && fixture.Owner.Unconfirmed(id) == null,
            "The activation result hid the accepted Safe: " + fixture.Owner.Status(id));
        Check(!SpinWait.SpinUntil(() => Count(connection, Active) != 2, 2300) && !Active(connection.Commands.Last()),
            "NOMAD sent the activation again after the Safe");
        Check(!PayloadController.HasPendingWork, "NOMAD stayed busy after the Safe");
        connection.Send = Accept;
        // The payload is known to be off, so a toggle turns it on.
        Check(Act(fixture.Owner, id, id == "winch" ? "positive" : id == "pump" ? "activate" : "toggle").Contains("Command accepted"),
            "The accepted Safe did not unlock the payload: " + fixture.Owner.Status(id));
    }

    // Exactly the repeats of Mission Planner, also for a repeat command, which can move the payload two times.
    private static void ActivationRepeats() => WithAckWait(200, () =>
    {
        foreach (string id in new[] { "servo", "winch" })
        {
            var fixture = Reset(Definition("servo", "ServoToggle", 8), Definition("winch", "ServoBidirectional", 10, 1500));
            var connection = fixture.Connection;
            connection.Send = Lost;
            string result = Act(fixture.Owner, id, id == "winch" ? "positive" : "activate");
            Check(connection.Commands.Select(command => command.Repeat).SequenceEqual(new[] { 0, 1, 2, 3 }) &&
                connection.Commands.All(command => command.First == connection.Commands[0].First &&
                    command.Second == connection.Commands[0].Second && command.Fourth == connection.Commands[0].Fourth),
                "The activation was not sent 4 times: " + connection.Commands.Count);
            Check(result.Contains("use Safe") && !connection.giveComport, "An activation without an answer did not say so: " + result);
            CheckLocked(fixture.Owner, connection, id);
            connection.Send = Accept;
            Check(Act(fixture.Owner, id, "safe").Contains("Safe accepted"), "The Safe after a lost activation did not end");
        }
    });

    // No payload command holds the link, so each termination goes out at its first try.
    private static void TerminationAtOnce()
    {
        var fixture = Activated(); var connection = fixture.Connection;
        connection.Send = command => command.Kind == MAVLink.MAV_CMD.DO_SET_MODE ? Task.FromResult(true) : MissionPlanner.MAVLinkInterface.Lost;
        var activation = fixture.Owner.ActAsync("other", "activate");
        WaitCount(connection, 9, 2000, "The activation did not go out");
        var target = OutputController.CaptureTarget(fixture.Config);
        void Terminate(string moment)
        {
            Check(!OutputController.BeginTermination(), "A payload command holds the link " + moment);
            var termination = target.SendAsync(MAVLink.MAV_CMD.DO_SET_MODE, 1, 29, first: true);
            Check(termination.Wait(5000) && termination.Result, "The termination was not accepted at its first try " + moment);
            OutputController.EndTermination();
        }
        Terminate("during an activation without an answer");
        var safes = new[] { fixture.Owner.ActAsync("other", "safe"), fixture.Owner.ActAsync("servo", "safe") };
        for (int gesture = 0; gesture < 20; gesture++) { Terminate("at gesture " + gesture + " after the Safe"); Thread.Sleep(50); }
        Check(safes.All(safe => !safe.IsCompleted), "The fixture answered a Safe");
        int before = DirectCount(connection);
        WaitDirect(connection, before + 2, "The terminations stopped the Safes");
        connection.Send = Accept; Check(Task.WhenAll(safes).Wait(40000), "The Safes did not end after the terminations"); Wait(activation);
        Check(safes.All(safe => safe.Result.Contains("Safe accepted")), "The terminations changed the Safes");
    }

    private static void SafeRejected()
    {
        var fixture = Activated(); var connection = fixture.Connection;
        connection.Send = command => Task.FromResult(false);
        string result = Act(fixture.Owner, "servo", "safe");
        Check(result.Contains("rejected") && !result.Contains("accepted"), "A rejected Safe did not say so: " + result);
        connection.Send = Accept;
        CheckLocked(fixture.Owner, connection, "servo");
        Check(fixture.Owner.Status("servo").Contains("needs an explicit accepted Safe") &&
            fixture.Owner.Unconfirmed("servo")?.Contains("rejected Safe") == true && fixture.Owner.Unconfirmed("other") == null,
            "The refused activation hid the rejected Safe: " + fixture.Owner.Unconfirmed("servo"));
        Check(connection.Commands.Count == 2, "A rejected Safe was sent again without a request");
        Check(Act(fixture.Owner, "servo", "safe").Contains("Safe accepted"), "A new Safe did not work after a rejected one");
    }

    private static void SafeWithoutAnswerEnds()
    {
        foreach (bool exit in new[] { false, true })
        {
            var fixture = Activated(); var connection = fixture.Connection;
            connection.Send = Lost;
            var safe = fixture.Owner.ActAsync("servo", "safe");
            WaitStatus(fixture.Owner, "servo", Unanswered);
            if (exit) { OutputController.Shutdown(); PayloadController.Shutdown(); } else { connection.Close(); }
            Wait(safe);
            Check(safe.Result.Contains(Changed) && safe.Result.Contains("not confirmed") && !PayloadController.HasPendingWork,
                "The end of the link did not end the Safe with a true status: " + safe.Result);
            int before = DirectCount(connection);
            Check(!SpinWait.SpinUntil(() => DirectCount(connection) != before, 1500), "The Safe went on after its end");
        }
    }

    private static void OwnResults() => WithAckWait(200, () =>
    {
        var fixture = Reset(Definition("servo", "ServoToggle", 8), Definition("lamp", "RelayToggle", 2)); var connection = fixture.Connection;
        Check(fixture.Owner.Unconfirmed("servo") == null && fixture.Owner.Unconfirmed("lamp") == null, "A payload without a command shows a result");
        connection.Send = command => Task.FromResult(command.Kind != MAVLink.MAV_CMD.DO_SET_RELAY);
        Act(fixture.Owner, "lamp", "safe"); Act(fixture.Owner, "servo", "safe");
        Check(fixture.Owner.Unconfirmed("lamp")?.Contains("lamp: The aircraft rejected Safe") == true && fixture.Owner.Unconfirmed("servo") == null,
            "The Safe of a different payload hid the rejected one: " + fixture.Owner.Unconfirmed("lamp"));
        connection.Send = Lost;
        Act(fixture.Owner, "servo", "activate");
        Check(fixture.Owner.Unconfirmed("servo")?.Contains("uncertain") == true && fixture.Owner.Unconfirmed("lamp")?.Contains("rejected") == true,
            "The two payloads do not keep their own results");
        connection.Send = Accept;
        Act(fixture.Owner, "lamp", "safe");
        Check(fixture.Owner.Unconfirmed("lamp") == null && fixture.Owner.Unconfirmed("servo") != null, "An accepted Safe ended the wrong result");
    });

    // The lock is that of one output of one aircraft. Only an accepted Safe of this aircraft removes it.
    private static void LockOfEachAircraft(string reason)
    {
        var fixture = Activated(); var connection = fixture.Connection;
        connection.Send = command => reason == "rejected" ? Task.FromResult(false) : MissionPlanner.MAVLinkInterface.Lost;
        var pending = fixture.Owner.ActAsync(reason == "activation" ? "other" : "servo", reason == "activation" ? "activate" : "safe");
        string id = reason == "activation" ? "other" : "servo";
        WaitDirect(connection, 2, "The command for the first aircraft did not go out");
        if (reason == "rejected") { Wait(pending); }
        connection.sysidcurrent = 12; Wait(pending);
        connection.Send = Accept;
        int frames = Count(connection, command => command.System == 4);
        Check(fixture.Owner.Unconfirmed(id) == null, "The second aircraft shows the lock of the first one: " + fixture.Owner.Unconfirmed(id));
        Check(Act(fixture.Owner, id, "activate").Contains("Command accepted") && Act(fixture.Owner, id, "safe").Contains("Safe accepted"),
            "The lock of the first aircraft locked the second one: " + fixture.Owner.Status(id));
        Check(!SpinWait.SpinUntil(() => Count(connection, command => command.System == 4) != frames, 2300),
            "NOMAD sent the command to the first aircraft again after the change");
        connection.sysidcurrent = 4;
        CheckLocked(fixture.Owner, connection, id);
        Check(fixture.Owner.Unconfirmed(id)?.Contains("Check payload") == true, "The first aircraft does not show its lock again: " +
            fixture.Owner.Unconfirmed(id));
        // A new connection to the same aircraft keeps the lock.
        connection.BaseStream = new MissionPlanner.TestStream();
        CheckLocked(fixture.Owner, connection, id);
        Check(Act(fixture.Owner, id, "safe").Contains("Safe accepted") && fixture.Owner.Unconfirmed(id) == null &&
            Act(fixture.Owner, id, "activate").Contains("Command accepted"), "An accepted Safe of the first aircraft did not unlock its payload");
    }

    private static void LockAfterNewSettings()
    {
        var fixture = Activated(); var connection = fixture.Connection;
        connection.Send = command => Task.FromResult(false);
        Act(fixture.Owner, "servo", "safe");
        connection.Send = Accept;
        // The operator gives the output a new name, and the old name a new output.
        var config = new NOMADConfig { ActuatorDefinitions = new JArray(Definition("drop", "ServoToggle", 8),
            Definition("servo", "ServoToggle", 10), Definition("lamp", "RelayToggle", 7)) };
        OutputController.UpdateSettings(config); PayloadController.ApplyProfile(config);
        var owner = PayloadController.Current;
        Check(owner != fixture.Owner, "The fixture did not make a new controller");
        CheckLocked(owner, connection, "drop");
        Check(owner.Unconfirmed("drop")?.Contains("rejected Safe") == true && owner.Unconfirmed("servo") == null && owner.Unconfirmed("lamp") == null,
            "The panel does not show the lock of the output after new settings: " + owner.Unconfirmed("drop"));
        Check(Act(owner, "servo", "activate").Contains("Command accepted") && Act(owner, "lamp", "activate").Contains("Command accepted"),
            "New settings locked a different output");
        Check(Act(owner, "drop", "safe").Contains("Safe accepted") && Act(owner, "drop", "activate").Contains("Command accepted"),
            "A Safe did not unlock the payload after new settings");
    }

    // The relay OFF of the pulse is lost, and the ACK of a different relay command answers it.
    private static void RelayInitializationInDoubt()
    {
        var fixture = Reset(Definition("pump", "RelayPulse", 1), Definition("lamp", "RelayToggle", 2)); var connection = fixture.Connection;
        connection.Send = command => command.First == 1 ? MissionPlanner.MAVLinkInterface.Lost : Task.FromResult(true);
        var pulse = fixture.Owner.ActAsync("pump", "activate");
        WaitDirect(connection, 1, "The relay OFF did not go out");
        var lamp = fixture.Owner.ActAsync("lamp", "safe");
        Wait(pulse); string result = pulse.Result;
        connection.Send = Accept; Wait(lamp);
        Check(result.Contains("Relay initialization sent, not confirmed") && result.Contains("Pulse not started") &&
            connection.Commands.All(command => command.Kind == MAVLink.MAV_CMD.DO_SET_RELAY), "A pulse started after a relay OFF in doubt: " + result);
        CheckLocked(fixture.Owner, connection, "pump");
        Check(fixture.Owner.Unconfirmed("pump")?.Contains("Relay initialization") == true, "The panel does not show the relay OFF in doubt");
        Check(Act(fixture.Owner, "pump", "safe").Contains("Safe accepted") && Act(fixture.Owner, "pump", "activate").Contains("Command accepted"),
            "A Safe did not unlock the pulse: " + fixture.Owner.Status("pump"));
    }

    private static void SafeWriteFault()
    {
        var fixture = Activated(); var connection = fixture.Connection;
        connection.OnDirect = command => throw new TimeoutException("The write timed out.");
        // Nobody sends an automatic Safe again, so NOMAD does it.
        var safe = fixture.Owner.ActAsync("servo", "safe");
        WaitStatus(fixture.Owner, "servo", "write failed. NOMAD tries again. The write timed out.");
        Check(!safe.IsCompleted && !connection.giveComport, "A failed write ended the Safe or left the link busy: " + fixture.Owner.Status("servo"));
        CheckLocked(fixture.Owner, connection, "servo");
        connection.OnDirect = command => { };
        Wait(safe);
        Check(safe.Result.Contains("Safe accepted"), "The Safe did not end after the link worked again: " + safe.Result);
        connection.OnDirect = command => throw new TimeoutException("The write timed out.");
        safe = fixture.Owner.ActAsync("servo", "safe");
        WaitStatus(fixture.Owner, "servo", "write failed");
        connection.sysidcurrent = 12; Wait(safe);
        Check(safe.Result.Contains(Changed) && !PayloadController.HasPendingWork, "A failed Safe did not end with its aircraft: " + safe.Result);
        // An activation whose write fails is not sent again.
        fixture = Reset(Definition("servo", "ServoToggle", 8)); int writes = 0;
        fixture.Connection.OnDirect = command => { writes++; throw new TimeoutException("The write timed out."); };
        Check(Act(fixture.Owner, "servo", "activate").Contains("uncertain") && writes == 1 && fixture.Owner.Unconfirmed("servo") != null,
            "An activation with a failed write did not lock the payload: " + fixture.Owner.Status("servo"));
    }

    private static void SafeEndsOnChange(string change)
    {
        var fixture = Activated(); var connection = fixture.Connection;
        connection.Send = Lost;
        var safe = fixture.Owner.ActAsync("servo", "safe");
        WaitDirect(connection, 2, "No Safe went out before the " + change + " changed");
        if (change == "aircraft") { connection.sysidcurrent = 12; }
        else { connection.BaseStream = new MissionPlanner.TestStream(); }
        Wait(safe);
        Check(safe.Result.Contains(Changed) && safe.Result.Contains("not confirmed"), "The Safe did not report the change: " + safe.Result);
        Check(connection.Direct.All(command => command.System == 4), "A Safe went to an aircraft that the operator did not mean");
        if (change == "stream") { CheckLocked(fixture.Owner, connection, "servo"); }
    }

    private static void SafeOnClosedLink()
    {
        var fixture = Activated(); var connection = fixture.Connection;
        connection.OnDirect = command => connection.BaseStream.IsOpen = false;
        var safe = fixture.Owner.ActAsync("servo", "safe"); Wait(safe);
        Check(DirectCount(connection) == 1 && safe.Result.Contains(Changed) && safe.Result.Contains("not confirmed"),
            "The Safe did not report the closed link: " + safe.Result);
    }

    private static void SafeForNewAircraft()
    {
        var fixture = Activated(); var connection = fixture.Connection;
        using (var entered = new ManualResetEventSlim())
        using (var release = new ManualResetEventSlim())
        {
            connection.OnDirect = command => { if (command.System == 4) { entered.Set(); release.Wait(20000); } };
            var old = fixture.Owner.ActAsync("servo", "safe");
            try
            {
                Check(entered.Wait(10000), "The Safe for the first aircraft did not start");
                connection.sysidcurrent = 12;
                var safe = fixture.Owner.ActAsync("servo", "safe"); Wait(safe);
                Check(safe.Result.Contains("Safe accepted") && connection.Direct.Last().System == 12,
                    "The Safe for the new aircraft waited for the old aircraft: " + fixture.Owner.Status("servo"));
            }
            finally { release.Set(); }
            Wait(old);
            Check(old.Result.Contains(Changed) && fixture.Owner.Status("servo").Contains("Safe accepted"),
                "The end of the old Safe replaced the result of the new one: " + old.Result + " | " + fixture.Owner.Status("servo"));
            connection.OnDirect = command => { };
            Check(Act(fixture.Owner, "servo", "activate").Contains("Command accepted"), "The old Safe locked the payload of the new aircraft");
            connection.sysidcurrent = 4;
            CheckLocked(fixture.Owner, connection, "servo");
        }
    }

    // Each payload gets a Safe at once, then they take turns. No payload waits for the answer to a different one.
    private static void ThreeSafesWithoutAnswer()
    {
        var fixture = Reset(Definition("servo", "ServoToggle", 8), Definition("other", "ServoToggle", 9), Definition("third", "ServoToggle", 10));
        var connection = fixture.Connection; var writes = new List<(float Channel, long Ms)>();
        connection.OnDirect = command => { lock (writes) { writes.Add((command.First, Stopwatch.GetTimestamp() * 1000 / Stopwatch.Frequency)); } };
        connection.Send = Lost;
        var watch = Stopwatch.StartNew();
        var safes = new[] { "servo", "other", "third" }.Select(id => fixture.Owner.ActAsync(id, "safe")).ToArray();
        WaitDirect(connection, 3, "Not each payload got a Safe");
        Check(watch.ElapsedMilliseconds < 1000 && connection.Direct.Select(command => command.First).Distinct().Count() == 3,
            "A payload waited for the Safe of a different one: " + watch.ElapsedMilliseconds + " ms");
        WaitDirect(connection, 15, "The Safes did not go on");
        lock (writes)
        {
            Check(writes.GroupBy(write => write.Channel).All(payload => payload.Count() >= 3), "One payload lost its turns");
            var gaps = writes.Skip(3).Zip(writes.Skip(2), (next, before) => next.Ms - before.Ms).ToArray();
            Check(gaps.All(gap => gap >= 300), "The Safes fill the link: " + string.Join(" ", gaps));
        }
        Check(safes.All(safe => !safe.IsCompleted), "A Safe ended without an answer");
        // Each ACK can be that of a Safe that was lost before, so the certain answers take some time.
        connection.Send = Accept; Check(Task.WhenAll(safes).Wait(40000), "The Safes did not end after the aircraft came back");
        Check(safes.All(safe => safe.Result.Contains("Safe accepted")), "The Safes did not end after the aircraft came back");
    }

    private static void TwoSafesOnFreeLink()
    {
        var fixture = Activated(); var connection = fixture.Connection;
        Act(fixture.Owner, "other", "activate");
        connection.Send = async command => { await Task.Delay(200); return true; };
        var watch = Stopwatch.StartNew();
        var both = new[] { fixture.Owner.ActAsync("servo", "safe"), fixture.Owner.ActAsync("other", "safe") };
        Wait(Task.WhenAll(both));
        Check(both.All(safe => safe.Result.Contains("Safe accepted")), "Two Safes held each other: " + both[0].Result + " | " + both[1].Result);
        Check(connection.Commands.Count <= 6 && watch.ElapsedMilliseconds < 2000, "Two Safes put the ACK of each other in doubt again and again: " +
            connection.Commands.Count + " commands, " + watch.ElapsedMilliseconds + " ms");
    }

    // The frame of a Safe is lost, and the aircraft answers a different command late. This answer must not end the lost Safe.
    private static void AckOfDifferentCommand(string other)
    {
        foreach (bool accepted in new[] { true, false })
        {
            var fixture = ServoGimbal(); var connection = fixture.Connection;
            var late = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            Task pending = Task.CompletedTask;
            Wait(Track(0));
            connection.Send = command => command.First == 8 ? MissionPlanner.MAVLinkInterface.Lost : late.Task;
            if (other == "stream") { Wait(Track(1)); }
            if (other == "activation")
            {
                pending = fixture.Owner.ActAsync("other", "activate");
                WaitCount(connection, 9, 2000, "The other activation did not go out");
            }
            // The operator moves a servo in Mission Planner itself.
            if (other == "Mission Planner")
            { pending = connection.doCommandAsync(4, 2, MAVLink.MAV_CMD.DO_SET_SERVO, 12, 1500, 0, 0, 0, 0, 0, true); }
            var safe = fixture.Owner.ActAsync("servo", "safe");
            WaitCount(connection, 8, 1000, "The Safe did not go out");
            if (other == "Safe")
            {
                pending = fixture.Owner.ActAsync("other", "safe");
                WaitCount(connection, 9, 1000, "The other Safe did not go out");
            }
            late.SetResult(accepted);
            Check(!SpinWait.SpinUntil(() => safe.IsCompleted, 700), "The answer to a different command (" + other + ") ended a lost Safe: " +
                fixture.Owner.Status("servo"));
            CheckLocked(fixture.Owner, connection, "servo");
            connection.Send = Accept; Wait(safe); Wait(pending);
            Check(safe.Result.Contains("Safe accepted") && Last(connection, 8).Pwm == 1000, "The Safe did not end: " + safe.Result);
        }
    }

    // A radio with a slow answer: the ACK of the activation comes 3 s after its last write, and each frame of the Safe is lost.
    private static void LateAckOfStoppedActivation(MAVLink.MAV_RESULT result)
    {
        var fixture = Reset(Definition("servo", "ServoToggle", 8)); var connection = fixture.Connection;
        connection.Send = Lost;
        var activation = fixture.Owner.ActAsync("servo", "activate");
        Check(SpinWait.SpinUntil(() => Count(connection, 8, 2000) == 2, 5000), "The activation without an answer was not sent again");
        var safe = fixture.Owner.ActAsync("servo", "safe"); Wait(activation);
        // The Safe goes out each second.
        Check(SpinWait.SpinUntil(() => Count(connection, 8, 1000) == 4, 10000), "The Safe did not go out each second");
        connection.Acknowledge(MAVLink.MAV_CMD.DO_SET_SERVO, result);
        int before = Count(connection, 8, 1000);
        Check(SpinWait.SpinUntil(() => safe.IsCompleted || Count(connection, 8, 1000) >= before + 2, 10000) && !safe.IsCompleted,
            "The late answer to the activation ended a lost Safe, or the Safe stopped after it: " + fixture.Owner.Status("servo"));
        CheckLocked(fixture.Owner, connection, "servo");
        connection.Send = Accept; Wait(safe);
        Check(safe.Result.Contains("Safe accepted") && Count(connection, 8, 2000) == 2, "The Safe did not end: " + safe.Result);
        Check(Act(fixture.Owner, "servo", "activate").Contains("Command accepted"), "The accepted Safe did not unlock the payload");
    }

    // The first frame of each Safe is lost. The longest time without a frame of one payload.
    private static long LongestSilence(MissionPlanner.MAVLinkInterface connection, int delay, Func<MissionPlanner.NativeCommand, bool> accepts,
        Func<Task> safes)
    {
        var times = new Dictionary<float, long>(); long longest = 0; var clock = Stopwatch.StartNew();
        connection.Send = async command =>
        {
            bool first;
            lock (times)
            {
                long now = clock.ElapsedMilliseconds;
                first = !times.TryGetValue(command.First, out long last);
                if (!first) { longest = Math.Max(longest, now - last); }
                times[command.First] = now;
            }
            if (first) { throw new TimeoutException("The frame was lost."); }
            await Task.Delay(delay); return accepts(command);
        };
        Check(safes().Wait(40000), "Two Safes with one lost frame each did not end");
        return longest;
    }

    private static void TwoSafesOnSlowRadio()
    {
        var fixture = Activated(); var connection = fixture.Connection;
        Act(fixture.Owner, "other", "activate");
        Task<string>[] both = null;
        long silence = LongestSilence(connection, 2500, command => true, () => Task.WhenAll(
            both = new[] { fixture.Owner.ActAsync("servo", "safe"), fixture.Owner.ActAsync("other", "safe") }));
        Check(both.All(safe => safe.Result.Contains("Safe accepted")), "Two Safes on a slow radio: " + both[0].Result + " | " + both[1].Result);
        Check(silence < 3000, "One Safe did not go out for " + silence + " ms");
    }

    // The aircraft rejects one Safe. NOMAD must not give this answer to the other one, also when the answers are slow.
    private static void RejectedAndAcceptedSafe()
    {
        foreach (int rejected in new[] { 8, 9 })
        {
            var fixture = Activated(); var connection = fixture.Connection;
            Act(fixture.Owner, "other", "activate");
            Task<string>[] both = null;
            long silence = LongestSilence(connection, 2500, command => command.First != rejected, () => Task.WhenAll(
                both = new[] { fixture.Owner.ActAsync("servo", "safe"), fixture.Owner.ActAsync("other", "safe") }));
            Check(both[0].Result.Contains(rejected == 8 ? "rejected Safe" : "Safe accepted") &&
                both[1].Result.Contains(rejected == 9 ? "rejected Safe" : "Safe accepted"),
                "Two Safes with different answers: " + both[0].Result + " | " + both[1].Result);
            Check(silence < 3000, "One Safe did not go out for " + silence + " ms");
        }
    }

    // Each ACK of the same Safe tells the same, also the late answer to its first write.
    private static void AckOfSameSafe()
    {
        var fixture = Activated(); var connection = fixture.Connection;
        var late = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        connection.Send = command => late.Task;
        var safe = fixture.Owner.ActAsync("servo", "safe");
        WaitDirect(connection, 3, "The Safe did not go out again");
        late.SetResult(true); Wait(safe);
        Check(safe.Result.Contains("Safe accepted") && connection.Commands.Count == 3, "The late ACK of the same Safe did not count: " + safe.Result);
    }

    private static void ForeignAcks()
    {
        const MAVLink.MAV_CMD servo = MAVLink.MAV_CMD.DO_SET_SERVO; const MAVLink.MAV_RESULT yes = MAVLink.MAV_RESULT.ACCEPTED;
        var fixture = Activated(); var connection = fixture.Connection;
        connection.Send = Lost;
        var safe = fixture.Owner.ActAsync("servo", "safe");
        WaitStatus(fixture.Owner, "servo", Sent);
        connection.Acknowledge(servo, yes, station: 254, program: 190); connection.Acknowledge(servo, yes, station: 255, program: 191);
        connection.Acknowledge(servo, yes, system: 12); connection.Acknowledge(MAVLink.MAV_CMD.DO_SET_RELAY, yes);
        connection.Acknowledge(servo, MAVLink.MAV_RESULT.IN_PROGRESS);
        Check(!SpinWait.SpinUntil(() => safe.IsCompleted, 300), "An answer to a different ground station, aircraft or command ended the Safe: " +
            fixture.Owner.Status("servo"));
        connection.Acknowledge(servo, yes, station: 255, program: 190); Wait(safe);
        Check(safe.Result.Contains("Safe accepted"), "The answer to this ground station did not count: " + safe.Result);
    }

    // The answers of the old link that did not come must not put the first command on a new link in doubt.
    private static void NoLateAckOnNewLink()
    {
        var fixture = ServoGimbal(); var connection = fixture.Connection;
        Wait(Track(0)); connection.Send = Lost; Wait(Track(1)); connection.Send = Accept;
        var old = connection.BaseStream; connection.BaseStream = new MissionPlanner.TestStream();
        Check(Act(fixture.Owner, "servo", "safe").Contains("Safe accepted") && Count(connection, 8, 1000) == 1,
            "An ACK on the new link was in doubt: " + Count(connection, 8, 1000) + " Safes");
        connection.BaseStream = old;
        Check(Act(fixture.Owner, "servo", "safe").Contains("Safe accepted") && Count(connection, 8, 1000) >= 3,
            "The old link forgot the ACK that can still come: " + Count(connection, 8, 1000) + " Safes");
    }

    // The termination comes between the click and the write.
    private static void TerminationBeforeActivation()
    {
        var fixture = Activated(); int before = fixture.Connection.Commands.Count, checks = 0;
        var activation = fixture.Owner.ActAsync("other", "activate", inputStillCurrent: () =>
        {
            if (++checks == 4) { OutputController.BeginTermination(); }
            return true;
        });
        Wait(activation); OutputController.EndTermination();
        Check(checks == 4 && fixture.Connection.Commands.Count == before && activation.Result.Contains("busy"),
            "An activation went before the termination: " + checks + ", " + activation.Result);
        Check(Act(fixture.Owner, "other", "activate").Contains("Command accepted"), "The termination locked the payload");
    }

    // The activation is lost, and the ACK of the Safe of a different payload answers it.
    private static string InDoubt((NOMADConfig Config, MissionPlanner.MAVLinkInterface Connection, PayloadController Owner) fixture,
        string id, string operation, double? value = null)
    {
        var connection = fixture.Connection;
        int before = connection.Commands.Count, channel = fixture.Owner.Find(id).Channel;
        connection.Send = command => command.First == channel ? MissionPlanner.MAVLinkInterface.Lost : Task.FromResult(true);
        var activation = fixture.Owner.ActAsync(id, operation, value);
        WaitCommands(connection, before + 1, "Activation without an answer");
        var safe = fixture.Owner.ActAsync("servo", "safe");
        Wait(activation); connection.Send = Accept; Wait(safe);
        Check(safe.Result.Contains("Safe accepted"), "The Safe beside a lost activation did not end: " + safe.Result);
        return activation.Result;
    }

    private static void ActivationInDoubt()
    {
        var fixture = ServoGimbal(); var connection = fixture.Connection;
        string result = InDoubt(fixture, "other", "activate");
        Check(result.Contains("sent, not confirmed") && result.Contains("use Safe") && fixture.Owner.TargetPwm("other") == null,
            "The ACK of a different command confirmed a lost activation: " + result);
        CheckLocked(fixture.Owner, connection, "other");
        Check(Act(fixture.Owner, "other", "safe").Contains("Safe accepted") &&
            Act(fixture.Owner, "other", "activate").Contains("Command accepted"), "A Safe did not unlock the payload after an ACK in doubt");
        // The gimbal waits during an activation, so its stream does not put the ACK in doubt.
        Wait(Track(0)); Wait(Track(1));
        Check(Act(fixture.Owner, "other", "activate") == "Command accepted.", "The gimbal stream put an activation in doubt: " +
            fixture.Owner.Status("other"));
        var frame = Track(2); Wait(frame);
        Check(frame.Result.Submitted, "The gimbal stream did not go on after the activation");
    }

    private static void PositionInDoubt(bool hazardous)
    {
        var fixture = Reset(Definition("servo", "ServoToggle", 8), Definition("position", "ServoPosition", 9, 1100, confirmations: hazardous ? 2 : 0));
        var connection = fixture.Connection;
        if (hazardous) { Act(fixture.Owner, "position", "position", .5); }
        string status = InDoubt(fixture, "position", "position", .5);
        Check(status.Contains("sent, not confirmed") && status.Contains("use Safe") == hazardous, "The status of a position in doubt: " + status);
        CheckTarget(fixture.Owner, null, "a position in doubt"); CheckSent(fixture.Owner, 1500, "a position in doubt");
        int before = connection.Commands.Count;
        for (int click = 0; click < (hazardous ? 2 : 1); click++) { Act(fixture.Owner, "position", "position", .6); }
        Check(connection.Commands.Count == (hazardous ? before : before + 1),
            hazardous ? "A hazardous payload moved again before an accepted Safe" : "The next position after a position in doubt did not go out one time");
        if (hazardous) { return; }
        // Its ACK can also be that of the Safe before, so it stays in doubt and the next position does not wait for it.
        CheckTarget(fixture.Owner, null, "the next position"); CheckSent(fixture.Owner, 1600, "the next position");
        InDoubt(fixture, "position", "position", .5);
        connection.sysidcurrent = 12;
        CheckSent(fixture.Owner, null, "a change of the aircraft");
        fixture = Reset(Definition("servo", "ServoToggle", 8), Definition("position", "ServoPosition", 14, 1100));
        fixture.Config.SelectedGimbalAxes = new[] { new ServoGimbalAxis { Axis = "Pitch", Channel = 14 } };
        GimbalController.ApplyProfile(fixture.Config);
        InDoubt(fixture, "position", "position", .5);
        CheckSent(fixture.Owner, 1500, "a position on the channel of the gimbal");
        Wait(GimbalController.RequestScreenTargetAsync(1, 0, 0));
        CheckSent(fixture.Owner, null, "a gimbal command on the same channel");
    }

    // Mission Planner stops at each ACK. A pulse that goes out again after an ACK in doubt could occur two times.
    private static void PulseInDoubt()
    {
        var fixture = Reset(Definition("pump", "RelayPulse", 1)); var connection = fixture.Connection;
        int Pulses() => Count(connection, command => command.Kind == MAVLink.MAV_CMD.DO_REPEAT_RELAY);
        // The first frame of the first pulse has no ACK. So after the pulse, NOMAD does not know which of its two frames has one.
        connection.Send = command => command.Kind == MAVLink.MAV_CMD.DO_REPEAT_RELAY && Pulses() == 1 ?
            MissionPlanner.MAVLinkInterface.Lost : Task.FromResult(true);
        Check(Act(fixture.Owner, "pump", "activate").Contains("Command accepted") && Pulses() == 2, "The first pulse was not sent again");
        WaitNoWork();
        string result = Act(fixture.Owner, "pump", "activate");
        Check(result.Contains("sent, not confirmed") && result.Contains("use Safe"), "The status of a pulse in doubt: " + result);
        Check(!SpinWait.SpinUntil(() => Pulses() != 3, 2300), "A pulse in doubt went out again");
        CheckLocked(fixture.Owner, connection, "pump");
        Check(Act(fixture.Owner, "pump", "safe").Contains("Safe accepted"), "A Safe did not unlock the pulse");
    }

    // One lost ACK must not make each next position of a slider wait 2 s.
    private static void PositionsAfterLostAck()
    {
        var fixture = Reset(Definition("position", "ServoPosition", 9, 1100)); var connection = fixture.Connection;
        connection.Send = command => connection.Commands.Count == 1 ? MissionPlanner.MAVLinkInterface.Lost : Task.FromResult(true);
        Check(Act(fixture.Owner, "position", "position", .5).Contains("Command accepted") && connection.Commands.Count == 2,
            "The first position was not sent again");
        foreach (double value in new[] { .6, .7, .8 })
        {
            int before = connection.Commands.Count;
            string result = Act(fixture.Owner, "position", "position", value);
            Check(connection.Commands.Count == before + 1 && !result.Contains("use Safe"),
                "A position after a lost ACK went out " + (connection.Commands.Count - before) + " times: " + result);
            CheckSent(fixture.Owner, 1000 + (int)(value * 1000), "a position after a lost ACK");
        }
        // The list also has the writes of the cases before, on their own links.
        var writes = (System.Collections.IEnumerable)typeof(OutputController).GetField("SentWrites",
            BindingFlags.Static | BindingFlags.NonPublic).GetValue(null);
        int kept = writes.Cast<object>().Count(write => ((OutputController.OutputCommand)write.GetType().GetField("Command",
            BindingFlags.Instance | BindingFlags.NonPublic).GetValue(write)).Stream == (object)connection.BaseStream);
        Check(kept <= 3, "The list of the writes keeps old writes: " + kept);
    }

    private static void TargetDuringSafe()
    {
        var fixture = Positioned(); var connection = fixture.Connection;
        var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        connection.Send = command => command.Second == 2000 ? held.Task : MissionPlanner.MAVLinkInterface.Lost;
        var activation = fixture.Owner.ActAsync("position", "position", 1);
        WaitCommands(connection, 2, "Position without an answer");
        var safe = fixture.Owner.ActAsync("position", "safe");
        WaitDirect(connection, 3, "No Safe went out");
        CheckTarget(fixture.Owner, null, "a Safe without an ACK");
        // The ACK of the activation comes after the Safe. It does not tell what the aircraft did last.
        held.SetResult(true); Wait(activation);
        Check(!SpinWait.SpinUntil(() => safe.IsCompleted, 300), "The ACK of the activation ended the Safe");
        CheckTarget(fixture.Owner, null, "an activation that ended during a Safe");
        CheckSent(fixture.Owner, null, "an activation that ended during a Safe");
        connection.Send = Accept; Wait(safe);
        CheckTarget(fixture.Owner, 1100, "an accepted Safe");
    }

    private static (NOMADConfig Config, MissionPlanner.MAVLinkInterface Connection, PayloadController Owner) ServoGimbal()
    {
        var fixture = Activated();
        fixture.Config.SelectedGimbalAxes = new[]
            { new ServoGimbalAxis { Axis = "Pitch", Channel = 14 }, new ServoGimbalAxis { Axis = "Yaw", Channel = 15 } };
        GimbalController.ApplyProfile(fixture.Config); GimbalController.ClaimTracking();
        return fixture;
    }
    private static Task<GimbalRequestResult> Track(int frame) => GimbalController.RequestTrackingTargetAsync(
        frame * .1f, frame * .1f, OutputController.Generation, GimbalController.ManualRevision, () => true);

    private static void PulseRetiredAfterRelayOff()
    {
        var fixture = Reset(Definition("pump", "RelayPulse", 1)); var connection = fixture.Connection;
        int checks = 0;
        string result = fixture.Owner.ActAsync("pump", "activate", inputStillCurrent: () => ++checks < 6).GetAwaiter().GetResult();
        Check(checks == 6 && connection.Commands.Count == 1 && connection.Commands[0].Second == 0, "The input did not retire after the relay OFF: " + checks);
        Check(result.Contains("uncertain"), "A pulse that sent only its relay OFF did not say so: " + result);
        CheckLocked(fixture.Owner, connection, "pump");
    }

    // Mission Planner can have more than one connection. A helper without an answer stays on its own connection.
    private static void RequestOnOtherConnection()
    {
        var fixture = ServoGimbal(); var old = fixture.Connection;
        var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        old.Send = command => held.Task;
        var request = OutputController.CaptureTarget(fixture.Config).SendAsync(MAVLink.MAV_CMD.DO_SET_MODE, 1, 4);
        WaitCommands(old, 2, "Request without an answer");
        var connection = new MissionPlanner.MAVLinkInterface(); MissionPlanner.MainV2.comPort = connection;
        var target = OutputController.CaptureTarget(fixture.Config);
        bool held2 = OutputController.BeginTermination(); OutputController.EndTermination();
        Check(!target.NativeRequestBusy && !held2, "A request on the old connection held the new one");
        var gimbal = GimbalController.RequestScreenTargetAsync(5, 0, 5); Wait(gimbal);
        Check(gimbal.Result.Submitted, "A request on the old connection held the gimbal: " + gimbal.Result.Message);
        Check(Act(fixture.Owner, "servo", "activate").Contains("Command accepted"),
            "A request on the old connection held an activation: " + fixture.Owner.Status("servo"));
        // The end of the old request does not free a request on the new connection.
        var second = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        connection.Send = command => second.Task;
        int before = connection.Commands.Count;
        var next = target.SendAsync(MAVLink.MAV_CMD.DO_SET_MODE, 1, 4);
        WaitCommands(connection, before + 1, "Request on the new connection");
        held.SetResult(true); Wait(request);
        bool uses = OutputController.BeginTermination(); OutputController.EndTermination();
        Check(uses, "The end of the old request freed the new connection");
        second.SetResult(true); Wait(next);
        Check(!target.NativeRequestBusy, "The new connection stayed busy after its request");
        // The old connection is busy as long as its helper runs, also when the operator selects it again.
        held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        MissionPlanner.MainV2.comPort = old;
        request = OutputController.CaptureTarget(fixture.Config).SendAsync(MAVLink.MAV_CMD.DO_SET_MODE, 1, 4);
        WaitCommands(old, 3, "Second request without an answer");
        MissionPlanner.MainV2.comPort = connection;
        Check(!OutputController.CaptureTarget(fixture.Config).NativeRequestBusy, "The old connection holds the new one again");
        MissionPlanner.MainV2.comPort = old;
        Check(OutputController.CaptureTarget(fixture.Config).NativeRequestBusy, "The old connection lost its request that still runs");
        held.SetResult(true); Wait(request);
    }

    private static void SafeRetiresGimbalStick()
    {
        var fixture = Reset(Definition("position", "ServoPosition", 14, 1100)); var connection = fixture.Connection;
        fixture.Config.SelectedGimbalAxes = new[] { new ServoGimbalAxis { Axis = "Pitch", Channel = 14 } };
        GimbalController.ApplyProfile(fixture.Config);
        fixture.Config.Inputs = new JArray(JObject.FromObject(new InputBinding { Id = "pitch", Name = "Pitch", Device = "test", Enabled = true,
            Source = "Axis", Action = "gimbal:pitch" }));
        var service = new NomadJoystickService(fixture.Config);
        Act(fixture.Owner, "position", "position", .5);
        CheckTarget(fixture.Owner, 1500, "an accepted position on the channel of the gimbal");
        Position(service, true, 0); Position(service, true, .6f);
        Check(Last(connection, 14).Pwm != 1500, "The fixture did not move the gimbal with its stick");
        CheckTarget(fixture.Owner, null, "a gimbal command on the same channel");
        Act(fixture.Owner, "position", "safe");
        CheckTarget(fixture.Owner, 1100, "an accepted Safe after a gimbal command");
        int before = connection.Commands.Count;
        for (int tick = 0; tick < 5; tick++) { Position(service, true, .6f + tick * .05f); }
        Check(connection.Commands.Count == before && Last(connection, 14).Pwm == 1100, "A held gimbal stick moved the payload off its Safe");
        Position(service, true, 0); Position(service, true, .6f);
        Check(connection.Commands.Count > before, "The stick did not work after its center");
    }

    private static void EachActionIsNotLate()
    {
        var fixture = Reset(Definition("first", "ServoToggle", 8), Definition("second", "ServoToggle", 9)); var connection = fixture.Connection;
        Map(fixture.Config, "first:activate");
        fixture.Config.Inputs.Add(JObject.FromObject(new InputBinding { Id = "second_input", Name = "Second", Device = "test", Enabled = true,
            Button = 1, Action = "second:activate" }));
        var service = new NomadJoystickService(fixture.Config);
        Buttons(service, new bool[6]);
        var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        connection.Send = command => held.Task;
        Buttons(service, new[] { true, true, false, false, false, false }, false);
        WaitCommands(connection, 1, "First action of the sample");
        Thread.Sleep(2100);  // Longer than the 2 s limit of an action.
        var ended = new ManualResetEventSlim();
        fixture.Owner.Changed += id => { if (id == "first") { ended.Set(); } };
        held.SetResult(true);
        // The second action starts right after the first one.
        Check(ended.Wait(10000), "The first action did not end");
        Check(!SpinWait.SpinUntil(() => Count(connection, 9, 2000) != 0, 1000),
            "An old button press moved a payload after a long action of the same sample");
    }

    private static void FaultFreesLink()
    {
        foreach (string request in new[] { "command", "read", "gimbal" })
        {
            foreach (bool fault in new[] { true, false })
            {
                var fixture = ServoGimbal(); var connection = fixture.Connection;
                var target = OutputController.CaptureTarget(fixture.Config);
                // Mission Planner clears the flag at its own timeout. Then the flag belongs to a new request.
                Exception Fail()
                { connection.giveComport = true; return new TimeoutException(fault ? "The write timed out." : "Timeout on read - doCommand"); }
                connection.Send = command => throw Fail();
                connection.Ended = command => connection.giveComport = true;
                connection.Trim = () => throw Fail();
                Task task = request == "command" ? target.SendAsync(MAVLink.MAV_CMD.DO_SET_SERVO, 9, 1000) :
                    request == "read" ? target.ReadParameterAsync("SERVO8_TRIM") : (Task)GimbalController.RequestScreenTargetAsync(5, 0, 5);
                Check(SpinWait.SpinUntil(() => task.IsCompleted, 5000), "The faulted " + request + " did not end");
                Check(connection.giveComport == !fault, fault ? "A write fault in a " + request + " request kept the link busy for ever" :
                    "The timeout of a " + request + " request took the link from a new request");
            }
        }
    }

    // Mission Planner calls the plugin exit on its plugin thread and waits for it.
    private static void Exit(NomadJoystickService service) =>
        Check(Task.Run(() => service.Dispose()).Wait(15000), "The exit did not return");
    // The order of the write and the end of the exit must not depend on the speed of the PC.
    private static void WithLongExit(Action test, int milliseconds = 10000)
    {
        int limit = NomadJoystickService.ExitWaitMs;
        NomadJoystickService.ExitWaitMs = milliseconds;
        try { test(); }
        finally { NomadJoystickService.ExitWaitMs = limit; }
    }

    private static void AutomaticSafeOnBusyLink(string trigger)
    {
        var fixture = Reset(Definition("winch", "ServoBidirectional", 10, 1500), Definition("light", "ServoToggle", 8));
        var connection = fixture.Connection;
        Map(fixture.Config, "winch:positive", trigger == "conflict" ? "light:activate" : "");
        var service = new NomadJoystickService(fixture.Config);
        Buttons(service, new bool[6]); Buttons(service, new[] { true, false, false, false, false, false });
        Check(connection.Commands.Count == 1 && connection.Commands[0].Kind == MAVLink.MAV_CMD.DO_REPEAT_SERVO, "The held input did not move the winch");
        connection.giveComport = true; connection.Send = Lost;
        // The write takes 200 ms. An exit that does not wait for it retires the output first.
        var exited = new ManualResetEventSlim(); bool late = false;
        if (trigger == "exit") { connection.OnDirect = command => late |= exited.Wait(200); }
        var watch = Stopwatch.StartNew();
        if (trigger == "lost") { Buttons(service, null, false); }
        else if (trigger == "conflict") { Buttons(service, new[] { true, true, false, false, false, false }, false); }
        else if (trigger == "release") { Buttons(service, new bool[6], false); }
        else if (trigger == "settings") { service.Stop(); }
        else { Exit(service); exited.Set(); }
        // 3000 ms is the limit of WaitForPendingAsync: a trigger that waits for the Safe takes at least that time.
        Check(trigger == "exit" || watch.ElapsedMilliseconds < 3000, "The " + trigger + " trigger blocked for " + watch.ElapsedMilliseconds + " ms");
        if (trigger == "exit")
        {
            Check(DirectCount(connection) > 1 && !late, "The exit retired the output before the Safe went out");
            var pending = fixture.Owner.WaitForPendingAsync();
            OutputController.Shutdown(); PayloadController.Shutdown(); Wait(pending);
            int sent = DirectCount(connection);
            Check(!SpinWait.SpinUntil(() => DirectCount(connection) != sent, 1200), "The exit sent a command after the output retired");
        }
        // A conflict sends a Safe for each of its two payloads, in either order.
        else
        {
            WaitCount(connection, 10, 1500, "The automatic Safe was lost on the busy link: " + fixture.Owner.Status("winch"));
        }
        Check(connection.Direct[1].Kind == MAVLink.MAV_CMD.DO_SET_SERVO && Count(connection, 10, 1500) > 0,
            "The automatic Safe did not stop the winch");
        if (trigger == "exit") { return; }
        connection.Send = Accept; WaitStatus(fixture.Owner, "winch", "Safe accepted"); WaitNoWork();
        Check(Last(connection, 10).Pwm == 1500, "The automatic Safe did not end: " + fixture.Owner.Status("winch"));
    }

    private static void ExitOnFreeLink()
    {
        var fixture = Reset(Definition("light", "ServoToggle", 8), Definition("position", "ServoPosition", 9, 1100));
        MapPosition(fixture.Config);
        var service = new NomadJoystickService(fixture.Config);
        Position(service, true, 0); Position(service, true, 1);
        // The write takes 200 ms. An exit that does not wait for it retires the output first.
        var exited = new ManualResetEventSlim(); bool late = false;
        fixture.Connection.Send = command => { late |= exited.Wait(200); return Task.FromResult(true); };
        Exit(service); exited.Set();
        OutputController.Shutdown(); PayloadController.Shutdown(); Wait(fixture.Owner.WaitForPendingAsync());
        Check(!late && Last(fixture.Connection, 9).Pwm == 1100, "The exit retired the output before the Safe of a held axis");
        // An axis at its center holds nothing.
        fixture = Reset(Definition("position", "ServoPosition", 9, 1100)); MapPosition(fixture.Config);
        service = new NomadJoystickService(fixture.Config);
        Position(service, true, 0); Position(service, true, 1); Position(service, true, 0);
        int before = fixture.Connection.Commands.Count;
        service.Dispose(); Wait(fixture.Owner.WaitForPendingAsync());
        Check(fixture.Connection.Commands.Count == before, "The exit moved a payload whose axis is at its center");
    }

    private static void ExitWithStalledWrite()
    {
        var fixture = Reset(Definition("light", "ServoToggle", 8)); Map(fixture.Config, "light:activate");
        var service = new NomadJoystickService(fixture.Config);
        Buttons(service, new bool[6]); Buttons(service, new[] { true, false, false, false, false, false });
        using (var entered = new ManualResetEventSlim())
        using (var release = new ManualResetEventSlim())
        {
            fixture.Connection.OnDirect = command => { entered.Set(); release.Wait(60000); };
            fixture.Connection.giveComport = true;
            // The write ends only after the release below, so an exit that waits for it does not return.
            Exit(service);
            bool tried = entered.Wait(10000);
            OutputController.Shutdown(); PayloadController.Shutdown();
            release.Set(); Wait(fixture.Owner.WaitForPendingAsync());
            Check(tried, "The exit did not try to send Safe");
        }
    }

    private static void ExitKeepsLatchedPayload()
    {
        var fixture = Reset(Definition("drop", "ServoToggle", 8), Definition("light", "ServoToggle", 9)); var connection = fixture.Connection;
        Map(fixture.Config, "light:activate", "drop:activate");
        var service = new NomadJoystickService(fixture.Config);
        Buttons(service, new bool[6]); Buttons(service, new[] { false, true, false, false, false, false });
        Buttons(service, new bool[6]);
        Check(connection.Commands.Count == 1 && connection.Commands[0].First == 8, "The fixture did not latch the drop");
        // The same control now holds a different payload.
        Buttons(service, new[] { true, false, false, false, false, false });
        service.Dispose(); Wait(fixture.Owner.WaitForPendingAsync());
        Check(Last(connection, 8).Pwm == 2000, "The exit moved a latched payload");
        Check(Last(connection, 9).Pwm == 1000, "The exit did not send Safe for the payload that the control holds");
    }

    // The target is the last PWM that NOMAD wrote and whose outcome is not in doubt.
    private static (NOMADConfig Config, MissionPlanner.MAVLinkInterface Connection, PayloadController Owner) Positioned()
    {
        var fixture = Reset(Definition("position", "ServoPosition", 9, 1100));
        Act(fixture.Owner, "position", "position", 0.25);
        CheckTarget(fixture.Owner, 1250, "an accepted position");
        return fixture;
    }
    private static void CheckTarget(PayloadController owner, int? expected, string moment)
    {
        int? target = owner.TargetPwm("position");
        Check(target == expected, "The target after " + moment + " was " + (target?.ToString() ?? "unknown") + ", not " +
            (expected?.ToString() ?? "unknown"));
    }

    private static void CheckSent(PayloadController owner, int? expected, string moment)
    {
        int? sent = owner.SentPwm("position");
        Check(sent == expected, "The panel shows as sent after " + moment + ": " + (sent?.ToString() ?? "nothing") + ", not " +
            (expected?.ToString() ?? "nothing"));
    }

    private static void TargetAfterActivationTimeout() => WithAckWait(200, () =>
    {
        foreach (bool rejected in new[] { false, true })
        {
            var fixture = Positioned();
            fixture.Connection.Send = command => rejected ? Task.FromResult(false) : MissionPlanner.MAVLinkInterface.Lost;
            Act(fixture.Owner, "position", "position", 1);
            CheckTarget(fixture.Owner, null, rejected ? "a rejected position" : "a position without an answer");
            CheckSent(fixture.Owner, rejected ? (int?)null : 2000, rejected ? "a rejected position" : "a position without an answer");
            fixture.Connection.Send = command => Task.FromResult(true);
            Act(fixture.Owner, "position", "safe");
            CheckTarget(fixture.Owner, 1100, "an accepted Safe");
        }
    });

    private static void TargetAfterUnsentCommand()
    {
        var fixture = Positioned();
        fixture.Connection.giveComport = true;
        Check(Act(fixture.Owner, "position", "position", 1).Contains("no activation sent"), "The busy link did not refuse the position");
        CheckTarget(fixture.Owner, 1250, "a refused busy position");
        fixture.Connection.giveComport = false;
        int checks = 0;
        string result = fixture.Owner.ActAsync("position", "position", 1, inputStillCurrent: () => ++checks < 4).GetAwaiter().GetResult();
        Check(checks == 4 && fixture.Connection.Commands.Count == 1, "The input did not retire inside the send");
        CheckTarget(fixture.Owner, 1250, "a retired position");
        Check(result.Contains("no new command was sent") && !result.Contains("uncertain") && fixture.Owner.Unconfirmed("position") == null,
            "A position that was not sent has an uncertain outcome: " + result);
        Check(Act(fixture.Owner, "position", "position", 1).Contains("Command accepted"), "A position that was not sent locked the payload");
    }

    private static void ActivationIsNotLate()
    {
        foreach (bool busy in new[] { false, true })
        {
            var fixture = Reset(Definition("first", "ServoToggle", 8), Definition("second", "ServoToggle", 9)); var connection = fixture.Connection;
            Map(fixture.Config, "first:safe");
            fixture.Config.Inputs.Add(JObject.FromObject(new InputBinding { Id = "second_input", Name = "Second", Device = "test", Enabled = true,
                Button = 1, Action = "second:activate" }));
            var service = new NomadJoystickService(fixture.Config);
            Buttons(service, new bool[6]);
            if (busy) { connection.Send = Lost; }
            Buttons(service, new[] { true, true, false, false, false, false }, false);
            if (busy)
            {
                WaitDirect(connection, 4, "The Safe of the mixed press did not go out");
                connection.Send = Accept;
                WaitStatus(fixture.Owner, "first", "Safe accepted");
                WaitNoWork();
                Check(connection.Commands.All(command => command.First == 8), "An old button press moved a payload after a long Safe");
            }
            else { WaitCommands(connection, 2, "Activation from the same press as a Safe"); }
        }
    }

    private static void FirstAckCountsOnQuietLink()
    {
        // The activation, a different payload and a gimbal with ACK all got their own ACK in the first attempt.
        var fixture = ServoGimbal(); var connection = fixture.Connection;
        Act(fixture.Owner, "other", "activate");
        Wait(GimbalController.RequestScreenTargetAsync(5, 0, 5));
        int before = connection.Commands.Count;
        // An ACK in doubt gives a second Safe after 2 s.
        string result = Act(fixture.Owner, "servo", "safe");
        Check(result.Contains("Safe accepted") && connection.Commands.Count == before + 1,
            "The first ACK on a quiet link did not count: " + connection.Commands.Count + " commands, " + result);
    }

    // The frame of the activation is lost, and the ACK of a different command answers it. Mission Planner then does not
    // send the activation again.
    private static void TerminationBeforeGimbal(bool lost)
    {
        var fixture = ServoGimbal(); var connection = fixture.Connection;
        var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        connection.Send = command => command.First == 14 ? held.Task : Task.FromResult(true);
        var gimbal = GimbalController.RequestScreenTargetAsync(5, 0, 5);
        WaitCommands(connection, 2, "First gimbal axis");
        Check(OutputController.BeginTermination(), "A termination request did not see the gimbal request that uses the link");
        var waits = OutputController.WaitForRequestAsync();
        Check(!waits.IsCompleted, "A termination request did not wait for the gimbal request that uses the link");
        if (lost)
        {
            Check(waits.Wait(15000) && !waits.Result, "The wait for a gimbal request without an answer has no limit");
            held.SetResult(true); Wait(gimbal);
        }
        else
        {
            held.SetResult(true); Wait(gimbal);
            Check(waits.Wait(10000) && waits.Result, "The end of the gimbal request did not let the termination go on");
        }
        Check(gimbal.Result.Outcome == GimbalRequestOutcome.Unknown && connection.Commands.All(command => command.First != 15),
            "The next gimbal axis went before the termination: " + gimbal.Result.Message);
        OutputController.EndTermination();
    }

    // The servo gimbal stream runs, so the ACK of each payload command can be that of the stream.
    private static (NOMADConfig Config, MissionPlanner.MAVLinkInterface Connection, PayloadController Owner) Streaming(JObject payload)
    {
        var fixture = Reset(payload);
        fixture.Config.SelectedGimbalAxes = new[]
            { new ServoGimbalAxis { Axis = "Pitch", Channel = 14 }, new ServoGimbalAxis { Axis = "Yaw", Channel = 15 } };
        GimbalController.ApplyProfile(fixture.Config); GimbalController.ClaimTracking();
        Wait(Track(0)); Wait(Track(1));
        Check(!fixture.Connection.Commands.Last().Ack, "The fixture did not start the servo stream");
        return fixture;
    }

    private static void AxisDuringServoStream()
    {
        var fixture = Streaming(Definition("position", "ServoPosition", 9, 1100)); var connection = fixture.Connection;
        MapPosition(fixture.Config);
        var service = new NomadJoystickService(fixture.Config);
        int Sent() { lock (connection.Commands) { return connection.Commands.Count(command => command.First == 9); } }
        void Move()
        {
            Position(service, true, 0);
            for (int step = 1; step <= 20; step++)
            {
                int before = Sent();
                var frame = Track(step); Wait(frame);
                Check(frame.Result.Submitted, "The servo stream stopped: " + frame.Result.Message);
                Position(service, true, .1f + step * .04f);
                Check(Sent() == before + 1 && Last(connection, 9).Pwm > 1500, "Position " + step + " of the axis did not go out: " +
                    fixture.Owner.Status("position"));
                Check(fixture.Owner.Status("position") == "Command accepted.", "The gimbal stream put a position in doubt: " +
                    fixture.Owner.Status("position"));
                CheckTarget(fixture.Owner, (int)Last(connection, 9).Pwm, "an accepted position");
            }
        }
        Move();
        var safe = fixture.Owner.ActAsync("position", "safe");
        Position(service, true, .5f); Wait(safe);
        Check(safe.Result.Contains("Safe accepted") && Last(connection, 9).Pwm == 1100, "The Safe did not win: " + safe.Result);
        CheckTarget(fixture.Owner, 1100, "an accepted Safe"); CheckSent(fixture.Owner, null, "an accepted Safe");
        int after = Sent();
        Position(service, true, .6f); Position(service, true, .7f);
        Check(Sent() == after, "A held axis moved the payload off an accepted Safe");
        Move();
        // A lost input still gives a Safe.
        Position(service, false, 0); Wait(fixture.Owner.WaitForPendingAsync(10000));
        Check(Last(connection, 9).Pwm == 1100 && fixture.Owner.Status("position").Contains("Safe accepted"),
            "A lost input did not send Safe: " + fixture.Owner.Status("position"));
    }

    // Only the doubt about an ACK is free. A position without any answer still locks the payload.
    private static void LostPositionLocks() => WithAckWait(200, () =>
    {
        var fixture = Streaming(Definition("position", "ServoPosition", 9, 1100)); var connection = fixture.Connection;
        connection.Send = command => command.First == 9 ? MissionPlanner.MAVLinkInterface.Lost : Task.FromResult(true);
        Check(Act(fixture.Owner, "position", "position", .5).Contains("use Safe"), "A lost position did not ask for a Safe");
        connection.Send = null;
        int before = connection.Commands.Count;
        Act(fixture.Owner, "position", "position", .6);
        Check(connection.Commands.Count == before, "A position went out after a lost one, before an accepted Safe");
    });

    // Each trigger gives an accepted Safe at 1100. The center of the axis is 1500, and nobody touches the axis after the Safe.
    private static void CenteredAxisKeepsSafe(string trigger)
    {
        var fixture = Reset(Definition("position", "ServoPosition", 9, 1100)); var connection = fixture.Connection;
        MapPosition(fixture.Config);
        fixture.Config.Inputs.Add(JObject.FromObject(new InputBinding { Id = "safe_input", Name = "Safe", Device = "test", Enabled = true,
            Button = 0, Action = "position:safe" }));
        var service = new NomadJoystickService(fixture.Config);
        void Sample(float value, bool pressed = false) => Poll(service, new Dictionary<string, MissionPlanner.Joystick.IMyJoystickState>
            { ["test"] = new Sample { Raw = (int)Math.Round((value + 1) * 32767.5), Buttons = new[] { pressed, false, false, false, false, false } } });
        if (trigger != "start")
        {
            Sample(0); Sample(.6f); Sample(0);
            Check(Last(connection, 9).Pwm == 1500, "A release to the center did not move the payload to its center");
        }
        if (trigger == "button") { for (int tick = 0; tick < 3; tick++) { Sample(0, true); } }
        else if (trigger == "lost") { Position(service, false, 0); }
        else if (trigger == "settings") { service.Stop(); }
        else if (trigger == "fault")
        {
            NomadJoystickService.Test = new GroundInputTest(fixture.Config, () => throw new InvalidOperationException("tick"), action => action);
            try
            {
                typeof(NomadJoystickService).GetMethod("OnTick", BindingFlags.Instance | BindingFlags.NonPublic)
                    .Invoke(service, new object[] { null, EventArgs.Empty });
            }
            finally { NomadJoystickService.Test = null; }
        }
        else { Act(fixture.Owner, "position", "safe"); }
        Wait(fixture.Owner.WaitForPendingAsync(10000));
        Check(Last(connection, 9).Pwm == 1100, "The fixture did not send Safe");
        int before = connection.Commands.Count;
        for (int tick = 0; tick < 3; tick++) { Sample(0); }
        Check(connection.Commands.Count == before, "A centered axis moved the payload off an accepted Safe after: " + trigger);
        Sample(.6f); Sample(0);
        Check(connection.Commands.Count == before + 2 && Last(connection, 9).Pwm == 1500, "The axis did not work after: " + trigger);
    }

    // One control with an action at each end: 1 is the first action, -1 is the other one, 0 is the center, null is a lost device.
    private static ((NOMADConfig Config, MissionPlanner.MAVLinkInterface Connection, PayloadController Owner) Fixture, Action<int?> Move)
        Switch(string action, string other, string source = "AxisSwitch3")
    {
        var fixture = Reset(Definition("first", "ServoToggle", 8), Definition("second", "ServoToggle", 9));
        Map(fixture.Config, action, other);
        fixture.Config.Inputs[0]["Source"] = source;
        var service = new NomadJoystickService(fixture.Config);
        return (fixture, position => Poll(service, new Dictionary<string, MissionPlanner.Joystick.IMyJoystickState>
        {
            ["test"] = !position.HasValue ? null : new Sample { Raw = position > 0 ? 65535 : position < 0 ? 0 : 32768,
                Buttons = new[] { position > 0, position < 0 } },
        }));
    }
    private static string Traffic(MissionPlanner.MAVLinkInterface connection)
    {
        lock (connection.Commands)
        {
            return string.Join(" ", connection.Commands.Select(command => command.First + "=" + command.Second));
        }
    }

    // The switch moves from one end to the other between two samples, so NOMAD never sees its center.
    private static void SwitchToSafe(string source, bool centered)
    {
        var (fixture, move) = Switch("first:activate", "first:safe", source); var connection = fixture.Connection;
        if (centered) { move(0); } else { Act(fixture.Owner, "first", "activate"); }
        move(1);
        Check(Traffic(connection) == "8=2000", "The fixture did not activate the payload one time: " + Traffic(connection));
        for (int sample = 0; sample < 3; sample++) { move(-1); }
        Check(Traffic(connection) == "8=2000 8=1000", "The move to Safe did not send one Safe: " + Traffic(connection));
        Check(!fixture.Owner.UnsentSafe("first"), "The panel says that NOMAD did not send a Safe that it sent");
        move(1);
        Check(Traffic(connection) == "8=2000 8=1000", "The switch activated the payload without its center: " + Traffic(connection));
        move(0); move(1);
        Check(Traffic(connection) == "8=2000 8=1000 8=2000", "The switch did not work after its center: " + Traffic(connection));
    }

    private static void SwitchToOtherSafe()
    {
        var (fixture, move) = Switch("first:activate", "second:safe"); var connection = fixture.Connection;
        Act(fixture.Owner, "second", "activate");
        move(0); move(1); move(-1); move(-1);
        Check(Traffic(connection) == "9=2000 8=2000 9=1000", "Not one Safe for the second payload only: " + Traffic(connection));
    }

    // A start must not move a payload that the operator did not touch, but the operator must see that no Safe went out.
    private static void SwitchStartsAtSafe()
    {
        var (fixture, move) = Switch("first:activate", "first:safe"); var connection = fixture.Connection;
        Act(fixture.Owner, "first", "activate");
        int changes = 0; fixture.Owner.UnsentSafeChanged += id => changes++;
        move(-1); move(-1);
        Check(Traffic(connection) == "8=2000", "A switch that did not move sent a command: " + Traffic(connection));
        Check(fixture.Owner.UnsentSafe("first") && !fixture.Owner.UnsentSafe("second") && changes == 1,
            "The operator does not see that the switch is at Safe and sent nothing");
        move(0);
        Check(!fixture.Owner.UnsentSafe("first"), "The text stayed after the switch left Safe");
        move(-1);
        Check(Traffic(connection) == "8=2000 8=1000" && !fixture.Owner.UnsentSafe("first"),
            "The next move to Safe sent no Safe: " + Traffic(connection));
        (fixture, move) = Switch("first:activate", "first:safe");
        move(-1); Act(fixture.Owner, "first", "safe"); move(-1);
        Check(!fixture.Owner.UnsentSafe("first"), "The text stayed after a Safe from the panel");
    }

    private static void SwitchToSafeWhileLost()
    {
        var (fixture, move) = Switch("first:activate", "first:safe"); var connection = fixture.Connection;
        Act(fixture.Owner, "first", "activate");
        // Only the panel activated the payload, but the loss of the centered switch still sends Safe.
        move(0); move(null);
        Check(Traffic(connection) == "8=2000 8=1000", "The loss of the switch did not send one Safe: " + Traffic(connection));
        // The move to Safe is a new request.
        move(-1);
        Check(Traffic(connection) == "8=2000 8=1000 8=1000", "The move during the loss did not send one Safe: " + Traffic(connection));
        // The switch stays at Safe. It sent its Safe, so its loss sends no other one.
        Act(fixture.Owner, "first", "activate");
        move(null); move(-1);
        Check(Traffic(connection) == "8=2000 8=1000 8=1000 8=2000", "The switch did not move, but it sent a command: " + Traffic(connection));
    }

    private static void SwitchToSafeInConflict()
    {
        var fixture = Reset(Definition("first", "ServoToggle", 8)); var connection = fixture.Connection;
        Map(fixture.Config, "first:activate");
        var other = (JObject)fixture.Config.Inputs[0].DeepClone(); other["Id"] = "other_input"; other["Button"] = 1;
        fixture.Config.Inputs.Add(other);
        fixture.Config.Inputs.Add(JObject.FromObject(new InputBinding { Id = "switch", Name = "Switch", Device = "test", Enabled = true,
            Source = "AxisSwitch3", OtherAction = "first:safe" }));
        var service = new NomadJoystickService(fixture.Config);
        void Move(int raw, bool held) => Poll(service, new Dictionary<string, MissionPlanner.Joystick.IMyJoystickState>
            { ["test"] = new Sample { Raw = raw, Buttons = new[] { held, held } } });
        Move(32768, false); Move(32768, true);
        Check(Traffic(connection) == "8=1000", "Two held buttons did not send one Safe: " + Traffic(connection));
        Act(fixture.Owner, "first", "activate");
        Move(0, true); Move(0, true);
        Check(Traffic(connection) == "8=1000 8=2000 8=1000", "The switch did not send one Safe in the conflict: " + Traffic(connection));
    }

    private static void SwitchToSafeWithoutAircraft()
    {
        var (fixture, move) = Switch("first:safe", "second:safe");
        move(0); fixture.Connection.ReadOnly = true;
        move(1);
        Check(fixture.Owner.UnsentSafe("first") && !fixture.Owner.UnsentSafe("second"), "The operator does not see that the first Safe was not sent");
        move(-1);
        Check(!fixture.Owner.UnsentSafe("first") && fixture.Owner.UnsentSafe("second"), "The operator does not see that the second Safe was not sent");
        Check(Traffic(fixture.Connection) == "", "A read-only link got a command: " + Traffic(fixture.Connection));
    }

    // Only the panel moved the payload. The axis never left its center.
    private static void CenteredAxisLost(bool settings)
    {
        var fixture = Reset(Definition("position", "ServoPosition", 9, 1100)); var connection = fixture.Connection;
        MapPosition(fixture.Config);
        var service = new NomadJoystickService(fixture.Config);
        Act(fixture.Owner, "position", "position", 1);
        Position(service, true, 0); Position(service, true, 0);
        Check(Traffic(connection) == "9=2000", "The centered axis moved the payload: " + Traffic(connection));
        if (settings) { service.Stop(); } else { Position(service, false, 0); }
        Wait(fixture.Owner.WaitForPendingAsync(10000));
        Check(Traffic(connection) == "9=2000 9=1100", "The end of the axis did not send one Safe: " + Traffic(connection));
    }

    private static void SafeRetiresAxis()
    {
        const string text = "until you move it to its center";
        var fixture = Reset(Definition("position", "ServoPosition", 9, 1100)); var connection = fixture.Connection;
        MapPosition(fixture.Config);
        var service = new NomadJoystickService(fixture.Config);
        Position(service, true, 0); Position(service, true, .6f);
        Check(Last(connection, 9).Pwm > 1500, "The fixture did not move the payload with its axis");
        Act(fixture.Owner, "position", "safe");
        int before = connection.Commands.Count;
        Position(service, true, .6f); Position(service, true, .61f); Position(service, true, -.4f);
        Check(connection.Commands.Count == before, "A held axis moved the payload off an accepted Safe");
        Check(fixture.Owner.Status("position").Contains("Safe accepted") && fixture.Owner.Status("position").Contains(text),
            "The status did not tell why the axis does nothing: " + fixture.Owner.Status("position"));
        Position(service, true, 0); Position(service, true, 0);
        Check(connection.Commands.Count == before && !fixture.Owner.Status("position").Contains(text),
            "The center of the axis moved the payload or kept the text: " + fixture.Owner.Status("position"));
        Position(service, true, .3f);
        Check(connection.Commands.Count == before + 1 && Last(connection, 9).Pwm > 1500, "The axis did not work after its center");
        // An axis that stays at its center keeps the payload at Safe.
        Position(service, true, 0); Act(fixture.Owner, "position", "safe");
        before = connection.Commands.Count;
        Position(service, true, 0); Position(service, true, 0);
        Check(connection.Commands.Count == before && Last(connection, 9).Pwm == 1100, "A centered axis moved the payload off an accepted Safe");
    }

    private static void TickDuringExit()
    {
        WithLongExit(() =>
        {
            var fixture = Reset(Definition("drop", "ServoToggle", 8), Definition("position", "ServoPosition", 9, 1100));
            var connection = fixture.Connection;
            MapPosition(fixture.Config);
            fixture.Config.Inputs.Add(JObject.FromObject(new InputBinding { Id = "drop_input", Name = "Drop", Device = "test", Enabled = true,
                Button = 0, Action = "drop:activate" }));
            var service = new NomadJoystickService(fixture.Config);
            var tick = typeof(NomadJoystickService).GetMethod("OnTick", BindingFlags.Instance | BindingFlags.NonPublic);
            void Sample(float value, bool pressed) => Poll(service, new Dictionary<string, MissionPlanner.Joystick.IMyJoystickState>
                { ["test"] = new Sample { Raw = (int)Math.Round((value + 1) * 32767.5), Buttons = new[] { pressed, false, false, false, false, false } } });
            Sample(0, false); Sample(0, true); Sample(0, false); Sample(.6f, false);
            Check(Last(connection, 8).Pwm == 2000 && Last(connection, 9).Pwm > 1500, "The fixture did not latch the drop and hold the axis");
            bool ticked = false;
            // The Safe of the axis has ended, but the exit still waits for its task. The timer ticks in this moment.
            fixture.Owner.Changed += id =>
            {
                if (ticked || id != "position" || PayloadController.HasPendingWork) { return; }
                ticked = true;
                service.TranslateInputs(new Dictionary<string, MissionPlanner.Joystick.IMyJoystickState> { ["test"] = new Sample { Raw = 60000 } });
                // A tick that fails sends Safe for each touched payload.
                NomadJoystickService.Test = new GroundInputTest(fixture.Config, () => throw new InvalidOperationException("tick"), action => action);
                try { tick.Invoke(service, new object[] { null, EventArgs.Empty }); }
                finally { NomadJoystickService.Test = null; }
            };
            Exit(service); WaitNoWork();
            Check(ticked, "The fixture did not tick during the exit");
            Check(Last(connection, 8).Pwm == 2000, "A tick during the exit moved a latched payload");
            Check(Last(connection, 9).Pwm == 1100, "A tick during the exit moved a payload off its Safe");
        });
    }

    // Mission Planner closes the link after the exit. A written frame needs some time on an open link.
    private static void ExitKeepsLinkOpen()
    {
        var fixture = Reset(Definition("light", "ServoToggle", 8)); Map(fixture.Config, "light:activate");
        var connection = fixture.Connection;
        var service = new NomadJoystickService(fixture.Config);
        Buttons(service, new bool[6]); Buttons(service, new[] { true, false, false, false, false, false });
        long written = 0;
        connection.OnDirect = command => { if (command.Second == 1000) { Interlocked.CompareExchange(ref written, Stopwatch.GetTimestamp(), 0); } };
        connection.Send = Lost;
        Exit(service);
        double open = (Stopwatch.GetTimestamp() - Interlocked.Read(ref written)) * 1000.0 / Stopwatch.Frequency;
        OutputController.Shutdown(); PayloadController.Shutdown();
        Wait(fixture.Owner.WaitForPendingAsync());
        Check(written != 0 && Last(connection, 8).Pwm == 1000, "The exit did not send Safe for the held payload");
        Check(open >= 100, "The link could close " + open.ToString("0") + " ms after a Safe without an ACK");
    }

    private static void WinchAfterRepeatWindow()
    {
        var fixture = Reset(Definition("winch", "ServoBidirectional", 10, 1500)); var connection = fixture.Connection;
        Check(Act(fixture.Owner, "winch", "negative").Contains("Command accepted") && connection.Commands.Count == 1 &&
            connection.Commands[0].Kind == MAVLink.MAV_CMD.DO_REPEAT_SERVO && connection.Commands[0].Second == 1000,
            "The fixture did not accept a negative repeat");
        WaitNoWork();
        connection.Send = command => Task.FromResult(false);
        Check(Act(fixture.Owner, "winch", "safe").Contains("rejected Safe") && connection.Commands.Count == 2, "The rejected Safe did not say so");
        connection.Send = command => Task.FromResult(true);
        Check(Act(fixture.Owner, "winch", "negative").Contains("explicit accepted Safe") && connection.Commands.Count == 2,
            "The end of the repeat window unlocked the winch after a rejected Safe");
        Check(Act(fixture.Owner, "winch", "safe").Contains("Safe accepted") && connection.Commands.Count == 3, "A new Safe was not accepted");
        foreach (var neutral in connection.Commands.Skip(1))
        {
            Check(neutral.Kind == MAVLink.MAV_CMD.DO_SET_SERVO && neutral.First == 10 && neutral.Second == 1500 && neutral.System == 4 &&
                neutral.Component == 2 && neutral.Ack, "The Safe of the winch had the wrong output, neutral or aircraft");
        }
        Check(Act(fixture.Owner, "winch", "negative").Contains("Command accepted"), "An accepted Safe did not unlock the winch");
    }
}
