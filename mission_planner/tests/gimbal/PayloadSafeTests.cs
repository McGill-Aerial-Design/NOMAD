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
        ("busy for a short time", () => SafeOnBusyLink(3)),
        ("busy for longer than a native timeout", () => SafeOnBusyLink(10)),
        ("busy for ever", SafeOnLinkThatStaysBusy),
        ("stalled write", SafeWriteStalls),
        ("other requests are refused", SafeRefusesOtherRequests),
        ("servo gimbal tracking", SafeDuringServoTracking),
        ("gimbal with ACK stops between its axes", SafeStopsGimbalBetweenAxes),
        ("activation sent again after the direct Safe", ActivationSentAgainAfterDirectSafe),
        ("ACK rejected", SafeRejected),
        ("ACK lost, the Safe goes on", SafeAckLost),
        ("ACK lost, no heartbeat", SafeWithoutHeartbeat),
        ("ACK lost, end of the Safe", SafeWithoutAnswerEnds),
        ("ACK lost, a termination finds a free link", TerminationDuringLostSafe),
        ("result of each payload until its accepted Safe", OwnResults),
        ("direct Safe between the retries of a servo repeat", () => SafeDuringRepeat(false)),
        ("direct Safe between the retries of a relay repeat", () => SafeDuringRepeat(true)),
        ("relay initialization in doubt", RelayInitializationInDoubt),
        ("Safe before and after an activation", SafeBeforeActivation),
        ("request without an answer on a different connection", RequestOnOtherConnection),
        ("held gimbal stick after a Safe of its servo", SafeRetiresGimbalStick),
        ("age of each action of one sample", EachActionIsNotLate),
        ("lock after new settings", LockAfterNewSettings),
        ("pulse retired after its relay OFF", PulseRetiredAfterRelayOff),
        ("write fault keeps the link busy", SafeWriteFault),
        ("aircraft change", () => SafeEndsOnChange("aircraft")),
        ("link change", () => SafeEndsOnChange("stream")),
        ("link closed before the write", SafeOnClosedLink),
        ("new aircraft while the old Safe waits", SafeForNewAircraft),
        ("two payloads, first waits for its ACK", SecondSafeDoesNotWaitForFirst),
        ("two payloads on a busy link", TwoSafesOnBusyLink),
        ("input lost", () => AutomaticSafeOnBusyLink("lost")),
        ("conflict", () => AutomaticSafeOnBusyLink("conflict")),
        ("release", () => AutomaticSafeOnBusyLink("release")),
        ("Settings opens", () => AutomaticSafeOnBusyLink("settings")),
        ("exit", () => WithLongExit(() => AutomaticSafeOnBusyLink("exit"))),
        ("exit on a free link", () => WithLongExit(ExitOnFreeLink)),
        ("exit with a stalled write", ExitWithStalledWrite),
        ("exit with a latched payload", ExitKeepsLatchedPayload),
        ("late activation", ActivationIsNotLate),
        ("target after an activation timeout", TargetAfterActivationTimeout),
        ("target after a command that was not sent", TargetAfterUnsentCommand),
        ("target after an uncertain Safe", TargetAfterUncertainSafe),
        ("target during a direct Safe", TargetDuringDirectSafe),
        ("quiet link, first ACK counts", FirstAckCountsOnQuietLink),
        ("late ACK of a gimbal servo command", LateAckOfGimbal),
        ("late ACK of a different payload", LateAckOfOtherPayload),
        ("ACK of a direct write of the same Safe", AckOfSameSafe),
        ("late ACK of a command with a native retry", LateAckOfRetriedCommand),
        ("no late ACK on a new link", NoLateAckOnNewLink),
        ("two payloads on a free link", TwoSafesOnFreeLink),
        ("termination, first Safe without an answer", () => TerminationBeforeSafe(false)),
        ("termination, first Safe rejected", () => TerminationBeforeSafe(true)),
        ("termination refused, the Safes go on", TerminationRefused),
        ("termination before the other gimbal axes", () => TerminationBeforeGimbal(false)),
        ("termination waits for a gimbal axis without an answer", () => TerminationBeforeGimbal(true)),
        ("termination before an activation that starts", TerminationBeforeActivation),
        ("activation gets the ACK of a direct Safe", () => ActivationInDoubt(false)),
        ("activation gets the ACK of the gimbal stream", () => ActivationInDoubt(true)),
        ("axis positions during the gimbal stream", AxisDuringServoStream),
        ("lost position during the gimbal stream", LostPositionLocks),
        ("sent position until a newer command", SentTargetEnds),
        ("hazardous position during the gimbal stream", HazardousPositionInDoubt),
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
        ("direct Safes after an ACK in doubt", DirectSafesAfterDoubt),
        ("target during the normal Safe", TargetDuringNormalSafe),
        ("tick during the exit", TickDuringExit),
        ("winch after its repeat window", WinchAfterRepeatWindow),
        ("exit keeps the link open after a direct Safe", () => WithLongExit(() => ExitKeepsLinkOpen(true), 3000)),
        ("exit keeps the link open after a normal Safe", () => WithLongExit(() => ExitKeepsLinkOpen(false), 3000)),
    };

    private static void SafeTests()
    {
        // Each case has its own fixture, so one run shows all failures.
        var failures = new List<string>();
        foreach (var item in SafeCases)
        {
            try { item.Run(); }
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
        Check(SpinWait.SpinUntil(() => owner.Status(id).Contains(text), 10000),
            "The status did not become \"" + text + "\": " + owner.Status(id));
    // The Safe of a different payload can end later.
    private static void WaitNoWork() =>
        Check(SpinWait.SpinUntil(() => !PayloadController.HasPendingWork, 10000), "The payload work did not end");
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

    private static void SafeOnBusyLink(int writes)
    {
        var fixture = Activated(); var connection = fixture.Connection;
        var target = OutputController.CaptureTarget(fixture.Config);
        int caller = Thread.CurrentThread.ManagedThreadId; string fault = null;
        connection.OnDirect = command =>
        {
            if (Thread.CurrentThread.ManagedThreadId == caller) { fault = "The direct Safe ran on its caller thread"; }
            if (!Task.Run(() => target.NativeRequestBusy).Wait(10000)) { fault = "The direct Safe held the output lock"; }
        };
        connection.giveComport = true;
        var watch = Stopwatch.StartNew();
        var safe = fixture.Owner.ActAsync("servo", "safe");
        Check(!safe.IsCompleted, "The Safe ended on a busy link");
        WaitDirect(connection, 1, "No Safe went out on the busy link: " + fixture.Owner.Status("servo"));
        WaitStatus(fixture.Owner, "servo", Sent);
        CheckLocked(fixture.Owner, connection, "servo");
        Check(fixture.Owner.Status("servo").Contains(Sent) && fixture.Owner.Status("servo").Contains("can move again until Safe is accepted"),
            "A refused activation hid the Safe status, or the status hid that the payload can move: " + fixture.Owner.Status("servo"));
        WaitDirect(connection, writes, "The direct Safe was not sent again each second");
        Check(watch.ElapsedMilliseconds >= 900 * (writes - 1), "The direct Safe was sent more than once each second");
        Check(fault == null, fault);
        Check(!safe.IsCompleted && connection.giveComport && connection.Commands.Count == 1 && PayloadController.HasPendingWork,
            "The direct Safe changed giveComport, sent a normal command on a busy link or ended the request");
        Check(connection.Direct.All(command => command.Kind == MAVLink.MAV_CMD.DO_SET_SERVO && command.First == 8 &&
            command.Second == 1000 && command.System == 4 && command.Component == 2), "The direct Safe had the wrong output or aircraft");
        connection.giveComport = false;
        Wait(safe);
        Check(safe.Result.Contains("Safe accepted") && connection.Commands.Count == 2 && Last(connection, 8).Pwm == 1000 &&
            Last(connection, 8).Ack && !PayloadController.HasPendingWork, "No normal Safe with ACK followed on the free link: " + safe.Result);
        Act(fixture.Owner, "servo", "activate");
        Check(Last(connection, 8).Pwm == 2000, "The accepted Safe did not unlock the payload");
    }

    private static void SafeOnLinkThatStaysBusy()
    {
        var fixture = Activated(); var connection = fixture.Connection;
        connection.giveComport = true;
        var safe = fixture.Owner.ActAsync("servo", "safe");
        WaitDirect(connection, 1, "No Safe went out on a link that stays busy");
        WaitStatus(fixture.Owner, "servo", Sent);
        Check(fixture.Owner.Status("servo").Contains("busy"), "The status did not say that the link is busy");
        // Settings awaits this task before its window opens.
        Check(fixture.Owner.WaitForPendingAsync().Wait(8000), "A link that stays busy holds the Settings window for ever");
        Check(!safe.IsCompleted && PayloadController.HasPendingWork, "The Safe ended while the link was busy");
        int before = DirectCount(connection);
        WaitDirect(connection, before + 2, "The direct Safe stopped while the link was busy");
        connection.Close(); Wait(safe);
        Check(safe.Result.Contains(Changed) && safe.Result.Contains("not confirmed") && connection.Commands.Count == 1,
            "The end of the link did not end the Safe with a true status: " + safe.Result);
    }

    private static void SafeWriteStalls()
    {
        var fixture = Activated(); var connection = fixture.Connection;
        using (var entered = new ManualResetEventSlim())
        using (var release = new ManualResetEventSlim())
        {
            connection.OnDirect = command => { if (command.First == 8) { entered.Set(); release.Wait(20000); } };
            connection.giveComport = true;
            var safe = fixture.Owner.ActAsync("servo", "safe");
            try
            {
                Check(entered.Wait(10000), "No direct Safe entered the stalled link");
                Check(fixture.Owner.Status("servo").Contains("Nothing sent yet"),
                    "The status claimed a Safe that the link did not take: " + fixture.Owner.Status("servo"));
                // Nothing can go behind a Safe that comes late: NOMAD refuses each action until the Safe ends, and keeps none.
                CheckLocked(fixture.Owner, connection, "servo");
                var other = fixture.Owner.ActAsync("other", "safe");
                WaitDirect(connection, 1, "A stalled write of one payload held the Safe of another payload");
                Check(Task.Run(() => PayloadController.HasPendingWork && OutputController.CaptureTarget(fixture.Config) != null)
                    .Wait(10000), "A stalled write blocked the user interface");
            }
            finally { release.Set(); }
            WaitStatus(fixture.Owner, "servo", Sent);
            connection.giveComport = false; Wait(safe); WaitNoWork();
            Check(safe.Result.Contains("Safe accepted"), "The Safe did not end after the link moved again: " + safe.Result);
            Check(Last(connection, 8).Pwm == 1000, "An action from the stall went out after the Safe");
            Act(fixture.Owner, "servo", "activate");
            Check(Last(connection, 8).Pwm == 2000 && !PayloadController.HasPendingWork, "The late Safe did not end before the next action");
        }
    }

    private static void SafeRefusesOtherRequests()
    {
        var fixture = Activated(); var connection = fixture.Connection;
        var target = OutputController.CaptureTarget(fixture.Config);
        using (var entered = new ManualResetEventSlim())
        using (var release = new ManualResetEventSlim())
        {
            connection.OnDirect = command => { entered.Set(); release.Wait(20000); };
            connection.giveComport = true;
            var safe = fixture.Owner.ActAsync("servo", "safe");
            try
            {
                Check(entered.Wait(10000), "No direct Safe entered the busy link");
                // The link becomes free, but the Safe has not ended. No other request can go first.
                connection.giveComport = false;
                Check(target.NativeRequestBusy, "The link looked free during a Safe");
                var gimbal = OutputController.SendGimbalTargetAsync(2, 0, 0, 0, OutputController.Generation, null);
                Check(gimbal.Wait(2000) && gimbal.Result.Outcome == GimbalRequestOutcome.Busy, "A gimbal request was not refused as busy during a Safe");
                foreach (string request in new[] { "command", "read", "write" })
                {
                    bool busy = false;
                    try
                    {
                        if (request == "command") { target.SendAsync(MAVLink.MAV_CMD.DO_SET_SERVO, 9, 2000).GetAwaiter().GetResult(); }
                        else if (request == "read") { target.ReadParameterAsync("SERVO8_TRIM").GetAwaiter().GetResult(); }
                        else { target.WriteParameterAsync("SERVO8_TRIM", 1000, () => true).GetAwaiter().GetResult(); }
                    }
                    catch (OutputController.NativeRequestBusyException) { busy = true; }
                    catch (OutputController.ParameterNotSentException error) { busy = error.Busy; }
                    Check(busy, "A " + request + " request was not refused as busy during a Safe");
                }
                Act(fixture.Owner, "other", "activate");
                Check(connection.Commands.All(command => command.First == 8) && connection.Reads == 0,
                    "A different request went out during a Safe");
            }
            finally { release.Set(); }
            Wait(safe);
            Check(!target.NativeRequestBusy, "The end of the Safe did not give the link back");
            Act(fixture.Owner, "other", "activate");
            Check(Last(connection, 9).Pwm == 2000, "The end of the Safe did not let a different payload move");
        }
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
            try { WaitDirect(connection, 1, "Servo tracking kept the Safe from the link"); }
            finally { release.Set(); }
            Wait(frame);
            Check(frame.Result.Submitted, "The Safe stopped a servo target half way, and tracking ended: " + frame.Result.Message);
            Check(SpinWait.SpinUntil(() => { lock (connection.Commands) { return connection.Commands.Last().First == 8; } }, 5000),
                "The normal Safe did not follow the servo stream");
            int before = connection.Commands.Count;
            for (int next = 3; next < 33; next++)
            {
                var result = Track(next); Wait(result);
                Check(result.Result.Outcome == GimbalRequestOutcome.Busy, "Servo tracking used the link during a Safe");
            }
            Check(connection.Commands.Count == before && !safe.IsCompleted, "Servo tracking sent a command during a Safe");
            held.SetResult(true); Wait(safe);
            Check(safe.Result.Contains("Safe accepted"), "Servo tracking changed the Safe result: " + safe.Result);
            var after = Track(33); Wait(after);
            Check(after.Result.Submitted, "Servo tracking did not go on after the Safe");
        }
    }

    private static void SafeStopsGimbalBetweenAxes()
    {
        var fixture = ServoGimbal(); var connection = fixture.Connection;
        var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        connection.Send = command => command.First == 14 ? held.Task : Task.FromResult(true);
        var gimbal = GimbalController.RequestScreenTargetAsync(5, 0, 5);
        WaitCommands(connection, 2, "First gimbal axis");
        var safe = fixture.Owner.ActAsync("servo", "safe");
        WaitDirect(connection, 1, "A gimbal axis that waits for its ACK held the Safe");
        held.SetResult(true); Wait(gimbal); Wait(safe);
        Check(gimbal.Result.Outcome == GimbalRequestOutcome.Unknown && connection.Commands.All(command => command.First != 15) &&
            safe.Result.Contains("Safe accepted"), "The next gimbal axis went before the Safe: " + gimbal.Result.Message);
    }

    private static void ActivationSentAgainAfterDirectSafe()
    {
        var fixture = Reset(Definition("servo", "ServoToggle", 8)); var connection = fixture.Connection;
        var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        connection.Send = command => command.Second == 2000 ? held.Task : Task.FromResult(true);
        var activation = fixture.Owner.ActAsync("servo", "activate");
        WaitCommands(connection, 1, "Activation without an answer");
        var safe = fixture.Owner.ActAsync("servo", "safe");
        WaitDirect(connection, 1, "The Safe waited for the pending activation");
        // Mission Planner sends the activation again after 2 s without an ACK.
        lock (connection.Commands) { connection.Wire.Add(connection.Commands[0]); }
        Check(!safe.IsCompleted && Last(connection, 8).Pwm == 2000, "The fixture did not send the activation again");
        held.SetResult(true); Wait(activation); Wait(safe);
        Check(!activation.Result.Contains("Command accepted"), "The late activation result hid the Safe status: " + activation.Result);
        Check(Last(connection, 8).Pwm == 1000 && Last(connection, 8).Ack && safe.Result.Contains("Safe accepted") &&
            fixture.Owner.Status("servo").Contains("Safe accepted"), "The payload stayed active after the Safe: " + safe.Result);
        // The payload is known to be off, so a toggle turns it on.
        Act(fixture.Owner, "servo", "toggle");
        Check(Last(connection, 8).Pwm == 2000, "The activation result replaced the state of the accepted Safe");
    }

    private static void SafeRejected()
    {
        var fixture = Activated(); var connection = fixture.Connection;
        connection.Send = command => Task.FromResult(false);
        string result = Act(fixture.Owner, "servo", "safe");
        Check(result.Contains("rejected") && !result.Contains("accepted"), "A rejected Safe did not say so: " + result);
        connection.Send = command => Task.FromResult(true);
        CheckLocked(fixture.Owner, connection, "servo");
        Check(fixture.Owner.Status("servo").Contains("needs an explicit accepted Safe") &&
            fixture.Owner.Unconfirmed("servo")?.Contains("rejected Safe") == true && fixture.Owner.Unconfirmed("other") == null,
            "The refused activation hid the rejected Safe: " + fixture.Owner.Unconfirmed("servo"));
        Check(DirectCount(connection) == 0 && connection.Commands.Count == 2, "A rejected Safe was sent again without a request");
        Check(Act(fixture.Owner, "servo", "safe").Contains("Safe accepted"), "A new Safe did not work after a rejected one");
    }

    private static void SafeAckLost()
    {
        var fixture = Activated(); var connection = fixture.Connection;
        var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        connection.Send = command => held.Task;
        var safe = fixture.Owner.ActAsync("servo", "safe");
        WaitCommands(connection, 2, "Safe without an answer");
        WaitStatus(fixture.Owner, "servo", "Not confirmed yet");
        // A heartbeat before the end of this try does not show that the aircraft can answer now.
        connection.Hear();
        held.SetException(new TimeoutException("Timeout on read"));
        WaitStatus(fixture.Owner, "servo", Unanswered);
        connection.Send = command => Task.FromResult(true);
        WaitDirect(connection, 2, "No direct Safe went out each second after a Safe without an answer");
        CheckLocked(fixture.Owner, connection, "servo");
        Check(!safe.IsCompleted && connection.Commands.Count == 2 && fixture.Owner.Status("servo").Contains(Unanswered),
            "A Safe without an answer ended or used the link before a new heartbeat: " + fixture.Owner.Status("servo"));
        connection.Hear(); Wait(safe);
        Check(safe.Result.Contains("Safe accepted") && connection.Commands.Count == 3 && Last(connection, 8).Ack &&
            fixture.Owner.Unconfirmed("servo") == null, "The Safe did not end after the aircraft came back: " + safe.Result);
        Act(fixture.Owner, "servo", "activate");
        Check(Last(connection, 8).Pwm == 2000, "The accepted Safe did not unlock the payload");
    }

    private const string Unanswered = "servo: Safe not confirmed. NOMAD sends it again until the aircraft answers.";
    // The Safe of the first payload got no answer. NOMAD sends it again.
    private static ((NOMADConfig Config, MissionPlanner.MAVLinkInterface Connection, PayloadController Owner) Fixture, Task<string> Safe)
        SafeWithoutAnswer()
    {
        var fixture = Activated();
        fixture.Connection.Send = command => throw new TimeoutException("Timeout on read");
        var safe = fixture.Owner.ActAsync("servo", "safe");
        WaitStatus(fixture.Owner, "servo", Unanswered);
        return (fixture, safe);
    }
    private static void WithSafeRetry(int milliseconds, Action test)
    {
        int time = PayloadController.SafeRetryMs;
        PayloadController.SafeRetryMs = milliseconds;
        try { test(); }
        finally { PayloadController.SafeRetryMs = time; }
    }

    private static void SafeWithoutHeartbeat() => WithSafeRetry(500, () =>
    {
        var (fixture, safe) = SafeWithoutAnswer(); var connection = fixture.Connection;
        Check(SpinWait.SpinUntil(() => { lock (connection.Commands) { return connection.Commands.Count >= 4; } }, 15000),
            "Without a heartbeat, the normal Safe did not go out again");
        Check(!safe.IsCompleted, "The second Safe without an answer ended the request: " + fixture.Owner.Status("servo"));
        connection.Send = command => Task.FromResult(false); Wait(safe);
        Check(safe.Result.Contains("The aircraft rejected Safe"), "A rejection did not end the Safe: " + safe.Result);
        CheckLocked(fixture.Owner, connection, "servo");
    });

    private static void SafeWithoutAnswerEnds()
    {
        var (fixture, safe) = SafeWithoutAnswer(); var connection = fixture.Connection;
        connection.sysidcurrent = 12; Wait(safe);
        Check(safe.Result.Contains(Changed) && !PayloadController.HasPendingWork, "The Safe went on after a change of the aircraft: " + safe.Result);
        (fixture, safe) = SafeWithoutAnswer(); connection = fixture.Connection;
        OutputController.Shutdown(); PayloadController.Shutdown(); Wait(safe);
        int before = DirectCount(connection);
        Check(!SpinWait.SpinUntil(() => DirectCount(connection) != before, 1500), "The Safe went on after the exit");
    }

    // A normal Safe without an answer keeps the link for 8 s, so the next one waits after each termination request.
    private static void TerminationDuringLostSafe()
    {
        var (fixture, safe) = SafeWithoutAnswer(); var connection = fixture.Connection;
        connection.Send = command => Task.FromResult(true);
        Check(!OutputController.BeginTermination(), "A termination request found a Safe on the link between two tries");
        connection.Hear();
        OutputController.EndTermination();
        int direct = DirectCount(connection);
        WaitDirect(connection, direct + 3, "The direct Safe stopped after a termination request");
        Check(!safe.IsCompleted && connection.Commands.Count == 2,
            "A normal Safe took the link right after a termination request: " + fixture.Owner.Status("servo"));
        WithSafeRetry(100, () => Wait(safe));
        Check(safe.Result.Contains("Safe accepted"), "The termination request stopped the Safe: " + safe.Result);
    }

    private static void OwnResults()
    {
        var fixture = Reset(Definition("servo", "ServoToggle", 8), Definition("lamp", "RelayToggle", 2)); var connection = fixture.Connection;
        Check(fixture.Owner.Unconfirmed("servo") == null && fixture.Owner.Unconfirmed("lamp") == null, "A payload without a command shows a result");
        connection.Send = command => Task.FromResult(command.Kind != MAVLink.MAV_CMD.DO_SET_RELAY);
        Act(fixture.Owner, "lamp", "safe"); Act(fixture.Owner, "servo", "safe");
        Check(fixture.Owner.Unconfirmed("lamp")?.Contains("lamp: The aircraft rejected Safe") == true && fixture.Owner.Unconfirmed("servo") == null,
            "The Safe of a different payload hid the rejected one: " + fixture.Owner.Unconfirmed("lamp"));
        connection.Send = command => throw new TimeoutException("Timeout on read");
        Act(fixture.Owner, "servo", "activate");
        Check(fixture.Owner.Unconfirmed("servo")?.Contains("uncertain") == true && fixture.Owner.Unconfirmed("lamp")?.Contains("rejected") == true,
            "The two payloads do not keep their own results");
        connection.Send = command => Task.FromResult(true);
        Act(fixture.Owner, "lamp", "safe");
        Check(fixture.Owner.Unconfirmed("lamp") == null && fixture.Owner.Unconfirmed("servo") != null, "An accepted Safe ended the wrong result");
    }

    // The aircraft can get a repeat again after a direct Safe. The ACK of that Safe then does not confirm the last one.
    private static void SafeDuringRepeat(bool relay)
    {
        var fixture = relay ? Reset(Definition("pump", "RelayPulse", 1)) : Reset(Definition("winch", "ServoBidirectional", 10, 1500));
        var connection = fixture.Connection; string id = relay ? "pump" : "winch";
        var kind = relay ? MAVLink.MAV_CMD.DO_REPEAT_RELAY : MAVLink.MAV_CMD.DO_REPEAT_SERVO;
        var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        connection.Send = command => command.Kind == kind ? held.Task : Task.FromResult(true);
        var activation = fixture.Owner.ActAsync(id, relay ? "activate" : "positive");
        int before = relay ? 2 : 1;
        WaitCommands(connection, before, "Repeat without an answer");
        var safe = fixture.Owner.ActAsync(id, "safe");
        WaitDirect(connection, 1, "No direct Safe went out between the native retries");
        lock (connection.Commands) { connection.Wire.Add(connection.Commands[before - 1]); }
        held.SetResult(true); Wait(activation);
        Check(SpinWait.SpinUntil(() => safe.IsCompleted || fixture.Owner.Status(id).Contains("ACK can be"), 10000) && !safe.IsCompleted,
            "The ACK of a Safe before the last repeat confirmed the Safe after it: " + fixture.Owner.Status(id));
        Wait(safe);
        var last = Last(connection, relay ? 1 : 10);
        Check(safe.Result.Contains("Safe accepted") && last.Ack && last.Pwm == (relay ? 0 : 1500) && connection.Commands.Count == before + 2,
            "The last command was not a Safe with its own ACK: " + safe.Result);
    }

    private static void SafeBeforeActivation()
    {
        var fixture = Reset(Definition("winch", "ServoBidirectional", 10, 1500)); var connection = fixture.Connection;
        connection.giveComport = true;
        var safe = fixture.Owner.ActAsync("winch", "safe");
        WaitDirect(connection, 1, "No direct Safe went out");
        connection.giveComport = false; Wait(safe);
        // The ACK of this normal Safe is still on its way when the winch moves again.
        Check(Act(fixture.Owner, "winch", "positive").Contains("Command accepted"), "The fixture did not move the winch");
        safe = fixture.Owner.ActAsync("winch", "safe");
        Check(SpinWait.SpinUntil(() => safe.IsCompleted || fixture.Owner.Status("winch").Contains("ACK can be"), 10000) && !safe.IsCompleted,
            "The ACK of a Safe before the activation confirmed the Safe after it: " + fixture.Owner.Status("winch"));
        Wait(safe);
        Check(safe.Result.Contains("Safe accepted"), "The Safe after the activation did not end: " + safe.Result);
    }

    private static void RelayInitializationInDoubt()
    {
        var fixture = Reset(Definition("pump", "RelayPulse", 1), Definition("lamp", "RelayToggle", 2)); var connection = fixture.Connection;
        connection.Send = command => throw new TimeoutException("Timeout on read");
        Act(fixture.Owner, "lamp", "activate");
        connection.Send = command => Task.FromResult(true);
        string result = Act(fixture.Owner, "pump", "activate");
        Check(result.Contains("Relay initialization sent, not confirmed") && result.Contains("Pulse not started") &&
            connection.Commands.All(command => command.Kind == MAVLink.MAV_CMD.DO_SET_RELAY) && connection.Commands.Count == 2,
            "A pulse started after a relay OFF in doubt: " + result);
        CheckLocked(fixture.Owner, connection, "pump");
        Check(fixture.Owner.Unconfirmed("pump")?.Contains("Relay initialization") == true, "The panel does not show the relay OFF in doubt");
        Check(Act(fixture.Owner, "pump", "safe").Contains("Safe accepted") && Act(fixture.Owner, "pump", "activate").Contains("Command accepted"),
            "A Safe did not unlock the pulse: " + fixture.Owner.Status("pump"));
    }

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
        Check(Act(fixture.Owner, "servo", "safe").Contains("Safe accepted") && DirectCount(connection) == 0,
            "A request on the old connection held the normal Safe: " + fixture.Owner.Status("servo"));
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
        Check(!SpinWait.SpinUntil(() => { lock (connection.Commands) { return connection.Commands.Count > 1; } }, 1000),
            "An old button press moved a payload after a long action of the same sample");
    }

    private static void LockAfterNewSettings()
    {
        var fixture = Activated(); var connection = fixture.Connection;
        connection.Send = command => Task.FromResult(false);
        Act(fixture.Owner, "servo", "safe");
        connection.Send = command => Task.FromResult(true);
        // The operator gives the payload a new channel.
        var config = new NOMADConfig { ActuatorDefinitions = new JArray(Definition("servo", "ServoToggle", 10), Definition("other", "ServoToggle", 9)) };
        OutputController.UpdateSettings(config); PayloadController.ApplyProfile(config);
        var owner = PayloadController.Current;
        Check(owner != fixture.Owner, "The fixture did not make a new controller");
        CheckLocked(owner, connection, "servo");
        Check(owner.Unconfirmed("servo")?.Contains("No accepted Safe before the settings changed") == true && owner.Unconfirmed("other") == null,
            "The panel does not show the lock after new settings: " + owner.Unconfirmed("servo"));
        Check(Act(owner, "other", "activate").Contains("Command accepted"), "New settings locked a different payload");
        Check(Act(owner, "servo", "safe").Contains("Safe accepted") && Last(connection, 10).Pwm == 1000 &&
            Act(owner, "servo", "activate").Contains("Command accepted"), "A Safe did not unlock the payload after new settings");
    }

    // A serial write that fails in doCommandAsync throws, and Mission Planner leaves giveComport true.
    private static void SafeWriteFault()
    {
        var fixture = Activated(); var connection = fixture.Connection;
        connection.Send = command => { connection.giveComport = true; throw new TimeoutException("The write timed out."); };
        // Nobody sends an automatic Safe again, so NOMAD does it.
        var safe = fixture.Owner.ActAsync("servo", "safe");
        WaitCommands(connection, 3, "Normal Safe again after a failed write");
        WaitStatus(fixture.Owner, "servo", "write failed. NOMAD tries again each second. The write timed out.");
        Check(!safe.IsCompleted && DirectCount(connection) == 0, "A failed write ended the Safe or left the link busy: " + fixture.Owner.Status("servo"));
        CheckLocked(fixture.Owner, connection, "servo");
        connection.Send = command => Task.FromResult(true);
        Wait(safe);
        Check(safe.Result.Contains("Safe accepted") && !connection.giveComport, "The Safe did not end after the link worked again: " + safe.Result);
        // The link of a different aircraft is not the link of this Safe.
        connection.Send = command => { connection.giveComport = true; throw new TimeoutException("The write timed out."); };
        safe = fixture.Owner.ActAsync("servo", "safe");
        WaitStatus(fixture.Owner, "servo", "write failed");
        connection.sysidcurrent = 12; Wait(safe);
        Check(safe.Result.Contains(Changed) && !PayloadController.HasPendingWork, "A failed Safe did not end with its aircraft: " + safe.Result);
        connection.sysidcurrent = 4; connection.Send = command => Task.FromResult(true);
        // A direct write that fails is tried again.
        connection.OnDirect = command => throw new TimeoutException("The write timed out.");
        connection.giveComport = true;
        safe = fixture.Owner.ActAsync("servo", "safe");
        WaitStatus(fixture.Owner, "servo", "write failed");
        connection.OnDirect = command => { };
        WaitDirect(connection, 1, "The Safe stopped after a failed direct write");
        connection.giveComport = false; Wait(safe);
        Check(safe.Result.Contains("Safe accepted"), "The Safe did not end after the link worked again: " + safe.Result);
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

    private static void SafeEndsOnChange(string change)
    {
        var fixture = Activated(); var connection = fixture.Connection;
        connection.giveComport = true;
        var safe = fixture.Owner.ActAsync("servo", "safe");
        WaitDirect(connection, 1, "No Safe went out before the " + change + " changed");
        if (change == "aircraft") { connection.sysidcurrent = 12; }
        else { connection.BaseStream = new MissionPlanner.TestStream(); }
        connection.giveComport = false; Wait(safe);
        Check(safe.Result.Contains(Changed) && safe.Result.Contains("not confirmed"), "The Safe did not report the change: " + safe.Result);
        Check(connection.Commands.Count == 1 && connection.Direct.All(command => command.System == 4),
            "A Safe went to an aircraft or link that the operator did not mean");
        CheckLocked(fixture.Owner, connection, "servo");
    }

    private static void SafeOnClosedLink()
    {
        var fixture = Activated(); var connection = fixture.Connection;
        var statuses = new List<string>();
        fixture.Owner.Changed += id => { lock (statuses) { statuses.Add(fixture.Owner.Status(id)); } };
        connection.OnDirect = command => connection.BaseStream.IsOpen = false;
        connection.giveComport = true;
        var safe = fixture.Owner.ActAsync("servo", "safe"); Wait(safe);
        lock (statuses) { statuses.Add(safe.Result); }
        Check(DirectCount(connection) == 0 && !statuses.Any(status => status.Contains("Safe sent")),
            "The status said \"sent\" on a closed link: " + string.Join(" | ", statuses));
        Check(safe.Result.Contains(Changed), "The Safe did not report the closed link: " + safe.Result);
    }

    private static void SafeForNewAircraft()
    {
        var fixture = Activated(); var connection = fixture.Connection;
        var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        connection.Send = command => command.System == 4 ? held.Task : Task.FromResult(true);
        var old = fixture.Owner.ActAsync("servo", "safe");
        WaitCommands(connection, 2, "Safe for the first aircraft");
        connection.sysidcurrent = 12;
        var safe = fixture.Owner.ActAsync("servo", "safe");
        WaitDirect(connection, 1, "The Safe for the new aircraft waited for the old aircraft: " + fixture.Owner.Status("servo"));
        Check(connection.Direct[0].System == 12, "The new Safe went to the old aircraft");
        held.SetResult(true); Wait(old); Wait(safe);
        Check(old.Result.Contains(Changed) && safe.Result.Contains("Safe accepted") && fixture.Owner.Status("servo").Contains("Safe accepted"),
            "The end of the old Safe replaced the result of the new one: " + old.Result + " | " + fixture.Owner.Status("servo"));
        Check(Act(fixture.Owner, "servo", "activate").Contains("Command accepted"), "The old Safe locked the payload of the new aircraft");
    }

    private static void SecondSafeDoesNotWaitForFirst()
    {
        var fixture = Activated(); var connection = fixture.Connection;
        Act(fixture.Owner, "other", "activate");
        var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        connection.Send = command => command.First == 8 ? held.Task : Task.FromResult(true);
        var first = fixture.Owner.ActAsync("servo", "safe");
        WaitCommands(connection, 3, "First Safe");
        var second = fixture.Owner.ActAsync("other", "safe");
        WaitDirect(connection, 1, "The second Safe waited for the ACK of the first");
        Check(connection.Direct[0].First == 9 && !first.IsCompleted && !second.IsCompleted, "The wrong payload got the direct Safe");
        held.SetException(new TimeoutException("Timeout on read"));
        WaitStatus(fixture.Owner, "servo", Unanswered);
        Check(!fixture.Owner.Status("other").Contains("until the aircraft answers"), "The second payload shows the result of the first one");
        connection.Send = command => Task.FromResult(true);
        connection.Hear(); Wait(first); Wait(second);
        Check(first.Result.Contains("servo: Safe accepted") && second.Result.Contains("other: Safe accepted") && Last(connection, 9).Ack,
            "The two payloads did not report their own results: " + first.Result + " | " + second.Result);
    }

    private static void TwoSafesOnBusyLink()
    {
        var fixture = Activated(); var connection = fixture.Connection;
        connection.giveComport = true;
        var both = new[] { fixture.Owner.ActAsync("servo", "safe"), fixture.Owner.ActAsync("other", "safe") };
        Check(SpinWait.SpinUntil(() => { lock (connection.Commands) { return connection.Direct.Select(command => command.First).Distinct().Count() == 2; } }, 15000),
            "Two payloads did not both get a Safe on the busy link");
        connection.giveComport = false; Wait(Task.WhenAll(both));
        Check(both.All(safe => safe.Result.Contains("Safe accepted")) && connection.Commands.Count >= 5 && Last(connection, 8).Ack && Last(connection, 9).Ack,
            "Each payload did not get its own normal Safe");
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
        connection.giveComport = true;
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
            Check(DirectCount(connection) > 0 && !late, "The exit retired the output before the Safe went out");
            var pending = fixture.Owner.WaitForPendingAsync();
            OutputController.Shutdown(); PayloadController.Shutdown(); Wait(pending);
            connection.giveComport = false;
            Check(connection.Commands.Count == 1, "The exit sent a normal command after the output retired");
        }
        // A conflict sends a Safe for each of its two payloads, in either order.
        else
        {
            Check(SpinWait.SpinUntil(() => { lock (connection.Commands) { return connection.Direct.Any(command => command.First == 10); } }, 15000),
                "The automatic Safe was lost on the busy link: " + fixture.Owner.Status("winch"));
        }
        Check(connection.Direct[0].Kind == MAVLink.MAV_CMD.DO_SET_SERVO && connection.Direct.Any(command => command.First == 10 && command.Second == 1500),
            "The automatic Safe did not stop the winch");
        if (trigger == "exit") { return; }
        connection.giveComport = false; WaitStatus(fixture.Owner, "winch", "Safe accepted"); WaitNoWork();
        Check(Last(connection, 10).Pwm == 1500 && Last(connection, 10).Ack,
            "No normal Safe followed the automatic Safe: " + fixture.Owner.Status("winch"));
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

    // The panel shows a position in doubt until NOMAD knows that it is not the last command of that output.
    private static void SentTargetEnds()
    {
        var fixture = Streaming(Definition("position", "ServoPosition", 9, 1100));
        Act(fixture.Owner, "position", "position", .5);
        CheckTarget(fixture.Owner, null, "a position in doubt"); CheckSent(fixture.Owner, 1500, "a position in doubt");
        Wait(GimbalController.RequestScreenTargetAsync(1, 0, 1));
        CheckSent(fixture.Owner, 1500, "a gimbal command on other channels");
        fixture.Connection.sysidcurrent = 12;
        CheckSent(fixture.Owner, null, "a change of the aircraft");
        fixture = Streaming(Definition("position", "ServoPosition", 14, 1100));
        Act(fixture.Owner, "position", "position", .5);
        CheckSent(fixture.Owner, 1500, "a position on the channel of the gimbal");
        Wait(GimbalController.RequestScreenTargetAsync(1, 0, 1));
        CheckSent(fixture.Owner, null, "a gimbal command on the same channel");
    }

    private static void TargetAfterActivationTimeout()
    {
        foreach (bool rejected in new[] { false, true })
        {
            var fixture = Positioned();
            fixture.Connection.Send = command => rejected ? Task.FromResult(false) : throw new TimeoutException("Timeout on read");
            Act(fixture.Owner, "position", "position", 1);
            CheckTarget(fixture.Owner, null, rejected ? "a rejected position" : "a position without an answer");
            CheckSent(fixture.Owner, rejected ? (int?)null : 2000, rejected ? "a rejected position" : "a position without an answer");
            fixture.Connection.Send = command => Task.FromResult(true);
            Act(fixture.Owner, "position", "safe");
            CheckTarget(fixture.Owner, 1100, "an accepted Safe");
        }
    }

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

    private static void TargetAfterUncertainSafe()
    {
        foreach (bool rejected in new[] { false, true })
        {
            var fixture = Positioned();
            fixture.Connection.Send = command => rejected ? Task.FromResult(false) : throw new TimeoutException("Timeout on read");
            var safe = fixture.Owner.ActAsync("position", "safe");
            WaitStatus(fixture.Owner, "position", rejected ? "rejected Safe" : "until the aircraft answers");
            CheckTarget(fixture.Owner, null, rejected ? "a rejected Safe" : "a Safe without an answer");
            if (rejected) { continue; }
            fixture.Connection.Send = command => Task.FromResult(true); fixture.Connection.Hear(); Wait(safe);
            CheckTarget(fixture.Owner, 1100, "an accepted Safe after one without an answer");
        }
    }

    private static void TargetDuringDirectSafe()
    {
        var fixture = Positioned(); var connection = fixture.Connection;
        var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        connection.Send = command => command.Second == 2000 ? held.Task : Task.FromResult(true);
        var activation = fixture.Owner.ActAsync("position", "position", 1);
        WaitCommands(connection, 2, "Position without an answer");
        connection.giveComport = true;
        var safe = fixture.Owner.ActAsync("position", "safe");
        WaitDirect(connection, 1, "No direct Safe went out");
        CheckTarget(fixture.Owner, null, "a direct Safe without an ACK");
        // The ACK of the activation comes after the direct Safe. It does not tell which of the two the aircraft did last.
        held.SetResult(true); Wait(activation);
        CheckTarget(fixture.Owner, null, "an activation that ended during a Safe");
        CheckSent(fixture.Owner, null, "an activation that ended during a Safe");
        connection.giveComport = false; Wait(safe);
        CheckTarget(fixture.Owner, 1100, "an accepted Safe");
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
            connection.giveComport = busy;
            Buttons(service, new[] { true, true, false, false, false, false }, false);
            if (busy)
            {
                WaitDirect(connection, 4, "The Safe of the mixed press did not go out");
                connection.giveComport = false;
                WaitStatus(fixture.Owner, "first", "Safe accepted");
                WaitNoWork();
                Check(connection.Commands.All(command => command.First == 8), "An old button press moved a payload after a long busy time");
            }
            else { WaitCommands(connection, 2, "Activation from the same press as a Safe"); }
        }
    }

    // Mission Planner matches an ACK by command only. The first normal Safe is lost here, and the ACK of a different
    // command answers it. Only the answer to a Safe with no such command in the 2 s before it can count.
    private static void CheckAckNotCounted(PayloadController owner, MissionPlanner.MAVLinkInterface connection, Task<string> safe,
        Stopwatch lastOther, string other)
    {
        Check(SpinWait.SpinUntil(() => safe.IsCompleted || owner.Status("servo").Contains("ACK can be"), 5000),
            "The late ACK of " + other + " did not show: " + owner.Status("servo"));
        Check(!safe.IsCompleted && owner.Status("servo").Contains(Sent),
            "The late ACK of " + other + " ended the Safe: " + owner.Status("servo"));
        Check(owner.TargetPwm("servo") == null, "The late ACK of " + other + " left the old target");
        CheckLocked(owner, connection, "servo");
        Wait(safe);
        // Mission Planner measures 2000 ms with a different clock.
        Check(safe.Result.Contains("Safe accepted") && lastOther.ElapsedMilliseconds >= 1950,
            "The next Safe came " + lastOther.ElapsedMilliseconds + " ms after " + other + ": " + safe.Result);
        Check(Last(connection, 8).Pwm == 1000 && Last(connection, 8).Ack, "The last command was not a Safe with ACK");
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
        Check(result.Contains("Safe accepted") && connection.Commands.Count == before + 1 && DirectCount(connection) == 0,
            "The first ACK on a quiet link did not count: " + connection.Commands.Count + " commands, " + result);
    }

    private static void LateAckOfGimbal()
    {
        var fixture = ServoGimbal(); var connection = fixture.Connection;
        Wait(Track(0)); Wait(Track(1));
        var stream = Stopwatch.StartNew();
        Check(!connection.Commands.Last().Ack, "The fixture did not start the servo stream");
        int before = connection.Commands.Count;
        var safe = fixture.Owner.ActAsync("servo", "safe");
        CheckAckNotCounted(fixture.Owner, connection, safe, stream, "the gimbal stream");
        Check(connection.Commands.Count == before + 2, "The Safe was not sent exactly two times");
        // A rejection of a gimbal command is not a rejection of the Safe.
        Act(fixture.Owner, "servo", "activate"); Wait(Track(2)); stream.Restart();
        int answers = 0;
        connection.Send = command => Task.FromResult(command.First != 8 || ++answers > 1);
        safe = fixture.Owner.ActAsync("servo", "safe");
        CheckAckNotCounted(fixture.Owner, connection, safe, stream, "a rejected gimbal command");
    }

    private static void LateAckOfOtherPayload()
    {
        var fixture = Activated(); var connection = fixture.Connection;
        Act(fixture.Owner, "other", "activate");
        var first = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        int sent = 0;
        // Each Safe of the first payload is lost.
        connection.Send = command => command.First != 8 ? Task.FromResult(true) :
            ++sent == 1 ? first.Task : throw new TimeoutException("Timeout on read");
        var lost = fixture.Owner.ActAsync("servo", "safe");
        WaitCommands(connection, 3, "First Safe");
        var other = fixture.Owner.ActAsync("other", "safe");
        WaitDirect(connection, 1, "The second Safe did not go out directly");
        // The aircraft answers the direct Safe of the second payload.
        first.SetResult(true);
        WaitStatus(fixture.Owner, "servo", Unanswered);
        Check(sent == 2 && !lost.IsCompleted, "The ACK of a different payload confirmed a lost Safe: " + fixture.Owner.Status("servo"));
        CheckLocked(fixture.Owner, connection, "servo");
        connection.Send = command => Task.FromResult(true); connection.Hear();
        Wait(lost); Wait(other);
        Check(lost.Result.Contains("Safe accepted") && other.Result.Contains("Safe accepted"),
            "The lost Safe held the Safe of the other payload: " + lost.Result + " | " + other.Result);
    }

    // The ACK of the same Safe tells the same, if NOMAD wrote that Safe after the end of the last activation.
    private static void AckOfSameSafe()
    {
        var fixture = Activated(); var connection = fixture.Connection;
        connection.giveComport = true;
        var safe = fixture.Owner.ActAsync("servo", "safe");
        WaitDirect(connection, 1, "No direct Safe went out");
        WaitStatus(fixture.Owner, "servo", Sent);
        connection.giveComport = false; Wait(safe);
        Check(safe.Result.Contains("Safe accepted") && connection.Commands.Count == 2,
            "The ACK of the same Safe did not count: " + connection.Commands.Count + " commands, " + safe.Result);
    }

    // The gimbal stream of the old link must not put the first command on a new link in doubt.
    private static void NoLateAckOnNewLink()
    {
        var fixture = Streaming(Definition("position", "ServoPosition", 9, 1100)); var connection = fixture.Connection;
        Check(Act(fixture.Owner, "position", "position", .5).Contains("sent, not confirmed"), "The stream did not put the ACK in doubt");
        var old = connection.BaseStream; connection.BaseStream = new MissionPlanner.TestStream();
        Check(Act(fixture.Owner, "position", "position", .5) == "Command accepted.",
            "An ACK on the new link was in doubt: " + fixture.Owner.Status("position"));
        CheckTarget(fixture.Owner, 1500, "a position on a new link");
        connection.BaseStream = old;
        Check(Act(fixture.Owner, "position", "position", .5).Contains("sent, not confirmed"),
            "The old link forgot the ACK that can still come: " + fixture.Owner.Status("position"));
    }

    private static void LateAckOfRetriedCommand()
    {
        foreach (bool timeout in new[] { false, true })
        {
            var fixture = Activated(); var connection = fixture.Connection;
            // Mission Planner sends the command again after 2 s, or it gets no answer.
            connection.Send = async command =>
            {
                if (timeout) { throw new TimeoutException("Timeout on read"); }
                await Task.Delay(2100); return true;
            };
            Act(fixture.Owner, "other", "activate");
            var retried = Stopwatch.StartNew();
            connection.Send = command => Task.FromResult(true);
            var safe = fixture.Owner.ActAsync("servo", "safe");
            CheckAckNotCounted(fixture.Owner, connection, safe, retried, timeout ? "a command without an answer" : "a retried command");
        }
    }

    private static void TwoSafesOnFreeLink()
    {
        var fixture = Activated(); var connection = fixture.Connection;
        Act(fixture.Owner, "other", "activate");
        // Each answer takes 200 ms, so each payload finds the link busy with the other Safe.
        connection.Send = async command => { await Task.Delay(200); return true; };
        var both = new[] { fixture.Owner.ActAsync("servo", "safe"), fixture.Owner.ActAsync("other", "safe") };
        Wait(Task.WhenAll(both));
        Check(both.All(safe => safe.Result.Contains("Safe accepted")), "Two Safes held each other: " + both[0].Result + " | " + both[1].Result);
        Check(DirectCount(connection) <= 2 && connection.Commands.Count <= 8, "Two Safes put the ACK of each other in doubt again and again");
    }

    private static void TerminationBeforeSafe(bool rejected)
    {
        var fixture = Activated(); var connection = fixture.Connection;
        Act(fixture.Owner, "other", "activate");
        var target = OutputController.CaptureTarget(fixture.Config);
        var answers = new Queue<TaskCompletionSource<bool>>();
        connection.Send = command =>
        {
            if (command.Kind == MAVLink.MAV_CMD.DO_SET_MODE) { return Task.FromResult(true); }
            var answer = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
            lock (answers) { answers.Enqueue(answer); }
            return answer.Task;
        };
        void Answer()
        {
            TaskCompletionSource<bool> answer; lock (answers) { answer = answers.Dequeue(); }
            if (rejected) { answer.SetResult(false); } else { answer.SetException(new TimeoutException("Timeout on read")); }
        }
        var first = fixture.Owner.ActAsync("servo", "safe");
        WaitCommands(connection, 3, "First Safe");
        var second = fixture.Owner.ActAsync("other", "safe");
        WaitDirect(connection, 1, "The second Safe did not go out directly");
        Check(OutputController.BeginTermination(), "A termination request did not see the Safe that uses the link");
        var waits = OutputController.WaitForRequestAsync();
        Check(!waits.IsCompleted, "A termination request did not wait for the Safe that uses the link");
        Answer();
        Check(waits.Wait(5000) && waits.Result, "The end of the first Safe did not let the termination request go on");
        // Ten polls of both Safes while the link is free.
        Check(!SpinWait.SpinUntil(() => { lock (connection.Commands) { return connection.Commands.Count > 3; } }, 500),
            "A Safe took the free link before a termination request that waits");
        Check(target.SendAsync(MAVLink.MAV_CMD.DO_SET_MODE, 1, 29, first: true).Wait(10000) &&
            connection.Commands[3].Kind == MAVLink.MAV_CMD.DO_SET_MODE, "The termination request did not go out first");
        OutputController.EndTermination();
        WaitCommands(connection, 5, "Safe after the termination request");
        connection.Send = command => Task.FromResult(true);
        Answer();
        WithSafeRetry(100, () => { Wait(first); Wait(second); });
    }

    private static void TerminationRefused()
    {
        var fixture = Activated(); var connection = fixture.Connection;
        Act(fixture.Owner, "other", "activate");
        var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        connection.Send = command => command.First == 8 ? held.Task : Task.FromResult(true);
        var first = fixture.Owner.ActAsync("servo", "safe");
        WaitCommands(connection, 3, "First Safe");
        var second = fixture.Owner.ActAsync("other", "safe");
        WaitDirect(connection, 1, "The second Safe did not go out directly");
        Check(OutputController.BeginTermination(), "A termination request did not see the Safe that uses the link");
        var watch = Stopwatch.StartNew();
        var waits = OutputController.WaitForRequestAsync();
        Check(waits.Wait(15000) && !waits.Result && watch.ElapsedMilliseconds >= 1950,
            "The wait for a Safe without an answer did not end after its limit: " + watch.ElapsedMilliseconds + " ms");
        WaitDirect(connection, 2, "The wait of a termination request stopped the direct Safe");
        OutputController.EndTermination();
        connection.Send = command => Task.FromResult(true);
        held.SetException(new TimeoutException("Timeout on read"));
        WithSafeRetry(100, () => { Wait(first); Wait(second); });
        Check(first.Result.Contains("Safe accepted") && second.Result.Contains("Safe accepted"),
            "The refused termination changed the Safes: " + first.Result + " | " + second.Result);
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

    private static void TerminationBeforeActivation()
    {
        var fixture = Activated(); int before = fixture.Connection.Commands.Count;
        var target = OutputController.CaptureTarget(fixture.Config);
        bool started = false, seen = false;
        // The termination comes between the reservation of the link and the write.
        var activation = fixture.Owner.ActAsync("other", "activate", inputStillCurrent: () =>
        {
            if (!started && target.LinkBusy) { started = true; seen = OutputController.BeginTermination(); }
            return true;
        });
        Wait(activation); OutputController.EndTermination();
        Check(seen && fixture.Connection.Commands.Count == before && activation.Result.Contains("busy"),
            "An activation went before the termination: " + seen + ", " + activation.Result);
        Check(Act(fixture.Owner, "other", "activate").Contains("Command accepted"), "The termination locked the payload");
    }

    private static void ActivationInDoubt(bool stream)
    {
        var fixture = ServoGimbal(); var connection = fixture.Connection;
        var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        if (stream) { Wait(Track(0)); Wait(Track(1)); held.SetResult(true); }
        int before = connection.Commands.Count;
        connection.Send = command => command.First == 9 && command.Second == 2000 ? held.Task : Task.FromResult(true);
        var activation = fixture.Owner.ActAsync("other", "activate");
        WaitCommands(connection, before + 1, "Activation without an answer");
        if (!stream)
        {
            var safe = fixture.Owner.ActAsync("servo", "safe");
            WaitDirect(connection, 1, "No direct Safe went out during the activation");
            held.SetResult(true); Wait(safe);
        }
        Wait(activation);
        Check(activation.Result.Contains("sent, not confirmed") && activation.Result.Contains("use Safe") &&
            fixture.Owner.TargetPwm("other") == null, "The ACK of a different command confirmed a lost activation: " + activation.Result);
        CheckLocked(fixture.Owner, connection, "other");
        Check(Act(fixture.Owner, "other", "safe").Contains("Safe accepted") &&
            Act(fixture.Owner, "other", "activate").Contains("Command accepted"), "A Safe did not unlock the payload after an ACK in doubt");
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
                Check(fixture.Owner.Status("position").Contains("sent, not confirmed") && !fixture.Owner.Status("position").Contains("Safe"),
                    "The status of a position whose ACK is in doubt: " + fixture.Owner.Status("position"));
                CheckTarget(fixture.Owner, null, "a position whose ACK is in doubt");
                CheckSent(fixture.Owner, (int)Last(connection, 9).Pwm, "a position whose ACK is in doubt");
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
    private static void LostPositionLocks()
    {
        var fixture = Streaming(Definition("position", "ServoPosition", 9, 1100)); var connection = fixture.Connection;
        connection.Send = command => command.First == 9 ? Task.FromException<bool>(new TimeoutException("Timeout on read - doCommand")) :
            Task.FromResult(true);
        Check(Act(fixture.Owner, "position", "position", .5).Contains("use Safe"), "A lost position did not ask for a Safe");
        connection.Send = null;
        int before = connection.Commands.Count;
        Act(fixture.Owner, "position", "position", .6);
        Check(connection.Commands.Count == before, "A position went out after a lost one, before an accepted Safe");
    }

    private static void HazardousPositionInDoubt()
    {
        var fixture = Streaming(Definition("position", "ServoPosition", 9, 1100, confirmations: 2)); var connection = fixture.Connection;
        Act(fixture.Owner, "position", "position", .5);
        string status = Act(fixture.Owner, "position", "position", .5);
        Check(status.Contains("sent, not confirmed") && status.Contains("use Safe") && Last(connection, 9).Pwm == 1500,
            "The hazardous position was not sent and in doubt: " + status);
        int before = connection.Commands.Count;
        Act(fixture.Owner, "position", "position", .6); Act(fixture.Owner, "position", "position", .6);
        Check(connection.Commands.Count == before, "A hazardous payload moved again before an accepted Safe");
    }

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
            return connection.Direct.Count + " direct;" +
                string.Concat(connection.Commands.Select(command => " " + command.First + "=" + command.Second));
        }
    }

    // The switch moves from one end to the other between two samples, so NOMAD never sees its center.
    private static void SwitchToSafe(string source, bool centered)
    {
        var (fixture, move) = Switch("first:activate", "first:safe", source); var connection = fixture.Connection;
        if (centered) { move(0); } else { Act(fixture.Owner, "first", "activate"); }
        move(1);
        Check(Traffic(connection) == "0 direct; 8=2000", "The fixture did not activate the payload one time: " + Traffic(connection));
        for (int sample = 0; sample < 3; sample++) { move(-1); }
        Check(Traffic(connection) == "0 direct; 8=2000 8=1000", "The move to Safe did not send one Safe: " + Traffic(connection));
        Check(!fixture.Owner.UnsentSafe("first"), "The panel says that NOMAD did not send a Safe that it sent");
        move(1);
        Check(Traffic(connection) == "0 direct; 8=2000 8=1000", "The switch activated the payload without its center: " + Traffic(connection));
        move(0); move(1);
        Check(Traffic(connection) == "0 direct; 8=2000 8=1000 8=2000", "The switch did not work after its center: " + Traffic(connection));
    }

    private static void SwitchToOtherSafe()
    {
        var (fixture, move) = Switch("first:activate", "second:safe"); var connection = fixture.Connection;
        Act(fixture.Owner, "second", "activate");
        move(0); move(1); move(-1); move(-1);
        Check(Traffic(connection) == "0 direct; 9=2000 8=2000 9=1000", "Not one Safe for the second payload only: " + Traffic(connection));
    }

    // A start must not move a payload that the operator did not touch, but the operator must see that no Safe went out.
    private static void SwitchStartsAtSafe()
    {
        var (fixture, move) = Switch("first:activate", "first:safe"); var connection = fixture.Connection;
        Act(fixture.Owner, "first", "activate");
        int changes = 0; fixture.Owner.UnsentSafeChanged += id => changes++;
        move(-1); move(-1);
        Check(Traffic(connection) == "0 direct; 8=2000", "A switch that did not move sent a command: " + Traffic(connection));
        Check(fixture.Owner.UnsentSafe("first") && !fixture.Owner.UnsentSafe("second") && changes == 1,
            "The operator does not see that the switch is at Safe and sent nothing");
        move(0);
        Check(!fixture.Owner.UnsentSafe("first"), "The text stayed after the switch left Safe");
        move(-1);
        Check(Traffic(connection) == "0 direct; 8=2000 8=1000" && !fixture.Owner.UnsentSafe("first"),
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
        Check(Traffic(connection) == "0 direct; 8=2000 8=1000", "The loss of the switch did not send one Safe: " + Traffic(connection));
        // The move to Safe is a new request.
        move(-1);
        Check(Traffic(connection) == "0 direct; 8=2000 8=1000 8=1000", "The move during the loss did not send one Safe: " + Traffic(connection));
        // The switch stays at Safe. It sent its Safe, so its loss sends no other one.
        Act(fixture.Owner, "first", "activate");
        move(null); move(-1);
        Check(Traffic(connection) == "0 direct; 8=2000 8=1000 8=1000 8=2000", "The switch did not move, but it sent a command: " + Traffic(connection));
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
        Check(Traffic(connection) == "0 direct; 8=1000", "Two held buttons did not send one Safe: " + Traffic(connection));
        Act(fixture.Owner, "first", "activate");
        Move(0, true); Move(0, true);
        Check(Traffic(connection) == "0 direct; 8=1000 8=2000 8=1000", "The switch did not send one Safe in the conflict: " + Traffic(connection));
    }

    private static void SwitchToSafeWithoutAircraft()
    {
        var (fixture, move) = Switch("first:safe", "second:safe");
        move(0); fixture.Connection.ReadOnly = true;
        move(1);
        Check(fixture.Owner.UnsentSafe("first") && !fixture.Owner.UnsentSafe("second"), "The operator does not see that the first Safe was not sent");
        move(-1);
        Check(!fixture.Owner.UnsentSafe("first") && fixture.Owner.UnsentSafe("second"), "The operator does not see that the second Safe was not sent");
        Check(Traffic(fixture.Connection) == "0 direct;", "A read-only link got a command: " + Traffic(fixture.Connection));
    }

    // Only the panel moved the payload. The axis never left its center.
    private static void CenteredAxisLost(bool settings)
    {
        var fixture = Reset(Definition("position", "ServoPosition", 9, 1100)); var connection = fixture.Connection;
        MapPosition(fixture.Config);
        var service = new NomadJoystickService(fixture.Config);
        Act(fixture.Owner, "position", "position", 1);
        Position(service, true, 0); Position(service, true, 0);
        Check(Traffic(connection) == "0 direct; 9=2000", "The centered axis moved the payload: " + Traffic(connection));
        if (settings) { service.Stop(); } else { Position(service, false, 0); }
        Wait(fixture.Owner.WaitForPendingAsync(10000));
        Check(Traffic(connection) == "0 direct; 9=2000 9=1100", "The end of the axis did not send one Safe: " + Traffic(connection));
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

    private static void DirectSafesAfterDoubt()
    {
        var fixture = Activated(); var connection = fixture.Connection;
        connection.giveComport = true;
        var safe = fixture.Owner.ActAsync("servo", "safe");
        WaitDirect(connection, 1, "No direct Safe went out");
        // The servo stream keeps each ACK in doubt all the time. A Safe that waits for the end of the doubt never goes out.
        var late = typeof(OutputController).GetMethod("ExpectLateAck", BindingFlags.Static | BindingFlags.NonPublic);
        void Stream() => late.Invoke(null, new object[] { connection.BaseStream, MAVLink.MAV_CMD.DO_SET_SERVO, 14f, 1500f, 0L });
        Stream();
        connection.giveComport = false;
        WaitStatus(fixture.Owner, "servo", "ACK can be");
        connection.giveComport = true;
        int before = DirectCount(connection);
        Check(SpinWait.SpinUntil(() =>
        {
            Stream(); Thread.Sleep(10);
            return DirectCount(connection) >= before + 2;
        }, 15000), "After an ACK in doubt, no direct Safe went out on the busy link");
        connection.giveComport = false; Wait(safe);
        Check(safe.Result.Contains("Safe accepted"), "The Safe did not end on the free link: " + safe.Result);
    }

    private static void TargetDuringNormalSafe()
    {
        var fixture = Positioned(); var connection = fixture.Connection;
        var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        connection.Send = command => held.Task;
        var safe = fixture.Owner.ActAsync("position", "safe");
        WaitCommands(connection, 2, "Safe without an answer");
        CheckTarget(fixture.Owner, null, "a normal Safe that waits for its ACK");
        held.SetResult(true); Wait(safe);
        CheckTarget(fixture.Owner, 1100, "an accepted Safe");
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
    private static void ExitKeepsLinkOpen(bool busy)
    {
        var fixture = Reset(Definition("light", "ServoToggle", 8)); Map(fixture.Config, "light:activate");
        var connection = fixture.Connection;
        var service = new NomadJoystickService(fixture.Config);
        Buttons(service, new bool[6]); Buttons(service, new[] { true, false, false, false, false, false });
        long written = 0;
        var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        connection.OnDirect = command => Interlocked.Exchange(ref written, Stopwatch.GetTimestamp());
        connection.Send = command => { Interlocked.Exchange(ref written, Stopwatch.GetTimestamp()); return held.Task; };
        connection.giveComport = busy;
        Exit(service);
        double open = (Stopwatch.GetTimestamp() - Interlocked.Read(ref written)) * 1000.0 / Stopwatch.Frequency;
        OutputController.Shutdown(); PayloadController.Shutdown();
        held.TrySetResult(true); Wait(fixture.Owner.WaitForPendingAsync());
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
