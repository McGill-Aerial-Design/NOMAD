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

// A payload Safe goes out at once, also on a busy link, and only a new report of its output confirms it.
internal static partial class PayloadTests
{
    private const string Sent = "Safe sent, not confirmed", Changed = "Aircraft, link or settings changed";
    private static readonly (string Name, Action Run)[] SafeCases =
    {
        ("busy link without an answer", SafeOnBusyLink),
        ("stalled write", SafeWriteStalls),
        ("no other request waits", SafeHoldsNoOtherRequest),
        ("three payloads", ThreeSafes),
        ("activation of a servo stops at its Safe", () => ActivationStopsAtSafe("servo")),
        ("activation of a relay stops at its Safe", () => ActivationStopsAtSafe("lamp")),
        ("relay pulse stops at its Safe", () => ActivationStopsAtSafe("pump")),
        ("servo repeat stops at its Safe", () => ActivationStopsAtSafe("winch")),
        ("activation that waits for the write lock during its Safe", ActivationNeverFollowsSafe),
        ("writes of each command without an answer", WritesWithoutAnswer),
        ("termination goes before the payload commands", TerminationGoesFirst),
        ("termination before an activation that starts", TerminationBeforeActivation),
        ("termination before the other gimbal axes", TerminationBeforeGimbal),
        ("ACKs confirm nothing", AcksConfirmNothing),
        ("reports before the Safe on a slow uplink", ReportsBeforeSafe),
        ("old report that comes late", OldReportComesLate),
        ("clock of the autopilot", ClockOfAutopilot),
        ("autopilot starts again during a Safe", AutopilotRestarts),
        ("report during a pulse", ReportDuringPulse),
        ("safety switch", SafetySwitch),
        ("different command to the output of a Safe", OtherCommandDuringSafe),
        ("tracking on the channel of a Safe without a gimbal angle", SafeRetiresTracking),
        ("hazardous payload before its first Safe", HazardousNeedsSafe),
        ("relay without reports", RelayWithoutReports),
        ("Safe after a long outage", SafeAfterOutage),
        ("different command during an activation", OtherCommandDuringActivation),
        ("activation with a slow parameter read", ActivationAfterSlowRead),
        ("position without a report before an aircraft change", PositionBeforeAircraftChange),
        ("axis and switch at Safe at the start", ConflictAtStart),
        ("axis during the Safe of a different payload", AxisDuringOtherSafe),
        ("pulse of a relay that is ON", PulseStartsWithOff),
        ("pulse that leaves its relay ON", PulseLeavesRelayOn),
        ("result of each payload until its confirmed Safe", OwnResults),
        ("lock of each aircraft after a Safe without an answer", () => LockOfEachAircraft("safe")),
        ("lock of each aircraft after an activation without an answer", () => LockOfEachAircraft("activation")),
        ("lock after new settings", LockAfterNewSettings),
        ("request without an answer on a different connection", RequestOnOtherConnection),
        ("age of each action of one sample", EachActionIsNotLate),
        ("activation on a link that takes no data", ActivationOnStalledLink),
        ("write fault", SafeWriteFault),
        ("route change", SafeGoesOnOverRouteChange),
        ("different connection during a stalled write", SafeOnOtherConnection),
        ("aircraft change", () => SafeEndsOnChange("aircraft")),
        ("link change", () => SafeEndsOnChange("stream")),
        ("link closed", () => SafeEndsOnChange("close")),
        ("link closed during the write", () => SafeEndsOnChange("write")),
        ("plugin exit", () => SafeEndsOnChange("exit")),
        ("input lost", () => AutomaticSafeOnBusyLink("lost")),
        ("conflict", () => AutomaticSafeOnBusyLink("conflict")),
        ("release", () => AutomaticSafeOnBusyLink("release")),
        ("Settings opens", () => AutomaticSafeOnBusyLink("settings")),
        ("exit", () => WithLongExit(() => AutomaticSafeOnBusyLink("exit"))),
        ("exit with a stalled write", ExitWithStalledWrite),
        ("exit with a latched payload", ExitKeepsLatchedPayload),
        ("target after a command that was not sent", TargetAfterUnsentCommand),
        ("target during a Safe", TargetDuringSafe),
        ("axis positions during the gimbal stream", AxisDuringServoStream),
        ("positions without an ACK", PositionsWithoutAck),
        ("lost last position", LostPosition),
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
        ("centered axis after a lost input", () => CenteredAxisKeepsSafe("lost")),
        ("centered axis after Settings", () => CenteredAxisKeepsSafe("settings")),
        ("centered axis after a failed tick", () => CenteredAxisKeepsSafe("fault")),
        ("lost axis that stayed at its center", () => CenteredAxisLost(false)),
        ("Settings with an axis that stayed at its center", () => CenteredAxisLost(true)),
        ("centered axis at the start", () => CenteredAxisKeepsSafe("start")),
        ("write fault in each native request", FaultFreesLink),
        ("tick during the exit", TickDuringExit),
        ("exit keeps the link open after a Safe", () => WithLongExit(ExitKeepsLinkOpen, 3000)),
    };

    private static void SafeTests()
    {
        // Each case has its own fixture, so one run shows all failures.
        var failures = new List<string>();
        foreach (var item in SafeCases)
        {
            // The timed action of the case before holds the shared repeat slot for its hold time.
            try { EndPayloads(); WaitNoWork(); item.Run(); }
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
        // The Safe itself can go out again in this time.
        int Active() => Count(connection, command => IsRepeat(command) || command.Second == 2000 || command.Second == 1);
        int before = Active();
        Act(owner, id, "activate");
        Check(Active() == before, "An activation went out before a confirmed Safe");
    }

    private static MissionPlanner.NativeCommand Last(MissionPlanner.MAVLinkInterface connection, int channel)
    { lock (connection.Commands) { return connection.Wire.Last(command => command.First == channel); } }

    private struct NativeSafe { internal float Pwm; internal bool Ack; }

    private static (NOMADConfig Config, MissionPlanner.MAVLinkInterface Connection, PayloadController Owner) Activated()
    {
        var fixture = Reset(Definition("servo", "ServoToggle", 8), Definition("other", "ServoToggle", 9));
        Check(Act(fixture.Owner, "servo", "activate").Contains("Command confirmed"), "The fixture did not activate its payload");
        return fixture;
    }

    // Lost: the aircraft does not get the servo and relay commands. Cut: it gets nothing, and nothing comes from it.
    private static readonly Func<MissionPlanner.NativeCommand, Task<bool>> Lost = command => MissionPlanner.MAVLinkInterface.Lost,
        Accept = command => Task.FromResult(true);
    private static void Cut(MissionPlanner.MAVLinkInterface connection) { connection.Silent = true; connection.Send = Lost; }
    private static void Restore(MissionPlanner.MAVLinkInterface connection) { connection.Send = Accept; connection.Silent = false; }
    private const string Unanswered = "servo: Safe sent, not confirmed. NOMAD sends it again until the aircraft reports servo output 8.";
    // NOMAD writes a command again after writeMs, and a command without a confirmation ends after limitMs.
    private static void WithTimes(int writeMs, int limitMs, Action test)
    {
        int write = OutputController.WriteMs, limit = OutputController.LimitMs;
        OutputController.WriteMs = writeMs; OutputController.LimitMs = limitMs;
        try { test(); }
        finally { OutputController.WriteMs = write; OutputController.LimitMs = limit; }
    }
    private static int Count(MissionPlanner.MAVLinkInterface connection, Func<MissionPlanner.NativeCommand, bool> kind)
    { lock (connection.Commands) { return connection.Commands.Count(kind); } }

    private static int Count(MissionPlanner.MAVLinkInterface connection, int channel, float value) =>
        Count(connection, command => command.First == channel && command.Second == value);

    private static void WaitCount(MissionPlanner.MAVLinkInterface connection, int channel, float value, string diagnostic) =>
        Check(SpinWait.SpinUntil(() => Count(connection, channel, value) > 0, 10000), diagnostic);

    // The reports of the outputs that the aircraft sends by itself.
    private static void Report(MissionPlanner.MAVLinkInterface connection, bool relay, int times)
    { for (int report = 0; report < times; report++) { connection.Report(relay); Thread.Sleep(20); } }
    private static bool IsRepeat(MissionPlanner.NativeCommand command) =>
        command.Kind == MAVLink.MAV_CMD.DO_REPEAT_RELAY || command.Kind == MAVLink.MAV_CMD.DO_REPEAT_SERVO;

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
        connection.giveComport = true; Cut(connection);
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
        Restore(connection); Wait(safe);
        Check(safe.Result == "servo: Safe confirmed: servo output 8 reports 1000 µs." && connection.giveComport &&
            !PayloadController.HasPendingWork, "The report on the busy link did not end the Safe: " + safe.Result);
        connection.giveComport = false;
        Act(fixture.Owner, "servo", "activate");
        Check(Last(connection, 8).Second == 2000, "The confirmed Safe did not unlock the payload");
    }

    // A stalled write holds the write lock of Mission Planner, so nothing goes out. The user interface goes on.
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
                Check(Task.Run(() => { other = fixture.Owner.ActAsync("other", "safe"); }).Wait(10000) && Task.Run(() =>
                    PayloadController.HasPendingWork && OutputController.CaptureTarget(fixture.Config) != null).Wait(10000),
                    "A stalled write blocked the user interface");
            }
            finally { release.Set(); }
            Wait(safe); Wait(other); WaitNoWork();
            Check(safe.Result.Contains("Safe confirmed") && other.Result.Contains("Safe confirmed"),
                "The Safes did not end after the link moved again: " + safe.Result);
        }
    }

    // A Safe without an answer holds no other request, and only its own payload waits.
    private static void SafeHoldsNoOtherRequest()
    {
        var fixture = ServoGimbal(); var connection = fixture.Connection;
        connection.Send = command => command.First == 8 ? MissionPlanner.MAVLinkInterface.Lost : Task.FromResult(true);
        var target = OutputController.CaptureTarget(fixture.Config);
        var safe = fixture.Owner.ActAsync("servo", "safe");
        WaitStatus(fixture.Owner, "servo", Sent);
        Check(!target.NativeRequestBusy, "A Safe without an answer holds the link");
        Check(target.ReadParameterAsync("SERVO8_TRIM").Wait(5000) && connection.Reads == 1, "A parameter read did not go out during a Safe");
        connection.Write = () => Task.FromResult(true);
        Check(target.WriteParameterAsync("SERVO8_TRIM", 1000, () => true).Wait(5000), "A parameter write did not go out during a Safe");
        var gimbal = Track(1); Wait(gimbal);
        Check(gimbal.Result.Submitted, "The servo gimbal waits for the Safe of a different channel: " + gimbal.Result.Message);
        CheckLocked(fixture.Owner, connection, "servo");
        Check(Act(fixture.Owner, "other", "activate").Contains("Command confirmed"), "The Safe of one payload held the activation of another one");
        Check(!safe.IsCompleted, "The ACK or report of a different output ended the Safe: " + fixture.Owner.Status("servo"));
        connection.Send = Accept; Wait(safe);
        Check(safe.Result.Contains("Safe confirmed"), "The Safe did not end: " + safe.Result);
    }

    // Each payload goes on by itself. The first frame of one Safe is lost, and the aircraft refuses the command of another one.
    private static void ThreeSafes()
    {
        var fixture = Reset(Definition("servo", "ServoToggle", 8), Definition("other", "ServoToggle", 9), Definition("lamp", "RelayToggle", 2));
        var connection = fixture.Connection; var ids = new[] { "servo", "other", "lamp" };
        foreach (string id in ids) { Act(fixture.Owner, id, "activate"); }
        connection.Send = command => command.First == 8 && Count(connection, 8, 1000) == 1 ? MissionPlanner.MAVLinkInterface.Lost :
            Task.FromResult(command.First != 9);
        var safes = ids.Select(id => fixture.Owner.ActAsync(id, "safe")).ToArray();
        WaitDirect(connection, 6, "Not each payload got a Safe");
        Check(connection.Direct.Skip(3).Take(3).Select(command => command.First).Distinct().Count() == 3,
            "A payload waited for the Safe of a different one: " + Traffic(connection));
        Wait(Task.WhenAll(safes[0], safes[2]));
        Check(safes[0].Result.Contains("Safe confirmed") && safes[2].Result == "lamp: Safe confirmed: relay 2 reports OFF.",
            "A lost frame or the refusal of a different payload changed a Safe: " + safes[0].Result + " | " + safes[2].Result);
        Check(!safes[1].IsCompleted, "The ACK of a different payload ended a refused Safe");
        WaitStatus(fixture.Owner, "other", "The aircraft refused a command of this type.");
        connection.Send = Accept; Wait(safes[1]);
        Check(safes[1].Result.Contains("Safe confirmed"), "The refused Safe did not go on: " + safes[1].Result);
    }

    // The Safe ends the repeats of its activation, and nobody sends the activation after it.
    private static void ActivationStopsAtSafe(string id) => WithTimes(200, 8000, () =>
    {
        var fixture = Reset(Definition("servo", "ServoToggle", 8), Definition("lamp", "RelayToggle", 2),
            Definition("pump", "RelayPulse", 1), Definition("winch", "ServoBidirectional", 10, 1500));
        var connection = fixture.Connection;
        bool Active(MissionPlanner.NativeCommand command) => IsRepeat(command) || command.Second == 2000 ||
            (command.First == 2 && command.Second == 1);
        connection.Send = command => Active(command) ? MissionPlanner.MAVLinkInterface.Lost : Task.FromResult(true);
        int writes = id == "pump" || id == "winch" ? 1 : 2;
        var activation = fixture.Owner.ActAsync(id, id == "winch" ? "positive" : "activate");
        Check(SpinWait.SpinUntil(() => Count(connection, Active) == writes, 5000), "The activation did not go out");
        var safe = fixture.Owner.ActAsync(id, "safe");
        Wait(activation); Wait(safe);
        Check(safe.Result.Contains("Safe confirmed") && fixture.Owner.Status(id).Contains("Safe confirmed") && fixture.Owner.Unconfirmed(id) == null,
            "The activation result hid the confirmed Safe: " + fixture.Owner.Status(id));
        int sent = Count(connection, Active);
        Check(!SpinWait.SpinUntil(() => Count(connection, Active) != sent, 700) && !Active(connection.Commands.Last()),
            "NOMAD sent the activation again after the Safe");
        Check(!PayloadController.HasPendingWork, "NOMAD stayed busy after the Safe");
        connection.Send = Accept;
        // The payload is known to be off, so a toggle turns it on.
        string next = Act(fixture.Owner, id, id == "winch" ? "positive" : id == "pump" ? "activate" : "toggle");
        Check(next.Contains(writes == 1 ? "Command accepted" : "Command confirmed"), "The confirmed Safe did not unlock the payload: " + next);
    });

    // The activation has its last input check behind it and waits for the write of a different thread. The Safe comes in this time.
    private static void ActivationNeverFollowsSafe()
    {
        foreach (string id in new[] { "servo", "winch" })
        {
            var fixture = Reset(Definition("servo", "ServoToggle", 8), Definition("winch", "ServoBidirectional", 10, 1500));
            var connection = fixture.Connection; Task<string> activation, safe;
            var last = new ManualResetEventSlim(); int checks = 0;
            Monitor.Enter(connection.writelock);
            try
            {
                activation = fixture.Owner.ActAsync(id, id == "winch" ? "positive" : "activate",
                    inputStillCurrent: () => { if (Interlocked.Increment(ref checks) == 2) { last.Set(); } return true; });
                Check(last.Wait(5000), "The activation did not come to its write");
                Thread.Sleep(50);
                safe = fixture.Owner.ActAsync(id, "safe");
                Thread.Sleep(50);
            }
            finally { Monitor.Exit(connection.writelock); }
            Wait(activation); Wait(safe);
            Check(connection.Commands.All(command => !IsRepeat(command) && command.Second != 2000),
                "The activation went out after the request of its Safe: " + Traffic(connection));
            Check(safe.Result.Contains("Safe confirmed"), "The Safe did not end: " + safe.Result);
        }
    }

    // A servo or relay value goes out 4 times: a second frame changes nothing. A second pulse could move the payload again.
    private static void WritesWithoutAnswer() => WithTimes(200, 2400, () =>
    {
        // Silent: no report comes. The two last pulses get reports of the output at Safe, but no ACK.
        foreach (var (id, silent) in new[] { ("servo", false), ("lamp", false), ("winch", true), ("pump", true), ("winch", false), ("pump", false) })
        {
            var fixture = Reset(Definition("servo", "ServoToggle", 8), Definition("lamp", "RelayToggle", 2),
                Definition("winch", "ServoBidirectional", 10, 1500), Definition("pump", "RelayPulse", 1));
            var connection = fixture.Connection; bool pulse = id == "winch" || id == "pump";
            connection.At()[false, 10] = 1500; connection.Silent = silent;
            // The aircraft gets only the OFF before the relay pulse.
            connection.Send = command => id == "pump" && command.Kind == MAVLink.MAV_CMD.DO_SET_RELAY ? Task.FromResult(true) :
                MissionPlanner.MAVLinkInterface.Lost;
            string result = Act(fixture.Owner, id, id == "winch" ? "positive" : "activate");
            int Writes() => Count(connection, command => IsRepeat(command) == pulse);
            int sent = Writes();
            Check(sent == (pulse ? 1 : 4) && !connection.giveComport, "The " + id + " went out " + sent + " times without an answer");
            Check(result.Contains("sent, not confirmed") && result.Contains("use Safe"), "The status of a lost command: " + result);
            connection.Silent = false;
            CheckLocked(fixture.Owner, connection, id);
            Check(!SpinWait.SpinUntil(() => Writes() != sent, 500), "The " + id + " went out again after its end");
            connection.Send = Accept;
            Check(Act(fixture.Owner, id, "safe").Contains("Safe confirmed"), "The Safe after a lost command did not end");
        }
    });

    // From OK to the end of the first write of a termination, no payload frame goes out.
    private static void TerminationGoesFirst() => WithTimes(200, 8000, () =>
    {
        var fixture = Activated(); var connection = fixture.Connection;
        connection.Send = Lost;
        var activation = fixture.Owner.ActAsync("other", "activate");
        WaitCount(connection, 9, 2000, "The activation did not go out");
        TerminationController.FirstFrameWaits = true;
        // A write that started before can still end.
        Thread.Sleep(50);
        int frames = DirectCount(connection), requests = Volatile.Read(ref connection.Requests);
        var safe = fixture.Owner.ActAsync("servo", "safe");
        Check(!SpinWait.SpinUntil(() => DirectCount(connection) != frames || Volatile.Read(ref connection.Requests) != requests, 700),
            "A payload frame went out before the termination: " + Traffic(connection));
        Check(fixture.Owner.Status("servo").Contains("Nothing sent yet"), "The status claimed a Safe: " + fixture.Owner.Status("servo"));
        connection.Send = Accept; TerminationController.FirstFrameWaits = false;
        Wait(safe); Wait(activation);
        Check(safe.Result.Contains("Safe confirmed") && activation.Result.Contains("Command confirmed"),
            "The payload commands did not go on after the termination: " + safe.Result + " | " + activation.Result);
    });

    // The termination comes between the click and the write.
    private static void TerminationBeforeActivation()
    {
        var fixture = Activated(); int before = fixture.Connection.Commands.Count, checks = 0;
        var activation = fixture.Owner.ActAsync("other", "activate", inputStillCurrent: () =>
        {
            if (++checks == 2) { TerminationController.FirstFrameWaits = true; }
            return true;
        });
        Wait(activation); TerminationController.FirstFrameWaits = false;
        Check(checks == 2 && fixture.Connection.Commands.Count == before && activation.Result.Contains("busy"),
            "An activation went before the termination: " + checks + ", " + activation.Result);
        Check(Act(fixture.Owner, "other", "activate").Contains("Command confirmed"), "The termination locked the payload");
    }

    private static void TerminationBeforeGimbal()
    {
        var fixture = ServoGimbal(); var connection = fixture.Connection;
        var held = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        connection.Send = command => command.First == 14 ? held.Task : Task.FromResult(true);
        var gimbal = GimbalController.RequestScreenTargetAsync(5, 0, 5);
        WaitCommands(connection, 2, "First gimbal axis");
        TerminationController.FirstFrameWaits = true;
        try { held.SetResult(true); Wait(gimbal); }
        finally { TerminationController.FirstFrameWaits = false; }
        Check(gimbal.Result.Outcome == GimbalRequestOutcome.Unknown && connection.Commands.All(command => command.First != 15),
            "The next gimbal axis went before the termination: " + gimbal.Result.Message);
    }

    // The Safe is lost. No number of ACKs of its command type can confirm it, and a refusal does not end it.
    private static void AcksConfirmNothing()
    {
        var fixture = Activated(); var connection = fixture.Connection;
        connection.Send = Lost;
        var safe = fixture.Owner.ActAsync("servo", "safe");
        WaitStatus(fixture.Owner, "servo", Sent);
        for (int ack = 0; ack < 20; ack++)
        { connection.Acknowledge(MAVLink.MAV_CMD.DO_SET_SERVO, ack % 2 == 0 ? MAVLink.MAV_RESULT.ACCEPTED : MAVLink.MAV_RESULT.DENIED); }
        WaitDirect(connection, 4, "The Safe stopped after an ACK");
        Check(!safe.IsCompleted, "An ACK ended a lost Safe: " + fixture.Owner.Status("servo"));
        WaitStatus(fixture.Owner, "servo", "Servo output 8 reports 2000 µs, not 1000 µs.");
        CheckLocked(fixture.Owner, connection, "servo");
        connection.Send = Accept; Wait(safe);
        Check(safe.Result.Contains("Safe confirmed"), "The Safe did not end: " + safe.Result);
    }

    // The activation is still on its way, and the Safe behind it is lost. Until then, the aircraft reports the Safe value.
    private static void ReportsBeforeSafe()
    {
        var fixture = Reset(Definition("servo", "ServoToggle", 8), Definition("lamp", "RelayToggle", 2));
        foreach (bool relay in new[] { false, true })
        {
            string id = relay ? "lamp" : "servo"; int active = relay ? 1 : 2000, channel = relay ? 2 : 8;
            var connection = fixture.Connection; connection.Send = Accept;
            Act(fixture.Owner, id, "safe");
            connection.Delay();
            var activation = fixture.Owner.ActAsync(id, "activate");
            WaitCount(connection, channel, active, "The activation did not go out");
            // After the end of its write.
            lock (connection.writelock) { connection.Send = Lost; }
            var safe = fixture.Owner.ActAsync(id, "safe"); Wait(activation);
            WaitStatus(fixture.Owner, id, Sent);
            Report(connection, relay, 10);
            Check(!safe.IsCompleted, "A report from before the Safe confirmed it, but the activation comes after it: " + fixture.Owner.Status(id));
            connection.Deliver(); Report(connection, relay, 3);
            Check(connection.At()[relay, channel] == active && !safe.IsCompleted, "The late activation did not show: " + fixture.Owner.Status(id));
            connection.Send = Accept; Wait(safe);
            Check(safe.Result.Contains("Safe confirmed") && connection.At()[relay, channel] == (relay ? 0 : 1000), "The Safe did not end: " + safe.Result);
        }
    }

    // The time of a report counts, not the moment at which it comes.
    private static void OldReportComesLate()
    {
        var fixture = Activated(); var connection = fixture.Connection;
        connection.Send = Lost;
        var safe = fixture.Owner.ActAsync("servo", "safe");
        WaitStatus(fixture.Owner, "servo", Sent);
        Thread.Sleep(100);
        var aircraft = connection.At();
        lock (connection.writelock)
        {
            // The output was at 1000 before, and the aircraft made this report then.
            aircraft[false, 8] = 1000; connection.Report(false, ageMs: 5000); aircraft[false, 8] = 2000;
        }
        Check(!SpinWait.SpinUntil(() => safe.IsCompleted, 300), "An old report that came late confirmed a lost Safe: " + fixture.Owner.Status("servo"));
        connection.Send = Accept; Wait(safe);
        Check(safe.Result.Contains("Safe confirmed"), "The Safe did not end: " + safe.Result);
    }

    private static void ClockOfAutopilot()
    {
        const long second = 1000000000;
        // The microseconds of SERVO_OUTPUT_RAW start again after 4294.967296 s, the milliseconds of RELAY_STATUS 1000 times later.
        const long wrap = 4294967296000;
        foreach (var item in new[] { (Unit: 1000, Boot: 100 * second), (Unit: 1000, Boot: wrap - second), (Unit: 1000000, Boot: 100 * second),
            (Unit: 1000000, Boot: 1000 * wrap - second) })
        {
            var time = new AircraftTime(); var request = time.Request();
            bool Newer(long boot) => time.IsNewer(unchecked((uint)(boot / item.Unit)), item.Unit, 200);
            Check(!time.Known && !Newer(item.Boot + second), "A report counted before an answer");
            time.Read(new MAVLink.mavlink_timesync_t { tc1 = item.Boot, ts1 = request.ts1 + 1 });
            Check(!time.Known, "The answer to a different station counted");
            time.Read(new MAVLink.mavlink_timesync_t { tc1 = item.Boot, ts1 = request.ts1 });
            Check(time.Known && Newer(item.Boot + second / 5) && Newer(item.Boot + 10 * second), "A newer report did not count at " + item.Boot);
            Check(!Newer(item.Boot + second / 5 - second / 100) && !Newer(item.Boot - second) && !Newer(item.Boot - 60 * second) &&
                !Newer(item.Boot + 1800 * second), "An old report counted at " + item.Boot);
            // A Safe can go on for hours. A later answer replaces the first one.
            request = time.Request();
            time.Read(new MAVLink.mavlink_timesync_t { tc1 = item.Boot + 3600 * second, ts1 = request.ts1 });
            Check(Newer(item.Boot + 3601 * second) && !Newer(item.Boot + second), "A later answer did not replace the first one");
            time.Restart();
            Check(!Newer(item.Boot + 3601 * second), "An answer from before the restart counted");
        }
        var numbers = Enumerable.Range(0, 1000).Select(number => new AircraftTime().Request().ts1).ToArray();
        Check(numbers.Distinct().Count() == numbers.Length, "Two requests have the same number");
    }

    private static void AutopilotRestarts() => WithTimes(200, 60000, () =>
    {
        var fixture = Activated(); var connection = fixture.Connection;
        connection.Send = Lost;
        var safe = fixture.Owner.ActAsync("servo", "safe");
        WaitStatus(fixture.Owner, "servo", "Servo output 8 reports 2000 µs");
        // The clock starts again at 2 s. The Safe must not wait until the new clock comes to the old time.
        connection.At().BootNs += 2000000000 - connection.At().NowNs;
        connection.Send = Accept; Wait(safe);
        Check(safe.Result.Contains("Safe confirmed"), "A Safe did not end after a restart of the autopilot: " + safe.Result);
    });

    // The relay was ON before the pulse, so it is OFF only during the pulse. The Safe is lost.
    private static void ReportDuringPulse()
    {
        var pump = Definition("pump", "RelayPulse", 1); pump["pulse_ms"] = 1500;
        var fixture = Reset(pump); var connection = fixture.Connection;
        connection.At()[true, 1] = 1;
        connection.Send = Lost;
        var safe = fixture.Owner.ActAsync("pump", "safe");
        WaitDirect(connection, 1, "The Safe did not go out");
        connection.At().Repeat(true, 1, 1, .8);
        Report(connection, true, 20);
        Check(!safe.IsCompleted, "The OFF time of a pulse confirmed a lost Safe: " + fixture.Owner.Status("pump"));
        connection.Send = Accept; Wait(safe);
        Check(safe.Result.Contains("Safe confirmed") && connection.At()[true, 1] == 0, "The Safe did not end: " + safe.Result);
    }

    // The aircraft accepts each command, but the output has no pulses.
    private static void SafetySwitch() => WithTimes(200, 1200, () =>
    {
        foreach (bool hides in new[] { false, true })
        {
            var fixture = Reset(Definition("servo", "ServoToggle", 8)); var connection = fixture.Connection; var aircraft = connection.At();
            aircraft.SwitchOn = true; aircraft.SwitchHidesValue = hides;
            string result = Act(fixture.Owner, "servo", "safe");
            Check(result == "servo: Safe sent. The safety switch is on, so servo output 8 possibly has no pulses. " +
                "Release the switch, then use Safe. Check payload." && DirectCount(connection) > 1 &&
                !PayloadController.HasPendingWork, "The Safe with the safety switch on: " + result);
            CheckLocked(fixture.Owner, connection, "servo");
            Check(fixture.Owner.Unconfirmed("servo")?.Contains("safety switch") == true, "The panel does not show the cause: " +
                fixture.Owner.Unconfirmed("servo"));
            aircraft.SwitchOn = false;
            Check(Act(fixture.Owner, "servo", "safe").Contains("Safe confirmed") && fixture.Owner.Unconfirmed("servo") == null,
                "The Safe with the safety switch off did not unlock the payload");
        }
    });

    // Mission Planner moves the output after the Safe, on a slow uplink. A report from between the two must not confirm the Safe.
    private static void OtherCommandDuringSafe()
    {
        int margin = OutputCheck.MarginMs; OutputCheck.MarginMs = 300;
        try
        {
            var fixture = Activated(); var connection = fixture.Connection;
            var safe = fixture.Owner.ActAsync("servo", "safe");
            WaitCount(connection, 8, 1000, "The Safe did not go out");
            Thread.Sleep(50);
            connection.Delay();
            Wait(connection.doCommandAsync(4, 2, MAVLink.MAV_CMD.DO_SET_SERVO, 8, 1700, 0, 0, 0, 0, 0, false));
            Report(connection, false, 25);
            Check(!safe.IsCompleted, "A report from before the other command confirmed the Safe");
            Check(Count(connection, 8, 1000) == 2, "The Safe did not go out again at once after the other command: " + Traffic(connection));
            connection.Deliver(); Wait(safe);
            Check(safe.Result.Contains("Safe confirmed") && connection.At()[false, 8] == 1000, "The other command won against the Safe: " +
                connection.At()[false, 8]);
        }
        finally { OutputCheck.MarginMs = margin; }
    }

    // The gimbal has no angle for the Safe PWM of the payload on its channel.
    private static void SafeRetiresTracking()
    {
        var fixture = Reset(Definition("position", "ServoPosition", 14, 1000)); var connection = fixture.Connection;
        fixture.Config.SelectedGimbalAxes = new[] { new ServoGimbalAxis { Axis = "Pitch", Channel = 14, MinimumPwm = 1200, MaximumPwm = 1800 } };
        GimbalController.ApplyProfile(fixture.Config); GimbalController.ClaimTracking();
        long manual = GimbalController.ManualRevision;
        Task<GimbalRequestResult> Frame(float angle) => GimbalController.RequestTrackingTargetAsync(angle, 0, OutputController.Generation,
            manual, () => true);
        var frame = Frame(1); Wait(frame);
        Check(frame.Result.Submitted && Last(connection, 14).Second != 1000, "The fixture did not track: " + frame.Result.Message);
        Check(Act(fixture.Owner, "position", "safe").Contains("Safe confirmed"), "The Safe did not end");
        int before = connection.Commands.Count;
        frame = Frame(2); Wait(frame);
        Check(!frame.Result.Submitted && connection.Commands.Count == before && Last(connection, 14).Second == 1000,
            "Tracking moved the payload off its Safe: " + frame.Result.Message);
    }

    // The aircraft must report the output before the first activation. This is one time for each connection.
    private static void HazardousNeedsSafe()
    {
        var release = Definition("release", "ServoToggle", 8, confirmations: 2);
        var fixture = Reset(release); var connection = fixture.Connection;
        void Refused(string moment)
        {
            connection.Commands.Clear();
            string text = "";
            for (int click = 0; click < 2; click++) { text = Act(fixture.Owner, "release", "activate"); }
            Check(connection.Commands.Count == 0 && text == "Send Safe first: no Safe is confirmed on this connection. " +
                "Safe moves servo output 8 to 1000 µs, also if the payload is active now.", "Activation " + moment + ": " + text);
        }
        void Works(string moment)
        {
            // Two presses in the double-click time are one confirmation.
            Check(Act(fixture.Owner, "release", "activate").Contains("Confirmation 1 of 2"), "First press " + moment + ": " + fixture.Owner.Status("release"));
            Thread.Sleep(System.Windows.Forms.SystemInformation.DoubleClickTime + 20);
            Check(Act(fixture.Owner, "release", "activate").Contains("Command confirmed"), "Activation " + moment + ": " + fixture.Owner.Status("release"));
        }
        Refused("before the first Safe");
        Act(fixture.Owner, "release", "safe"); Works("after the Safe");
        var config = new NOMADConfig { ActuatorDefinitions = new JArray(release.DeepClone()) };
        OutputController.UpdateSettings(config); PayloadController.ApplyProfile(config); Works("after settings that keep the outputs");
        connection.sysidcurrent = 12; Refused("on a different aircraft");
        connection.sysidcurrent = 4; Refused("after the selection of the first aircraft");
        Act(fixture.Owner, "release", "safe"); Works("after the next Safe");
        connection.BaseStream = new MissionPlanner.TestStream(); Refused("on a new connection");
    }

    private static void RelayWithoutReports() => WithTimes(200, 1200, () =>
    {
        const string text = "The aircraft does not report relay 1. ArduPilot 4.5 or later with RELAY_STATUS and a RELAY2_FUNCTION are necessary.";
        var fixture = Reset(Definition("pump", "RelayPulse", 1, confirmations: 2)); var connection = fixture.Connection;
        connection.At().Present = null;
        string result = Act(fixture.Owner, "pump", "safe");
        Check(result == "pump: Safe sent. " + text + " Check payload." && Count(connection, 1, 0) > 3, "The Safe without reports: " + result);
        Check(connection.Requests == 3, "NOMAD asked " + connection.Requests + " times for an unknown message");
        CheckLocked(fixture.Owner, connection, "pump");
        // A payload that is not hazardous goes on without reports.
        fixture = Reset(Definition("pump", "RelayPulse", 1), Definition("lamp", "RelayToggle", 2)); connection = fixture.Connection;
        connection.At().Present = 1 << 3;
        string on = "", pulse = "";
        var watch = Stopwatch.StartNew();
        // It does not wait for the 8 s limit, because it holds all payloads.
        WithTimes(200, 8000, () => { on = Act(fixture.Owner, "lamp", "activate"); pulse = Act(fixture.Owner, "pump", "activate"); });
        Check(watch.ElapsedMilliseconds < 6000, "Two commands without reports took " + watch.ElapsedMilliseconds + " ms");
        string off = Act(fixture.Owner, "lamp", "toggle");
        Check(on.StartsWith("Command sent. The aircraft does not report relay 2.") && off.Contains("Safe sent. The aircraft does not report relay 2.") &&
            pulse == "Command sent. " + text && Last(connection, 2).Second == 0 && Count(connection, IsRepeat) == 1,
            "A relay that is not hazardous: " + on + " | " + off + " | " + pulse);
    });

    // The time without a link does not count: after it, the aircraft must first have the time to do the Safe and to report.
    private static void SafeAfterOutage() => WithTimes(200, 2000, () =>
    {
        foreach (bool relay in new[] { false, true })
        {
            var fixture = Reset(Definition("servo", relay ? "RelayPulse" : "ServoToggle", 8, confirmations: 2)); var connection = fixture.Connection;
            connection.At()[relay, 8] = relay ? 1 : 2000;
            Cut(connection);
            var safe = fixture.Owner.ActAsync("servo", "safe");
            Thread.Sleep(2600);
            // The time requests arrive again, but not the Safe. The relay has no report until now.
            if (relay) { connection.At().Present = null; }
            connection.Silent = false;
            Thread.Sleep(400);
            Check(!safe.IsCompleted, "The Safe ended at the first answer after an outage: " + fixture.Owner.Status("servo"));
            connection.At().Present = 0xFFFF; connection.Send = Accept;
            for (int report = 0; report < 100 && !safe.IsCompleted; report++) { Report(connection, relay, 1); }
            Wait(safe);
            Check(safe.Result.Contains("Safe confirmed") && connection.At()[relay, 8] == (relay ? 0 : 1000), "The Safe after an outage: " + safe.Result);
            // The outage starts after the aircraft told its old value, or answered without the relay.
            connection.At()[relay, 8] = relay ? 1 : 2000; connection.Send = Lost;
            if (relay) { connection.At().Present = null; }
            int asked = Volatile.Read(ref connection.Requests);
            safe = fixture.Owner.ActAsync("servo", "safe");
            // NOMAD asks for the report of a relay after the answer to its time request.
            if (relay) { Check(SpinWait.SpinUntil(() => Volatile.Read(ref connection.Requests) >= asked + 2, 10000), "No report request"); }
            else { WaitStatus(fixture.Owner, "servo", "reports 2000 µs, not 1000 µs"); }
            Cut(connection); Thread.Sleep(2600);
            Check(!safe.IsCompleted, "The Safe ended during an outage: " + fixture.Owner.Status("servo"));
            connection.At().Present = 0xFFFF; Restore(connection);
            for (int report = 0; report < 100 && !safe.IsCompleted; report++) { Report(connection, relay, 1); }
            Wait(safe); Check(safe.Result.Contains("Safe confirmed"), "The Safe after the second outage: " + safe.Result);
        }
    });

    // The aircraft does not report the activation, and the operator uses the servo page of Mission Planner.
    private static void OtherCommandDuringActivation() => WithTimes(500, 8000, () =>
    {
        foreach (string id in new[] { "servo", "lamp" })
        {
            var fixture = Reset(Definition("servo", "ServoToggle", 8), Definition("lamp", "RelayToggle", 2)); var connection = fixture.Connection;
            int channel = id == "servo" ? 8 : 2, on = id == "servo" ? 2000 : 1;
            connection.Send = Lost;
            var activation = fixture.Owner.ActAsync(id, "activate");
            WaitCount(connection, channel, on, "The activation did not go out");
            Wait(connection.doCommandAsync(4, 2, id == "servo" ? MAVLink.MAV_CMD.DO_SET_SERVO : MAVLink.MAV_CMD.DO_SET_RELAY, channel,
                id == "servo" ? 1000 : 0, 0, 0, 0, 0, 0, false));
            // A write that started before can still end.
            Thread.Sleep(50); int sent = Count(connection, channel, on);
            Wait(activation);
            Check(Count(connection, channel, on) == sent && activation.Result.Contains("sent a newer command to"),
                "The activation went out again after a different command: " + Traffic(connection) + ", " + activation.Result);
            connection.Send = Accept; CheckLocked(fixture.Owner, connection, id);
        }
    });

    // The link stalls during the read of the trim. The payload must not move so long after the click.
    private static void ActivationAfterSlowRead()
    {
        var fixture = Reset(Definition("winch", "ServoBidirectional", 10, 1500)); var connection = fixture.Connection;
        connection.Trim = async () => { await Task.Delay(2600); return 1500f; };
        string result = Act(fixture.Owner, "winch", "positive");
        Check(connection.Commands.Count == 0 && result.Contains("no new command was sent") && fixture.Owner.Unconfirmed("winch") == null,
            "An old activation went out after a slow parameter read: " + result);
        connection.Trim = () => Task.FromResult(1500f);
        Check(Act(fixture.Owner, "winch", "positive").Contains("Command accepted"), "The payload did not work after a slow read");
    }

    private static void PositionBeforeAircraftChange()
    {
        var fixture = Reset(Definition("position", "ServoPosition", 9, 1100)); var connection = fixture.Connection;
        connection.Send = Lost;
        Act(fixture.Owner, "position", "position", .5);
        connection.sysidcurrent = 12;
        Check(fixture.Owner.Unconfirmed("position") == null, "The other aircraft has a lock");
        connection.sysidcurrent = 4;
        Check(SpinWait.SpinUntil(() => fixture.Owner.Unconfirmed("position")?.Contains("use Safe") == true, 10000),
            "A position without a report did not lock its payload after a change of the aircraft: " + fixture.Owner.Status("position"));
        connection.Send = Accept;
        Check(Act(fixture.Owner, "position", "safe").Contains("Safe confirmed") && fixture.Owner.Unconfirmed("position") == null,
            "The Safe did not unlock the payload");
        // A position that does not go out does not end the confirmation of the one before. A Safe of the other aircraft tells
        // nothing about this one.
        connection.Send = Lost;
        Act(fixture.Owner, "position", "position", .5);
        connection.giveComport = true;
        Check(Act(fixture.Owner, "position", "position", .6).Contains("no activation sent"), "The busy link did not refuse the position");
        connection.giveComport = false; connection.Send = Accept;
        connection.sysidcurrent = 12;
        Check(Act(fixture.Owner, "position", "safe").Contains("Safe confirmed"), "The Safe of the other aircraft");
        connection.sysidcurrent = 4;
        Check(SpinWait.SpinUntil(() => fixture.Owner.Unconfirmed("position")?.Contains("use Safe") == true, 10000),
            "A refused position or the Safe of a different aircraft hid the position without a report");
        // The result can come after the change of the aircraft, and it then names its own aircraft.
        Act(fixture.Owner, "position", "safe"); connection.Send = Lost;
        var safe = fixture.Owner.ActAsync("position", "safe");
        WaitStatus(fixture.Owner, "position", Sent);
        connection.sysidcurrent = 12; Wait(safe);
        Check(safe.Result.StartsWith("Aircraft 4: position: ") && safe.Result.Contains(Changed), "The result of the first aircraft: " + safe.Result);
    }

    private static Dictionary<string, MissionPlanner.Joystick.IMyJoystickState> AxisAndButton(float axis, bool button) =>
        new Dictionary<string, MissionPlanner.Joystick.IMyJoystickState>
        { ["test"] = new Sample { Raw = (int)Math.Round((axis + 1) * 32767.5), Buttons = new[] { button } } };

    // Two controls of one payload are in conflict at the start, and nobody moved them.
    private static void ConflictAtStart()
    {
        var fixture = Reset(Definition("position", "ServoPosition", 9, 1100)); var connection = fixture.Connection;
        MapPosition(fixture.Config);
        var axis = fixture.Config.Inputs[0]; Map(fixture.Config, "position:safe"); fixture.Config.Inputs.Add(axis);
        var service = new NomadJoystickService(fixture.Config);
        Act(fixture.Owner, "position", "position", .7);
        void Move(float value, bool button) => Poll(service, AxisAndButton(value, button));
        for (int tick = 0; tick < 3; tick++) { Move(0, true); }
        Check(Count(connection, 9, 1100) == 0 && fixture.Owner.UnsentSafe("position"), "Controls that nobody moved sent a Safe: " + Traffic(connection));
        service.Stop(); Move(.6f, true); Move(.62f, true);
        Check(Count(connection, 9, 1100) == 0, "Controls that nobody moved sent a Safe after Settings: " + Traffic(connection));
        // A movement on the same side of the center is also a movement.
        Move(.9f, true); Wait(fixture.Owner.WaitForPendingAsync(10000)); Move(.9f, true);
        Check(Count(connection, 9, 1100) == 1, "A movement in a conflict did not send one Safe: " + Traffic(connection));
        Move(0, false); Move(.6f, false);
        Check(Last(connection, 9).Second > 1700, "The axis did not work after the conflict: " + Traffic(connection));
        Move(.6f, true); Wait(fixture.Owner.WaitForPendingAsync(10000));
        Check(Last(connection, 9).Second == 1100, "A new conflict sent no Safe: " + Traffic(connection));
    }

    // The Safe of one payload does not hold the axis of a different one. A busy link holds it, but not for ever.
    private static void AxisDuringOtherSafe()
    {
        var fixture = Reset(Definition("servo", "ServoToggle", 8), Definition("position", "ServoPosition", 9, 1100));
        var connection = fixture.Connection;
        connection.Send = command => command.First == 8 ? MissionPlanner.MAVLinkInterface.Lost : Task.FromResult(true);
        MapPosition(fixture.Config);
        var service = new NomadJoystickService(fixture.Config);
        void Move(float value) => Poll(service, AxisAndButton(value, false), false);
        int Positions() => Count(connection, command => command.First == 9);
        var safe = fixture.Owner.ActAsync("servo", "safe");
        WaitCount(connection, 8, 1000, "The Safe did not go out");
        Move(0); Move(.6f);
        Check(SpinWait.SpinUntil(() => Positions() == 1, 5000) && !safe.IsCompleted, "The Safe of a different payload held the axis: " + Traffic(connection));
        Check(SpinWait.SpinUntil(() => !PayloadController.ActivationInProgress, 5000), "The position did not end");
        connection.giveComport = true;
        var clock = Stopwatch.StartNew();
        while (clock.ElapsedMilliseconds < 2300) { Move(.2f); Thread.Sleep(50); }
        connection.giveComport = false;
        for (int tick = 0; tick < 3; tick++) { Move(.2f); Thread.Sleep(50); }
        Check(Positions() == 1 && fixture.Owner.Status("position").Contains("The axis does nothing until"),
            "A movement went out a long time after it: " + Traffic(connection) + ", " + fixture.Owner.Status("position"));
        // The payload is still at the position from before, so the center goes out.
        Move(0);
        Check(SpinWait.SpinUntil(() => Positions() == 2 && Last(connection, 9).Second == 1500, 5000), "The center did not go out: " + Traffic(connection));
        Check(SpinWait.SpinUntil(() => !PayloadController.ActivationInProgress, 5000), "The center did not end");
        Move(.2f);
        Check(SpinWait.SpinUntil(() => Positions() == 3, 5000), "The axis did not work after its center: " + Traffic(connection));
        Check(SpinWait.SpinUntil(() => !PayloadController.ActivationInProgress, 5000), "The position did not end");
        // The write waits for a stalled link, longer than NOMAD waits for one write.
        void Stall(float value)
        {
            Monitor.Enter(connection.writelock);
            try
            {
                clock.Restart();
                while (clock.ElapsedMilliseconds < 2600) { Move(value); Thread.Sleep(50); }
            }
            finally { Monitor.Exit(connection.writelock); }
        }
        Stall(.5f);
        for (int tick = 0; tick < 10; tick++) { Move(.5f); Thread.Sleep(50); }
        Check(Positions() == 3 && fixture.Owner.Status("position").Contains("The axis does nothing until"),
            "An old movement went out after a stalled link: " + Traffic(connection) + ", " + fixture.Owner.Status("position"));
        Stall(0);
        Check(SpinWait.SpinUntil(() => { Move(0); return Positions() == 4 && Last(connection, 9).Second == 1500; }, 5000),
            "The center was lost on a stalled link: " + Traffic(connection));
        // The panel moves the payload while the axis stays at its center. A refused click is not a reason for the axis to move it.
        Check(SpinWait.SpinUntil(() => !PayloadController.ActivationInProgress, 5000), "The center did not end");
        Act(fixture.Owner, "position", "position", .3);
        connection.giveComport = true; Act(fixture.Owner, "position", "position", .4); connection.giveComport = false;
        for (int tick = 0; tick < 3; tick++) { Move(0); Thread.Sleep(50); }
        Check(Last(connection, 9).Second == 1300, "A refused click made the axis move the payload: " + Traffic(connection));
        connection.Send = Accept; Wait(safe);
    }

    // A pulse changes the relay to the other state, and back. A different source turned it ON and lets a repeat run.
    private static void PulseStartsWithOff()
    {
        var fixture = Reset(Definition("pump", "RelayPulse", 1)); var connection = fixture.Connection;
        connection.At()[true, 1] = 1; connection.At().Repeat(true, 1, 1, .03);
        string result = Act(fixture.Owner, "pump", "activate");
        Check(result == "Command accepted. After it, relay 1 reports OFF." && Traffic(connection) == "1=0 1=1" && IsRepeat(connection.Commands[1]) &&
            connection.At()[true, 1] == 0 && fixture.Owner.Unconfirmed("pump") == null, "The pulse of a relay that is ON: " + result + ", " + Traffic(connection));
    }

    // Only the OFF before the pulse is lost.
    private static void PulseLeavesRelayOn()
    {
        var fixture = Reset(Definition("pump", "RelayPulse", 1)); var connection = fixture.Connection;
        connection.At()[true, 1] = 1;
        connection.Send = command => IsRepeat(command) ? Task.FromResult(true) : MissionPlanner.MAVLinkInterface.Lost;
        string result = Act(fixture.Owner, "pump", "activate");
        Check(result == "Command sent, not confirmed. Relay 1 reports ON. The payload possibly stays on. Check payload and use Safe." &&
            Count(connection, IsRepeat) == 1, "The pulse left its relay ON: " + result);
        connection.Send = Accept; CheckLocked(fixture.Owner, connection, "pump");
        Check(Act(fixture.Owner, "pump", "safe").Contains("Safe confirmed") && connection.At()[true, 1] == 0, "The Safe did not turn the relay OFF");
    }

    // The router selects a different link to the same aircraft. Mission Planner keeps its connection, and frames are lost until then.
    private static void SafeGoesOnOverRouteChange()
    {
        var fixture = Reset(Definition("servo", "ServoToggle", 8), Definition("pump", "RelayPulse", 1)); var connection = fixture.Connection;
        Act(fixture.Owner, "servo", "activate");
        long generation = OutputController.Generation;
        Cut(connection);
        var safe = fixture.Owner.ActAsync("servo", "safe"); var pulse = fixture.Owner.ActAsync("pump", "activate");
        WaitCount(connection, 8, 1000, "The Safe did not go out"); WaitCount(connection, 1, 1, "The pulse did not go out");
        Restore(connection); Wait(safe); Wait(pulse);
        Check(OutputController.Generation == generation && safe.Result.Contains("Safe confirmed") && connection.At()[false, 8] == 1000,
            "The Safe did not go on over the route change: " + safe.Result);
        Check(Count(connection, IsRepeat) == 1 && pulse.Result.Contains("sent, not confirmed"), "The pulse went out again: " + pulse.Result);
    }

    // The write of a Safe stalls, and the operator selects an aircraft on a different connection.
    private static void SafeOnOtherConnection()
    {
        var fixture = Activated(); var old = fixture.Connection;
        using (var entered = new ManualResetEventSlim())
        using (var release = new ManualResetEventSlim())
        {
            old.OnDirect = command => { entered.Set(); release.Wait(20000); };
            var first = fixture.Owner.ActAsync("servo", "safe"); Task<string> second;
            try
            {
                Check(entered.Wait(10000), "No Safe entered the stalled link");
                MissionPlanner.MainV2.comPort = new MissionPlanner.MAVLinkInterface { sysidcurrent = 12 };
                second = fixture.Owner.ActAsync("servo", "safe"); Wait(second);
                Check(second.Result.Contains("Safe confirmed") && !first.IsCompleted, "The Safe waited for the stalled one: " + second.Result);
            }
            finally { release.Set(); }
            Wait(first);
            Check(first.Result.Contains(Changed) && fixture.Owner.Status("servo") == second.Result && fixture.Owner.Unconfirmed("servo") == null,
                "The old Safe changed the result of the new one: " + first.Result + " | " + fixture.Owner.Status("servo"));
            MissionPlanner.MainV2.comPort = old;
            Check(fixture.Owner.Unconfirmed("servo")?.Contains("Check payload") == true, "The first aircraft lost its lock");
        }
    }

    // A Safe without an answer ends with its aircraft or link, and its text is true.
    private static void SafeEndsOnChange(string change)
    {
        var fixture = Activated(); var connection = fixture.Connection;
        Cut(connection);
        if (change == "write") { connection.OnDirect = command => connection.BaseStream.IsOpen = false; }
        var safe = fixture.Owner.ActAsync("servo", "safe");
        if (change != "write") { WaitDirect(connection, 2, "No Safe went out before the " + change + " changed"); }
        if (change == "aircraft") { connection.sysidcurrent = 12; }
        else if (change == "stream") { connection.BaseStream = new MissionPlanner.TestStream(); }
        else if (change == "close") { connection.Close(); }
        else if (change == "exit") { OutputController.Shutdown(); PayloadController.Shutdown(); }
        Wait(safe);
        Check(safe.Result.Contains(Changed) && safe.Result.Contains("not confirmed") && !PayloadController.HasPendingWork,
            "The Safe did not report the change: " + safe.Result);
        int sent = DirectCount(connection);
        Check(!SpinWait.SpinUntil(() => DirectCount(connection) != sent, 1200) && connection.Direct.All(command => command.System == 4),
            "The Safe went on after its end, or to an aircraft that the operator did not mean");
        Restore(connection);
        if (change == "stream") { CheckLocked(fixture.Owner, connection, "servo"); }
    }

    private static void OwnResults() => WithTimes(200, 1200, () =>
    {
        var fixture = Reset(Definition("servo", "ServoToggle", 8), Definition("lamp", "RelayToggle", 2)); var connection = fixture.Connection;
        Check(fixture.Owner.Unconfirmed("servo") == null && fixture.Owner.Unconfirmed("lamp") == null, "A payload without a command shows a result");
        connection.At()[true, 2] = 1;
        connection.Send = command => Task.FromResult(command.Kind != MAVLink.MAV_CMD.DO_SET_RELAY);
        Act(fixture.Owner, "lamp", "safe"); Act(fixture.Owner, "servo", "safe");
        Check(fixture.Owner.Unconfirmed("lamp")?.Contains("lamp: Safe sent. Relay 2 reports ON.") == true && fixture.Owner.Unconfirmed("servo") == null,
            "The Safe of a different payload hid the refused one: " + fixture.Owner.Unconfirmed("lamp"));
        connection.Send = Lost;
        Act(fixture.Owner, "servo", "activate");
        Check(fixture.Owner.Unconfirmed("servo")?.Contains("reports 1000 µs, not 2000 µs") == true &&
            fixture.Owner.Unconfirmed("lamp")?.Contains("reports ON") == true,
            "The two payloads do not keep their own results: " + fixture.Owner.Unconfirmed("servo"));
        connection.Send = Accept;
        Act(fixture.Owner, "lamp", "safe");
        Check(fixture.Owner.Unconfirmed("lamp") == null && fixture.Owner.Unconfirmed("servo") != null, "A confirmed Safe ended the wrong result");
    });

    // The lock is that of one output of one aircraft. Only a confirmed Safe of this aircraft removes it.
    private static void LockOfEachAircraft(string reason)
    {
        var fixture = Activated(); var connection = fixture.Connection;
        connection.Send = Lost;
        string id = reason == "activation" ? "other" : "servo";
        var pending = fixture.Owner.ActAsync(id, reason == "activation" ? "activate" : "safe");
        WaitDirect(connection, 2, "The command for the first aircraft did not go out");
        connection.sysidcurrent = 12; Wait(pending);
        connection.Send = Accept;
        int frames = Count(connection, command => command.System == 4);
        Check(fixture.Owner.Unconfirmed(id) == null, "The second aircraft shows the lock of the first one: " + fixture.Owner.Unconfirmed(id));
        Check(Act(fixture.Owner, id, "activate").Contains("Command confirmed") && Act(fixture.Owner, id, "safe").Contains("Safe confirmed"),
            "The lock of the first aircraft locked the second one: " + fixture.Owner.Status(id));
        Check(!SpinWait.SpinUntil(() => Count(connection, command => command.System == 4) != frames, 1200),
            "NOMAD sent the command to the first aircraft again after the change");
        connection.sysidcurrent = 4;
        CheckLocked(fixture.Owner, connection, id);
        Check(fixture.Owner.Unconfirmed(id)?.Contains("Check payload") == true, "The first aircraft does not show its lock again: " +
            fixture.Owner.Unconfirmed(id));
        // A new connection to the same aircraft keeps the lock.
        connection.BaseStream = new MissionPlanner.TestStream();
        CheckLocked(fixture.Owner, connection, id);
        Check(Act(fixture.Owner, id, "safe").Contains("Safe confirmed") && fixture.Owner.Unconfirmed(id) == null &&
            Act(fixture.Owner, id, "activate").Contains("Command confirmed"), "A confirmed Safe of the first aircraft did not unlock its payload");
    }

    // Without an answer, a Safe goes on. It does not hold Settings: the new settings end it, and its output stays locked.
    private static void LockAfterNewSettings() => WithTimes(200, 600, () =>
    {
        var fixture = Activated(); var connection = fixture.Connection;
        Cut(connection);
        var safe = fixture.Owner.ActAsync("servo", "safe");
        Check(!SpinWait.SpinUntil(() => safe.IsCompleted, 1500), "A Safe without an answer ended: " + fixture.Owner.Status("servo"));
        Check(PayloadController.HasPendingWork && !PayloadController.ActivationInProgress, "A Safe without an answer holds the settings");
        // The operator gives the output a new name, and the old name a new output.
        var config = new NOMADConfig { ActuatorDefinitions = new JArray(Definition("drop", "ServoToggle", 8),
            Definition("servo", "ServoToggle", 10), Definition("lamp", "RelayToggle", 7)) };
        OutputController.UpdateSettings(config); PayloadController.ApplyProfile(config); Wait(safe);
        Restore(connection);
        var owner = PayloadController.Current;
        Check(owner != fixture.Owner, "The fixture did not make a new controller");
        CheckLocked(owner, connection, "drop");
        Check(owner.Unconfirmed("drop")?.Contains(Changed) == true && owner.Unconfirmed("servo") == null && owner.Unconfirmed("lamp") == null,
            "The panel does not show the lock of the output after new settings: " + owner.Unconfirmed("drop"));
        Check(Act(owner, "servo", "activate").Contains("Command confirmed") && Act(owner, "lamp", "activate").Contains("Command confirmed"),
            "New settings locked a different output");
        Check(Act(owner, "drop", "safe").Contains("Safe confirmed") && Act(owner, "drop", "activate").Contains("Command confirmed"),
            "A Safe did not unlock the payload after new settings");
    });

    // The input was current at the click, but the link takes no data for some time. A payload must not move then.
    private static void ActivationOnStalledLink()
    {
        var fixture = Reset(Definition("servo", "ServoToggle", 8)); var connection = fixture.Connection; Task<string> activation;
        Monitor.Enter(connection.writelock);
        try { activation = fixture.Owner.ActAsync("servo", "activate"); Thread.Sleep(2600); }
        finally { Monitor.Exit(connection.writelock); }
        Wait(activation);
        Check(connection.Commands.Count == 0 && activation.Result.Contains("no new command was sent") && fixture.Owner.Unconfirmed("servo") == null,
            "An old activation went out after a stalled link: " + activation.Result);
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
        Check(safe.Result.Contains("Safe confirmed"), "The Safe did not end after the link worked again: " + safe.Result);
        // An activation whose write fails is not sent again.
        fixture = Reset(Definition("servo", "ServoToggle", 8)); int writes = 0;
        fixture.Connection.OnDirect = command => { writes++; throw new TimeoutException("The write timed out."); };
        Check(Act(fixture.Owner, "servo", "activate").Contains("uncertain") && writes == 1 && fixture.Owner.Unconfirmed("servo") != null,
            "An activation with a failed write did not lock the payload: " + fixture.Owner.Status("servo"));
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
        Check(!target.NativeRequestBusy, "A request on the old connection held the new one");
        var gimbal = GimbalController.RequestScreenTargetAsync(5, 0, 5); Wait(gimbal);
        Check(gimbal.Result.Submitted, "A request on the old connection held the gimbal: " + gimbal.Result.Message);
        Check(Act(fixture.Owner, "servo", "activate").Contains("Command confirmed"),
            "A request on the old connection held an activation: " + fixture.Owner.Status("servo"));
        // The end of the old request does not free a request on the new connection.
        var second = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        connection.Send = command => second.Task;
        int before = connection.Commands.Count;
        var next = target.SendAsync(MAVLink.MAV_CMD.DO_SET_MODE, 1, 4);
        WaitCommands(connection, before + 1, "Request on the new connection");
        held.SetResult(true); Wait(request);
        Check(target.NativeRequestBusy, "The end of the old request freed the new connection");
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
        connection.giveComport = true; Cut(connection);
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
        Restore(connection); WaitStatus(fixture.Owner, "winch", "Safe confirmed"); WaitNoWork();
        Check(Last(connection, 10).Second == 1500, "The automatic Safe did not end: " + fixture.Owner.Status("winch"));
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
        Check(Last(connection, 8).Second == 2000, "The exit moved a latched payload");
        Check(Last(connection, 9).Second == 1000, "The exit did not send Safe for the payload that the control holds");
        // An axis at its center holds nothing.
        fixture = Reset(Definition("position", "ServoPosition", 9, 1100)); MapPosition(fixture.Config);
        service = new NomadJoystickService(fixture.Config);
        Position(service, true, 0); Position(service, true, 1); Position(service, true, 0);
        int before = fixture.Connection.Commands.Count;
        service.Dispose(); Wait(fixture.Owner.WaitForPendingAsync());
        Check(fixture.Connection.Commands.Count == before, "The exit moved a payload whose axis is at its center");
    }

    // The target is the last PWM that NOMAD wrote and that the aircraft reported.
    private static (NOMADConfig Config, MissionPlanner.MAVLinkInterface Connection, PayloadController Owner) Positioned()
    {
        var fixture = Reset(Definition("position", "ServoPosition", 9, 1100));
        Check(Act(fixture.Owner, "position", "position", 0.25) == "Position sent, not confirmed.", "The status of a position: " +
            fixture.Owner.Status("position"));
        CheckTarget(fixture.Owner, null, "a position without a report"); CheckSent(fixture.Owner, 1250, "a position");
        WaitTarget(fixture.Owner, 1250, "a position");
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

    private static void WaitTarget(PayloadController owner, int expected, string moment)
    {
        SpinWait.SpinUntil(() => owner.TargetPwm("position") == expected, 10000);
        CheckTarget(owner, expected, moment); CheckSent(owner, null, moment);
    }

    private static void TargetAfterUnsentCommand()
    {
        var fixture = Positioned();
        fixture.Connection.giveComport = true;
        Check(Act(fixture.Owner, "position", "position", 1).Contains("no activation sent"), "The busy link did not refuse the position: " + fixture.Owner.Status("position"));
        CheckTarget(fixture.Owner, 1250, "a refused busy position");
        fixture.Connection.giveComport = false;
        int checks = 0;
        string result = fixture.Owner.ActAsync("position", "position", 1, inputStillCurrent: () => ++checks < 2).GetAwaiter().GetResult();
        Check(checks == 2 && fixture.Connection.Commands.Count == 1, "The input did not retire inside the send");
        CheckTarget(fixture.Owner, 1250, "a retired position");
        Check(result.Contains("no new command was sent") && !result.Contains("uncertain") && fixture.Owner.Unconfirmed("position") == null,
            "A position that was not sent has an uncertain outcome: " + result);
        Act(fixture.Owner, "position", "position", 1); WaitTarget(fixture.Owner, 2000, "the next position");
        // A command of Mission Planner or the gimbal moves the same output, so the target is not known any more.
        Wait(fixture.Connection.doCommandAsync(4, 2, MAVLink.MAV_CMD.DO_SET_SERVO, 9, 1500, 0, 0, 0, 0, 0, false));
        CheckTarget(fixture.Owner, null, "a different command to the output");
        Act(fixture.Owner, "position", "position", .5); CheckSent(fixture.Owner, 1500, "a new position");
        fixture.Connection.sysidcurrent = 12;
        CheckSent(fixture.Owner, null, "a change of the aircraft");
    }

    private static void TargetDuringSafe()
    {
        var fixture = Positioned(); var connection = fixture.Connection;
        connection.Send = Lost;
        Act(fixture.Owner, "position", "position", 1);
        var safe = fixture.Owner.ActAsync("position", "safe");
        WaitCount(connection, 9, 1100, "No Safe went out");
        WaitStatus(fixture.Owner, "position", Sent);
        CheckTarget(fixture.Owner, null, "a Safe without a report"); CheckSent(fixture.Owner, null, "a Safe without a report");
        connection.Send = Accept; Wait(safe);
        CheckTarget(fixture.Owner, 1100, "a confirmed Safe");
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

    // The text does not change between "sent" and "confirmed" while the axis moves. The last position gets its confirmation.
    private static void AxisDuringServoStream()
    {
        var fixture = Streaming(Definition("position", "ServoPosition", 9, 1100)); var connection = fixture.Connection;
        MapPosition(fixture.Config);
        var service = new NomadJoystickService(fixture.Config);
        var texts = new List<string>();
        fixture.Owner.Changed += id => { lock (texts) { texts.Add(fixture.Owner.Status(id)); } };
        int Sent() => Count(connection, command => command.First == 9);
        void Move()
        {
            Position(service, true, 0); lock (texts) { texts.Clear(); }
            var clock = Stopwatch.StartNew(); long gap = 0;
            for (int step = 1; step <= 20; step++)
            {
                int before = Sent();
                var frame = Track(step); Wait(frame);
                Check(frame.Result.Submitted, "The servo stream stopped: " + frame.Result.Message);
                Position(service, true, .1f + step * .04f);
                Check(Sent() == before + 1 && Last(connection, 9).Second > 1500, "Position " + step + " of the axis did not go out: " +
                    fixture.Owner.Status("position"));
                gap = Math.Max(gap, clock.ElapsedMilliseconds); clock.Restart();
            }
            // A slow PC can make a pause between two positions. Then the first one gets its confirmation.
            lock (texts)
            {
                Check(gap >= 250 || texts.All(text => text == "Position sent, not confirmed."), "The text changed during the movement: " +
                    string.Join(" | ", texts.Distinct()));
            }
            int sent = Sent();
            WaitTarget(fixture.Owner, (int)Last(connection, 9).Second, "the last position");
            Check(Sent() == sent && fixture.Owner.Status("position").StartsWith("Command confirmed"),
                "The last position went out again or has no confirmation: " + fixture.Owner.Status("position"));
        }
        Move();
        var safe = fixture.Owner.ActAsync("position", "safe");
        Position(service, true, .5f); Wait(safe);
        Check(safe.Result.Contains("Safe confirmed") && Last(connection, 9).Second == 1100, "The Safe did not win: " + safe.Result);
        CheckTarget(fixture.Owner, 1100, "a confirmed Safe"); CheckSent(fixture.Owner, null, "a confirmed Safe");
        int after = Sent();
        Position(service, true, .6f); Position(service, true, .7f);
        Check(Sent() == after, "A held axis moved the payload off a confirmed Safe");
        Move();
        // A lost input still gives a Safe.
        Position(service, false, 0); Wait(fixture.Owner.WaitForPendingAsync(10000));
        Check(Last(connection, 9).Second == 1100 && fixture.Owner.Status("position").Contains("Safe confirmed"),
            "A lost input did not send Safe: " + fixture.Owner.Status("position"));
    }

    // A lost ACK holds the next position for 0.5 s, not for the time of a command.
    private static void PositionsWithoutAck()
    {
        var fixture = Reset(Definition("position", "ServoPosition", 9, 1100)); var connection = fixture.Connection;
        connection.Send = Lost;
        var clock = Stopwatch.StartNew();
        foreach (double value in new[] { .6, .7, .8 })
        { Act(fixture.Owner, "position", "position", value); CheckSent(fixture.Owner, 1000 + (int)(value * 1000), "a position"); }
        Check(connection.Commands.Count == 3 && clock.ElapsedMilliseconds >= 1200 && clock.ElapsedMilliseconds < 5000,
            "Three positions without an ACK: " + connection.Commands.Count + " frames in " + clock.ElapsedMilliseconds + " ms");
        // The last one goes out again until the aircraft reports it.
        connection.Send = Accept; WaitTarget(fixture.Owner, 1800, "the last position");
        Check(Count(connection, 9, 1800) == 2 && connection.Commands.Count == 4, "The last position went out " + Count(connection, 9, 1800) + " times");
    }

    private static void LostPosition() => WithTimes(200, 2400, () =>
    {
        var fixture = Reset(Definition("position", "ServoPosition", 9, 1100)); var connection = fixture.Connection;
        connection.Send = Lost;
        Act(fixture.Owner, "position", "position", .5);
        WaitStatus(fixture.Owner, "position", "Servo output 9 reports 0 µs, not 1500 µs.");
        Check(Count(connection, 9, 1500) == 4 && fixture.Owner.Unconfirmed("position")?.Contains("use Safe") == true,
            "A lost position: " + connection.Commands.Count + " frames, " + fixture.Owner.Status("position"));
        connection.Send = Accept;
        Act(fixture.Owner, "position", "position", .6);
        Check(Count(connection, 9, 1600) == 0, "A position went out after a lost one, before a confirmed Safe");
        Check(Act(fixture.Owner, "position", "safe").Contains("Safe confirmed"), "The Safe did not unlock the payload");
    });

    // Each trigger gives a confirmed Safe at 1100. The center of the axis is 1500, and nobody touches the axis after the Safe.
    private static void CenteredAxisKeepsSafe(string trigger)
    {
        var fixture = Reset(Definition("position", "ServoPosition", 9, 1100)); var connection = fixture.Connection;
        MapPosition(fixture.Config);
        var service = new NomadJoystickService(fixture.Config);
        void Sample(float value) => Position(service, true, value);
        if (trigger != "start")
        {
            Sample(0); Sample(.6f); Sample(0);
            Check(Last(connection, 9).Second == 1500, "A release to the center did not move the payload to its center");
        }
        if (trigger == "lost") { Position(service, false, 0); }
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
        Check(Last(connection, 9).Second == 1100, "The fixture did not send Safe");
        int before = connection.Commands.Count;
        for (int tick = 0; tick < 3; tick++) { Sample(0); }
        Check(connection.Commands.Count == before, "A centered axis moved the payload off a confirmed Safe after: " + trigger);
        Sample(.6f); Sample(0);
        Check(connection.Commands.Count == before + 2 && Last(connection, 9).Second == 1500, "The axis did not work after: " + trigger);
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
        Check(Last(connection, 9).Second > 1500, "The fixture did not move the payload with its axis");
        Act(fixture.Owner, "position", "safe");
        int before = connection.Commands.Count;
        Position(service, true, .6f); Position(service, true, .61f); Position(service, true, -.4f);
        Check(connection.Commands.Count == before, "A held axis moved the payload off a confirmed Safe");
        Check(fixture.Owner.Status("position").Contains("Safe confirmed") && fixture.Owner.Status("position").Contains(text),
            "The status did not tell why the axis does nothing: " + fixture.Owner.Status("position"));
        Position(service, true, 0); Position(service, true, 0);
        Check(connection.Commands.Count == before && !fixture.Owner.Status("position").Contains(text),
            "The center of the axis moved the payload or kept the text: " + fixture.Owner.Status("position"));
        Position(service, true, .3f);
        Check(connection.Commands.Count == before + 1 && Last(connection, 9).Second > 1500, "The axis did not work after its center");
        // An axis that stays at its center keeps the payload at Safe.
        Position(service, true, 0); Act(fixture.Owner, "position", "safe");
        before = connection.Commands.Count;
        Position(service, true, 0); Position(service, true, 0);
        Check(connection.Commands.Count == before && Last(connection, 9).Second == 1100, "A centered axis moved the payload off a confirmed Safe");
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
            Check(Last(connection, 8).Second == 2000 && Last(connection, 9).Second > 1500, "The fixture did not latch the drop and hold the axis");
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
            Check(Last(connection, 8).Second == 2000, "A tick during the exit moved a latched payload");
            Check(Last(connection, 9).Second == 1100, "A tick during the exit moved a payload off its Safe");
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
        Cut(connection);
        Exit(service);
        double open = (Stopwatch.GetTimestamp() - Interlocked.Read(ref written)) * 1000.0 / Stopwatch.Frequency;
        OutputController.Shutdown(); PayloadController.Shutdown();
        Wait(fixture.Owner.WaitForPendingAsync());
        Check(written != 0 && Last(connection, 8).Second == 1000, "The exit did not send Safe for the held payload");
        Check(open >= 100, "The link could close " + open.ToString("0") + " ms after a Safe without a report");
    }

}
