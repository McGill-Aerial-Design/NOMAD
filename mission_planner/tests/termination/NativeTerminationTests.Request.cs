// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Reflection;
using System.Text.RegularExpressions;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;
using MissionPlanner;
using NOMAD.MissionPlanner;

// A confirmed termination: the first frame goes out at once, also on a busy link, and no frame goes out after a failed check.
internal static partial class NativeTerminationTests
{
    private const string Seen = "TERMINATE observed. Reboot required.",
        Stalled = "TERMINATE not sent yet. The link does not take data.",
        Changed = "the aircraft, the link, the profile or a setting changed",
        Refuses = "the aircraft refuses TERMINATE: ",
        Advice = " Look at the aircraft. The radio is the direct way. For a new request, make the gesture again.";
    private const int RepeatMs = 10000;

    // The confirmation was for the state at OK, so each of these changes ends the request.
    // Not a field: a field of this class starts before Main can find the files of Mission Planner.
    private static (string Name, string Reason, Action<Peer> Change)[] Changes => new (string, string, Action<Peer>)[]
    {
        ("aircraft", Changed, peer => peer.Connection.sysidcurrent = 202),
        ("link", Changed, peer => peer.ReplaceStream()),
        ("read-only link", Changed, peer => peer.Connection.ReadOnly = true),
        ("profile", Changed, peer => Output.GetMethod("Initialize", HiddenStatic).Invoke(null, new object[] { peer.Config })),
        ("setting", Changed, peer => Controller.GetMethod("RetireConfiguredSupport", HiddenInstance).Invoke(peer.ControllerInstance, null)),
        ("exit", Changed, peer => ((IDisposable)peer.ControllerInstance).Dispose()),
        ("parameter", Refuses + "AFS_ENABLE is 0", peer => { peer.Enabled = 0; peer.SendParameter("AFS_ENABLE", 0); peer.Pump(50); }),
        ("selectable mode", Refuses + "the mode is not selectable", peer => { peer.Selectable = false; peer.SendMode(); peer.Pump(50); }),
        ("advertised mode", "the TERMINATE mode of the aircraft changed", peer => { peer.Mode = 30; peer.SendMode(); peer.Pump(50); }),
        ("arm state", "the aircraft disarmed", peer => { peer.SendHeartbeat(0, false); peer.Pump(50); }),
        ("flight mode", "the aircraft changed its mode to Land", peer => { peer.SendHeartbeat(9); peer.Pump(50); }),
    };

    private static void RequestScenarios()
    {
        HeldWriteScenarios();
        StaleStateScenarios();
        RepeatScenarios();
        LimitScenarios();
        ProofScenarios();
        HeartbeatGapScenarios();
        StalledLinkScenarios();
        LockScenarios();
        CardScenarios();
        PageChangeScenarios();
    }

    private static T Field<T>(Type type, string name, object owner = null) =>
        (T)type.GetField(name, owner == null ? HiddenStatic : HiddenInstance).GetValue(owner);
    private static void Call(string name) => Output.GetMethod(name, HiddenStatic).Invoke(null, null);

    // The aircraft keeps its state and sends heartbeats until the condition is true.
    private static void Fly(Peer peer, Func<bool> done, int limit, string fault)
    {
        var clock = Stopwatch.StartNew();
        while (!done())
        {
            Require(clock.ElapsedMilliseconds < limit, fault + "; " + peer.Status + "; frames " + peer.ModeCommands);
            peer.SendHeartbeat(peer.Flying, peer.Armed); peer.Pump(100);
        }
    }

    private static string Fly(Peer peer, Task<string> request)
    {
        Fly(peer, () => request.IsCompleted, RepeatMs + 4000, "The request did not end");
        return request.Result;
    }

    // Holds a lock on a different thread until the returned object is disposed.
    private sealed class Held : IDisposable
    {
        private readonly ManualResetEventSlim _release = new ManualResetEventSlim(), _held = new ManualResetEventSlim();
        private readonly Thread _thread;
        internal Held(object gate)
        {
            _thread = new Thread(() => { lock (gate) { _held.Set(); _release.Wait(); } }) { IsBackground = true };
            _thread.Start();
            Require(_held.Wait(5000), "The fixture did not get its lock");
        }
        public void Dispose() { _release.Set(); Require(_thread.Join(5000), "The fixture did not release its lock"); }
    }

    // Runs an action again and again on its own threads until the end.
    private sealed class Loop : IDisposable
    {
        private readonly Thread[] _threads;
        private volatile bool _ended;
        internal Loop(int threads, Action action)
        {
            _threads = Enumerable.Range(0, threads).Select(_ => new Thread(() => { while (!_ended) { action(); } }) { IsBackground = true }).ToArray();
            foreach (var thread in _threads) { thread.Start(); }
        }
        public void Dispose() { _ended = true; Require(_threads.All(thread => thread.Join(10000)), "A loop of the fixture did not end"); }
    }

    // From OK to the first frame on the link. A usual PC needs 1 ms or less. The limit is high, so that a slow PC does not
    // break it. A termination that waits for a busy link still breaks it: each state here lasts until the frame is out.
    private const int FirstFrameMs = 3000, SlowFrameMs = 50;

    private static void FirstFrameScenarios()
    {
        object gate = Field<object>(Output, "Gate");
        using var release = new ManualResetEventSlim();
        IDisposable held = null;
        Task<string> safe = null;
        var states = new (string Name, Action<Peer> Begin, Action<Peer> End)[]
        {
            ("first request of the process", peer => { }, peer => { }),
            ("free link", peer => { }, peer => { }),
            ("Mission Planner request", peer => peer.Connection.giveComport = true, peer => peer.Connection.giveComport = false),
            ("parameter requests of Mission Planner", peer => held = new Loop(1, () =>
                {
                    try { peer.Connection.GetParam(201, 42, "AFS_RC"); } catch (Exception) { }
                }), peer => held.Dispose()),
            ("gimbal stream", peer => held = new Loop(1, () =>
                {
                    peer.Connection.sendPacket(new MAVLink.mavlink_mount_control_t { target_system = 201, target_component = 42 }, 201, 42);
                    Thread.Sleep(5);
                }), peer => held.Dispose()),
            ("NOMAD request", peer => Output.GetField("_payloadBusy", HiddenStatic).SetValue(null, true),
                peer => Output.GetField("_payloadBusy", HiddenStatic).SetValue(null, false)),
            ("payload Safe without an answer", peer =>
            {
                safe = Payloads(peer)("a", "safe");
                Require(peer.ServoSeen.Wait(5000), "The Safe did not go out");
            }, peer => peer.AnswerServo = true),
            ("a thread that holds the output lock", peer => held = new Held(gate), peer => held.Dispose()),
            ("old heartbeat", peer => peer.Pump(3700), peer => { }),
            ("full thread pool", peer =>
            {
                ThreadPool.GetMinThreads(out int workers, out _);
                release.Reset();
                for (int index = 0; index < workers * 4; index++) { ThreadPool.QueueUserWorkItem(_ => release.Wait()); }
            }, peer => release.Set()),
            ("busy processor", peer => held = new Loop(Environment.ProcessorCount, () => { }), peer => held.Dispose()),
        };
        try
        {
            foreach (var state in states)
            {
                var times = new List<double>();
                for (int run = 0; run < (state.Name.StartsWith("first") ? 1 : state.Name == "busy processor" ? 20 : 5); run++)
                {
                    using var peer = new Peer();
                    var captured = peer.Capture();
                    var writer = ReadyWriter(peer);
                    state.Begin(peer);
                    Task<string> request;
                    double time;
                    try { request = FirstFrame(peer, captured, state.Name + ", run " + run, out time); }
                    finally { state.End(peer); }
                    Require(ReferenceEquals(Field<Thread>(Controller, "_writer", peer.ControllerInstance), writer), "OK started a thread");
                    Require(Fly(peer, request) == Seen && peer.ModeCommands == 1, "Wrong end: " + state.Name + "; " + request.Result);
                    Require(peer.LastCommandMode == 29 && peer.LastCommandFlags == 1, "The frame was not DO_SET_MODE for TERMINATE");
                    if (safe != null) { Require(peer.Complete(safe).Contains("Safe confirmed"), "The termination ended a Safe: " + safe.Result); safe = null; }
                    times.Add(time);
                }
                times.Sort();
                Console.WriteLine("First termination frame, " + state.Name + ": " + times.Count + " runs, median " + times[times.Count / 2].ToString("0.0") +
                    ", maximum " + times.Max().ToString("0.0") + " ms");
                Require(times.Max() <= FirstFrameMs, "The first frame came too late: " + state.Name + ", " + times.Max().ToString("0.0") + " ms");
            }
        }
        finally
        {
            release.Set();
            Payload.GetMethod("Shutdown", HiddenStatic).Invoke(null, null);
        }
        Console.WriteLine("PASS the first termination frame does not wait for the link, a lock or a thread");
    }

    // The time from OK to the first byte. A slow one prints the time of each step.
    private static Task<string> FirstFrame(Peer peer, object[] captured, string name, out double time)
    {
        int collections = GC.CollectionCount(0);
        long confirmed = Stopwatch.GetTimestamp();
        double Since(long stamp) => (stamp - confirmed) * 1000.0 / Stopwatch.Frequency;
        var request = peer.BeginRequest(captured);
        double returned = Since(Stopwatch.GetTimestamp());
        // The user interface thread is busy from here: it runs no message and no continuation.
        while (peer.Serial.FirstTermination == 0 && Since(Stopwatch.GetTimestamp()) < FirstFrameMs + 2000) { }
        time = Since(peer.Serial.FirstTermination);
        object steps = Controller.GetField("_request", HiddenInstance).GetValue(peer.ControllerInstance);
        string all = string.Join(", ", new[] { "Accepted", "Woke", "Locked", "Checked" }.Select(step =>
            step + " " + $"{steps.GetType().GetField(step, HiddenInstance).GetValue(steps):0.0}")) + ", first byte " + time.ToString("0.0") +
            ", call returned " + returned.ToString("0.0") + ", collections " + (GC.CollectionCount(0) - collections);
        Require(peer.Serial.FirstTermination != 0, "No termination went out: " + name + "; " + peer.Status + "; " + all);
        if (time > SlowFrameMs) { Console.WriteLine("Slow first frame, " + name + ", in ms: " + all); }
        return request;
    }

    // The review is open while the operator reads it. The writer and the watch then wait for OK, and they write nothing.
    private static Thread ReadyWriter(Peer peer)
    {
        Thread writer = Field<Thread>(Controller, "_writer", peer.ControllerInstance), watcher = Field<Thread>(Controller, "_watcher", peer.ControllerInstance);
        Require(SpinWait.SpinUntil(() => (writer.ThreadState & watcher.ThreadState & System.Threading.ThreadState.WaitSleepJoin) != 0, 10000),
            "The threads of the termination were not ready for OK");
        Require(peer.ModeCommands == 0, "A command went out without a confirmation");
        return writer;
    }

    // The write waits for the link, and so does the reader of Mission Planner: it does not read a change in this time. After
    // the stall NOMAD must read it before it writes.
    private static void HeldWriteScenarios()
    {
        foreach (var item in Changes.Concat(new (string Name, string Reason, Action<Peer> Change)[]
            { ("none", null, peer => { }), ("observed", null, peer => { peer.SendHeartbeat(29, false); peer.Pump(50); }) }))
        {
            using var peer = new Peer();
            var captured = peer.Capture();
            Task<string> request;
            using (new Held(peer.Connection.writelock))
            {
                request = peer.BeginRequest(captured);
                Stall(peer);
                Require(peer.Status == Stalled, "The status did not say that the link takes no data: " + peer.Status);
                Require(!(bool)Controller.GetMethod("TryCaptureRequest", HiddenInstance).Invoke(peer.ControllerInstance,
                    new object[] { 0L, 0U }), "A second gesture was possible during the request");
                Require(peer.Request(captured).StartsWith("No second request") && !request.IsCompleted && peer.Status == Stalled,
                    "A second request was accepted or changed the first one: " + peer.Status);
                item.Change(peer);
            }
            string outcome = item.Name == "none" ? Fly(peer, request) : peer.Complete(request);
            if (item.Name != "none")
            {
                Thread.Sleep(300);
                Require(peer.ModeCommands == 0, "A frame went out after a change of " + item.Name + " during the wait for the link");
            }
            Require(outcome == (item.Reason == null ? Seen : "No TERMINATE sent: " + item.Reason + "." + Advice) &&
                peer.ModeCommands == (item.Name == "none" ? 1 : 0), "Wrong end after a change of " + item.Name + ": " + outcome);
        }
        Console.WriteLine("PASS each change before the write holds the frame back; a second request is refused");
    }

    // Until the reader of Mission Planner waits for the link too, and longer than the wait after which NOMAD writes at once.
    private static void Stall(Peer peer)
    {
        Fly(peer, () => peer.ReaderBlocked, 3000, "The reader of Mission Planner did not wait for the link");
        Fly(peer, 500);
    }
    private static void Fly(Peer peer, int milliseconds)
    { var clock = Stopwatch.StartNew(); Fly(peer, () => clock.ElapsedMilliseconds >= milliseconds, milliseconds + 5000, "The aircraft did not fly"); }

    private static void StaleStateScenarios()
    {
        // The first frame is lost. Then a different write stalls, and the pilot takes the aircraft in that time.
        foreach (bool disarm in new[] { false, true })
        {
            using var peer = new Peer(initial => initial.LoseModes = 1000);
            var request = peer.BeginRequest(peer.Capture());
            Require(peer.ModeSeen.Wait(5000), "The first frame did not go out before the stall");
            using (new Held(peer.Connection.writelock))
            {
                Fly(peer, 1000);
                Stall(peer);
                Require(peer.Status == "TERMINATE sent (1 time), not confirmed. The link does not take data.",
                    "The status did not show that a later write waits: " + peer.Status);
                peer.SendHeartbeat(disarm ? 0U : 9U, !disarm);
            }
            string outcome = peer.Complete(request);
            Thread.Sleep(1300);
            Require(peer.ModeCommands == 1 && outcome.Contains(disarm ? "Stopped: the aircraft disarmed." : "Stopped: the aircraft changed its mode to Land."),
                "A repeat went out with a state from before the stall: " + peer.ModeCommands + " frames; " + outcome);
        }
        // The buffer of the link was full, so it holds only old heartbeats. The new mode comes with the next heartbeat.
        using (var peer = new Peer())
        {
            Task<string> request;
            using (new Held(peer.Connection.writelock)) { request = peer.BeginRequest(peer.Capture()); Stall(peer); }
            peer.Pump(700);
            Require(peer.ModeCommands == 0 && peer.Status == "TERMINATE not sent yet. NOMAD reads the state again.",
                "Buffered heartbeats were a new state: " + peer.Status);
            peer.SendHeartbeat(9);
            string outcome = peer.Complete(request);
            Require(peer.ModeCommands == 0 && outcome == "No TERMINATE sent: the aircraft changed its mode to Land." + Advice,
                "A frame went out after a full buffer: " + outcome);
        }
        // The downlink is lost too. The last known state is sufficient, but only after NOMAD tried to read a new one.
        using (var peer = new Peer(initial => initial.LoseModes = 1))
        {
            Task<string> request;
            using (new Held(peer.Connection.writelock)) { request = peer.BeginRequest(peer.Capture()); peer.Pump(600); }
            var clock = Stopwatch.StartNew();
            Require(peer.ModeSeen.Wait(5000) && clock.ElapsedMilliseconds >= 1000,
                "A stall with a lost downlink held the termination back, or NOMAD did not wait for a state: " + clock.ElapsedMilliseconds + " ms; " + peer.Status);
            Require(Fly(peer, request) == Seen && peer.ModeCommands == 2, "Wrong end after a stall with a lost downlink: " + request.Result);
        }
        // Slow writes of other threads fill the link all the time. NOMAD must not read the state for ever.
        using (var peer = new Peer())
        {
            Task<string> request;
            using (new Loop(2, () => { lock (peer.Connection.writelock) { Thread.Sleep(350); } Thread.Sleep(20); }))
            { request = peer.BeginRequest(peer.Capture()); Require(Fly(peer, request) == Seen, "Slow writes held the termination back: " + request.Result); }
        }
        // The write throws. The aircraft possibly got a part of it, so this is a repeat: it needs a heartbeat.
        using (var peer = new Peer(initial => initial.Serial.Faults = 1))
        {
            peer.Pump(4600);
            var request = peer.BeginRequest(peer.Capture());
            peer.Pump(2300);
            Require(peer.Serial.Faults == 0 && peer.ModeCommands == 0 && Regex.IsMatch(peer.Status,
                "^TERMINATE possibly sent, not confirmed[.] Heartbeat [0-9]+ s old, NOMAD waits[.]$"), "A failed write was repeated without a heartbeat: " + peer.Status);
            Require(Fly(peer, request) == Seen && peer.ModeCommands == 1, "Wrong end after a failed write: " + request.Result);
        }
        Console.WriteLine("PASS after a stall NOMAD reads the state again before it writes; a full link does not hold it back for ever");
    }

    // The first frame is lost. Each change must stop the next one.
    private static void RepeatScenarios()
    {
        foreach (var item in Changes)
        {
            using var peer = new Peer(initial => initial.LoseModes = 1000);
            var request = peer.BeginRequest(peer.Capture());
            Require(peer.ModeSeen.Wait(1000), "The first frame did not go out before a change of " + item.Name);
            peer.Pump(200);
            Require(peer.Status == "TERMINATE sent (1 time), not confirmed. NOMAD sends it each second.",
                "Wrong status after the first frame: " + peer.Status);
            item.Change(peer);
            string outcome = peer.Complete(request);
            Require(outcome == "TERMINATE sent (1 time), not confirmed. Stopped: " + item.Reason +
                ". The aircraft possibly did not terminate." + Advice, "Wrong text after a change of " + item.Name + ": " + outcome);
            Thread.Sleep(1300);
            Require(peer.ModeCommands == 1, "A second frame went out after a change of " + item.Name);
        }
        Console.WriteLine("PASS each change after the first write stops the repeats and shows the reason");
    }

    private static void LimitScenarios()
    {
        using var peer = new Peer(initial => initial.LoseModes = 1000);
        var clock = Stopwatch.StartNew();
        string outcome = Fly(peer, peer.BeginRequest(peer.Capture()));
        long time = clock.ElapsedMilliseconds;
        Require(time >= RepeatMs - 50 && time < RepeatMs + 1500, "The request ended after " + time + " ms");
        Thread.Sleep(1300);
        long[] times = peer.ModeTimes.ToArray();
        long shortest = times.Zip(times.Skip(1), (a, b) => (b - a) * 1000 / Stopwatch.Frequency).Min();
        Require(times.Length >= 8 && times.Length <= 10 && shortest >= 900,
            "Wrong repeats: " + times.Length + " frames, shortest interval " + shortest + " ms");
        Require(outcome == "TERMINATE sent (" + times.Length + " times), not confirmed. Stopped: no confirmation in 10 s. " +
            "The aircraft possibly did not terminate." + Advice, "Wrong text after the limit: " + outcome);
        Console.WriteLine("PASS " + times.Length + " frames in " + time + " ms, then the request ends");
    }

    // Only the heartbeat of the aircraft proves the termination.
    private static void ProofScenarios()
    {
        using var peer = new Peer(initial => initial.Enters = false);
        var request = peer.BeginRequest(peer.Capture());
        Fly(peer, () => peer.ModeCommands == 1, 1000, "The first frame did not go out");
        peer.Pump(200);
        Require(peer.Status == "TERMINATE sent (1 time), not confirmed. NOMAD sends it each second.",
            "An ACK alone changed the status: " + peer.Status);
        peer.SendModeRefusal((byte)(MAVLinkInterface.gcssysid - 1)); peer.Pump(50);
        Require(!peer.Status.Contains("refused"), "The refusal for a different station was shown: " + peer.Status);
        peer.Accept = false;
        Fly(peer, () => peer.ModeCommands == 2, 2000, "An ACK stopped the repeats");
        peer.Pump(200);
        Require(peer.Status == "TERMINATE sent (2 times), not confirmed. A command was refused. NOMAD sends it each second.",
            "A refusal was not shown: " + peer.Status);
        // A fixed wing disarms at once after the entry.
        peer.SendHeartbeat(29, false);
        Require(peer.Complete(request) == Seen, "A termination with a disarmed aircraft was not observed: " + request.Result);
        Thread.Sleep(1300);
        Require(peer.ModeCommands == 2, "A frame went out after TERMINATE was observed");
        Console.WriteLine("PASS an ACK is no proof; TERMINATE is observed also when the aircraft disarms at once");
    }

    private static void HeartbeatGapScenarios()
    {
        foreach (bool reboot in new[] { false, true })
        {
            using var peer = new Peer(initial => initial.LoseModes = 1000);
            peer.SendBootTime(60000); peer.Pump(100);
            var request = peer.BeginRequest(peer.Capture());
            peer.Pump(4200);
            int before = peer.ModeCommands;
            Require(Regex.IsMatch(peer.Status, "not confirmed[.] Heartbeat [0-9]+ s old, NOMAD waits[.]$"), "The status did not show the lost heartbeat: " + peer.Status);
            peer.Pump(1300);
            Require(before >= 3 && peer.ModeCommands == before && !request.IsCompleted, "A frame went out without a heartbeat, or the request ended");
            peer.LoseModes = 0;
            if (reboot) { peer.SendBootTime(100); }
            string outcome = Fly(peer, request);
            Require(reboot ? outcome.Contains(Changed) && peer.ModeCommands == before : outcome == Seen && peer.ModeCommands == before + 1,
                "Wrong end after a heartbeat gap" + (reboot ? " with a reboot: " : ": ") + outcome);
        }
        // The link was busy or lost its downlink before the gesture. The last known state is sufficient for the first frame.
        using (var peer = new Peer(initial => initial.LoseModes = 1))
        {
            peer.Pump(4600);
            Require(peer.CanRequest && Regex.IsMatch(peer.Status,
                "^No fresh aircraft heartbeat[.] Last heartbeat [0-9]+ s ago[.] Termination uses the last known state: armed[.]$"),
                "An old heartbeat made the termination unavailable, or the status did not show its age: " + peer.Status);
            string target = (string)Controller.GetProperty("TargetDescription", HiddenInstance).GetValue(peer.ControllerInstance);
            Require(Regex.IsMatch(target, ", last heartbeat [0-9]+ s ago[)]$"), "The review did not show the age of the heartbeat: " + target);
            var request = peer.BeginRequest(peer.Capture());
            Require(peer.ModeSeen.Wait(1000), "An old heartbeat held the first frame back: " + peer.Status);
            peer.Pump(2300);
            Require(peer.ModeCommands == 1 && !request.IsCompleted, "A repeat went out on an old heartbeat");
            Require(Fly(peer, request) == Seen && peer.ModeCommands == 2, "The repeats did not start again with the heartbeat: " + request.Result);
        }
        // The aircraft was disarmed in its last heartbeat.
        using (var peer = new Peer(initial => initial.Armed = false))
        {
            peer.Pump(4000);
            Require(!peer.CanRequest, "An old heartbeat of a disarmed aircraft allowed a request");
        }
        Console.WriteLine("PASS the first frame needs no fresh heartbeat; the repeats do, and they stop after a reboot");
    }

    private static void StalledLinkScenarios()
    {
        // A different thread holds the write lock longer than the request. Then the operator makes a new gesture.
        using (var peer = new Peer())
        {
            Task<string> second;
            var writer = Controller.GetField("_writer", HiddenInstance);
            using (new Held(peer.Connection.writelock))
            {
                var clock = Stopwatch.StartNew();
                var first = peer.BeginRequest(peer.Capture());
                object thread = writer.GetValue(peer.ControllerInstance);
                string outcome = Fly(peer, first);
                // The reader of Mission Planner waits for the link too, so the heartbeat is old.
                Require(Regex.IsMatch(outcome, "^No TERMINATE sent: the link was not free for a write in 10 s, last heartbeat [0-9]+ s ago[.] ") &&
                    outcome.EndsWith(Advice) && clock.ElapsedMilliseconds < RepeatMs + 1500,
                    "A stalled link held the end of the request: " + outcome + " after " + clock.ElapsedMilliseconds + " ms");
                Require(peer.CanRequest, "The old request blocked a new gesture: " + peer.Status);
                second = peer.BeginRequest(peer.Capture());
                Fly(peer, () => peer.Status.StartsWith(Stalled), 1000, "The new request did not show the stalled link");
                Require(ReferenceEquals(writer.GetValue(peer.ControllerInstance), thread), "A second writer started on the same link");
            }
            Require(Fly(peer, second) == Seen && peer.ModeCommands == 1,
                "The new request did not go out one time after the stall: " + second.Result + "; frames " + peer.ModeCommands);
        }
        // The write of the termination itself stalls. The request ends in the stall.
        using (var peer = new Peer(initial => initial.LoseModes = 1000))
        {
            peer.Serial.Flows.Reset();
            var request = peer.BeginRequest(peer.Capture());
            Require(peer.Serial.Stalled.Wait(1000), "The write did not start");
            peer.Pump(200);
            Require(peer.Status == Stalled, "A write that did not end was shown as sent: " + peer.Status);
            peer.Connection.sysidcurrent = 202;
            string outcome = peer.Complete(request);
            Require(outcome == "TERMINATE possibly sent, not confirmed. Stopped: " + Changed + ". " +
                "The aircraft possibly did not terminate." + Advice, "Wrong text for a write that did not end: " + outcome);
            peer.Serial.Flows.Set();
            Thread.Sleep(1300);
            Require(peer.ModeCommands == 1, "More than the frame that waited in the link went out: " + peer.ModeCommands);
        }
        // The same, and the pilot takes the aircraft during the stall. The next write is due when the first one ends.
        using (var peer = new Peer(initial => initial.LoseModes = 1000))
        {
            peer.Serial.Flows.Reset();
            var request = peer.BeginRequest(peer.Capture());
            Require(peer.Serial.Stalled.Wait(5000), "The write did not start");
            Stall(peer);
            peer.SendHeartbeat(9);
            peer.Serial.Flows.Set();
            string outcome = peer.Complete(request);
            Thread.Sleep(1300);
            Require(peer.ModeCommands == 1 && outcome.StartsWith("TERMINATE sent (1 time), not confirmed. Stopped: the aircraft changed its mode to Land."),
                "A repeat went out with a state from before the own stall: " + peer.ModeCommands + " frames; " + outcome);
        }
        Console.WriteLine("PASS a stalled link does not hold the status, the limit or the next gesture");
    }

    private static void LockScenarios()
    {
        object gate = Field<object>(Output, "Gate"), tracking = new object();
        // The handlers of a connection change take the tracking lock of a player in OutputController.Gate.
        var changed = Output.GetEvent("ConnectionChanged", HiddenStatic);
        Action handler = () => { lock (tracking) { } };
        changed.GetAddMethod(true).Invoke(null, new object[] { handler });
        try
        {
            foreach (string name in new[] { "Gate", "tracking" })
            {
                using var peer = new Peer();
                var captured = peer.Capture();
                Task<string> request;
                using (new Held(name == "Gate" ? gate : tracking))
                {
                    request = peer.BeginRequest(captured);
                    Require(peer.ModeSeen.Wait(1000), "A thread that held the lock " + name + " held the termination");
                }
                Require(Fly(peer, request) == Seen, "Wrong end after the lock " + name + ": " + request.Result);
            }
            using (var peer = new Peer())
            {
                object own = Field<object>(Controller, "_gate", peer.ControllerInstance);
                var captured = peer.Capture();
                Task<string> request;
                var link = new Held(peer.Connection.writelock);
                request = peer.BeginRequest(captured);
                Fly(peer, () => peer.Status == Stalled, 1000, "The writer did not wait for the link");
                // The writer gets the write lock while a different thread holds the lock of TerminationController.
                using (new Held(own)) { link.Dispose(); Thread.Sleep(200); }
                Require(Fly(peer, request) == Seen, "Wrong end after the lock of TerminationController: " + request.Result);
            }
            // Mission Planner raises its connection events in the write lock; other threads take the locks in NOMAD's order.
            using (var peer = new Peer(initial => initial.LoseModes = 1000))
            {
                object own = Field<object>(Controller, "_gate", peer.ControllerInstance);
                var request = peer.BeginRequest(peer.Capture());
                var stop = Stopwatch.StartNew();
                Thread Loop(Action action)
                {
                    var thread = new Thread(() => { while (stop.ElapsedMilliseconds < 2500) { action(); } }) { IsBackground = true };
                    thread.Start(); return thread;
                }
                var threads = new[]
                {
                    Loop(() => { lock (peer.Connection.writelock) { lock (gate) { handler(); lock (own) { } } } }),
                    Loop(() => { lock (gate) { handler(); lock (own) { } } }),
                    Loop(() => { lock (tracking) { lock (own) { } } }),
                    Loop(() => Call("RefreshConnection")),
                };
                Fly(peer, () => stop.ElapsedMilliseconds > 2500, 5000, "The loops did not end");
                Require(threads.All(thread => thread.Join(5000)), "The locks of the termination and of the output made a deadlock");
                Require(peer.ModeCommands >= 2 && !request.IsCompleted, "The termination did not go on during the lock test: " +
                    peer.ModeCommands + " frames; " + peer.Status);
                peer.LoseModes = 0;
                Require(Fly(peer, request) == Seen, "Wrong end after the lock test: " + request.Result);
            }
        }
        finally { changed.GetRemoveMethod(true).Invoke(null, new object[] { handler }); }
        Console.WriteLine("PASS no NOMAD lock holds the termination and no lock order makes a deadlock");
    }

    private static void CardScenarios()
    {
        var widgetType = typeof(NOMADConfig).Assembly.GetType("NOMAD.MissionPlanner.TerminationWidget", true);
        string review = (string)widgetType.GetMethod("ReviewText", HiddenStatic).Invoke(null, new object[] { "Synthetic (system 201)" });
        Require(review.Contains("Synthetic (system 201)") && review.Contains("repeats the command for up to 10 s") &&
            review.Contains("change of mode ends this"), "The review did not tell about the repeats: " + review);
        using var peer = new Peer(initial => initial.LoseModes = 1);
        SynchronizationContext.SetSynchronizationContext(new WindowsFormsSynchronizationContext());
        int confirmations = 0;
        using var widget = (IDisposable)Activator.CreateInstance(widgetType, HiddenInstance, null, new object[] { peer.ControllerInstance,
            CancellationToken.None, (Func<bool>)(() => true),
            (Func<IWin32Window, string, DialogResult>)((owner, target) => { confirmations++; return DialogResult.OK; }) }, null);
        var status = (System.Windows.Controls.TextBlock)widgetType.GetField("_status", HiddenInstance).GetValue(widget);
        void Update(bool left, bool right, long now) => widgetType.GetMethod("SampleState", HiddenInstance)
            .Invoke(widget, new object[] { true, left, right, now });
        void Gesture(long now) { Update(false, false, now); Update(true, false, now + 10); Update(true, true, now + 20); Update(false, false, now + 30); }
        void Tick() => widgetType.GetMethod("Sample", HiddenInstance).Invoke(widget, new object[] { null, EventArgs.Empty });
        RefreshHeartbeat(peer, "OK");
        Task pending;
        using (new Held(peer.Connection.writelock))
        {
            Gesture(0);
            pending = (Task)widgetType.GetProperty("PendingReview", HiddenInstance).GetValue(widget);
            Fly(peer, () => { Tick(); return status.Text == Stalled; }, 1000, "The card did not show the stalled link: " + status.Text);
            Gesture(100);
            Require(confirmations == 1 && status.Text == Stalled, "A second gesture opened a second confirmation during the request");
        }
        Fly(peer, () => peer.ModeCommands == 1, 5000, "The first frame did not follow the stall");
        peer.Pump(200); Tick();
        Require(status.Text == "TERMINATE sent (1 time), not confirmed. NOMAD sends it each second.",
            "The card did not show the frame that went out: " + status.Text);
        Fly(peer, () => { Application.DoEvents(); return pending.IsCompleted; }, 5000, "The review did not end");
        Tick();
        Require(peer.ModeCommands == 2 && status.Text == "Observed · reboot required", "Wrong card after the request: " + status.Text);
        Console.WriteLine("PASS Dashboard card shows each state of the request and accepts no second gesture");
    }

    // The page of the request can close. A different card shows the request, and the operator gets the result.
    private static void PageChangeScenarios()
    {
        var previous = NotificationService.Shared;
        var service = NotificationService.Shared = new NotificationService();
        SynchronizationContext.SetSynchronizationContext(new WindowsFormsSynchronizationContext());
        // A complete gesture. Returns the task of the review.
        Task Gesture(IDisposable widget)
        {
            long time = 0;
            foreach (var (left, right) in new[] { (false, false), (true, false), (true, true), (false, false) })
            { Widget.GetMethod("SampleState", HiddenInstance).Invoke(widget, new object[] { true, left, right, time += 100 }); }
            return (Task)Widget.GetProperty("PendingReview", HiddenInstance).GetValue(widget);
        }
        void End(Peer peer, Task review) => Fly(peer, () => { Application.DoEvents(); return review.IsCompleted; }, RepeatMs + 4000, "The review did not end");
        try
        {
            foreach (bool observed in new[] { true, false })
            {
                using var peer = new Peer(initial => initial.LoseModes = observed ? 1 : 1000);
                var closed = Card(peer, (owner, target) => DialogResult.OK);
                Task review = Gesture(closed);
                Fly(peer, () => peer.ModeCommands == 1, 5000, "The first frame did not go out");
                closed.Dispose();
                int confirmations = 0;
                using var widget = Card(peer, (owner, target) => { confirmations++; return DialogResult.OK; });
                Fly(peer, 200);
                Require(CardText(widget) == "TERMINATE sent (1 time), not confirmed. NOMAD sends it each second.",
                    "A new card did not show the request that runs: " + CardText(widget));
                Gesture(widget);
                Require(confirmations == 0, "A new card opened a second review during a request");
                if (!observed) { peer.SendHeartbeat(9); peer.Pump(100); }
                End(peer, review);
                var notice = service.Notifications.First();
                Require(notice.Severity == (observed ? NotificationSeverity.Warning : NotificationSeverity.Critical) && (observed ? notice.Message == Seen :
                    notice.Message.StartsWith("TERMINATE sent (1 time), not confirmed. Stopped: the aircraft changed its mode to Land.")),
                    "The result of a closed page did not reach the operator: " + notice.Severity + " " + notice.Message);
            }
            Require(service.Notifications.Count == 2, "Two results gave " + service.Notifications.Count + " notifications");
            using (var peer = new Peer())
            {
                IDisposable widget = null;
                widget = Card(peer, (owner, target) => { widget.Dispose(); return DialogResult.OK; });
                End(peer, Gesture(widget));
                var notice = service.Notifications.First();
                Require(peer.ModeCommands == 0 && notice.Severity == NotificationSeverity.Critical &&
                    notice.Message == "No TERMINATE sent: the page closed before OK." + Advice, "OK on a closed page gave no advice: " + notice.Message);
            }
        }
        finally { NotificationService.Shared = previous; service.Dispose(); }
        Console.WriteLine("PASS a page change does not hide a request or its result");
    }
}
