// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Linq;
using System.Threading;
using NOMAD.MissionPlanner;

// The output lock comes before the tracking lock of a player. Each wait has a limit, and a limit gives the stacks.
internal static partial class VideoLifetimeTests
{
    private static object OutputLock => typeof(OutputController).GetField("Gate",
        System.Reflection.BindingFlags.Static | System.Reflection.BindingFlags.NonPublic).GetValue(null);

    private static void LostTargetDuringGimbalRequest() =>
        TargetEndDuringGimbalRequest(null, "Fly follow stopped: Target lost; select again");

    private static void FailedTrackerDuringGimbalRequest() =>
        TargetEndDuringGimbalRequest(TrackerFault, "Fly follow stopped: the tracker failed. Select the target again");

    // A gimbal request checks its input in the output lock while the UI thread, in the tracking lock, ends fly follow.
    // targetFault: null, or the reason that the session has when the sample arrives.
    private static void TargetEndDuringGimbalRequest(string targetFault, string expected)
    {
        using (var flight = new FlyingCommand(true))
        {
            flight.Fly(false);
            var player = flight.Player;
            var session = GetField<VideoSession>(player, "_session");
            object output = OutputLock, tracking = GetField<object>(player, "_visionGate");
            object video = GetField<object>(session, "_gate");
            long now = Stopwatch.GetTimestamp();
            SetField(player, "_selectedRegion", new RectangleF(40, 30, 20, 20));
            SetField(player, "_tracking", true);
            SetField(player, "_latestReceivedTicks", now);
            SetField(session, "_targetFault", targetFault);
            long revision = GetField<long>(player, "_trackingRevision"), sequence = GetField<long>(player, "_latestSequence");
            var guard = typeof(EmbeddedVideoPlayer).GetMethod("TrackingInputCurrent", Private);
            var update = typeof(EmbeddedVideoPlayer).GetMethod("UpdateVisionSample", Private);
            var lost = new VideoTrackingSample(new Size(100, 80), sequence + 1, session.Generation, now, DateTime.UtcNow,
                new VideoRegionResult(GetField<long>(player, "_regionRevision"), VisualTrackingMode.Object,
                new VisualTrackingResult(VisualTrackingState.Lost, "Target lost; select again")));
            var ui = Thread.CurrentThread;
            var inGuard = new ManualResetEventSlim();
            int calls = 0;
            string fault = null;
            bool InputCurrent()
            {
                // The first call is the one of the caller. The second one comes just before the send.
                if (Interlocked.Increment(ref calls) != 2) { return true; }
                if (!Monitor.IsEntered(output)) { fault = "the input check did not run in the output lock"; }
                // The lost sample reads the video session in the tracking lock, so this stops the UI thread there.
                lock (video)
                {
                    inGuard.Set();
                    if (!SpinWait.SpinUntil(() => IsTaken(tracking), 10000))
                    { fault = "the UI thread did not take the tracking lock: " + StackOf(ui); return false; }
                }
                // The real check waits for this lock without a limit.
                if (!Monitor.TryEnter(tracking, 10000))
                {
                    fault = "DEADLOCK. UI thread, in the tracking lock: " + StackOf(ui) +
                        ". Gimbal request, in the output lock: " + StackOf(null);
                    return false;
                }
                try { return (bool)guard.Invoke(player, new object[] { revision, sequence, null }); }
                finally { Monitor.Exit(tracking); }
            }
            var request = new Thread(() => OutputController.SendGimbalTargetAsync(2, 0, 0, 0,
                OutputController.Generation, InputCurrent).GetAwaiter().GetResult()) { IsBackground = true };
            request.Start();
            Check(inGuard.Wait(10000), "The gimbal request did not reach its second input check");
            update.Invoke(player, new object[] { lost });
            if (!request.Join(15000)) { Check(false, "The gimbal request did not end: " + StackOf(request)); }
            string end = GetField<string>(player, "_trackingEnd");
            Check(end == (targetFault != null ? null : "Gimbal tracking stopped: Target lost. Select the target again."),
                "The status bar has a different reason for the end of the gimbal tracking: " + end);
            Check(fault == null, "A lost target during a gimbal request: " + fault);
            flight.ReadAll();
            flight.CheckHold(1, "A lost target during a gimbal request");
            Check(flight.Status.StartsWith(expected), "Fly follow gives a different reason: " + flight.Status);
        }
    }

    // The media worker ends while the UI thread is between its first check of the target and a later branch. This holds the
    // UI thread there: the first check needs only the session, and the next one needs the tracking lock.
    private static void FaultDuringStatusUpdate()
    {
        const string fault = "Tracking stopped: the media worker stopped (test cause).";
        var wrong = new List<string>();
        foreach (string branch in new[] { "tracking", "verified target", "target that was verified", "new target" })
        {
            using (var flight = new FlyingCommand(true))
            {
                flight.Fly(false);
                var player = flight.Player; var session = GetField<VideoSession>(player, "_session");
                object tracking = GetField<object>(player, "_visionGate");
                SetField(player, "_selectedRegion", new RectangleF(40, 30, 20, 20));
                SetField(player, "_tracking", branch == "tracking");
                SetField(player, "_trackingVideoGeneration", -1L);
                SetField(player, "_regionReady", branch == "verified target");
                SetField(player, "_selectionInitialized", branch == "target that was verified");
                SetField(player, "_selectionStartedTicks", 1L);
                var ui = Thread.CurrentThread;
                var held = new ManualResetEventSlim(); bool started = false, waited = false;
                var worker = new Thread(() =>
                {
                    lock (tracking)
                    {
                        held.Set();
                        waited = SpinWait.SpinUntil(() => Volatile.Read(ref started) &&
                            (ui.ThreadState & System.Threading.ThreadState.WaitSleepJoin) != 0, 10000);
                        SetField(session, "_targetFault", fault);
                    }
                }) { IsBackground = true };
                worker.Start();
                Check(held.Wait(10000), "The other thread did not take the tracking lock");
                Volatile.Write(ref started, true);
                typeof(EmbeddedVideoPlayer).GetMethod("UpdateVisionStatus", Private).Invoke(player, null);
                Check(worker.Join(15000) && waited, "The UI thread did not wait for the tracking lock");
                if (!flight.Status.StartsWith("Fly follow stopped: the media worker stopped (test cause);", StringComparison.Ordinal))
                { wrong.Add("With a " + branch + ": " + flight.Status); continue; }
                flight.ReadAll();
                flight.CheckHold(1, "The end of the media worker with a " + branch);
            }
        }
        Check(wrong.Count == 0, string.Join(Environment.NewLine, wrong));
    }

    // A gimbal request that ends after its target: the first cause stays the reason of fly follow.
    private static void GimbalRequestEndsAfterItsTarget()
    {
        const string request = "Gimbal request not confirmed; select again before retrying";
        foreach (var (fault, expected) in new[] { (null, request), (TrackerFault, "the tracker failed. Select the target again") })
        {
            using (var flight = new FlyingCommand(true))
            {
                flight.Fly(false);
                SetField(flight.Player, "_selectedRegion", new RectangleF(40, 30, 20, 20));
                SetField(flight.Player, "_tracking", true);
                SetField(flight.Player, "_trackingFeedback", "Observation saved: an older text");
                SetField(GetField<VideoSession>(flight.Player, "_session"), "_targetFault", fault);
                typeof(EmbeddedVideoPlayer).GetMethod("RetireTrackingRequest", Private).Invoke(flight.Player,
                    new object[] { GetField<long>(flight.Player, "_trackingRevision"), request, "the aircraft did not confirm the gimbal command" });
                // A failed tracker has its own text in the status bar.
                string end = fault != null ? null :
                    "Gimbal tracking stopped: the aircraft did not confirm the gimbal command. Select the target again.";
                Check(GetField<string>(flight.Player, "_trackingEnd") == end &&
                    GetField<string>(flight.Player, "_trackingFeedback") == null,
                    "The status bar has a different reason: " + GetField<string>(flight.Player, "_trackingFeedback") + " / " +
                    GetField<string>(flight.Player, "_trackingEnd"));
                Check(flight.Status.StartsWith("Fly follow stopped: " + expected + ";", StringComparison.Ordinal) &&
                    flight.Player.TrackingStatus == (fault ?? request) && !flight.Player.IsTracking,
                    "The request ended with: " + flight.Status + " / " + flight.Player.TrackingStatus);
                flight.ReadAll();
                flight.CheckHold(1, "The end of a gimbal request");
            }
        }
    }

    // Any thread can end a command, also one in the tracking lock, so the end and the write of the hold do not take the
    // output lock. A velocity that the sender already checks (FlightCommand.Write) can wait for that lock, and the hold
    // waits behind it. No thread waits for the sender in that lock, so this wait ends, but it has no time limit. This
    // test has no such velocity: the sender is idle.
    private static void CommandEndNeedsNoOutputLock()
    {
        foreach (string way in new[] { "Operator stop", "Aircraft change" })
        {
            ForBoth(flight =>
            {
                flight.Fly(false);
                object output = OutputLock;
                var ui = Thread.CurrentThread;
                var held = new ManualResetEventSlim(); var ended = new ManualResetEventSlim();
                string fault = null;
                var holder = new Thread(() =>
                {
                    lock (output) { held.Set(); if (!ended.Wait(10000)) { fault = StackOf(ui); } }
                }) { IsBackground = true };
                holder.Start();
                Check(held.Wait(5000), "The other thread did not take the output lock");
                if (way == "Aircraft change") { FlightCommand.OnConnectionChanged(); }
                else
                {
                    typeof(EmbeddedVideoPlayer).GetMethod(flight.Name == "fly follow" ? "StopFlyFollow" : "StopGoTo", Private)
                        .Invoke(flight.Player, new object[] { "operator stop", false });
                }
                // No message pump here: a status update can wait for the output lock.
                bool arrived = SpinWait.SpinUntil(() => flight.HoldTicks != 0, 5000);
                ended.Set();
                Check(holder.Join(15000), "The other thread kept the output lock");
                string state = way + " during " + flight.Name + ", output lock held by another thread: ";
                Check(fault == null, state + "the end waited for the lock: " + fault);
                Check(arrived, state + "the hold did not reach the aircraft: " + flight.Status);
                flight.ReadAll();
                flight.CheckHold(1, way);
            });
        }
    }

    private static bool IsTaken(object gate)
    {
        if (!Monitor.TryEnter(gate)) { return true; }
        Monitor.Exit(gate);
        return false;
    }

    // thread: another thread, or null for the caller.
    private static string StackOf(Thread thread)
    {
        StackTrace stack;
        if (thread == null) { stack = new StackTrace(1, false); }
        else
        {
#pragma warning disable 618  // Only a failed test uses this, and the thread waits then.
            thread.Suspend();
            try { stack = new StackTrace(thread, false); }
            finally { thread.Resume(); }
#pragma warning restore 618
        }
        return string.Join(" < ", stack.GetFrames().Take(14).Select(frame => frame.GetMethod())
            .Select(method => method.DeclaringType?.Name + "." + method.Name));
    }
}
