// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Reflection;
using System.Runtime.CompilerServices;
using System.Threading;
using System.Threading.Tasks;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    // One confirmed termination: direct writes, also on a busy link, until the aircraft shows TERMINATE or a check ends
    // the request. The first write starts at once after OK, also while a different request waits for its answer. Only an old
    // state holds it back, 1.5 s at most: see StateIsOld. Mission Planner's command with ACK is not used:
    // it repeats without the checks of NOMAD, and it takes the ACK of each mode command as its own. Only the heartbeat
    // shows that the aircraft terminates.
    internal sealed partial class TerminationController
    {
        // How long NOMAD repeats a termination that is not confirmed. The review text shows this time.
        internal const int RepeatSeconds = 10;
        internal const string ObservedText = "TERMINATE observed. Reboot required.", Advice =
            " Look at the aircraft. The radio is the direct way. For a new request, make the gesture again.";
        private const int GapMs = 900, PollMs = 10, QuietMs = 100, StateMs = 1500;

        // The clock of the request whose first write did not end yet.
        private static Stopwatch _firstFrame;
        // From OK to the end of the first write, or to the end of a request without one. An obstacle batch stops for it. Its
        // reader can hold Mission Planner's write lock or OutputController.Gate, so this takes no lock. The time limit does not
        // need a thread that can hang.
        internal static bool FirstFrameWaits => Volatile.Read(ref _firstFrame)?.ElapsedMilliseconds < RepeatSeconds * 1000;
        private static void EndFirstFrame(Stopwatch sinceOk) => Interlocked.CompareExchange(ref _firstFrame, null, sinceOk);

        private sealed class Request
        {
            internal OutputController.NativeTarget Target;
            internal long Revision;
            internal uint Mode;
            internal uint? ModeBefore, ModeAfter;
            internal readonly Stopwatch SinceOk;
            internal List<KeyValuePair<int, string>> ModeNames;
            // Milliseconds after OK. Since when the writer waits for the link, or hangs in an older write: only for the text.
            internal long? Waiting = 0;
            // Since when the first write waits for a new state, and the new heartbeats before that. It waits one time.
            internal long? StateWait;
            internal bool StateRead;
            // The last write, and the new heartbeats at its end. A repeat is the answer to a later one.
            internal long LastWrite, Heartbeats;
            // Started: writes that began, so the aircraft can get them. Sent: writes that ended on an open link. The link can
            // still lose them, and UDP reports no error.
            internal int Started, Sent;
            // Milliseconds after OK, for the log: the request is there, the writer is awake, the first write has the write lock,
            // its checks are done.
            internal double Accepted;
            internal double? Woke, Locked, Checked;
            internal bool Writing, Refused, Observed, Finished;
            // Why no more writes go out. Null: the request runs.
            internal string End;
            internal readonly TaskCompletionSource<string> Outcome =
                new TaskCompletionSource<string>(TaskCreationOptions.RunContinuationsAsynchronously);
            internal Request(Stopwatch sinceOk) { SinceOk = sinceOk; }
        }
        // The last request. A new one starts only after the end of this one.
        private Request _request;
        // Both threads start before the review opens, so OK starts no thread: on a loaded PC that can take seconds. They wait
        // for a confirmed request, and RequestAsync is the only place that makes one.
        // The writer is the one thread that can write. It can hang in a stalled link longer than its request; then it serves
        // the next request of the same connection. A different connection gets a new writer, and the old one writes nothing more.
        private Thread _writer, _watcher;
        private MAVLinkInterface _writerConnection;
        // Not constant for the tests.
        private static Action<Thread> StartThread = thread => thread.Start();

        // Ends with the text for the operator, 10 s after the call at the latest, or 11 s if a driver hangs. Takes no lock that
        // can wait for the link or the disk: the first write starts at once.
        internal Task<string> RequestAsync(long generation, uint mode)
        {
            var sinceOk = Stopwatch.StartNew();
            // A second request does not replace the first one.
            if (!FirstFrameWaits) { Volatile.Write(ref _firstFrame, sinceOk); }
            Request request = null;
            bool runs;
            try
            {
                lock (_gate)
                {
                    runs = _busy || Running;
                    if (!runs && _bindingRevision == generation && CanSend(_target, mode))
                    {
                        request = _request = new Request(sinceOk)
                        {
                            Target = _target, ModeNames = _modeNames, Revision = generation, Mode = mode, ModeBefore = _observedMode,
                            Accepted = sinceOk.Elapsed.TotalMilliseconds,
                        };
                        _busy = true; _outcome = null;
                        Monitor.PulseAll(_gate);
                    }
                    _reviewing = false;
                }
            }
            finally { if (request == null) { EndFirstFrame(sinceOk); } }
            if (request == null)
            {
                return Task.FromResult(runs ? "No second request: a TERMINATE request runs. The Terminate card shows its state." :
                    "No TERMINATE sent: aircraft, support or input changed." + Advice);
            }
            // A driver of the link that hangs can hold both threads. The operator gets an answer, and a new request can start.
            Task.Delay(RepeatSeconds * 1000 + 1000).ContinueWith(_ =>
            {
                lock (_gate) { request.End ??= "the driver of the link does not answer"; }
                Finish(request);
            }, TaskScheduler.Default);
            // They run already, unless their start failed before the review.
            try { StartThreads(); }
            catch (Exception error)
            {
                Log.Warn("A termination thread did not start: " + error.GetType().Name);
                // The writer does each check too. Without the watch, only the end can come later, at the time limit.
                bool writes;
                lock (_gate)
                {
                    writes = _writer != null;
                    if (!writes) { request.End ??= "NOMAD could not start a thread (" + error.GetType().Name + ")"; }
                }
                if (!writes) { Finish(request); }
            }
            return request.Outcome.Task;
        }

        private void StartThreads()
        {
            Thread writer = null, watcher = null;
            Thread New(ThreadStart work, string name) =>
                new Thread(work) { IsBackground = true, Name = name, Priority = ThreadPriority.Highest };
            lock (_gate)
            {
                var connection = Running ? _request.Target.Connection : _target?.Connection;
                if (connection != null && (_writer == null || _writerConnection != connection))
                {
                    writer = _writer = New(WriteRequests, "NOMAD termination");
                    _writerConnection = connection;
                    // An old writer and an old watch end.
                    _watcher = null;
                    Monitor.PulseAll(_gate);
                }
                // The same priority: a slower thread that holds _gate would hold the writer back.
                if (_watcher == null) { watcher = _watcher = New(WatchRequests, "NOMAD termination watch"); }
            }
            try
            {
                if (writer != null) { StartThread(writer); writer = null; }
                if (watcher != null) { StartThread(watcher); }
            }
            catch (Exception)
            {
                lock (_gate)
                {
                    if (writer != null && _writer == writer) { _writer = null; }
                    if (watcher != null) { _watcher = null; }
                }
                throw;
            }
        }

        private void WriteRequests()
        {
            // The runtime compiles a method at its first call. That must not happen after OK.
            Guard.Try("Termination compile", () =>
            {
                foreach (var method in typeof(TerminationController).GetMethods(BindingFlags.Instance | BindingFlags.Static |
                    BindingFlags.NonPublic | BindingFlags.DeclaredOnly))
                { if (!method.ContainsGenericParameters) { RuntimeHelpers.PrepareMethod(method.MethodHandle); } }
            }, Guard.LogOnly);
            while (true)
            {
                Request request;
                lock (_gate)
                {
                    while (_writer == Thread.CurrentThread && !_disposed && !Running) { Monitor.Wait(_gate); }
                    if (_writer != Thread.CurrentThread || _disposed) { return; }
                    request = _request;
                    request.Woke ??= request.SinceOk.Elapsed.TotalMilliseconds;
                }
                // The first look needs no write lock, so a request that waits for a heartbeat does not disturb other writers.
                int? unread = WaitingBytes(request.Target.Connection);
                bool due;
                lock (_gate) { due = MayWrite(request, unread); request.Waiting = null; }
                if (!due || !Write(request)) { Thread.Sleep(PollMs); }
            }
        }

        // False: a check held the write back.
        private bool Write(Request request)
        {
            var connection = request.Target.Connection;
            bool started = false, sent = false;
            lock (_gate) { request.Waiting = request.SinceOk.ElapsedMilliseconds; }
            try
            {
                // Mission Planner holds this lock for each write. The checks run in it, so a frame never goes out with checks
                // that are older than the wait for a stalled link. Only _gate is taken in it: see OutputController.Gate.
                // Mission Planner calls the readers of LinkPackets.Sent after it released the lock. Here this thread still
                // holds it, so for this frame they run in it. FlightCommand and OutputController have one, and they take no lock for it.
                lock (connection.writelock)
                {
                    double locked = request.SinceOk.Elapsed.TotalMilliseconds;
                    int? unread = WaitingBytes(connection);
                    lock (_gate)
                    {
                        if (!MayWrite(request, unread)) { return false; }
                        request.LastWrite = request.SinceOk.ElapsedMilliseconds;
                        if (request.Started++ == 0) { request.Locked = locked; request.Checked = request.SinceOk.Elapsed.TotalMilliseconds; }
                        request.Writing = started = true;
                    }
                    connection.sendPacket(new MAVLink.mavlink_command_long_t
                    {
                        target_system = request.Target.System, target_component = request.Target.Component,
                        command = (ushort)MAVLink.MAV_CMD.DO_SET_MODE,
                        param1 = (float)MAVLink.MAV_MODE_FLAG.CUSTOM_MODE_ENABLED, param2 = request.Mode,
                    }, request.Target.System, request.Target.Component);
                    // Mission Planner hides the fault of a link that closed.
                    sent = request.Target.IsUnchanged;
                }
            }
            catch (Exception error) { Log.Warn("Termination write failed: " + error.Message); }
            finally
            {
                lock (_gate)
                {
                    if (started) { request.Heartbeats = _newHeartbeats; }
                    // After a write that failed, no complete command went out, so the other writers still give way.
                    if (sent) { EndFirstFrame(request.SinceOk); }
                    request.Waiting = null;
                    request.Writing = false;
                    if (sent) { request.Sent++; }
                    // From the end, so that Mission Planner has time to read what came during the write.
                    else if (started) { request.LastWrite = request.SinceOk.ElapsedMilliseconds; }
                }
            }
            return started;
        }

        // In _gate, before the write lock and again in it.
        private bool MayWrite(Request request, int? unread)
        {
            Check(request);
            if (request.End != null) { return false; }
            long now = request.SinceOk.ElapsedMilliseconds;
            bool empty = unread <= UnreadBytes;
            // The aircraft possibly got the last command, so a repeat needs a proof that it did not act: a new heartbeat
            // with the old mode, and no data after it that NOMAD does not know.
            if (request.Started > 0)
            {
                // Each write failed, so the aircraft probably got nothing. As for the first command, a lost downlink cannot hold
                // the termination for ever.
                if (request.Sent == 0 && now - request.LastWrite >= StateMs) { return true; }
                return empty && now - request.LastWrite >= GapMs && _newHeartbeats != request.Heartbeats && Age(_newHeartbeat) <= OldMs;
            }
            // The operator confirmed this one. An old state holds it back one time, and a lost downlink cannot hold it for ever.
            if (request.StateRead) { return true; }
            if (request.StateWait == null)
            {
                if (!StateIsOld) { return true; }
                request.StateWait = now;
                request.Heartbeats = _newHeartbeats;
                return false;
            }
            request.StateRead = (empty && _newHeartbeats != request.Heartbeats) || now - request.StateWait >= StateMs;
            return request.StateRead;
        }

        // In _gate: before each write, at each heartbeat and at each look of the watch. The first check that fails ends the
        // request for good. An old heartbeat does not: a request that holds the link, or a lost downlink, makes the
        // heartbeat old while the aircraft is there.
        private void Check(Request request)
        {
            if (request.End != null) { return; }
            bool bound = ReferenceEquals(_target, request.Target);
            string problem = CurrentProblem;
            // First: a fixed wing disarms at once after the entry, and that is not a reason to stop.
            if (bound && _mode == request.Mode && ObservedNow) { request.Observed = true; request.End = "observed"; }
            else if (!bound || _bindingRevision != request.Revision || !request.Target.IsUnchanged)
            { request.End = "the aircraft, the link, the profile or a setting changed"; }
            else if (problem != null) { request.End = "the aircraft refuses TERMINATE: " + problem; }
            else if (_mode != request.Mode) { request.End = "the TERMINATE mode of the aircraft changed"; }
            else if (request.SinceOk.ElapsedMilliseconds >= RepeatSeconds * 1000)
            {
                request.End = (request.Started > 0 ? "no confirmation" : "the link was not free for a write") + " in " + RepeatSeconds + " s" +
                    (Old ? ", last heartbeat " + HeartbeatAge + " s ago" : "");
            }
            else if (!_armed) { request.End = "the aircraft disarmed"; }
            // A pilot, a failsafe or a mission can change the mode. NOMAD cannot know which, so each change ends the request.
            else if (_observedMode != request.ModeBefore)
            { request.ModeAfter = _observedMode; request.End = "the aircraft changed its mode"; }
        }

        // Runs during a review and a request. The writer can hang in a stalled link, so the end does not need it.
        private void WatchRequests()
        {
            long emptySince = 0;
            while (true)
            {
                Request request;
                MAVLinkInterface connection;
                lock (_gate)
                {
                    while (_watcher == Thread.CurrentThread && !_disposed && !_reviewing && _request?.Finished != false)
                    { emptySince = 0; Monitor.Wait(_gate); }
                    if (_watcher != Thread.CurrentThread) { return; }
                    request = _request?.Finished == false ? _request : null;
                    if (_disposed && request == null) { return; }
                    if (request != null) { Check(request); }
                    connection = _target?.Connection;
                }
                if (request?.End != null) { Finish(request); }
                // From before the look: a packet can come after it, also when this thread then waits for the CPU.
                long looked = Stopwatch.GetTimestamp();
                emptySince = !(WaitingBytes(connection) <= UnreadBytes) ? 0 : emptySince == 0 ? looked : emptySince;
                // The packet that Mission Planner read last can still be on its way to Observe.
                if (emptySince != 0 && Age(emptySince) >= QuietMs) { Volatile.Write(ref _lastEmpty, looked); }
                Thread.Sleep(PollMs);
            }
        }

        private void Finish(Request request)
        {
            EndFirstFrame(request.SinceOk);
            string mode = request.ModeAfter is uint after ? " to " + (request.ModeNames?.FirstOrDefault(item => item.Key == after).Value ??
                "mode " + after) : "", text;
            lock (_gate)
            {
                // The watch, a failed start of a thread and the time limit can be here at the same time.
                if (request.Finished) { return; }
                request.Finished = true;
                text = EndText(request, mode);
                // The heartbeat shows an observed termination, and that ends with a reboot.
                if (ReferenceEquals(_target, request.Target)) { _busy = false; _outcome = request.Observed ? null : text; }
            }
            request.Outcome.TrySetResult(text);
            Log.Info(text + $" Times after OK in ms: request {request.Accepted:0.0}, writer {request.Woke:0.0}, " +
                $"link {request.Locked:0.0}, first write {request.Checked:0.0}, state read again at {request.StateWait}.");
        }

        private string OldHeartbeat => Old ? " Last heartbeat " + HeartbeatAge + " s ago." : "";

        private static string Written(Request request) => request.Sent == 0 ? "TERMINATE possibly sent, not confirmed." :
            "TERMINATE sent (" + request.Sent + (request.Sent == 1 ? " time" : " times") + "), not confirmed.";

        // The card shows this text, and it has space for 10 short lines.
        private string RunText(Request request)
        {
            string old = Old ? " Heartbeat " + HeartbeatAge + " s old" : "", link =
                request.SinceOk.ElapsedMilliseconds - request.Waiting > QuietMs ? " The link does not take data." :
                request.StateWait.HasValue && request.Started == 0 ? " NOMAD reads the state again." : null;
            if (request.Started == 0)
            { return "TERMINATE not sent yet." + link + (old == "" ? "" : old + "."); }
            return Written(request) + (request.Refused ? " A command was refused." : "") +
                (link ?? (old == "" ? " NOMAD repeats it." : old + (request.Sent == 0 ? ". NOMAD tries again." : ", NOMAD waits.")));
        }

        private static string EndText(Request request, string mode)
        {
            if (request.Observed) { return ObservedText; }
            return (request.Started == 0 ? "No TERMINATE sent: " + request.End + mode + "." :
                Written(request) + (request.Refused ? " The aircraft refused a mode command." : "") + " Stopped: " + request.End + mode +
                ". The aircraft possibly did not terminate.") + Advice;
        }
    }
}
