// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using System.Linq;
using System.Reflection;
using System.Runtime.CompilerServices;
using System.Threading;
using System.Threading.Tasks;
using MissionPlanner;
using ModeNames = MissionPlanner.ArduPilot.Common;

namespace NOMAD.MissionPlanner
{
    // One confirmed termination: direct writes, also on a busy link, until the aircraft shows TERMINATE or a check ends
    // the request. The first write starts at once after OK, also while a different request waits for its answer. Only a write
    // that stalls holds it back, and then NOMAD reads the state again first. Mission Planner's command with ACK is not used:
    // it repeats without the checks of NOMAD, and it takes the ACK of each mode command as its own. Only the heartbeat
    // shows that the aircraft terminates.
    internal sealed partial class TerminationController
    {
        // How long NOMAD repeats a termination that is not confirmed. The review text shows this time.
        internal const int RepeatSeconds = 10;
        internal const string ObservedText = "TERMINATE observed. Reboot required.", Advice =
            " Look at the aircraft. The radio is the direct way. For a new request, make the gesture again.";
        private const int WriteIntervalMs = 1000, PollMs = 10, QuietMs = 100;
        // Mission Planner's one reader thread also writes its own heartbeat, so it reads nothing while a write stalls. The
        // mode that a pilot selects in that time waits in the buffer of the link, or is lost if the buffer is full. A buffered
        // heartbeat gets the time when it is read, so its age does not show this: the wait for the link does.
        private const int StallMs = 300, DrainMs = 100, StateMs = 1500;
        // Mission Planner leaves up to this many bytes unread until more come.
        private const int UnreadBytes = 10;

        private sealed class Request
        {
            internal OutputController.NativeTarget Target;
            internal MAVState Mav;
            internal long Revision;
            internal uint Mode;
            internal uint? ModeBefore, ModeAfter;
            internal readonly Stopwatch SinceOk;
            internal long NextWrite;
            // Since when the next write waits for the link, or runs. The first one waits from OK. Null: no write waits.
            internal long? Waiting = 0;
            // Since when the request waits for a new state after a stall, and since when the old packets are read.
            internal long? Stale, Drained;
            internal long HeartbeatsBefore;
            // The state was read again, and no write started since then.
            internal bool Renewed;
            // Started: writes that began, so the aircraft can get them. Sent: writes that ended on an open link. The link can
            // still lose them, and UDP reports no error.
            internal int Started, Sent;
            // Milliseconds after OK, for the log: the request is there, the writer is awake, the first write has the write lock,
            // its checks are done.
            internal double Accepted;
            internal double? Woke, Locked, Checked;
            internal bool Writing, Refused, Observed, HoldsSafes = true;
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
        // The heartbeats of the aircraft that Mission Planner read.
        private long _heartbeats;

        // Ends with the text for the operator, 10 s after the call at the latest. Takes no lock that can wait for the link
        // or the disk: the first write starts at once.
        internal Task<string> RequestAsync(long generation, uint mode)
        {
            var sinceOk = Stopwatch.StartNew();
            OutputController.BeginTermination();
            Request request;
            bool runs;
            lock (_gate)
            {
                runs = _busy || Running;
                bool valid = !runs && _bindingRevision == generation && CanSend(_target, mode);
                request = !valid ? null : new Request(sinceOk)
                {
                    Target = _target, Mav = _mav, Revision = generation, Mode = mode, ModeBefore = _observedMode,
                    Accepted = sinceOk.Elapsed.TotalMilliseconds,
                };
                if (valid) { _request = request; _busy = true; _outcome = null; Monitor.PulseAll(_gate); }
            }
            if (request == null)
            {
                OutputController.EndTermination();
                return Task.FromResult(runs ? "No second request: a TERMINATE request runs. The Terminate card shows its state." :
                    "No TERMINATE sent: aircraft, support or input changed." + Advice);
            }
            // They run already, unless their start failed before the review.
            try { StartThreads(); }
            catch (Exception error)
            {
                lock (_gate) { request.End ??= "NOMAD could not start a thread (" + error.GetType().Name + ")"; }
                Finish(request);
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
                    // An old writer ends.
                    Monitor.PulseAll(_gate);
                }
                // The same priority: a slower thread that holds _gate would hold the writer back.
                if (_watcher == null) { watcher = _watcher = New(WatchRequests, "NOMAD termination watch"); }
            }
            try { writer?.Start(); writer = null; watcher?.Start(); }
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
                long wait;
                lock (_gate)
                {
                    while (_writer == Thread.CurrentThread && !_disposed && !Running) { Monitor.Wait(_gate); }
                    if (_writer != Thread.CurrentThread || _disposed) { return; }
                    request = _request;
                    request.Woke ??= request.SinceOk.Elapsed.TotalMilliseconds;
                    wait = request.NextWrite - request.SinceOk.ElapsedMilliseconds;
                }
                if (!StateIsNew(request) || wait > 0 || !Write(request)) { Thread.Sleep(PollMs); }
            }
        }

        // After a stall: Mission Planner read what was in the buffer, and then one more heartbeat came. A full buffer can have
        // lost the last mode, so an empty one is not sufficient. Without a heartbeat (the downlink is lost too), the last
        // known state is sufficient after StateMs, as for each first write.
        private bool StateIsNew(Request request)
        {
            if (request.Stale == null) { return true; }
            bool empty = false;
            try { empty = request.Target.Connection.BaseStream.BytesToRead <= UnreadBytes; }
            // The link closes. The checks before the write find that.
            catch (Exception) { }
            lock (_gate)
            {
                long now = request.SinceOk.ElapsedMilliseconds;
                if (empty) { request.Drained ??= now; }
                // The last packet from the buffer can still be on its way to Observe.
                if (request.Drained == null || now - request.Drained < DrainMs) { request.HeartbeatsBefore = _heartbeats; }
                if (_heartbeats == request.HeartbeatsBefore && now - request.Stale < StateMs) { return false; }
                request.Stale = request.Drained = null;
                request.Renewed = true;
                return true;
            }
        }

        // In _gate. True: the write waited for the link or stalled in it, so the state is possibly old. After a new state the
        // limit is higher: other writers that use the whole link must not hold the termination back for ever.
        private static bool Stalled(Request request)
        {
            long now = request.SinceOk.ElapsedMilliseconds;
            if (now - request.Waiting <= (request.Renewed ? StateMs : StallMs)) { return false; }
            request.Stale = now;
            return true;
        }

        // False: a stall or a check held the write back.
        private bool Write(Request request)
        {
            var connection = request.Target.Connection;
            bool started = false, sent = false;
            lock (_gate) { request.Waiting ??= request.SinceOk.ElapsedMilliseconds; }
            try
            {
                // Mission Planner holds this lock for each write. The checks run in it, so a frame never goes out with checks
                // that are older than the wait for a stalled link. Only _gate is taken in it: see OutputController.Gate.
                // Mission Planner calls the readers of LinkPackets.Sent after it released the lock. Here this thread still
                // holds it, so for this frame they run in it, and they take no lock.
                lock (connection.writelock)
                {
                    double locked = request.SinceOk.Elapsed.TotalMilliseconds;
                    lock (_gate)
                    {
                        if (Stalled(request) || !MayWrite(request)) { return false; }
                        request.Renewed = false;
                        request.NextWrite = request.SinceOk.ElapsedMilliseconds + WriteIntervalMs;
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
                    if (started) { Stalled(request); }
                    request.Waiting = null;
                    request.Writing = false;
                    if (sent) { request.Sent++; }
                }
                if (started) { LetSafesGo(request); }
            }
            return started;
        }

        // From OK to the end of the first write, or to the end of the request, NOMAD starts no other command.
        private void LetSafesGo(Request request)
        {
            lock (_gate)
            {
                if (!request.HoldsSafes) { return; }
                request.HoldsSafes = false;
            }
            OutputController.EndTermination();
        }

        // In _gate, directly before each write and at each look of the watch. The first check that fails ends the request
        // for good. An old heartbeat never holds the first command back: a request that holds the link, or a lost downlink,
        // makes the heartbeat old while the aircraft is there. Without a fresh heartbeat, the repeats wait.
        private bool MayWrite(Request request)
        {
            if (request.End != null) { return false; }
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
                    (Fresh ? "" : ", last heartbeat " + HeartbeatAge + " s ago");
            }
            else if (!Fresh && request.Started > 0) { return false; }
            else if (!_armed) { request.End = "the aircraft disarmed"; }
            // A pilot, a failsafe or a mission can change the mode. NOMAD cannot know which, so each change ends the request.
            else if (_observedMode != request.ModeBefore)
            { request.ModeAfter = _observedMode; request.End = "the aircraft changed its mode"; }
            return request.End == null;
        }

        // The writer can hang in a stalled link, so the state and the end do not need it.
        private void WatchRequests()
        {
            Request request = null;
            while (true)
            {
                lock (_gate)
                {
                    while (!_disposed && ReferenceEquals(_request, request)) { Monitor.Wait(_gate); }
                    if (ReferenceEquals(_request, request)) { return; }
                    request = _request;
                }
                while (true)
                {
                    lock (_gate) { MayWrite(request); if (request.End != null) { break; } }
                    Thread.Sleep(PollMs);
                }
                Finish(request);
            }
        }

        private void Finish(Request request)
        {
            // The mode names can come from the disk.
            string mode = request.ModeAfter.HasValue ? " to " + ModeName(request.Mav, request.ModeAfter.Value) : "";
            string text;
            lock (_gate)
            {
                text = EndText(request, mode);
                if (ReferenceEquals(_target, request.Target)) { _busy = false; _outcome = text; }
            }
            LetSafesGo(request);
            Log.Info(text + $" Times after OK in ms: request {request.Accepted:0.0}, writer {request.Woke:0.0}, " +
                $"link {request.Locked:0.0}, first write {request.Checked:0.0}.");
            request.Outcome.TrySetResult(text);
        }

        private static string ModeName(MAVState mav, uint mode)
        {
            try
            {
                string name = ModeNames.getModesList(mav.cs.firmware)?.FirstOrDefault(item => item.Key == mode).Value;
                if (!string.IsNullOrEmpty(name)) { return name; }
            }
            catch (Exception) { }
            return "mode " + mode;
        }

        private string OldHeartbeat => Fresh ? "" : " Last heartbeat " + HeartbeatAge + " s ago.";

        private static string Written(Request request) => request.Sent == 0 ? "TERMINATE possibly sent, not confirmed." :
            "TERMINATE sent (" + request.Sent + (request.Sent == 1 ? " time" : " times") + "), not confirmed.";

        // The card shows this text, and it has space for 10 short lines.
        private string RunText(Request request)
        {
            string old = Fresh ? "" : " Heartbeat " + HeartbeatAge + " s old", link =
                request.Stale.HasValue ? " NOMAD reads the state again." :
                request.SinceOk.ElapsedMilliseconds - request.Waiting > QuietMs ? " The link does not take data." : null;
            if (request.Started == 0 || (request.Sent == 0 && request.Writing))
            { return "TERMINATE not sent yet." + link + (old == "" ? "" : old + "."); }
            return Written(request) + (request.Refused ? " A command was refused." : "") +
                (link ?? (old == "" ? " NOMAD sends it each second." : old + ", NOMAD waits."));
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
