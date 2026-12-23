// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using MissionPlanner;
using ModeNames = MissionPlanner.ArduPilot.Common;

namespace NOMAD.MissionPlanner
{
    // One confirmed termination: direct writes, also on a busy link, until the aircraft shows TERMINATE or a check ends
    // the request. The first write starts at once after OK, 50 ms at most. Mission Planner's command with ACK is not used:
    // it repeats without the checks of NOMAD, and it takes the ACK of each mode command as its own. Only the heartbeat
    // shows that the aircraft terminates.
    internal sealed partial class TerminationController
    {
        // How long NOMAD repeats a termination that is not confirmed. The review text shows this time.
        internal const int RepeatSeconds = 10;
        private const int WriteIntervalMs = 1000, PollMs = 10, QuietMs = 100;

        private sealed class Request
        {
            internal OutputController.NativeTarget Target;
            internal MAVState Mav;
            internal long Revision;
            internal uint Mode;
            internal uint? ModeBefore, ModeAfter;
            internal readonly Stopwatch SinceOk = Stopwatch.StartNew();
            internal long NextWrite;
            // Started: writes that a link got, or can have got in part. Sent: writes that ended on an open link.
            internal int Started, Sent;
            internal bool Writing, Refused, Observed;
            // Why no more writes go out. Null: the request runs.
            internal string End;
            internal readonly TaskCompletionSource<string> Outcome =
                new TaskCompletionSource<string>(TaskCreationOptions.RunContinuationsAsynchronously);
        }
        // The last request. A new one starts only after the end of this one.
        private Request _request;
        // The one thread that can write. It can hang in a stalled link longer than its request; then it serves the next
        // request of the same connection. A different connection gets a new thread, and the old one writes nothing more.
        private Thread _writer;
        private MAVLinkInterface _writerConnection;

        // Ends with the text for the operator, 10 s after the call at the latest. Takes no lock that can wait for the link
        // or the disk: the first write starts at once.
        internal Task<string> RequestAsync(long generation, uint mode)
        {
            const string changed = "No TERMINATE sent: aircraft, support or input changed.";
            Request request;
            lock (_gate)
            {
                bool valid = !_busy && (_request == null || _request.End != null) && _bindingRevision == generation &&
                    CanSend(_target, mode);
                request = !valid ? null : new Request
                { Target = _target, Mav = _mav, Revision = generation, Mode = mode, ModeBefore = _observedMode };
                if (valid) { _request = request; _busy = true; _outcome = null; }
            }
            if (request == null) { return Task.FromResult(changed); }
            try
            {
                StartWriter(request);
                new Thread(() => Watch(request)) { IsBackground = true, Name = "NOMAD termination watch" }.Start();
            }
            catch (Exception error)
            {
                lock (_gate) { request.End ??= "NOMAD could not start a thread (" + error.GetType().Name + ")"; }
                Finish(request);
            }
            return request.Outcome.Task;
        }

        private void StartWriter(Request request)
        {
            Thread writer;
            lock (_gate)
            {
                if (_writer != null && _writerConnection == request.Target.Connection) { return; }
                writer = new Thread(WriteRequests)
                { IsBackground = true, Name = "NOMAD termination", Priority = ThreadPriority.Highest };
                _writer = writer;
                _writerConnection = request.Target.Connection;
            }
            try { writer.Start(); }
            catch (Exception) { lock (_gate) { if (_writer == writer) { _writer = null; } } throw; }
        }

        private void WriteRequests()
        {
            while (true)
            {
                Request request;
                long wait;
                lock (_gate)
                {
                    request = _request;
                    if (_writer != Thread.CurrentThread) { return; }
                    if (request.End != null) { _writer = null; return; }
                    wait = request.NextWrite - request.SinceOk.ElapsedMilliseconds;
                }
                if (wait > 0 || !Write(request)) { Thread.Sleep(PollMs); }
            }
        }

        // False: a check held the write back.
        private bool Write(Request request)
        {
            var connection = request.Target.Connection;
            bool started = false, sent = false;
            try
            {
                // Mission Planner holds this lock for each write. The checks run in it, so a frame never goes out with checks
                // that are older than the wait for a stalled link. Only _gate is taken in it: see OutputController.Gate.
                // Mission Planner calls the readers of LinkPackets.Sent in it too, so they take no lock for this frame.
                lock (connection.writelock)
                {
                    lock (_gate)
                    {
                        if (!MayWrite(request)) { return false; }
                        request.NextWrite = request.SinceOk.ElapsedMilliseconds + WriteIntervalMs;
                        request.Started++;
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
            finally { lock (_gate) { request.Writing = false; if (sent) { request.Sent++; } } }
            return started;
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
                request.End = (request.Started > 0 ? "no confirmation" : "the link took no data") + " in " + RepeatSeconds + " s" +
                    (Fresh ? "" : ", last heartbeat " + HeartbeatAge + " s ago");
            }
            else if (!Fresh && request.Sent > 0) { return false; }
            else if (!_armed) { request.End = "the aircraft disarmed"; }
            // A pilot, a failsafe or a mission can change the mode. NOMAD cannot know which, so each change ends the request.
            else if (_observedMode != request.ModeBefore)
            { request.ModeAfter = _observedMode; request.End = "the aircraft changed its mode"; }
            return request.End == null;
        }

        // The writer can hang in a stalled link, so the state and the end do not need it.
        private void Watch(Request request)
        {
            while (true)
            {
                lock (_gate) { MayWrite(request); if (request.End != null) { break; } }
                Thread.Sleep(PollMs);
            }
            Finish(request);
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
            Log.Info(text);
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
        private static string Refusal(Request request) => request.Refused ? " The aircraft refused a mode command." : "";

        private string RunText(Request request)
        {
            if (request.Started == 0 || (request.Sent == 0 && request.Writing))
            {
                return "TERMINATE not sent yet." + (request.SinceOk.ElapsedMilliseconds < QuietMs ? "" :
                    " The link does not take data.") + OldHeartbeat;
            }
            return Written(request) + Refusal(request) + (Fresh || request.Sent == 0 ? " NOMAD sends it each second." :
                " NOMAD waits for a heartbeat.") + OldHeartbeat;
        }

        private static string EndText(Request request, string mode)
        {
            if (request.Observed) { return "TERMINATE observed. Reboot required."; }
            return (request.Started == 0 ? "No TERMINATE sent: " + request.End + mode + "." :
                Written(request) + Refusal(request) + " Stopped: " + request.End + mode +
                ". The aircraft possibly did not terminate.") +
                " Look at the aircraft. The radio is the direct way. For a new request, make the gesture again.";
        }
    }
}
