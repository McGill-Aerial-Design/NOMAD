// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using System.Globalization;
using System.Threading;

namespace NOMAD.MissionPlanner
{
    // One NOMAD flight command (fly follow or fly to here), from its start until its end is known. One runs at a time.
    // Any thread can end it: the end uses no player state. After End, no velocity of the command goes out, and one
    // zero-velocity hold goes to the aircraft that NOMAD commanded, also when the operator selected another one.
    internal sealed class FlightCommand
    {
        // On the link, not at the aircraft: there is no acknowledgement. On UDP, Mission Planner hides each send error
        // and the link stays open, so NOMAD says this also when the write failed.
        internal const string HoldWritten = "; zero-velocity setpoint written to the link";
        private const string HoldWaits = "; sending a zero-velocity setpoint.", NotOurs = "; no command sent: ";
        private static readonly object Gate = new object();
        // The active command, or the last one while its hold is not finished.
        private static FlightCommand _current;
        // Started commands whose end is not known: the active one, and one before it whose hold waits. Written in Gate.
        private static volatile int _unfinished;
        // Stopwatch time after the write of the last hold; 0 before the first one.
        private static long _holdTicks;
        // The profile of a plugin session that ended: no command starts with it.
        private static NOMADConfig _closed;

        private readonly string _name, _stopped;
        private readonly double _guidedTimeout;
        private readonly LatestSender _output;
        private readonly Action<long> _holdWritten;
        private readonly Action _onFinished;
        private readonly ManualResetEventSlim _finished = new ManualResetEventSlim();
        private string _reason;
        private volatile string _outcome = HoldWaits;
        private volatile bool _ended;
        private bool _started;
        private volatile bool _alerted;
        // Mission Planner's own guided target at the end of the command.
        private MAVLink.mavlink_mission_item_int_t _guidedAtEnd;

        internal OutputController.NativeTarget Target { get; }
        internal bool Active => !_ended;
        // Why the command ended and what the aircraft got; null while the command is active.
        internal string EndText => _ended ? _reason + _outcome : null;
        // "fly follow" or "fly to here" while a command is active, else null.
        internal static string ActiveName { get { lock (Gate) { return _current?.Active == true ? _current._name : null; } } }

        // The one owner of the rule, for all video windows: true while NOMAD's planner commands an aircraft (fly follow
        // or fly to here, holds included, until the hold at the end is written or it is known that none goes out).
        // Then the planner and its stop rule are the only avoidance on NOMAD's setpoints and no OBSTACLE_DISTANCE_3D
        // goes out: ArduCopter 4.7.3 SITL with both on blocked or hit trunks (docs/video.md). Each video frame and the
        // sender threads read it, so it takes no lock. The quiet start covers a message that passed this check just
        // before a command started.
        internal static bool Commanding => _unfinished > 0;

        // name: for "Stop ... first". stopped: starts the status when the player did not end the command.
        // guidedTimeout: GUID_TIMEOUT in seconds. holdWritten: gets the Stopwatch time of the hold on the link.
        // onFinished: any thread, when the end is known; it must not block.
        internal FlightCommand(OutputController.NativeTarget target, string name, string stopped, double guidedTimeout,
            LatestSender output, Action<long> holdWritten, Action onFinished)
        {
            Target = target; _name = name; _stopped = stopped; _guidedTimeout = guidedTimeout;
            _output = output; _holdWritten = holdWritten; _onFinished = onFinished;
        }

        // Returns a refusal reason, or null when the command became the active one.
        internal string Start()
        {
            lock (Gate)
            {
                if (_closed != null && Target.Profile == _closed) { return "NOMAD is closing."; }
                if (_current?.Active == true)
                { return "Stop " + _current._name + " first: one NOMAD flight command runs at a time."; }
                // The command keeps the sender thread until Finish, so the stop never has to start a thread.
                try { _output.Keep(); }
                catch (Exception error)
                { return "NOMAD could not start its setpoint sender (" + error.GetType().Name + "). Try again."; }
                _current = this; _started = true; _unfinished++;
                return null;
            }
        }

        // Queues one velocity setpoint; nothing after the end of the command.
        internal void Send(object setpoint, Action<long> written)
        { lock (Gate) { if (!_ended) { _output.Setpoint(() => Write(setpoint), written); } } }

        private bool Write(object setpoint)
        {
            WaitForLink();
            if (_ended || !Target.IsCurrent) { return false; }
            Target.Connection.sendPacket(setpoint, Target.System, Target.Component);
            return true;
        }

        // Ends the command with one hold while the aircraft is still ours to command. Does not wait for the link.
        // Returns whether the hold was queued; false also when the command had ended. Never throws: the plugin exit
        // must go on.
        internal bool End(string reason)
        {
            if (!Retire(reason)) { return false; }
            string refusal;
            try
            {
                _guidedAtEnd = GuidedTarget;
                refusal = HoldRefusal(out double heartbeatAge);
                if (refusal == null)
                {
                    _output.Hold(WriteHold, _holdWritten);
                    if (heartbeatAge > TargetFollowController.HeartbeatSeconds) { Alert(); }
                    return true;
                }
            }
            catch (Exception error) { refusal = NothingSent("a fault before the write (" + error.GetType().Name + ")"); }
            Finish(refusal);
            return false;
        }

        // Ends the command and sends nothing: the pilot has the aircraft. status is the whole text.
        internal void EndSilent(string status) { if (Retire(status)) { Finish(""); } }

        private bool Retire(string reason)
        {
            lock (Gate)
            {
                if (_ended) { return false; }
                _reason = reason; _ended = true;
                return true;
            }
        }

        // Sender thread. A velocity that was being written when the command ended is on the link before this hold.
        private bool WriteHold()
        {
            string outcome;
            bool written = false;
            try
            {
                WaitForLink();
                outcome = HoldRefusal(out double heartbeatAge);
                // It flies there now, and the hold would stop it.
                if (outcome == null && !GuidedTarget.Equals(_guidedAtEnd))
                { outcome = NotOurs + "Mission Planner sent a newer guided target."; }
                if (outcome == null)
                {
                    Target.Connection.sendPacket(TargetFollowController.Setpoint(Target, 0, 0, null), Target.System,
                        Target.Component);
                    // Mission Planner hides the error of a closed or failed TCP stream; the stream then reads closed.
                    written = LinkOpen;
                    outcome = !written ? NothingSent("the link closed during the write") : HoldWritten +
                        (heartbeatAge > TargetFollowController.HeartbeatSeconds ? OldHeartbeat(heartbeatAge) : ".");
                    Interlocked.Exchange(ref _holdTicks, Stopwatch.GetTimestamp());
                }
            }
            catch (Exception error)
            { outcome = NothingSent("the write failed (" + error.GetType().Name + ")"); }
            Finish(outcome);
            return written;
        }

        // Sender thread. A write of Mission Planner can hold the link for a long time. What is true after that wait
        // decides, so it is before the check. The lock is not kept: Mission Planner raises its packet event without it.
        private void WaitForLink() { lock (Target.Connection.writelock) { } }

        // The hold goes to the captured aircraft on its own link, so it does not need the current selection or profile.
        // The newest heartbeat decides, also when it is old: Mission Planner reads no heartbeat while a write is
        // stalled, and an aircraft that flew NOMAD's velocity a moment ago needs the hold more than silence.
        private string HoldRefusal(out double heartbeatAge)
        {
            string refusal = TargetFollowController.Refusal(Target, out heartbeatAge);
            return !LinkOpen ? NothingSent("the link is closed or read-only") :
                refusal == TargetFollowController.NoHeartbeat ? NothingSent(refusal.TrimEnd('.')) :
                refusal != null ? NotOurs + refusal : null;
        }

        private MAVLink.mavlink_mission_item_int_t GuidedTarget =>
            Target.Connection.MAVlist[Target.System, Target.Component].GuidedMode;

        private static string OldHeartbeat(double age) => "; " + (double.IsInfinity(age) ?
            "the age of the last heartbeat is not known" :
            "the last heartbeat is " + age.ToString("0", CultureInfo.InvariantCulture) + " s old") +
            ", so the aircraft may have a different mode or not get it. Take over by radio if it does not stop.";

        private bool LinkOpen => Target.Connection.BaseStream == Target.Stream &&
            Target.Connection.BaseStream?.IsOpen == true && !Target.Connection.ReadOnly && !Target.Connection.logreadmode;

        private string NothingSent(string why) => "; no hold sent: " + why + ". The aircraft stops after GUID_TIMEOUT (" +
            _guidedTimeout.ToString("0.###", CultureInfo.InvariantCulture) + " s).";

        private void Finish(string outcome)
        {
            lock (Gate)
            {
                _outcome = outcome;
                if (_current == this) { _current = null; }
                if (_started) { _unfinished--; _output.Release(); }
            }
            _finished.Set();
            Log.Info(EndText);
            _onFinished?.Invoke();
            // Quiet when the pilot or Mission Planner has the aircraft, or when the hold is on a link that works. An
            // alert that is on the screen gets the final status.
            bool settled = outcome.Length == 0 || outcome == HoldWritten + "." ||
                outcome.StartsWith(NotOurs, StringComparison.Ordinal);
            if (_alerted || !settled) { Alert(); }
        }

        // The aircraft possibly still flies: a red toast, a row in the Dashboard and speech, with the newest status. On
        // the pool, because End can run in the output lock and a toast opens a window. The hold is queued before it.
        private void Alert()
        {
            _alerted = true;
            ThreadPool.QueueUserWorkItem(state => Guard.Try("Flight command alert", () =>
            {
                NotificationService.Shared?.ShowFailure("Flight command end", "Take over by radio if it flies on", EndText,
                    NotificationSeverity.Critical, NotificationCategory.Link);
                AudioAlerts.Speak("NOMAD stopped " + _name + ". Take over by radio if the aircraft flies on.",
                    "flight command");
            }, Guard.LogOnly));
        }

        internal static void EndCurrent(string why)
        {
            FlightCommand command;
            lock (Gate) { command = _current; }
            command?.End(command._stopped + why);
        }

        // OutputController.ConnectionChanged. It can run in the output lock, so it must not wait for the link.
        internal static void OnConnectionChanged() { EndCurrent("aircraft or link changed"); }

        // A written hold can still be lost when the link closes at once: 2 of 3 SITL flights (TCP) then flew on until
        // GUID_TIMEOUT. A wait of 20 ms was sufficient there. At 57600 baud the hold takes about 10 ms.
        private const int SettleMilliseconds = 100;

        // Plugin exit, on Mission Planner's plugin thread: Mission Planner closes the link after it. The sender thread
        // writes the hold, so the wait has a limit: a stalled TCP write has none and must not stop the close.
        // milliseconds: the limit for the write and the time after it, together. The time after it counts also for a hold
        // that was written just before the exit.
        internal static void Close(NOMADConfig profile, int milliseconds)
        {
            FlightCommand command;
            lock (Gate) { _closed = profile; command = _current; }
            var clock = Stopwatch.StartNew();
            if (command != null)
            {
                command.End(command._stopped + "NOMAD closed");
                if (!command._finished.Wait(milliseconds)) { return; }
            }
            long written = Interlocked.Read(ref _holdTicks);
            if (written == 0) { return; }
            double settled = (Stopwatch.GetTimestamp() - written) * 1000.0 / Stopwatch.Frequency;
            double left = Math.Min(SettleMilliseconds - settled, milliseconds - clock.Elapsed.TotalMilliseconds);
            if (left > 0) { Thread.Sleep((int)Math.Ceiling(left)); }
        }
    }
}
