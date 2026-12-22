// SPDX-License-Identifier: Apache-2.0
using System;
using System.Globalization;
using System.Threading;
using System.Threading.Tasks;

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
        private const string HoldWaits = "; sending a zero-velocity setpoint.", NotOurs = "; no command sent.";
        private static readonly object Gate = new object();
        // The active command, or the last one while its hold is not finished.
        private static FlightCommand _current;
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

        internal OutputController.NativeTarget Target { get; }
        internal bool Active => !_ended;
        // True when the hold was written, or when it is known that none goes out.
        internal bool Finished => _finished.IsSet;
        // Why the command ended and what the aircraft got; null while the command is active.
        internal string EndText => _ended ? _reason + _outcome : null;
        // "fly follow" or "fly to here" while a command is active, else null.
        internal static string ActiveName { get { lock (Gate) { return _current?.Active == true ? _current._name : null; } } }

        // name: for "Stop ... first". stopped: starts the status when the player did not end the command.
        // guidedTimeout: GUID_TIMEOUT in seconds. holdWritten: gets the Stopwatch time of the hold on the link.
        // onFinished: any thread, when Finished becomes true; it must not block.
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
                _current = this;
                return null;
            }
        }

        // Queues one velocity setpoint; nothing after the end of the command.
        internal void Send(object setpoint, Action<long> written)
        { lock (Gate) { if (!_ended) { _output.Setpoint(() => Write(setpoint), written); } } }

        private bool Write(object setpoint)
        {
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
                refusal = HoldRefusal();
                if (refusal == null) { _output.Hold(WriteHold, _holdWritten); return true; }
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
            try
            {
                outcome = HoldRefusal();
                if (outcome == null)
                {
                    Target.Connection.sendPacket(TargetFollowController.Setpoint(Target, 0, 0, null), Target.System,
                        Target.Component);
                    // Mission Planner hides the error of a closed or failed TCP stream; the stream then reads closed.
                    outcome = LinkOpen ? HoldWritten + "." : NothingSent("the link closed during the write");
                }
            }
            catch (Exception error)
            { outcome = NothingSent("the write failed (" + error.GetType().Name + ")"); }
            Finish(outcome);
            return outcome == HoldWritten + ".";
        }

        // The hold goes to the captured aircraft on its own link, so it does not need the current selection or profile.
        private string HoldRefusal() => !LinkOpen ? NothingSent("the link is closed or read-only") :
            TargetFollowController.Refusal(Target) != null ? NotOurs : null;

        private bool LinkOpen => Target.Connection.BaseStream == Target.Stream &&
            Target.Connection.BaseStream?.IsOpen == true && !Target.Connection.ReadOnly && !Target.Connection.logreadmode;

        private string NothingSent(string why) => "; no hold sent: " + why + ". The aircraft stops after GUID_TIMEOUT (" +
            _guidedTimeout.ToString("0.###", CultureInfo.InvariantCulture) + " s).";

        private void Finish(string outcome)
        {
            lock (Gate) { _outcome = outcome; if (_current == this) { _current = null; } }
            _finished.Set();
            _output.Release();
            string text = EndText;
            // Not on this thread: a slow disk must not delay the exit or the next setpoint.
            Task.Run(() => Log.Info(text));
            _onFinished?.Invoke();
        }

        internal static void EndCurrent(string why)
        {
            FlightCommand command;
            lock (Gate) { command = _current; }
            command?.End(command._stopped + why);
        }

        // OutputController.ConnectionChanged. It can run in the output lock, so it must not wait for the link.
        internal static void OnConnectionChanged() { EndCurrent("aircraft or link changed"); }

        // Plugin exit, on Mission Planner's plugin thread: Mission Planner closes the link after it. The sender thread
        // writes the hold, so the wait has a limit: a stalled TCP write has none and must not stop the close.
        internal static void Close(NOMADConfig profile, int milliseconds)
        {
            FlightCommand command;
            lock (Gate) { _closed = profile; command = _current; }
            if (command == null) { return; }
            command.End(command._stopped + "NOMAD closed");
            command._finished.Wait(milliseconds);
        }
    }
}
