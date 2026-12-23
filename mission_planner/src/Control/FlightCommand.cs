// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using System.Globalization;
using System.Runtime.CompilerServices;
using System.Threading;
using MissionPlanner;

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
        private static long _starts;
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
        // An error of NOMAD ended the command, so the operator gets its end also when the hold is on the link.
        private bool _fault;
        private volatile string _outcome = HoldWaits;
        private volatile bool _ended;
        private bool _started;
        // Mission Planner's own guided target at the start. No refresh of Mission Planner changes it: only Fly To Here and
        // its other target commands do, before they write, and a target that another station sends on the link.
        private MAVLink.mavlink_mission_item_int_t _guidedAtStart;
        // Who sent a guided target to this aircraft since the start; null when nobody did.
        private volatile string _taker;
        // After the end, Mission Planner sent a target to the same system number on another link.
        private volatile bool _otherLink;
        // A velocity of this command possibly went to the link.
        private volatile bool _flew;
        private readonly ManualResetEventSlim _taken = new ManualResetEventSlim();
        // The text of the alert that the operator sees or saw; null without one. Lock _alertGate.
        private readonly object _alertGate = new object();
        private string _alert;
        private Timer _holdTimer;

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
        // How many commands started. A change shows a command that started and ended between two looks at Commanding.
        internal static long Starts => Interlocked.Read(ref _starts);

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
            // Without this, a new target ends the command too, but NOMAD does not know if the aircraft got it.
            Guard.Try("Watch of the guided targets", () =>
            {
                LinkPackets.Watch(Target.Connection);
                foreach (var link in MainV2.Comports.ToArray()) { LinkPackets.Watch(link); }
            }, Guard.LogOnly);
            _guidedAtStart = GuidedTarget;
            lock (Gate)
            {
                if (_closed != null && Target.Profile == _closed) { return "NOMAD is closing."; }
                if (_current?.Active == true)
                { return "Stop " + _current._name + " first: one NOMAD flight command runs at a time."; }
                // The command keeps the sender thread until Finish, so the stop never has to start a thread.
                try { _output.Keep(); }
                catch (Exception error)
                { return "NOMAD could not start its setpoint sender (" + error.GetType().Name + "). Try again."; }
                _current = this; _started = true; _unfinished++; Interlocked.Increment(ref _starts);
                // In the lock: an end finds this command only after it, so Finish always leaves after the join.
                LinkPackets.Sent += OnPacketSent;
                LinkPackets.Received += OnPacketReceived;
                return null;
            }
        }

        // The two handlers run on the thread of the sender or of the reader, for the packets of each link. They take no
        // lock of NOMAD. The link can close before the write, and Mission Planner reports the packet as sent then.
        private void OnPacketSent(MAVLinkInterface link, MAVLink.MAVLinkMessage packet)
        {
            if (!TakesAircraft(packet)) { return; }
            if (link == Target.Connection)
            { if (LinkOpen) { Take("Mission Planner has the aircraft (its own guided target)."); } }
            // The hold can wait on a link that hangs while the operator uses another link of the aircraft. Before the end,
            // a different aircraft with the same number must not stop this command.
            else if (_ended && link.BaseStream?.IsOpen == true) { _otherLink = true; _taken.Set(); }
        }

        // A command of another station, for example QGroundControl or a companion computer. What the autopilot sends itself
        // is not a command to it.
        private void OnPacketReceived(MAVLinkInterface link, MAVLink.MAVLinkMessage packet)
        {
            bool autopilot = packet.sysid == Target.System && packet.compid == Target.Component;
            if (link == Target.Connection && !autopilot && TakesAircraft(packet))
            { Take("another station has the aircraft (its guided target)."); }
        }

        // The messages that send an ArduCopter to a position. NOMAD sends none of them. ArduPilot also obeys a message to
        // system 0 (all systems), and one for a component that it does not know. It forwards a message for a component that
        // it knows on another channel; NOMAD counts that one too.
        private bool TakesAircraft(MAVLink.MAVLinkMessage packet)
        {
            bool ForAircraft(byte system) => system == Target.System || system == 0;
            const ushort reposition = (ushort)MAVLink.MAV_CMD.DO_REPOSITION;
            switch ((MAVLink.MAVLINK_MSG_ID)packet.msgid)
            {
                case MAVLink.MAVLINK_MSG_ID.SET_POSITION_TARGET_GLOBAL_INT:  // Fly To Here.
                    return ForAircraft(packet.ToStructure<MAVLink.mavlink_set_position_target_global_int_t>().target_system);
                case MAVLink.MAVLINK_MSG_ID.COMMAND_INT:  // "Go to location" of QGroundControl.
                    var command = packet.ToStructure<MAVLink.mavlink_command_int_t>();
                    return command.command == reposition && ForAircraft(command.target_system);
                case MAVLink.MAVLINK_MSG_ID.COMMAND_LONG:
                    var longCommand = packet.ToStructure<MAVLink.mavlink_command_long_t>();
                    return longCommand.command == reposition && ForAircraft(longCommand.target_system);
                // The older form: a mission item with current = 2 is not in a mission, it is the guided target.
                case MAVLink.MAVLINK_MSG_ID.MISSION_ITEM_INT:
                    var item = packet.ToStructure<MAVLink.mavlink_mission_item_int_t>();
                    return item.current == 2 && ForAircraft(item.target_system);
                case MAVLink.MAVLINK_MSG_ID.MISSION_ITEM:
#pragma warning disable CS0612 // Old stations still send this message.
                    var oldItem = packet.ToStructure<MAVLink.mavlink_mission_item_t>();
#pragma warning restore CS0612
                    return oldItem.current == 2 && ForAircraft(oldItem.target_system);
                default: return false;
            }
        }

        private void Take(string taker) { if (_taker == null) { _taker = taker; _taken.Set(); } }

        // Someone else commands the aircraft: NOMAD must end, and it must send no velocity and no hold after that. Mission
        // Planner changes its record before the write, so this is true also while its target waits for the link.
        // Mission Planner sends no target with a 0 in it: then "Fly To Here Alt" changed only its record.
        internal bool NewGuidedTarget
        {
            get
            {
                if (_taker != null) { return true; }
                var target = GuidedTarget;
                return target.x != 0 && target.y != 0 && target.z != 0 && !target.Equals(_guidedAtStart);
            }
        }

        // Queues one velocity setpoint; nothing after the end of the command.
        internal void Send(object setpoint, Action<long> written)
        { lock (Gate) { if (!_ended) { _output.Setpoint(() => Write(setpoint), written); } } }

        private bool Write(object setpoint)
        {
            WaitForLink();
            bool flew = _flew;
            _flew = true;  // Before the check: an end after the check must know that this velocity goes out.
            if (_ended || !Target.IsCurrent) { _flew = flew; return false; }
            if (NewGuidedTarget) { _flew = flew; End(_stopped + "a new guided target"); return false; }
            Target.Connection.sendPacket(setpoint, Target.System, Target.Component);
            return true;
        }

        // Ends the command with one hold while the aircraft is still ours to command. Does not wait for the link.
        // Returns whether the hold was queued; false also when the command had ended. Never throws: the plugin exit
        // must go on.
        internal bool End(string reason, bool fault = false)
        {
            if (!Retire(reason, fault)) { return false; }
            string refusal;
            try
            {
                refusal = HoldRefusal(out double heartbeatAge);
                if (refusal == null)
                {
                    _output.Hold(WriteHold, _holdWritten);
                    // The hold can wait for the link without a time limit, and the aircraft flies on meanwhile.
                    ShowEnd(heartbeatAge > TargetFollowController.HeartbeatSeconds ? 0 : _holdSeconds);
                    return true;
                }
            }
            catch (Exception error) { refusal = NothingSent("a fault before the write (" + error.GetType().Name + ")"); }
            Finish(refusal);
            return false;
        }

        // Ends the command and sends nothing: the pilot has the aircraft. status is the whole text.
        internal void EndSilent(string status) { if (Retire(status)) { Finish(""); } }

        private bool Retire(string reason, bool fault = false)
        {
            lock (Gate)
            {
                if (_ended) { return false; }
                _reason = reason; _fault = fault; _ended = true;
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
                bool held = WaitForTargets();
                outcome = HoldRefusal(out double heartbeatAge);
                if (outcome == null)
                {
                    // Not seen, so the hold goes out: a target that comes after the hold still wins.
                    bool target = NewGuidedTarget;
                    Target.Connection.sendPacket(TargetFollowController.Setpoint(Target, 0, 0, null), Target.System,
                        Target.Component);
                    // Mission Planner hides the error of a closed or failed TCP stream; the stream then reads closed.
                    written = LinkOpen;
                    Interlocked.Exchange(ref _holdTicks, Stopwatch.GetTimestamp());
                    // The write can also stall, and then a target can go out or come in before the hold. After a held link,
                    // the report of a target that went out just before the hold can still come. The hold is out already.
                    if (held && written) { _taken.Wait(_lateReportMilliseconds); }
                    outcome = !written ? NothingSent("the link closed during the write") : HoldWritten +
                        (heartbeatAge > TargetFollowController.HeartbeatSeconds ? OldHeartbeat(heartbeatAge) : ".") +
                        (_taker != null || _otherLink ? TargetWithHold : target ? TargetNotSeen : "");
                }
            }
            catch (Exception error)
            { outcome = NothingSent("the write failed (" + error.GetType().Name + ")"); }
            Finish(outcome);
            return written;
        }

        // Sender thread. A write of Mission Planner can hold the link for a long time. What is true after that wait
        // decides, so it is before the check. The check and the write are still two steps: a different sender can write
        // between them. NOMAD does not keep the lock, because Mission Planner raises its packet event without it.
        // Returns whether somebody held the link.
        private bool WaitForLink()
        {
            bool free = Monitor.TryEnter(Target.Connection.writelock);
            if (!free) { Monitor.Enter(Target.Connection.writelock); }
            Monitor.Exit(Target.Connection.writelock);
            return !free;
        }

        // Sender thread, before the hold. Mission Planner reports its target only after it freed the link, so there is a
        // short wait for that report when somebody held the link. The wait is long only when Mission Planner has a target
        // that is not written yet. The link can be held again after a wait, possibly by that target: then the short wait
        // comes again. One limit for all waits keeps the hold fast on a busy link. The time in WaitForLink does not count,
        // but it does at the exit, which has a limit of its own. Returns whether somebody held the link.
        private bool WaitForTargets()
        {
            Stopwatch waited = new Stopwatch(), all = Stopwatch.StartNew();
            bool held = WaitForLink(), anyHeld = held, longWait = false;
            while (held || (NewGuidedTarget && !longWait))
            {
                bool exit = _closed != null && Target.Profile == _closed;
                long left = _waitLimitMilliseconds - (exit ? all : waited).ElapsedMilliseconds;
                if (left <= 0) { break; }
                longWait = NewGuidedTarget;
                waited.Start();
                bool seen = _taken.Wait((int)Math.Min(left, longWait ? _targetWaitMilliseconds : _reportWaitMilliseconds));
                waited.Stop();
                if (seen) { return true; }
                held = WaitForLink();
                anyHeld |= held;
            }
            if (held) { _taken.Wait(_reportWaitMilliseconds); }  // The limit ended the loop just after a held link.
            return anyHeld;
        }

        // The hold goes to the captured aircraft on its own link, so it does not need the current selection or profile.
        // The newest heartbeat decides, also when it is old: Mission Planner reads no heartbeat while a write is
        // stalled, and an aircraft that flew NOMAD's velocity a moment ago needs the hold more than silence.
        private string HoldRefusal(out double heartbeatAge)
        {
            string refusal = TargetFollowController.Refusal(Target, out heartbeatAge);
            bool silent = refusal == TargetFollowController.NoHeartbeat;
            // Who has the aircraft comes first: then the link does not matter.
            return _taker != null ? NotOurs + _taker :
                refusal != null && !silent ? NotOurs + refusal :
                _otherLink ? OtherLink :
                !LinkOpen ? NothingSent("the link is closed or read-only") :
                silent ? NothingSent(refusal.TrimEnd('.')) : null;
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
            LinkPackets.Sent -= OnPacketSent;
            LinkPackets.Received -= OnPacketReceived;
            ShowEnd(0);
        }

        // Fields, so that a test does not depend on the speed of the computer. The hold normally takes some milliseconds.
        private static double _holdSeconds = 1;
        // See WaitForTargets: from a free link to the report of the write, the same for a target that Mission Planner did
        // not write yet, and the limit. Then the wait after the hold. The exit of the plugin (FlightHoldMilliseconds) must
        // have time for the limit, one report and the wait after the hold.
        private static int _reportWaitMilliseconds = 20, _targetWaitMilliseconds = 200, _waitLimitMilliseconds = 250;
        private static int _lateReportMilliseconds = 100;
        private const string OtherLink = "; no hold sent: Mission Planner sent a guided target to the same system number on " +
            "another link. Take over by radio if the aircraft flies on.";
        private const string TargetWithHold = " A guided target came at about the same time as this hold. Send it again " +
            "if the aircraft does not fly to it.";
        private const string TargetNotSeen = " NOMAD did not see the new target of Mission Planner go out. Send it again " +
            "if the aircraft does not fly to it.";

        // Shows the state after this time, on the pool: End can run in the output lock, and a toast opens a window.
        private void ShowEnd(double seconds)
        {
            void Show(object state) => Guard.Try("Flight command alert", ShowEnd, Guard.LogOnly);
            if (seconds == 0) { ThreadPool.QueueUserWorkItem(Show); return; }
            // In a field, because the garbage collector can remove a timer that nothing refers to.
            _holdTimer = new Timer(Show, null, (int)(seconds * 1000), Timeout.Infinite);
        }

        // The aircraft possibly still flies: a red toast, a row in the Dashboard and speech, with the newest status. When
        // the pilot or Mission Planner has the aircraft, or the hold is on a link that works, there is no alert, and an
        // earlier one becomes information: its toast closes. After an error of NOMAD, a warning tells the end in each case.
        // Before its first velocity, a command moved no aircraft. The timer runs also after the end: nothing shows twice.
        // Each aircraft has its own row. A command that never flew has a different one, because it says nothing about the
        // flight of the command before.
        private void ShowEnd()
        {
            lock (_alertGate)
            {
                string outcome = _outcome;
                bool settled = !_flew || outcome.Length == 0 || outcome == HoldWritten + "." ||
                    outcome.StartsWith(NotOurs, StringComparison.Ordinal);
                // Somebody has given a new target, but the hold possibly stopped that flight.
                bool withTarget = outcome == HoldWritten + "." + TargetWithHold;
                string text = _reason + outcome;
                if (_alert == text || (settled && _alert == null && !_fault)) { return; }
                _alert = text;
                string row = "Flight command end " + Target.System + "." + Target.Component + " " +
                    RuntimeHelpers.GetHashCode(Target.Connection) + (_flew ? "" : " not flown");
                NotificationService.Shared?.ShowFailure(row, settled ? (_fault ? "NOMAD command stopped after an error" : "NOMAD command ended") :
                    withTarget ? "Check the new target" : "Take over by radio if it flies on", text,
                    settled && !_fault ? NotificationSeverity.Info : settled || withTarget ? NotificationSeverity.Warning :
                    NotificationSeverity.Critical, NotificationCategory.Link);
                if (settled) { return; }
                AudioAlerts.Speak("NOMAD stopped " + _name + (withTarget ? ". Check the new target." :
                    ". Take over by radio if the aircraft flies on."), "flight command");
            }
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
                if (!command._finished.Wait(milliseconds)) { command.ShowEnd(0); return; }
            }
            long written = Interlocked.Read(ref _holdTicks);
            if (written == 0) { return; }
            double settled = (Stopwatch.GetTimestamp() - written) * 1000.0 / Stopwatch.Frequency;
            double left = Math.Min(SettleMilliseconds - settled, milliseconds - clock.Elapsed.TotalMilliseconds);
            if (left > 0) { Thread.Sleep((int)Math.Ceiling(left)); }
        }
    }
}
