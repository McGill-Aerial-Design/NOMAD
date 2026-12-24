// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading;
using System.Threading.Tasks;
using MissionPlanner;
using ModeNames = MissionPlanner.ArduPilot.Common;

namespace NOMAD.MissionPlanner
{
    // Native firmware owns entry checks, RC/fence responses, phase selection and the reboot latch.
    internal sealed partial class TerminationController : IDisposable
    {
        private readonly object _gate = new object();
        private readonly NOMADConfig _config;
        private OutputController.NativeTarget _target;
        private MAVState _mav;
        private Action<MAVLinkInterface, MAVLink.MAVLinkMessage> _reader;
        private uint? _mode, _observedMode;
        private string _name, _outcome;
        private long _heartbeat;
        private long _bindingRevision;
        private uint? _bootMilliseconds;
        // After a change of the route, packets that waited in the old one can come late. That is not a reboot.
        private const uint LatePacketMs = 3000;
        // Busy: a request runs. Selectable and ambiguous: from the TERMINATE records.
        private bool _armed, _selectable, _busy, _disposed, _ambiguous;
        // A review is open.
        private bool _reviewing;
        private List<KeyValuePair<int, string>> _modeNames;
        // The last aircraft had TERMINATE. It stays known without a link, so that the card can show why it is not available.
        private bool _installed;
        private int _aircraft;

        internal TerminationController(NOMADConfig config)
        {
            _config = config;
            OutputController.ConnectionChanged += Invalidate;
            UpdateBinding();
        }

        internal void UpdateBinding()
        {
            var target = OutputController.CaptureTarget(_config);
            var mav = target?.Connection.MAV;
            lock (_gate)
            {
                if (_disposed || (_target?.Generation == target?.Generation && ReferenceEquals(_mav, mav))) { return; }
            }
            Invalidate();
            if (target == null || mav == null || !target.IsCurrent) { return; }
            LinkPackets.Watch(target.Connection);
            // This reader gets each packet of each link, so it drops the others before it takes a lock.
            Action<MAVLinkInterface, MAVLink.MAVLinkMessage> reader = (link, packet) =>
            {
                if (!ReferenceEquals(link, target.Connection)) { return; }
                // Before the look at the buffer: Observe can wait for a lock, and more data can come in that time.
                long looked = Stopwatch.GetTimestamp();
                bool waited = Age(Volatile.Read(ref _lastEmpty)) > OldMs, empty = WaitingBytes(link) <= UnreadBytes;
                if (waited && !empty) { _behind = true; }
                if (packet.sysid == target.System &&
                    packet.compid == target.Component && (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.HEARTBEAT ||
                    packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.AVAILABLE_MODES ||
                    packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.PARAM_VALUE ||
                    packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.COMMAND_ACK ||
                    packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.SYSTEM_TIME)) { Observe(target, mav, packet, waited); }
                // After Observe: an empty buffer means that NOMAD knows what was in it.
                if (empty) { Volatile.Write(ref _lastEmpty, looked); }
            };
            lock (_gate)
            {
                // The timer of the plugin and a check can bind at the same time. The timer corrects an old binding.
                if (_disposed || _target != null) { return; }
                _target = target;
                _reader = reader;
                _mav = mav;
                int aircraft = target.System << 8 | target.Component;
                if (_aircraft != aircraft) { _installed = false; }
                _aircraft = aircraft;
                _reading = true;
            }
            LinkPackets.Received += reader;
            // A different binding can have ended this one before its reader was there.
            bool keep;
            lock (_gate) { keep = Owns(target); }
            if (!keep) { LinkPackets.Received -= reader; return; }
            Task.Run(() => ReadAircraftAsync(target));
        }

        // Mission Planner's one reader thread also writes its heartbeat to each link. While a write stalls, on this link or on
        // a different one, it reads nothing: the mode that a pilot selects waits in the buffer, or is lost if the buffer is
        // full. A packet gets its time when it is read, so its age does not show this. The empty buffer does.
        private const int OldMs = 300;
        // Mission Planner leaves up to this many bytes unread until more come.
        private const int UnreadBytes = 10;
        // When the buffer was last empty. During a review and a request the watch looks too: a quiet link gives no event.
        private long _lastEmpty;
        // Packets that waited were read, and no new heartbeat came after them.
        private volatile bool _behind;
        // The heartbeats that did not wait in the buffer, and the time of the last one.
        private long _newHeartbeats, _newHeartbeat;

        private static double Age(long stamp) => (Stopwatch.GetTimestamp() - stamp) * 1000.0 / Stopwatch.Frequency;

        // Null: not known. This property of Mission Planner only reads a number, but a closed link throws.
        private static int? WaitingBytes(MAVLinkInterface link)
        {
            try { return link?.BaseStream?.BytesToRead; }
            catch (Exception) { return null; }
        }

        // Also if it is not known: OK came less than 0.1 s after the start of the watch.
        private bool StateIsOld => _behind || Age(Volatile.Read(ref _lastEmpty)) > OldMs;

        // Waited: the packet was possibly in the buffer for a longer time.
        private void Observe(OutputController.NativeTarget target, MAVState mav, MAVLink.MAVLinkMessage packet, bool waited)
        {
            // Never take OutputController's gate while holding our gate: native dispatch guards take the reverse order.
            if (!target.IsCurrent || !ReferenceEquals(target.Connection.MAV, mav)) { return; }
            if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.SYSTEM_TIME)
            {
                ObserveBoot(target, packet);
                return;
            }
            lock (_gate)
            {
                if (!Owns(target)) { return; }
                if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.PARAM_VALUE)
                { ObserveSetting(packet.ToStructure<MAVLink.mavlink_param_value_t>()); }
                else if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.COMMAND_ACK)
                { ObserveAck(packet.ToStructure<MAVLink.mavlink_command_ack_t>()); }
                else if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.AVAILABLE_MODES)
                {
                    double age = (DateTime.UtcNow - packet.rxtime).TotalSeconds;
                    if (packet.rxtime.Kind != DateTimeKind.Utc || age < 0 || age > 3.5) { return; }
                    ObserveRecord(packet.ToStructure<MAVLink.mavlink_available_modes_t>());
                }
                else
                {
                    var heartbeat = packet.ToStructure<MAVLink.mavlink_heartbeat_t>();
                    double age = (DateTime.UtcNow - packet.rxtime).TotalSeconds;
                    if (heartbeat.autopilot != (byte)MAVLink.MAV_AUTOPILOT.ARDUPILOTMEGA ||
                        packet.rxtime.Kind != DateTimeKind.Utc || age < 0 || age > 3.5) { return; }
                    _heartbeat = Stopwatch.GetTimestamp() - (long)(age * Stopwatch.Frequency);
                    if (!waited) { _newHeartbeats++; _newHeartbeat = Stopwatch.GetTimestamp(); _behind = false; }
                    // Fixed wing, or one of the VTOL types.
                    _planeType = heartbeat.type == (byte)MAVLink.MAV_TYPE.FIXED_WING ||
                        (heartbeat.type >= (byte)MAVLink.MAV_TYPE.VTOL_DUOROTOR && heartbeat.type <= (byte)MAVLink.MAV_TYPE.VTOL_RESERVED5);
                    _armed = (heartbeat.base_mode & (byte)MAVLink.MAV_MODE_FLAG.SAFETY_ARMED) != 0;
                    _observedMode = (heartbeat.base_mode & (byte)MAVLink.MAV_MODE_FLAG.CUSTOM_MODE_ENABLED) != 0
                        ? (uint?)heartbeat.custom_mode : null;
                    // MP 1.3.83 preserves the text for unknown modes, then records the numeric heartbeat itself.
                    if (!_ambiguous && _mode.HasValue && _observedMode == _mode) { mav.cs.mode = _name; }
                    // Each heartbeat: two changes between two looks of the watch would hide each other.
                    if (Running) { Check(_request); }
                }
            }
        }

        private void ObserveBoot(OutputController.NativeTarget target, MAVLink.MAVLinkMessage packet)
        {
            double age = (DateTime.UtcNow - packet.rxtime).TotalSeconds;
            if (packet.rxtime.Kind != DateTimeKind.Utc || age < 0 || age > 3.5) { return; }
            uint boot = packet.ToStructure<MAVLink.mavlink_system_time_t>().time_boot_ms;
            lock (_gate)
            {
                if (_disposed || !ReferenceEquals(_target, target)) { return; }
                bool back = _bootMilliseconds is uint last && boot < last && !(last > uint.MaxValue - 60000 && boot < 60000);
                // The latest time stays, so that many small steps are a reboot too.
                if (back && _bootMilliseconds.Value - boot <= LatePacketMs) { return; }
                _bootMilliseconds = boot;
                if (!back) { return; }
                _heartbeat = 0;
                _bindingRevision++;
            }
            Invalidate();
            UpdateBinding();
        }

        private bool Fresh => _heartbeat != 0 &&
            (Stopwatch.GetTimestamp() - _heartbeat) / (double)Stopwatch.Frequency <= 3.5;
        // Not fresh, and its age is known: a new binding or a reboot forgets the last heartbeat.
        private bool Old => !Fresh && _heartbeat != 0;
        private long HeartbeatAge => (Stopwatch.GetTimestamp() - _heartbeat) / Stopwatch.Frequency;
        // Seconds since the last heartbeat, or null while it is fresh or if there was none.
        internal long? OldHeartbeatAge { get { lock (_gate) { return Old ? HeartbeatAge : (long?)null; } } }
        private bool ObservedNow => Fresh && !_ambiguous && _mode.HasValue && _observedMode == _mode;
        internal bool Observed { get { lock (_gate) { return ObservedNow; } } }
        internal bool Supported { get { lock (_gate) { return Fresh && _mode.HasValue && CurrentProblem == null; } } }
        // This aircraft gave a TERMINATE mode in this session.
        internal bool Installed { get { lock (_gate) { return _installed; } } }
        internal bool NoTermination { get { lock (_gate) { return _none; } } }
        internal bool Connected { get { lock (_gate) { return _target != null; } } }
        internal bool Heard { get { lock (_gate) { return Fresh; } } }
        // It is not known yet if this aircraft can terminate, and the operator must see that.
        internal bool Unknown { get { lock (_gate) { return ModeUnknown; } } }
        private bool ModeUnknown => _target != null && _heartbeat != 0 && !_mode.HasValue && !_none && !_ambiguous;
        internal bool Checking { get { lock (_gate) { return _reading; } } }
        internal bool Armed { get { lock (_gate) { return Fresh && _armed; } } }
        // A confirmed request runs. Each card shows it, also one that was not there at the confirmation.
        internal bool Requesting { get { lock (_gate) { return Running; } } }
        private bool Running => _request != null && _request.End == null;

        internal string Status
        {
            get
            {
                lock (_gate)
                {
                    if (Running) { return RunText(_request); }
                    if (_disposed || _target == null) { return "No live writable aircraft."; }
                    if (!Fresh)
                    {
                        return "No fresh aircraft heartbeat." + (_heartbeat == 0 ? "" : OldHeartbeat +
                            (CanSend(_target, _mode) ? " Termination uses the last known state: armed." + UnreadText : ""));
                    }
                    if (ObservedNow) { return ObservedText; }
                    if (ModeUnknown)
                    {
                        return _waitsForLink ? "The termination check waits for a request of Mission Planner." :
                            _reading ? "The aircraft has not answered the termination check yet." :
                            "The aircraft did not answer the termination check. NOMAD tries again.";
                    }
                    string problem = CurrentProblem;
                    if (problem != null) { return "The aircraft refuses TERMINATE: " + problem + "."; }
                    return ((_armed ? _outcome : null) ?? (_armed ? "TERMINATE supported." : "TERMINATE supported; aircraft is not armed.")) + UnreadText;
                }
            }
        }
        private string UnreadText => UnreadNames.Length == 0 ? "" : " " + string.Join(", ", UnreadNames) + " not read. NOMAD asks again.";

        internal bool CanRequest
        {
            get { lock (_gate) { return !_busy && !Running && CanSend(_target, _mode); } }
        }

        // The last known state is sufficient: a busy link or a lost downlink makes the heartbeat old, and the operator must
        // still be able to terminate. The card and the review show the age of an old heartbeat.
        private bool CanSend(OutputController.NativeTarget target, uint? mode) =>
            Owns(target) && target != null && mode.HasValue && _mode == mode && _heartbeat != 0 && _armed &&
            _observedMode != mode && CurrentProblem == null;

        // Captured before the confirmation dialog; no future aircraft/profile may inherit that confirmation. A setting that
        // changes does not end it: CanSend tests the present values at the request, and refuses if one of them refuses.
        internal bool TryCaptureRequest(out long generation, out uint mode)
        {
            bool ready;
            MAVState mav;
            lock (_gate)
            {
                generation = _target == null ? -1 : _bindingRevision;
                mode = _mode ?? 0;
                ready = !_busy && !Running && CanSend(_target, _mode);
                mav = _mav;
                if (ready) { _reviewing = true; Monitor.PulseAll(_gate); }
            }
            if (!ready) { return false; }
            // The names can come from the disk, so not after OK.
            Guard.Try("Mode names", () => _modeNames = ModeNames.getModesList(mav.cs.firmware), Guard.LogOnly);
            // The review opens now. The request tries it again if this fails.
            Guard.Try("Termination threads", StartThreads, Guard.LogOnly);
            return true;
        }

        // The review closed without OK.
        internal void EndReview() { lock (_gate) { _reviewing = false; } }

        internal string TargetDescription
        {
            get { lock (_gate) { return _target == null ? "unavailable aircraft" :
                $"{_config.AircraftName} (system {_target.System}, component {_target.Component}" +
                (Old ? $", last heartbeat {HeartbeatAge} s ago)" : ")"); } }
        }

        private void Invalidate()
        {
            Action<MAVLinkInterface, MAVLink.MAVLinkMessage> reader;
            lock (_gate)
            {
                reader = _reader;
                _target = null;
                _bindingRevision++;
                _bootMilliseconds = null;
                _mav = null;
                _reader = null;
                _mode = _observedMode = null;
                _name = _outcome = null;
                _heartbeat = _lastEmpty = 0;
                _behind = false;
                _armed = _busy = _reviewing = _none = _planeType = _reading = _waitsForLink = false;
                _terminations.Clear(); _settings.Clear();
                SetMode();
                StartAgain();
                Signal(ref _changed); Signal(ref _wake); Signal(ref _burst);
            }
            // Observe ignores the packets that still come for the old target.
            LinkPackets.Received -= reader;
        }

        public void Dispose()
        {
            lock (_gate) { _disposed = true; Monitor.PulseAll(_gate); }
            OutputController.ConnectionChanged -= Invalidate;
            Invalidate();
        }
    }
}
