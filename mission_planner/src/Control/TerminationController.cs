// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using System.Threading.Tasks;
using MissionPlanner;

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
        // Busy: a request runs. Selectable and ambiguous: from the TERMINATE records.
        private bool _armed, _selectable, _busy, _disposed, _ambiguous;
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
                if (ReferenceEquals(link, target.Connection) && packet.sysid == target.System &&
                    packet.compid == target.Component && (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.HEARTBEAT ||
                    packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.AVAILABLE_MODES ||
                    packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.PARAM_VALUE ||
                    packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.COMMAND_ACK ||
                    packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.SYSTEM_TIME)) { Observe(target, mav, packet); }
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

        private void Observe(OutputController.NativeTarget target, MAVState mav, MAVLink.MAVLinkMessage packet)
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
                    // Fixed wing, or one of the VTOL types.
                    _planeType = heartbeat.type == (byte)MAVLink.MAV_TYPE.FIXED_WING ||
                        (heartbeat.type >= (byte)MAVLink.MAV_TYPE.VTOL_DUOROTOR && heartbeat.type <= (byte)MAVLink.MAV_TYPE.VTOL_RESERVED5);
                    _armed = (heartbeat.base_mode & (byte)MAVLink.MAV_MODE_FLAG.SAFETY_ARMED) != 0;
                    _observedMode = (heartbeat.base_mode & (byte)MAVLink.MAV_MODE_FLAG.CUSTOM_MODE_ENABLED) != 0
                        ? (uint?)heartbeat.custom_mode : null;
                    // MP 1.3.83 preserves the text for unknown modes, then records the numeric heartbeat itself.
                    if (!_ambiguous && _mode.HasValue && _observedMode == _mode) { mav.cs.mode = _name; }
                }
            }
        }

        private void ObserveBoot(OutputController.NativeTarget target, MAVLink.MAVLinkMessage packet)
        {
            double age = (DateTime.UtcNow - packet.rxtime).TotalSeconds;
            if (packet.rxtime.Kind != DateTimeKind.Utc || age < 0 || age > 3.5) { return; }
            uint boot = packet.ToStructure<MAVLink.mavlink_system_time_t>().time_boot_ms;
            bool reboot;
            lock (_gate)
            {
                if (_disposed || !ReferenceEquals(_target, target)) { return; }
                reboot = _bootMilliseconds.HasValue && boot < _bootMilliseconds.Value &&
                    !(_bootMilliseconds.Value > uint.MaxValue - 60000 && boot < 60000);
                _bootMilliseconds = boot;
                if (!reboot) { return; }
                _heartbeat = 0;
                _bindingRevision++;
            }
            Invalidate();
            UpdateBinding();
        }

        private bool Fresh => _heartbeat != 0 &&
            (Stopwatch.GetTimestamp() - _heartbeat) / (double)Stopwatch.Frequency <= 3.5;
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

        internal string Status
        {
            get
            {
                lock (_gate)
                {
                    if (_disposed || _target == null) { return "No live writable aircraft."; }
                    if (!Fresh) { return "No fresh aircraft heartbeat."; }
                    if (ObservedNow)
                    { return "TERMINATE observed. Reboot required."; }
                    if (ModeUnknown)
                    {
                        return _waitsForLink ? "The termination check waits for a request of Mission Planner." :
                            _reading ? "The aircraft has not answered the termination check yet." :
                            "The aircraft did not answer the termination check. NOMAD tries again.";
                    }
                    string problem = CurrentProblem, unread = string.Join(", ", UnreadNames);
                    if (problem != null) { return "The aircraft refuses TERMINATE: " + problem + "."; }
                    return ((_armed ? _outcome : null) ?? (_armed ? "TERMINATE supported." : "TERMINATE supported; aircraft is not armed.")) +
                        (unread == "" ? "" : " " + unread + " not read. NOMAD asks again.");
                }
            }
        }

        internal bool CanRequest
        {
            get { lock (_gate) { return CanSend(_target, _mode); } }
        }

        private bool CanSend(OutputController.NativeTarget target, uint? mode) =>
            Owns(target) && target != null && mode.HasValue && _mode == mode && Fresh && _armed && _observedMode != mode &&
            CurrentProblem == null;

        // Captured before the confirmation dialog; no future aircraft/profile may inherit that confirmation. A setting that
        // changes does not end it: CanSend tests the present values at the request, and refuses if one of them refuses.
        internal bool TryCaptureRequest(out long generation, out uint mode)
        {
            lock (_gate)
            {
                generation = _target == null ? -1 : _bindingRevision;
                mode = _mode ?? 0;
                return !_busy && CanSend(_target, _mode);
            }
        }

        internal string TargetDescription
        {
            get { lock (_gate) { return _target == null ? "unavailable aircraft" :
                $"{_config.AircraftName} (system {_target.System}, component {_target.Component})"; } }
        }

        internal async Task<string> RequestAsync(long generation, uint mode)
        {
            OutputController.NativeTarget target;
            lock (_gate) { target = _target; }
            if (target == null || !target.IsCurrent) { return "Aircraft changed; no termination sent."; }
            if (target.Connection.giveComport) { return "Mission Planner is busy; no termination sent."; }
            lock (_gate)
            {
                if (_busy || !ReferenceEquals(_target, target) || _bindingRevision != generation || !CanSend(target, mode))
                { return "Aircraft, support or input changed; no termination sent."; }
                _busy = true;
                _outcome = "Termination request pending.";
            }
            try
            {
                bool accepted = await target.SendAsync(MAVLink.MAV_CMD.DO_SET_MODE,
                    (float)MAVLink.MAV_MODE_FLAG.CUSTOM_MODE_ENABLED, mode,
                    current: () => { lock (_gate) { return CanSend(target, mode); } }).ConfigureAwait(false);
                bool current = target.IsCurrent;
                lock (_gate) { current &= ReferenceEquals(_target, target) && _bindingRevision == generation; }
                string outcome = !current ? "Aircraft changed; original request outcome is uncertain. Do not replay." :
                    accepted ? "Command accepted; waiting for TERMINATE." :
                    "Termination request was not accepted.";
                SetOutcome(target, outcome);
                return outcome;
            }
            catch (OutputController.NativeRequestBusyException)
            {
                const string outcome = "Mission Planner is busy; no termination sent.";
                SetOutcome(target, outcome);
                return outcome;
            }
            catch (Exception)
            {
                const string outcome = "Termination outcome is uncertain. Inspect aircraft; do not replay.";
                SetOutcome(target, outcome);
                return outcome;
            }
            finally { lock (_gate) { if (ReferenceEquals(_target, target)) { _busy = false; } } }
        }

        private void SetOutcome(OutputController.NativeTarget target, string outcome)
        { lock (_gate) { if (ReferenceEquals(_target, target)) { _outcome = outcome; } } }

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
                _heartbeat = 0;
                _armed = _busy = _none = _planeType = _reading = _waitsForLink = false;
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
            lock (_gate) { _disposed = true; }
            OutputController.ConnectionChanged -= Invalidate;
            Invalidate();
        }
    }
}
