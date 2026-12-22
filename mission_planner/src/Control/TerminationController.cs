// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using System.Text;
using System.Threading.Tasks;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    // Native firmware owns entry checks, RC/fence responses, phase selection and the reboot latch.
    internal sealed class TerminationController : IDisposable
    {
        private const int DiscoveryTimeoutMilliseconds = 30000;
        // One lost record must not hide the termination of an aircraft that has it.
        private const int ModeRecordAttempts = 3;
        private const int FirstRetryMilliseconds = 5000, LastRetryMilliseconds = 60000;
        private readonly object _gate = new object();
        private readonly NOMADConfig _config;
        private OutputController.NativeTarget _target;
        private MAVState _mav;
        private int[] _subscriptions = Array.Empty<int>();
        private uint? _mode, _observedMode;
        private string _name, _outcome;
        private TaskCompletionSource<MAVLink.mavlink_available_modes_t?> _discovery;
        private TaskCompletionSource<bool> _checking;
        private Task _bindingDiscovery = Task.CompletedTask;
        private int _requestedIndex, _modeCount;
        private long _heartbeat;
        private long _bindingRevision;
        private uint? _bootMilliseconds;
        private bool _armed, _supported, _configurationSupported, _selectable, _busy, _disposed, _ambiguous;
        private bool _seenTermination, _installed;
        // The aircraft gave its full mode list, or it refused to give one.
        private bool _listAnswered;
        private int _discoveryRevision;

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
            lock (_gate)
            {
                if (_disposed) { return; }
                _target = target;
                _mav = mav;
            }
            var ids = new[]
            {
                target.Connection.SubscribeToPacketType(MAVLink.MAVLINK_MSG_ID.HEARTBEAT,
                    packet => Observe(target, mav, packet), target.System, target.Component, false),
                target.Connection.SubscribeToPacketType(MAVLink.MAVLINK_MSG_ID.AVAILABLE_MODES,
                    packet => Observe(target, mav, packet), target.System, target.Component, false),
                target.Connection.SubscribeToPacketType(MAVLink.MAVLINK_MSG_ID.SYSTEM_TIME,
                    packet => Observe(target, mav, packet), target.System, target.Component, false),
            };
            bool keep;
            lock (_gate)
            {
                keep = ReferenceEquals(_target, target);
                if (keep) { _subscriptions = ids; }
            }
            if (!keep) { Unsubscribe(target, ids); return; }
            ScheduleDiscovery(target);
        }

        private void ScheduleDiscovery(OutputController.NativeTarget target)
        {
            lock (_gate)
            {
                if (_disposed || target == null || !ReferenceEquals(_target, target)) { return; }
                Task previous = _checking?.Task ?? _bindingDiscovery;
                int revision = ++_discoveryRevision;
                // Retired native helpers may still finish; do not overlap their scan with the new binding.
                _bindingDiscovery = Task.Run(async () =>
                {
                    try
                    {
                        await previous.ConfigureAwait(false);
                        if (!target.IsCurrent) { return; }
                        lock (_gate) { if (!ReferenceEquals(_target, target) || _disposed) { return; } }
                        if (!await WaitForReadyAsync(target).ConfigureAwait(false)) { return; }
                        await CheckNativeAsync(true, target).ConfigureAwait(false);
                    }
                    catch (Exception) { SetOutcome(target, "Support could not be verified. Check to retry."); }
                    _ = RetryDiscoveryAsync(target, revision);
                });
            }
        }

        // An incomplete mode list does not show that the aircraft has no termination, and the operator cannot see a hidden
        // card. So the scan repeats until the aircraft answers. An armed aircraft gets no new scan, because a scan can
        // delay a payload command. A settings read waits only for a scan that runs now.
        private async Task RetryDiscoveryAsync(OutputController.NativeTarget target, int revision)
        {
            for (int delay = FirstRetryMilliseconds; ; delay = Math.Min(2 * delay, LastRetryMilliseconds))
            {
                if (!Incomplete(target, revision)) { return; }
                await Task.Delay(delay).ConfigureAwait(false);
                if (!Incomplete(target, revision) || !await WaitForReadyAsync(target).ConfigureAwait(false) ||
                    !Incomplete(target, revision)) { return; }
                if (Armed) { continue; }
                await CheckNativeAsync(true, target, disarmedOnly: true).ConfigureAwait(false);
            }
        }

        private bool Incomplete(OutputController.NativeTarget target, int revision)
        {
            bool current = target.IsCurrent;
            lock (_gate)
            { return current && !_disposed && ReferenceEquals(_target, target) && revision == _discoveryRevision && !_listAnswered; }
        }

        private async Task<bool> WaitForReadyAsync(OutputController.NativeTarget target)
        {
            while (target.IsCurrent)
            {
                bool fresh;
                lock (_gate)
                {
                    if (_disposed || !ReferenceEquals(_target, target)) { return false; }
                    fresh = Fresh;
                }
                if (fresh && !target.NativeRequestBusy) { return true; }
                await Task.Delay(100).ConfigureAwait(false);
            }
            return false;
        }

        private bool Observe(OutputController.NativeTarget target, MAVState mav, MAVLink.MAVLinkMessage packet)
        {
            // Never take OutputController's gate while holding our gate: native dispatch guards take the reverse order.
            if (!target.IsCurrent || !ReferenceEquals(target.Connection.MAV, mav) ||
                packet.sysid != target.System || packet.compid != target.Component) { return true; }
            if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.SYSTEM_TIME)
            {
                ObserveBoot(target, packet);
                return true;
            }
            lock (_gate)
            {
                if (_disposed || !ReferenceEquals(_target, target)) { return true; }
                if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.AVAILABLE_MODES)
                {
                    double age = (DateTime.UtcNow - packet.rxtime).TotalSeconds;
                    if (packet.rxtime.Kind != DateTimeKind.Utc || age < 0 || age > 3.5) { return true; }
                    var mode = packet.ToStructure<MAVLink.mavlink_available_modes_t>();
                    bool expected = _requestedIndex == 0 || mode.mode_index == _requestedIndex;
                    if (mode.number_modes == 0 || mode.mode_index == 0 || mode.mode_index > mode.number_modes ||
                        (_requestedIndex != 0 && _modeCount != 0 && mode.number_modes != _modeCount))
                    {
                        _supported = _configurationSupported = false;
                        if (expected) { _discovery?.TrySetResult(null); }
                        return true;
                    }
                    float encodedMode = mode.custom_mode;
                    int terminator = Array.IndexOf(mode.mode_name, (byte)0);
                    string name = Encoding.UTF8.GetString(mode.mode_name, 0,
                        terminator < 0 ? mode.mode_name.Length : terminator);
                    if (string.Equals(name, "TERMINATE", StringComparison.OrdinalIgnoreCase))
                    {
                        bool validMode = mode.custom_mode <= byte.MaxValue && (double)encodedMode == mode.custom_mode;
                        if (!validMode)
                        {
                            _selectable = _supported = _configurationSupported = false;
                            _discovery?.TrySetResult(null);
                            return true;
                        }
                        bool selectable = (mode.properties & (uint)MAVLink.MAV_MODE_PROPERTY.NOT_USER_SELECTABLE) == 0;
                        // A repeated request can give a late second record. It must not undo a nonselectable one.
                        if (_checking != null) { _selectable &= selectable; }
                        else { _selectable = selectable; }
                        if (!selectable) { _supported = false; }
                        _ambiguous |= _mode.HasValue && _mode.Value != mode.custom_mode;
                        // Remember out-of-order IDs for conflicts without establishing selectability.
                        if (expected || !_mode.HasValue) { _mode = mode.custom_mode; _name = name; }
                        if (expected && _requestedIndex != 0) { _seenTermination = _installed = true; }
                    }
                    if (_requestedIndex != 0 && expected)
                    {
                        _modeCount = mode.number_modes;
                        _discovery?.TrySetResult(mode);
                    }
                }
                else
                {
                    var heartbeat = packet.ToStructure<MAVLink.mavlink_heartbeat_t>();
                    double age = (DateTime.UtcNow - packet.rxtime).TotalSeconds;
                    if (heartbeat.autopilot != (byte)MAVLink.MAV_AUTOPILOT.ARDUPILOTMEGA ||
                        packet.rxtime.Kind != DateTimeKind.Utc || age < 0 || age > 3.5) { return true; }
                    _heartbeat = Stopwatch.GetTimestamp() - (long)(age * Stopwatch.Frequency);
                    _armed = (heartbeat.base_mode & (byte)MAVLink.MAV_MODE_FLAG.SAFETY_ARMED) != 0;
                    _observedMode = (heartbeat.base_mode & (byte)MAVLink.MAV_MODE_FLAG.CUSTOM_MODE_ENABLED) != 0
                        ? (uint?)heartbeat.custom_mode : null;
                    // MP 1.3.83 preserves the text for unknown modes, then records the numeric heartbeat itself.
                    if (!_ambiguous && _mode.HasValue && _observedMode == _mode) { mav.cs.mode = _name; }
                }
            }
            return true;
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
                _supported = _configurationSupported = false;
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
        internal bool Supported { get { lock (_gate) { return Fresh && _supported && _selectable && !_ambiguous; } } }
        // This aircraft advertised TERMINATE on this connection. A later failed check or lost link does not clear it.
        internal bool Installed { get { lock (_gate) { return _installed; } } }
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
                    if (_supported && !_armed) { return "TERMINATE supported; aircraft is not armed."; }
                    return _outcome ?? (_supported ? "TERMINATE supported."
                        : "TERMINATE support unverified; Check to retry.");
                }
            }
        }

        internal bool CanRequest
        {
            get { lock (_gate) { return CanSend(_target, _mode); } }
        }

        private bool CanSend(OutputController.NativeTarget target, uint? mode) =>
            !_disposed && ReferenceEquals(_target, target) && target != null && _supported && _selectable && !_ambiguous &&
            mode.HasValue && _mode == mode && Fresh && _armed && _observedMode != mode && ConfigurationCurrent();

        private bool ConfigurationCurrent()
        {
            try
            {
                var parameters = _mav?.param;
                if (parameters == null || !parameters.ContainsKey("AFS_ENABLE") ||
                    !parameters.ContainsKey("AFS_TERM_ACTION") || !parameters.ContainsKey("AFS_TERM_RATE"))
                { return false; }
                float rate = (float)parameters["AFS_TERM_RATE"];
                return (float)parameters["AFS_ENABLE"] == 1 && (float)parameters["AFS_TERM_ACTION"] == 44 &&
                    !float.IsNaN(rate) && !float.IsInfinity(rate) && rate >= 2;
            }
            catch (Exception) { return false; }
        }

        internal Task<bool> CheckAsync() => CheckSupportAsync(true);
        internal Task<bool> CheckConfigurationAsync() => CheckSupportAsync(false);

        private async Task<bool> CheckSupportAsync(bool requireConfigured)
        {
            UpdateBinding();
            Task automatic;
            OutputController.NativeTarget target;
            lock (_gate)
            {
                automatic = _bindingDiscovery; target = _target;
                if (_disposed || target == null || !Fresh) { return false; }
            }
            if (!target.IsCurrent) { return false; }
            if (automatic.IsCompleted) { return await CheckNativeAsync(requireConfigured, target).ConfigureAwait(false); }
            if (await Task.WhenAny(automatic, Task.Delay(DiscoveryTimeoutMilliseconds)).ConfigureAwait(false) != automatic)
            { return false; }
            await automatic.ConfigureAwait(false);
            bool current = target?.IsCurrent == true;
            lock (_gate)
            {
                return current && ReferenceEquals(_target, target) &&
                    (requireConfigured ? _supported : _configurationSupported);
            }
        }

        internal bool CanConfigure(long generation)
        {
            lock (_gate)
            {
                return !_disposed && !_busy && _target?.Generation == generation && _configurationSupported &&
                    !_ambiguous && Fresh && !_armed && !ObservedNow;
            }
        }

        internal void RetireConfiguredSupport()
        {
            lock (_gate)
            {
                _supported = false;
                _bindingRevision++;
                _outcome = "Termination settings are changing; activation unavailable.";
            }
        }

        internal void RefreshConfiguredSupport() => ScheduleDiscovery(_target);

        internal async Task WaitForDiscoveryAsync()
        {
            UpdateBinding();
            Task automatic, checking;
            OutputController.NativeTarget target;
            lock (_gate)
            {
                automatic = _bindingDiscovery;
                checking = _checking?.Task ?? Task.CompletedTask;
                target = _target;
                if (_disposed || target == null || !Fresh)
                { throw new InvalidOperationException("Fresh aircraft heartbeat required before reading settings."); }
            }
            if (!target.IsCurrent) { throw new InvalidOperationException("Aircraft changed; read again."); }
            var discovery = Task.WhenAll(automatic, checking);
            if (await Task.WhenAny(discovery, Task.Delay(DiscoveryTimeoutMilliseconds)).ConfigureAwait(false) != discovery)
            { throw new InvalidOperationException("Aircraft discovery is still pending; retry reading settings."); }
            await discovery.ConfigureAwait(false);
            bool current = target.IsCurrent;
            lock (_gate)
            {
                if (_disposed || !current || !ReferenceEquals(_target, target) || !Fresh)
                { throw new InvalidOperationException("Fresh aircraft heartbeat required before reading settings."); }
            }
            // A retired controller's already-dispatched helper may still own the shared native request.
            if (target.NativeRequestBusy)
            { throw new InvalidOperationException("Aircraft request is still busy; retry reading settings."); }
        }

        private async Task<bool> CheckNativeAsync(bool requireConfigured, OutputController.NativeTarget target,
            bool disarmedOnly = false)
        {
            TaskCompletionSource<bool> checking;
            bool joining;
            lock (_gate)
            {
                if (_disposed || target == null || !ReferenceEquals(_target, target) ||
                    (_busy && _checking == null)) { return false; }
                joining = _checking != null;
                checking = _checking ?? new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
                if (!joining)
                {
                    _checking = checking;
                    _busy = true;
                    _supported = false;
                    _configurationSupported = false;
                    _selectable = true;
                    _seenTermination = false;
                    _requestedIndex = _modeCount = 0;
                    _discovery = null;
                    _outcome = "Checking support...";
                }
            }
            if (joining)
            {
                await checking.Task.ConfigureAwait(false);
                bool current = target.IsCurrent;
                lock (_gate)
                {
                    return current && ReferenceEquals(_target, target) &&
                        (requireConfigured ? _supported : _configurationSupported);
                }
            }
            try
            {
                var clock = Stopwatch.StartNew();
                bool advertised = await DiscoverModesAsync(target, clock, disarmedOnly).ConfigureAwait(false);
                if (!advertised) { return SetOutcome(target, "Native capability discovery was incomplete or invalid."); }
                if (!target.IsCurrent) { return false; }
                float enabled = await ReadWhenAvailableAsync(target, () => target.ReadParameterAsync("AFS_ENABLE"), clock)
                    .ConfigureAwait(false);
                float action = await ReadWhenAvailableAsync(target, () => target.ReadParameterAsync("AFS_TERM_ACTION"), clock)
                    .ConfigureAwait(false);
                float rate = await ReadWhenAvailableAsync(target, () => target.ReadParameterAsync("AFS_TERM_RATE"), clock)
                    .ConfigureAwait(false);
                bool current = target.IsCurrent;
                lock (_gate)
                {
                    if (!current || !ReferenceEquals(_target, target)) { return false; }
                    _supported = advertised && _selectable && !_ambiguous && enabled == 1 && action == 44 &&
                        !float.IsNaN(rate) && !float.IsInfinity(rate) && rate >= 2;
                    _configurationSupported = advertised && !_ambiguous &&
                        target.Connection.MAVlist[target.System, target.Component].param.ContainsKey("AFS_TERM_RATE");
                    _outcome = _supported ? null : "Termination is not configured or selectable.";
                    return requireConfigured ? _supported : _configurationSupported;
                }
            }
            catch (Exception) { return SetOutcome(target, "Support could not be verified. No termination sent."); }
            finally
            {
                lock (_gate)
                {
                    if (ReferenceEquals(_target, target)) { _busy = false; _checking = null; }
                    checking.TrySetResult(true);
                }
            }
        }

        private async Task<T> ReadWhenAvailableAsync<T>(OutputController.NativeTarget target, Func<Task<T>> read,
            Stopwatch clock)
        {
            while (clock.ElapsedMilliseconds < DiscoveryTimeoutMilliseconds && target.IsCurrent)
            {
                lock (_gate)
                {
                    if (_disposed || !ReferenceEquals(_target, target))
                    { throw new InvalidOperationException("Discovery aircraft changed."); }
                }
                if (!target.NativeRequestBusy)
                {
                    try { return await read().ConfigureAwait(false); }
                    catch (OutputController.NativeRequestBusyException) { }
                }
                await Task.Delay(100).ConfigureAwait(false);
            }
            throw new InvalidOperationException("Native discovery connection did not become available.");
        }

        private async Task<bool> DiscoverModesAsync(OutputController.NativeTarget target, Stopwatch clock,
            bool disarmedOnly)
        {
            int count = 1;
            try
            {
                // Request each index: pinned ArduPilot emits only the first record for index zero.
                // Scan the complete list so a later conflicting TERMINATE cannot be accepted.
                for (int index = 1; index <= count; index++)
                {
                    var reply = new TaskCompletionSource<MAVLink.mavlink_available_modes_t?>(
                        TaskCreationOptions.RunContinuationsAsynchronously);
                    lock (_gate)
                    {
                        if (!ReferenceEquals(_target, target) || _disposed) { return false; }
                        _requestedIndex = index;
                        _discovery = reply;
                    }
                    for (int attempt = 0; attempt < ModeRecordAttempts && !reply.Task.IsCompleted; attempt++)
                    {
                        int remaining = DiscoveryTimeoutMilliseconds - (int)clock.ElapsedMilliseconds;
                        if (remaining <= 0 || (disarmedOnly && Armed)) { return false; }
                        var request = ReadWhenAvailableAsync(target,
                            () => target.SendAsync(MAVLink.MAV_CMD.REQUEST_MESSAGE, 435, index,
                                current: () => { lock (_gate) { return ReferenceEquals(_target, target); } }), clock);
                        if (await Task.WhenAny(request, Task.Delay(remaining)).ConfigureAwait(false) != request) { return false; }
                        if (!await request.ConfigureAwait(false))
                        {
                            lock (_gate) { if (ReferenceEquals(_target, target)) { _listAnswered = true; } }
                            return false;
                        }
                        remaining = Math.Min(2500, DiscoveryTimeoutMilliseconds - (int)clock.ElapsedMilliseconds);
                        await Task.WhenAny(reply.Task, Task.Delay(Math.Max(0, remaining))).ConfigureAwait(false);
                    }
                    if (!reply.Task.IsCompleted) { return false; }
                    var record = await reply.Task.ConfigureAwait(false);
                    if (!record.HasValue || !target.IsCurrent) { return false; }
                    count = record.Value.number_modes;
                }
                lock (_gate)
                {
                    if (!ReferenceEquals(_target, target)) { return false; }
                    _listAnswered = true;
                    return _seenTermination && _mode.HasValue && !_ambiguous;
                }
            }
            finally
            {
                lock (_gate)
                {
                    if (ReferenceEquals(_target, target))
                    { _requestedIndex = _modeCount = 0; _discovery = null; }
                }
            }
        }

        // Captured before the confirmation dialog; no future aircraft/profile may inherit that confirmation.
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

        // The time is OutputController.TerminationWaitMs.
        internal const string WaitText = "Termination waits for a NOMAD request, 2 s at most. Nothing sent yet.";
        internal bool WaitsForRequest { get { lock (_gate) { return _busy && _outcome == WaitText; } } }

        // Termination goes before each other NOMAD request. Only a request that uses the link now can delay it.
        internal async Task<string> RequestAsync(long generation, uint mode)
        {
            bool waits = OutputController.BeginTermination();
            try { return await SendRequestAsync(generation, mode, waits).ConfigureAwait(false); }
            finally { OutputController.EndTermination(); }
        }

        private async Task<string> SendRequestAsync(long generation, uint mode, bool waits)
        {
            const string busy = "Mission Planner is busy; no termination sent. " +
                "Use the radio path if the aircraft must stop now.";
            const string changed = "Aircraft, support or input changed; no termination sent.";
            OutputController.NativeTarget target;
            lock (_gate) { target = _target; }
            if (target == null || !target.IsCurrent) { return "Aircraft changed; no termination sent."; }
            if (!waits && target.Connection.giveComport) { return busy; }
            bool Valid() => ReferenceEquals(_target, target) && _bindingRevision == generation && CanSend(target, mode);
            lock (_gate)
            {
                if (_busy || !Valid()) { return changed; }
                _busy = true;
                _outcome = waits ? WaitText : "Termination request pending.";
            }
            try
            {
                if (waits)
                {
                    bool free = await OutputController.WaitForRequestAsync().ConfigureAwait(false);
                    bool same = target.IsCurrent;
                    lock (_gate)
                    {
                        // The confirmation was for the state before the wait.
                        same &= Valid();
                        if (ReferenceEquals(_target, target) && _outcome == WaitText)
                        { _outcome = !same ? changed : free ? "Termination request pending." : busy; }
                    }
                    if (!same) { return changed; }
                    if (!free) { return busy; }
                }
                bool accepted = await target.SendAsync(MAVLink.MAV_CMD.DO_SET_MODE,
                    (float)MAVLink.MAV_MODE_FLAG.CUSTOM_MODE_ENABLED, mode,
                    current: () => { lock (_gate) { return CanSend(target, mode); } }, first: true).ConfigureAwait(false);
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
                SetOutcome(target, busy);
                return busy;
            }
            catch (Exception)
            {
                const string outcome = "Termination outcome is uncertain. Inspect aircraft; do not replay.";
                SetOutcome(target, outcome);
                return outcome;
            }
            finally { lock (_gate) { if (ReferenceEquals(_target, target)) { _busy = false; } } }
        }

        private bool SetOutcome(OutputController.NativeTarget target, string outcome)
        {
            lock (_gate) { if (ReferenceEquals(_target, target)) { _outcome = outcome; } }
            return false;
        }

        private void Invalidate()
        {
            OutputController.NativeTarget target;
            int[] subscriptions;
            lock (_gate)
            {
                target = _target;
                subscriptions = _subscriptions;
                _target = null;
                _bindingRevision++;
                _bootMilliseconds = null;
                _mav = null;
                _subscriptions = Array.Empty<int>();
                _mode = _observedMode = null;
                _name = _outcome = null;
                _heartbeat = 0;
                _discovery?.TrySetResult(null);
                _discovery = null;
                _bindingDiscovery = _checking?.Task ?? _bindingDiscovery;
                _checking = null;
                _requestedIndex = _modeCount = 0;
                _armed = _supported = _configurationSupported = _selectable = _busy = _ambiguous = false;
                _seenTermination = _installed = _listAnswered = false;
            }
            Unsubscribe(target, subscriptions);
        }

        private static void Unsubscribe(OutputController.NativeTarget target, int[] subscriptions)
        {
            foreach (int id in subscriptions) { target.Connection.UnSubscribeToPacketType(id); }
        }

        public void Dispose()
        {
            lock (_gate) { _disposed = true; }
            OutputController.ConnectionChanged -= Invalidate;
            Invalidate();
        }
    }
}
