// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using System.Text;
using System.Threading.Tasks;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    // Reads what the aircraft says about its termination: its mode list, and the settings that the firmware tests before
    // the entry. The termination is available as soon as the TERMINATE record is there. After that, only something that the
    // aircraft said can refuse it: an answer that did not come is a warning.
    // Mission Planner clears its busy flag in the middle of requests at each connection, and then a different reader takes
    // the answer from GetParamAsync or doCommandAsync. So the check writes its requests itself and gets the answers from
    // LinkPackets, which sees each packet. It takes no reservation of the link, so it delays no command.
    internal sealed partial class TerminationController
    {
        private const int CheckTimeoutMs = 30000, BurstMs = 20000, BusyWaitMs = 5000, WriteWaitMs = 3000;
        // The time between two requests on a link that does not answer faster, and the wait for the last answer of a round.
        private const int PaceMs = 200, RefusalWaitMs = 300;
        // Rounds without a new answer before a pause. The pause is short while the termination is not available.
        private const int Rounds = 3, FirstPauseMs = 5000, LastPauseMs = 60000, ShortPauseMs = 10000;
        // Not constant for the tests.
        private static int AnswerWaitMs = 1500, RefusedPauseMs = 60000;

        // The TERMINATE records, by their index in the mode list.
        private readonly Dictionary<int, (uint Mode, string Name, bool Selectable)> _terminations =
            new Dictionary<int, (uint, string, bool)>();
        // The last value of each setting that the aircraft gave.
        private readonly Dictionary<string, float> _settings = new Dictionary<string, float>();
        // What this check has: the records, those of them with TERMINATE, and the settings.
        private readonly HashSet<int> _records = new HashSet<int>(), _named = new HashSet<int>();
        private readonly HashSet<string> _read = new HashSet<string>();
        // Refusals: rounds in which the aircraft refused its first record. Empty lists: complete lists without TERMINATE.
        private int _modeCount, _refusals, _emptyLists, _most;
        // Answered: the check has everything. None: two complete checks said that the aircraft has no termination.
        private bool _answered, _none, _refused, _reading, _waitsForLink, _planeType;
        // Changed: an answer came. Wake: ends the pause. Burst: the end of the requests that run now, or that come next.
        private TaskCompletionSource<bool> _changed = NewSignal(), _wake = NewSignal(), _burst = NewSignal();
        // The last request. It can wait in a stalled link without a limit, and then no other one starts.
        private Task _write = Task.CompletedTask;
        private MAVLinkInterface _writeLink;

        private static TaskCompletionSource<bool> NewSignal() =>
            new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        private static void Signal(ref TaskCompletionSource<bool> signal)
        {
            var old = signal;
            signal = NewSignal();
            old.TrySetResult(true);
        }

        // One for each binding. It does not wait for the one before it, which stops at its next request.
        private async Task ReadAircraftAsync(OutputController.NativeTarget target, MAVState mav)
        {
            int retry = FirstPauseMs;
            bool first = true;
            while (true)
            {
                bool goOn = false;
                try
                {
                    if (!await WaitForReadyAsync(target, first).ConfigureAwait(false)) { return; }
                    first = false;
                    goOn = await ReadBurstAsync(target, mav).ConfigureAwait(false);
                }
                // Also a fault of a different part: a change of the connection runs the code of each part that follows it.
                catch (Exception error) { Log.Warn("Termination check failed: " + error.Message); }
                Task wake;
                lock (_gate)
                {
                    if (!Owns(target)) { return; }
                    // Somebody asked for a new check while this one came to its end.
                    goOn |= _wake.Task.IsCompleted && !_answered;
                    _reading = goOn;
                    if (!goOn) { Signal(ref _burst); }
                    Signal(ref _wake);
                    wake = _wake.Task;
                }
                if (goOn) { retry = FirstPauseMs; continue; }
                for (bool ask = false; !ask;)
                {
                    int pause;
                    lock (_gate) { pause = NextPause(retry); }
                    bool woken = await Task.WhenAny(wake, Task.Delay(pause)).ConfigureAwait(false) == wake;
                    lock (_gate)
                    {
                        if (!Owns(target)) { return; }
                        if (!woken) { AskAgain(); }
                        ask = woken || !_answered;
                        if (ask) { _reading = true; _wake = NewSignal(); }
                    }
                    retry = woken ? FirstPauseMs : Math.Min(2 * retry, LastPauseMs);
                }
            }
        }

        // In _gate. The time until the next look at what is missing or refused.
        private int NextPause(int retry) => _answered && _none && _emptyLists < 2 ? RefusedPauseMs :
            _mode.HasValue && !_answered && Refusing().Count == 0 ? retry : Math.Min(retry, ShortPauseMs);

        // In _gate. The answer to a corrected setting can be lost, and a different station can correct it. So the check asks
        // again for each answer that refuses the termination. Two complete lists without TERMINATE are final. Refusals alone
        // are not: they can belong to a request of Mission Planner.
        private void AskAgain()
        {
            if (!_answered || !_none) { Forget(Refusing()); }
            else if (_emptyLists < 2) { StartAgain(); }
        }

        // In _gate. The settings and the records with which the aircraft refuses.
        private List<object> Refusing()
        {
            var items = new List<object>();
            if (_none) { return items; }
            foreach (string name in Settings.Where(name => ProblemOf(name, _settings) != null))
            {
                items.Add(name);
                if (name == "WP_SPD_DN" || name == "Q_WP_SPD_DN") { items.Add("AFS_TERM_RATE"); }
            }
            if (!_selectable || _ambiguous) { items.AddRange(_terminations.Keys.Cast<object>()); }
            return items;
        }

        // In _gate. The check asks for these items again. What the aircraft said counts until it says something different.
        private void Forget(List<object> items)
        {
            foreach (object item in items)
            {
                if (item is int index) { _records.Remove(index); _named.Remove(index); }
                else { _read.Remove((string)item); }
            }
            if (items.Count == 0) { return; }
            _answered = false;
            _most = Have;
        }
        private int Have => _records.Count + _read.Count + _emptyLists * 256;

        // In _gate. Ends the pause.
        private void Wake()
        {
            _reading = true;
            _wake.TrySetResult(true);
        }

        // In _gate.
        private bool Owns(OutputController.NativeTarget target) => !_disposed && ReferenceEquals(_target, target);

        // Waits for a heartbeat. At the connection, it also waits for the requests of Mission Planner, 5 s at most: its flag
        // can stay set after a fault, and a parameter download on a radio takes minutes. The check does not disturb it.
        private async Task<bool> WaitForReadyAsync(OutputController.NativeTarget target, bool waitForLink)
        {
            var busy = Stopwatch.StartNew();
            while (target.IsCurrent)
            {
                bool wait = waitForLink && busy.ElapsedMilliseconds < BusyWaitMs && target.NativeRequestBusy;
                lock (_gate)
                {
                    if (!Owns(target)) { return false; }
                    _waitsForLink = Fresh && wait;
                    if (Fresh && !wait) { return true; }
                    if (!Fresh) { busy.Restart(); }
                }
                await Task.Delay(100).ConfigureAwait(false);
            }
            return false;
        }

        // Asks for each missing answer in rounds. True: answers still come, so go on at once.
        private async Task<bool> ReadBurstAsync(OutputController.NativeTarget target, MAVState mav)
        {
            TakeSettings(target, mav);
            var clock = Stopwatch.StartNew();
            for (int idle = 0; idle < Rounds;)
            {
                if (clock.ElapsedMilliseconds >= BurstMs) { return idle == 0; }
                List<object> missing;
                lock (_gate)
                {
                    if (!Owns(target)) { return false; }
                    missing = NextRequests();
                    _refused = false;
                }
                if (missing.Count == 0) { return false; }
                foreach (object item in missing)
                {
                    lock (_gate) { if (!Missing(item)) { continue; } }
                    if (!await WriteAsync(target, RequestFor(target, item)).ConfigureAwait(false)) { return false; }
                    await UntilAsync(() => _refused || !Missing(item), PaceMs).ConfigureAwait(false);
                }
                await UntilAsync(() => _refused || !missing.Any(Missing), AnswerWaitMs).ConfigureAwait(false);
                // The record can come a short time after the ACK.
                await UntilAsync(() => !_refused || !missing.Any(Missing), RefusalWaitMs).ConfigureAwait(false);
                lock (_gate)
                {
                    idle = Have > _most ? 0 : idle + 1;
                    _most = Math.Max(_most, Have);
                    // Mission Planner asks for other messages at the connection, and a refusal does not tell its message. So
                    // one burst is not sufficient. The pause between two bursts separates the two checks. A refusal does not
                    // take back a TERMINATE record.
                    if (_refused && _modeCount == 0 && _terminations.Count == 0 && ++_refusals >= 2 * Rounds) { SetNoTermination(); }
                }
            }
            return false;
        }

        // In _gate. Empty: the check is complete.
        private List<object> NextRequests()
        {
            var missing = new List<object>();
            if (_answered) { return missing; }
            if (_modeCount != 0 && _records.Count == _modeCount)
            {
                if (_named.Count == 0)
                {
                    if (++_emptyLists == 2) { SetNoTermination(); return missing; }
                    _records.Clear();
                    _modeCount = 0;
                }
                else
                {
                    foreach (int old in _terminations.Keys.Where(index => !_named.Contains(index)).ToArray()) { _terminations.Remove(old); }
                    SetMode();
                }
            }
            // Each index has its own request: pinned ArduPilot emits only the first record for index zero.
            if (_terminations.Count > 0) { missing.AddRange(Settings.Where(name => Missing(name))); }
            if (_modeCount == 0) { missing.Add(1); return missing; }
            for (int index = 1; index <= _modeCount; index++) { if (Missing(index)) { missing.Add(index); } }
            _answered = missing.Count == 0;
            return missing;
        }

        // In _gate.
        private bool Missing(object item) => item is int index ? !_records.Contains(index) && (_modeCount == 0 || index <= _modeCount) :
            !_read.Contains((string)item) && Settings.Contains((string)item);

        private void SetNoTermination()
        {
            _terminations.Clear();
            SetMode();
            _answered = _none = true;
            _installed = false;
        }

        // In _gate. The records can come in each order, also as answers to a different station.
        private void SetMode()
        {
            var valid = _terminations.Values.Where(item => item.Mode <= byte.MaxValue).ToArray();
            _mode = valid.Length == 0 ? (uint?)null : valid[0].Mode;
            _name = valid.Length == 0 ? null : valid[0].Name;
            _ambiguous = valid.Length != _terminations.Count || valid.Any(item => item.Mode != _mode);
            _selectable = valid.All(item => item.Selectable);
        }

        // In _gate. A new check of an aircraft that answered. What it said counts until it says something different.
        private void StartAgain()
        {
            _records.Clear(); _named.Clear(); _read.Clear();
            _modeCount = _refusals = _emptyLists = _most = 0;
            _answered = false;
        }

        // Mission Planner can have settings that came before this binding. They count at once, but the aircraft is still asked:
        // they can be from before a reboot, or from a different aircraft with the same id. So a value that would refuse is
        // not taken. Also not a descent limit: the wrong one of the two would give the wrong type of aircraft. The list can
        // be locked for 1 s, so this runs in no lock.
        private void TakeSettings(OutputController.NativeTarget target, MAVState mav)
        {
            var known = new Dictionary<string, float>();
            try
            {
                foreach (string name in EntrySettings) { if (mav.param.ContainsKey(name)) { known[name] = (float)mav.param[name]; } }
            }
            catch (Exception) { return; }
            lock (_gate)
            {
                if (!Owns(target)) { return; }
                foreach (var item in known)
                {
                    if (_settings.ContainsKey(item.Key) || ProblemOf(item.Key, known) != null) { continue; }
                    _settings[item.Key] = item.Value;
                }
            }
        }

        private static object RequestFor(OutputController.NativeTarget target, object item)
        {
            if (item is int index)
            {
                return new MAVLink.mavlink_command_long_t { target_system = target.System, target_component = target.Component,
                    command = (ushort)MAVLink.MAV_CMD.REQUEST_MESSAGE, param1 = (uint)MAVLink.MAVLINK_MSG_ID.AVAILABLE_MODES, param2 = index };
            }
            var id = new byte[16];
            Encoding.ASCII.GetBytes((string)item, 0, ((string)item).Length, id, 0);
            return new MAVLink.mavlink_param_request_read_t
            { target_system = target.System, target_component = target.Component, param_index = -1, param_id = id };
        }

        // False: the binding ended, or the link does not take data.
        private async Task<bool> WriteAsync(OutputController.NativeTarget target, object request)
        {
            if (!target.IsCurrent) { return false; }
            Task write;
            lock (_gate)
            {
                if (!Owns(target) || (_writeLink == target.Connection && !_write.IsCompleted)) { return false; }
                _writeLink = target.Connection;
                write = _write = Task.Run(() =>
                {
                    try { target.Connection.sendPacket(request, target.System, target.Component); }
                    catch (Exception error) { Log.Warn("Termination check request failed: " + error.Message); }
                });
            }
            return await Task.WhenAny(write, Task.Delay(WriteWaitMs)).ConfigureAwait(false) == write;
        }

        // The condition runs in _gate, at the start and after each answer.
        private async Task<bool> UntilAsync(Func<bool> condition, int milliseconds)
        {
            var end = Task.Delay(milliseconds);
            while (true)
            {
                Task changed;
                lock (_gate)
                {
                    if (condition()) { return true; }
                    changed = _changed.Task;
                }
                if (await Task.WhenAny(changed, end).ConfigureAwait(false) == end) { return false; }
            }
        }

        // In _gate.
        private void ObserveSetting(MAVLink.mavlink_param_value_t value)
        {
            string name = Encoding.ASCII.GetString(value.param_id).TrimEnd('\0');
            if (!AllSettings.Contains(name)) { return; }
            bool changed = _settings.TryGetValue(name, out float old) && old != value.param_value;
            _settings[name] = value.param_value;
            _read.Add(name);
            // Copter makes its record from these two settings: with a wrong one, TERMINATE is not selectable.
            if (changed && (name == "AFS_ENABLE" || name == "AFS_TERM_ACTION") && _terminations.Count > 0)
            {
                Forget(_terminations.Keys.Cast<object>().ToList());
                Wake();
            }
            Signal(ref _changed);
        }

        // In _gate.
        private void ObserveAck(MAVLink.mavlink_command_ack_t ack)
        {
            // Zero: the sender gives no target.
            if (ack.command != (ushort)MAVLink.MAV_CMD.REQUEST_MESSAGE ||
                (ack.target_system != 0 && ack.target_system != MAVLinkInterface.gcssysid)) { return; }
            if (ack.result == (byte)MAVLink.MAV_RESULT.ACCEPTED) { _refusals = 0; }
            else if (_modeCount == 0) { _refused = true; Signal(ref _changed); }
        }

        // In _gate.
        private void ObserveRecord(MAVLink.mavlink_available_modes_t mode)
        {
            if (mode.mode_index == 0 || mode.mode_index > mode.number_modes) { return; }
            if (mode.number_modes != _modeCount)
            {
                // A different list.
                _records.Clear(); _named.Clear();
                _modeCount = mode.number_modes;
            }
            _records.Add(mode.mode_index);
            _refusals = 0;
            int terminator = Array.IndexOf(mode.mode_name, (byte)0);
            string name = Encoding.UTF8.GetString(mode.mode_name, 0, terminator < 0 ? mode.mode_name.Length : terminator);
            if (string.Equals(name, "TERMINATE", StringComparison.OrdinalIgnoreCase))
            {
                bool selectable = (mode.properties & (uint)MAVLink.MAV_MODE_PROPERTY.NOT_USER_SELECTABLE) == 0;
                _terminations[mode.mode_index] = (mode.custom_mode, name, selectable);
                _named.Add(mode.mode_index);
                _installed = true;
                // The check can be at its end without a termination. This record starts it again.
                if (_none) { _none = _answered = false; _emptyLists = 0; Wake(); }
                SetMode();
            }
            // The last record without the name goes away only after two complete checks.
            else if (_terminations.Count > 1 && _terminations.Remove(mode.mode_index))
            {
                _named.Remove(mode.mode_index);
                SetMode();
            }
            Signal(ref _changed);
        }

        internal Task<bool> CheckAsync() => RunCheckAsync(() => Supported);
        // A mode that is not selectable can be configured.
        internal Task<bool> CheckConfigurationAsync() => RunCheckAsync(() => { lock (_gate) { return _mode.HasValue && !_ambiguous; } });

        // Starts a new check, or continues one that is not complete. It ends with the present requests, 30 s at most.
        private async Task<bool> RunCheckAsync(Func<bool> result)
        {
            UpdateBinding();
            OutputController.NativeTarget target;
            Task burst;
            lock (_gate)
            {
                target = _target;
                if (_disposed || target == null || !Fresh) { return false; }
                if (_answered) { StartAgain(); }
                _outcome = null;
                burst = _burst.Task;
                Wake();
            }
            await Task.WhenAny(burst, Task.Delay(CheckTimeoutMs)).ConfigureAwait(false);
            if (!target.IsCurrent) { return false; }
            lock (_gate) { if (!Owns(target)) { return false; } }
            return result();
        }

        internal bool CanConfigure(long generation)
        {
            lock (_gate)
            {
                return !_disposed && !_busy && _target?.Generation == generation && _mode.HasValue &&
                    !_ambiguous && Fresh && !_armed && !ObservedNow;
            }
        }

        // A confirmation from before the change is not valid after it.
        internal void RetireConfiguredSupport() { lock (_gate) { _bindingRevision++; _outcome = "Termination settings are changing."; } }

        internal void RefreshConfiguredSupport()
        {
            lock (_gate)
            {
                _outcome = null;
                if (_target == null) { return; }
                StartAgain();
                Wake();
            }
        }

        internal async Task WaitForDiscoveryAsync()
        {
            UpdateBinding();
            OutputController.NativeTarget target;
            Task burst;
            lock (_gate)
            {
                target = _target;
                if (_disposed || target == null || !Fresh)
                { throw new InvalidOperationException("Fresh aircraft heartbeat required before reading settings."); }
                burst = _reading ? _burst.Task : Task.CompletedTask;
            }
            if (await Task.WhenAny(burst, Task.Delay(CheckTimeoutMs)).ConfigureAwait(false) != burst)
            { throw new InvalidOperationException("Aircraft discovery is still pending; retry reading settings."); }
            bool current = target.IsCurrent;
            lock (_gate)
            {
                if (!current || !Owns(target) || !Fresh)
                { throw new InvalidOperationException("Fresh aircraft heartbeat required before reading settings."); }
            }
            // A retired controller's already-dispatched helper may still own the shared native request.
            if (target.NativeRequestBusy)
            { throw new InvalidOperationException("Aircraft request is still busy; retry reading settings."); }
        }

        // Each setting that the firmware tests before it enters TERMINATE. Only a plane has the Q_ limit, and only a copter has
        // the other one. The heartbeat does not always tell which it is: Q_MAV_TYPE can give a QuadPlane the type of a copter.
        private static readonly string[] EntrySettings = { "AFS_ENABLE", "AFS_TERM_ACTION", "AFS_TERM_RATE", "AFS_RC",
            "AFS_GEOFENCE", "AFS_RC_FAIL_TIME" };
        private static readonly string[] AllSettings =
            EntrySettings.Concat(new[] { "WP_SPD_DN", "Q_WP_SPD_DN", "AHRS_OPTIONS" }).ToArray();
        private bool Plane => _planeType || _settings.ContainsKey("Q_WP_SPD_DN");
        internal string DescentLimit { get { lock (_gate) { return Plane ? "Q_WP_SPD_DN" : "WP_SPD_DN"; } } }
        private IEnumerable<string> Settings => EntrySettings.Concat(Plane ? new[] { "Q_WP_SPD_DN", "AHRS_OPTIONS" } :
            _settings.ContainsKey("WP_SPD_DN") ? new[] { "WP_SPD_DN" } : new[] { "WP_SPD_DN", "Q_WP_SPD_DN" });

        // Why the firmware refuses TERMINATE with this value, or null.
        private static string ProblemOf(string name, IDictionary<string, float> settings)
        {
            if (!settings.TryGetValue(name, out float value)) { return null; }
            // All digits: a value just below a limit must not look like the limit.
            string Text(float number) => number.ToString("R", CultureInfo.InvariantCulture);
            string expected = null;
            switch (name)
            {
                case "AFS_TERM_ACTION": expected = value == 44 ? null : ", not 44"; break;
                case "AFS_TERM_RATE":
                    expected = float.IsNaN(value) || float.IsInfinity(value) ? ", not a finite number" : value >= 2 ? null : ", below 2";
                    break;
                case "AFS_ENABLE": case "AFS_RC": case "AFS_GEOFENCE": expected = value != 0 ? null : ""; break;
                case "AFS_RC_FAIL_TIME":
                    expected = value > 0 && value <= 4.5f ? null : value > 4.5f ? ", above 4.5" : ", not above 0";
                    break;
                case "AHRS_OPTIONS": expected = ((int)value & 2) != 0 ? null : ", without bit 1"; break;
                case "WP_SPD_DN": case "Q_WP_SPD_DN":
                    // The firmware uses the value without its sign.
                    if (settings.TryGetValue("AFS_TERM_RATE", out float rate) && !(rate <= Math.Abs(value))) { expected = ", below AFS_TERM_RATE " + Text(rate); }
                    break;
            }
            return expected == null ? null : name + " is " + Text(value) + expected;
        }

        // In _gate. Why the aircraft refuses TERMINATE now, as far as it told NOMAD. Null: it gave no reason.
        private string CurrentProblem =>
            _ambiguous ? "the aircraft gives more than one TERMINATE mode, or an invalid one" :
            _none ? "the aircraft has no TERMINATE mode" :
            // In forward flight, a QuadPlane does not test the vertical descent. A wrong setting can be the cause of a mode
            // that is not selectable, so the settings come first.
            EntrySettings.Concat(Plane ? new string[0] : new[] { "WP_SPD_DN" }).Select(name => ProblemOf(name, _settings))
                .FirstOrDefault(problem => problem != null) ??
            (_mode.HasValue && !_selectable ? "the mode is not selectable" : null);
        internal string Problem { get { lock (_gate) { return CurrentProblem; } } }
        // NOMAD does not know which response a QuadPlane selects.
        internal string VerticalProblem
        {
            get
            {
                lock (_gate)
                {
                    return !Plane || !_mode.HasValue || CurrentProblem != null ? null :
                        ProblemOf("AHRS_OPTIONS", _settings) ?? ProblemOf("Q_WP_SPD_DN", _settings);
                }
            }
        }
        // The settings that the aircraft did not give, or null.
        internal string Unread
        {
            get
            {
                lock (_gate)
                {
                    if (!_mode.HasValue) { return null; }
                    var names = Settings.Where(name => !_settings.ContainsKey(name) && (Plane || name != "Q_WP_SPD_DN")).ToArray();
                    return names.Length == 0 ? null : names[0] + (names.Length == 1 ? "" : " and " + (names.Length - 1) + " more") + " not read";
                }
            }
        }
    }
}
