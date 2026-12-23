// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors

using System;
using System.Diagnostics;
using System.Linq;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    public partial class NotificationService
    {
        private void MonitorTimer_Elapsed(object sender, System.Timers.ElapsedEventArgs e)
        {
            if (_disposed || System.Threading.Interlocked.CompareExchange(ref _pollGuard, 1, 0) != 0)
                return;

            Guard.Try("Aircraft monitoring", CheckAircraft, Guard.Notify);
            System.Threading.Interlocked.Exchange(ref _pollGuard, 0);
        }

        // docs/operations.md has the table of the alerts: the message, the start, the repeat and the end of each one.
        // Each check has its own guard: a failed check tells the operator, and the other checks still run.
        private void CheckAircraft()
        {
            var connection = MainV2.comPort;
            LinkPackets.Watch(connection);
            var mav = connection?.MAV;
            var state = mav?.cs;
            // A log playback is not an aircraft. Mission Planner has system 0 before the first aircraft of a connection object.
            if (state?.connected != true || connection.logreadmode || mav.sysid == 0)
            {
                ObserveHealthContext(null, null, null);
                if (_messages == null) { return; }
                // An aircraft that was lost in flight stays lost after its connection closed.
                if (connection?.logreadmode == true) { EndSelection(); }
                else { TellOutage(Outage.NotHeard, true, $"Still no data from system {_messages.Aircraft.System}."); }
                return;
            }
            ObserveHealthContext(connection, mav, state);
            if (_messages == null) { StartSelection(connection, mav); }
            if (_disposed) { _messages.Dispose(); return; }
            if (!AircraftHeard(mav)) { return; }
            NoteArmState(_messages.Armed);
            CheckData((uint)MAVLink.MAVLINK_MSG_ID.HEARTBEAT, "Heartbeat", "Heartbeat", NotificationCategory.Link, () => true);
            Check("Altitude callouts", MAVLink.MAVLINK_MSG_ID.GLOBAL_POSITION_INT, () => CheckAltitudeCallouts(state));
            uint gps = (uint)MAVLink.MAVLINK_MSG_ID.GPS_RAW_INT, ekf = (uint)MAVLink.MAVLINK_MSG_ID.EKF_STATUS_REPORT;
            CheckData(gps, "GPS", "GPS", NotificationCategory.GPS, () => _messages.Sent(gps));
            Check("GPS monitoring", MAVLink.MAVLINK_MSG_ID.GPS_RAW_INT, () => CheckGPSHealth(state));
            foreach (int battery in new[] { 1, 2 })
            {
                uint key = AircraftMessages.BatteryKey(battery);
                CheckData(key, $"BATT{battery}", $"Battery {battery}", NotificationCategory.Battery,
                    () => BatteryHealth.MustSend(mav, battery, _messages.Sent(key) || _lastBattery.ContainsKey(battery)), battery);
                RunCheck($"Battery {battery} limits", () => CheckLimits(mav, battery));
                RunCheck($"Battery {battery} monitoring", () => CheckOneBattery(mav, battery, _messages.Voltage(battery)));
            }
            CheckData(ekf, "EKF", "EKF", NotificationCategory.EKF, () => _messages.Sent(ekf));
            Check("EKF monitoring", MAVLink.MAVLINK_MSG_ID.EKF_STATUS_REPORT, CheckEkfReport);
            Check("Rangefinder monitoring", MAVLink.MAVLINK_MSG_ID.RANGEFINDER, () => CheckOpticalFlowHealth(state));
        }

        // A check runs only with a new message: it came since the start or the return of the aircraft, and it did not stop.
        private void Check(string name, MAVLink.MAVLINK_MSG_ID message, Action check)
        { if (_messages.IsNew((uint)message)) { RunCheck(name, check); } }

        // The service can end while a check runs. Then the next checks do nothing.
        private void RunCheck(string name, Action check) { if (!_disposed) { Guard.Try(name, check, Guard.Notify); } }

        private void ObserveHealthContext(MAVLinkInterface connection, MAVState mav, CurrentState state)
        {
            if (ReferenceEquals(connection, _observedConnection) && ReferenceEquals(mav, _observedMav) &&
                ReferenceEquals(state, _observedState)) { return; }
            // Another selection leaves the connection open. The own simulator of NOMAD closes its connection at the end.
            bool closed = _messages != null && !IsOpen(_messages.Aircraft.Link);
            bool own = closed && NativeSimulationConnection.IsOwn(_messages.Aircraft.Link);
            if (_heard) { NoteArmState(_messages.Armed); }
            bool lost = closed && !own && _outage != Outage.NotHeard && WasHeard(_observedMav) && WasArmed(_observedMav);
            _observedConnection = connection;
            _observedMav = mav;
            _observedState = state;
            _heard = false;
            lock (_lock) { _lastNotificationTime.Clear(); }
            if (lost)
            {
                TellOutage(Outage.NotHeard, true, $"The connection on {LinkName(_messages.Aircraft.Link)} closed while system " +
                    $"{_messages.Aircraft.System} was armed.");
            }
            if (own) { _silentAircraft.Remove(_messages.Aircraft); }
            // An aircraft that comes back on the same link in flight keeps its baselines, so a change is told.
            bool same = mav == null ? _outage == Outage.NotHeard && _outageArmed && !own
                : _messages?.Aircraft.Equals((connection, mav.sysid, mav.compid)) == true;
            if (same) { _messages.Forget(); return; }
            // If the selected link closes, Mission Planner selects another open link. With the same aircraft on it, a critical
            // battery stays critical.
            bool moved = closed && !own && mav != null &&
                (_messages.Aircraft.System, _messages.Aircraft.Component) == (mav.sysid, mav.compid);
            var batteries = moved ? _lastBattery.ToList() : null;
            EndSelection();
            batteries?.ForEach(item => _lastBattery[item.Key] = item.Value);
        }

        private void StartSelection(MAVLinkInterface connection, MAVState mav)
        {
            _messages = new AircraftMessages((connection, mav.sysid, mav.compid), Clock);
            _packetTicks = Clock();
            // The aircraft or its battery is possibly silent now. Then these are its last values.
            foreach (int battery in new[] { 1, 2 })
            {
                var last = BatteryHealth.Read(mav, battery);
                if (last != null) { _lastBattery[battery] = (last.Voltage, last.Severity); }
            }
        }

        private void EndSelection()
        {
            _messages?.Dispose();
            _messages = null;
            ResetBaselines();
        }

        private static bool IsOpen(MAVLinkInterface link) => link.BaseStream?.IsOpen == true;

        private void NoteArmState(bool armed) => _armedTicks = !armed ? 0 : _armedTicks == 0 ? Clock() : _armedTicks;

        private bool WasHeard(MAVState mav) => _messages.Sent((uint)MAVLink.MAVLINK_MSG_ID.HEARTBEAT) ||
            (mav != null && mav.lastvalidpacket != default);

        // The last known arm state. For an aircraft that is silent since its selection, only Mission Planner knows it.
        private bool WasArmed(MAVState mav) => _messages.Sent((uint)MAVLink.MAVLINK_MSG_ID.HEARTBEAT) ? _armedTicks != 0
            : mav?.cs?.armed == true;

        private static string LinkName(MAVLinkInterface link)
        {
            string name = null;
            Guard.Try("Link name", () => name = link.BaseStream?.PortName, Guard.LogOnly);
            return string.IsNullOrEmpty(name) ? "the selected link" : name;
        }

        private void ResetBaselines()
        {
            _lastGpsFix = -1;
            _gpsSeen = false;
            _noSatellites = 0;
            _observedTicks = Clock();
            _lastEkfPositionValidity = -1;
            _altBand = -1;
            _lastBatterySeverity.Clear();
            _lastBattery.Clear();
            _lastBatterySpeechTicks.Clear();
            _lastSpokenSeverity.Clear();
            _stoppedAlarms.Clear();
            _outage = Outage.None;
            _dataTicks = _armedTicks = 0;
            bool closed;
            lock (_lock) { closed = _notifications.Any(item => item.Open); _notifications.ForEach(item => item.Open = false); }
            if (closed) { NotificationsCleared?.Invoke(this, EventArgs.Empty); } // The list shows the open rows first.
        }

        // The port stays open when the aircraft is off or out of range. The loss is one alert, and the other alerts then wait for
        // the first heartbeat, which gives the arm state, and for their own messages.
        private bool AircraftHeard(MAVState mav)
        {
            var aircraft = _messages.Aircraft;
            _messages.Settle();
            bool moved = mav.lastvalidpacket != _lastValidPacket;
            _lastValidPacket = mav.lastvalidpacket;
            if (moved) { _packetTicks = Clock(); }
            if (Clock() - _messages.LastTicks >= SILENT_SECONDS * Stopwatch.Frequency)
            {
                if (_heard) { NoteArmState(_messages.Armed); }
                _heard = false;
                _dataTicks = 0;
                _messages.Forget();
                bool silent = Clock() - _packetTicks >= SILENT_SECONDS * Stopwatch.Frequency;
                // Mission Planner gets packets, but NOMAD does not: its handler is lost. The event has no lock, so a second
                // subscription can remove a handler of Mission Planner. So only the operator can repair it.
                _missedChecks = silent ? 0 : moved ? _missedChecks + 1 : _missedChecks;
                if (_missedChecks >= MISSED_CHECKS)
                {
                    NoteArmState(mav.cs.armed);
                    TellOutage(Outage.AlertsOff, _armedTicks != 0, $"NOMAD does not get the data of system {aircraft.System} on " +
                        $"{LinkName(aircraft.Link)}. Restart Mission Planner after the flight.");
                }
                // Without a first packet, there is no aircraft that can be lost.
                else if (silent && WasHeard(mav))
                {
                    TellOutage(Outage.NotHeard, WasArmed(mav), _outage == Outage.NotHeard
                        ? $"Still no data from system {aircraft.System} on {LinkName(aircraft.Link)}."
                        : $"No data from system {aircraft.System} on {LinkName(aircraft.Link)} for {SILENT_SECONDS} s. " +
                            "Its other alerts wait until it is back.");
                }
                return false;
            }
            _missedChecks = 0;
            if (_heard) { return true; }
            if (!_messages.Came((uint)MAVLink.MAVLINK_MSG_ID.HEARTBEAT))
            {
                if (_dataTicks == 0) { _dataTicks = Clock(); }
                if (Clock() - _dataTicks >= _messages.OldSeconds * Stopwatch.Frequency)
                { TellOutage(Outage.AlertsOff, WasArmed(mav), $"System {aircraft.System} sends data, but no heartbeat."); }
                return false;
            }
            _heard = true;
            _dataTicks = 0;
            _heardTicks = Clock();
            bool alertsWereOff = _outage == Outage.AlertsOff;
            CloseOutage();
            // On the ground, the aircraft was possibly off. In flight, a change during the silence must give its alert.
            if (!_messages.Armed) { ResetBaselines(); }
            TellReturn(aircraft, alertsWereOff);
            return true;
        }

        private string OutageTitle(Outage outage) =>
            outage == Outage.NotHeard ? $"Aircraft {_messages.Aircraft.System} Not Heard" : "Flight Alerts Off";

        // No check runs, because the aircraft is silent (NotHeard), or because its data cannot be used (AlertsOff). The alarm of a
        // critical battery stops too, so the alert says it, and in flight it comes again.
        private void TellOutage(Outage outage, bool armed, string cause)
        {
            string title = OutageTitle(outage);
            var critical = _lastBattery.Where(item => armed && item.Value.Severity == 2).OrderBy(item => item.Key).ToList();
            // A new arming tells it again.
            bool told = _outage == outage && (_outageArmed || !armed);
            _outageArmed = armed;
            if (told && (critical.Count == 0 || SecondsSinceVoice(title) < CRITICAL_REPEAT_SECONDS)) { return; }
            if (_outage != outage) { CloseOutage(); }
            _outage = outage;
            if (outage == Outage.NotHeard) { _silentAircraft.Add(_messages.Aircraft); }
            // This alert replaces the one of the heartbeat, so the return is one message.
            _stoppedAlarms.Remove(NO_HEARTBEAT);
            CloseRows(NO_HEARTBEAT);
            string voice = outage == Outage.NotHeard ? "Aircraft not heard." : "Flight alerts are off.";
            if (critical.Count > 0)
            {
                cause += " Last critical value: " +
                    string.Join(", ", critical.Select(item => $"Battery {item.Key} {item.Value.Voltage:F1} V")) + " - LAND NOW";
                string batteries = string.Join(" and ", critical.Select(item => $"Battery {item.Key}"));
                voice += $" Last value of {batteries} was critical. Land now.";
            }
            if (outage == Outage.AlertsOff && !told) { Log.Warn("Flight alerts are off. " + cause); }
            AddNotification(armed ? NotificationSeverity.Critical : NotificationSeverity.Warning, NotificationCategory.Link,
                title, cause, atOnce: true, open: true);
            if (armed && (critical.Count > 0 || SecondsSinceVoice(title) >= VOICE_SECONDS))
            {
                NoteVoice(title);
                AudioAlerts.Speak(voice, component: "aircraft", ignoreRateLimit: true, critical: true);
            }
        }

        private void CloseOutage()
        {
            if (_outage != Outage.None) { CloseRows(OutageTitle(_outage)); }
            _outage = Outage.None;
        }

        private double SecondsSinceVoice(string title) => _voiceTicks.TryGetValue((_messages.Aircraft, title), out long ticks)
            ? (Clock() - ticks) / (double)Stopwatch.Frequency : double.MaxValue;

        private void NoteVoice(string title) => _voiceTicks[(_messages.Aircraft, title)] = Clock();

        // The aircraft is back on its link, or on a new link after its link closed. One return is one message.
        private void TellReturn((MAVLinkInterface Link, byte System, byte Component) aircraft, bool alertsWereOff)
        {
            int back = _silentAircraft.RemoveWhere(item => (item.System, item.Component) == (aircraft.System, aircraft.Component) &&
                (ReferenceEquals(item.Link, aircraft.Link) || !IsOpen(item.Link)));
            bool Gone(MAVLinkInterface link) => !IsOpen(link) && !MainV2.Comports.Contains(link);
            _silentAircraft.RemoveWhere(item => Gone(item.Link));
            foreach (var voice in _voiceTicks.Keys.Where(item => Gone(item.Aircraft.Link)).ToList()) { _voiceTicks.Remove(voice); }
            if (back > 0)
            {
                AddNotification(NotificationSeverity.Info, NotificationCategory.Link, $"Aircraft {aircraft.System} Heard Again",
                    $"System {aircraft.System} sends data again on {LinkName(aircraft.Link)}. The flight checks run again.",
                    atOnce: true);
            }
            else if (alertsWereOff)
            {
                AddNotification(NotificationSeverity.Info, NotificationCategory.Link, "Flight Alerts On",
                    "The flight checks run again.", atOnce: true);
            }
        }

        private void CheckGPSHealth(CurrentState cs)
        {

            int satCount = (int)cs.satcount;
            int gpsFix = (int)cs.gpsstatus;
            double hdop = cs.gpshdop;

            // Fix 0 is "no GPS", but a GPS that stopped also gives it. A receiver starts with 0 satellites. With a fix,
            // 0 satellites is an unknown count.
            _gpsSeen |= gpsFix > 0;
            bool noSatellites = satCount == 0 && gpsFix < 2 && _gpsSeen &&
                Clock() - _observedTicks >= GPS_START_SECONDS * Stopwatch.Frequency;
            int severity = !noSatellites ? 0 : SecondGpsHasFix(cs) ? 1 : 2;
            // On the ground, only a change to a worse state gives an alert. The cooldown can drop the alert, because 1 to 4
            // satellites use the same title. Then the next check tries again.
            bool shown = severity > (cs.armed ? 0 : _noSatellites) && (severity == 1
                ? AddNotification(NotificationSeverity.Warning, NotificationCategory.GPS,
                    "GPS 1 No Satellites", "GPS 1 has no satellites. GPS 2 has a fix.")
                : AddNotification(NotificationSeverity.Critical, NotificationCategory.GPS,
                    "GPS Critical", "Only 0 satellites visible - position unreliable"));
            if (shown || severity < _noSatellites) { _noSatellites = severity; }

            if (satCount < GPS_MIN_SATS_CRITICAL && satCount > 0)
            {
                AddNotification(NotificationSeverity.Critical, NotificationCategory.GPS,
                    "GPS Critical", $"Only {satCount} satellites visible - position unreliable");
            }
            else if (satCount < GPS_MIN_SATS_WARNING && satCount > 0)
            {
                AddNotification(NotificationSeverity.Warning, NotificationCategory.GPS,
                    "GPS Low Sats", $"{satCount} satellites - consider better position");
            }

            CheckGpsFix(gpsFix);

            if (hdop > GPS_HDOP_CRITICAL && hdop < 99)
            {
                AddNotification(NotificationSeverity.Critical, NotificationCategory.GPS,
                    "GPS HDOP Critical", $"HDOP {hdop:F1} - position accuracy degraded");
            }
            else if (hdop > GPS_HDOP_WARNING && hdop < 99)
            {
                AddNotification(NotificationSeverity.Warning, NotificationCategory.GPS,
                    "GPS HDOP High", $"HDOP {hdop:F1} - reduced accuracy");
            }
        }

        // The loss and the return of the 3D fix are told at once. All other changes keep the cooldown, because an RTK fix can
        // change each second. A change that the cooldown dropped is not told yet, so the next check compares with the old fix.
        private void CheckGpsFix(int fix)
        {
            int last = _lastGpsFix;
            _lastGpsFix = fix;
            // The first report is normally only the baseline. An armed aircraft had a 3D fix, so less is a loss.
            bool first = last == -1 && fix < 3 && _messages?.Armed == true;
            if (first) { last = 3; }
            if (last == -1 || fix == last || (fix > last && fix < 3)) { return; }
            bool atOnce = (fix < 3) != (last < 3);
            bool shown = fix < last
                ? AddNotification(NotificationSeverity.Warning, NotificationCategory.GPS, "GPS Fix Degraded",
                    first ? $"The aircraft is armed, and its GPS has {GetGpsFixName(fix)}"
                        : $"GPS changed from {GetGpsFixName(last)} to {GetGpsFixName(fix)}", atOnce)
                : AddNotification(NotificationSeverity.Info, NotificationCategory.GPS, "GPS Fix Improved",
                    $"GPS now has {GetGpsFixName(fix)}", atOnce);
            if (!shown) { _lastGpsFix = first ? -1 : last; }
        }

        // The aircraft stops this message when GPS 2 stops, and Mission Planner keeps its last values, so the age counts.
        private static bool SecondGpsHasFix(CurrentState cs)
        {
            var packet = cs.parent?.getPacketLast((uint)MAVLink.MAVLINK_MSG_ID.GPS2_RAW);
            if (packet == null) { return false; }
            double age = (DateTime.UtcNow - packet.rxtime).TotalSeconds;
            return age >= 0 && age < 5 && packet.ToStructure<MAVLink.mavlink_gps2_raw_t>().fix_type >= 3;
        }

        private const string NO_HEARTBEAT = "Heartbeat No Data";

        // The alerts of a message stop when the message stops, because the last value is old. So an armed aircraft that does not
        // send a message that it must send gives one alert. label: for the title. name: for the text and the voice.
        private void CheckData(uint key, string label, string name, NotificationCategory category, Func<bool> mustSend,
            int battery = 0) => RunCheck(name + " data", () =>
            {
                string title = label + " No Data";
                if (_messages.IsNew(key))
                {
                    TellAlarmWorks(title, label + " Data Again", name + ": the data is back.", category);
                    return;
                }
                bool waiting = !_messages.Came(key) &&
                    Clock() - Math.Max(_heardTicks, _armedTicks) < _messages.OldSeconds * Stopwatch.Frequency;
                if (_armedTicks == 0 || waiting || !mustSend()) { return; }
                string text = _stoppedAlarms.ContainsKey(title) ? "still no data." : $"no data for {_messages.OldSeconds} s.";
                string rest = category == NotificationCategory.Link ? "NOMAD uses the last arm state."
                    : "Its other alerts wait until the data is back.";
                TellAlarmStopped(title, category, battery, $"{name}: {text}", rest, $"{name}, no data.");
            });

        // Without the parameters, NOMAD does not know the limits of a battery.
        private void CheckLimits(MAVState mav, int battery)
        {
            string label = $"BATT{battery}", name = $"Battery {battery}", title = label + " Limits Not Loaded";
            if (BatteryHealth.LimitsKnown(mav, battery))
            {
                TellAlarmWorks(title, label + " Limits Loaded", name + ": its low and critical alarms work.",
                    NotificationCategory.Battery);
                return;
            }
            // Mission Planner normally loads the parameters after it connects.
            bool waiting = _messages.InTransfer || Clock() - _heardTicks < _messages.OldSeconds * Stopwatch.Frequency;
            if (_messages.Voltage(battery) == null || (waiting && !WasCritical(battery))) { return; }
            TellAlarmStopped(title, NotificationCategory.Battery, battery, $"{name}: its limits are not loaded.",
                "It has no low or critical alarm.", $"{name}, limits not loaded.");
        }

        private bool WasCritical(int battery) =>
            _armedTicks != 0 && _lastBattery.TryGetValue(battery, out var last) && last.Severity == 2;

        // A new arming tells it again. The row stays open after a disarm. In flight, an alarm of a critical battery that cannot run
        // comes again until it can run.
        private void TellAlarmStopped(string title, NotificationCategory category, int battery, string text, string rest,
            string voice)
        {
            bool armed = _armedTicks != 0, critical = WasCritical(battery);
            bool told = _stoppedAlarms.TryGetValue(title, out long arming) && (!armed || arming == _armedTicks);
            if (told && (!critical || SecondsSinceVoice(title) < CRITICAL_REPEAT_SECONDS)) { return; }
            _stoppedAlarms[title] = _armedTicks;
            string value = _lastBattery.TryGetValue(battery, out var last) ? $" Last value {last.Voltage:F1} V." : "";
            AddNotification(critical ? NotificationSeverity.Critical : NotificationSeverity.Warning, category, title,
                $"{text}{value} {(critical ? "It was critical - LAND NOW" : rest)}", atOnce: true, open: true);
            // A slow message can stop and come back again and again. The rows follow it, but the voice is not repeated each time.
            if (!armed || (!critical && SecondsSinceVoice(title) < VOICE_SECONDS)) { return; }
            NoteVoice(title);
            if (category == NotificationCategory.Battery)
            { AudioAlerts.Play(critical ? AlertKind.BatteryCritical : AlertKind.BatteryWarning); }
            AudioAlerts.Speak(voice + (critical ? " Last value was critical. Land now." : ""),
                component: title, ignoreRateLimit: true, critical: critical);
        }

        private void TellAlarmWorks(string title, string endTitle, string text, NotificationCategory category)
        {
            if (!_stoppedAlarms.Remove(title)) { return; }
            CloseRows(title);
            AddNotification(NotificationSeverity.Info, category, endTitle, text, atOnce: true);
        }

        private void CloseRows(string title)
        { lock (_lock) { _notifications.FindAll(item => item.Title == title).ForEach(item => item.Open = false); } }

        private void CheckOneBattery(MAVState mav, int idx, double? voltage)
        {
            if (voltage == null) { return; }
            var state = BatteryHealth.Read(mav, idx, voltage);
            // The filter hides a fast fall for some messages. So the last value is the lower one.
            double lowest = Math.Min(voltage.Value, _messages.RawVoltage(idx) ?? voltage.Value);
            int severity = BatteryHealth.Read(mav, idx, lowest)?.Severity ?? 0;
            // Without the limits, a critical battery stays critical.
            if (!BatteryHealth.LimitsKnown(mav, idx) && _lastBattery.TryGetValue(idx, out var before))
            { severity = Math.Max(severity, before.Severity); }
            _lastBattery[idx] = (lowest, severity);
            if (state == null) return;

            string label = $"BATT{idx}";
            string detail = $"{label}: {state.Voltage:F1}V";
            if (state.HasRemainingCapacity)
                detail += $" · {state.RemainingMah:F0}/{state.CapacityMah:F0} mAh";

            if (state.Severity == 2)
            {
                AddNotification(NotificationSeverity.Critical, NotificationCategory.Battery,
                    $"{label} Critical", $"{detail} — {state.Reason} - LAND NOW");
            }
            else if (state.Severity == 1)
            {
                AddNotification(NotificationSeverity.Warning, NotificationCategory.Battery,
                    state.BelowArmVoltage ? $"{label} Below Arm Voltage" : $"{label} Low",
                    $"{detail} — {state.Reason}");
            }

            int previousSeverity = _lastBatterySeverity.TryGetValue(idx, out var value) ? value : 0;
            if (state.Severity == 2)
            {
                AudioAlerts.Play(AlertKind.BatteryCritical);
                // A phrase about a low battery does not delay the critical one.
                bool spoken = _lastSpokenSeverity.TryGetValue(idx, out int last) && last == 2;
                if (!spoken) { _lastBatterySpeechTicks.Remove(idx); }
                if (CanSpeakBattery(idx))
                {
                    _lastSpokenSeverity[idx] = 2;
                    AudioAlerts.Speak($"Battery {idx} critical, {state.Voltage:F1} volts. Land now.",
                        component: $"battery.{idx}", ignoreRateLimit: true, critical: true);
                }
            }
            else if (state.Severity == 1 && previousSeverity < 1)
            {
                AudioAlerts.Play(AlertKind.BatteryWarning);
                if (CanSpeakBattery(idx))
                {
                    _lastSpokenSeverity[idx] = 1;
                    string phrase = state.BelowArmVoltage
                        ? $"Battery {idx} below arming voltage, {state.Voltage:F1} volts."
                        : $"Battery {idx} low, {state.Voltage:F1} volts.";
                    AudioAlerts.Speak(phrase, component: $"battery.{idx}", ignoreRateLimit: true);
                }
            }
            _lastBatterySeverity[idx] = state.Severity;
        }

        private bool CanSpeakBattery(int idx)
        {
            long now = Clock();
            if (_lastBatterySpeechTicks.TryGetValue(idx, out var last)
                && (now - last) / (double)Stopwatch.Frequency < BatterySpeechInterval.TotalSeconds)
            {
                return false;
            }
            _lastBatterySpeechTicks[idx] = now;
            return true;
        }

        private void CheckEkfReport()
        {
            int flags = _messages.TakeEkfFlags();
            // The first report is normally only the baseline. An armed aircraft had a position, so no position is a loss.
            if (_lastEkfPositionValidity == -1 && _messages.Armed && flags == 0) { _lastEkfPositionValidity = 0x18; }
            CheckEKFPositionValidity(flags);
        }

        // A higher value is better: absolute and relative, only absolute, only relative, nothing.
        private void CheckEKFPositionValidity(int flags)
        {
            int validity = flags & 0x18;
            int last = _lastEkfPositionValidity;
            _lastEkfPositionValidity = validity;
            if (last != -1 && validity != last)
            {
                string description = validity switch
                {
                    0x18 => "Absolute and relative horizontal position valid",
                    0x10 => "Absolute horizontal position valid",
                    0x08 => "Relative horizontal position valid",
                    _ => "No horizontal position validity reported"
                };
                AddNotification(validity == 0 ? NotificationSeverity.Critical :
                        validity < last ? NotificationSeverity.Warning : NotificationSeverity.Info,
                    NotificationCategory.EKF,
                    validity == 0 ? "EKF Position Unavailable" : "EKF Position Validity Changed", description, atOnce: true);
            }
        }

        private int _altBand = -1;

        private void CheckAltitudeCallouts(CurrentState cs)
        {
            if (!AudioAlerts.AltitudeCalloutsEnabled || !cs.armed)
            {
                _altBand = -1;
                return;
            }

            var altitude = AltitudeUnits.ToMeters(cs.alt, CurrentState.multiplieralt);
            if (!altitude.HasValue) { _altBand = -1; return; }
            string phrase = AltitudeCallout.Next(altitude.Value, ref _altBand);
            if (phrase != null)
                AudioAlerts.Speak(phrase, component: "altitude", ignoreRateLimit: true);
        }

        private void CheckOpticalFlowHealth(CurrentState cs)
        {
            var rangeMeters = AltitudeUnits.ToMeters(cs.sonarrange, CurrentState.multiplieralt);
            if (rangeMeters.HasValue && rangeMeters.Value >= 100)
            {
                AddNotification(NotificationSeverity.Warning, NotificationCategory.OpticalFlow,
                    "Rangefinder Issue", $"Rangefinder reading abnormal: {rangeMeters.Value:F1}m");
            }
        }
    }
}
