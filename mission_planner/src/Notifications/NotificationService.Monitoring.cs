// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors

using System;
using System.Diagnostics;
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
            // A log playback is not an aircraft. Mission Planner has system 0 while it opens a connection.
            if (state?.connected != true || connection.logreadmode || mav.sysid == 0)
            {
                ObserveHealthContext(null, null, null);
                return;
            }
            ObserveHealthContext(connection, mav, state);
            _messages = _messages ?? new AircraftMessages((connection, mav.sysid, mav.compid), Clock);
            if (_disposed) { _messages.Dispose(); return; }
            if (!AircraftHeard(mav)) { return; }
            _armedTicks = !_messages.Armed ? 0 : _armedTicks == 0 ? Clock() : _armedTicks;
            Check("Altitude callouts", MAVLink.MAVLINK_MSG_ID.GLOBAL_POSITION_INT, () => CheckAltitudeCallouts(state));
            uint gps = (uint)MAVLink.MAVLINK_MSG_ID.GPS_RAW_INT, ekf = (uint)MAVLink.MAVLINK_MSG_ID.EKF_STATUS_REPORT;
            CheckData(gps, "GPS", "GPS", NotificationCategory.GPS, () => _messages.Sent(gps));
            Check("GPS monitoring", MAVLink.MAVLINK_MSG_ID.GPS_RAW_INT, () => CheckGPSHealth(state));
            foreach (int battery in new[] { 1, 2 })
            {
                uint key = AircraftMessages.BatteryKey(battery);
                CheckData(key, $"BATT{battery}", $"Battery {battery}", NotificationCategory.Battery,
                    () => BatteryHealth.MustSend(mav, battery, _messages.Sent(key)));
                Guard.Try($"Battery {battery} monitoring", () => CheckOneBattery(mav, battery, _messages.Voltage(battery)),
                    Guard.Notify);
            }
            CheckData(ekf, "EKF", "EKF", NotificationCategory.EKF, () => _messages.Sent(ekf));
            Check("EKF monitoring", MAVLink.MAVLINK_MSG_ID.EKF_STATUS_REPORT, CheckEkfReport);
            Check("Rangefinder monitoring", MAVLink.MAVLINK_MSG_ID.RANGEFINDER, () => CheckOpticalFlowHealth(state));
        }

        // A check runs only with a new message: it came since the start or the return of the aircraft, and it did not stop.
        private void Check(string name, MAVLink.MAVLINK_MSG_ID message, Action check)
        { if (_messages.IsNew((uint)message)) { Guard.Try(name, check, Guard.Notify); } }

        private void ObserveHealthContext(MAVLinkInterface connection, MAVState mav, CurrentState state)
        {
            if (ReferenceEquals(connection, _observedConnection) && ReferenceEquals(mav, _observedMav) &&
                ReferenceEquals(state, _observedState)) { return; }
            // Another selection leaves the connection open. The own simulator of NOMAD closes its connection at the end.
            bool lost = _heard && _messages?.Armed == true && _observedConnection.BaseStream?.IsOpen != true &&
                !NativeSimulationConnection.IsOwn(_observedConnection);
            _observedConnection = connection;
            _observedMav = mav;
            _observedState = state;
            _heard = false;
            lock (_lock) { _lastNotificationTime.Clear(); }
            if (lost)
            {
                TellLoss(_messages.Aircraft, true, $"The connection on {LinkName(_messages.Aircraft.Link)} closed while system " +
                    $"{_messages.Aircraft.System} was armed.");
            }
            // A lost aircraft that comes back on a new connection in flight keeps its baselines, so a change is told.
            if (_messages != null && _silentAircraft.Contains(_messages.Aircraft) &&
                (mav == null || _messages.Aircraft.Equals((connection, mav.sysid, mav.compid)))) { _messages.Forget(); return; }
            _messages?.Dispose();
            _messages = null;
            ResetBaselines();
        }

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
            _noData.Clear();
            lock (_lock) { _notifications.ForEach(item => item.Open = false); }
        }

        // The port stays open when the aircraft is off or out of range. The loss is one alert, and the other alerts then wait for
        // the first heartbeat, which gives the arm state, and for their own messages.
        private bool AircraftHeard(MAVState mav)
        {
            var aircraft = _messages.Aircraft;
            if (Clock() - _messages.LastTicks >= SILENT_SECONDS * Stopwatch.Frequency)
            {
                _heard = false;
                _messages.Forget();
                // Without a first packet, there is no aircraft that can be lost.
                if (mav.lastvalidpacket != default && !_silentAircraft.Contains(aircraft))
                {
                    // The last known arm state, also of an aircraft that was silent before the operator selected it.
                    TellLoss(aircraft, mav.cs.armed, $"No data from system {aircraft.System} on {LinkName(aircraft.Link)} for " +
                        $"{SILENT_SECONDS} s. Its other alerts wait until it is back.");
                }
                return false;
            }
            if (_heard) { return true; }
            if (!_messages.Came((uint)MAVLink.MAVLINK_MSG_ID.HEARTBEAT)) { return false; }
            _heard = true;
            _heardTicks = Clock();
            // On the ground, the aircraft was possibly off. In flight, a change during the silence must give its alert.
            if (!_messages.Armed) { ResetBaselines(); }
            if (_silentAircraft.Remove(aircraft))
            {
                AddNotification(NotificationSeverity.Info, NotificationCategory.Link, $"Aircraft {aircraft.System} Heard Again",
                    $"System {aircraft.System} sends data again on {LinkName(aircraft.Link)}.", atOnce: true);
            }
            return true;
        }

        private void TellLoss((MAVLinkInterface, byte System, byte) aircraft, bool armed, string message)
        {
            _silentAircraft.Add(aircraft);
            AddNotification(armed ? NotificationSeverity.Critical : NotificationSeverity.Warning, NotificationCategory.Link,
                $"Aircraft {aircraft.System} Not Heard", message, atOnce: true);
            if (armed) { AudioAlerts.Speak("Aircraft not heard.", component: "aircraft", ignoreRateLimit: true); }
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
            if (last == -1 || fix == last || (fix > last && fix < 3)) { return; }
            bool atOnce = (fix < 3) != (last < 3);
            bool shown = fix < last
                ? AddNotification(NotificationSeverity.Warning, NotificationCategory.GPS, "GPS Fix Degraded",
                    $"GPS changed from {GetGpsFixName(last)} to {GetGpsFixName(fix)}", atOnce)
                : AddNotification(NotificationSeverity.Info, NotificationCategory.GPS, "GPS Fix Improved",
                    $"GPS now has {GetGpsFixName(fix)}", atOnce);
            if (!shown) { _lastGpsFix = last; }
        }

        // The aircraft stops this message when GPS 2 stops, and Mission Planner keeps its last values, so the age counts.
        private static bool SecondGpsHasFix(CurrentState cs)
        {
            var packet = cs.parent?.getPacketLast((uint)MAVLink.MAVLINK_MSG_ID.GPS2_RAW);
            if (packet == null) { return false; }
            double age = (DateTime.UtcNow - packet.rxtime).TotalSeconds;
            return age >= 0 && age < 5 && packet.ToStructure<MAVLink.mavlink_gps2_raw_t>().fix_type >= 3;
        }

        // The alerts of a message stop when the message stops, because the last value is old. So an armed aircraft that does not
        // send a message that it must send gives one alert. label: for the title. name: for the text and the voice.
        private void CheckData(uint key, string label, string name, NotificationCategory category, Func<bool> mustSend) =>
            Guard.Try(name + " data", () =>
            {
                string title = label + " No Data";
                if (_messages.IsNew(key))
                {
                    if (!_noData.Remove(label)) { return; }
                    CloseRows(title);
                    AddNotification(NotificationSeverity.Info, category, label + " Data Again", name + ": the data is back.",
                        atOnce: true);
                    return;
                }
                bool waiting = !_messages.Came(key) &&
                    Clock() - Math.Max(_heardTicks, _armedTicks) < AircraftMessages.OLD_SECONDS * Stopwatch.Frequency;
                // A new arming tells it again. The row stays open after a disarm.
                bool told = _noData.TryGetValue(label, out long arming) && arming == _armedTicks;
                if (_armedTicks == 0 || waiting || told || !mustSend()) { return; }
                _noData[label] = _armedTicks;
                CloseRows(title);
                TellNoData(title, name, category, _lastBattery.TryGetValue(name, out var last) ? last : default);
            }, Guard.Notify);

        private void TellNoData(string title, string name, NotificationCategory category, (double Voltage, int Severity) last)
        {
            bool critical = last.Severity == 2;
            string value = last.Voltage > 0 ? $" Last value {last.Voltage:F1} V." : "";
            string action = critical ? "It was critical - LAND NOW" : "Its other alerts wait until the data is back.";
            AddNotification(critical ? NotificationSeverity.Critical : NotificationSeverity.Warning, category, title,
                $"{name}: no data for {AircraftMessages.OLD_SECONDS} s.{value} {action}", atOnce: true, open: true);
            if (category == NotificationCategory.Battery)
            { AudioAlerts.Play(critical ? AlertKind.BatteryCritical : AlertKind.BatteryWarning); }
            AudioAlerts.Speak($"{name}, no data." + (critical ? " Last value was critical. Land now." : ""),
                component: "data." + name, ignoreRateLimit: true);
        }

        private void CloseRows(string title)
        { lock (_lock) { _notifications.FindAll(item => item.Title == title).ForEach(item => item.Open = false); } }

        private void CheckOneBattery(MAVState mav, int idx, double? voltage)
        {
            if (voltage == null) { return; }
            var state = BatteryHealth.Read(mav, idx, voltage);
            _lastBattery[$"Battery {idx}"] = (voltage.Value, state?.Severity ?? 0);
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
                bool spoken = _lastSpokenSeverity.TryGetValue(idx, out int severity) && severity == 2;
                if (!spoken) { _lastBatterySpeechTicks.Remove(idx); }
                if (CanSpeakBattery(idx))
                {
                    _lastSpokenSeverity[idx] = 2;
                    AudioAlerts.Speak($"Battery {idx} critical, {state.Voltage:F1} volts. Land now.",
                        component: $"battery.{idx}", ignoreRateLimit: true);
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
