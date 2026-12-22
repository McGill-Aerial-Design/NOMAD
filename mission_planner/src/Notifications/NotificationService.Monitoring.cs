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
            if (System.Threading.Interlocked.CompareExchange(ref _pollGuard, 1, 0) != 0)
                return;

            Guard.Try("Aircraft monitoring", CheckAircraft, Guard.Notify);
            System.Threading.Interlocked.Exchange(ref _pollGuard, 0);
        }

        // docs/operations.md has the table of the alerts: the message, the start, the repeat and the end of each one.
        // Each check has its own guard: a failed check tells the operator, and the other checks still run.
        private void CheckAircraft()
        {
            var connection = MainV2.comPort;
            var mav = connection?.MAV;
            var state = mav?.cs;
            // A log playback is not an aircraft.
            if (state?.connected != true || connection.logreadmode)
            {
                ObserveHealthContext(null, null, null);
                return;
            }
            ObserveHealthContext(connection, mav, state);
            _messages = _messages ?? new AircraftMessages(connection, mav);
            if (!AircraftHeard(connection, mav)) { return; }
            Check("Altitude callouts", MAVLink.MAVLINK_MSG_ID.GLOBAL_POSITION_INT, () => CheckAltitudeCallouts(state));
            Check("GPS monitoring", MAVLink.MAVLINK_MSG_ID.GPS_RAW_INT, () => CheckGPSHealth(state));
            Check("Battery 1 monitoring", MAVLink.MAVLINK_MSG_ID.BATTERY_STATUS, () => CheckOneBattery(mav, 1, _messages.Voltage(1)));
            Check("Battery 2 monitoring", MAVLink.MAVLINK_MSG_ID.BATTERY_STATUS, () => CheckOneBattery(mav, 2, _messages.Voltage(2)));
            Check("EKF monitoring", MAVLink.MAVLINK_MSG_ID.EKF_STATUS_REPORT, CheckEkfReport);
            Check("Rangefinder monitoring", MAVLink.MAVLINK_MSG_ID.RANGEFINDER, () => CheckOpticalFlowHealth(state));
        }

        // A check runs only after its message came since the start or the return of the aircraft.
        private void Check(string name, MAVLink.MAVLINK_MSG_ID message, Action check)
        { if (_messages.Has(message)) { Guard.Try(name, check, Guard.Notify); } }

        private void ObserveHealthContext(MAVLinkInterface connection, MAVState mav, CurrentState state)
        {
            if (ReferenceEquals(connection, _observedConnection) && ReferenceEquals(mav, _observedMav) &&
                ReferenceEquals(state, _observedState)) { return; }
            var (closed, aircraft, armed) = (_observedConnection, _observedMav, _heard && _messages?.Armed == true);
            _observedConnection = connection;
            _observedMav = mav;
            _observedState = state;
            _messages?.Dispose();
            _messages = null;
            _heard = false;
            ResetBaselines();
            lock (_lock) { _lastNotificationTime.Clear(); }
            // Another selection leaves the connection open. The own simulator of NOMAD closes its connection at the end.
            if (armed && closed.BaseStream?.IsOpen != true && !NativeSimulationConnection.IsOwn(closed))
            { TellLoss((closed, aircraft.sysid, aircraft.compid), true, $"The connection closed while system {aircraft.sysid} was armed."); }
        }

        private void ResetBaselines()
        {
            _lastGpsFix = -1;
            _gpsSeen = false;
            _noSatellites = 0;
            _observedTicks = Stopwatch.GetTimestamp();
            _lastEkfPositionValidity = -1;
            _altBand = -1;
            _lastBatterySeverity.Clear();
            _lastBatterySpeechTicks.Clear();
            _lastSpokenSeverity.Clear();
        }

        // The port stays open when the aircraft is off or out of range. The loss is one alert, and the other alerts then wait for
        // the first heartbeat, which gives the arm state, and for their own messages.
        private bool AircraftHeard(MAVLinkInterface connection, MAVState mav)
        {
            var aircraft = (connection, mav.sysid, mav.compid);
            if (Stopwatch.GetTimestamp() - _messages.LastTicks >= SILENT_SECONDS * Stopwatch.Frequency)
            {
                // Without a first packet, there is no aircraft that can be lost.
                bool lost = mav.lastvalidpacket != default && !aircraft.Equals(_silent);
                _heard = false;
                _messages.Forget();
                if (lost)
                {
                    // The last known arm state, also of an aircraft that was silent before the operator selected it.
                    TellLoss(aircraft, mav.cs.armed, $"No data from system {mav.sysid} for {SILENT_SECONDS} s. " +
                        "Its other alerts wait until it is back.");
                }
                return false;
            }
            if (_heard) { return true; }
            if (!_messages.Has(MAVLink.MAVLINK_MSG_ID.HEARTBEAT)) { return false; }
            _heard = true;
            // On the ground, the aircraft was possibly off. In flight, a change during the silence must give its alert.
            if (!_messages.Armed) { ResetBaselines(); }
            if (aircraft.Equals(_silent))
            {
                _silent = default;
                AddNotification(NotificationSeverity.Info, NotificationCategory.Link, $"Aircraft {mav.sysid} Heard Again",
                    $"System {mav.sysid} sends data again.", atOnce: true);
            }
            return true;
        }

        private void TellLoss((MAVLinkInterface, byte System, byte) aircraft, bool armed, string message)
        {
            _silent = aircraft;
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
                Stopwatch.GetTimestamp() - _observedTicks >= GPS_START_SECONDS * Stopwatch.Frequency;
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

        private void CheckOneBattery(MAVState mav, int idx, double? voltage)
        {
            if (voltage == null) { return; } // Only the other battery sent its message.
            var state = BatteryHealth.Read(mav, idx, voltage);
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
            long now = Stopwatch.GetTimestamp();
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
            int flags = _messages.EkfFlags ?? 0;
            // The first report is normally only the baseline. An armed aircraft had a position, so no position is a loss.
            if (_lastEkfPositionValidity == -1 && _messages.Armed && (flags & 0x18) == 0) { _lastEkfPositionValidity = 0x18; }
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
