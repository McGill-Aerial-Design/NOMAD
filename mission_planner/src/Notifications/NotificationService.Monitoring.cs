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
            if (!AircraftHeard(mav)) { return; }
            Guard.Try("Altitude callouts", () => CheckAltitudeCallouts(state), Guard.Notify);
            Guard.Try("GPS monitoring", () => CheckGPSHealth(state), Guard.Notify);
            Guard.Try("Battery 1 monitoring", () => CheckOneBattery(mav, 1), Guard.Notify);
            Guard.Try("Battery 2 monitoring", () => CheckOneBattery(mav, 2), Guard.Notify);
            Guard.Try("EKF monitoring", () => CheckEkfReport(mav), Guard.Notify);
            Guard.Try("Rangefinder monitoring", () => CheckOpticalFlowHealth(state), Guard.Notify);
        }

        private void ObserveHealthContext(MAVLinkInterface connection, MAVState mav, CurrentState state)
        {
            if (ReferenceEquals(connection, _observedConnection) && ReferenceEquals(mav, _observedMav) &&
                ReferenceEquals(state, _observedState)) { return; }
            _observedConnection = connection;
            _observedMav = mav;
            _observedState = state;
            _heard = false;
            _lastPacket = mav?.lastvalidpacket ?? default;
            _packetTicks = Stopwatch.GetTimestamp();
            _lastGpsFix = -1;
            _gpsSeen = false;
            _noSatellites = 0;
            _observedTicks = Stopwatch.GetTimestamp();
            _lastEkfPositionValidity = -1;
            _altBand = -1;
            _lastBatterySeverity.Clear();
            _lastBatterySpeechTicks.Clear();
            lock (_lock) { _lastNotificationTime.Clear(); }
        }

        // The port stays open when the aircraft is off or out of range, and Mission Planner then keeps the last values. So only a
        // new packet proves that the values are live. The loss is one alert, and the other alerts wait for the next packet.
        private bool AircraftHeard(MAVState mav)
        {
            long now = Stopwatch.GetTimestamp();
            if (mav.lastvalidpacket != _lastPacket)
            {
                _lastPacket = mav.lastvalidpacket;
                _packetTicks = now;
                _heard = true;
                if (_silentSystem == mav.sysid)
                {
                    _silentSystem = -1;
                    ShowFailure("Aircraft", "Aircraft Heard Again", $"System {mav.sysid} sends data again.",
                        NotificationSeverity.Info, NotificationCategory.Link);
                }
                return true;
            }
            if (now - _packetTicks < SILENT_SECONDS * Stopwatch.Frequency) { return _heard; }
            _heard = false;
            // Without a first packet, there is no aircraft that can be lost.
            if (_silentSystem == mav.sysid || _lastPacket == default) { return false; }
            _silentSystem = mav.sysid;
            bool armed = mav.cs.armed;
            ShowFailure("Aircraft", "Aircraft Not Heard", $"No data from system {mav.sysid} for {SILENT_SECONDS} s. " +
                "Its battery, GPS and EKF alerts wait until it is back.",
                armed ? NotificationSeverity.Critical : NotificationSeverity.Warning, NotificationCategory.Link);
            if (armed) { AudioAlerts.Speak("Aircraft not heard.", component: "aircraft", ignoreRateLimit: true); }
            return false;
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

        private void CheckOneBattery(MAVState mav, int idx)
        {
            var state = BatteryHealth.Read(mav, idx);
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
                if (CanSpeakBattery(idx))
                {
                    AudioAlerts.Speak($"Battery {idx} critical, {state.Voltage:F1} volts. Land now.",
                        component: $"battery.{idx}", ignoreRateLimit: true);
                }
            }
            else if (state.Severity == 1 && previousSeverity < 1)
            {
                AudioAlerts.Play(AlertKind.BatteryWarning);
                if (CanSpeakBattery(idx))
                {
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

        // Mission Planner has the flags 0 before the first report, so this reads the report.
        private void CheckEkfReport(MAVState mav)
        {
            var report = mav.getPacketLast((uint)MAVLink.MAVLINK_MSG_ID.EKF_STATUS_REPORT);
            if (report != null) { CheckEKFPositionValidity(report.ToStructure<MAVLink.mavlink_ekf_status_report_t>().flags); }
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
