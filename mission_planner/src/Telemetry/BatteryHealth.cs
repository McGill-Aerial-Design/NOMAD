// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
// ============================================================
// NOMAD Battery Health - vehicle-parameter-driven thresholds
// ============================================================
// Single source of truth for battery state evaluation. Thresholds
// come from the vehicle's own ArduPilot configuration:
//   BATTn_LOW_VOLT / BATTn_CRT_VOLT  - voltage warn / critical
//   BATTn_ARM_VOLT                   - minimum arming voltage
//   BATTn_CAPACITY + BATTn_LOW_MAH / BATTn_CRT_MAH - capacity-based
// Disabled thresholds stay disabled; voltage does not identify chemistry
// or cell count. The MP-reported battery_remaining percentage is not used.
// ============================================================

using System;
using System.Linq;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    /// <summary>Snapshot of one battery's readings, thresholds, and verdict.</summary>
    public class BatteryStatus
    {
        public int Index;
        public bool Configured;          // BATTn_MONITOR > 0
        public double Voltage;
        public double UsedMah;
        public double CapacityMah;       // BATTn_CAPACITY (0 = not set)
        public double RemainingMah;      // CapacityMah - UsedMah (0 when capacity unset)
        public double LowVoltage;        // resolved warn threshold (0 = none)
        public double CriticalVoltage;   // resolved critical threshold (0 = none)
        public double ArmVoltage;        // BATTn_ARM_VOLT (0 = disabled)
        public double LowMah;            // BATTn_LOW_MAH (0 = disabled)
        public double CriticalMah;       // BATTn_CRT_MAH (0 = disabled)
        public bool ThresholdsFromVehicle; // usable native low/critical thresholds are available
        public bool HasRemainingCapacity => CapacityMah > 0 && UsedMah >= 0 &&
            !double.IsNaN(UsedMah) && !double.IsInfinity(UsedMah);
        public int Severity;             // 0 = ok, 1 = warning, 2 = critical
        public string Reason = "";       // which threshold tripped
        public bool BelowArmVoltage;     // disarmed and under BATTn_ARM_VOLT
    }

    public static class BatteryHealth
    {
        /// <summary>
        /// Read battery 1 or 2 from the connected vehicle and evaluate it
        /// against its own configured thresholds. Returns null when there is no
        /// MAV, the battery monitor is disabled or its voltage is unavailable.
        /// Without a voltage from the caller, this uses the last voltage of Mission Planner, which can be old.
        /// </summary>
        public static BatteryStatus Read(MAVState mav, int idx, double? voltage = null)
        {
            var cs = mav?.cs;
            if (cs == null) return null;

            if (GetBattParam(mav, idx, "MONITOR") <= 0) return null;

            var s = new BatteryStatus { Index = idx, Configured = true };

            // NOMAD reads batteries 1 and 2 only.
            s.Voltage = voltage ?? (idx == 1 ? cs.battery_voltage : cs.battery_voltage2);
            if (double.IsNaN(s.Voltage) || double.IsInfinity(s.Voltage) || s.Voltage <= 0) { return null; }
            s.UsedMah = idx == 1 ? cs.battery_usedmah : cs.battery_usedmah2;

            // Voltage thresholds straight from the vehicle (0 = disabled there).
            s.LowVoltage = GetBattParam(mav, idx, "LOW_VOLT");
            s.CriticalVoltage = GetBattParam(mav, idx, "CRT_VOLT");
            s.ArmVoltage = GetBattParam(mav, idx, "ARM_VOLT");

            // Capacity thresholds (remaining mAh vs BATTn_LOW/CRT_MAH).
            s.CapacityMah = GetBattParam(mav, idx, "CAPACITY");
            s.LowMah = GetBattParam(mav, idx, "LOW_MAH");
            s.CriticalMah = GetBattParam(mav, idx, "CRT_MAH");
            if (s.HasRemainingCapacity)
            {
                s.RemainingMah = Math.Max(0, s.CapacityMah - s.UsedMah);
            }
            s.ThresholdsFromVehicle = s.LowVoltage > 0 || s.CriticalVoltage > 0 ||
                (s.HasRemainingCapacity && (s.LowMah > 0 || s.CriticalMah > 0));

            Evaluate(s, armed: cs.armed);
            return s;
        }

        /// <summary>
        /// True if the aircraft must send the data of this battery. Before the parameters are loaded, this is not known. Then
        /// only a battery that sent a message must send it again.
        /// </summary>
        internal static bool MustSend(MAVState mav, int idx, bool sent)
        {
            const int InternalUseOnly = 1 << 8; // BATT_OPTIONS: ArduPilot does not send this battery.
            // ArduPilot 4.7.2 has no battery voltage for these monitors: 0 V for only the current (31), and a fixed 1 V or the
            // voltage of a sensor for fuel flow (11), fuel level (12, 24), a fuel generator (18) and an EFI (27).
            int[] withoutVoltage = { 11, 12, 18, 24, 27, 31 };
            bool known = mav.param[(idx == 1 ? "BATT_" : $"BATT{idx}_") + "MONITOR"] != null;
            int monitor = (int)GetBattParam(mav, idx, "MONITOR");
            return (known ? monitor > 0 && !withoutVoltage.Contains(monitor) : sent) &&
                ((int)GetBattParam(mav, idx, "OPTIONS") & InternalUseOnly) == 0;
        }

        /// <summary>
        /// False until Mission Planner has all limits. It can also have some of them, because it stores each parameter that
        /// comes.
        /// </summary>
        internal static bool LimitsKnown(MAVState mav, int idx)
        {
            bool Has(string suffix) => mav.param[(idx == 1 ? "BATT_" : $"BATT{idx}_") + suffix] != null;
            return Has("MONITOR") && (GetBattParam(mav, idx, "MONITOR") <= 0 ||
                new[] { "LOW_VOLT", "CRT_VOLT", "CAPACITY", "LOW_MAH", "CRT_MAH" }.All(Has));
        }

        private static void Evaluate(BatteryStatus s, bool armed)
        {
            bool haveMah = s.HasRemainingCapacity;

            if (s.CriticalVoltage > 0 && s.Voltage > 0 && s.Voltage <= s.CriticalVoltage)
            {
                s.Severity = 2;
                s.Reason = $"{s.Voltage:F1}V <= critical voltage {s.CriticalVoltage:F1}V";
            }
            else if (haveMah && s.CriticalMah > 0 && s.RemainingMah <= s.CriticalMah)
            {
                s.Severity = 2;
                s.Reason = $"{s.RemainingMah:F0} mAh left <= critical {s.CriticalMah:F0} mAh";
            }
            else if (s.LowVoltage > 0 && s.Voltage > 0 && s.Voltage <= s.LowVoltage)
            {
                s.Severity = 1;
                s.Reason = $"{s.Voltage:F1}V <= low voltage {s.LowVoltage:F1}V";
            }
            else if (haveMah && s.LowMah > 0 && s.RemainingMah <= s.LowMah)
            {
                s.Severity = 1;
                s.Reason = $"{s.RemainingMah:F0} mAh left <= low {s.LowMah:F0} mAh";
            }

            // Pre-arm check: only meaningful while disarmed (ArduPilot blocks
            // arming below BATTn_ARM_VOLT; surface it before the pilot tries).
            if (!armed && s.ArmVoltage > 0 && s.Voltage > 0 && s.Voltage < s.ArmVoltage)
            {
                s.BelowArmVoltage = true;
                if (s.Severity < 1)
                {
                    s.Severity = 1;
                    s.Reason = $"{s.Voltage:F1}V < arm voltage {s.ArmVoltage:F1}V";
                }
            }
        }

        /// <summary>
        /// Read the selected aircraft's in-memory battery parameter; return 0 if the aircraft does not have it. A failed
        /// read goes to the caller: 0 for BATT_MONITOR means "no battery" and stops the battery warnings.
        /// </summary>
        public static double GetBattParam(MAVState mav, int idx, string suffix)
        {
            var param = mav?.param?[(idx == 1 ? "BATT_" : $"BATT{idx}_") + suffix];
            double value = param == null ? 0 : param.Value;
            return double.IsNaN(value) || double.IsInfinity(value) ? 0 : value;
        }
    }
}
