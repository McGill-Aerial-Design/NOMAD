// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System;
using System.Collections.Generic;
using NOMAD.MissionPlanner;

// In-memory host data only; no Mission Planner constructor, stream or device is used.
namespace MissionPlanner
{
    public static class MainV2 { public static VehicleLink comPort; }
    public sealed class VehicleLink { public MAVState MAV; }
    public sealed class MAVState
    {
        public State cs = new State();
        public Parameters param = new Parameters();
    }
    public sealed class State
    {
        public bool armed;
        public double battery_voltage = 11.5, battery_usedmah = 100, battery_voltage2 = 22.5, battery_usedmah2 = 300;
    }
    public sealed class Parameter { public double Value { get; set; } }
    // As the Mission Planner list: a missing name gives null, and a busy list throws.
    public sealed class Parameters
    {
        private readonly Dictionary<string, Parameter> _items = new Dictionary<string, Parameter>();
        public bool Busy;
        public Parameter this[string name]
        {
            get => Busy ? throw new ApplicationException("The parameter list is busy") :
                _items.TryGetValue(name, out var item) ? item : null;
            set => _items[name] = value;
        }
        public void Remove(string name) => _items.Remove(name);
    }
}

internal static class BatteryHealthTests
{
    private static MissionPlanner.MAVState Aircraft(double low, double critical, double capacity)
    {
        var vehicle = new MissionPlanner.MAVState();
        vehicle.param["BATT_MONITOR"] = new MissionPlanner.Parameter { Value = 1 };
        vehicle.param["BATT_LOW_VOLT"] = new MissionPlanner.Parameter { Value = low };
        vehicle.param["BATT_CRT_VOLT"] = new MissionPlanner.Parameter { Value = critical };
        vehicle.param["BATT_CAPACITY"] = new MissionPlanner.Parameter { Value = capacity };
        return vehicle;
    }

    private static void Require(bool condition, string message)
    {
        if (!condition) { throw new InvalidOperationException(message); }
    }

    private static int Main()
    {
        var first = Aircraft(11, 10, 1000);
        var second = Aircraft(14, 12, 2000);
        MissionPlanner.MainV2.comPort = new MissionPlanner.VehicleLink { MAV = first };
        var initial = BatteryHealth.Read(MissionPlanner.MainV2.comPort.MAV, 1);
        Require(initial.LowVoltage == 11 && initial.CapacityMah == 1000 && initial.Severity == 0,
            "Initial aircraft battery state did not use its configured thresholds.");
        MissionPlanner.MainV2.comPort.MAV = second;
        var selected = BatteryHealth.Read(MissionPlanner.MainV2.comPort.MAV, 1);
        Require(selected.LowVoltage == 14 && selected.CriticalVoltage == 12 && selected.CapacityMah == 2000 &&
            selected.Severity == 2, "Aircraft selection reused another aircraft's battery parameters or severity.");
        second.param["BATT_LOW_VOLT"].Value = 15;
        Require(BatteryHealth.GetBattParam(second, 1, "LOW_VOLT") == 15,
            "A native in-memory parameter update was hidden by a second cache.");
        second.param.Remove("BATT_LOW_VOLT");
        Require(BatteryHealth.GetBattParam(second, 1, "LOW_VOLT") == 0,
            "Missing battery parameter retained a previous value.");
        foreach (double invalid in new[]
            { double.NaN, double.PositiveInfinity, double.NegativeInfinity })
        {
            second.param["BATT_LOW_VOLT"] = new MissionPlanner.Parameter { Value = invalid };
            Require(BatteryHealth.GetBattParam(second, 1, "LOW_VOLT") == 0,
                "Nonfinite battery parameter was presented as a threshold.");
        }
        foreach (double invalidVoltage in new[] { 0.0, -1.0, double.NaN, double.PositiveInfinity })
        {
            second.cs.battery_voltage = invalidVoltage;
            Require(BatteryHealth.Read(MissionPlanner.MainV2.comPort.MAV, 1) == null, "Invalid battery voltage produced a healthy battery snapshot.");
        }
        var unconfigured = Aircraft(0, 0, 1000);
        foreach (double voltage in new[] { 25.2, 22.2, 19.8 })
        {
            unconfigured.cs.battery_voltage = voltage;
            var status = BatteryHealth.Read(unconfigured, 1);
            Require(status.LowVoltage == 0 && status.CriticalVoltage == 0 &&
                !status.ThresholdsFromVehicle && status.Severity == 0,
                "Disabled native thresholds were replaced by a voltage-derived cell-count guess.");
        }
        unconfigured.param["BATT_LOW_MAH"] = new MissionPlanner.Parameter { Value = 200 };
        foreach (double unavailable in new[] { -1.0, double.NaN, double.PositiveInfinity })
        {
            unconfigured.cs.battery_usedmah = unavailable;
            var status = BatteryHealth.Read(unconfigured, 1);
            Require(!status.HasRemainingCapacity && !status.ThresholdsFromVehicle && status.Severity == 0,
                "Unknown consumed capacity produced a remaining-capacity reading or warning.");
        }
        unconfigured.param["BATT2_MONITOR"] = new MissionPlanner.Parameter { Value = 1 };
        var other = BatteryHealth.Read(unconfigured, 2);
        Require(other.Voltage == 22.5 && other.UsedMah == 300, "Battery 2 does not show its own voltage and used capacity.");
        unconfigured.param.Busy = true;
        string reported = "nothing";
        try { BatteryHealth.Read(unconfigured, 1); }
        catch (ApplicationException error) { reported = error.Message; }
        Require(reported.Contains("busy"), "A failed parameter read was presented as an aircraft without a battery.");
        unconfigured.param.Busy = false;
        unconfigured.cs.battery_usedmah = 800;
        var lowCapacity = BatteryHealth.Read(unconfigured, 1);
        Require(lowCapacity.HasRemainingCapacity && lowCapacity.ThresholdsFromVehicle &&
            lowCapacity.RemainingMah == 200 && lowCapacity.Severity == 1,
            "The exact native remaining-capacity warning boundary was ignored.");
        unconfigured.cs.battery_usedmah = 0;
        unconfigured.param["BATT_CRT_MAH"] = new MissionPlanner.Parameter { Value = 1000 };
        Require(BatteryHealth.Read(unconfigured, 1).Severity == 2,
            "Valid zero consumption bypassed the native capacity threshold.");
        second.param = null;
        Require(BatteryHealth.GetBattParam(second, 1, "LOW_VOLT") == 0 && BatteryHealth.Read(MissionPlanner.MainV2.comPort.MAV, 1) == null,
            "Unavailable parameter bag was presented as a configured battery monitor.");
        Require(BatteryHealth.GetBattParam(null, 1, "LOW_VOLT") == 0,
            "Missing aircraft did not return the established unavailable-parameter value.");
        Console.WriteLine("Battery health tests passed " +
            "(aircraft selection, live parameter updates and unavailable values).");
        return 0;
    }
}
