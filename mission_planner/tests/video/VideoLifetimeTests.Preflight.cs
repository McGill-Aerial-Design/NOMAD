// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Linq;
using NOMAD.MissionPlanner;

internal static partial class VideoLifetimeTests
{
    private static FollowPreflightInput ReadyPreflight() => new FollowPreflightInput
    {
        Tracking = true, Calibrated = true, DepthOn = true, Connected = true, ArduCopter = true, Armed = true,
        Mode = FollowPreflight.CopterGuided, ProximityType = 2, AvoidEnable = 3, GuidedTimeout = .5,
    };

    private static PreflightItem PreflightRow(FollowPreflightInput input, string name)
    {
        var item = FollowPreflight.Check(input).SingleOrDefault(row => row.Name == name);
        Check(item != null, "The preflight has no " + name + " row");
        return item;
    }

    private static void ExpectPreflight(Action<FollowPreflightInput> change, string name, PreflightState state)
    {
        var input = ReadyPreflight();
        change(input);
        var items = FollowPreflight.Check(input);
        var item = PreflightRow(input, name);
        Check(item.State == state, name + " is " + item.State + ", not " + state + " (current " + item.Current + ")");
        Check(!string.IsNullOrWhiteSpace(item.Fix) && !string.IsNullOrWhiteSpace(item.Required) &&
            !string.IsNullOrWhiteSpace(item.Current), name + " row has an empty field");
        if (state != PreflightState.Pass)
        {
            Check(FollowPreflight.Refusal(items) == items.First(row => row.State != PreflightState.Pass).Fix,
                "The refusal is not the first failing item's fix for " + name);
        }
    }

    // Every preflight item passes, fails and (heartbeat and parameters) waits; GUID_TIMEOUT boundaries; the start
    // refusal is the first failing item, and a parameter not received is Unknown, not Fail.
    private static void FollowPreflightItems()
    {
        var ready = FollowPreflight.Check(ReadyPreflight());
        Check(ready.Count == 10 && ready.All(row => row.State == PreflightState.Pass) &&
            FollowPreflight.Refusal(ready) == null, "A ready aircraft must pass all ten items: " +
            string.Join("; ", ready.Select(row => row.Name + " " + row.State)));
        ExpectPreflight(input => input.Tracking = false, "Gimbal tracking", PreflightState.Fail);
        ExpectPreflight(input => input.Calibrated = false, "Camera calibration", PreflightState.Fail);
        ExpectPreflight(input => input.DepthOn = false, "Depth", PreflightState.Fail);
        ExpectPreflight(input => input.Connected = false, "Aircraft link", PreflightState.Fail);
        ExpectPreflight(input => input.ArduCopter = null, "Aircraft link", PreflightState.Fail);
        foreach (string name in new[] { "Vehicle", "Armed", "Flight mode" })
        {
            ExpectPreflight(input => { input.ArduCopter = null; input.Armed = null; input.Mode = null; }, name,
                PreflightState.Unknown);
        }
        ExpectPreflight(input => input.ArduCopter = false, "Vehicle", PreflightState.Fail);
        ExpectPreflight(input => input.Armed = false, "Armed", PreflightState.Fail);
        ExpectPreflight(input => input.Mode = 5, "Flight mode", PreflightState.Fail);
        ExpectPreflight(input => input.ProximityType = 0, "PRX1_TYPE", PreflightState.Fail);
        ExpectPreflight(input => input.ProximityType = null, "PRX1_TYPE", PreflightState.Unknown);
        ExpectPreflight(input => input.AvoidEnable = 1, "AVOID_ENABLE", PreflightState.Fail);
        ExpectPreflight(input => input.AvoidEnable = 2, "AVOID_ENABLE", PreflightState.Pass);
        ExpectPreflight(input => input.AvoidEnable = double.NaN, "AVOID_ENABLE", PreflightState.Fail);
        ExpectPreflight(input => input.AvoidEnable = null, "AVOID_ENABLE", PreflightState.Unknown);
        ExpectPreflight(input => input.GuidedTimeout = null, "GUID_TIMEOUT", PreflightState.Unknown);
        foreach (var (seconds, state) in new[] { (.1, PreflightState.Pass), (30.0, PreflightState.Pass),
            (.09, PreflightState.Fail), (30.1, PreflightState.Fail), (double.NaN, PreflightState.Fail),
            (0.0, PreflightState.Fail) })
        { ExpectPreflight(input => input.GuidedTimeout = seconds, "GUID_TIMEOUT", state); }
        // Not received is not a wrong value: the fix asks for a refresh, never a new value.
        var missing = PreflightRow(new FollowPreflightInput { Connected = true }, "GUID_TIMEOUT");
        Check(missing.Current == "not received" && missing.Fix.Contains("Refresh the aircraft parameters"),
            "A parameter not received must ask for a refresh: " + missing.Current + "; " + missing.Fix);
        var mode = PreflightRow(new FollowPreflightInput { Connected = true, ArduCopter = true, Mode = 5 }, "Flight mode");
        Check(mode.Current == "mode 5" && mode.Fix == "select GUIDED in Mission Planner first.",
            "The mode row must show the mode and keep the refusal: " + mode.Current + "; " + mode.Fix);

        // The follow controller refuses with the first failing item of the aircraft it reads.
        using (var peer = new TrackingPeer())
        {
            var follow = new TargetFollowController(peer.Config) { Map = new ObstacleMemory() };
            string none = follow.Start();
            Check(none == "PRX1_TYPE not received. Refresh the aircraft parameters in Mission Planner.",
                "Without parameters the start refusal was: " + none);
            foreach (var (name, value) in new[] { ("PRX1_TYPE", 2.0), ("AVOID_ENABLE", 2.0), ("GUID_TIMEOUT", .05) })
            { peer.Connection.MAV.param[name] = new MAVLink.MAVLinkParam(name, value, MAVLink.MAV_PARAM_TYPE.REAL32, null); }
            var target = OutputController.CaptureTarget(peer.Config);
            string refusal = follow.Start();
            Check(!follow.Active && refusal == FollowPreflight.Refusal(TargetFollowController.Preflight(target)) &&
                refusal.StartsWith("Fly follow needs GUID_TIMEOUT from 0.1 s to 30 s.", StringComparison.Ordinal),
                "GUID_TIMEOUT 0.05 s must refuse with the first failing item: " + refusal);
        }
    }
}
