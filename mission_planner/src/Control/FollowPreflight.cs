// SPDX-License-Identifier: Apache-2.0
using System.Collections.Generic;
using System.Globalization;
using System.Linq;

namespace NOMAD.MissionPlanner
{
    // Warn: shown with its consequence, never a refusal.
    internal enum PreflightState { Pass, Fail, Unknown, Warn }

    // One fly follow precondition. Fix is the refusal text when this is the first item that does not pass.
    internal sealed class PreflightItem
    {
        internal PreflightItem(string name, string current, string required, PreflightState state, string fix)
        { Name = name; Current = current; Required = required; State = state; Fix = fix; }
        internal string Name { get; }
        internal string Current { get; }
        internal string Required { get; }
        internal PreflightState State { get; }
        internal string Fix { get; }
    }

    // What the fly follow checks read, as plain values. A null heartbeat field means no fresh heartbeat; a null
    // parameter means Mission Planner has not received it. A null video state is not checked (the follow
    // controller cannot see it; the video player checks it first).
    internal sealed class FollowPreflightInput
    {
        internal bool? Tracking { get; set; }
        internal bool? Calibrated { get; set; }
        internal bool? DepthOn { get; set; }
        // Measured seconds between depth frames; null before two frames. Read only while DepthOn is true.
        internal double? DepthScanSeconds { get; set; }
        internal bool Connected { get; set; }
        internal bool? ArduCopter { get; set; }
        internal bool? Armed { get; set; }
        internal uint? Mode { get; set; }
        internal double? ProximityType { get; set; }
        internal double? AvoidEnable { get; set; }
        internal double? GuidedTimeout { get; set; }
        // Fly to here: Tracking must then be off, and these are read too.
        internal bool GoTo { get; set; }
        internal bool? ScanFresh { get; set; }
        internal string ScanGap { get; set; }
        // "PRX2_TYPE = 5" when a proximity source other than NOMAD's (PRX*_TYPE not 0 or 2) is set; else null.
        // Its warning names AVOID_MARGIN.
        internal string OtherProximity { get; set; }
        internal double? AvoidMargin { get; set; }
        // Position reports: the measured seconds between two and their delay; null before they are measured.
        // PositionProblem: PositionStream.Problem.
        internal (double Seconds, double Late)? Positions { get; set; }
        internal string PositionProblem { get; set; }
        // The camera delay of the video profile (null: no video profile), its text, and why the operator must measure it
        // (null: it is good).
        internal int? CameraDelayMs { get; set; }
        internal string CameraDelayText { get; set; }
        internal string CameraDelayProblem { get; set; }
    }

    // The fly follow or fly to here start checks, in refusal order. Items only fly to here has end in GoToMark; the
    // others are shared. NOMAD never writes an ArduPilot parameter: a fix names the value to set in the Mission
    // Planner parameter page. While NOMAD's planner commands, ArduPilot gets no NOMAD obstacle points
    // (FlightCommand.Commanding): the proximity parameters are advice for flight NOMAD does not command.
    internal static class FollowPreflight
    {
        internal const uint CopterGuided = 4;
        internal const double MinimumGuidedTimeout = .1, MaximumGuidedTimeout = 30;
        // The slowest depth that the planner bench passes for in-envelope aircraft (docs/video.md). CPU depth (one
        // frame every 0.6-0.7 s) fails this; the GPU modes scan every 0.03-0.2 s.
        internal const double MaximumDepthScanSeconds = .25;
        // Fly follow and fly to here accept no older picture (MaximumSampleAge, MaximumFrameAge).
        internal const int MaximumPictureAgeMs = 500;
        internal const string GoToMark = " (fly to here)";
        internal const string Division = "During fly follow and fly to here, NOMAD's planner is the only obstacle " +
            "avoidance. ArduPilot avoidance acts when NOMAD does not command.";

        internal static List<PreflightItem> Check(FollowPreflightInput input)
        {
            var items = new List<PreflightItem>();
            if (input.GoTo && input.Tracking.HasValue)
            {
                items.Add(Flag("Gimbal tracking" + GoToMark, !input.Tracking.Value, "off", "active", "off",
                    "Stop gimbal tracking first: fly to here turns the aircraft so the camera faces the course."));
            }
            else if (input.Tracking.HasValue)
            {
                items.Add(Flag("Gimbal tracking", input.Tracking.Value, "verified", "off", "verified target",
                    "Fly follow needs active gimbal tracking of a verified target."));
            }
            if (input.Calibrated.HasValue)
            {
                items.Add(Flag("Camera calibration", input.Calibrated.Value, "calibrated", "not calibrated",
                    "calibrated", "Fly follow needs a calibrated camera."));
            }
            if (input.DepthOn.HasValue)
            {
                items.Add(Flag("Depth", input.DepthOn.Value, "on", "off", "on", (input.GoTo ? "Fly to here" :
                    "Fly follow") + " needs Depth on: NOMAD's planner avoids only the obstacles that Depth mapped."));
            }
            if (input.GoTo && input.ScanFresh.HasValue)
            {
                items.Add(Flag("Obstacle scan" + GoToMark, input.ScanFresh.Value, "fresh", "none in 1 s", "fresh",
                    "Fly to here needs a fresh obstacle scan (" + (input.ScanGap ?? "no depth frame") + "). Fly " +
                    "where Depth sees the ground ahead."));
            }
            if (input.DepthOn == true) { items.Add(DepthScan(input.DepthScanSeconds, input.GoTo)); }
            bool heartbeat = input.Connected && input.ArduCopter.HasValue;
            items.Add(new PreflightItem("Aircraft link", !input.Connected ? "no writable connection" :
                heartbeat ? "fresh heartbeat" : "no fresh heartbeat", "fresh heartbeat",
                heartbeat ? PreflightState.Pass : PreflightState.Fail, !input.Connected ?
                "Follow needs a writable aircraft connection." : "Wait for a fresh heartbeat."));
            string wait = input.Connected ? "Wait for a fresh heartbeat." : "Connect the aircraft in Mission Planner.";
            items.Add(Heartbeat("Vehicle", input.ArduCopter, input.ArduCopter == true ? "ArduCopter" : "other",
                "ArduCopter", "Fly follow supports ArduCopter only.", wait));
            items.Add(Heartbeat("Armed", input.Armed, input.Armed == true ? "armed" : "disarmed", "armed",
                "Arm the aircraft in Mission Planner.", wait));
            items.Add(Heartbeat("Flight mode", input.Mode.HasValue ? input.Mode == CopterGuided : (bool?)null,
                input.Mode.HasValue ? ModeName(input.Mode.Value) : null, "GUIDED",
                "Select GUIDED in Mission Planner.", wait));
            string unknown = input.Connected ? " not received. Refresh the aircraft parameters in Mission Planner." :
                " not received. Connect the aircraft in Mission Planner.";
            // The stop rule assumes ArduCopter flies the last setpoint for GUID_TIMEOUT and then stops.
            items.Add(Parameter("GUID_TIMEOUT", input.GuidedTimeout,
                value => value >= MinimumGuidedTimeout && value <= MaximumGuidedTimeout, "0.1 s to 30 s; set 0.5 s",
                "Fly follow needs GUID_TIMEOUT from 0.1 s to 30 s: it is the backstop that stops the aircraft when " +
                "NOMAD or the link stops. Set 0.5 in the Mission Planner parameter page.", unknown));
            items.Add(new PreflightItem("Obstacle avoidance", "NOMAD planner only", "no other avoidance on NOMAD's " +
                "commands", PreflightState.Warn, Division));
            if (input.CameraDelayMs.HasValue) { items.Add(CameraDelay(input)); }
            items.Add(Advice("PRX1_TYPE", input.ProximityType, value => value == 2, "2: MAVLink proximity data from NOMAD",
                "ArduPilot brakes for NOMAD's obstacle points when you fly manually only with PRX1_TYPE = 2 (proximity " +
                "from MAVLink). Set it in the Mission Planner parameter page."));
            items.Add(Advice("AVOID_ENABLE", input.AvoidEnable, value => ((int)value & 2) != 0, "bit 1 (2): avoid with proximity data",
                "ArduPilot brakes for NOMAD's obstacle points when you fly manually only when AVOID_ENABLE includes " +
                "proximity (bit 1, value 2). Set it in the Mission Planner parameter page."));
            if (input.OtherProximity != null)
            {
                string margin = input.AvoidMargin.HasValue ?
                    input.AvoidMargin.Value.ToString("0.#", CultureInfo.InvariantCulture) + " m" : "AVOID_MARGIN";
                items.Add(new PreflightItem("Other proximity sensor", input.OtherProximity, "none (PRX*_TYPE 0 or 2)",
                    PreflightState.Warn, "ArduPilot has a proximity sensor that NOMAD does not control (" +
                    input.OtherProximity + "). It also brakes at its own margin (" + margin + ") during NOMAD's " +
                    "commands: narrow gaps will hold."));
            }
            if (input.Positions.HasValue)
            {
                var (seconds, late) = input.Positions.Value;
                items.Add(new PreflightItem("Position reports", string.Format(CultureInfo.InvariantCulture,
                    "{0:0.#} each second, {1:0.0} s late", 1 / seconds, late),
                    "0.5 s late or less; NOMAD asks for 10 each second",
                    input.PositionProblem == null ? PreflightState.Pass : PreflightState.Warn,
                    (input.PositionProblem ?? "Nothing to do") + "."));
            }
            return items;
        }

        // Null when a flight command holds at most a tenth of the time: a plan holds while the newest position is older
        // than PathPlanner.MaximumPositionAge. low: the requests for 10 reports each second did not give them. Before
        // that is known, this expects 10.
        internal static string PositionProblem(double seconds, double late, bool low)
        {
            const double Asked = .1, Share = .1;
            bool Holds(double interval) => late + interval - PathPlanner.MaximumPositionAge > Share * interval;
            if (!Holds(low ? seconds : System.Math.Min(seconds, Asked))) { return null; }
            return string.Format(CultureInfo.InvariantCulture, "Positions come {0:0.#} times each second, {1:0.0} s " +
                "late: NOMAD will stop often. ", 1 / seconds, late) + (Holds(Asked) ? "Use a faster telemetry link" :
                "Increase the Position rate in Mission Planner");
        }

        // The pose of a picture needs an attitude of the last 0.5 s. seconds: the time between the reports, 0 when they come
        // as fast as NOMAD asked. Null, or why the commands would hold often.
        internal static string AttitudeProblem(double late, double seconds) => seconds == 0 || late + seconds <= .5 ? null :
            string.Format(CultureInfo.InvariantCulture, "Attitude comes {0:0.#} times each second, {1:0.0} s late: " +
                "NOMAD will stop often. Increase the Attitude rate in Mission Planner", 1 / seconds, late);

        // ArduCopter's own name for a custom mode, as in its mode list; the number only for a mode not in the list.
        // Mission Planner's list (Common.getModesList) is empty until it loads the parameter metadata.
        internal static string ModeName(uint mode) =>
            mode < CopterModes.Length && CopterModes[mode] != null ? CopterModes[mode] : "mode " + mode;

        private static readonly string[] CopterModes =
        {
            "STABILIZE", "ACRO", "ALT_HOLD", "AUTO", "GUIDED", "LOITER", "RTL", "CIRCLE", null, "LAND", null, "DRIFT",
            null, "SPORT", "FLIP", "AUTOTUNE", "POSHOLD", "BRAKE", "THROW", "AVOID_ADSB", "GUIDED_NOGPS", "SMART_RTL",
            "FLOWHOLD", "FOLLOW", "ZIGZAG", "SYSTEMID", "AUTOROTATE", "AUTO_RTL", "TURTLE",
        };

        internal const string CameraDelayName = "Camera delay";

        // From the limit on, each picture is older than fly follow and fly to here accept, so they could only hold.
        private static PreflightItem CameraDelay(FollowPreflightInput input)
        {
            bool late = input.CameraDelayMs >= MaximumPictureAgeMs;
            return new PreflightItem(CameraDelayName, input.CameraDelayText,
                "measured, below " + MaximumPictureAgeMs + " ms", late ? PreflightState.Fail :
                input.CameraDelayProblem == null ? PreflightState.Pass : PreflightState.Warn,
                late ? "The camera delay is " + input.CameraDelayMs + " ms, and NOMAD does not fly with pictures of " +
                    MaximumPictureAgeMs + " ms or older. Use a smaller jitter buffer or a faster video link. Then " +
                    "click More → Measure delay." :
                input.CameraDelayProblem + " With a wrong camera delay, obstacles and the target are in a wrong place " +
                    "while the aircraft moves. Click More → Measure delay.");
        }

        // A parameter that protects flight NOMAD does not command: a warning, never a refusal.
        private static PreflightItem Advice(string name, double? value, System.Func<double, bool> pass, string required,
            string fix)
        {
            if (!value.HasValue) { return new PreflightItem(name, "not received", required, PreflightState.Warn, fix); }
            bool good = !double.IsNaN(value.Value) && pass(value.Value);
            return new PreflightItem(name, value.Value.ToString("0.###", CultureInfo.InvariantCulture), required,
                good ? PreflightState.Pass : PreflightState.Warn, fix);
        }

        // The fix of the first item that does not pass; null when all pass. A warning never refuses.
        internal static string Refusal(IEnumerable<PreflightItem> items) => items.FirstOrDefault(item =>
            item.State != PreflightState.Pass && item.State != PreflightState.Warn)?.Fix;

        private static PreflightItem DepthScan(double? seconds, bool goTo)
        {
            string required = "every " + MaximumDepthScanSeconds.ToString("0.00", CultureInfo.InvariantCulture) +
                " s or less";
            if (!seconds.HasValue || double.IsNaN(seconds.Value))
            {
                return new PreflightItem("Depth scan rate", "not measured yet", required, PreflightState.Unknown,
                    "Wait for Depth to give a few depth scans.");
            }
            string every = seconds.Value.ToString("0.00", CultureInfo.InvariantCulture);
            return new PreflightItem("Depth scan rate", "every " + every + " s", required,
                seconds.Value <= MaximumDepthScanSeconds ? PreflightState.Pass : PreflightState.Fail,
                (goTo ? "Fly to here" : "Fly follow") + " needs a depth scan every " +
                MaximumDepthScanSeconds.ToString("0.00", CultureInfo.InvariantCulture) + " s or less. Depth scans every " + every + " s. Wait if Depth " +
                "has just started. CPU depth is too slow: use a computer with an NVIDIA GPU.");
        }

        private static PreflightItem Flag(string name, bool pass, string yes, string no, string required, string fix) =>
            new PreflightItem(name, pass ? yes : no, required, pass ? PreflightState.Pass : PreflightState.Fail, fix);

        private static PreflightItem Heartbeat(string name, bool? pass, string current, string required, string fix,
            string wait) =>
            new PreflightItem(name, pass.HasValue ? current : "no heartbeat", required, !pass.HasValue ?
                PreflightState.Unknown : pass.Value ? PreflightState.Pass : PreflightState.Fail,
                pass.HasValue ? fix : wait);

        private static PreflightItem Parameter(string name, double? value, System.Func<double, bool> pass,
            string required, string fix, string unknown)
        {
            if (!value.HasValue)
            { return new PreflightItem(name, "not received", required, PreflightState.Unknown, name + unknown); }
            bool good = !double.IsNaN(value.Value) && pass(value.Value);
            return new PreflightItem(name, value.Value.ToString("0.###", CultureInfo.InvariantCulture), required,
                good ? PreflightState.Pass : PreflightState.Fail, fix);
        }
    }
}
