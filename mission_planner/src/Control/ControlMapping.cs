// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Linq;

namespace NOMAD.MissionPlanner
{
    internal enum MappedAircraft { Copter, QuadPlane, Plane }

    internal sealed class ControlDifference
    {
        internal string Name, What, Why;
        // Expected is null when a person must choose; Found is null when the aircraft does not have the parameter.
        internal double? Found, Expected;
        internal string ExpectedText;
        internal bool CanFix => Found.HasValue && Expected.HasValue;
    }

    // The team standard: which stick, switch and mode button does what on each aircraft. docs/control-mapping.md
    // explains it, and a test keeps the two equal.
    internal static class ControlMapping
    {
        internal sealed class ModeButton
        {
            internal readonly string Function;
            private readonly (string Name, int Number)[] _modes;
            internal ModeButton(string function, params (string, int)[] modes) { Function = function; _modes = modes; }
            internal (string Name, int Number) For(MappedAircraft aircraft) => _modes[(int)aircraft];
        }

        internal const int ModeChannel = 8;
        // Copter, QuadPlane, Plane.
        internal static readonly ModeButton[] Buttons =
        {
            new ModeButton("Return and land", ("RTL", 6), ("RTL", 11), ("RTL", 11)),
            new ModeButton("Loiter", ("Loiter", 5), ("QLOITER", 19), ("Loiter", 12)),
            new ModeButton("Stabilize", ("Stabilize", 0), ("QSTABILIZE", 17), ("Stabilize", 2)),
            new ModeButton("Forward flight 1", ("AltHold", 2), ("FBWA", 5), ("FBWA", 5)),
            new ModeButton("Forward flight 2", ("Loiter", 5), ("FBWB", 6), ("Manual", 0)),
            new ModeButton("Guided", ("Guided", 4), ("Guided", 15), ("Guided", 15)),
        };
        // ArduPilot selects FLTMODE1 to FLTMODE6 with these upper limits on the mode channel.
        private static readonly int[] ButtonLimits = { 1230, 1360, 1490, 1620, 1749, 2199 };

        internal static readonly (string Name, string Parameter)[] Sticks =
            { ("Roll", "RCMAP_ROLL"), ("Pitch", "RCMAP_PITCH"), ("Throttle", "RCMAP_THROTTLE"), ("Yaw", "RCMAP_YAW") };

        internal static readonly (int Channel, int Option, string Function, bool Required)[] Switches =
        {
            (5, 153, "Arm and disarm", true), (9, 90, "EKF position source", false), (10, 213, "Gimbal pitch", false),
            (11, 214, "Gimbal yaw", false), (12, 163, "Gimbal yaw lock", false),
        };

        internal static readonly (string Parameter, int Value, string What, string Text, string Why)[] QuadPlane =
        {
            ("Q_RTL_MODE", 1, "Return landing", "Fly home, land vertically", "With 0, RTL circles above home and does not land."),
            ("RTL_AUTOLAND", 0, "Return by landing mission", "Off", "ArduPilot does not arm with this and Q_RTL_MODE."),
            ("Q_GUIDED_MODE", 1, "Guided in a hover", "Hold the hover", "With 0, Guided in a hover starts forward flight."),
        };
        private const int AllowWingLanding = 4; // Q_OPTIONS bit 2
        private const string NoFunction = "No function";
        // The page puts the name of the present function here.
        internal const string FoundFunction = "{function}";

        internal static MappedAircraft? Identify(Func<string, double?> read)
        {
            if (read("FLTMODE1") == null) { return null; }
            double? vtol = read("Q_ENABLE");
            if (vtol != null) { return vtol > 0 ? MappedAircraft.QuadPlane : MappedAircraft.Plane; }
            return read("FRAME_CLASS") != null ? MappedAircraft.Copter : (MappedAircraft?)null;
        }

        // ArduPilot ignores a channel outside these limits.
        internal static bool ValidPulse(double pwm) => pwm > 800 && pwm < 2200;
        internal static int? ButtonAt(double pwm) =>
            ValidPulse(pwm) ? Array.FindIndex(ButtonLimits, limit => pwm <= limit) + 1 : (int?)null;

        // The words of the standard for a value, and its number. Null when the standard and ArduPilot have no words for it.
        internal static string Describe(MappedAircraft? aircraft, string name, double value)
        {
            string words = null;
            if (name == "FLTMODE_CH") { return value == 0 ? "Off (0)" : "Channel " + value; }
            if (name.StartsWith("RCMAP_")) { return "Channel " + value; }
            if (name.StartsWith("FLTMODE"))
            {
                words = aircraft == null ? null : Buttons.Select(button => button.For(aircraft.Value))
                    .Where(mode => mode.Number == value).Select(mode => mode.Name).FirstOrDefault();
            }
            else if (name.EndsWith("_REVERSED")) { words = value == 0 ? "Normal" : value == 1 ? "Reversed" : null; }
            else if (name.EndsWith("_OPTION"))
            {
                words = value == 0 ? NoFunction :
                    Switches.Where(item => item.Option == value).Select(item => item.Function).FirstOrDefault();
            }
            else if (name == "Q_OPTIONS") { words = ((int)value & AllowWingLanding) != 0 ? "Forward" : "Vertical"; }
            else
            {
                var known = QuadPlane.FirstOrDefault(item => item.Parameter == name);
                // ArduPilot calls 0 "Disabled" for these parameters. For another parameter, 0 can be a normal value.
                words = known.Parameter == null ? null : value == known.Value ? known.Text : value == 0 ? "Off" : null;
            }
            return words == null ? null : words + " (" + value + ")";
        }

        // What the operator calls a setting. It is the same text as in the comparison.
        internal static string Title(string name)
        {
            var stick = Sticks.FirstOrDefault(item => item.Parameter == name);
            if (stick.Name != null) { return stick.Name + " stick"; }
            if (name == "FLTMODE_CH") { return "Mode buttons"; }
            if (name.StartsWith("FLTMODE")) { return "Mode button " + name.Substring(7); }
            if (name == "Q_OPTIONS") { return "Mission landing"; }
            string channel = new string(name.Skip(2).TakeWhile(char.IsDigit).ToArray());
            if (name.EndsWith("_REVERSED")) { return Sticks[int.Parse(channel) - 1].Name + " stick direction"; }
            return name.EndsWith("_OPTION") ? "Channel " + channel :
                QuadPlane.Where(item => item.Parameter == name).Select(item => item.What).FirstOrDefault() ?? name;
        }

        internal static List<ControlDifference> Compare(MappedAircraft aircraft, Func<string, double?> read)
        {
            var result = new List<ControlDifference>();
            void Expect(string name, double value, string what, string text, string why)
            {
                double? found = read(name);
                if (found != value)
                { result.Add(new ControlDifference { Name = name, Found = found, Expected = value, What = what, ExpectedText = text, Why = why }); }
            }
            for (int index = 0; index < Sticks.Length; index++)
            {
                Expect(Sticks[index].Parameter, index + 1, Sticks[index].Name + " stick", "Channel " + (index + 1), "");
                Expect("RC" + (index + 1) + "_REVERSED", 0, Sticks[index].Name + " stick direction", "Normal",
                    "Set the direction in the transmitter.");
            }
            Expect("FLTMODE_CH", ModeChannel, "Mode buttons", "Channel " + ModeChannel, "");
            for (int index = 0; index < Buttons.Length; index++)
            {
                var mode = Buttons[index].For(aircraft);
                Expect("FLTMODE" + (index + 1), mode.Number, "Mode button " + (index + 1), mode.Name, "");
            }
            if (aircraft == MappedAircraft.QuadPlane)
            {
                foreach (var item in QuadPlane) { Expect(item.Parameter, item.Value, item.What, item.Text, item.Why); }
                int options = (int)(read("Q_OPTIONS") ?? 0);
                if ((options & AllowWingLanding) != 0)
                { Expect("Q_OPTIONS", options & ~AllowWingLanding, "Mission landing", "Vertical", "A mission must also land vertically."); }
            }
            CompareChannels(read, Expect, result);
            return result;
        }

        private static void CompareChannels(Func<string, double?> read, Action<string, double, string, string, string> expect,
            List<ControlDifference> result)
        {
            double Option(int channel) => read("RC" + channel + "_OPTION") ?? 0;
            void Choose(int channel, string standard, string why) => result.Add(new ControlDifference { Name = "RC" + channel + "_OPTION",
                Found = Option(channel), What = "Channel " + channel, ExpectedText = standard, Why = why });
            string Kept((int Channel, int Option, string Function, bool Required) item) =>
                item.Function == null ? null : item.Function + " (" + item.Option + ")";
            var used = new Dictionary<double, int>();
            for (int channel = 1; channel <= 16; channel++)
            {
                string name = "RC" + channel + "_OPTION";
                double option = Option(channel);
                var own = Switches.FirstOrDefault(item => item.Channel == channel);
                var home = Switches.FirstOrDefault(item => item.Option == option);
                // A standard function on another channel moves here, but only when this channel has room for it.
                bool misplaced = own.Function != null && Enumerable.Range(1, 16).Any(other => other != channel && Option(other) == own.Option);
                if (own.Function != null && (own.Required || (misplaced && option == 0)))
                { expect(name, own.Option, "Channel " + channel, own.Function, ""); }
                else if (option == 0) { continue; }
                else if (channel <= Sticks.Length || channel == ModeChannel)
                { expect(name, 0, "Channel " + channel, NoFunction, "This channel is for the sticks or the mode buttons."); }
                else if (home.Function != null && home.Channel != channel)
                {
                    // Clear it here only when its own channel can take it, so the function never disappears.
                    if (home.Required || Option(home.Channel) == 0 || Option(home.Channel) == home.Option)
                    { expect(name, 0, "Channel " + channel, NoFunction, home.Function + " belongs on channel " + home.Channel + "."); }
                    else
                    {
                        Choose(channel, Kept(own) ?? NoFunction + " (0)", home.Function + " belongs on channel " + home.Channel +
                            ", but that channel is in use. Empty that channel first.");
                    }
                }
                else if (own.Function != null && option != own.Option)
                {
                    Choose(channel, Kept(own), FoundFunction + " is in use here. Move it to a free channel, then set channel " + channel +
                        " to " + Kept(own) + ".");
                }
                else if (used.TryGetValue(option, out int first))
                { Choose(channel, "On one channel only", "Channel " + first + " already has this function. Keep one of the two."); }
                else { used[option] = channel; }
            }
            WarnAboutRemovedFunctions(result, Option);
        }

        // A correction that takes the last channel of a function away says so.
        private static void WarnAboutRemovedFunctions(List<ControlDifference> result, Func<int, double> option)
        {
            var after = Enumerable.Range(1, 16).ToDictionary(channel => "RC" + channel + "_OPTION", option);
            foreach (var item in result.Where(item => item.CanFix && after.ContainsKey(item.Name))) { after[item.Name] = item.Expected.Value; }
            foreach (var item in result.Where(item => item.CanFix && item.Found != 0 && after.ContainsKey(item.Name) && !after.ContainsValue(item.Found.Value)))
            { item.Why = (item.Why + " This removes the present function. Put it on a free channel.").Trim(); }
        }
    }
}
