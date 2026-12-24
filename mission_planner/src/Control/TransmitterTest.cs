// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Linq;

namespace NOMAD.MissionPlanner
{
    // Shows what each transmitter control does on this aircraft, from the parameters and channels of the aircraft itself.
    internal sealed class TransmitterTest
    {
        private static readonly int[] ArmingOptions = { 153, 154, 165 };
        // The last line of the function of an arm switch.
        internal const string ArmWarning = "Test this last: it arms the aircraft.";
        private static readonly string[,] StickEnds = { { "Left", "Right" }, { "Nose down", "Nose up" }, { "Low", "High" }, { "Left", "Right" } };
        private readonly List<Action<Func<int, double>>> _observers = new List<Action<Func<int, double>>>();
        // The heartbeat comes one time each second, and the aircraft needs a moment to change its mode.
        internal static readonly TimeSpan ModeLimit = TimeSpan.FromSeconds(3);
        private int _modeChannel, _lastButton;
        private (int Mode, DateTime Received)? _reported;
        private string _modeName;
        private DateTime _now;
        internal readonly List<ControlTestItem> Items = new List<ControlTestItem>();
        // The mode buttons that the pilot pressed, but the aircraft did not report the mode.
        internal readonly HashSet<ControlTestItem> Refused = new HashSet<ControlTestItem>();

        internal TransmitterTest(Func<string, double?> read, Func<string, double?, string> describe)
        {
            for (int index = 0; index < ControlMapping.Sticks.Length; index++) { AddStick(index, read); }
            _modeChannel = (int)(read("FLTMODE_CH") ?? 0);
            if (_modeChannel > 0)
            {
                for (int button = 1; button <= ControlMapping.Buttons.Length; button++)
                { AddModeButton(button, describe("FLTMODE" + button, read("FLTMODE" + button)), read("FLTMODE" + button)); }
            }
            for (int channel = 1; channel <= 16; channel++)
            {
                double option = read("RC" + channel + "_OPTION") ?? 0;
                if (option != 0) { AddSwitch(channel, describe("RC" + channel + "_OPTION", option), ArmingOptions.Contains((int)option)); }
            }
        }

        // "reported" is the mode in the last heartbeat, and "modeName" is its name for the operator.
        internal void Observe(Func<int, double> channel, (int Mode, DateTime Received)? reported, string modeName, DateTime now)
        {
            _reported = reported; _modeName = modeName; _now = now;
            foreach (var observe in _observers) { observe(channel); }
            if (_modeChannel > 0) { _lastButton = ControlMapping.ButtonAt(channel(_modeChannel)) ?? _lastButton; }
        }

        private void AddStick(int index, Func<string, double?> read)
        {
            int channel = (int)(read(ControlMapping.Sticks[index].Parameter) ?? 0);
            if (channel <= 0) { return; }
            string prefix = "RC" + channel + "_";
            double low = read(prefix + "MIN") ?? 1100, high = read(prefix + "MAX") ?? 1900;
            bool reversed = read(prefix + "REVERSED") > 0;
            var item = Add(ControlMapping.Sticks[index].Name + " stick", "Channel " + channel);
            _observers.Add(channels =>
            {
                double pwm = channels(channel);
                if (!Valid(pwm, item) || high <= low) { return; }
                double position = Math.Max(0, Math.Min(1, (pwm - low) / (high - low)));
                item.Position = reversed ? 1 - position : position;
                item.Low |= item.Position <= 0.1; item.High |= item.Position >= 0.9;
                bool center = Math.Abs(item.Position - 0.5) < 0.05;
                // The throttle has no neutral position.
                item.Active = !center || index == 2;
                item.State = center ? "At center" : StickEnds[index, item.Position < 0.5 ? 0 : 1] + " · " + item.Position.ToString("P0");
            });
        }

        // A check mark means that the aircraft reported the mode of this button after the pilot pressed it. The aircraft acts only
        // when the channel changes, so a different mode without a press is normal.
        private void AddModeButton(int button, string words, double? mode)
        {
            var item = Add("Mode button " + button, words);
            DateTime? pressed = null;
            _observers.Add(channels =>
            {
                double pwm = channels(_modeChannel);
                if (!Valid(pwm, item)) { pressed = null; return; }
                item.Active = ControlMapping.ButtonAt(pwm) == button;
                item.Position = item.Active ? 1 : 0;
                if (!item.Active) { pressed = null; }
                // The buttons share one channel. A press is a change of the channel to the value of this button.
                else if (_lastButton != 0 && _lastButton != button) { pressed = _now; Refused.Remove(item); }
                // A heartbeat from before the press says nothing about the press.
                bool answered = pressed != null && _reported?.Received > pressed;
                if (answered && _reported?.Mode == mode) { item.Low = item.High = true; pressed = null; Refused.Remove(item); }
                // Only a new answer of the aircraft gives the check mark back.
                else if (answered && _now - pressed >= ModeLimit) { Refused.Add(item); item.Low = item.High = false; }
                item.State = Refused.Contains(item) ? item.Active ? "Pressed. The aircraft stays in " + _modeName + "." :
                        "The aircraft did not change its mode. Press it again." :
                    !item.Active ? item.Passed ? "" : "Press it" : item.Passed ? "On now" :
                    pressed != null ? "Pressed" : "On now. Press a different button.";
            });
        }

        private void AddSwitch(int channel, string function, bool arms)
        {
            var item = Add("Channel " + channel, function + (arms ? "\n" + ArmWarning : ""));
            _observers.Add(channels =>
            {
                double pwm = channels(channel);
                if (!Valid(pwm, item)) { return; }
                // ArduPilot reads an auxiliary switch with these two limits.
                bool low = pwm < 1200, high = pwm > 1800;
                item.Position = Math.Max(0, Math.Min(1, (pwm - 1000) / 1000));
                item.Low |= low; item.High |= high; item.Active = high;
                item.State = low ? "Low" : high ? "High" : "Middle";
            });
        }

        private ControlTestItem Add(string name, string function)
        {
            var item = new ControlTestItem { Name = name, Function = function };
            Items.Add(item); return item;
        }

        private static bool Valid(double pwm, ControlTestItem item)
        {
            item.Problem = !ControlMapping.ValidPulse(pwm);
            if (!item.Problem) { return true; }
            item.Active = false; item.State = "No signal"; return false;
        }
    }
}
