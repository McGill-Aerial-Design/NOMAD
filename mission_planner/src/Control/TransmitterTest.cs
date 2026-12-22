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
        private static readonly string[,] StickEnds = { { "Left", "Right" }, { "Nose down", "Nose up" }, { "Low", "High" }, { "Left", "Right" } };
        private readonly List<Action<Func<int, double>>> _observers = new List<Action<Func<int, double>>>();
        private int _modeChannel, _lastButton;
        internal readonly List<ControlTestItem> Items = new List<ControlTestItem>();

        internal TransmitterTest(Func<string, double?> read, Func<string, double?, string> describe)
        {
            for (int index = 0; index < ControlMapping.Sticks.Length; index++) { AddStick(index, read); }
            _modeChannel = (int)(read("FLTMODE_CH") ?? 0);
            if (_modeChannel > 0)
            {
                for (int button = 1; button <= ControlMapping.Buttons.Length; button++)
                { AddModeButton(button, describe("FLTMODE" + button, read("FLTMODE" + button))); }
            }
            for (int channel = 1; channel <= 16; channel++)
            {
                double option = read("RC" + channel + "_OPTION") ?? 0;
                if (option != 0) { AddSwitch(channel, describe("RC" + channel + "_OPTION", option), ArmingOptions.Contains((int)option)); }
            }
        }

        internal void Observe(Func<int, double> channel)
        {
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
                item.State = center ? "Center" : StickEnds[index, item.Position < 0.5 ? 0 : 1] + " · " + item.Position.ToString("P0");
            });
        }

        private void AddModeButton(int button, string mode)
        {
            var item = Add("Mode button " + button, mode);
            _observers.Add(channels =>
            {
                double pwm = channels(_modeChannel);
                if (!Valid(pwm, item)) { return; }
                item.Active = ControlMapping.ButtonAt(pwm) == button;
                item.Position = item.Active ? 1 : 0;
                // The buttons share one channel. A button passes when the channel changes to its value.
                if (item.Active && _lastButton != 0 && _lastButton != button) { item.Low = item.High = true; }
                item.State = item.Active ? item.Passed ? "On" : "On. Press another first" : item.Passed ? "Tested" : "Press it";
            });
        }

        private void AddSwitch(int channel, string function, bool arms)
        {
            var item = Add("Channel " + channel, function + (arms ? "\nTest this last: it arms the aircraft." : ""));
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
