// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Linq;
using System.Windows;
using System.Windows.Controls;

namespace NOMAD.MissionPlanner
{
    // Preflight test: each control lights up with what it does, and gets a check mark after its full travel.
    public sealed partial class NOMADControlsView
    {
        private readonly System.Windows.Forms.Timer _testTimer = new System.Windows.Forms.Timer { Interval = 100 };
        private readonly List<(ControlTestItem Item, Border Tile, TextBlock Name, TextBlock State, ProgressBar Bar)> _tiles =
            new List<(ControlTestItem, Border, TextBlock, TextBlock, ProgressBar)>();
        private TransmitterTest _transmitter;
        private GroundInputTest _ground;
        private Button _testButton;
        private TextBlock _testStatus, _testNote;
        private StackPanel _testTiles;
        internal bool Testing => _ground != null;

        private void AddTest(StackPanel page)
        {
            page.Children.Add(WpfUi.Section("Preflight test"));
            _testNote = WpfUi.Text("Remove the propellers. Then move each control through its full travel. The transmitter still controls the " +
                "aircraft. The NOMAD joystick controls only light up here, and they do nothing until the test stops or the aircraft arms.");
            _testNote.Foreground = WpfTheme.SecondaryText;
            page.Children.Add(_testNote);
            _testButton = WpfUi.Action("Start test", () => { if (Testing) { StopTest("Test stopped."); } else { StartTest(); } });
            _testButton.HorizontalAlignment = HorizontalAlignment.Left;
            page.Children.Add(_testButton);
            _testStatus = WpfUi.Text(""); _testStatus.FontWeight = FontWeights.SemiBold; page.Children.Add(_testStatus);
            _testTiles = new StackPanel(); page.Children.Add(_testTiles);
            _testTimer.Tick += (sender, args) => ObserveTest();
            VisibleChanged += (sender, args) => { if (!Visible) { StopTest("The test stopped because you left this page."); } };
        }

        internal void StartTest()
        {
            if (!Active || _busy || Testing) { return; }
            if (_session?.Armed == true) { _testStatus.Text = "Disarm the aircraft first."; return; }
            if (_session?.Responding == false) { _testStatus.Text = "The aircraft does not respond. Try again."; return; }
            var session = _session;
            _transmitter = session?.Loaded == true ? new TransmitterTest(session.Read, session.Describe) : null;
            _ground = new GroundInputTest(_config, ControlsMustWork,
                action => InputBindingEditorForm.ActionLabel(_config, action));
            NomadJoystickService.Test = _ground;
            _tiles.Clear(); _testTiles.Children.Clear();
            AddTiles("Transmitter", _transmitter?.Items, "Connect the aircraft, then start again to test the transmitter.");
            AddTiles("Ground station", _ground.Items.ToList(), "No ground station controls are set up. Add them in Settings, on the Inputs tab.");
            SetTestButton("Stop test");
            _testTimer.Start(); ObserveTest();
        }

        // The joystick asks this before each input. The page notices a new aircraft later, so an unknown aircraft counts as armed.
        private bool ControlsMustWork() => _session == null ? OutputController.CaptureTarget(_config) != null :
            !_session.IsCurrent || _session.Armed;

        // The check marks stay on screen after a stop, so the result can be read.
        internal void StopTest(string reason)
        {
            if (!Testing) { return; }
            _testTimer.Stop();
            if (NomadJoystickService.Test == _ground) { NomadJoystickService.Test = null; }
            _ground = null; _transmitter = null;
            if (IsDisposed) { return; }
            foreach (var tile in _tiles) { tile.Tile.Opacity = .6; }
            SetTestButton("Start test");
            _testStatus.Text = (reason + " " + Tested()).Trim();
        }

        private string Tested() => _tiles.Count(tile => tile.Item.Passed) + " of " + _tiles.Count + " controls tested.";

        private void SetTestButton(string text)
        {
            _testButton.Content = text;
            System.Windows.Automation.AutomationProperties.SetName(_testButton, text);
        }

        private void ShowTest() { _testButton.IsEnabled = Testing || (!_busy && _session?.Armed != true); }

        internal void ObserveTest()
        {
            if (!Testing || !Active) { return; }
            // Mission Planner can take the page off its window without hiding it.
            if (FindForm() == null) { StopTest("The test stopped because you left this page."); return; }
            if (NomadJoystickService.Test != _ground) { StopTest("The test started in another NOMAD window."); return; }
            if (_session?.Responding == false) { StopTest("The aircraft does not respond, so the test stopped."); return; }
            if (_session != null) { _transmitter?.Observe(_session.Channel); }
            foreach (var (item, tile, name, state, bar) in _tiles)
            {
                name.Text = (item.Passed ? "✓ " : "") + item.Name;
                name.Foreground = item.Passed ? WpfTheme.Success : WpfTheme.Text;
                state.Text = item.State;
                state.Foreground = item.Problem ? WpfTheme.Warning : item.Active ? WpfTheme.Info : WpfTheme.SecondaryText;
                bar.Value = item.Position;
                tile.BorderBrush = item.Active ? WpfTheme.Info : item.Passed ? WpfTheme.Success : WpfTheme.Outline;
            }
            bool all = _transmitter != null && _tiles.All(tile => tile.Item.Passed && !tile.Item.Problem);
            _testStatus.Text = (all ? "✓ Every control works. Check that each one does what you expect." :
                Tested() + (_session == null ? "" : " Aircraft mode now: " + _session.Mode + ".")) +
                (_session?.Armed == true ? " The aircraft is armed. Center each ground station control, and it works again." : "");
            _testStatus.Foreground = all ? WpfTheme.Success : WpfTheme.Text;
        }

        private void AddTiles(string title, IReadOnlyCollection<ControlTestItem> items, string empty)
        {
            _testTiles.Children.Add(WpfUi.CardTitle(title));
            if (items == null || items.Count == 0) { _testTiles.Children.Add(WpfUi.Text(empty)); return; }
            var panel = new WrapPanel { Margin = new Thickness(0, 4, 0, NOMADTheme.GAP) };
            foreach (var item in items)
            {
                var name = new TextBlock { FontWeight = FontWeights.SemiBold, TextTrimming = TextTrimming.CharacterEllipsis };
                var function = new TextBlock { Text = item.Function, TextWrapping = TextWrapping.Wrap, Foreground = WpfTheme.SecondaryText };
                var state = new TextBlock { TextTrimming = TextTrimming.CharacterEllipsis, Margin = new Thickness(0, 6, 0, 4) };
                var bar = new ProgressBar { Maximum = 1, Height = 6, BorderThickness = new Thickness(0),
                    Background = WpfTheme.Input, Foreground = WpfTheme.Info };
                var content = new DockPanel { LastChildFill = true };
                foreach (var bottom in new UIElement[] { bar, state })
                { DockPanel.SetDock(bottom, System.Windows.Controls.Dock.Bottom); content.Children.Add(bottom); }
                DockPanel.SetDock(name, System.Windows.Controls.Dock.Top); content.Children.Add(name); content.Children.Add(function);
                var tile = WpfUi.Card(content);
                tile.Width = 190; tile.MinHeight = 112; tile.Margin = new Thickness(0, 0, NOMADTheme.GAP, NOMADTheme.GAP);
                panel.Children.Add(tile);
                _tiles.Add((item, tile, name, state, bar));
            }
            _testTiles.Children.Add(panel);
        }
    }
}
