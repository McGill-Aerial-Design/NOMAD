// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;

namespace NOMAD.MissionPlanner
{
    public sealed class ActuatorControlPanel : UserControl
    {
        private readonly NOMADConfig _config;
        private readonly PayloadController _owner;
        private readonly System.Windows.Controls.TextBlock _status = new System.Windows.Controls.TextBlock { Visibility = System.Windows.Visibility.Collapsed, Foreground = WpfTheme.Warning, TextWrapping = System.Windows.TextWrapping.Wrap };
        internal System.Windows.FrameworkElement WpfRoot { get; }
        private readonly Dictionary<string, PayloadRow> _payloadRows = new Dictionary<string, PayloadRow>();
        private readonly System.Windows.Forms.Timer _sliderTimer = new System.Windows.Forms.Timer { Interval = 50 };
        private bool _sliderSending;
        private sealed class PayloadRow
        {
            internal PayloadDefinition Definition;
            internal System.Windows.Controls.Slider Slider;
            internal System.Windows.Controls.TextBlock Pwm, UnsentSafe, Outcome;
            internal bool Updating;
            internal bool Pending;
            internal int? ControllerPwm, SentPwm;
            internal long Revision, UpdatedTicks, Generation;
            // The Safe requests when the operator took the slider. A later Safe retires each movement until the release.
            internal int Safes;
            internal bool Held;
        }
        public ActuatorControlPanel(NOMADConfig config)
        {
            _config = config;
            _owner = PayloadController.Current;
            var rows = new System.Windows.Controls.StackPanel { Margin = new System.Windows.Thickness(NOMADTheme.PAD, 0, NOMADTheme.PAD, NOMADTheme.PAD) };
            var root = new System.Windows.Controls.ScrollViewer
            {
                VerticalScrollBarVisibility = System.Windows.Controls.ScrollBarVisibility.Auto,
                HorizontalScrollBarVisibility = System.Windows.Controls.ScrollBarVisibility.Disabled,
                Background = WpfTheme.Card, Content = rows,
            };
            WpfRoot = root;
            var host = WpfUi.Host(root); host.BackColor = NOMADTheme.CARD_BG;
            Controls.Add(host);
            if (_owner != null && _owner.Owns(config))
            {
                foreach (var definition in _owner.Definitions)
                {
                    // One card per payload: name and target on top, slider below, actions right-aligned.
                    var layout = new System.Windows.Controls.StackPanel();
                    var title = new System.Windows.Controls.DockPanel { Margin = new System.Windows.Thickness(0, 0, 0, 4) };
                    var name = new System.Windows.Controls.TextBlock { Text = definition.Name, FontWeight = System.Windows.FontWeights.SemiBold,
                        TextTrimming = System.Windows.TextTrimming.CharacterEllipsis };
                    var buttons = new System.Windows.Controls.WrapPanel { HorizontalAlignment = System.Windows.HorizontalAlignment.Right,
                        Margin = new System.Windows.Thickness(0, 4, 0, 0) };
                    var row = new PayloadRow { Definition = definition,
                        Pwm = new System.Windows.Controls.TextBlock { Foreground = WpfTheme.SecondaryText,
                            Margin = new System.Windows.Thickness(8, 0, 0, 0) } };
                    System.Windows.Automation.AutomationProperties.SetName(row.Pwm, definition.Name + " target PWM");
                    System.Windows.Automation.AutomationProperties.SetAutomationId(row.Pwm, definition.Id + ":pwm");
                    System.Windows.Controls.DockPanel.SetDock(row.Pwm, System.Windows.Controls.Dock.Right);
                    title.Children.Add(row.Pwm); title.Children.Add(name);
                    layout.Children.Add(title);
                    row.UnsentSafe = new System.Windows.Controls.TextBlock { Foreground = WpfTheme.Warning,
                        TextWrapping = System.Windows.TextWrapping.Wrap, Text = "An input control is at Safe, but NOMAD sent no " +
                            "Safe for this position. Click Safe, or move the control to Safe again." };
                    System.Windows.Automation.AutomationProperties.SetAutomationId(row.UnsentSafe, definition.Id + ":unsent-safe");
                    layout.Children.Add(row.UnsentSafe);
                    ShowUnsentSafe(row);
                    row.Outcome = new System.Windows.Controls.TextBlock { Foreground = WpfTheme.Warning,
                        TextWrapping = System.Windows.TextWrapping.Wrap };
                    System.Windows.Automation.AutomationProperties.SetAutomationId(row.Outcome, definition.Id + ":outcome");
                    layout.Children.Add(row.Outcome);
                    ShowOutcome(row);
                    _payloadRows.Add(definition.Id, row);
                    if (definition.Behavior == "ServoPosition")
                    {
                        row.Slider = new System.Windows.Controls.Slider { Minimum = definition.Minimum, Maximum = definition.Maximum,
                            Value = _owner.TargetPwm(definition.Id) ?? definition.Neutral, TickFrequency = 1,
                            IsSnapToTickEnabled = true, SmallChange = 1,
                            LargeChange = Math.Max(1, (definition.Maximum - definition.Minimum) / 10) };
                        System.Windows.Automation.AutomationProperties.SetName(row.Slider, definition.Name);
                        System.Windows.Automation.AutomationProperties.SetAutomationId(row.Slider, definition.Id + ":slider");
                        layout.Children.Add(row.Slider);
                        row.Slider.PreviewMouseDown += (sender, args) => HoldSlider(row);
                        row.Slider.PreviewKeyDown += (sender, args) => { if (!args.IsRepeat) { HoldSlider(row); } };
                        row.Slider.PreviewMouseUp += (sender, args) => ReleaseSlider(row);
                        row.Slider.LostMouseCapture += (sender, args) => ReleaseSlider(row);
                        // The mouse can hold the slider when a key or the focus goes.
                        row.Slider.PreviewKeyUp += (sender, args) => { if (!row.Slider.IsMouseCaptureWithin) { ReleaseSlider(row); } };
                        row.Slider.LostKeyboardFocus += (sender, args) => { if (!row.Slider.IsMouseCaptureWithin) { ReleaseSlider(row); } };
                        row.Slider.ValueChanged += (sender, args) =>
                        {
                            if (definition.Continuous && !row.Updating && SafeSinceHold(row)) { return; }
                            int pwm = (int)row.Slider.Value;
                            if (!row.Updating) { row.Pwm.Text = "Selected " + pwm + " µs"; }
                            if (definition.Continuous && !row.Updating)
                            {
                                Interlocked.Increment(ref row.Revision);
                                row.UpdatedTicks = Stopwatch.GetTimestamp(); row.Generation = OutputController.Generation;
                                if (!row.Held) { row.Safes = _owner.Safes(definition.Id); }
                                row.Pending = true;
                                GimbalController.NotifyServoInput(_config, definition.Channel, pwm);
                            }
                        };
                    }
                    if (!definition.Continuous)
                    {
                        foreach (string operation in definition.Operations)
                        { AddButton(row, operation == "negative" ? definition.NegativeLabel :
                            operation == "positive" ? definition.PositiveLabel : definition.PrimaryLabel, operation, buttons); }
                    }
                    AddButton(row, definition.Behavior == "ServoBidirectional" ? definition.NeutralLabel : definition.SafeLabel,
                        "safe", buttons);
                    if (!definition.Relay)
                    {
                        ShowTarget(row);
                    }
                    layout.Children.Add(buttons);
                    var card = WpfUi.Card(layout);
                    card.Background = WpfTheme.Input; card.Margin = new System.Windows.Thickness(0, 0, 0, 8);
                    rows.Children.Add(card);
                }
                _owner.Changed += OnChanged;
                _owner.UnsentSafeChanged += OnUnsentSafeChanged;
            }
            rows.Children.Add(_status);
            _sliderTimer.Tick += (sender, args) => UiAsync.Run(this, async () =>
            {
                // The common line has no name of an aircraft, so it ends with the connection and the aircraft.
                if (_statusGeneration != OutputController.PlanGeneration) { ShowStatus(""); }
                // A gimbal command or a different aircraft ends a target without a payload command.
                foreach (var row in _payloadRows.Values)
                {
                    if (row.ControllerPwm.HasValue || row.SentPwm.HasValue) { ShowTarget(row); }
                    // The lock of an aircraft shows again when the operator selects that aircraft.
                    ShowOutcome(row);
                }
                await SendSliderAsync();
            }, "Payload slider");
            if (_payloadRows.Count != 0) { _sliderTimer.Start(); }
        }
        private void AddButton(PayloadRow row, string label, string operation, System.Windows.Controls.Panel buttons)
        {
            var definition = row.Definition;
            var button = WpfUi.Action(label, () => { });
            System.Windows.Automation.AutomationProperties.SetName(button, label);
            System.Windows.Automation.AutomationProperties.SetAutomationId(button, definition.Id + ":" + operation);
            if (operation == "safe") { button.ToolTip = definition.SafeEffect; }
            RefuseHeldKeys(button, operation == "safe");
            if (operation != "safe" && definition.Confirmations > 0) { RefuseFastPresses(button, definition); }
            button.Click += (sender, args) => UiAsync.Run(this, async () =>
            {
                long revision = Interlocked.Increment(ref row.Revision); row.Pending = false;
                double? value = operation == "position" ? Position(row) : (double?)null;
                await SendAsync(definition.Id, operation, value, () => revision == Interlocked.Read(ref row.Revision));
            }, "Payload " + operation);
            buttons.Children.Add(button);
        }
        // A double-click or a bounce of a worn button is not a decision. The time of the message counts, so a slow NOMAD does not
        // change it. It starts again at the release, because a button can also bounce there after a long press.
        private void RefuseFastPresses(System.Windows.Controls.Button button, PayloadDefinition definition)
        {
            int? last = null;
            void Press(System.Windows.Input.InputEventArgs args, int time, bool again)
            {
                if (!again && !(last.HasValue && unchecked(time - last.Value) < PayloadDefinition.PressSpacingMs))
                { last = time; return; }
                args.Handled = true;
                if (_owner.ConfirmationOpen(definition.Id)) { ShowStatus(definition.TooFast); }
            }
            button.PreviewMouseLeftButtonDown += (sender, args) => Press(args, args.Timestamp, args.ClickCount > 1);
            button.PreviewMouseLeftButtonUp += (sender, args) => last = args.Timestamp;
            button.PreviewKeyDown += (sender, args) => { if (!args.Handled && PressKeys.Contains(args.Key)) { Press(args, GetMessageTime(), false); } };
            button.PreviewKeyUp += (sender, args) => { if (PressKeys.Contains(args.Key)) { last = GetMessageTime(); } };
        }
        // The time of a key in WPF can be that of an older message.
        [System.Runtime.InteropServices.DllImport("user32.dll")] private static extern int GetMessageTime();
        private static readonly System.Windows.Input.Key[] PressKeys = { System.Windows.Input.Key.Enter, System.Windows.Input.Key.Space };
        // One key press is one click. The repeat flag of WPF is not sufficient: it is off after a different key comes up,
        // and when the key was already down before this button got the focus. The flag can also stay on after the key came up
        // in a different window. So Safe refuses a key only when both signs agree; the other buttons refuse it for one sign.
        private static void RefuseHeldKeys(System.Windows.Controls.Button button, bool safe)
        {
            var held = new HashSet<System.Windows.Input.Key>();
            button.GotKeyboardFocus += (sender, args) =>
            { held.Clear(); held.UnionWith(PressKeys.Where(System.Windows.Input.Keyboard.IsKeyDown)); };
            button.PreviewKeyUp += (sender, args) => held.Remove(args.Key);
            button.PreviewKeyDown += (sender, args) =>
            {
                if (!PressKeys.Contains(args.Key)) { return; }
                bool stillDown = !held.Add(args.Key);
                if (safe ? args.IsRepeat && stillDown : args.IsRepeat || stillDown) { args.Handled = true; }
            };
        }
        private static void SetSlider(PayloadRow row, int pwm)
        {
            row.Updating = true;
            try { row.Slider.Value = pwm; }
            finally { row.Updating = false; }
        }
        private void HoldSlider(PayloadRow row) { row.Held = true; row.Safes = _owner.Safes(row.Definition.Id); }
        private bool SafeSinceHold(PayloadRow row) => row.Held && row.Safes != _owner.Safes(row.Definition.Id);
        private void ReleaseSlider(PayloadRow row)
        {
            bool retired = SafeSinceHold(row);
            row.Held = false;
            // Show the target of the Safe again, not the position of the slider that NOMAD did not send.
            if (retired && row.Definition.Continuous) { ShowTargetAgain(row); }
        }
        // The slider shows a value that NOMAD did not send. Show the target of the controller again.
        private void ShowTargetAgain(PayloadRow row)
        {
            row.Pending = false;
            row.ControllerPwm = row.SentPwm = null;
            ShowTarget(row);
        }
        private static double Position(PayloadRow row) => (row.Slider.Value - row.Definition.Minimum) /
            (double)(row.Definition.Maximum - row.Definition.Minimum);
        private async Task SendSliderAsync()
        {
            if (IsDisposed || _sliderSending) { return; }
            var row = _payloadRows.Values.FirstOrDefault(candidate => candidate.Pending);
            if (row == null) { return; }
            long updated = row.UpdatedTicks, revision = Interlocked.Read(ref row.Revision), generation = row.Generation;
            int safes = row.Safes;
            if (safes != _owner.Safes(row.Definition.Id))
            {
                ShowTargetAgain(row);
                return;
            }
            if (!Visible || !_owner.Owns(_config) || generation != OutputController.Generation ||
                (Stopwatch.GetTimestamp() - updated) / (double)Stopwatch.Frequency >= .5)
            {
                ShowTargetAgain(row);
                _status.Text = "Slider input expired or was retired; move it again when the output is available.";
                _status.Visibility = System.Windows.Visibility.Visible;
                return;
            }
            var target = OutputController.CaptureTarget(_config);
            if (PayloadController.ActivationInProgress || _owner.SafeInProgress(row.Definition.Id) || target?.NativeRequestBusy == true) { return; }
            row.Pending = false; _sliderSending = true;
            try
            {
                await SendAsync(row.Definition.Id, "position", Position(row), () =>
                    revision == Interlocked.Read(ref row.Revision) && generation == OutputController.Generation &&
                    safes == _owner.Safes(row.Definition.Id) && (Stopwatch.GetTimestamp() - updated) / (double)Stopwatch.Frequency < .5);
            }
            finally { _sliderSending = false; }
        }
        private async Task SendAsync(string id, string operation, double? value, Func<bool> current)
        {
            if (IsDisposed || _owner?.Owns(_config) != true) { return; }
            string status = await _owner.ActAsync(id, operation, value,
                inputStillCurrent: () => !IsDisposed && _owner.Owns(_config) && current());
            UiAsync.RunSync(this, () => { if (_owner.Owns(_config)) { ShowStatus(status); } }, "Payload status");
        }
        private long _statusGeneration = OutputController.PlanGeneration;
        private void ShowStatus(string status)
        {
            _statusGeneration = OutputController.PlanGeneration;
            _status.Text = status;
            _status.Visibility = string.IsNullOrWhiteSpace(status) ? System.Windows.Visibility.Collapsed : System.Windows.Visibility.Visible;
        }
        private void ShowTarget(PayloadRow row)
        {
            int? pwm = _owner.TargetPwm(row.Definition.Id), sent = _owner.SentPwm(row.Definition.Id), shown = pwm ?? sent;
            if (pwm != row.ControllerPwm || sent != row.SentPwm)
            {
                row.ControllerPwm = pwm; row.SentPwm = sent;
                if (!row.Pending && shown.HasValue && row.Slider != null) { SetSlider(row, shown.Value); }
            }
            if (row.Definition.Relay || row.Pending) { return; }
            // A slider value that NOMAD did not send is not a target.
            bool selected = row.Slider != null && (shown.HasValue ? (int)row.Slider.Value != shown : !row.Definition.Continuous);
            row.Pwm.Text = (selected ? "Selected " + (int)row.Slider.Value + " µs · " : "") + (pwm.HasValue ? "Target " + pwm + " µs" :
                sent.HasValue ? "Target " + sent + " µs, sent, not confirmed" : "Target —");
        }
        private void ShowUnsentSafe(PayloadRow row) => row.UnsentSafe.Visibility = _owner.UnsentSafe(row.Definition.Id) ?
            System.Windows.Visibility.Visible : System.Windows.Visibility.Collapsed;
        // The common line shows only the last action, which can be that of a different payload.
        private void ShowOutcome(PayloadRow row)
        {
            row.Outcome.Text = _owner.Unconfirmed(row.Definition.Id) ?? "";
            row.Outcome.Visibility = row.Outcome.Text.Length == 0 ? System.Windows.Visibility.Collapsed : System.Windows.Visibility.Visible;
        }
        private void OnUnsentSafeChanged(string id) => UiAsync.RunSync(this, () =>
        { if (_payloadRows.TryGetValue(id, out var row)) { ShowUnsentSafe(row); } }, "Payload input position");
        private void OnChanged(string id)
        {
            if (!IsDisposed && _owner.Owns(_config))
            { UiAsync.RunSync(this, () =>
                {
                    if (IsDisposed) { return; }
                    ShowStatus(_owner.Status(id));
                    if (_payloadRows.TryGetValue(id, out var row))
                    {
                        ShowTarget(row); ShowOutcome(row);
                    }
                }, "Payload state"); }
        }
        protected override void Dispose(bool disposing)
        {
            if (disposing)
            {
                _sliderTimer.Stop(); _sliderTimer.Dispose();
                foreach (var row in _payloadRows.Values) { row.Pending = false; Interlocked.Increment(ref row.Revision); }
                if (_owner != null) { _owner.Changed -= OnChanged; _owner.UnsentSafeChanged -= OnUnsentSafeChanged; }
            }
            base.Dispose(disposing);
        }
    }
}
