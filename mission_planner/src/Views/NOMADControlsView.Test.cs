// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Text.RegularExpressions;
using System.Windows;
using System.Windows.Automation;
using System.Windows.Controls;
using System.Windows.Documents;
using System.Windows.Media;

namespace NOMAD.MissionPlanner
{
    // Preflight test: each control shows what it does while it moves, and gets a check mark after its full travel. NOMAD knows
    // only that a control moved. The operator decides if its function and direction are correct.
    // The operator holds a transmitter with both hands, so the controls that still need an action are always first.
    public sealed partial class NOMADControlsView
    {
        private const double CellWidth = 280;
        private enum TestGroup { Wrong, NoSignal, NoJoystick, Refused, Transmitter, GroundStation, Last, NotMoved, Moved }

        private readonly System.Windows.Forms.Timer _testTimer = new System.Windows.Forms.Timer { Interval = 100 };
        private readonly List<TestCell> _cells = new List<TestCell>();
        private readonly NoteLine _testNote = new NoteLine();
        private readonly NoteLine _armNote = new NoteLine();
        private readonly StackPanel _testCells = new StackPanel();
        private readonly StackPanel _testSteps = new StackPanel { MaxWidth = 720, HorizontalAlignment = HorizontalAlignment.Left };
        private TransmitterTest _transmitter;
        private GroundInputTest _ground;
        private Button _testButton;
        private readonly Button _correct, _wrongButton;
        private TextBlock _testStatus;
        private string _cellOrder, _testEnd, _stepsFor;
        // "_confirmed" and "_wrong" are the answers of the operator. NOMAD knows only that a control moved.
        private bool _testedTransmitter, _confirmed, _wrong;
        // The control that moved last. After "Not correct", it is probably the wrong one, but NOMAD does not know this.
        private TestCell _lastMoved;
        internal bool Testing => _ground != null;

        private bool AllMoved => _cells.Count > 0 && _cells.All(cell => cell.Done);
        private bool TestComplete => !Testing && _testedTransmitter && _confirmed && AllMoved;
        private bool TestIncomplete => !Testing && _cells.Count > 0 && !TestComplete;

        private void AddTest()
        {
            _testStatus = _testNote.Words;
            _armNote.Words.FontWeight = FontWeights.SemiBold;
            _page.Notes.Children.Add(_armNote); _page.Notes.Children.Add(_testNote);
            _page.Content.Children.Add(_testCells);
            _page.Content.Children.Add(_testSteps);
            _testButton = WpfUi.Action("Start test", () => { if (Testing) { StopTest(""); } else { StartTest(); } });
            _testCells.SizeChanged += (sender, args) => { foreach (var cell in _cells) { cell.Root.Width = Width(args.NewSize.Width); } };
            _testTimer.Tick += (sender, args) => ObserveTest();
            VisibleChanged += (sender, args) => { if (!Visible) { StopTest("The test stopped because you left this page."); } };

            // As many columns as fit. The space after the last column is outside, so the column ends with the line above it.
            double Width(double room) => Math.Floor((room + NOMADTheme.GROUP_GAP) /
                Math.Max(1, Math.Floor((room + NOMADTheme.GROUP_GAP) / CellWidth)));
        }

        // The steps before a test. Without an aircraft, only the ground station controls are in it.
        private void ShowSteps()
        {
            string arm = ArmSwitch(true) is int channel ? "Move the arm switch (channel " + channel + ") last: it arms the aircraft." : "";
            string key = (_session == null) + arm + HasPropellers;
            if (_stepsFor == key) { return; }
            _stepsFor = key; _testSteps.Children.Clear();
            var heading = WpfUi.Section(_session == null ? "Ground station test" : "Preflight test");
            heading.Margin = new Thickness(0, 0, 0, NOMADTheme.GAP);
            _testSteps.Children.Add(heading);
            var steps = new[] { _session == null ? "Connect the joystick." :
                    (HasPropellers ? "Remove the propellers. " : "") + "Turn on the transmitter.",
                "Start the test, then move each control through its full travel.",
                "Make sure that each function and direction on the screen is correct.", arm }.Where(step => step != "").ToList();
            for (int step = 0; step < steps.Count; step++) { _testSteps.Children.Add(WpfUi.Text(step + 1 + ".  " + steps[step])); }
            var remark = WpfUi.Text((_session == null ? "" : "The transmitter still controls the aircraft during the test. ") +
                "The ground station controls only show their function here. They do nothing until the test stops or " +
                (_session == null ? "an armed aircraft connects." : "the aircraft arms."));
            remark.Foreground = WpfTheme.SecondaryText;
            _testSteps.Children.Add(remark);
        }

        private bool HasPropellers => _session?.OtherVehicle != "a rover" && _session?.OtherVehicle != "an antenna tracker";

        // The channel of the arm switch. Function 165 stops the motors at its low end, so it is not a switch to disarm with.
        private int? ArmSwitch(bool any) => _session?.Loaded != true ? null : Enumerable.Range(1, 16).Where(channel =>
                _session.Read("RC" + channel + "_OPTION") is double option && (option == 153 || option == 154 || (any && option == 165)))
            .Select(channel => (int?)channel).FirstOrDefault();

        // The first part of the content has no space above it.
        private void PlaceSteps() => _testSteps.Margin = new Thickness(0, _changeRows.Visibility == Visibility.Visible ||
            _rows.Visibility == Visibility.Visible || _testCells.Children.Count > 0 ? NOMADTheme.SECTION_GAP : 0, 0, 0);

        internal void StartTest()
        {
            if (!Active || _busy || Testing) { return; }
            if (_session?.Armed == true) { _testNote.Show(StateLevel.Warning, "You can start the test only on the ground and disarmed."); return; }
            if (_session?.Responding == false) { _testNote.Show(StateLevel.Warning, "The aircraft does not respond. Check the link first."); return; }
            var session = _session;
            ClearTest(); ClearChanges(); ShowResult(null, "");
            _transmitter = session?.Loaded == true ? new TransmitterTest(session.Read, session.Describe) : null;
            _testedTransmitter = _transmitter != null;
            _ground = new GroundInputTest(_config, ControlsMustWork,
                action => InputBindingEditorForm.ActionLabel(_config, action));
            NomadJoystickService.Test = _ground;
            foreach (var item in _transmitter?.Items ?? new List<ControlTestItem>())
            { _cells.Add(new TestCell(item, false, item.Name.EndsWith(" stick") && !item.Name.StartsWith("Throttle"))); }
            // The test has the enabled inputs in the same order.
            foreach (var (item, input) in _ground.Items.Zip(InputBinding.Parse(_config.Inputs).Where(input => input.Enabled), (item, input) => (item, input)))
            { _cells.Add(new TestCell(item, true, input.Continuous || input.Paired)); }
            _testTimer.Start(); ObserveTest();
            if (Testing) { ShowDifferences(); }
        }

        // The joystick asks this before each input. The page notices a new aircraft later, so an unknown aircraft counts as armed.
        private bool ControlsMustWork() => _session == null ? OutputController.CaptureTarget(_config) != null :
            !_session.IsCurrent || _session.Armed;

        // The results stay on screen after a stop, so they can be read. They no longer show a live position.
        internal void StopTest(string reason)
        {
            if (!Testing) { return; }
            _testTimer.Stop();
            if (NomadJoystickService.Test == _ground) { NomadJoystickService.Test = null; }
            _ground = null; _transmitter = null;
            if (IsDisposed) { return; }
            foreach (var cell in _cells) { cell.Finish(IsSuspect(cell)); }
            _testEnd = DateTime.Now.ToString("t", CultureInfo.CurrentCulture);
            ShowCells(); ShowDifferences();
            // The state line has the result when nothing is more important.
            bool shown = _wrong || (_testedTransmitter && _aircraft != null && _differences.Count == 0 && !_restart);
            bool complete = _confirmed && AllMoved;
            _testNote.Show(complete ? StateLevel.Normal : StateLevel.Warning,
                (reason + (shown ? "" : complete ? " Test completed " + _testEnd + "." : " " + Moved())).Trim());
            _armNote.Show(null, "");
            ShowState();
        }

        // The answer of the operator. It also stops the test, so it is not one more click.
        internal void Answer(bool correct)
        {
            if (!Testing || (correct && !AllMoved)) { return; }
            _confirmed = correct; _wrong = !correct;
            StopTest("");
        }

        private void ClearTest()
        {
            _cells.Clear(); _cellOrder = null; _testCells.Children.Clear();
            _confirmed = _wrong = false; _lastMoved = null;
            _testNote.Show(null, ""); _armNote.Show(null, "");
        }

        private string Moved() => _cells.Count(cell => cell.Done) + " of " + _cells.Count + " controls moved (" + _testEnd + ").";
        private bool ModeUnknown => string.IsNullOrEmpty(_session?.Mode) || _session.Mode == "Unknown";

        private void ShowTestButtons(Button main)
        {
            string text = Testing ? "Stop test" : _session?.Loaded == true ? "Start test" : "Test ground station";
            if (!Equals(_testButton.Content, text))
            { _testButton.Content = text; AutomationProperties.SetName(_testButton, text); }
            // After the last control, the answer of the operator is the end of the test.
            bool answer = main == _correct;
            _testButton.Visibility = answer ? Visibility.Collapsed : Visibility.Visible;
            _correct.Visibility = answer ? Visibility.Visible : Visibility.Collapsed;
            _wrongButton.Visibility = Testing && _cells.Count > 0 ? Visibility.Visible : Visibility.Collapsed;
            _testButton.IsEnabled = Testing || (!_busy && _session?.Armed != true && !Lost);
            ShowSteps(); PlaceSteps();
            // Another next step comes first, so the steps of the test would only take attention.
            _testSteps.Visibility = !Testing && _cells.Count == 0 && _writing == null && (main == _testButton || _session == null) ?
                Visibility.Visible : Visibility.Collapsed;
        }

        internal void ObserveTest()
        {
            if (!Testing || !Active) { return; }
            // Mission Planner can take the page off its window without hiding it.
            if (FindForm() == null) { StopTest("The test stopped because you left this page."); return; }
            if (NomadJoystickService.Test != _ground) { StopTest("The test started in another NOMAD window."); return; }
            if (_session?.Responding == false) { StopTest("The aircraft did not respond, so the test stopped."); return; }
            if (_session != null) { _transmitter?.Observe(_session.Channel, _session.ReportedMode, _session.Mode, DateTime.UtcNow); }
            foreach (var cell in _cells) { cell.Update(_transmitter?.Refused.Contains(cell.Item) == true); }
            // Two sticks can move together. The larger movement is the one that the operator wants.
            _lastMoved = _cells.Where(cell => cell.Travel > 0).OrderByDescending(cell => cell.Travel).FirstOrDefault() ?? _lastMoved;
            ShowCells();
            // These lines are for a person beside the propellers, so they stay in view until the test stops.
            var arm = ShownArmed ? null : _cells.FirstOrDefault(cell => cell.Arms && !cell.Done);
            _armNote.Show(StateLevel.Warning, _session == null ? "" : ((HasPropellers ? "Propellers must be off." : "") + (arm == null ? "" :
                " Arm switch (" + arm.Item.Name.ToLowerInvariant() + ") last: it arms the aircraft.")).Trim());
            _testNote.Show(StateLevel.Warning, string.Join(" ", new[] {
                _session != null && _transmitter == null ? "The transmitter is not in this test: NOMAD did not read the parameters." : "",
                _transmitter != null && ModeUnknown ? "The flight mode is not known, so NOMAD cannot check the mode buttons. Check the link." : "",
                _transmitter != null && _differences.Count > 0 ? Different + ". The test shows the present functions." : "" }
                .Where(text => text != "")));
            ShowState();
        }

        private double TestProgress() => _cells.Count == 0 ? 0 : _cells.Count(cell => cell.Done) / (double)_cells.Count;

        private (StateLevel Level, string Words, string Next, Button Main) TestState()
        {
            var left = _cells.Where(cell => !cell.Done).ToList();
            if (ShownArmed)
            {
                return (StateLevel.Critical, "AIRCRAFT ARMED. Keep\u00A0clear.", (ArmSwitch(false) is int channel ?
                    "On the ground, disarm with the arm switch (channel " + channel + ")." : "On the ground, disarm in Mission Planner.") +
                    (_cells.Any(cell => cell.Ground) ? "\nGround station controls can operate again." : ""), null);
            }
            if (_cells.Count == 0)
            {
                return (StateLevel.Warning, "There is no control to test",
                    "Connect the aircraft, or add ground station controls in Settings, on the Inputs tab.", null);
            }
            if (left.Count == 0)
            {
                return (StateLevel.Normal, "All " + _cells.Count + (_transmitter == null ? " ground station" : "") + " controls moved",
                    "Was each function and direction correct?" + (_transmitter != null ? "" : " The transmitter is not in this test."), _correct);
            }
            string count = left.Count + (left.Count == 1 ? " control left" : " controls left");
            var refused = left.Where(cell => cell.Refused).ToList();
            var transmitter = left.Where(cell => !cell.Ground && cell.Item.Problem).ToList();
            var joystick = left.Where(cell => cell.Ground && cell.Item.Problem).ToList();
            var steps = new List<string>();
            if (transmitter.Count > 0) { steps.Add("Check the transmitter: no signal from " + Few(transmitter) + "."); }
            if (joystick.Count > 0) { steps.Add("Connect the joystick for " + Few(joystick) + "."); }
            if (refused.Count > 0)
            {
                // The aircraft acts only on a change of the channel, so the same button needs a different one before it.
                steps.Add("The aircraft did not change its mode for " + Few(refused) + ". Press a different button, then try again.");
            }
            return steps.Count > 0 ? (StateLevel.Warning, count, string.Join(" ", steps), (Button)null) :
                (StateLevel.Working, count, left.Count > MostNames ? "Move each control through its full travel." :
                    "Move " + Few(left) + " through the full travel.", null);
        }

        private const int MostNames = 3;

        private static string Few(List<TestCell> cells) => cells.Count > MostNames ? cells.Count + " controls" :
            Names(cells.Select(cell => cell.Ground ? cell.Item.Name : char.ToLowerInvariant(cell.Item.Name[0]) + cell.Item.Name.Substring(1)).ToList());

        private bool IsSuspect(TestCell cell) => _wrong && cell == _lastMoved;

        // The state after "Not correct". The name is only the control that moved last, and the words say so.
        private (StateLevel Level, string Words, string Next, Button Main) WrongControl()
        {
            bool canFix = _differences.Any(item => item.CanFix);
            string words = "Do not fly: " + (_lastMoved == null ? "a control is not correct" : "check " + Few(new List<TestCell> { _lastMoved }));
            string setting = "For a wrong function, change the setting in Mission Planner. For a wrong direction, change the transmitter. ";
            string input = "Change a ground station control in Settings, on the Inputs tab. ";
            string change = _lastMoved == null ? (_testedTransmitter ? setting : "") + (_cells.Any(cell => cell.Ground) ? input : "") :
                _lastMoved.Ground ? "Change it in Settings, on the Inputs tab. " :
                _lastMoved.IsButton ? "Change its mode in Mission Planner, or the button in the transmitter. " : setting;
            return (StateLevel.Critical, words, (_lastMoved == null ? "" : "It moved last when you clicked Not correct. ") + (canFix ?
                OnGround(Different + ". Fix, then test again.", "fix the settings") : change + "Then test again."), canFix ? _fix : null);
        }

        // ---- The list of controls ----

        // Each control is in the group of its next step. The list changes only when a control goes to another group.
        private void ShowCells()
        {
            var order = _cells.OrderBy(cell => (int)Group(cell)).ToList();
            // The titles of the groups are different after the test.
            string shown = Testing + ":" + string.Join(",", order.Select(cell => _cells.IndexOf(cell) + ":" + Group(cell)));
            if (shown == _cellOrder) { return; }
            _cellOrder = shown;
            foreach (var panel in _testCells.Children.OfType<WrapPanel>()) { panel.Children.Clear(); }
            _testCells.Children.Clear();
            foreach (var group in order.GroupBy(Group))
            {
                _testCells.Children.Add(new TextBlock { Text = GroupTitle(group.Key) + (group.Key == TestGroup.Wrong ? "" : " (" + group.Count() + ")"),
                    FontSize = NOMADTheme.TEXT_HEADING, FontWeight = FontWeights.SemiBold,
                    Margin = new Thickness(0, _testCells.Children.Count == 0 ? 0 : NOMADTheme.SECTION_GAP, 0, NOMADTheme.GAP / 2) });
                _testCells.Children.Add(new Border { Height = 1, Background = WpfTheme.Outline });
                var panel = new WrapPanel { Margin = new Thickness(0, NOMADTheme.GAP / 2, -NOMADTheme.GROUP_GAP, 0) };
                foreach (var cell in group) { panel.Children.Add(cell.Root); }
                _testCells.Children.Add(panel);
            }
        }

        private TestGroup Group(TestCell cell) => IsSuspect(cell) ? TestGroup.Wrong : cell.Done ? TestGroup.Moved :
            cell.Item.Problem ? cell.Ground ? TestGroup.NoJoystick : TestGroup.NoSignal : cell.Refused ? TestGroup.Refused :
            !Testing ? TestGroup.NotMoved : cell.Arms ? TestGroup.Last : cell.Ground ? TestGroup.GroundStation : TestGroup.Transmitter;

        // After the test, a fault is an old result and not the present state.
        private string GroupTitle(TestGroup group)
        {
            switch (group)
            {
                case TestGroup.Wrong: return "Moved last when you clicked Not correct";
                case TestGroup.NoSignal: return Testing ? "No signal from the transmitter" : "Had no signal from the transmitter";
                case TestGroup.NoJoystick: return Testing ? "Joystick not found" : "The joystick was not found";
                case TestGroup.Refused: return "The aircraft did not change its mode";
                case TestGroup.Transmitter: return "Move on the transmitter";
                case TestGroup.GroundStation: return "Move on the ground station";
                case TestGroup.Last: return "Move last: it arms the aircraft";
                case TestGroup.NotMoved: return "Not moved";
                default: return "Moved";
            }
        }

        // One control: its mark, name and function at the left, its position at the right. The group title says what it needs,
        // so a control without a signal shows no other text for it.
        private sealed class TestCell
        {
            private readonly StateMark _mark = new StateMark(16) { Margin = new Thickness(0, 2, NOMADTheme.GAP, 0) };
            private readonly TextBlock _name, _function;
            private readonly TextBlock _state = new TextBlock { TextAlignment = TextAlignment.Right, MaxWidth = 130,
                TextTrimming = TextTrimming.WordEllipsis, Margin = new Thickness(NOMADTheme.GAP, 0, 0, 0) };
            private readonly TravelBar _bar;
            private readonly string _text;
            private double? _still;
            // A mode button is on or off, so it has no position.
            internal readonly bool IsButton;
            // How far the control moved, or 0. A small movement is only noise.
            internal double Travel { get; private set; }
            internal readonly ControlTestItem Item;
            internal readonly bool Ground, Arms;
            internal readonly FrameworkElement Root;
            // The pilot pressed this mode button, but the aircraft did not report its mode.
            internal bool Refused { get; private set; }
            internal bool Done => Item.Passed && !Item.Problem && !Refused;

            // "centered" is for a control that has its neutral position in the middle.
            internal TestCell(ControlTestItem item, bool ground, bool centered)
            {
                _bar = new TravelBar(centered);
                Item = item; Ground = ground; Arms = item.Function.EndsWith(TransmitterTest.ArmWarning);
                IsButton = !ground && item.Name.StartsWith("Mode button");
                _text = FunctionText(item.Function.Replace("\n" + TransmitterTest.ArmWarning, ""));
                // A long name ends with "…" after a full word, and the tooltip has all of it.
                _name = new TextBlock { Text = item.Name, FontWeight = FontWeights.SemiBold, TextTrimming = TextTrimming.WordEllipsis };
                _function = new TextBlock { TextWrapping = TextWrapping.Wrap, TextTrimming = TextTrimming.WordEllipsis,
                    MaxHeight = NOMADTheme.TEXT_BODY * 2.8 };
                var grid = new Grid { ToolTip = item.Name + "\n" + _text };
                grid.ColumnDefinitions.Add(new ColumnDefinition { Width = GridLength.Auto });
                grid.ColumnDefinitions.Add(new ColumnDefinition());
                grid.ColumnDefinitions.Add(new ColumnDefinition { Width = GridLength.Auto });
                grid.RowDefinitions.Add(new RowDefinition { Height = GridLength.Auto });
                grid.RowDefinitions.Add(new RowDefinition { Height = GridLength.Auto });
                Typography.SetNumeralAlignment(_state, FontNumeralAlignment.Tabular);
                Grid.SetColumn(_name, 1); Grid.SetColumn(_function, 1); Grid.SetRow(_function, 1);
                Grid.SetColumn(_state, 2); Grid.SetColumn(_bar, 2); Grid.SetRow(_bar, 1);
                foreach (var part in new UIElement[] { _mark, _name, _function, _state, _bar }) { grid.Children.Add(part); }
                Root = new Border { Child = grid, Padding = new Thickness(0, NOMADTheme.GAP / 2, NOMADTheme.GROUP_GAP, 2) };
            }

            // The name of an action is often the same as the word before it: "Winch · positive (Positive)". Two actions of one
            // control differ only in that word: "Winch · positive / negative · Servo 11".
            private static string FunctionText(string text)
            {
                text = Regex.Replace(text, @"(\w+) \(\1\)", "$1", RegexOptions.IgnoreCase);
                string[][] actions = text.Split('\n').Select(line => line.Split(new[] { " · " }, StringSplitOptions.None)).ToArray();
                if (actions.Length == 2 && actions[0].Length == actions[1].Length &&
                    actions[0].Where((word, index) => word != actions[1][index]).Count() == 1)
                {
                    text = string.Join(" · ", actions[0].Select((word, index) =>
                        word == actions[1][index] ? word : word + " / " + actions[1][index]));
                }
                return TableGrid.KeepLastWord(text);
            }

            internal void Update(bool refused)
            {
                Refused = refused;
                // A centered throttle is active for the aircraft, but the operator does not hold it.
                bool active = Item.Active && Item.State != "At center";
                _mark.Level = Item.Problem || Refused ? StateLevel.Warning : Item.Passed ? StateLevel.Normal :
                    active ? StateLevel.Working : StateLevel.Off;
                // "On now. Press a different button.": the state is at the right, and the step is after the function.
                string state = Item.Problem ? "" : Item.State == "Center" ? "At center" : Item.State;
                int step = state.IndexOf(". ", StringComparison.Ordinal);
                Show(step < 0 ? state : state.Substring(0, step), step < 0 ? "" : ". " + state.Substring(step + 2), !Item.Problem && !IsButton);
                if (!Item.Problem) { _bar.Show(Item.Position, Item.Low, Item.High); }
                SeeTravel();
            }

            // A press of one mode button releases a different one. Only the press is a movement.
            private void SeeTravel()
            {
                double? position = Item.Problem ? (double?)null : Item.Position;
                double travel = position - _still is double difference ? Math.Abs(difference) : 0;
                bool moved = travel >= 0.1;
                Travel = moved && (!IsButton || Item.Active) ? travel : 0;
                if (moved || position == null || _still == null) { _still = position; }
            }

            // After the test, the position is old: only the result stays.
            internal void Finish(bool suspect)
            {
                _mark.Level = suspect ? StateLevel.Critical : Done ? StateLevel.Normal : StateLevel.Off;
                Show("", "", false);
            }

            // Without a position, the function uses the full width.
            private void Show(string state, string step, bool bar)
            {
                _state.Text = state; _state.ToolTip = state == "" ? null : state; _function.Text = _text + step;
                AutomationProperties.SetName(_name, Item.Name + ": " + (Item.Problem ? Ground ? "joystick not found" : "no signal" :
                    Refused ? "the aircraft did not change its mode" : Item.Passed ? "moved" : "not moved"));
                _bar.Visibility = bar ? Visibility.Visible : Visibility.Collapsed;
                Grid.SetColumnSpan(_function, bar ? 1 : 2);
            }
        }

        // The position of a control, and the travel that it already had. A stick starts at its center.
        private sealed class TravelBar : FrameworkElement
        {
            private readonly bool _centered;
            private double _position, _lowest, _highest;

            internal TravelBar(bool centered)
            {
                _centered = centered; _position = _lowest = _highest = centered ? 0.5 : 0;
                Width = 72; Height = 8; HorizontalAlignment = HorizontalAlignment.Right; VerticalAlignment = VerticalAlignment.Center;
            }

            // The test can see an end between two updates of the screen, so "low" and "high" come from the test.
            internal void Show(double position, bool low, bool high)
            {
                double lowest = low ? 0 : Math.Min(_lowest, position), highest = high ? 1 : Math.Max(_highest, position);
                if (position == _position && lowest == _lowest && highest == _highest) { return; }
                _position = position; _lowest = lowest; _highest = highest; InvalidateVisual();
            }

            protected override void OnRender(DrawingContext context)
            {
                double start = _centered ? 0.5 : 0;
                Part(0, 1, WpfTheme.Outline);
                Part(_lowest, _highest, WpfTheme.SecondaryText);
                Part(Math.Min(start, _position), Math.Max(start, _position), WpfTheme.Info);
                if (_centered) { context.DrawRectangle(WpfTheme.Text, null, new Rect(ActualWidth / 2 - 1, 0, 2, ActualHeight)); }

                void Part(double from, double to, Brush brush) =>
                    context.DrawRectangle(brush, null, new Rect(from * ActualWidth, 0, (to - from) * ActualWidth, ActualHeight));
            }
        }
    }
}
