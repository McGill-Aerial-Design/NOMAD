// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using MessageBox = System.Windows.Forms.MessageBox;

namespace NOMAD.MissionPlanner
{
    // Compares the connected aircraft with the team control mapping, corrects it, and tests every control before a flight.
    public sealed partial class NOMADControlsView : NOMADViewBase, IUpdatableView
    {
        private readonly NOMADConfig _config;
        private readonly CancellationToken _shutdown;
        private ControlMappingSession _session;
        private bool _busy;
        private string _shown;
        private List<ControlDifference> _differences = new List<ControlDifference>();
        private List<ParameterChange> _undo = new List<ParameterChange>();
        private long _undoGeneration;
        private readonly TextBlock _status, _hint, _result;
        private readonly Button _fix, _undoButton;
        private readonly Grid _rows;
        internal Func<string, bool> Confirm { get; set; }

        internal NOMADControlsView(NOMADConfig config, CancellationToken shutdown)
        {
            _config = config; _shutdown = shutdown;
            Confirm = text => MessageBox.Show(this, text, "Fix the controls", System.Windows.Forms.MessageBoxButtons.OKCancel,
                System.Windows.Forms.MessageBoxIcon.Warning, System.Windows.Forms.MessageBoxDefaultButton.Button2) ==
                System.Windows.Forms.DialogResult.OK;
            var page = new StackPanel();
            page.Children.Add(WpfUi.Section("Controls"));
            _status = WpfUi.Text(""); _status.Name = "ControlStatus"; _status.FontSize = 18; _status.FontWeight = FontWeights.SemiBold;
            page.Children.Add(_status);
            _hint = WpfUi.Text(""); _hint.Foreground = WpfTheme.SecondaryText; page.Children.Add(_hint);
            _rows = new Grid { Margin = new Thickness(0, 0, 0, NOMADTheme.GAP) };
            foreach (double width in new[] { 1.2, 1.2, 1.2, 2 })
            { _rows.ColumnDefinitions.Add(new ColumnDefinition { Width = new GridLength(width, GridUnitType.Star) }); }
            page.Children.Add(_rows);
            _fix = WpfUi.Action("Fix controls…", () => UiAsync.Run(this, FixAsync, "Fix controls"));
            _undoButton = WpfUi.Action("Undo", () => UiAsync.Run(this, UndoAsync, "Undo controls"));
            _undoButton.ToolTip = "Write the previous values again.";
            var actions = new WrapPanel(); actions.Children.Add(_fix); actions.Children.Add(_undoButton);
            page.Children.Add(actions);
            _result = WpfUi.Text(""); page.Children.Add(_result);
            AddTest(page);
            Controls.Add(WpfUi.Host(new ScrollViewer { Content = page, VerticalScrollBarVisibility = ScrollBarVisibility.Auto,
                HorizontalScrollBarVisibility = ScrollBarVisibility.Disabled }));
            UpdateData();
        }

        private bool Active => !IsDisposed && !_shutdown.IsCancellationRequested;

        public void UpdateData()
        {
            if (!Active || _busy) { return; }
            if (_session != null && !_session.IsCurrent)
            { StopTest("The aircraft connection changed, so the test stopped."); CloseSession(); }
            if (_session == null && OutputController.CaptureTarget(_config) != null) { _session = new ControlMappingSession(_config); }
            var aircraft = _session?.Loaded == true ? ControlMapping.Identify(_session.Read) : null;
            if (aircraft == null)
            {
                _differences.Clear();
                Show(_session == null ? "No aircraft connected" : _session.Loaded ? "This aircraft has no standard" : "Reading the aircraft…",
                    _session == null ? "Connect the aircraft in Mission Planner. The check starts automatically." :
                    _session.Loaded ? "The standard is for a Copter, QuadPlane or Plane." : "Mission Planner loads the parameters first.",
                    WpfTheme.SecondaryText);
            }
            else
            {
                _differences = ControlMapping.Compare(aircraft.Value, _session.Read);
                int count = _differences.Count;
                Show(count == 0 ? "✓ The controls match the team standard" : count == 1 ? "1 control is different from the team standard" :
                    count + " controls are different from the team standard", AircraftText(aircraft.Value),
                    count == 0 ? WpfTheme.Success : WpfTheme.Warning);
            }
            ShowTest();
            ShowActions();
        }

        private string AircraftText(MappedAircraft aircraft) => _session.TargetDescription + " · " + aircraft + (_session.CanApply ||
            _differences.Count == 0 ? "" : " · Disarm the aircraft to fix the controls.");

        private void Show(string status, string hint, System.Windows.Media.Brush color)
        {
            _status.Text = status; _status.Foreground = color; _hint.Text = hint;
            string shown = string.Join("|", _differences.Select(item => item.Name + item.Found + ">" + item.Expected));
            if (shown == _shown) { return; }
            _shown = shown;
            _rows.Children.Clear(); _rows.RowDefinitions.Clear();
            if (_differences.Count == 0) { return; }
            AddRow(WpfTheme.SecondaryText, null, "Control", "Now", "Standard", "");
            foreach (var item in _differences)
            {
                AddRow(item.CanFix ? WpfTheme.Text : WpfTheme.Warning, item.Name, item.What, _session.Describe(item.Name, item.Found),
                    item.ExpectedText, item.CanFix ? item.Why : (item.Why + " NOMAD cannot fix this one.").Trim());
            }
        }

        private void AddRow(System.Windows.Media.Brush color, string parameter, params string[] cells)
        {
            _rows.RowDefinitions.Add(new RowDefinition { Height = GridLength.Auto });
            for (int column = 0; column < cells.Length; column++)
            {
                var text = WpfUi.Text(cells[column]);
                text.Foreground = color; text.ToolTip = parameter; text.Margin = new Thickness(0, 0, 12, 6);
                Grid.SetRow(text, _rows.RowDefinitions.Count - 1); Grid.SetColumn(text, column);
                _rows.Children.Add(text);
            }
        }

        private void ShowActions()
        {
            _fix.Visibility = _differences.Any(item => item.CanFix) ? Visibility.Visible : Visibility.Collapsed;
            _undoButton.Visibility = _undo.Count > 0 && _session?.Generation == _undoGeneration ? Visibility.Visible : Visibility.Collapsed;
            _fix.IsEnabled = _undoButton.IsEnabled = !_busy && _session?.CanApply == true;
        }

        internal Task FixAsync()
        {
            // New functions first, so a function that moves is never missing from the aircraft.
            var changes = _differences.Where(item => item.CanFix).OrderBy(item => item.Expected == 0 ? 1 : 0)
                .Select(item => new ParameterChange { Name = item.Name, Before = (float)item.Found, After = (float)item.Expected }).ToList();
            string list = string.Join("\n", _differences.Where(item => item.CanFix).Select(item =>
                "• " + item.What + ": " + _session.Describe(item.Name, item.Found) + " → " + item.ExpectedText));
            return WriteAsync(changes, "Remove the propellers first.\n\nNOMAD changes these settings on " + _session?.TargetDescription +
                ":\n\n" + list + "\n\nThe transmitter must use the same channels.", "Fixed and verified {0}. Restart the aircraft, then test " +
                "the controls below.");
        }

        internal Task UndoAsync() => WriteAsync(_undo.AsEnumerable().Reverse().Select(change => change.Reversed).ToList(),
            "Remove the propellers first.\n\nNOMAD writes the " + _undo.Count + " previous settings to " + _session?.TargetDescription + ".",
            "Restored and verified {0}. Restart the aircraft.");

        private async Task WriteAsync(List<ParameterChange> changes, string question, string success)
        {
            if (!Active || _busy || changes.Count == 0 || _session?.CanApply != true) { return; }
            var session = _session; var done = new List<ParameterChange>();
            StopTest("");
            _busy = true; ShowActions();
            try
            {
                if (!Confirm(question) || !Active) { return; }
                _result.Text = "Writing " + changes.Count + " settings…"; _result.Foreground = WpfTheme.Text;
                string problem = await session.WriteAsync(changes, () => Active, done);
                if (!Active) { return; }
                _undo = done; _undoGeneration = session.Generation;
                _result.Text = problem ?? string.Format(success, done.Count == 1 ? "1 setting" : done.Count + " settings");
                _result.Foreground = problem == null ? WpfTheme.Success : WpfTheme.Error;
                // A stopped write needs a new session, which compares the aircraft again.
                if (problem != null) { CloseSession(); }
            }
            finally { _busy = false; if (Active) { UpdateData(); } }
        }

        private void CloseSession() { _session?.Dispose(); _session = null; }

        protected override void Dispose(bool disposing)
        {
            if (disposing) { StopTest(""); _testTimer.Dispose(); CloseSession(); }
            base.Dispose(disposing);
        }
    }
}
