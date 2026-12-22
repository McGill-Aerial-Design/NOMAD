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
        // The values from before the corrections. They outlive the page, because Mission Planner closes it when the operator leaves.
        private static readonly Dictionary<string, float> Originals = new Dictionary<string, float>();
        private static long _originalsGeneration;
        // A setting that was sent, but the aircraft did not confirm it.
        private static string _unconfirmed;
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
            { StopTest("The aircraft connection changed, so the test stopped."); CloseSession(); _result.Text = ""; }
            if (_session == null && OutputController.CaptureTarget(_config) != null)
            {
                // A test without an aircraft does not know if this one is armed.
                StopTest("An aircraft connected. Start the test again.");
                _session = new ControlMappingSession(_config);
            }
            var aircraft = _session?.Loaded == true ? ControlMapping.Identify(_session.Read) : null;
            if (aircraft == null)
            {
                _differences.Clear();
                if (_session == null)
                { ShowNone("No aircraft connected", "Connect the aircraft in Mission Planner. The check starts automatically."); }
                else if (_session.Loaded)
                { ShowNone("This aircraft has no standard", "The standard is for a Copter, QuadPlane or Plane."); }
                else
                {
                    ShowNone("Reading the aircraft…", "Mission Planner loads the parameters first. " +
                        "If this does not end, refresh the parameters in Mission Planner.");
                }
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

        private string AircraftText(MappedAircraft aircraft) => _session.TargetDescription + " · " + aircraft +
            (_session.CanApply || _differences.Count == 0 ? "" : !_session.Responding ? " · Waiting for the aircraft…" :
            " · Disarm the aircraft to fix the controls.");

        private void ShowNone(string status, string hint) => Show(status, hint, WpfTheme.SecondaryText);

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
            bool unconfirmed = _unconfirmed != null && _session?.Generation == _originalsGeneration;
            _undoButton.Visibility = UndoChanges().Count > 0 || unconfirmed ? Visibility.Visible : Visibility.Collapsed;
            _fix.IsEnabled = _undoButton.IsEnabled = !_busy && _session?.CanApply == true;
        }

        internal Task FixAsync()
        {
            // New functions first, so a function that moves is never missing from the aircraft.
            var changes = _differences.Where(item => item.CanFix).OrderBy(item => item.Expected == 0 ? 1 : 0)
                .Select(item => new ParameterChange { Name = item.Name, Before = (float)item.Found, After = (float)item.Expected }).ToList();
            string list = string.Join("\n", _differences.Where(item => item.CanFix).Select(item =>
                "• " + item.What + ": " + _session.Describe(item.Name, item.Found) + " → " + item.ExpectedText +
                (item.Why == "" ? "" : ". " + item.Why)));
            return WriteAsync(changes, "Remove the propellers first.\n\nNOMAD changes these settings on " + _session?.TargetDescription +
                ":\n\n" + list + "\n\nThe transmitter must use the same channels.", "Fixed and verified {0}. Restart the aircraft, then test " +
                "the controls below.");
        }

        private List<ParameterChange> UndoChanges() => _session?.Loaded != true || _session.Generation != _originalsGeneration ?
            new List<ParameterChange>() : Originals.Where(item => _session.Read(item.Key) is double now && now != item.Value)
                .OrderBy(item => item.Value == 0 ? 1 : 0)
                .Select(item => new ParameterChange { Name = item.Key, Before = (float)_session.Read(item.Key), After = item.Value }).ToList();

        internal async Task UndoAsync()
        {
            if (!await ConfirmLastWriteAsync()) { return; }
            var changes = UndoChanges();
            if (changes.Count == 0)
            {
                Originals.Clear();
                _result.Text = "Nothing to undo. The aircraft has its previous values."; _result.Foreground = WpfTheme.Text;
                return;
            }
            await WriteAsync(changes, "Remove the propellers first.\n\nNOMAD writes the previous settings to " + _session?.TargetDescription +
                ":\n\n" + string.Join("\n", changes.Select(change => "• " + change.Name + ": " + _session.Describe(change.Name, change.Before) + " → " +
                _session.Describe(change.Name, change.After))), "Restored and verified {0}. Restart the aircraft.", undo: true);
        }

        // Reads a setting that was sent without an answer, so Undo knows if the aircraft has it.
        private async Task<bool> ConfirmLastWriteAsync()
        {
            if (_unconfirmed == null) { return true; }
            if (!Active || _busy || _session?.CanApply != true) { return false; }
            _busy = true; ShowActions();
            try { await _session.RefreshAsync(_unconfirmed); _unconfirmed = null; return Active; }
            catch (Exception error)
            {
                if (Active) { _result.Text = "The aircraft did not answer. Try again. " + error.Message; _result.Foreground = WpfTheme.Error; }
                return false;
            }
            finally { _busy = false; if (Active) { UpdateData(); } }
        }

        private async Task WriteAsync(List<ParameterChange> changes, string question, string success, bool undo = false)
        {
            if (!Active || _busy || changes.Count == 0 || _session?.CanApply != true) { return; }
            var session = _session; var sent = new List<ParameterChange>();
            StopTest("");
            _busy = true; ShowActions();
            try
            {
                if (!Confirm(question) || !Active) { return; }
                _result.Text = "Writing " + changes.Count + " settings…"; _result.Foreground = WpfTheme.Text;
                string problem = await session.WriteAsync(changes, () => Active, sent);
                if (_originalsGeneration != session.Generation)
                { Originals.Clear(); _unconfirmed = null; _originalsGeneration = session.Generation; }
                foreach (var change in sent.Where(change => !Originals.ContainsKey(change.Name)))
                { Originals.Add(change.Name, change.Before); }
                if (problem != null) { _unconfirmed = sent.LastOrDefault()?.Name ?? _unconfirmed; }
                else if (undo) { Originals.Clear(); } // The next Fix starts from the values at that time.
                string result = problem ?? string.Format(success, sent.Count == 1 ? "1 setting" : sent.Count + " settings");
                // The operator can be on a different page now.
                if (!Active || FindForm() == null || !Visible)
                {
                    NotificationService.Shared?.AddNotification(problem == null ? NotificationSeverity.Info : NotificationSeverity.Warning,
                        NotificationCategory.System, "Controls", result);
                }
                if (!Active) { return; }
                _result.Text = result;
                _result.Foreground = problem == null ? WpfTheme.Success : WpfTheme.Error;
                // A new session starts with a new comparison.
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
