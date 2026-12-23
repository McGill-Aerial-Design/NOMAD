// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;

namespace NOMAD.MissionPlanner
{
    // Compares the connected aircraft with the team control mapping, corrects it, and tests every control before a flight.
    // One state line gives the state of the page: ShowState selects it. The test is in NOMADControlsView.Test.cs.
    // A "control" is a stick, a button or a switch. A "setting" is a value on the aircraft.
    public sealed partial class NOMADControlsView : NOMADViewBase, IUpdatableView
    {
        private readonly NOMADConfig _config;
        private readonly CancellationToken _shutdown;
        private ControlMappingSession _session;
        private long _sessionStart;
        private bool _busy;
        // What NOMAD reads from the aircraft now.
        private string _work;
        // The changes of the correction that runs now, and those that NOMAD sent. The last one that it sent is not confirmed.
        private List<ParameterChange> _writing, _sent;
        private readonly System.Windows.Forms.Timer _writeTimer = new System.Windows.Forms.Timer { Interval = 200 };
        // The changes of the last correction, and the reason when it stopped before its end.
        private List<ParameterChange> _changes = new List<ParameterChange>();
        private string _problem;
        // The last correction was an undo.
        private bool _undid;
        // A corrected setting can need a restart of the aircraft. A new start of the aircraft, or a new connection, ends this.
        private bool _restart;
        private DateTime? _started;
        private string _shown;
        private MappedAircraft? _aircraft;
        private List<ControlDifference> _differences = new List<ControlDifference>();
        // The values from before the corrections. They outlive the page, because Mission Planner closes it when the operator leaves.
        private static readonly Dictionary<string, float> Originals = new Dictionary<string, float>();
        private static long _originalsGeneration;
        // A setting that was sent, but the aircraft did not confirm it.
        private static string _unconfirmed;
        private readonly WpfPage _page = new WpfPage("Controls");
        private readonly TextBlock _status, _hint, _result;
        private readonly NoteLine _resultNote = new NoteLine();
        private readonly Button _fix, _undoButton;
        private readonly TableGrid _rows = new TableGrid(("Setting", 1.2), ("Now", 1.2), ("Standard", 1.3), ("What it means", 2.6));
        private readonly TableGrid _changeRows = new TableGrid(("Setting", 1.2), ("Now", 1.2), ("New value", 1.3), ("Result", 2.6));
        // A test answers here in place of the operator.
        internal Func<string, bool> Confirm { get; set; }

        internal NOMADControlsView(NOMADConfig config, CancellationToken shutdown)
        {
            _config = config; _shutdown = shutdown;
            _status = _page.State.Words; _hint = _page.State.Next; _result = _resultNote.Words;
            _status.Name = "ControlStatus";
            _fix = WpfUi.Action("Fix settings…", () => UiAsync.Run(this, FixAsync, "Fix settings"));
            _undoButton = WpfUi.Action("Undo…", () => UiAsync.Run(this, UndoAsync, "Undo settings"));
            _undoButton.ToolTip = "Write the previous values again.";
            _correct = WpfUi.Action("All correct", () => Answer(true));
            _wrongButton = WpfUi.Action("Not correct", () => Answer(false));
            _wrongButton.ToolTip = "Stop the test: a control has a wrong function or direction.";
            _page.Content.Children.Add(_changeRows); _page.Content.Children.Add(_rows);
            AddTest();
            // The result of a correction is above the notes of the test.
            _page.Notes.Children.Insert(0, _resultNote);
            foreach (var button in new[] { _fix, _undoButton, _correct, _wrongButton, _testButton }) { _page.State.Actions.Children.Add(button); }
            _writeTimer.Tick += (sender, args) => Guard.Try("Controls page", () => { ShowDifferences(); ShowState(); }, Guard.Notify);
            Controls.Add(WpfUi.Host(_page));
            UpdateData();
        }

        private bool Active => !IsDisposed && !_shutdown.IsCancellationRequested;

        public void UpdateData()
        {
            if (!Active || _busy) { return; }
            if (_session != null && !_session.IsCurrent)
            {
                // The results of a test that ended before are for the aircraft that is gone.
                if (Testing) { StopTest("The aircraft connection changed, so the test stopped."); } else { ClearTest(); }
                CloseSession(); ShowResult(null, ""); ClearChanges();
            }
            if (_session == null && OutputController.CaptureTarget(_config) != null)
            {
                // A test without an aircraft does not know if this one is armed.
                StopTest("An aircraft connected. Start the test again.");
                _session = new ControlMappingSession(_config); _sessionStart = Stopwatch.GetTimestamp();
            }
            // The clock of the aircraft can be some seconds late on a slow link.
            if (_restart && _started != null && _session?.Started > _started.Value.AddSeconds(5)) { ClearChanges(); ShowResult(null, ""); }
            _aircraft = _session?.Loaded == true ? ControlMapping.Identify(_session.Read) : null;
            _differences = _aircraft == null ? new List<ControlDifference>() : ControlMapping.Compare(_aircraft.Value, _session.Read);
            ShowDifferences();
            ShowState();
        }

        // ---- The state of the page ----

        // The aircraft is still selected, but it is silent. All values on the page are from before.
        // A new session needs some seconds for its first heartbeat.
        private bool Lost => _session?.Responding == false &&
            Stopwatch.GetTimestamp() - _sessionStart > FlightSample.FreshSeconds * Stopwatch.Frequency;
        private bool ShownArmed => _session?.Armed == true;

        private void ShowState()
        {
            ShowHeader();
            var (level, words, next, main) = Testing ? TestState() : PageState();
            _page.State.Show(level, words, next, Testing ? TestProgress() : (double?)null);
            ShowActions(main);
        }

        // The main screen calls this two times each second, because an arm state must be new.
        internal void ShowHeader() => _page.Header.Show(!Testing ? "Controls" : _session == null ? "Ground station test" : "Preflight test",
            string.Join(" · ", new[] { _aircraft?.ToString(), Testing && _session != null && !ModeUnknown ? _session.Mode : null }
                .Where(text => text != null)));

        // The first state that is true is the state of the page: work, a failed correction, the connection, the comparison.
        // "Main" is the button of the next step. It is null when the next step is outside of NOMAD.
        private (StateLevel Level, string Words, string Next, Button Main) PageState()
        {
            if (_writing != null)
            {
                return (StateLevel.Working, "Writing setting " + Math.Max(1, _sent.Count) + " of " + _writing.Count,
                    "Do not disconnect the aircraft.", null);
            }
            if (_work != null) { return (StateLevel.Working, _work, "Do not disconnect the aircraft.", null); }
            // A correction that changed nothing is less important than an aircraft that went silent.
            if (_problem != null && (SomeChanged || !Lost))
            {
                var again = _undid ? _undoButton : _fix;
                return SomeChanged ? (StateLevel.Critical, "The " + (_undid ? "undo" : "correction") + " stopped before its end",
                        "Do not fly. " + OnGround(_undid ? "Undo again, or fix the settings." : "Fix the settings again, or undo.",
                            "fix or undo the settings") + ManualNames(), again) :
                    (StateLevel.Warning, "NOMAD did not change the aircraft", _problem + " " + OnGround("Try again.", "try again"), again);
            }
            if (_wrong) { return WrongControl(); }
            if (_session == null && FlightSample.IsOpen(OutputController.CurrentConnection()))
            {
                return (StateLevel.Off, "NOMAD cannot check this aircraft", "Mission Planner uses this connection only to read. " +
                    "You can test only the ground station controls.", null);
            }
            if (_session == null)
            {
                return (StateLevel.Off, "No aircraft connected", "Connect the aircraft in Mission Planner. The check starts automatically. " +
                    "Without an aircraft, you can test only the ground station controls.", null);
            }
            if (Lost)
            {
                return (StateLevel.Warning, "The aircraft does not respond", ShownArmed ?
                    "Keep clear: it was armed. Check the link." : TestIncomplete ?
                    "Keep clear: it can be armed. Check the link, then start the test again." : "Check the link." +
                    (_differences.Count > 0 ? " The values below are the last ones that NOMAD read." : ""), null);
            }
            if (!_session.Loaded)
            {
                return (StateLevel.Working, "The settings are not checked yet", "Mission Planner loads the parameters first. " +
                    "If this does not end, refresh the parameters in Mission Planner.", null);
            }
            if (_aircraft == null) { return NoStandard(); }
            return _differences.Count > 0 ? DifferentSettings() : _restart ? Restart() : TestIncomplete ?
                (StateLevel.Warning, "The preflight test is not complete", Moved() + " " + (ShownArmed ? "Keep clear." :
                    OnGround("Start the test again.", "start the test")), _testButton) : TestComplete ?
                (StateLevel.Normal, "Test completed " + _testEnd, "You confirmed all " + _cells.Count + " controls, and the settings match the " +
                    "team standard." + GroundControlsWork(), (Button)null) :
                (StateLevel.Normal, "The settings match the team standard", OnGround("The controls are not tested yet. " +
                    "Start the preflight test.", "start the test"), _testButton);
        }

        private (StateLevel Level, string Words, string Next, Button Main) DifferentSettings()
        {
            int fixable = _differences.Count(item => item.CanFix);
            string manual = ManualNames() + (_restart ? " Then restart the aircraft." : "");
            return (StateLevel.Warning, Different, fixable == 0 ? manual.TrimStart() :
                OnGround("NOMAD can fix " + fixable + "." + manual, "fix these"), fixable == 0 ? null : _fix);
        }

        private (StateLevel Level, string Words, string Next, Button Main) Restart() => (StateLevel.Normal,
            _result.Text == "" ? "The settings match the team standard" : _result.Text.TrimEnd('.'), _started != null ?
            "Restart the aircraft. NOMAD sees the new start, and then the preflight test is next." :
            "Restart the aircraft and connect it again. NOMAD cannot see the new start on this link. Then do the preflight test.", null);

        // Why there is no comparison: the vehicle is of another kind, or its parameters do not show the kind.
        private (StateLevel Level, string Words, string Next, Button Main) NoStandard() => _session.OtherVehicle is string vehicle ?
            (StateLevel.Off, "The team has no standard for " + vehicle, "NOMAD compares only a Copter, QuadPlane or Plane. " +
                OnGround("Start the test to see what each control does.", "start the test"), _testButton) :
            (StateLevel.Warning, "Settings not checked: aircraft type not known", "Refresh the parameters in Mission Planner. " +
                "If this stays, compare the settings with the team guide.", null);

        // After a test, the ground station controls are live again. A switch that keeps its position does not have its function yet.
        private string GroundControlsWork()
        {
            if (!_cells.Any(cell => cell.Ground)) { return ""; }
            var switches = InputBinding.Parse(_config.Inputs).Where(input => input.Enabled && input.Source.StartsWith("AxisSwitch"))
                .Select(input => input.Name).ToList();
            return "\nThe ground station controls operate the payload now. Keep clear." + (switches.Count == 0 ? "" :
                " Move " + Names(switches) + " one time, so that the function agrees with the position.");
        }

        private string Different => _differences.Count == 1 ? "1 setting is different from the team standard" :
            _differences.Count + " settings are different from the team standard";

        // " Change channel 10 in Mission Planner.", or an empty text when NOMAD can fix all of them.
        private string ManualNames()
        {
            var names = _differences.Where(item => !item.CanFix).Select(item => char.ToLowerInvariant(item.What[0]) + item.What.Substring(1)).ToList();
            return names.Count == 0 ? "" : " Change " + (names.Count > 4 ? names.Count + " settings" : Names(names)) + " in Mission Planner.";
        }

        private static string Names(IReadOnlyList<string> names) => names.Count == 1 ? names[0] :
            string.Join(", ", names.Take(names.Count - 1)) + " and " + names[names.Count - 1];

        // The next step, or what the aircraft needs before it. An armed aircraft can be in the air, so this is not an instruction to
        // land or to disarm.
        private string OnGround(string next, string action) => _session == null || _session.CanApply ? next :
            Lost ? "Check the link first." : ShownArmed ? "You can " + action + " only on the ground and disarmed." :
            !_session.Responding ? "Waiting for the aircraft…" : next;

        private void ShowActions(Button main)
        {
            _fix.Visibility = _differences.Any(item => item.CanFix) && !Testing ? Visibility.Visible : Visibility.Collapsed;
            bool changed = UndoChanges().Count > 0 || (_unconfirmed != null && _session?.Generation == _originalsGeneration);
            _undoButton.Visibility = changed && !Testing ? Visibility.Visible : Visibility.Collapsed;
            // The state line or the table already has these results.
            _resultNote.Visibility = _result.Text == "" || _writing != null || (_problem != null && (SomeChanged || !Lost)) ||
                (_restart && !Lost && _aircraft != null && _differences.Count == 0) ? Visibility.Collapsed : Visibility.Visible;
            _fix.IsEnabled = _undoButton.IsEnabled = !_busy && _session?.CanApply == true;
            foreach (var button in new[] { _fix, _undoButton, _correct, _testButton }) { WpfUi.SetMain(button, button == main); }
            ShowTestButtons(main);
            // The first button starts at the edge of the text.
            double space = 0;
            foreach (Button button in _page.State.Actions.Children)
            {
                button.Margin = new Thickness(space, 0, 0, 0);
                if (button.Visibility == Visibility.Visible) { space = NOMADTheme.GAP; }
            }
        }

        private void ShowResult(StateLevel? level, string text) => _resultNote.Show(level, text);

        // ---- The comparison ----

        private void ShowDifferences()
        {
            // After an undo, a restored setting can be different from the standard again. Then it is in the comparison only.
            var changes = Testing ? new List<ParameterChange>() : _writing ?? (_problem != null && SomeChanged ? _changes : _restart ?
                _changes.Where(change => _differences.All(item => item.Name != change.Name)).ToList() : new List<ParameterChange>());
            var shown = Testing || _writing != null ? new List<ControlDifference>() :
                _differences.Where(item => changes.All(change => change.Name != item.Name)).ToList();
            string key = string.Join("|", changes.Select(change => change.Name + Outcome(change).Words + _session?.Read(change.Name))
                .Concat(shown.Select(item => item.Name + item.Found + ">" + item.Expected)));
            _changeRows.Visibility = changes.Count == 0 ? Visibility.Collapsed : Visibility.Visible;
            _rows.Visibility = shown.Count == 0 ? Visibility.Collapsed : Visibility.Visible;
            _rows.Margin = new Thickness(0, changes.Count == 0 ? 0 : NOMADTheme.SECTION_GAP, 0, 0);
            if (key == _shown || _session == null) { return; }
            _shown = key;
            _changeRows.Clear(); _rows.Clear();
            if (changes.Count > 0) { _changeRows.AddGroup(Heading(null, Counts(changes), _writing == null ? _problem ?? "" : "")); }
            foreach (var change in changes)
            {
                var (level, words) = Outcome(change);
                _changeRows.AddRow(change.Name, level, ControlMapping.Title(change.Name),
                    words == NotKnown ? NotKnown : _session.Describe(change.Name, _session.Read(change.Name)),
                    _session.Describe(change.Name, change.After), words);
            }
            var fixable = shown.Where(item => item.CanFix).ToList();
            var manual = shown.Where(item => !item.CanFix).ToList();
            AddGroup(fixable, null, "NOMAD can fix " + (fixable.Count == 1 ? "this" : "these " + fixable.Count));
            AddGroup(manual, StateLevel.Warning, "You must change " + (manual.Count == 1 ? "this" : "these " + manual.Count) + " in Mission Planner");
        }

        private const string Changed = "Changed", NotChanged = "Not changed", NotKnown = "Not known", Writing = "Writing", Waiting = "Waiting";

        // What the correction did to one setting. NOMAD does not guess when it has no new answer from the aircraft.
        private (StateLevel Level, string Words) Outcome(ParameterChange change)
        {
            if (_writing != null)
            {
                // NOMAD sends the next setting only after the aircraft confirmed the one before it.
                int place = _writing.IndexOf(change), last = _sent.Count - 1;
                return place < last ? (StateLevel.Normal, Changed) : place == last ? (StateLevel.Working, Writing) : (StateLevel.Off, Waiting);
            }
            double? now = change.Name == _unconfirmed || _session?.Loaded != true ? null : _session.Read(change.Name);
            return now == change.After ? (StateLevel.Normal, Changed) :
                now == change.Before ? (StateLevel.Off, NotChanged) : (StateLevel.Warning, NotKnown);
        }

        // One count for all of them: "1 changed, 1 not known, 2 not changed".
        private string Counts(List<ParameterChange> changes) => string.Join(", ", new[] { Changed, Writing, NotKnown, NotChanged, Waiting }
            .Select(words => (Count: changes.Count(change => Outcome(change).Words == words), Words: words.ToLowerInvariant()))
            .Where(item => item.Count > 0).Select(item => item.Count + " " + item.Words));

        private bool SomeChanged => _changes.Any(change => Outcome(change).Words != NotChanged);
        private void ClearChanges() { _problem = null; _restart = false; _started = null; _changes = new List<ParameterChange>(); }

        private void AddGroup(List<ControlDifference> items, StateLevel? level, string title)
        {
            if (items.Count == 0) { return; }
            var heading = Heading(level, title);
            heading.Margin = new Thickness(0, _rows.Children.Count == 0 ? 0 : NOMADTheme.SECTION_GAP, 0, NOMADTheme.GAP);
            _rows.AddGroup(heading);
            foreach (var item in items)
            { _rows.AddRow(item.Name, null, item.What, _session.Describe(item.Name, item.Found), StandardText(item), Meaning(item)); }
        }

        private static StackPanel Heading(StateLevel? level, string title, string note = "")
        {
            var heading = new NoteLine(); heading.Show(level, title);
            heading.Words.FontSize = NOMADTheme.TEXT_HEADING; heading.Words.FontWeight = FontWeights.SemiBold;
            var panel = new StackPanel { Margin = new Thickness(0, 0, 0, NOMADTheme.GAP) };
            panel.Children.Add(heading);
            if (note != "") { panel.Children.Add(new TextBlock { Text = note, TextWrapping = TextWrapping.Wrap }); }
            return panel;
        }

        // The words of the standard, and the number that NOMAD writes.
        private static string StandardText(ControlDifference item) =>
            item.Expected == null || item.ExpectedText.EndsWith(" " + item.Expected) ? item.ExpectedText :
                item.ExpectedText + " (" + item.Expected + ")";

        private string Meaning(ControlDifference item) =>
            item.Found == null ? "The aircraft does not have this setting." :
            item.Why != "" ? item.Why.Replace(ControlMapping.FoundFunction, _session.Describe(item.Name, item.Found)) :
            item.Name == "FLTMODE_CH" ? "The aircraft reads the mode buttons on a different channel." :
            item.Name.StartsWith("FLTMODE") ? "This button does not select " + item.ExpectedText + "." :
            item.Name.StartsWith("RCMAP_") ? "The aircraft reads this stick on a different channel." :
            item.Found == 0 ? "This channel does nothing now." : "This channel has a different function.";

        // ---- Corrections ----

        internal Task FixAsync()
        {
            // New functions first, so a function that moves is never missing from the aircraft.
            var fixable = _differences.Where(item => item.CanFix).ToList();
            var changes = fixable.OrderBy(item => item.Expected == 0 ? 1 : 0)
                .Select(item => new ParameterChange { Name = item.Name, Before = (float)item.Found, After = (float)item.Expected }).ToList();
            return WriteAsync(changes, "Fix", fixable.ToDictionary(item => item.Name, item => item.Why), "Fixed and verified {0}.");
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
                Originals.Clear(); ClearChanges();
                ShowResult(StateLevel.Normal, "Nothing to undo. The aircraft has its previous values.");
                ShowState();
                return;
            }
            await WriteAsync(changes, "Undo", new Dictionary<string, string>(), "Restored and verified {0}.");
        }

        // Reads a setting that was sent without an answer, so Undo knows if the aircraft has it.
        private async Task<bool> ConfirmLastWriteAsync()
        {
            if (_unconfirmed == null) { return true; }
            if (!Active || _busy || _session?.CanApply != true) { return false; }
            _busy = true; _work = "Reading " + ControlMapping.Title(_unconfirmed).ToLowerInvariant() + "…"; ShowState();
            try { await _session.RefreshAsync(_unconfirmed); _unconfirmed = null; return Active; }
            catch (Exception error)
            {
                Log.Warn("Control mapping read failed: " + error.Message);
                if (Active) { ShowResult(StateLevel.Critical, "The aircraft did not answer, so NOMAD did not undo. Check the link, then try again."); }
                return false;
            }
            finally { _busy = false; _work = null; if (Active) { UpdateData(); } }
        }

        // "action" is Fix or Undo. "why" has a remark for some of the settings.
        private ControlChangeDialog Question(List<ParameterChange> changes, string action, IDictionary<string, string> why)
        {
            string count = action + " " + changes.Count + (changes.Count == 1 ? " setting" : " settings");
            return new ControlChangeDialog(count + " on " + _session.TargetDescription + "?", count,
                "The transmitter must use the same channels. After this, restart the aircraft.",
                changes.Select(change => (ControlMapping.Title(change.Name), _session.Describe(change.Name, change.Before),
                    _session.Describe(change.Name, change.After), why.TryGetValue(change.Name, out string remark) ? remark : "")).ToList());
        }

        private bool Ask(List<ParameterChange> changes, string action, IDictionary<string, string> why)
        {
            using (var dialog = Question(changes, action, why))
            { return Confirm?.Invoke(dialog.Summary) ?? dialog.ShowDialog(this) == System.Windows.Forms.DialogResult.OK; }
        }

        private async Task WriteAsync(List<ParameterChange> changes, string action, IDictionary<string, string> why, string success)
        {
            if (!Active || _busy || changes.Count == 0 || _session?.CanApply != true) { return; }
            var session = _session; var sent = new List<ParameterChange>();
            StopTest("");
            _busy = true; ShowState();
            try
            {
                if (!Ask(changes, action, why) || !Active) { return; }
                // The results of the last test are for the settings from before this change.
                ClearTest(); ShowResult(null, ""); ClearChanges();
                var started = session.Started;
                _sent = sent; _writing = changes; ShowDifferences(); ShowState(); _writeTimer.Start();
                string problem = await session.WriteAsync(changes, () => Active, sent);
                if (_originalsGeneration != session.Generation)
                { Originals.Clear(); _unconfirmed = null; _originalsGeneration = session.Generation; }
                foreach (var change in sent.Where(change => !Originals.ContainsKey(change.Name)))
                { Originals.Add(change.Name, change.Before); }
                if (problem != null) { _unconfirmed = sent.LastOrDefault()?.Name ?? _unconfirmed; await ReadAgainAsync(session); }
                else if (action == "Undo") { Originals.Clear(); } // The next Fix starts from the values at that time.
                string result = problem ?? string.Format(success, sent.Count == 1 ? "1 setting" : sent.Count + " settings");
                // The operator can be on a different page now.
                if (!Active || FindForm() == null || !Visible)
                {
                    NotificationService.Shared?.AddNotification(problem == null ? NotificationSeverity.Info : NotificationSeverity.Warning,
                        NotificationCategory.System, "Controls", problem == null ? result + " Restart the aircraft." : result);
                }
                EndWriting();
                if (!Active) { return; }
                _problem = problem; _undid = action == "Undo"; _changes = changes; _restart = problem == null; _started = started;
                ShowResult(problem == null ? StateLevel.Normal : SomeChanged ? StateLevel.Critical : StateLevel.Warning, result);
                // A new session starts with a new comparison.
                if (problem != null) { CloseSession(); }
            }
            finally { EndWriting(); _busy = false; if (Active) { UpdateData(); } }
        }

        private void EndWriting() { _writeTimer.Stop(); _writing = _sent = null; }

        // One more read after a stop, so the page can say what the aircraft has now. Without an answer, it says "Not known".
        private async Task ReadAgainAsync(ControlMappingSession session)
        {
            if (_unconfirmed == null || !Active) { return; }
            try { await session.RefreshAsync(_unconfirmed); _unconfirmed = null; }
            catch (Exception error) { Log.Warn("Control mapping read after a stop failed: " + error.Message); }
        }

        private void CloseSession() { _session?.Dispose(); _session = null; }

        protected override void Dispose(bool disposing)
        {
            if (disposing) { StopTest(""); _testTimer.Dispose(); _writeTimer.Dispose(); CloseSession(); }
            base.Dispose(disposing);
        }
    }
}
