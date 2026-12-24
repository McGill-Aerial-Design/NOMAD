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
        // A corrected setting can need a restart of the aircraft. A new start of the aircraft, or a new connection, ends this. It
        // outlives the page, as the values below.
        private static bool _restart;
        private static double? _started;
        private string _shown;
        private MappedAircraft? _aircraft;
        private List<ControlDifference> _differences = new List<ControlDifference>();
        // The values from before the corrections. They outlive the page, because Mission Planner closes it when the operator leaves.
        private static readonly Dictionary<string, float> Originals = new Dictionary<string, float>();
        // The connection of these values and of the restart. A change of the NOMAD settings keeps it.
        private static long _corrected;
        // A setting that was sent, but the aircraft did not confirm it.
        private static string _unconfirmed;
        private readonly WpfPage _page = new WpfPage("Controls");
        private readonly TextBlock _status, _hint, _result;
        private readonly NoteLine _resultNote = new NoteLine();
        private readonly NoteLine _safetyNote = new NoteLine();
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
            _wrongButton = WpfUi.Action("Report wrong control", () => Answer(false));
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
            if (NeedsRestart && _session.Started > _started + 5) { ClearChanges(); EndRestart(); ShowResult(null, ""); }
            ForgetOldTest();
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
            double? progress = Testing ? TestProgress() : words == NotChecked && _session.Progress.All > 0 ?
                _session.Progress.Read / (double)_session.Progress.All : (double?)null;
            _page.State.Show(level, ForVehicle(words), ForVehicle(next), progress, Testing);
            ShowActions(main);
            // This line is for a person beside the propellers, so it stays in view.
            _safetyNote.Show(StateLevel.Warning, ForVehicle(Safety()));
        }

        // The main screen calls this two times each second, because an arm state must be new. An old flight mode does not show.
        internal void ShowHeader() => _page.Header.Show(!Testing ? "Controls" : _session == null ? "Ground station test" : "Preflight test",
            string.Join(" · ", new[] { _aircraft?.ToString() ?? VehicleName, _session != null && !Lost && !ModeUnknown ? _session.Mode : null }
                .Where(text => text != null)));

        // "a rover" is "Rover" in the header.
        private string VehicleName
        {
            get
            {
                string kind = _session?.OtherVehicle?.Split(new[] { ' ' }, 2)[1];
                return kind == null ? null : char.ToUpperInvariant(kind[0]) + kind.Substring(1);
            }
        }

        // A rover or a boat is not an aircraft.
        private string ForVehicle(string text) => _session?.OtherVehicle == null ? text :
            text.Replace("aircraft", "vehicle").Replace("AIRCRAFT", "VEHICLE");

        private const string NotChecked = "The settings are not checked yet";

        // The first state that is true is the state of the page: work, a failed correction, the connection, the comparison.
        // "Main" is the button of the next step. It is null when the next step is outside of NOMAD.
        // "Next" has at most two lines in a small window: a count is there, and the names are in the list.
        private (StateLevel Level, string Words, string Next, Button Main) PageState()
        {
            if (_writing != null)
            {
                return (StateLevel.Working, "Writing setting " + Math.Max(1, _sent.Count) + " of " + _writing.Count,
                    "Do not disconnect the aircraft.", null);
            }
            if (_work != null) { return (StateLevel.Working, _work, "Do not disconnect the aircraft.", null); }
            // A correction that changed nothing is less important than an aircraft that went silent.
            if (_problem != null && (SomeChanged || !Lost)) { return Stopped(); }
            if (_wrong) { return WrongControl(); }
            if (_session == null && FlightSample.IsOpen(OutputController.CurrentConnection()))
            {
                return (StateLevel.Off, "NOMAD cannot check this aircraft",
                    "Mission Planner uses this connection only to read. You can test only the ground station.", null);
            }
            if (_session == null)
            {
                return (StateLevel.Off, "No aircraft connected", "Connect it in Mission Planner. You can test only the ground station now.", null);
            }
            if (Lost)
            {
                bool danger = ShownArmed || TestIncomplete;
                return (danger ? StateLevel.Critical : StateLevel.Warning, "The aircraft does not respond", ShownArmed ?
                    "Keep clear: the aircraft was armed. Check the link." : TestIncomplete ?
                    "Keep clear: the aircraft can be armed. Check the link, then start the test again." : "Check the link." +
                    (_differences.Count > 0 ? " The values below are the last ones that NOMAD read." : ""), null);
            }
            if (!_session.Loaded)
            {
                var (read, all) = _session.Progress;
                return (StateLevel.Working, NotChecked, (all > 0 ? "Mission Planner read " + read + " of " + all + " settings." :
                    "Mission Planner reads the settings first.") + " If this stops, refresh the parameters there.", null);
            }
            if (Unconfirmed != null)
            {
                return (StateLevel.Critical, "NOMAD does not know all settings of the aircraft", "Do not fly or test. The aircraft did not confirm " +
                    LowerFirst(ControlMapping.Title(Unconfirmed)) + ". " + OnGround("Undo reads it again.", "undo"), _undoButton);
            }
            if (ShownArmed) { return Armed(); }
            if (_aircraft == null) { return NoStandard(); }
            return _differences.Count > 0 ? DifferentSettings() : NeedsRestart ? Restart() : TestIncomplete ? NotComplete() :
                TestComplete ? Complete() : (StateLevel.Off, "The settings match the team standard", OnGround("The controls are not tested yet. " +
                    "Start the preflight test.", "start the test"), _testButton);
        }

        // The page gives the facts. The purpose is first in "Land and disarm to …", so it is not an instruction to land now.
        private (StateLevel Level, string Words, string Next, Button Main) Armed()
        {
            const string words = "The aircraft is armed";
            string down = HasPropellers ? "Land and disarm" : "Disarm";
            return NeedsRestart ? (StateLevel.Warning, words, Done + " To use them, " + char.ToLowerInvariant(down[0]) + down.Substring(1) +
                    ", then restart the aircraft.", null) :
                _differences.Count > 0 ? (StateLevel.Warning, words, Different + ". " + down + " to fix " +
                    (_differences.Count == 1 ? "it" : "them") + " or to test.", null) :
                TestIncomplete ? (StateLevel.Warning, words, "Keep clear. The preflight test is not complete. " + down + " to test again.", null) :
                TestComplete ? (StateLevel.Normal, words, "The preflight test is complete (" + _testEnd + ").", null) :
                (StateLevel.Off, words, (_aircraft == null ? "" : "The settings match the team standard. ") + down + " to test the controls.",
                    (Button)null);
        }

        // A correction or an undo that did not finish: how much it did, why it stopped, and what that means.
        private (StateLevel Level, string Words, string Next, Button Main) Stopped()
        {
            string done = _undid ? "undone" : "fixed", again = _undid ? "Undo again, or fix the settings." : "Fix again, or undo.";
            var main = _undid ? _undoButton : _fix;
            int changed = _changes.Count(change => Outcome(change).Words == Changed), all = _changes.Count;
            if (!SomeChanged)
            { return (StateLevel.Warning, "NOMAD did not change the aircraft", _problem + " " + OnGround("Try again.", "try again") +
                    (NeedsRestart ? " Restart it before the test: it does not use the earlier changes yet." : ""), main); }
            if (changed == all)
            {
                return (StateLevel.Warning, (all == 1 ? "The setting is " : "All " + all + " settings are ") + done + " now",
                    "The aircraft gave its last answer late. Restart it and connect it again, then do the preflight test.", null);
            }
            string cause = _unconfirmed == null ? "" : "No answer from the aircraft for " + LowerFirst(ControlMapping.Title(_unconfirmed)) + ". ";
            return (StateLevel.Critical, changed == 0 ? "NOMAD does not know if the setting is " + done :
                "Only " + changed + " of " + all + " settings " + (changed == 1 ? "was " : "were ") + done,
                "Do not fly or test. " + cause + ArmChannelsNow() + OnGround(again, "fix or undo the settings"), main);
        }

        // An arm switch that is on a different channel surprises the pilot, so the state line says where it is.
        private string ArmChannelsNow()
        {
            bool Arms(double value) => value == 153 || value == 154 || value == 165;
            var arming = _changes.Where(change => change.Name.EndsWith("_OPTION") && (Arms(change.Before) || Arms(change.After))).ToList();
            if (arming.Count == 0) { return ""; }
            if (_session?.Loaded != true || arming.Any(change => change.Name == _unconfirmed))
            { return "NOMAD does not know which channel arms the aircraft. "; }
            var channels = Enumerable.Range(1, 16).Where(channel => Arms(_session.Read("RC" + channel + "_OPTION") ?? 0))
                .Select(channel => channel.ToString()).ToList();
            return channels.Count == 0 ? "No channel arms the aircraft now. " : channels.Count == 1 ?
                "Channel " + channels[0] + " arms the aircraft now. " : "Channels " + Names(channels) + " arm the aircraft now. ";
        }

        private (StateLevel Level, string Words, string Next, Button Main) DifferentSettings()
        {
            int fixable = _differences.Count(item => item.CanFix);
            string manual = ManualNames();
            // The new settings need the restart. Without this line, the operator would fly with the old ones.
            if (NeedsRestart)
            {
                return (StateLevel.Warning, Different, Done + manual.TrimEnd('.') +
                    (manual == "" ? " Fix the others, then restart the aircraft." : ", then restart the aircraft."), fixable == 0 ? null : _fix);
            }
            return (StateLevel.Warning, Different, fixable == 0 ? manual.TrimStart() :
                OnGround("NOMAD can fix " + fixable + "." + manual, "fix these"), fixable == 0 ? null : _fix);
        }

        private (StateLevel Level, string Words, string Next, Button Main) Restart() => (StateLevel.Warning, "Restart the aircraft",
            Done + (_started != null ? " Start the test after the restart." :
                " NOMAD cannot see the restart on this link: connect again before the test."), null);

        // Why there is no comparison: the vehicle is of another kind, or its parameters do not show the kind.
        private (StateLevel Level, string Words, string Next, Button Main) NoStandard() => _session.OtherVehicle is string vehicle ?
            (StateLevel.Off, "The team has no standard for " + vehicle, "NOMAD compares only a Copter, QuadPlane or Plane. " +
                OnGround("Start the test to see what each control does.", "start the test"), _testButton) :
            (StateLevel.Warning, "Settings not checked: aircraft type not known", "Refresh the parameters in Mission Planner. " +
                "If this stays, compare the settings with the team guide.", null);

        // A page that opened after the correction does not have its result.
        private string Done => _result.Text != "" ? _result.Text : "NOMAD changed settings of this aircraft.";

        private string Different => _differences.Count == 1 ? "1 setting is different from the team standard" :
            _differences.Count + " settings are different from the team standard";

        // " Change channel 10 in Mission Planner.", or an empty text when NOMAD can fix all of them.
        private string ManualNames()
        {
            var names = _differences.Where(item => !item.CanFix).Select(item => LowerFirst(item.What)).ToList();
            return names.Count == 0 ? "" : " Change " + (names.Count > 4 ? names.Count + " settings" : Names(names)) + " in Mission Planner.";
        }

        // "Channel 9" in a sentence is "channel 9", but "RTL landing" stays.
        private static string LowerFirst(string text) =>
            text.Length > 1 && char.IsUpper(text[1]) ? text : char.ToLowerInvariant(text[0]) + text.Substring(1);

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
            bool changed = UndoChanges().Count > 0 || Unconfirmed != null;
            _undoButton.Visibility = changed && !Testing ? Visibility.Visible : Visibility.Collapsed;
            // The state line or the table already has these results.
            _resultNote.Visibility = _result.Text == "" || _writing != null || (_problem != null && (SomeChanged || !Lost)) ||
                (NeedsRestart && !Lost && _aircraft != null && Unconfirmed == null) ? Visibility.Collapsed : Visibility.Visible;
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
            var changes = Testing ? new List<ParameterChange>() : _writing ?? (_problem != null && SomeChanged ? _changes : NeedsRestart ?
                _changes.Where(change => _differences.All(item => item.Name != change.Name)).ToList() : new List<ParameterChange>());
            // A setting that the operator must change stays in view, also while NOMAD writes the others.
            var shown = Testing ? new List<ControlDifference>() : _differences.Where(item => (_writing == null || !item.CanFix) &&
                changes.All(change => change.Name != item.Name)).ToList();
            bool done = _writing == null && _problem == null;
            string key = done + string.Join("|", changes.Select(change => change.Name + Outcome(change).Words + _session?.Read(change.Name))
                .Concat(shown.Select(item => item.Name + item.Found + ">" + item.Expected)));
            _changeRows.Visibility = changes.Count == 0 ? Visibility.Collapsed : Visibility.Visible;
            _rows.Visibility = shown.Count == 0 ? Visibility.Collapsed : Visibility.Visible;
            _rows.Margin = new Thickness(0, changes.Count == 0 ? 0 : NOMADTheme.SECTION_GAP, 0, 0);
            if (key == _shown || _session == null) { return; }
            _shown = key;
            _changeRows.Clear(); _rows.Clear();
            _changeRows.SetTitles("Setting", done ? "Before" : "Now", done ? "Now" : "New value", "Result");
            // The state line has the cause when the aircraft did not answer.
            if (changes.Count > 0) { _changeRows.AddGroup(Heading(null, Counts(changes), _writing == null && _unconfirmed == null ? _problem ?? "" : "")); }
            foreach (var change in changes)
            {
                var (level, words) = Outcome(change);
                string now = words == NotKnown ? NotKnown : _session.Describe(change.Name, _session.Read(change.Name));
                // After a stop, a check mark would look like a good result.
                _changeRows.AddResult(change.Name, _problem != null && level == StateLevel.Normal ? (StateLevel?)null : level,
                    ControlMapping.Title(change.Name), done ? _session.Describe(change.Name, change.Before) : now,
                    done ? now : _session.Describe(change.Name, change.After), words);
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
        private void ClearChanges() { _problem = null; _changes = new List<ParameterChange>(); }
        private static void EndRestart() { _restart = false; _started = null; }
        // The setting that the aircraft on this connection did not confirm.
        private string Unconfirmed => Corrected ? _unconfirmed : null;
        private bool NeedsRestart => Corrected && _restart;
        private bool Corrected => _session?.Connection == _corrected;

        private void AddGroup(List<ControlDifference> items, StateLevel? level, string title)
        {
            if (items.Count == 0) { return; }
            var heading = Heading(level, title);
            heading.Margin = new Thickness(0, _rows.Children.Count == 0 ? 0 : NOMADTheme.SECTION_GAP, 0, NOMADTheme.GAP);
            _rows.AddGroup(heading);
            foreach (var item in items)
            { _rows.AddRow(item.Name, item.What, _session.Describe(item.Name, item.Found), StandardText(item), Meaning(item)); }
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

        internal async Task FixAsync()
        {
            if (!await ConfirmLastWriteAsync()) { return; }
            // New functions first, so a function that moves is never missing from the aircraft.
            var fixable = _differences.Where(item => item.CanFix).ToList();
            var changes = fixable.OrderBy(item => item.Expected == 0 ? 1 : 0)
                .Select(item => new ParameterChange { Name = item.Name, Before = (float)item.Found, After = (float)item.Expected }).ToList();
            await WriteAsync(changes, "Fix");
        }

        private List<ParameterChange> UndoChanges() => _session?.Loaded != true || !Corrected ?
            new List<ParameterChange>() : Originals.Where(item => _session.Read(item.Key) is double now && now != item.Value)
                .OrderBy(item => item.Value == 0 ? 1 : 0)
                .Select(item => new ParameterChange { Name = item.Key, Before = (float)_session.Read(item.Key), After = item.Value }).ToList();

        internal async Task UndoAsync()
        {
            if (!await ConfirmLastWriteAsync()) { return; }
            var changes = UndoChanges();
            if (changes.Count == 0)
            {
                // The aircraft can still use the values of an earlier start, so a restart stays necessary.
                Originals.Clear(); ClearChanges();
                ShowResult(StateLevel.Normal, "Nothing to undo. The aircraft has its previous values.");
                ShowState();
                return;
            }
            await WriteAsync(changes, "Undo");
        }

        // Reads a setting that was sent without an answer, so Undo and Fix know if the aircraft has it.
        private async Task<bool> ConfirmLastWriteAsync()
        {
            if (Unconfirmed == null) { return true; }
            if (!Active || _busy || _session?.CanApply != true) { return false; }
            _busy = true; _work = "Reading " + ControlMapping.Title(_unconfirmed).ToLowerInvariant() + "…"; ShowState();
            try { await _session.RefreshAsync(_unconfirmed); _unconfirmed = null; return Active; }
            catch (Exception error)
            {
                Log.Warn("Control mapping read failed: " + error.Message);
                if (Active) { ShowResult(StateLevel.Critical, "The aircraft did not answer, so NOMAD changed nothing. Check the link, then try again."); }
                return false;
            }
            finally { _busy = false; _work = null; if (Active) { UpdateData(); } }
        }

        // "action" is Fix or Undo.
        private ControlChangeDialog Question(List<ParameterChange> changes, string action)
        {
            string count = action + " " + changes.Count + (changes.Count == 1 ? " setting" : " settings");
            string Means(ParameterChange change) => action == "Undo" ? "The value from before the fix." :
                Meaning(_differences.First(item => item.Name == change.Name));
            return new ControlChangeDialog(count + " on " + _session.SystemText + " · " + (_aircraft?.ToString() ?? "aircraft") + "?",
                "Profile: " + _session.ProfileName, count,
                "The transmitter must use the same channels. After this, restart the aircraft.",
                changes.Select(change => (ControlMapping.Title(change.Name), _session.Describe(change.Name, change.Before),
                    _session.Describe(change.Name, change.After), Means(change))).ToList());
        }

        private bool Ask(List<ParameterChange> changes, string action)
        {
            using (var dialog = Question(changes, action))
            { return Confirm?.Invoke(dialog.Summary) ?? dialog.ShowDialog(this) == System.Windows.Forms.DialogResult.OK; }
        }

        private async Task WriteAsync(List<ParameterChange> changes, string action)
        {
            if (!Active || _busy || changes.Count == 0 || _session?.CanApply != true) { return; }
            var session = _session; var sent = new List<ParameterChange>();
            StopTest("");
            _busy = true; ShowState();
            try
            {
                if (!Ask(changes, action) || !Active) { return; }
                // The results of the last test are for the settings from before this change.
                ClearTest(); ShowResult(null, ""); ClearChanges();
                var started = session.Started;
                _sent = sent; _writing = changes; ShowDifferences(); ShowState(); _writeTimer.Start();
                string problem = await session.WriteAsync(changes, () => Active, sent);
                if (session.Connection > _corrected)
                { Originals.Clear(); _unconfirmed = null; EndRestart(); _corrected = session.Connection; }
                // A late result of an earlier connection must not change the values of the present one.
                if (session.Connection == _corrected)
                {
                    foreach (var change in sent.Where(change => !Originals.ContainsKey(change.Name)))
                    { Originals.Add(change.Name, change.Before); }
                    if (problem != null) { _unconfirmed = sent.LastOrDefault()?.Name ?? _unconfirmed; await ReadAgainAsync(session); }
                }
                if (session.Connection == _corrected)
                {
                    if (sent.Any(change => change.Name == _unconfirmed || session.Read(change.Name) != change.Before))
                    { _restart = true; _started = started; }
                    if (problem == null && action == "Undo") { Originals.Clear(); } // The next Fix starts from the values at that time.
                }
                string result = problem ?? (sent.Count == 1 ? "1 setting is " : sent.Count + " settings are ") +
                    (action == "Undo" ? "restored" : "fixed") + " and verified.";
                // The operator can be on a different page now.
                if (!Active || FindForm() == null || !Visible)
                {
                    NotificationService.Shared?.AddNotification(problem == null ? NotificationSeverity.Info : NotificationSeverity.Warning,
                        NotificationCategory.System, "Controls", problem == null ? result + " Restart the aircraft." : result);
                }
                EndWriting();
                if (!Active) { return; }
                _problem = problem; _undid = action == "Undo"; _changes = changes;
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
