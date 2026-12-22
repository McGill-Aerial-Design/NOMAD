// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;
using Newtonsoft.Json.Linq;
using Thickness = System.Windows.Thickness;
using Wpf = System.Windows.Controls;

namespace NOMAD.MissionPlanner
{
    // Compares the aircraft of this computer with the team repository, then loads or saves one of them.
    [global::MissionPlanner.Utilities.PreventTheming]
    internal sealed class TeamAircraftForm : NOMADForm
    {
        private const string SaveName = "Save to team";
        private readonly CancellationTokenSource _closing = new CancellationTokenSource();
        private readonly NOMADProfiles _local;
        private readonly TeamSettings _settings;
        private readonly TeamRepository _repository;
        private readonly string _parameters;
        private readonly Wpf.ComboBox _aircraft;
        private readonly Wpf.TextBlock _saved, _status;
        private readonly Wpf.TextBox _differences, _reason;
        private readonly Wpf.CheckBox _replace, _withParameters;
        private readonly Wpf.Button _load, _save;
        private List<TeamProfile> _team;
        private bool _busy;

        // Set if the operator loaded an aircraft. It is a draft: the settings window must save it.
        internal NOMADConfig Loaded { get; private set; }
        internal List<string> Notes { get; } = new List<string>();
        internal string LoadedVersion { get; private set; }
        // The aircraft that the operator saved to the team.
        internal List<NOMADConfig> SavedToTeam { get; } = new List<NOMADConfig>();
        // Stops a save with its reason, for example because the aircraft armed while this window is open.
        internal Action BeforeSave { get; set; } = () => { };

        // `parameters` is null if no complete, disarmed aircraft is connected.
        internal TeamAircraftForm(NOMADProfiles local, TeamSettings settings, TeamRepository repository,
            string parameters, string connected)
        {
            _local = local; _settings = settings; _repository = repository; _parameters = parameters;
            Text = "Team aircraft"; ClientSize = new Size(760, 640); MinimumSize = new Size(640, 560);
            StartPosition = FormStartPosition.CenterParent;
            var root = new Wpf.DockPanel { Margin = new Thickness(12) };
            var top = new Wpf.StackPanel();
            top.Children.Add(WpfUi.Text("Aircraft"));
            _aircraft = new Wpf.ComboBox(); SetName(_aircraft, "Aircraft"); top.Children.Add(_aircraft);
            _saved = WpfUi.Text(""); top.Children.Add(_saved);
            Wpf.DockPanel.SetDock(top, Wpf.Dock.Top); root.Children.Add(top);

            var bottom = new Wpf.StackPanel();
            bottom.Children.Add(WpfUi.Text("Reason for your change (the team can read it)"));
            _reason = new Wpf.TextBox { MaxLength = 200 }; SetName(_reason, "Reason"); bottom.Children.Add(_reason);
            _withParameters = new Wpf.CheckBox
            {
                Content = parameters == null ?
                    "Also save the aircraft parameters (connect the aircraft, disarmed, first)"
                    : "Also save the parameters of the connected aircraft (" + connected + ")",
                IsEnabled = parameters != null,
            };
            _replace = new Wpf.CheckBox { Content = "Replace the changes that the team saved after my version" };
            bottom.Children.Add(_withParameters); bottom.Children.Add(_replace);
            _status = WpfUi.Text("Reading the team repository…"); bottom.Children.Add(_status);
            _load = WpfUi.Action("Load from team", LoadSelected);
            _save = WpfUi.Action(SaveName, SaveSelected);
            var close = WpfUi.Action("Close", Close); close.IsCancel = true;
            var buttons = new Wpf.WrapPanel();
            buttons.Children.Add(_load); buttons.Children.Add(_save); buttons.Children.Add(close);
            bottom.Children.Add(buttons);
            Wpf.DockPanel.SetDock(bottom, Wpf.Dock.Bottom); root.Children.Add(bottom);

            _differences = new Wpf.TextBox
            {
                IsReadOnly = true, AcceptsReturn = true, TextWrapping = System.Windows.TextWrapping.Wrap,
                VerticalScrollBarVisibility = Wpf.ScrollBarVisibility.Auto,
                    VerticalContentAlignment = System.Windows.VerticalAlignment.Top,
            };
            SetName(_differences, "Differences"); root.Children.Add(_differences);
            root.PreviewKeyDown += (sender, args) =>
                { if (args.Key == System.Windows.Input.Key.Escape) { Close(); args.Handled = true; } };
            Controls.Add(WpfUi.Host(root));
            // One confirmation is for one aircraft, and the parameters are from one aircraft.
            _aircraft.SelectionChanged += (sender, args) =>
                { _replace.IsChecked = _withParameters.IsChecked = false; ShowSelected(); };
            _replace.Click += (sender, args) => ShowSelected();
            ShowSelected();
            Shown += async (sender, args) => await RunAsync("Read of the team aircraft", "", async () =>
            {
                var team = await TeamProfiles.ListAsync(_repository, _closing.Token);
                if (!_closing.IsCancellationRequested) { ShowTeam(team); }
            });
            FormClosed += (sender, args) => _closing.Cancel();
        }

        private static void SetName(System.Windows.DependencyObject element, string name) =>
            System.Windows.Automation.AutomationProperties.SetName(element, name);

        internal void ShowTeam(List<TeamProfile> team)
        {
            _team = team;
            string selected = _aircraft.SelectedItem as string ?? _local.Selected.Name;
            _aircraft.Items.Clear();
            foreach (string name in _local.Aircraft.Select(item => item.Name)
                .Concat(team.Select(item => item.AircraftName))
                .Distinct(StringComparer.OrdinalIgnoreCase)
                .OrderBy(name => name, StringComparer.CurrentCultureIgnoreCase))
            { _aircraft.Items.Add(name); }
            _aircraft.SelectedItem = selected;
            _replace.IsChecked = false;
            _status.Text = "";
            ShowSelected();
        }

        private NOMADConfig Local => _local.Aircraft.FirstOrDefault(item => Same(item.Name))?.Config;
        private TeamProfile Team => _team?.FirstOrDefault(item => Same(item.AircraftName));
        private bool Same(string name) => string.Equals(name, _aircraft.SelectedItem as string,
            StringComparison.OrdinalIgnoreCase);

        private void ShowSelected()
        {
            var local = Local; var team = Team;
            bool newer = local != null && team != null && _settings.SyncedVersion(team.AircraftName) != team.Version;
            _saved.Text = _team == null ? "" : DescribeVersion(team, newer);
            _replace.Visibility = newer ? System.Windows.Visibility.Visible : System.Windows.Visibility.Collapsed;
            _load.IsEnabled = !_busy && team != null && team.Problem == null;
            _save.IsEnabled = !_busy && _team != null && local != null && (!newer || _replace.IsChecked == true);
            Guard.Try("Comparison with the team", () =>
            {
                var lines = local == null || team?.Profile == null ? new List<string>()
                    : TeamProfiles.Differences(team.Profile, TeamProfiles.Share(local).Profile);
                _differences.Text = _team == null ? "" : local == null ?
                    "This aircraft is only in the team repository." :
                    team == null ? "This aircraft is only on this computer." : team.Problem ??
                    (lines.Count == 0 ? "The profiles are the same." :
                        "Team → this computer\n\n" + string.Join("\n", lines)) +
                    DescribeParameters(team);
            }, (name, error) =>
            { _differences.Text = ErrorText.WithoutFolders(error.Message); _save.IsEnabled = false; });
        }

        private static string DescribeVersion(TeamProfile team, bool newer)
        {
            if (team == null) { return "The team repository does not have this aircraft."; }
            if (team.Problem != null)
            { return team.Problem + " To replace the file, save this aircraft from a computer that has it."; }
            return "Team version: " + team.SavedAt + ", " + (team.SavedBy == "" ? "name not set" : team.SavedBy) +
                ". Reason: " + team.Reason +
                (newer ? "\nThis computer does not have the newest team version. Read the differences before you save."
                    : "");
        }

        private string DescribeParameters(TeamProfile team)
        {
            if (_parameters == null || team.Parameters == null) { return ""; }
            var lines = TeamParameters.Differences(team.Parameters, _parameters);
            return "\n\n" + (lines.Count == 0 ? "The parameters are the same."
                : "Parameters: team → connected aircraft\n\n" + string.Join("\n", lines));
        }

        private void LoadSelected()
        {
            var team = Team;
            Guard.Try("Load from team", () =>
            {
                Notes.Clear();
                Loaded = TeamProfiles.ForThisComputer(team, Local, Notes);
                LoadedVersion = team.Version;
                DialogResult = DialogResult.OK;
            }, (name, error) => _status.Text = "The team profile was not loaded: " +
                ErrorText.WithoutFolders(error.Message));
        }

        private Task SaveSelected() => RunAsync(SaveName, "Saving…", async () =>
        {
            var local = Local; string seen = Team?.Version, reason = _reason.Text;
            string parameters = _withParameters.IsChecked == true ? _parameters : null;
            BeforeSave();
            TeamProfile saved;
            try { saved = await TeamProfiles.SaveAsync(_repository, local, seen, reason, parameters, _closing.Token); }
            catch (TeamVersionException)
            {
                var team = await TeamProfiles.ListAsync(_repository, _closing.Token);
                if (!_closing.IsCancellationRequested) { ShowTeam(team); }
                throw;
            }
            _settings.SetSynced(local.AircraftName, saved.Version);
            SavedToTeam.Add(local);
            if (_closing.IsCancellationRequested) { return; }
            ShowTeam(_team.Where(item => !Same(item.AircraftName)).Concat(new[] { saved }).ToList());
            _reason.Text = ""; _status.Text = saved.Version == seen ? "The team repository already has this version." :
                "Saved to the team repository.";
        });

        private void SetBusy(bool busy)
        {
            _busy = busy;
            _aircraft.IsEnabled = _reason.IsEnabled = _replace.IsEnabled = !busy;
            _withParameters.IsEnabled = !busy && _parameters != null;
            ShowSelected();
        }

        private async Task RunAsync(string name, string message, Func<Task> work)
        {
            if (message != "") { _status.Text = message; }
            SetBusy(true);
            string error = null;
            await Guard.TryAsync(name, async () =>
            {
                try { await work(); }
                catch (OperationCanceledException) when (_closing.IsCancellationRequested) { ReportClosed(name); }
            }, (_, failure) =>
            {
                if (_closing.IsCancellationRequested) { Guard.NotifyClick(name, failure); }
                error = ErrorText.WithoutFolders(failure.Message);
            });
            if (_closing.IsCancellationRequested) { return; }
            SetBusy(false);
            if (error != null) { _status.Text = error; }
        }

        // The team can have the profile or not, so the operator must look again.
        private static void ReportClosed(string name)
        {
            Log.Info(name + ": the window closed before the end.");
            if (name != SaveName) { return; }
            NotificationService.Shared?.ShowFailure(name, "Save to team stopped",
                "The window closed before the save was complete. Open Team aircraft to see the team version.");
        }
    }
}
