// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;
using TextBox = System.Windows.Controls.TextBox;
using ComboBox = System.Windows.Controls.ComboBox;
using CheckBox = System.Windows.Controls.CheckBox;
using Label = System.Windows.Controls.TextBlock;
using Button = System.Windows.Controls.Button;

namespace NOMAD.MissionPlanner
{
    [global::MissionPlanner.Utilities.PreventTheming]
    internal sealed class NOMADSimulationView : NOMADViewBase, IUpdatableView
    {
        private readonly SimulationSession _session;
        private readonly CancellationToken _shutdown;
        private readonly bool _detectOnOpen;
        private readonly TextBox _tools = new TextBox { Name = "SimulationTools" },
            _workspace = new TextBox { Name = "SimulationWorkspace" }, _world = new TextBox { Name = "SimulationWorld" },
            _python = new TextBox { Name = "SimulationPython" };
        private readonly ComboBox _distribution = new ComboBox { Name = "SimulationDistribution", IsEditable = true };
        private readonly ComboBox _scenarios = new ComboBox { Name = "SimulationScenario" };
        private readonly CheckBox _visible = new CheckBox { Content = "Show Gazebo" },
            _autoConnect = new CheckBox { Content = "Connect automatically" };
        private readonly TextBox _minutes = new TextBox { Width = 70 };
        private readonly Label _status = WpfUi.Text("");
        private readonly TextBox _url = new TextBox { IsReadOnly = true };
        private readonly Panel _previewPanel = new Panel { Dock = DockStyle.Fill, BackColor = Color.Black };
        private Button _start, _connect, _stop, _logs, _browseTools, _loadScenario, _loadWorld, _detect;
        private EmbeddedVideoPlayer _preview;
        private System.Windows.Forms.Integration.ElementHost _previewHost;
        private string _previewUrl, _actionError, _settingsProblem, _scenarioProblem;
        private bool _opened;
        // The work that comes before a start, and null when the page is ready.
        private string _wait = "Reading the saved settings…";
        private string _toolsRead; // The folder of the scenarios in the list.
        private readonly Func<VideoInputProfile> _videoInput;

        internal NOMADSimulationView(SimulationSession session, CancellationToken shutdown, bool detectOnOpen = true,
            Func<VideoInputProfile> videoInput = null)
        {
            _session = session; _shutdown = shutdown; _detectOnOpen = detectOnOpen; _videoInput = videoInput;
            ForeColor = NOMADTheme.TEXT_PRIMARY;
            var layout = new System.Windows.Controls.StackPanel { Margin = new System.Windows.Thickness(0, 0, 0, 8) };
            _browseTools = WpfUi.Action("Browse…", BrowseTools);
            _loadScenario = AsyncButton("Load scenario…", LoadScenario);
            _loadWorld = WpfUi.Action("Load world…", LoadWorld);
            layout.Children.Add(Row("Simulation tools folder", _tools, _browseTools));
            _detect = AsyncButton("Detect setup", DetectSetup);
            layout.Children.Add(Row("WSL distribution", _distribution, _detect));
            layout.Children.Add(Row("Python in WSL", _python, null));
            layout.Children.Add(Row("Simulator folder in WSL", _workspace, null));
            layout.Children.Add(Row("Scenario", _scenarios, _loadScenario));
            layout.Children.Add(Row("World override (optional)", _world, _loadWorld));
            var options = new System.Windows.Controls.WrapPanel();
            foreach (var element in new System.Windows.UIElement[] { _visible, _autoConnect, WpfUi.Text("Minutes:"), _minutes })
            { options.Children.Add(element); }
            layout.Children.Add(options);
            var actions = new System.Windows.Controls.WrapPanel();
            _start = AsyncButton("Start", Start);
            _connect = AsyncButton("Connect", () => _session.ConnectAsync());
            _stop = AsyncButton("Stop simulation", () => _session.StopAsync());
            _logs = WpfUi.Action("Open logs", () => { var path = _session?.Status.Directory;
                if (!string.IsNullOrEmpty(path)) { Process.Start(new ProcessStartInfo(path) { UseShellExecute = true }); } });
            foreach (var action in new[] { _start, _connect, _stop, _logs }) { actions.Children.Add(action); }
            layout.Children.Add(actions);
            layout.Children.Add(_status);
            layout.Children.Add(Row("Video URL", _url, WpfUi.Action("Copy video URL", () =>
            { if (_url.Text.Length > 0) { Clipboard.SetText(_url.Text); } })));
            Controls.Add(_previewPanel);
            var header = WpfUi.Host(new System.Windows.Controls.ScrollViewer
            { Content = layout, MaxHeight = 500, VerticalScrollBarVisibility = System.Windows.Controls.ScrollBarVisibility.Auto });
            header.Dock = DockStyle.Top; header.AutoSize = true;
            Controls.Add(header);
            _tools.LostKeyboardFocus += (sender, args) =>
            { if (_wait == null && _tools.Text != _toolsRead) { ReadScenarios(); } };
            if (_session != null) { _session.Changed += OnChanged; }
            UpdateData();
        }

        protected override void OnHandleCreated(EventArgs e)
        {
            base.OnHandleCreated(e);
            if (_opened) { return; }
            _opened = true;
            UiAsync.Run(this, ReadSaved, "Read of the simulation settings");
        }

        // The disk can block for seconds, so the pool reads it, and the controls are off in that time. "show" gets the cause of
        // a failure, or null. The controls come back in each case.
        private async Task Read(string wait, Action work, Action<string> show)
        {
            _wait = wait; UpdateData();
            string failure = null;
            await Guard.TryAsync("Simulation page", () => Task.Run(work), (name, error) => failure = "The page: " + error.Message);
            // The continuation can resume off the UI thread; WPF controls must only be touched on it.
            UiAsync.RunSync(this, () =>
            {
                _wait = null;
                try { show(failure); }
                finally { UpdateData(); }
            }, "Simulation page");
        }

        private Task ReadSaved()
        {
            var preferences = new SimulationPreferences();
            var scenarios = new ScenarioList();
            string problem = null;
            return Read("Reading the saved settings…", () =>
            {
                Guard.Try("Read of the simulation settings", () => preferences = SimulationPreferences.Load(), (name, error) =>
                    problem = "The saved simulation settings cannot be read, and Start replaces them: " + error.Message);
                if (string.IsNullOrEmpty(preferences.ToolsDirectory)) { preferences.ToolsDirectory = FindTools(); }
                scenarios = FindScenarios(preferences.ToolsDirectory, preferences.ScenarioPath);
            }, failure =>
            {
                _settingsProblem = problem ?? failure;
                ShowSaved(preferences, scenarios);
            });
        }

        private static string FindTools()
        {
            var directory = new DirectoryInfo(Path.GetDirectoryName(typeof(NOMADSimulationView).Assembly.Location));
            for (int i = 0; directory != null && i < 8; i++, directory = directory.Parent)
            {
                string candidate = Path.Combine(directory.FullName, "scripts", "simulation");
                if (File.Exists(Path.Combine(candidate, "interactive.py"))) { return candidate; }
            }
            return "";
        }

        private void ShowSaved(SimulationPreferences preferences, ScenarioList scenarios)
        {
            _tools.Text = preferences.ToolsDirectory; _toolsRead = _tools.Text; _distribution.Text = preferences.Distribution;
            _workspace.Text = preferences.Workspace; _world.Text = preferences.WorldPath;
            _python.Text = preferences.PythonExecutable;
            _visible.IsChecked = preferences.Visible; _autoConnect.IsChecked = preferences.AutoConnect;
            _minutes.Text = Math.Max(1, Math.Min(1440, preferences.DurationMinutes)).ToString();
            ShowScenarios(scenarios);
            if (_detectOnOpen && _session != null) { UiAsync.Run(this, DetectSetup, "Simulation setup detection"); }
        }

        private async Task DetectSetup()
        {
            if (_wait != null || IsDisposed || _session?.Status.Active == true || _shutdown.IsCancellationRequested) { return; }
            _wait = "Finding WSL and the simulator folder…"; _actionError = null; UpdateData();
            string distributionText = _distribution.Text.Trim(), workspaceText = _workspace.Text.Trim();
            SimulationSetup found = null; string error = null;
            await Guard.TryAsync("Simulation setup detection",
                async () => found = await SimulationSetup.DetectAsync(distributionText, workspaceText),
                (name, failure) => error = "Setup detection: " + failure.Message);
            // The continuation can resume off the UI thread; WPF controls must only be touched on it.
            UiAsync.RunSync(this, () => ApplyDetection(found, error), "Simulation setup result");
        }

        private void ApplyDetection(SimulationSetup found, string error)
        {
            _wait = null;
            if (found != null && !_shutdown.IsCancellationRequested)
            {
                _distribution.Items.Clear();
                foreach (var distribution in found.Distributions) { _distribution.Items.Add(distribution); }
                _distribution.Text = found.Distribution; _workspace.Text = found.Workspace;
                if (string.IsNullOrWhiteSpace(_python.Text) || _python.Text == "python3")
                { _python.Text = string.IsNullOrEmpty(found.Python) ? "python3" : found.Python; }
                error = "Using " + found.Distribution + ". " + (found.Prepared ? "Simulator folder found." :
                    "Default folder selected; prepare the simulator workspace before Start.");
            }
            _actionError = error;
            UpdateData();
        }

        private static System.Windows.Controls.Grid Row(string text, System.Windows.FrameworkElement field,
            System.Windows.FrameworkElement action)
        {
            var row = new System.Windows.Controls.Grid { Margin = new System.Windows.Thickness(0, 0, 0, 6) };
            row.ColumnDefinitions.Add(new System.Windows.Controls.ColumnDefinition { Width = new System.Windows.GridLength(180) });
            row.ColumnDefinitions.Add(new System.Windows.Controls.ColumnDefinition());
            row.ColumnDefinitions.Add(new System.Windows.Controls.ColumnDefinition { Width = System.Windows.GridLength.Auto });
            var label = WpfUi.Text(text); label.VerticalAlignment = System.Windows.VerticalAlignment.Center;
            row.Children.Add(label);
            System.Windows.Controls.Grid.SetColumn(field, 1); row.Children.Add(field);
            if (action != null) { System.Windows.Controls.Grid.SetColumn(action, 2); row.Children.Add(action); }
            return row;
        }
        private Button AsyncButton(string text, Func<Task> action)
        {
            var button = WpfUi.Action(text, () => { });
            button.Click += (sender, args) => UiAsync.Run(this, async () =>
            {
                _actionError = null;
                string failure = null;
                await Guard.TryAsync(text, action, (name, error) =>
                {
                    if (IsDisposed) { Guard.NotifyClick(name, error); } // A start can fail after the page closed.
                    failure = error.Message;
                });
                UiAsync.RunSync(this, () => { if (failure != null) { _actionError = failure; } UpdateData(); }, text);
            }, text);
            return button;
        }
        private async Task Start()
        {
            // A key can start this while the folder has the focus.
            if (_tools.Text != _toolsRead)
            {
                ReadScenarios();
                _actionError = "The tools folder changed. Check the scenario, then click Start again.";
                return;
            }
            var scenario = _scenarios.SelectedItem as SimulationScenario;
            if (scenario == null) { throw new InvalidOperationException("Choose or load a scenario configuration."); }
            if (!int.TryParse(_minutes.Text, out int minutes) || minutes < 1 || minutes > 1440)
            { throw new ArgumentException("Duration must be a whole number between 1 and 1440 minutes."); }
            var options = new SimulationPreferences { ToolsDirectory = _tools.Text.Trim(), Distribution = _distribution.Text.Trim(),
                Workspace = _workspace.Text.Trim(), PythonExecutable = _python.Text.Trim(), ScenarioPath = scenario.Path, WorldPath = _world.Text.Trim(),
                Visible = _visible.IsChecked == true, AutoConnect = _autoConnect.IsChecked == true, DurationMinutes = minutes };
            // The status of the session replaces this text when the session is active. No step of StartAsync needs the UI
            // thread: the page marshals its events, and the native connection marshals its own work.
            _wait = "Saving the settings…"; UpdateData();
            try
            {
                await Task.Run(() =>
                {
                    options.Validate(); options.Save(); _settingsProblem = null;
                    return _session.StartAsync(options, scenario);
                });
            }
            finally { _wait = null; }
        }
        private void BrowseTools()
        {
            using (var dialog = new FolderBrowserDialog { Description = "Choose scripts/simulation from a NOMAD source checkout",
                ShowNewFolderButton = false })
            { if (dialog.ShowDialog(FindForm()) == DialogResult.OK) { _tools.Text = dialog.SelectedPath; ReadScenarios(); } }
        }
        // The scenarios for the list, and the first problem.
        private sealed class ScenarioList
        {
            internal readonly List<SimulationScenario> Items = new List<SimulationScenario>();
            internal SimulationScenario Selected;
            internal string Problem;
        }
        private void ReadScenarios()
        {
            string tools = _toolsRead = _tools.Text, selected = (_scenarios.SelectedItem as SimulationScenario)?.Path;
            var list = new ScenarioList();
            UiAsync.Run(this, () => Read("Reading the scenarios…", () => list = FindScenarios(tools, selected), failure =>
            {
                list.Problem = list.Problem ?? failure;
                ShowScenarios(list);
            }), "Scenario list");
        }
        // Reads the disk only. One bad file or folder must not hide the other scenarios.
        private static ScenarioList FindScenarios(string tools, string selected)
        {
            var list = new ScenarioList();
            string missing = null;
            void Failed(string name, Exception error) => list.Problem = list.Problem ?? name + " cannot be used: " + error.Message;
            void Add(string path) => Guard.Try("Scenario " + Path.GetFileName(path),
                () => list.Items.Add(SimulationScenario.Load(path)), Failed);
            Guard.Try("The scenario folder", () =>
            {
                string directory = Path.Combine(tools, "scenarios");
                if (!Directory.Exists(directory))
                {
                    if (tools != "") { missing = "The simulation tools folder has no folder \"scenarios\"."; }
                    return;
                }
                foreach (string path in Directory.GetFiles(directory, "*.json").OrderBy(value => value)) { Add(path); }
            }, Failed);
            if (File.Exists(selected))
            {
                if (!list.Items.Any(item => IsAt(item, selected))) { Add(selected); }
                list.Selected = list.Items.FirstOrDefault(item => IsAt(item, selected));
            }
            else if (!string.IsNullOrEmpty(selected))
            { list.Problem = list.Problem ?? "The scenario " + Path.GetFileName(selected) + " is not there. Choose a different one."; }
            // The two causes are different: the scenario of the operator, and the folder of the others.
            if (missing != null) { list.Problem = list.Problem == null ? missing : list.Problem + " " + missing; }
            return list;
        }
        private static bool IsAt(SimulationScenario scenario, string path) =>
            string.Equals(scenario.Path, Path.GetFullPath(path), StringComparison.OrdinalIgnoreCase);
        private void ShowScenarios(ScenarioList list)
        {
            _scenarioProblem = list.Problem;
            _scenarios.Items.Clear();
            foreach (var scenario in list.Items) { _scenarios.Items.Add(scenario); }
            _scenarios.SelectedItem = list.Selected ?? list.Items.FirstOrDefault();
        }
        private void ShowScenario(SimulationScenario loaded)
        {
            var existing = _scenarios.Items.Cast<SimulationScenario>().FirstOrDefault(item => IsAt(item, loaded.Path));
            if (existing == null) { _scenarios.Items.Add(loaded); }
            else { _scenarios.Items[_scenarios.Items.IndexOf(existing)] = loaded; }
            _scenarios.SelectedItem = loaded;
        }
        private async Task LoadScenario()
        {
            string path;
            using (var dialog = new OpenFileDialog { Filter = "Simulation scenario (*.json)|*.json", CheckFileExists = true })
            { path = dialog.ShowDialog(FindForm()) == DialogResult.OK ? dialog.FileName : null; }
            if (path == null) { return; }
            SimulationScenario loaded = null;
            await Read("Reading the scenario…", () => loaded = SimulationScenario.Load(path), failure =>
            {
                _actionError = failure;
                if (loaded != null) { ShowScenario(loaded); }
            });
        }
        private void LoadWorld()
        {
            using (var dialog = new OpenFileDialog { Filter = "Gazebo world (*.sdf;*.world)|*.sdf;*.world", CheckFileExists = true })
            { if (dialog.ShowDialog(FindForm()) == DialogResult.OK) { _world.Text = dialog.FileName; } }
        }
        private void OnChanged() => UiAsync.RunSync(this, UpdateData, "Simulation status");
        public void UpdateData()
        {
            if (IsDisposed || Disposing) { return; }
            var status = _session?.Status;
            string wait = status?.Active == true ? null : _wait;
            _start.IsEnabled = status != null && !status.Active && wait == null && status.Phase != "Cleanup failed" && !_shutdown.IsCancellationRequested;
            _connect.IsEnabled = status?.CanConnect == true;
            // A disabled button says what blocks it.
            _start.ToolTip = _start.IsEnabled ? null : _shutdown.IsCancellationRequested ? "Mission Planner is closing." :
                status == null ? "Simulation owner unavailable." :
                status.Active ? "A simulation is running. Stop it first." :
                wait != null ? "Wait. " + wait :
                "The last cleanup failed. See the status and the logs.";
            _connect.ToolTip = _connect.IsEnabled ? null : status?.Active != true ? "Start a simulation first." :
                "Wait until the simulator has started. Connect is off while its link is connected.";
            System.Windows.Controls.ToolTipService.SetShowOnDisabled(_start, true);
            System.Windows.Controls.ToolTipService.SetShowOnDisabled(_connect, true);
            _stop.IsEnabled = status?.Active == true;
            _logs.IsEnabled = !string.IsNullOrEmpty(status?.Directory);
            _status.Text = wait ?? _actionError ??
                (status == null ? "Simulation owner unavailable." : status.Phase + " — " + status.Message);
            // After a start that failed, _actionError has only the cause of the start.
            string cleanup = _actionError != null && status?.Phase == "Cleanup failed" ? status.Phase + " — " + status.Message : null;
            foreach (string problem in new[] { cleanup, _settingsProblem, _scenarioProblem }.Where(text => text != null))
            { _status.Text += "\n" + problem; }
            _status.Text = ErrorText.WithoutFolders(_status.Text);
            string fovWarning = status?.Active == true && status.VideoUrl != ""
                ? SimulationSession.CameraFovWarning(status.CameraFov, _videoInput?.Invoke()) : null;
            if (fovWarning != null) { _status.Text += "\n" + fovWarning; }
            _url.Text = status?.VideoUrl ?? "";
            foreach (var control in new System.Windows.UIElement[] { _tools, _distribution, _workspace, _python, _scenarios, _world,
                _visible, _autoConnect, _minutes, _browseTools, _loadScenario, _loadWorld, _detect })
            { control.IsEnabled = status?.Active != true && wait == null; }
            if (_shutdown.IsCancellationRequested || !Visible || string.IsNullOrEmpty(status?.VideoUrl)) { PausePreview(); return; }
            if (_previewUrl == status.VideoUrl) { return; }
            PausePreview(); _previewUrl = status.VideoUrl;
            var input = new VideoInputProfile { Name = "Simulation preview", Url = status.VideoUrl,
                HorizontalFovDeg = status.CameraFov, TrackingCalibrated = false };
            // This borrowed view offers pixel detection/selection. Normal profile-bound gimbal control stays on Video.
            _preview = new EmbeddedVideoPlayer(input, true, _shutdown, MediaWorkerPipeline.Create);
            _previewHost = WpfUi.Host(_preview);
            _previewPanel.Controls.Add(_previewHost); _preview.StartStream();
        }
        internal void PausePreview()
        {
            _preview?.Dispose(); _previewHost?.Dispose();
            _preview = null; _previewHost = null; _previewUrl = null;
        }
        protected override void Dispose(bool disposing)
        {
            if (disposing) { if (_session != null) { _session.Changed -= OnChanged; } PausePreview(); }
            base.Dispose(disposing);
        }
    }
}
