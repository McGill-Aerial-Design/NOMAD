// SPDX-License-Identifier: Apache-2.0
using System;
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
        private bool _detecting, _detectionStarted;
        private readonly Func<VideoInputProfile> _videoInput;

        internal NOMADSimulationView(SimulationSession session, CancellationToken shutdown, bool detectOnOpen = true,
            Func<VideoInputProfile> videoInput = null)
        {
            _session = session; _shutdown = shutdown; _detectOnOpen = detectOnOpen; _videoInput = videoInput;
            ForeColor = NOMADTheme.TEXT_PRIMARY;
            var preferences = new SimulationPreferences();
            Guard.Try("Read of the simulation settings", () => preferences = SimulationPreferences.Load(), (name, error) =>
                _settingsProblem = "The saved simulation settings cannot be read, and Start replaces them: " + error.Message);
            if (string.IsNullOrEmpty(preferences.ToolsDirectory))
            {
                var directory = new DirectoryInfo(Path.GetDirectoryName(typeof(NOMADSimulationView).Assembly.Location));
                for (int i = 0; directory != null && i < 8; i++, directory = directory.Parent)
                {
                    string candidate = Path.Combine(directory.FullName, "scripts", "simulation");
                    if (File.Exists(Path.Combine(candidate, "interactive.py"))) { preferences.ToolsDirectory = candidate; break; }
                }
            }
            _tools.Text = preferences.ToolsDirectory; _distribution.Text = preferences.Distribution;
            _workspace.Text = preferences.Workspace; _world.Text = preferences.WorldPath;
            _python.Text = preferences.PythonExecutable;
            _visible.IsChecked = preferences.Visible; _autoConnect.IsChecked = preferences.AutoConnect;
            _minutes.Text = Math.Max(1, Math.Min(1440, preferences.DurationMinutes)).ToString();
            var layout = new System.Windows.Controls.StackPanel { Margin = new System.Windows.Thickness(0, 0, 0, 8) };
            _browseTools = WpfUi.Action("Browse…", BrowseTools);
            _loadScenario = WpfUi.Action("Load scenario…", LoadScenario);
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
                if (Directory.Exists(path)) { Process.Start(new ProcessStartInfo(path) { UseShellExecute = true }); } });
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
            _tools.LostKeyboardFocus += (sender, args) => ReadScenarios(null);
            ReadScenarios(preferences.ScenarioPath);
            if (_session != null) { _session.Changed += OnChanged; }
            UpdateData();
        }

        protected override void OnHandleCreated(EventArgs e)
        {
            base.OnHandleCreated(e);
            if (!_detectOnOpen || _detectionStarted || _session == null) { return; }
            _detectionStarted = true;
            UiAsync.Run(this, DetectSetup, "Simulation setup detection");
        }

        private async Task DetectSetup()
        {
            if (_detecting || IsDisposed || _session?.Status.Active == true || _shutdown.IsCancellationRequested) { return; }
            _detecting = true; _actionError = null; UpdateData();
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
            _detecting = false;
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
            var scenario = _scenarios.SelectedItem as SimulationScenario;
            if (scenario == null) { throw new InvalidOperationException("Choose or load a scenario configuration."); }
            if (!int.TryParse(_minutes.Text, out int minutes) || minutes < 1 || minutes > 1440)
            { throw new ArgumentException("Duration must be a whole number between 1 and 1440 minutes."); }
            var options = new SimulationPreferences { ToolsDirectory = _tools.Text.Trim(), Distribution = _distribution.Text.Trim(),
                Workspace = _workspace.Text.Trim(), PythonExecutable = _python.Text.Trim(), ScenarioPath = scenario.Path, WorldPath = _world.Text.Trim(),
                Visible = _visible.IsChecked == true, AutoConnect = _autoConnect.IsChecked == true, DurationMinutes = minutes };
            options.Validate(); options.Save(); _settingsProblem = null;
            await _session.StartAsync(options, scenario);
        }
        private void BrowseTools()
        {
            using (var dialog = new FolderBrowserDialog { Description = "Choose scripts/simulation from a NOMAD source checkout",
                ShowNewFolderButton = false })
            { if (dialog.ShowDialog(FindForm()) == DialogResult.OK) { _tools.Text = dialog.SelectedPath; ReadScenarios(null); } }
        }
        // One bad file or folder must not hide the other scenarios. The page shows the first problem.
        private void ReadScenarios(string selected)
        {
            void Failed(string name, Exception error) =>
                _scenarioProblem = _scenarioProblem ?? name + " cannot be used: " + error.Message;
            string previous = selected ?? (_scenarios.SelectedItem as SimulationScenario)?.Path;
            _scenarios.Items.Clear(); _scenarioProblem = null;
            Guard.Try("The scenario folder", () =>
            {
                string directory = Path.Combine(_tools.Text, "scenarios");
                if (!Directory.Exists(directory)) { return; }
                foreach (string path in Directory.GetFiles(directory, "*.json").OrderBy(value => value))
                {
                    Guard.Try("Scenario " + Path.GetFileName(path),
                        () => _scenarios.Items.Add(SimulationScenario.Load(path)), Failed);
                }
            }, Failed);
            if (File.Exists(previous))
            { Guard.Try("Scenario " + Path.GetFileName(previous), () => AddScenario(previous), Failed); }
            if (_scenarios.SelectedIndex < 0 && _scenarios.Items.Count > 0) { _scenarios.SelectedIndex = 0; }
            UpdateData();
        }
        private void AddScenario(string path)
        {
            var existing = _scenarios.Items.Cast<SimulationScenario>().FirstOrDefault(item =>
                string.Equals(item.Path, Path.GetFullPath(path), StringComparison.OrdinalIgnoreCase));
            var loaded = SimulationScenario.Load(path);
            if (existing == null) { _scenarios.Items.Add(loaded); }
            else { _scenarios.Items[_scenarios.Items.IndexOf(existing)] = loaded; }
            _scenarios.SelectedItem = loaded;
        }
        private void LoadScenario()
        {
            using (var dialog = new OpenFileDialog { Filter = "Simulation scenario (*.json)|*.json", CheckFileExists = true })
            { if (dialog.ShowDialog(FindForm()) == DialogResult.OK)
                {
                    _actionError = null;
                    Guard.Try("Load scenario", () => AddScenario(dialog.FileName), (name, error) => _actionError = error.Message);
                    UpdateData();
                } }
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
            _start.IsEnabled = status != null && !status.Active && !_detecting && status.Phase != "Cleanup failed" && !_shutdown.IsCancellationRequested;
            _connect.IsEnabled = status?.CanConnect == true;
            // A disabled button says what blocks it.
            _start.ToolTip = _start.IsEnabled ? null : _shutdown.IsCancellationRequested ? "Mission Planner is closing." :
                status == null ? "Simulation owner unavailable." :
                status.Active ? "A simulation is running. Stop it first." :
                _detecting ? "Wait until NOMAD finds WSL and the simulator folder." :
                "The last cleanup failed. See the status and the logs.";
            _connect.ToolTip = _connect.IsEnabled ? null : status?.Active != true ? "Start a simulation first." :
                "Wait until the simulator has started. Connect is off while its link is connected.";
            System.Windows.Controls.ToolTipService.SetShowOnDisabled(_start, true);
            System.Windows.Controls.ToolTipService.SetShowOnDisabled(_connect, true);
            _stop.IsEnabled = status?.Active == true;
            _logs.IsEnabled = Directory.Exists(status?.Directory);
            _status.Text = _detecting ? "Finding WSL and the simulator folder…" :
                _actionError ?? (status == null ? "Simulation owner unavailable." : status.Phase + " — " + status.Message);
            foreach (string problem in new[] { _settingsProblem, _scenarioProblem }.Where(text => text != null))
            { _status.Text += "\n" + problem; }
            _status.Text = ErrorText.WithoutFolders(_status.Text);
            string fovWarning = status?.Active == true && status.VideoUrl != ""
                ? SimulationSession.CameraFovWarning(status.CameraFov, _videoInput?.Invoke()) : null;
            if (fovWarning != null) { _status.Text += "\n" + fovWarning; }
            _url.Text = status?.VideoUrl ?? "";
            foreach (var control in new System.Windows.UIElement[] { _tools, _distribution, _workspace, _python, _scenarios, _world,
                _visible, _autoConnect, _minutes, _browseTools, _loadScenario, _loadWorld, _detect })
            { control.IsEnabled = status?.Active != true && !_detecting; }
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
