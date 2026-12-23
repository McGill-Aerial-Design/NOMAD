// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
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
    // The selected input's player, or a hint when there is none. A WPF element; its owner disposes it.
    internal sealed class VideoInputPlayer : DockPanel, IDisposable
    {
        private readonly NOMADConfig _config;
        // The selection error line also shows the simulation camera warning (SimulationSession.CameraFovWarning);
        // the warning shown, or null. A selection error is never replaced by it.
        private string _fovWarning;
        private readonly Func<NOMADConfig, string, bool> _selectInput;
        private readonly Func<NOMADConfig, string, Action<VideoInputProfile>, Task<bool>> _updateInput;
        private ComboBox _models;
        private string _modelPath;
        private readonly ComboBox _selector;
        private readonly TextBlock _selectionError;
        private readonly TextBlock _empty;
        private string _inputName;
        private bool _loading;
        private bool _savingModel, _measuring;
        private long _modelRevision;
        private readonly CancellationToken _shutdown;
        // Asks the operator before NOMAD saves a camera delay that can be too long.
        private readonly Func<string, bool> _confirmDelay;
        internal EmbeddedVideoPlayer Player { get; }
        internal bool IsDisposed { get; private set; }

        internal VideoInputPlayer(NOMADConfig config, bool showControls, CancellationToken shutdown,
            Func<IVideoPipeline> createPipeline, Func<NOMADConfig, string, bool> selectInput,
            Func<NOMADConfig, string, Action<VideoInputProfile>, Task<bool>> updateInput = null,
            Func<CancellationToken, VisualTrackingMode, IVisualTracker> createTracker = null,
            Func<string, bool> confirmDelay = null)
        {
            _config = config;
            _confirmDelay = confirmDelay ?? ConfirmDelay;
            _selectInput = selectInput;
            _updateInput = updateInput;
            _shutdown = shutdown;
            var stage = new Grid { Background = System.Windows.Media.Brushes.Black };
            _empty = WpfUi.Text("No video inputs. Configure Settings → Video.");
            _empty.TextAlignment = TextAlignment.Center;
            _empty.VerticalAlignment = VerticalAlignment.Center;
            stage.Children.Add(_empty);
            if (config.SelectedVideoInput != null)
            {
                var input = config.SelectedVideoInput;
                Player = new EmbeddedVideoPlayer(input, showControls, shutdown, createPipeline, config,
                    createTracker: createTracker);
                stage.Children.Add(Player);
            }
            _selector = showControls && Player != null ? Player.VideoControls.InputSelector : new ComboBox
            {
                MinWidth = 180, MaxWidth = 320,
                HorizontalAlignment = HorizontalAlignment.Right,
            };
            foreach (var input in config.VideoInputs) { _selector.Items.Add(input.Name); }
            if (config.VideoInputs.Count == 0) { _selector.Items.Add("No inputs"); }
            _selector.Name = "ActiveVideoInput";
            System.Windows.Automation.AutomationProperties.SetName(_selector, "Active video input");
            _selector.IsEnabled = selectInput != null && config.VideoInputs.Count > 1 &&
                !shutdown.IsCancellationRequested;
            _selector.ToolTip = "Active input for HUD, Dashboard and Video. Configure inputs in Settings → Video.";
            _selectionError = showControls && Player != null ? Player.VideoControls.SelectionError : WpfUi.Text("");
            _selectionError.Foreground = WpfTheme.Warning;
            _selectionError.Visibility = Visibility.Collapsed;
            if (showControls && Player != null)
            {
                AddModelSelection(shutdown);
                Player.VideoControls.MeasureDelayButton.Click += (sender, args) =>
                    UiAsync.Run(null, MeasureCameraDelayAsync, "Camera delay check");
                var controls = Player.VideoControls;
                controls.MarkAirframeButton.Click += (sender, args) => Player.BeginAirframeMarking();
                controls.AirframeClearButton.Click += (sender, args) => Player.ClearAirframeDraft();
                controls.AirframeLearnButton.Click += (sender, args) => Player.ToggleAirframeLearning();
                controls.AirframeCancelButton.Click += (sender, args) => Player.CancelAirframeMarking();
                controls.AirframeSaveButton.Click += (sender, args) =>
                    UiAsync.Run(null, SaveAirframeAsync, "Airframe mask save");
            }
            else
            {
                // The Dashboard card header: title on the left, input selector on the right, an error below.
                var header = new Grid { Margin = new Thickness(0, 0, 0, NOMADTheme.GAP) };
                header.RowDefinitions.Add(new RowDefinition { Height = GridLength.Auto });
                header.RowDefinitions.Add(new RowDefinition { Height = GridLength.Auto });
                header.Children.Add(WpfUi.CardTitle("Video"));
                header.Children.Add(_selector);
                _selectionError.Margin = new Thickness(0, 4, 0, 0);
                Grid.SetRow(_selectionError, 1); header.Children.Add(_selectionError);
                SetDock(header, Dock.Top);
                Children.Add(header);
            }
            Children.Add(stage);
            RefreshInput();
            _selector.SelectionChanged += SelectionChanged;
        }

        private void SelectionChanged(object sender, EventArgs args)
        {
            if (_loading || !(_selector.SelectedItem is string name) || name == _config.SelectedVideoInputName)
            { return; }
            if (_selectInput?.Invoke(_config, name) != true)
            {
                const string error = "The camera was not changed. Close Settings or wait for the save to end, then try again.";
                _selector.ToolTip = error;
                ShowSelectionError(error);
            }
            else
            {
                _selector.ToolTip = "Active input for HUD, Dashboard and Video. Configure inputs in Settings → Video.";
                ShowSelectionError("");
            }
            RefreshInput();
        }

        private void ShowSelectionError(string text)
        {
            _selectionError.Text = text;
            _selectionError.Visibility = text == "" ? Visibility.Collapsed : Visibility.Visible;
        }

        internal void RefreshInput()
        {
            if (IsDisposed) { return; }
            var input = _config.SelectedVideoInput;
            string fovWarning = SimulationSession.CameraFovWarning(SimulationSession.RunningCameraFov, input);
            if (_selectionError.Text == "" || _selectionError.Text == _fovWarning)
            {
                ShowSelectionError(fovWarning ?? "");
                _fovWarning = fovWarning;
            }
            _loading = true;
            try { _selector.SelectedItem = input?.Name ?? "No inputs"; }
            finally { _loading = false; }
            if (_inputName == input?.Name)
            {
                // Another window measured the camera delay of this input.
                if (input != null) { Player?.ApplyCameraDelay(input); }
                RefreshModel(input);
                return;
            }
            if (_inputName != null && input != null) { Player?.UpdateInput(input); }
            _inputName = input?.Name;
            _empty.Visibility = input == null ? Visibility.Visible : Visibility.Collapsed;
            RefreshModel(input);
        }

        private void AddModelSelection(CancellationToken shutdown)
        {
            _models = Player.VideoControls.ModelSelector;
            _models.IsEnabled = _updateInput != null && !shutdown.IsCancellationRequested;
            Player.VideoControls.ManageModelsButton.Click += async (sender, args) =>
            {
                try
                {
                    string path = _config.SelectedVideoInput?.DetectorModelProfilePath ?? "";
                    await Task.Run(() => new VisionModelCatalog().Choices(path));
                    if (IsDisposed || _shutdown.IsCancellationRequested) { return; }
                    using (var dialog = new VisionModelsForm(path))
                    { dialog.ShowDialog(WpfUi.OwnerForm(Player.VideoControls)); }
                }
                catch (Exception failure) when (failure is System.IO.IOException ||
                    failure is UnauthorizedAccessException || failure is Newtonsoft.Json.JsonException ||
                    failure is FormatException || failure is ArgumentException)
                {
                    if (!IsDisposed) { _models.ToolTip = "Model catalog unavailable; current selection and video continue."; }
                }
                if (!IsDisposed) { _modelPath = null; RefreshModel(_config.SelectedVideoInput); }
            };
            _models.SelectionChanged += async (sender, args) =>
            {
                if (_loading || _savingModel || !(_models.SelectedItem is VisionModelChoice selected)) { return; }
                var input = _config.SelectedVideoInput;
                if (input == null || VisionModelCatalog.SamePath(input.DetectorModelProfilePath, selected.Path)) { return; }
                _savingModel = true; _models.IsEnabled = false;
                string problem = "";
                await Guard.TryAsync("Detection model selection", async () =>
                {
                    if (_updateInput == null || !await _updateInput(_config, input.Name,
                        value => value.DetectorModelProfilePath = selected.Path))
                    { problem = "The model was not changed. Close Settings or wait for the save to end, then try again."; }
                }, (name, error) => problem = "The model was not changed: " + error.GetBaseException().Message);
                _savingModel = false;
                if (IsDisposed) { return; }
                _models.IsEnabled = _updateInput != null && !_shutdown.IsCancellationRequested;
                // The list goes back to the old model, so the reason must be on the page.
                ShowSelectionError(problem);
                RefreshModel(_config.SelectedVideoInput);
            };
        }

        // Physical gimbal motion: the operator confirms, then this camera uses the measured delay.
        private async Task MeasureCameraDelayAsync()
        {
            var input = _config.SelectedVideoInput;
            if (Player.MeasuringDelay) { Player.StopCameraDelayCheck(); return; }
            if (input == null || _measuring || _updateInput == null) { return; }
            if (MessageBox.Show(WpfUi.OwnerForm(this),
                "Point the camera at a still, well-lit scene with much detail and nothing moving.\n\n" +
                "NOMAD tilts the gimbal by 10°, " + CameraDelayProbe.Steps + " times, for about 40 s, or longer with a slow gimbal. It compares " +
                "the movement in the picture with the angle reports of the gimbal. Then the gimbal goes back to its " +
                "present angle.\n\nTo stop the check, open More again and click \"Stop delay check\".", "Measure camera delay",
                System.Windows.Forms.MessageBoxButtons.OKCancel,
                System.Windows.Forms.MessageBoxIcon.Information) != System.Windows.Forms.DialogResult.OK) { return; }
            await SaveMeasuredDelayAsync(input);
        }

        // Only a complete check changes the saved delay.
        private async Task SaveMeasuredDelayAsync(VideoInputProfile input)
        {
            var button = Player.VideoControls.MeasureDelayButton;
            var text = button.Content;
            button.Content = "Stop delay check";
            _measuring = true;
            try
            {
                var delay = await Player.MeasureCameraDelayAsync();
                if (delay != null && !IsDisposed) { await SaveCameraDelayAsync(input, delay); }
            }
            finally { _measuring = false; button.Content = text; }
        }

        private async Task SaveCameraDelayAsync(VideoInputProfile input, CameraDelay delay)
        {
            string measured = VideoInputProfile.ProbablyLess(delay.PoseMs), before = input.CameraDelayText;
            if (delay.LessExact && !_confirmDelay("The camera delay is " + measured + ". Saved now: " + before + ".\n\n" +
                "NOMAD cannot see in the telemetry when this gimbal moves. The time of the movement is in the value. Thus the value can " +
                "be up to 0.2 s too long.\n\nWith a value that is too long, NOMAD puts targets, obstacles and marks at a " +
                "wrong position. For 0.1 s too long, the error is 1 m at 10 m/s, and 3° in a turn of 30°/s.\n\n" +
                "Save this value?"))
            {
                if (!IsDisposed)
                { Player.SetTrackingStatus("Camera delay not saved: " + measured + ". Saved now: " + before); }
                return;
            }
            if (await _updateInput(_config, input.Name, value => value.SetCameraDelay(delay)))
            {
                var saved = _config.SelectedVideoInput;
                if (!IsDisposed && saved != null) { Player.ApplyCameraDelay(saved); }
            }
            else if (!IsDisposed) { Player.SetTrackingStatus("Delay not used: NOMAD opens or shows Settings. Close it, then measure again."); }
            else
            {
                NotificationService.Shared?.ShowFailure("Camera delay", "The camera delay was not saved",
                    "The video page closed before the save. Measure the delay again.");
            }
        }

        // No is the default button.
        private bool ConfirmDelay(string text) => MessageBox.Show(WpfUi.OwnerForm(this), text, "Save camera delay",
            System.Windows.Forms.MessageBoxButtons.YesNo, System.Windows.Forms.MessageBoxIcon.Warning,
            System.Windows.Forms.MessageBoxDefaultButton.Button2) == System.Windows.Forms.DialogResult.Yes;

        // The painted airframe goes to this camera profile and to depth.
        private async Task SaveAirframeAsync()
        {
            var input = _config.SelectedVideoInput;
            string text = Player.FinishAirframeMarking();
            if (input == null || text == null || IsDisposed) { return; }
            if (_updateInput != null && await _updateInput(_config, input.Name, value => value.AirframeMask = text))
            { Player.ApplyAirframe(text); }
            else { Player.SetTrackingStatus("Mask not used: NOMAD opens or shows Settings. Close it, then save again."); }
        }

        private void RefreshModel(VideoInputProfile input)
        {
            if (_models == null || input == null) { return; }
            bool changed = !VisionModelCatalog.SamePath(_modelPath, input.DetectorModelProfilePath);
            if (!changed)
            {
                _loading = true;
                try { _models.SelectedItem = _models.Items.Cast<VisionModelChoice>().FirstOrDefault(choice =>
                    VisionModelCatalog.SamePath(choice.Path, input.DetectorModelProfilePath)); }
                finally { _loading = false; }
                return;
            }
            _modelPath = input.DetectorModelProfilePath;
            long revision = ++_modelRevision;
            Player.UpdateDetectionModel(_modelPath);
            _models.IsEnabled = false;
            _ = LoadModelChoicesAsync(_modelPath, revision);
        }

        private async Task LoadModelChoicesAsync(string path, long revision)
        {
            List<VisionModelChoice> choices = null;
            string error = null;
            await Guard.TryAsync("Detection model catalog",
                () => Task.Run(() => choices = new VisionModelCatalog().SelectionChoices(path, out error)), (name, failure) =>
                {
                    error = "Model catalog unavailable; current model selection is preserved.";
                    choices = new List<VisionModelChoice> { new VisionModelChoice(path, "Current model (catalog unavailable)") };
                });
            if (IsDisposed || _shutdown.IsCancellationRequested || revision != _modelRevision ||
                !VisionModelCatalog.SamePath(_config.SelectedVideoInput?.DetectorModelProfilePath, path)) { return; }
            _loading = true;
            try
            {
                _models.Items.Clear();
                if (error != null) { _models.ToolTip = error; }
                foreach (var choice in choices) { _models.Items.Add(choice); }
                _models.SelectedItem = choices.Single(choice =>
                    VisionModelCatalog.SamePath(choice.Path, path));
            }
            finally
            {
                _loading = false;
                _models.IsEnabled = _updateInput != null && !_savingModel && !_shutdown.IsCancellationRequested;
            }
        }

        public void Dispose()
        {
            if (IsDisposed) { return; }
            IsDisposed = true;
            Player?.Dispose();
        }
    }
}
