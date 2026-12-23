// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using System.Windows.Forms;
using System.Windows;
using ComboBox = System.Windows.Controls.ComboBox;
using TextBox = System.Windows.Controls.TextBox;
using CheckBox = System.Windows.Controls.CheckBox;
using Label = System.Windows.Controls.TextBlock;
using Button = System.Windows.Controls.Button;
using TabPage = System.Windows.Controls.TabItem;
using NumericUpDown = NOMAD.MissionPlanner.WpfNumberBox;
using MessageBox = System.Windows.Forms.MessageBox;

namespace NOMAD.MissionPlanner
{
    public partial class NOMADSettingsForm
    {
        private ComboBox _cmbVideoInputs, _cmbVideoTransport, _cmbVideoSourceType, _cmbVideoDevice;
        private Button _btnVideoDevices;
        private Label _lblVideoDevices;
        private Func<VideoCaptureDevice[]> _getVideoDevices = VideoCaptureDevice.Enumerate;
        private TextBox _txtVideoName;
        private NumericUpDown _numVideoLatency, _numVideoQueue;
        private CheckBox _chkVideoDrop, _chkRtspSkipOptions;
        private Button _btnRemoveVideo;
        private VideoInputProfile _editingVideoInput;
        private bool _loadingVideo;
        private ComboBox _cmbVisionModel;
        private CheckBox _chkTrackingCalibrated;
        private NumericUpDown _numVisionFov, _numVisionPitchMin, _numVisionPitchMax;
        private NumericUpDown _numVisionYawMin, _numVisionYawMax, _numVisionRate;
        private ComboBox _cmbVisionPitchSign, _cmbVisionYawSign;
        private Button _btnVisionModelBrowse;
        private ComboBox _cmbTrackingMode, _cmbObjectTracker;
        private CheckBox _chkGroundPrediction;
        private Label _lblCameraDelay;
        private int _cameraDelayMs;
        private Label _lblAirframe;
        private string _airframeMask = "";
        private ComboBox _cmbLens;
        private Button _btnLensImport;
        private Label _lblLensWarning;
        private FisheyeLens _lens;
        private Func<string> _chooseLensFile;

        private sealed class LensChoice
        {
            internal readonly string Name;
            internal readonly FisheyeLens Lens;
            internal LensChoice(string name, FisheyeLens lens) { Name = name; Lens = lens; }
            public override string ToString() => Name;
        }

        private static readonly LensChoice PinholeLens = new LensChoice("Pinhole (rectilinear)", null);
        // Gyroflow lens profiles (CC0, github.com/gyroflow/lens_profiles), Walksnail, 1920x1080 16:9.
        // Avatar Pro / HD Pro kit uses the Avatar Pro Wide calibration (Tom McCullough, RMS 0.31 px).
        private static readonly LensChoice[] LensPresets =
        {
            new LensChoice("Walksnail Avatar Pro / HD Pro kit (1080p 16:9)", new FisheyeLens(1920, 1080,
                935.9367539308424, 935.6962803278292, 961.5211783272024, 566.326650505951,
                -0.03963094507535905, 0.015524688666524612, -0.01608380518004136, 0.004559390864259919)),
            new LensChoice("Walksnail Avatar V2 (1080p 16:9)", new FisheyeLens(1920, 1080,
                875.3796184509259, 875.4906107984406, 1008.826178978306, 525.375777452286,
                0.019818197451961703, 0.035909643954229624, -0.05088567446624148, 0.02384011192840562)),
            new LensChoice("Walksnail Avatar Moonlight (1080p 16:9)", new FisheyeLens(1920, 1080,
                872.2967993111895, 874.2766584407431, 959.8242507226264, 523.4737303697759,
                -0.026340097207770967, -0.01795161195441085, 0.01785567701711816, -0.00737086196440748)),
        };

        private TabPage CreateVideoTab()
        {
            var tab = CreateTabPage("Video");
            AddSection(tab, "Named video inputs");
            _cmbVideoInputs = Choice(330);
            _cmbVideoInputs.DisplayMemberPath = nameof(VideoInputProfile.Name);
            _cmbVideoInputs.SelectionChanged += VideoInputSelectionChanged;
            _btnRemoveVideo = WpfUi.Action("Remove", RemoveVideoInput);
            AddLine(tab, _cmbVideoInputs, WpfUi.Action("Add", AddVideoInput), _btnRemoveVideo);
            AddSection(tab, "Source");
            AddRow(tab, "Input name:", _txtVideoName = new TextBox { Width = 440 });
            _cmbVideoSourceType = Choice(250, "Network stream", "Camera / capture card");
            AddRow(tab, "Source type:", _cmbVideoSourceType);
            System.Windows.Automation.AutomationProperties.SetName(_cmbVideoSourceType, "Video source type");
            _cmbVideoSourceType.SelectionChanged += (sender, args) =>
            {
                if (!_loadingVideo) { _chkTrackingCalibrated.IsChecked = false; }
                UpdateVideoSourceFields();
            };
            AddRow(tab, "Source URL:", _txtVideoUrl = new TextBox { Width = 440 });
            _txtVideoUrl.TextChanged += (sender, args) =>
            {
                if (!_loadingVideo) { _chkTrackingCalibrated.IsChecked = false; }
            };
            _cmbVideoDevice = Choice(330);
            _cmbVideoDevice.DisplayMemberPath = nameof(VideoCaptureDevice.Name);
            System.Windows.Automation.AutomationProperties.SetName(_cmbVideoDevice, "Local camera or capture card");
            _cmbVideoDevice.SelectionChanged += (sender, args) =>
            {
                if (!_loadingVideo) { _chkTrackingCalibrated.IsChecked = false; }
            };
            _btnVideoDevices = WpfUi.Action("Refresh", RefreshVideoDevices);
            AddRow(tab, "Capture device:", _cmbVideoDevice, _btnVideoDevices);
            AddRow(tab, "", _lblVideoDevices = WpfUi.Text("Refresh to list connected devices."));
            AddSection(tab, "Receiver tuning");
            AddRow(tab, "RTSP transport:", _cmbVideoTransport = Choice(140, "TCP", "UDP"));
            AddRow(tab, "RTSP jitter buffer (ms):", _numVideoLatency = Number(100, 0, 5000, 100));
            AddRow(tab, "Decode queue (frames):", _numVideoQueue = Number(100, 1, 120, 1));
            _chkVideoDrop = Add(tab, new CheckBox { Content = "Drop old frames" });
            _chkRtspSkipOptions = Add(tab, new CheckBox { Content = "Skip RTSP OPTIONS and keep-alives" });
            _chkAutoStartHudVideo = Add(tab, new CheckBox { Content = "Start video on HUD" });
            var info = new Button { Content = "Input help ⓘ", HorizontalAlignment = System.Windows.HorizontalAlignment.Left };
            System.Windows.Automation.AutomationProperties.SetName(info, "Video receiver help");
            string help = "Select a network stream or a Windows camera / USB capture card.\n" +
                "Refresh lists supported devices without opening a camera. Playback and HUD autostart begin capture.\n" +
                "Windows capture negotiates a supported format up to 1920×1080 at 30 FPS.\n" +
                "The capture driver may briefly probe other cameras during startup; only the selected device streams.\n" +
                "HUD, Dashboard and Video share one local capture; each view displays the latest frame.\n" +
                "RTSP negotiates its video codec. UDP listens for RTP/H.264 on the explicit port.\n" +
                "Receiver queue tuning applies to network sources; local capture uses a one-frame dropping queue.\n" +
                "RTSP transport and jitter settings do not affect UDP inputs.\n" +
                "The display always shows the latest frame; queue backpressure does not preserve every frame.\n" +
                "Bitrate, resolution and encoded quality are set at the camera or encoder.";
            info.ToolTip = help;
            _txtVideoUrl.ToolTip = "Absolute RTSP URL or UDP listening port, for example udp://@:5600.";
            _numVideoLatency.ToolTip = "RTSP jitter buffering, not end-to-end video delay. Range: 0–5000 ms.";
            _numVideoQueue.ToolTip = "Decoded-frame queue: 1–120 frames. The display still shows only the latest frame.";
            _chkVideoDrop.ToolTip = "Drop older decode-queue frames and bound RTSP jitter buffering when full.";
            _chkRtspSkipOptions.ToolTip = "For receivers such as EDGE T3 that reset OPTIONS requests. Disables RTSP keep-alives; " +
                "leave off for servers that require them.";
            info.Click += (sender, args) => MessageBox.Show(this, help, "Video receiver help");
            Add(tab, info);
            AddVisionSettings(tab);

            return tab;
        }

        private void AddVisionSettings(TabPage tab)
        {
            AddServoGimbalSettings(tab);
            AddSection(tab, "Vision and gimbal calibration");
            _cmbVisionModel = Choice(340);
            System.Windows.Automation.AutomationProperties.SetName(_cmbVisionModel, "Detection model");
            _btnVisionModelBrowse = new Button { Content = "Manage" };
            _btnVisionModelBrowse.Click += (sender, args) =>
            {
                string current = (_cmbVisionModel.SelectedItem as VisionModelChoice)?.Path ?? "";
                try { using (var dialog = new VisionModelsForm(current)) { dialog.ShowDialog(this); } }
                catch (Exception failure) when (failure is System.IO.IOException ||
                    failure is UnauthorizedAccessException || failure is Newtonsoft.Json.JsonException ||
                    failure is FormatException || failure is ArgumentException)
                { _cmbVisionModel.ToolTip = "Model catalog unavailable; current selection is preserved."; }
                LoadModelChoices(current);
            };
            AddRow(tab, "Detection model:", _cmbVisionModel, _btnVisionModelBrowse);
            _cmbVisionModel.ToolTip = "Models are shared by this groundstation. Manage local YOLOX profiles; weights stay in place.";
            _chkTrackingCalibrated = Add(tab, new CheckBox { Content = "Camera and mount calibrated" });
            _chkTrackingCalibrated.ToolTip = "Confirm the camera's field of view, mount travel limits and pitch/yaw directions are calibrated " +
                "before enabling automatic gimbal tracking.";
            _cmbLens = Choice(340);
            System.Windows.Automation.AutomationProperties.SetName(_cmbLens, "Camera lens");
            _cmbLens.SelectionChanged += (sender, args) => LensSelectionChanged();
            _cmbLens.ToolTip = "A fisheye lens is rectified once per frame to a pinhole image of the horizontal FOV " +
                "below. All views, depth, detection and tracking use that image.";
            _chooseLensFile = ChooseLensFile;
            _btnLensImport = WpfUi.Action("Import", ImportLensClicked);
            System.Windows.Automation.AutomationProperties.SetName(_btnLensImport, "Import Gyroflow lens profile");
            _btnLensImport.ToolTip = "Import a Gyroflow lens profile (.json) with the OpenCV fisheye model.";
            AddRow(tab, "Lens:", _cmbLens, _btnLensImport);
            AddRow(tab, "Horizontal FOV (deg):", _numVisionFov = Number(85, 5, 170, 90));
            _numVisionFov.ToolTip = "Pinhole: the camera's horizontal FOV. " +
                "Fisheye: the FOV of the rectified image (5–120°). Square pixels and fixed zoom. " +
                "Vertical FOV is derived from the image aspect ratio. " +
                "Verify pitch/yaw signs and physical limits before enabling tracking.";
            _numVisionFov.TextChanged += (sender, args) => UpdateLensWarning();
            AddRow(tab, "", _lblLensWarning = WpfUi.Text(""));
            _lblLensWarning.Foreground = WpfTheme.Warning;
            _numVisionPitchMin = Number(75, -90, 90, -90);
            _numVisionPitchMax = Number(75, -90, 90, 90);
            System.Windows.Automation.AutomationProperties.SetName(_numVisionPitchMin, "Minimum pitch in degrees");
            System.Windows.Automation.AutomationProperties.SetName(_numVisionPitchMax, "Maximum pitch in degrees");
            _cmbVisionPitchSign = Choice(140, "Normal (+1)", "Reverse (-1)");
            System.Windows.Automation.AutomationProperties.SetName(_cmbVisionPitchSign, "Pitch direction");
            AddRow(tab, "Pitch limits (deg):", _numVisionPitchMin, _numVisionPitchMax, _cmbVisionPitchSign);
            _numVisionYawMin = Number(75, (decimal)GimbalCommand.YAW_MIN_DEG, (decimal)GimbalCommand.YAW_MAX_DEG, -90);
            _numVisionYawMax = Number(75, (decimal)GimbalCommand.YAW_MIN_DEG, (decimal)GimbalCommand.YAW_MAX_DEG, 90);
            System.Windows.Automation.AutomationProperties.SetName(_numVisionYawMin, "Minimum yaw in degrees");
            System.Windows.Automation.AutomationProperties.SetName(_numVisionYawMax, "Maximum yaw in degrees");
            _cmbVisionYawSign = Choice(140, "Normal (+1)", "Reverse (-1)");
            System.Windows.Automation.AutomationProperties.SetName(_cmbVisionYawSign, "Yaw direction");
            AddRow(tab, "Yaw limits (deg):", _numVisionYawMin, _numVisionYawMax, _cmbVisionYawSign);
            AddRow(tab, "Tracking rate (deg/s):", _numVisionRate = Number(85, 1, 60, 10));
            AddRow(tab, "Default tracking:", _cmbTrackingMode = Choice(140, "Object", "Area"));
            _cmbObjectTracker = Choice(240, "Standard (CPU)", "GPU (NVIDIA, EfficientTAM)");
            AddRow(tab, "Object tracker:", _cmbObjectTracker);
            System.Windows.Automation.AutomationProperties.SetName(_cmbObjectTracker, "Object tracker");
            _cmbObjectTracker.ToolTip = "GPU follows the whole selected object with EfficientTAM video memory on an NVIDIA DirectX 12 GPU. " +
                "If that GPU or model is unavailable, tracking reports it; it never switches tracker silently.";
            _chkGroundPrediction = Add(tab, new CheckBox { Content = "Use estimated ground-plane search hint" });
            _chkGroundPrediction.ToolTip = "Area search only: projects the remembered area onto the ground, whose height " +
                "comes from the flight controller's downward rangefinder or terrain data (HOME level otherwise). " +
                "Leave off for walls. GPS/pose estimates never authorize steering.";
            AddRow(tab, "Camera delay:", _lblCameraDelay = WpfUi.Text(""));
            _lblCameraDelay.ToolTip = "Measured on the Video page: More → Measure delay. Servo tracking and the " +
                "ground hint use it to match frames with aircraft motion.";
            AddRow(tab, "Airframe mask:", _lblAirframe = WpfUi.Text(""));
            _lblAirframe.ToolTip = "Painted on the Video page: More → Mark airframe. Depth ignores the directions " +
                "where this camera sees its own propellers and legs. Each camera profile keeps its own mask.";
        }

        private void LoadVideoSettings(VideoInputProfile editing = null)
        {
            _loadingVideo = true;
            try
            {
                _cmbVideoInputs.Items.Clear();
                foreach (var input in Config.VideoInputs) _cmbVideoInputs.Items.Add(input);
                editing = editing ?? Config.SelectedVideoInput;
                _cmbVideoInputs.SelectedItem = editing;
                LoadVideoInput(editing);
            }
            finally { _loadingVideo = false; }
        }

        private void LoadVideoInput(VideoInputProfile input)
        {
            LoadServoGimbalSettings(input);
            _editingVideoInput = input;
            _txtVideoName.Text = input?.Name ?? "";
            _cmbVideoSourceType.SelectedIndex = input?.SourceType == "Camera" ? 1 : 0;
            _txtVideoUrl.Text = input?.Url ?? "";
            LoadVideoDevices(Array.Empty<VideoCaptureDevice>(), input?.CaptureDevicePath ?? "", false);
            _lblVideoDevices.Text = "Refresh to list connected devices.";
            _cmbVideoTransport.SelectedItem = input?.RtspTransport ?? "TCP";
            _numVideoLatency.Value = input?.LatencyMs ?? 100;
            _numVideoQueue.Value = input?.QueueMaxBuffers ?? 1;
            _chkVideoDrop.IsChecked = input?.DropOldFrames ?? true;
            _chkRtspSkipOptions.IsChecked = input?.RtspSkipOptions ?? false;
            LoadModelChoices(input?.DetectorModelProfilePath ?? "");
            _chkTrackingCalibrated.IsChecked = input?.TrackingCalibrated ?? false;
            _cmbTrackingMode.SelectedItem = input?.TrackingMode ?? "Object";
            _cmbObjectTracker.SelectedIndex = input?.ObjectTracker == "GPU" ? 1 : 0;
            _chkGroundPrediction.IsChecked = input?.GroundPredictionEnabled ?? false;
            _cameraDelayMs = input?.CameraDelayEstimateMs ?? 0;
            _airframeMask = input?.AirframeMask ?? "";
            _lblAirframe.Text = _airframeMask == "" ? "None · Video page → More → Mark airframe"
                : "Marked (Video page → More → Mark airframe to change)";
            _lblCameraDelay.Text = _cameraDelayMs == 0 ? "Not measured · Video page → More → Measure delay"
                : _cameraDelayMs + " ms (measured on the Video page)";
            _numVisionFov.Value = input?.HorizontalFovDeg ?? 90;
            LoadLensChoices(input?.Lens);
            _numVisionPitchMin.Value = input?.PitchMinDeg ?? -90;
            _numVisionPitchMax.Value = input?.PitchMaxDeg ?? 90;
            _numVisionYawMin.Value = input?.YawMinDeg ?? -90;
            _numVisionYawMax.Value = input?.YawMaxDeg ?? 90;
            _numVisionRate.Value = input?.TrackingMaxRateDegSec ?? 10;
            _cmbVisionPitchSign.SelectedIndex = input?.PitchSign == -1 ? 1 : 0;
            _cmbVisionYawSign.SelectedIndex = input?.YawSign == -1 ? 1 : 0;
            foreach (var control in new FrameworkElement[] { _txtVideoName, _txtVideoUrl, _cmbVideoTransport,
                _numVideoLatency, _numVideoQueue, _chkVideoDrop, _chkRtspSkipOptions, _btnRemoveVideo, _cmbVisionModel,
                _chkTrackingCalibrated, _cmbLens, _btnLensImport, _numVisionFov, _numVisionPitchMin, _numVisionPitchMax,
                _numVisionYawMin, _numVisionYawMax, _numVisionRate, _cmbVisionPitchSign, _cmbVisionYawSign,
                _btnVisionModelBrowse, _cmbTrackingMode, _cmbObjectTracker, _chkGroundPrediction })
            { control.IsEnabled = input != null; }
            _cmbVideoSourceType.IsEnabled = input != null;
            UpdateVideoSourceFields();
        }

        private void UpdateVideoSourceFields()
        {
            bool selected = _editingVideoInput != null;
            bool camera = _cmbVideoSourceType.SelectedIndex == 1;
            _txtVideoUrl.IsEnabled = selected && !camera;
            _cmbVideoTransport.IsEnabled = selected && !camera;
            _numVideoLatency.IsEnabled = selected && !camera;
            _numVideoQueue.IsEnabled = selected && !camera;
            _chkVideoDrop.IsEnabled = selected && !camera;
            _chkRtspSkipOptions.IsEnabled = selected && !camera;
            _cmbVideoDevice.IsEnabled = selected && camera;
            _btnVideoDevices.IsEnabled = selected && camera;
            _lblVideoDevices.Visibility = selected && camera ? Visibility.Visible : Visibility.Collapsed;
        }

        // Presets copy their values into the profile. A saved lens shows its preset name when the values match.
        private void LoadLensChoices(FisheyeLens lens)
        {
            bool loading = _loadingVideo;
            _loadingVideo = true;
            try
            {
                _lens = lens;
                _cmbLens.Items.Clear();
                _cmbLens.Items.Add(PinholeLens);
                foreach (var preset in LensPresets) { _cmbLens.Items.Add(preset); }
                var selected = lens == null ? PinholeLens : LensPresets.FirstOrDefault(preset => preset.Lens.Same(lens));
                if (selected == null)
                {
                    selected = new LensChoice("Imported fisheye lens (" + lens.Width + "x" + lens.Height + ")", lens);
                    _cmbLens.Items.Add(selected);
                }
                _cmbLens.SelectedItem = selected;
            }
            finally { _loadingVideo = loading; }
            UpdateLensWarning();
        }

        private void LensSelectionChanged()
        {
            if (_loadingVideo || !(_cmbLens.SelectedItem is LensChoice choice)) { return; }
            _lens = choice.Lens;
            UseLargestLensFov();
            UpdateLensWarning();
            _chkTrackingCalibrated.IsChecked = false;
        }

        // A fisheye lens starts at the widest rectified view that stays inside its image.
        private void UseLargestLensFov()
        {
            if (_lens == null) { return; }
            _numVisionFov.Value = (int)Math.Floor(_lens.LargestFovDeg(_lens.Width, _lens.Height));
        }

        private void ImportLensClicked()
        {
            var imported = ImportLens(out string refusal);
            if (imported == null)
            {
                if (refusal != null)
                {
                    _lblLensWarning.Text = refusal;
                    _lblLensWarning.Visibility = Visibility.Visible;
                }
                else { UpdateLensWarning(); }
                return;
            }
            LoadLensChoices(imported);
            UseLargestLensFov();
            UpdateLensWarning();
            _chkTrackingCalibrated.IsChecked = false;
        }

        // Null when the operator cancels or the file is refused; refusal then says why (null on cancel).
        private FisheyeLens ImportLens(out string refusal)
        {
            refusal = null;
            string path = _chooseLensFile();
            if (path == null) { return null; }
            try
            {
                var lens = FisheyeLens.FromGyroflow(System.IO.File.ReadAllText(path));
                string problem = lens.IntrinsicProblem();
                if (problem == null) { return lens; }
                refusal = "The lens profile was not imported. " + problem;
                return null;
            }
            catch (Exception error) when (error is System.IO.IOException || error is UnauthorizedAccessException ||
                error is FormatException || error is ArgumentException || error is NotSupportedException)
            { refusal = "The lens profile was not imported. " + error.Message; return null; }
        }

        private string ChooseLensFile()
        {
            using (var dialog = new OpenFileDialog { Filter = "Gyroflow lens profile (*.json)|*.json",
                CheckFileExists = true, Title = "Import Gyroflow lens profile" })
            { return dialog.ShowDialog(this) == DialogResult.OK ? dialog.FileName : null; }
        }

        private void UpdateLensWarning()
        {
            int fov = 0;
            try { fov = (int)_numVisionFov.Value; }
            catch (FormatException) { }
            _lblLensWarning.Text = _lens != null
                ? (_lens.Problem(fov, _lens.Width, _lens.Height) ?? "")
                : fov <= FisheyeLens.MaximumFovDeg ? ""
                : "A rectilinear lens above " + FisheyeLens.MaximumFovDeg + "° is not probable. An FPV camera sold as " +
                  "150–170° is a fisheye lens: select its lens above.";
            _lblLensWarning.Visibility = _lblLensWarning.Text == "" ? Visibility.Collapsed : Visibility.Visible;
        }

        private void LoadVideoDevices(VideoCaptureDevice[] devices, string selectedPath, bool refreshed)
        {
            bool loading = _loadingVideo;
            _loadingVideo = true;
            try
            {
                _cmbVideoDevice.Items.Clear();
                var selected = devices.FirstOrDefault(device =>
                    string.Equals(device.Path, selectedPath, StringComparison.OrdinalIgnoreCase));
                if (selected == null)
                {
                    selected = new VideoCaptureDevice(selectedPath == "" ? "Choose a device" :
                        refreshed ? "Unavailable saved device" : "Saved device (Refresh to check)", selectedPath);
                    _cmbVideoDevice.Items.Add(selected);
                }
                foreach (var device in devices)
                {
                    int count = devices.Count(other => other.Name == device.Name);
                    int index = _cmbVideoDevice.Items.Cast<VideoCaptureDevice>().Count(other =>
                        other.Name == device.Name || other.Name.StartsWith(device.Name + " (", StringComparison.Ordinal));
                    var choice = count > 1 ?
                        new VideoCaptureDevice(device.Name + " (" + (index + 1) + ")", device.Path) : device;
                    _cmbVideoDevice.Items.Add(choice);
                    if (string.Equals(device.Path, selectedPath, StringComparison.OrdinalIgnoreCase)) { selected = choice; }
                }
                _cmbVideoDevice.SelectedItem = selected;
            }
            finally { _loadingVideo = loading; }
        }

        private void RefreshVideoDevices()
        {
            string path = (_cmbVideoDevice.SelectedItem as VideoCaptureDevice)?.Path ?? "";
            try
            {
                var devices = _getVideoDevices();
                LoadVideoDevices(devices, path, true);
                _lblVideoDevices.Text = devices.Length == 0 ? "No supported capture devices found." :
                    path != "" && !devices.Any(device =>
                        string.Equals(device.Path, path, StringComparison.OrdinalIgnoreCase)) ? "Saved device is unavailable." :
                    "Supported modes up to 1080p / 30 FPS.";
            }
            catch (Exception error) when (error is System.ComponentModel.Win32Exception ||
                error is InvalidOperationException || error is FormatException || error is DllNotFoundException ||
                error is EntryPointNotFoundException)
            {
                _lblVideoDevices.Text = "Device list unavailable. Check the driver and Refresh.";
                _btnVideoDevices.ToolTip = error.Message;
            }
        }

        private int _modelRead;

        // The names are in files. The choice shows before they are there, so a save in that time keeps it.
        private void LoadModelChoices(string path)
        {
            var known = new List<VisionModelChoice> { new VisionModelChoice("", VisionModelCatalog.BuiltinName) };
            if (path != "") { known.Add(new VisionModelChoice(path, "Reading the model name…")); }
            ShowModelChoices(known, path);
            int read = ++_modelRead;
            UiAsync.Run(this, async () =>
            {
                string problem = null;
                var choices = await Task.Run(() => new VisionModelCatalog().SelectionChoices(path, out problem));
                UiAsync.RunSync(this, () =>
                {
                    if (read != _modelRead) { return; }
                    if (problem != null) { _cmbVisionModel.ToolTip = problem; }
                    ShowModelChoices(choices, ((VisionModelChoice)_cmbVisionModel.SelectedItem).Path);
                }, ModelList);
            }, ModelList);
        }

        private const string ModelList = "Detection model list";
        private void ShowModelChoices(List<VisionModelChoice> choices, string selected)
        {
            _cmbVisionModel.Items.Clear();
            foreach (var choice in choices) { _cmbVisionModel.Items.Add(choice); }
            _cmbVisionModel.SelectedItem = choices.Single(item => VisionModelCatalog.SamePath(item.Path, selected));
        }

        private void SaveVideoInput()
        {
            if (_editingVideoInput == null) { return; }
            var input = new VideoInputProfile
            {
                Name = _txtVideoName.Text.Trim(), Url = _txtVideoUrl.Text.Trim(),
                SourceType = _cmbVideoSourceType.SelectedIndex == 1 ? "Camera" : "Network",
                CaptureDevicePath = (_cmbVideoDevice.SelectedItem as VideoCaptureDevice)?.Path ?? "",
                RtspTransport = (string)_cmbVideoTransport.SelectedItem,
                LatencyMs = (int)_numVideoLatency.Value, QueueMaxBuffers = (int)_numVideoQueue.Value,
                DropOldFrames = _chkVideoDrop.IsChecked == true,
                RtspSkipOptions = _chkRtspSkipOptions.IsChecked == true,
                DetectorModelProfilePath = (_cmbVisionModel.SelectedItem as VisionModelChoice)?.Path ?? "",
                TrackingCalibrated = _chkTrackingCalibrated.IsChecked == true,
                TrackingMode = (string)_cmbTrackingMode.SelectedItem,
                ObjectTracker = _cmbObjectTracker.SelectedIndex == 1 ? "GPU" : "CPU",
                GroundPredictionEnabled = _chkGroundPrediction.IsChecked == true,
                CameraDelayEstimateMs = _cameraDelayMs,
                AirframeMask = _airframeMask,
                HorizontalFovDeg = (int)_numVisionFov.Value,
                PitchMinDeg = (int)_numVisionPitchMin.Value, PitchMaxDeg = (int)_numVisionPitchMax.Value,
                YawMinDeg = (int)_numVisionYawMin.Value, YawMaxDeg = (int)_numVisionYawMax.Value,
                PitchSign = _cmbVisionPitchSign.SelectedIndex == 1 ? -1 : 1,
                YawSign = _cmbVisionYawSign.SelectedIndex == 1 ? -1 : 1,
                TrackingMaxRateDegSec = (int)_numVisionRate.Value,
                ServoGimbalAxes = _editingGimbalAxes.Select(axis => axis.Copy()).ToList(),
            };
            input.SetLens(_lens);
            input.Validate();
            if (Config.VideoInputs.Any(other => !ReferenceEquals(other, _editingVideoInput) &&
                string.Equals(other.Name, input.Name, StringComparison.OrdinalIgnoreCase)))
            { throw new Newtonsoft.Json.JsonSerializationException("Video input names must be unique."); }
            int index = Config.VideoInputs.IndexOf(_editingVideoInput);
            bool wasActive = string.Equals(Config.SelectedVideoInputName, _editingVideoInput.Name, StringComparison.OrdinalIgnoreCase);
            Config.VideoInputs[index] = input;
            _editingVideoInput = input;
            if (wasActive) { Config.SelectedVideoInputName = input.Name; }
            _loadingVideo = true;
            try { _cmbVideoInputs.Items[index] = input; }
            finally { _loadingVideo = false; }
        }

        private void VideoInputSelectionChanged(object sender, EventArgs args)
        {
            if (_loadingVideo || _loadingAircraft) { return; }
            var next = _cmbVideoInputs.SelectedItem as VideoInputProfile;
            if (next == null || ReferenceEquals(next, _editingVideoInput)) { return; }
            try
            {
                SaveVideoInput();
                LoadVideoInput(next);
            }
            catch (Exception error)
            {
                _loadingVideo = true;
                _cmbVideoInputs.SelectedItem = _editingVideoInput;
                _loadingVideo = false;
                MessageBox.Show(this, error.Message, "Video input requires review", MessageBoxButtons.OK, MessageBoxIcon.Warning);
            }
        }

        private void AddVideoInput()
        {
            try
            {
                SaveVideoInput();
                int number = 1;
                while (Config.VideoInputs.Any(input => input.Name.Equals("Input " + number, StringComparison.OrdinalIgnoreCase)))
                { number++; }
                var added = new VideoInputProfile { Name = "Input " + number };
                Config.VideoInputs.Add(added);
                if (Config.VideoInputs.Count == 1) { Config.SelectedVideoInputName = added.Name; }
                LoadVideoSettings(added);
            }
            catch (Exception error)
            { MessageBox.Show(this, error.Message, "Video input requires review", MessageBoxButtons.OK, MessageBoxIcon.Warning); }
        }

        private void RemoveVideoInput()
        {
            if (_editingVideoInput == null) { return; }
            bool wasActive = string.Equals(Config.SelectedVideoInputName, _editingVideoInput.Name, StringComparison.OrdinalIgnoreCase);
            Config.VideoInputs.Remove(_editingVideoInput);
            if (wasActive) { Config.SelectedVideoInputName = Config.VideoInputs.FirstOrDefault()?.Name ?? ""; }
            LoadVideoSettings();
        }

        private TabPage CreatePreferencesTab()
        {
            var tab = CreateTabPage("Preferences");
            AddSection(tab, "Startup");
            _chkDebugMode = Add(tab, new CheckBox { Content = "Show startup diagnostics popup" });
            AddSection(tab, "Alerts");
            _chkAudioAlerts = Add(tab, new CheckBox { Content = "Enable audio alerts for critical warnings" });
            _chkAltitudeCallouts = Add(tab, new CheckBox { Content = "Speak altitude callouts in flight (Airbus-style)" });
            AddSection(tab, "Team");
            AddLine(tab, WpfUi.Action("Team repositories…", () =>
            {
                try { TeamRepositories(); }
                catch (Exception error) { MessageBox.Show(this, error.Message, "Team repositories", MessageBoxButtons.OK, MessageBoxIcon.Warning); }
            }));

            return tab;
        }
    }
}
