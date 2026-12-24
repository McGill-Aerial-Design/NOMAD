// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
// ============================================================
// NOMAD Mission Planner Plugin
// ============================================================
// Target: Mission Planner 1.3.x
//
// Features:
// - Full-page NOMAD control interface with tabs
// - Embedded video streaming
// - Native Mission Planner gimbal controls
// - Plugin-owned ground router
// - Saved payload mappings and native controls with local input interlocks
// ============================================================

using System;
using System.Drawing;
using System.IO;
using System.Threading.Tasks;
using System.Windows.Forms;
using MissionPlanner;
using MissionPlanner.Plugin;
using MissionPlanner.Utilities;

namespace NOMAD.MissionPlanner
{
    /// <summary>
    /// Main NOMAD plugin class implementing Mission Planner Plugin interface.
    /// </summary>
    public partial class NOMADPlugin : Plugin
    {
        // Plugin metadata
        public override string Name => "NOMAD Control";
        public override string Version => NomadRelease.Version;
        public override string Author => "McGill Aerial Design";

        // Plugin state
        private NOMADConfig _config;
        private NOMADProfiles _profiles;
        private NotificationService _notificationService;
        private FenceSetupInput _fenceSetupInput;
        private TerminationController _termination;
        private MAVLinkConnectionManager _connectionManager;  // Plugin-owned router
        private NomadJoystickService _joystickService;        // Physical joysticks → gimbal + camera tilt
        private GimbalArrowKeyFilter _gimbalArrowKeyFilter;    // Mission Planner-wide arrow key nudges
        private Form _popOutForm;                             // Pop-out window for NOMAD screen
        private HudVideoPlayer _hudVideo;
        private bool _hudVideoStarted => _hudVideo?.IsActive == true;
        private System.Threading.CancellationTokenSource _videoShutdown;
        private SimulationSession _simulationSession;
        private bool _screenRegistered = false;               // Track if NOMAD screen is registered with MainSwitcher

        // ============================================================
        // Plugin Lifecycle
        // ============================================================

        /// <summary>
        /// Called when plugin is loaded.
        /// </summary>
        public override bool Init()
        {
            try
            {
                loopratehz = 1;
                ShutdownVideo();
                MediaWorkerHost.RequestStart();
                _simulationSession?.Dispose(); _simulationSession = null;
                NOMADMainScreen.SetSimulationFactory(() => _simulationSession ?? (_simulationSession = new SimulationSession()));
                _fenceSetupInput = new FenceSetupInput();
                NOMADMainScreen.SetFenceSetupInput(_fenceSetupInput);
                _videoShutdown = new System.Threading.CancellationTokenSource();
                NOMADMainScreen.SetVideoShutdown(_videoShutdown.Token, ShowSettings);
                NOMADMainScreen.SetVideoInputSelection(SelectActiveVideoInput);
                NOMADMainScreen.SetVideoInputUpdate(UpdateActiveVideoInput);
                WarnIfUntestedMissionPlannerVersion();

                // Load configuration
                _profiles = NOMADProfiles.Load();
                _config = _profiles.Selected.Config;

                GimbalController.ApplyProfile(_config);
                OutputController.Initialize(_config);
                _termination = new TerminationController(_config);
                NOMADMainScreen.SetTerminationController(_termination);
                PayloadController.ApplyProfile(_config);
                WatchConnection();
                if (Host?.MainForm != null) { Host.MainForm.FormClosed += OnHostClosed; }

                // Notification service runs plugin-wide so battery / GPS
                // alerts (including audio + TTS) fire regardless of which NOMAD tab
                // is open — and even when the user is on a non-NOMAD MP screen.
                LinkPackets.Watch(MainV2.comPort);
                _notificationService = new NotificationService();
                NotificationService.Shared = _notificationService;
                _notificationService.StartMonitoring();

                // Toast overlay: warnings pop bottom-right
                // on every MP page, not just inside the NOMAD screen.
                NotificationToast.Attach(_notificationService, Host?.MainForm);
                CheckProfileFile();
                // Apply saved audio preferences (master mute, altitude callouts)
                // before anything speaks.
                AudioAlerts.ApplyConfig(_config);

                // Startup chime + spoken welcome (fires once per process).
                AudioAlerts.PlayWelcomeOnce();

                // Initialize the plugin-owned ground router
                if (_config.RouterClientEnabled)
                {
                    InitializeConnectionManager();
                }

                // Capture arrow keys at the application message-pump level so
                // focused buttons, grids, and non-NOMAD views cannot consume them
                // while the operator has enabled gimbal keyboard control.
                _gimbalArrowKeyFilter = new GimbalArrowKeyFilter(_profiles) { CanSave = () => !_savingSettings };

                // Physical joystick service — starts only if either channel is enabled in config.
                NomadActions.Run = EmbeddedVideoPlayer.RunInputAction;
                _joystickService = new NomadJoystickService(_config);
                if (_joystickService.NeedsToRun())
                {
                    try
                    {
                        _joystickService.Start();
                    }
                    catch (Exception ex) { Log.Error($"Joystick service start failed — {ex.Message}"); }
                }

                // Menu entries (FlightData right-click + main menu bar) are
                // built in NOMADPlugin.Startup.cs.
                AddFlightDataMenuItems();
                AddMainMenuItems();
                ApplyFlightLogSettings();

                // Keep startup non-blocking; show popup only in DebugMode
                if (_config.DebugMode)
                {
                    Host?.MainForm?.BeginInvoke((MethodInvoker)delegate
                    {
                        CustomMessageBox.Show(
                            $"NOMAD v{Version} loaded (debug mode).",
                            "NOMAD"
                        );
                    });
                }

                return true;
            }
            catch (Exception ex)
            {
                Exit();
                CustomMessageBox.Show($"NOMAD Plugin failed to load: {ex.Message}", "Error");
                return false;
            }
        }

        /// <summary>
        /// Called when FlightData tab is first shown.
        /// </summary>
        public override bool Loaded()
        {
            try
            {
                if (_videoShutdown == null || _videoShutdown.IsCancellationRequested)
                {
                    return false;
                }
                var videoToken = _videoShutdown.Token;
                // Ensure UI setup runs on the UI thread
                if (Host?.MainForm != null && Host.MainForm.InvokeRequired)
                {
                    Host.MainForm.BeginInvoke((MethodInvoker)delegate
                    {
                        if (!videoToken.IsCancellationRequested)
                        {
                            Loaded();
                        }
                    });
                    return true;
                }

                // Register NOMAD as a top-level screen (no quick tab - use pop-out instead)
                Guard.Try("NOMAD page registration", RegisterNomadScreen, Guard.Notify);
                AttachFlightDataPins();

                // Auto-start HUD video if configured
                if (_config.AutoStartHudVideo && !_hudVideoStarted)
                {
                    StartHudVideo();
                }

                return true;
            }
            catch (Exception ex)
            {
                Log.Error($"Failed to create UI — {ex.Message}");
                return false;
            }
        }

        // The open link, and the check of the profile file for it. Null without an open link.
        private object _checkedLink;
        private Task<bool> _fileCheck;

        private Task<bool> CheckProfileFile()
        {
            var profiles = _profiles;
            return profiles?.CheckFile(() => ReferenceEquals(profiles, _profiles)) ?? Task.FromResult(false);
        }

        /// <summary>
        /// Called periodically during FlightData updates.
        /// </summary>
        public override bool Loop()
        {
            OutputController.RefreshConnection();
            _termination?.UpdateBinding();
            var flights = CurrentFlights();
            flights?.Update(FlightSample.Read(MainV2.Comports.ToArray(), MainV2.comPort, flights.Recorded), _config);
            var link = MainV2.comPort?.BaseStream;
            if (link?.IsOpen != true) { _checkedLink = null; }
            // Again after a check that could not read the file.
            else if (!ReferenceEquals(link, _checkedLink) || _fileCheck.IsCompleted && !_fileCheck.Result)
            { _checkedLink = link; _fileCheck = CheckProfileFile(); }
            return true;
        }

        /// <summary>
        /// Called when plugin is unloaded.
        /// </summary>
        private void OnHostClosed(object sender, FormClosedEventArgs args) { Exit(); }

        // Mission Planner runs Exit on its plugin thread, waits for it and then closes the link.
        private const int FlightHoldMilliseconds = 500;

        public override bool Exit()
        {
            FlightCommand.Close(_config, FlightHoldMilliseconds);
            AudioAlerts.Shutdown();
            if (Host?.MainForm != null) { Host.MainForm.FormClosed -= OnHostClosed; }
            StopCustomControls();
            CurrentFlights()?.Dispose(); _flights = null;
            NOMADMainScreen.SetSimulationFactory(null);
            _simulationSession?.Dispose(); _simulationSession = null;
            ShutdownVideo(true);
            _profiles?.EndSaves();
            NOMADMainScreen.SetFenceSetupInput(null);
            _fenceSetupInput = null;
            try
            {
                // Unhook the toast overlay before the service goes away
                NotificationToast.Detach();

                // Stop notification service
                if (NotificationService.Shared == _notificationService) NotificationService.Shared = null;
                _notificationService?.StopMonitoring();
                _notificationService?.Dispose();
                _notificationService = null;

                // Stop connection manager monitoring
                _connectionManager?.StopMonitoring();
                _connectionManager?.Dispose();
                _connectionManager = null;



                if (_popOutForm != null && !_popOutForm.IsDisposed)
                {
                    _popOutForm.Dispose();
                    _popOutForm = null;
                }

            }
            catch
            {
                // ignore disposal errors
            }

            return true;
        }

        // ============================================================
        // ============================================================

        // Screen registration and pop-out hosting live in NOMADPlugin.Screens.cs.

        internal static void WatchConnection()
        {
            // First, so that the status says why the flight command ended.
            OutputController.ConnectionChanged += FlightCommand.OnConnectionChanged;
            OutputController.ConnectionChanged += GimbalController.InvalidateInput;
            GimbalController.InputRefused += OnGimbalRefused;
            // For the whole life of the plugin: a page exists only while the operator looks at it.
            LinkPackets.Received += ArmReader.Receive;
        }

        // Shows each time: the notification of the last click replaces the one before.
        private static void OnGimbalRefused(string reason) =>
            NotificationService.Shared?.ShowFailure("Gimbal", "Check the gimbal", reason);

        private void StopCustomControls()
        {
            RemoveMainMenu();
            RemoveFlightDataMenuItems();
            try { FlightDataPins.Detach(); }
            catch (Exception error) { Log.Warn("Flight Data pin cleanup failed: " + error.Message); }
            _termination?.Dispose();
            _termination = null;
            NOMADMainScreen.SetTerminationController(null);
            GimbalJoystickWindow.SaveLastRate();
            try { _gimbalArrowKeyFilter?.Dispose(); }
            catch (Exception error) { Log.Warn("Keyboard cleanup failed: " + error.Message); }
            _gimbalArrowKeyFilter = null;
            try { GimbalJoystickWindow.CloseSingleton(); }
            catch (Exception error) { Log.Warn("Gimbal window cleanup failed: " + error.Message); }
            try { _joystickService?.Dispose(); }
            catch (Exception error) { Log.Warn("Joystick cleanup failed: " + error.Message); }
            _joystickService = null;
            NomadActions.Run = null;
            OutputController.ConnectionChanged -= FlightCommand.OnConnectionChanged;
            OutputController.ConnectionChanged -= GimbalController.InvalidateInput;
            GimbalController.InputRefused -= OnGimbalRefused;
            LinkPackets.Received -= ArmReader.Receive;
            OutputController.Shutdown();
            PayloadController.Shutdown();
        }

        private bool IsActiveSession(System.Threading.CancellationTokenSource session)
        {
            return session != null && ReferenceEquals(session, _videoShutdown) && !session.IsCancellationRequested;
        }

        private void PauseCustomInputs()
        {
            _joystickService?.Stop();
            GimbalJoystickWindow.CloseSingleton();
            _gimbalArrowKeyFilter?.Dispose();
            _gimbalArrowKeyFilter = null;
        }

        // Settings is modal and pauses the joystick, so the operator could not stop the aircraft while it is open.
        private static bool FlightCommandBlocksSettings()
        {
            string command = FlightCommand.ActiveName;
            if (command == null) { return false; }
            ShowSettingsToast("Settings did not open", "Stop " + command + " first. Then open Settings.");
            return true;
        }

        // Not a message box: that also blocks the stop button.
        private static void ShowSettingsToast(string title, string message) => NotificationToast.ShowToast(new Notification
        { Severity = NotificationSeverity.Warning, Category = NotificationCategory.System, Title = title, Message = message });

        private bool _savingSettings;
        private async void ShowSettings()
        {
            var session = _videoShutdown;
            if (!IsActiveSession(session)) { return; }
            if (_savingSettings)
            {
                ShowSettingsToast("Settings is not open yet", "NOMAD first completes the last save and the payload commands.");
                return;
            }
            if (FlightCommandBlocksSettings()) { return; }
            GimbalJoystickWindow.SaveRate();
            _savingSettings = true;
            var previousConfig = _config;
            var previousService = _joystickService;
            var previousOwner = PayloadController.Current;
            bool inputStopped = false;
            try
            {
                // The draft comes after each save that waits, and the disk can stop for a long time. The joystick, the gimbal
                // and the payloads work until the draft is here.
                SettingsDraft draft = null;
                var reading = Guard.TryAsync("Settings", async () => draft = await _profiles.Draft(), Guard.NotifyClick);
                bool late = await Task.WhenAny(reading, Task.Delay(3000)) != reading;
                if (!IsActiveSession(session)) { return; }
                if (late)
                {
                    NotificationService.Shared?.ShowFailure("Settings", "Settings did not open",
                        "NOMAD still saves the last change, because the disk is slow. Try again.");
                    return;
                }
                if (draft == null) { return; }
                await (PayloadController.Current?.WaitForPendingAsync() ?? Task.CompletedTask);
                // A command can start during each wait.
                if (!IsActiveSession(session) || FlightCommandBlocksSettings()) { return; }
                inputStopped = true;
                PauseCustomInputs();
                // The pause can send Safe. A flight command needs the stop button of the joystick, so it ends this wait.
                var safe = PayloadController.Current?.WaitForPendingAsync() ?? Task.CompletedTask;
                while (!safe.IsCompleted && FlightCommand.ActiveName == null) { await Task.WhenAny(safe, Task.Delay(50)); }
                if (!IsActiveSession(session) || FlightCommandBlocksSettings()) { return; }
                NotificationService.Shared?.RemoveFailure("Settings");
                GimbalJoystickWindow.CopyUnsavedRate(_config, draft.HasAircraft ? draft.Profiles.Selected.Config : null);
                if (MainV2.comPort?.BaseStream?.IsOpen == true) { draft.Notice = draft.Connected + draft.Notice; }
                using (var form = new NOMADSettingsForm(draft, _config))
                {
                    bool connectionChanged = false;
                    form.FormClosing += (sender, args) =>
                    {
                        if (form.DialogResult != DialogResult.OK) { return; }
                        if (!IsActiveSession(session)) { form.DialogResult = DialogResult.Cancel; return; }
                        try
                        {
                            connectionChanged = form.Profiles.SaveForConnection(_profiles,
                                MainV2.comPort?.BaseStream?.IsOpen == true);
                        }
                        catch (Exception ex)
                        {
                            args.Cancel = true;
                            form.DialogResult = DialogResult.None;
                            MessageBox.Show(form, ex.Message, "Aircraft profiles were not saved",
                                MessageBoxButtons.OK, MessageBoxIcon.Error);
                        }
                    };
                    bool saved = form.ShowDialog() == DialogResult.OK;
                    if (!IsActiveSession(session)) { return; }
                    if (!saved) { _ = CheckProfileFile(); return; }
                    FlightCommand.EndCurrent("Settings saved");
                    // Without these versions, the team window asks to compare again. The profiles are already safe.
                    try { form.SaveTeamVersions(); }
                    catch (Exception error) { Log.Error("Team versions were not saved: " + error.Message); }
                    bool hudVideo = _hudVideoStarted;
                    StopHudVideo();
                    GimbalJoystickWindow.CloseSingleton();
                    _gimbalArrowKeyFilter?.Dispose();
                    _profiles = form.Profiles;
                    _config = _profiles.Selected.Config;
                    GimbalController.ApplyProfile(_config);
                    if (connectionChanged) { OutputController.Initialize(_config); }
                    else { OutputController.UpdateSettings(_config); }
                    _termination?.Dispose();
                    _termination = new TerminationController(_config);
                    NOMADMainScreen.SetTerminationController(_termination);
                    PayloadController.ApplyProfile(_config);
                    _gimbalArrowKeyFilter = new GimbalArrowKeyFilter(_profiles) { CanSave = () => !_savingSettings };
                    AudioAlerts.ApplyConfig(_config);
                    ApplyRouterClientSettings(connectionChanged);
                    if (hudVideo && _config.SelectedVideoInput != null) { StartHudVideo(); }
                    try
                    {
                        _joystickService?.UpdateConfig(_config);
                    }
                    catch (Exception ex) { Log.Error($"Joystick restart failed — {ex.Message}"); }
                }
            }
            finally
            {
                if (inputStopped && IsActiveSession(session) && ReferenceEquals(previousConfig, _config) &&
                    ReferenceEquals(previousService, _joystickService) && OutputController.IsCurrentProfile(previousConfig) &&
                    ReferenceEquals(previousOwner, PayloadController.Current))
                {
                    _gimbalArrowKeyFilter?.Dispose();
                    _gimbalArrowKeyFilter = new GimbalArrowKeyFilter(_profiles) { CanSave = () => !_savingSettings };
                    try { previousService?.RestartWithConfig(); }
                    catch (Exception error) { Log.Error("Previous joystick restart failed: " + error.Message); }
                }
                if (IsActiveSession(session)) { ApplyFlightLogSettings(); }
                _savingSettings = false;
            }
        }
    }
}
