// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
// ============================================================
// NOMAD Mission Planner Plugin — Video & Plugin Router
// ============================================================
// Target: Mission Planner 1.3.x
//
// Video streaming (HUD overlay) and plugin-owned ground router
// management and observation for NOMAD.
// ============================================================

using System;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;
using System.Threading.Tasks;
using System.Windows.Forms;
using MissionPlanner;
using MissionPlanner.Utilities;

namespace NOMAD.MissionPlanner
{
    /// <summary>
    /// Video streaming and plugin-owned ground router management for NOMAD.
    /// </summary>
    public partial class NOMADPlugin
    {
        // ============================================================
        // Router Client Settings
        // ============================================================

        /// <summary>
        /// Bring the local status client in sync with the saved connection settings.
        /// </summary>
        private void ApplyRouterClientSettings(bool settingsChanged)
        {
            if (settingsChanged) { Guard.Try("Link router", UpdateConnectionManager, Guard.NotifyClick); }
            // _connectionManager may have been recreated or nulled above;
            // refresh the statics so the next MainSwitcher-created NOMAD
            // screen (and its Links view) sees the live instance instead of
            // the stale one captured at plugin load.
            NOMADMainScreen.SetStaticConfig(_config, _connectionManager);
        }

        private void UpdateConnectionManager()
        {
            if (!_config.RouterClientEnabled)
            {
                if (_connectionManager != null)
                {
                    // An open Link Status window shows only this router, so it would show "stopped" for the next one.
                    foreach (var window in Application.OpenForms.Cast<Form>()
                        .Where(form => form.Controls.OfType<LinkHealthPanel>().Any()).ToList()) { window.Close(); }
                    _connectionManager.StopMonitoring();
                    _connectionManager.Dispose();
                    _connectionManager = null;
                    Log.Info("Plugin router stopped");
                    NotificationService.Shared?.RemoveFailure(LinkNotices.Work);
                }
                return;
            }

            if (_connectionManager == null)
            {
                StartConnectionManager();
                Log.Info("Plugin router started");
                return;
            }

            _connectionManager.UpdateConfig(BuildLinkConfig());
            // The old router stopped, so its last notice is not true for the new links.
            ForgetLinkNotice(false);
            _connectionManager.StartMonitoring();
            Log.Info("Plugin router restarted");
        }

        // ============================================================
        // HUD Video Streaming
        // ============================================================

        /// <summary>
        /// Starts the configured camera/video stream on Mission Planner's HUD overlay.
        /// Uses the same GStreamer pipeline format as built-in HereLink support.
        /// </summary>
        public void StartHudVideo()
        {
            if (Host?.MainForm != null && Host.MainForm.InvokeRequired)
            {
                Host.MainForm.Invoke((Action)StartHudVideo);
                return;
            }
            if (_videoShutdown == null || _videoShutdown.IsCancellationRequested || _hudVideoStarted)
            {
                return;
            }
            var input = _config.SelectedVideoInput;
            if (input == null)
            {
                Log.Info("HUD video: no video URL configured");
                return;
            }
            bool started = Guard.Try("HUD video", () =>
            {
                string pipeline = BuildHudVideoPipeline(input);

                _hudVideo?.Dispose();
                var hud = global::MissionPlanner.GCSViews.FlightData.myhud;
                _hudVideo = new HudVideoPlayer((Control)(object)hud, frame => hud.bgimage = frame,
                    () => hud.bgimage, MediaWorkerPipeline.Create);
                _hudVideo.Start(pipeline, VideoPipeline.ShareKey(input));
            }, Guard.NotifyClick);
            if (!started) { StopHudVideo(); }
        }

        /// <summary>
        /// Stops the HUD video stream.
        /// </summary>
        public void StopHudVideo()
        {
            if (Host?.MainForm != null && Host.MainForm.InvokeRequired)
            {
                Host.MainForm.Invoke((Action)StopHudVideo);
                return;
            }
            var hud = _hudVideo;
            _hudVideo = null;
            // A failed stop can leave the last picture on the HUD, and it looks live, so the operator must know.
            Guard.Try("HUD video stop", () => hud?.Dispose(), Guard.NotifyClick);
        }

        /// <summary>
        /// Toggles HUD video on/off.
        /// </summary>
        public void ToggleHudVideo()
        {
            if (_hudVideoStarted)
            {
                StopHudVideo();
            }
            else if (_config.SelectedVideoInput == null)
            {
                NotificationService.Shared?.ShowFailure("HUD video", "HUD video did not start",
                    "No video input is selected. Configure one in Settings → Video.");
            }
            else
            {
                StartHudVideo();
            }
        }

        private bool SelectActiveVideoInput(NOMADConfig config, string name)
        {
            if (!IsActiveSession(_videoShutdown) || _savingSettings || !ReferenceEquals(config, _config) ||
                !config.VideoInputs.Exists(input => string.Equals(input.Name, name, StringComparison.OrdinalIgnoreCase)))
            { return false; }
            config.SelectedVideoInputName = name;
            GimbalJoystickWindow.CloseSingleton();
            GimbalController.ApplyProfile(config);
            bool changed = Guard.Try("HUD video", () => _hudVideo?.UpdateInput(
                BuildHudVideoPipeline(config.SelectedVideoInput),
                VideoPipeline.ShareKey(config.SelectedVideoInput)), Guard.NotifyClick);
            // The HUD must not show the old camera after the operator selected a different one.
            if (!changed) { StopHudVideo(); }
            NOMADMainScreen.RefreshVideoInputs();
            // Last, because it can wait for the disk.
            _profiles.SaveChoice("Camera changed.");
            return true;
        }

        // Changes the active camera (model choice, measured delay, airframe mask), then tries to save it. True when it changed.
        private async Task<bool> UpdateActiveVideoInput(NOMADConfig config, string inputName,
            Action<VideoInputProfile> change)
        {
            var input = config?.SelectedVideoInput;
            if (!IsActiveSession(_videoShutdown) || _savingSettings || !ReferenceEquals(config, _config) ||
                input == null || !string.Equals(input.Name, inputName, StringComparison.OrdinalIgnoreCase)) { return false; }
            NOMADProfiles snapshot = null;
            if (!Guard.Try("Video input change", () =>
            {
                snapshot = _profiles.Clone();
                change(snapshot.Selected.Config.SelectedVideoInput);
                snapshot.Selected.Config.SelectedVideoInput.Validate();
                change(input);
            }, Guard.NotifyClick)) { return false; }
            _savingSettings = true;
            await Task.Run(() => snapshot.SaveChoice("Camera settings changed."));
            _savingSettings = false;
            return true;
        }

        private static string BuildHudVideoPipeline(VideoInputProfile input)
        {
            return VideoPipeline.Build(input);
        }

        // ============================================================
        // Plugin Router
        // ============================================================

        /// <summary>
        /// Build the local endpoint settings for Mission Planner's router client.
        /// </summary>
        private MAVLinkConnectionManager.ConnectionConfig BuildLinkConfig()
        {
            return new MAVLinkConnectionManager.ConnectionConfig
            {
                RouterLocalPort = _config.RouterLocalPort,
                Links = _config.RouterLinks,
                PreferredLink = _config.RouterPreferredLink,
            };
        }

        private LinkNotices _linkNotices;

        private void ForgetLinkNotice(bool expected)
        {
            _linkNotices = new LinkNotices(expected);
            NotificationService.Shared?.RemoveFailure(LinkNotices.Work);
        }

        // For the plugin start: NOMAD continues without the router.
        private void InitializeConnectionManager() =>
            Guard.Try("Link router", StartConnectionManager, Guard.Notify);

        private void StartConnectionManager()
        {
            _connectionManager = new MAVLinkConnectionManager(BuildLinkConfig());
            _connectionManager.FailoverOccurred += OnLinkFailover;
            _linkNotices = new LinkNotices();
            _connectionManager.StatusUpdated += OnLinkStatus;
            _connectionManager.SelectedAircraft = () => OutputController.CurrentConnection()?.sysidcurrent ?? 0;
            // The last notice is about the aircraft that was selected before.
            _connectionManager.AircraftChanged += () => ForgetLinkNotice(true);
            _connectionManager.ActiveLinkChanged += (s, newLink) =>
            {
                Log.Info("Active link changed to " + LinkName(newLink));
            };
            _connectionManager.StartMonitoring();
        }

        // The Mission Planner message list has no lock, so the router thread does not write to it.
        private void OnLinkFailover(object sender, FailoverEventArgs change) =>
            Log.Info($"Link failover {LinkName(change.FromLink)} → {LinkName(change.ToLink)}: {change.Reason}");

        private string LinkName(string id) => id == LinkType.None ? "none" : _connectionManager?.LinkName(id) ?? id;

        // Runs on the router thread after each status tick.
        private void OnLinkStatus(string active, IReadOnlyCollection<string> heard) =>
            Guard.Try("Link monitoring", () => _linkNotices.Update(active, heard, LinkName), Guard.Notify);

        /// <summary>
        /// Shows the Link Health Panel in a separate window.
        /// </summary>
        private void ShowLinkHealthPanel()
        {
            if (!IsActiveSession(_videoShutdown)) { return; }
            if (Host?.MainForm != null && Host.MainForm.InvokeRequired)
            {
                Host.MainForm.BeginInvoke((MethodInvoker)delegate { ShowLinkHealthPanel(); });
                return;
            }

            Guard.Try("Link status window", () =>
            {
                if (_connectionManager == null)
                {
                    MessageBox.Show(Host.MainForm,
                        "Router disabled. Enable it in Settings → Links.",
                        "Links unavailable"
                    );
                    return;
                }

                var form = new NOMADForm
                {
                    Text = "NOMAD MAVLink Link Status",
                    Size = new Size(550, 650),
                    StartPosition = FormStartPosition.CenterParent,
                    MinimumSize = new Size(500, 500), Padding = new Padding(NOMADTheme.PAD),
                };

                var linkPanel = new LinkHealthPanel(_connectionManager, _config);
                linkPanel.Dock = DockStyle.Fill;
                form.Controls.Add(linkPanel);

                form.Show(Host.MainForm);
            }, Guard.NotifyClick);
        }

        /// <summary>
        /// Get the connection manager instance (for external access).
        /// </summary>
        public MAVLinkConnectionManager ConnectionManager => _connectionManager;
    }
}
