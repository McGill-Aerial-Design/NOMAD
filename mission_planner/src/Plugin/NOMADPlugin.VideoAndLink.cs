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
                    _connectionManager.StopMonitoring();
                    _connectionManager.Dispose();
                    _connectionManager = null;
                    Log.Info("Plugin router stopped");
                    NotificationService.Shared?.RemoveFailure(LinkNotice);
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
            // The old router stopped, so its last change is not true for the new links.
            NotificationService.Shared?.RemoveFailure(LinkNotice);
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
            string previous = config.SelectedVideoInputName;
            config.SelectedVideoInputName = name;
            if (!Guard.Try("Video input selection", _profiles.Save, (work, error) =>
            {
                config.SelectedVideoInputName = previous;
                Guard.NotifyClick(work, error);
            })) { return false; }
            GimbalJoystickWindow.CloseSingleton();
            GimbalController.ApplyProfile(config);
            bool changed = Guard.Try("HUD video", () => _hudVideo?.UpdateInput(
                BuildHudVideoPipeline(config.SelectedVideoInput),
                VideoPipeline.ShareKey(config.SelectedVideoInput)), Guard.NotifyClick);
            // The HUD must not show the old camera after the operator selected a different one.
            if (!changed) { StopHudVideo(); }
            return true;
        }

        // Saves one change to the active camera (model choice, measured delay) and applies it only after the save.
        private async Task<bool> UpdateActiveVideoInput(NOMADConfig config, string inputName,
            Action<VideoInputProfile> change)
        {
            var input = config?.SelectedVideoInput;
            if (!IsActiveSession(_videoShutdown) || _savingSettings || !ReferenceEquals(config, _config) ||
                input == null || !string.Equals(input.Name, inputName, StringComparison.OrdinalIgnoreCase)) { return false; }
            var session = _videoShutdown;
            _savingSettings = true;
            bool saved = false;
            await Guard.TryAsync("Video input change", async () =>
            {
                var snapshot = _profiles.Clone();
                change(snapshot.Selected.Config.SelectedVideoInput);
                snapshot.Selected.Config.SelectedVideoInput.Validate();
                await Task.Run(() => snapshot.Save());
                if (!IsActiveSession(session) || !ReferenceEquals(config, _config) ||
                    !ReferenceEquals(input, config.SelectedVideoInput)) { return; }
                change(input);
                saved = true;
            }, Guard.NotifyClick);
            _savingSettings = false;
            return saved;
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

        private const string LinkNotice = "Link failover";

        // For the plugin start: NOMAD continues without the router.
        private void InitializeConnectionManager() =>
            Guard.Try("Link router", StartConnectionManager, Guard.Notify);

        private void StartConnectionManager()
        {
            _connectionManager = new MAVLinkConnectionManager(BuildLinkConfig());
            _connectionManager.FailoverOccurred += OnLinkFailover;
            _connectionManager.ActiveLinkChanged += (s, newLink) =>
            {
                Log.Info($"Active link changed to {newLink}");
            };
            _connectionManager.StartMonitoring();
        }

        // Runs on the router thread. The Mission Planner message list has no lock, so only NOMAD notifications show the
        // change. The newest change replaces the one before it, because an old active link is false information.
        private static void OnLinkFailover(object sender, FailoverEventArgs change)
        {
            Log.Info($"Link failover {change.FromLink} → {change.ToLink}: {change.Reason}");
            // The log has the change already, and the Links page shows it.
            Guard.Try("Link failover notice", () => ShowLinkChange((MAVLinkConnectionManager)sender, change), Guard.LogOnly);
        }

        // The router starts with a link that can be closed or silent. Its loss is not a warning before a link had data.
        private static void ShowLinkChange(MAVLinkConnectionManager manager, FailoverEventArgs change)
        {
            var used = manager.LinkStatistics.Where(link => link.PacketsReceived + link.PacketsDuplicate > 0)
                .Select(link => link.Type).ToList();
            bool lost = change.Reason == GroundLinkRouter.LinkLost;
            if (lost && used.Count == 0) { return; }
            void Show(string title, string message, NotificationSeverity severity) =>
                NotificationService.Shared?.ShowFailure(LinkNotice, title, message, severity);
            if (change.ToLink == LinkType.None)
            { Show("No active link", change.FromLink + " unavailable", NotificationSeverity.Warning); }
            else if (lost && used.Contains(change.FromLink))
            { Show($"{change.FromLink} unavailable. Active link: {change.ToLink}", change.Reason, NotificationSeverity.Warning); }
            else if (lost) { Show("Link connected: " + change.ToLink, "", NotificationSeverity.Info); }
            else { Show("Active link: " + change.ToLink, change.Reason, NotificationSeverity.Info); }
        }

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
