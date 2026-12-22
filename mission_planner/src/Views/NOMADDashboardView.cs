// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
// ============================================================
// NOMAD Dashboard View - Main Overview Panel
// ============================================================
// Compact operator dashboard for flight state, safety, links, notifications,
// and the configured direct RTSP preview.
// ============================================================

using System;
using System.Windows.Forms;
using MissionPlanner;
using TextBlock = System.Windows.Controls.TextBlock;

namespace NOMAD.MissionPlanner
{
    public partial class NOMADDashboardView : NOMADViewBase, IUpdatableView
    {
        private readonly MAVLinkConnectionManager _connectionManager;
        private readonly NOMADConfig _config;
        private readonly System.Threading.CancellationToken _videoShutdown;
        private readonly Func<IVideoPipeline> _createPipeline;
        private readonly bool _ownsNotificationService;

        private TextBlock _lblFlightMode;
        private TextBlock _lblGpsFix;
        private TextBlock _lblBattery;
        private TextBlock _lblLinks;
        private TextBlock _lblGimbalCommand;

        private VideoInputPlayer _videoHost;
        private TerminationWidget _terminationWidget;

        private NotificationService _notificationService;
        private NotificationPanel _notificationPanel;

        public NotificationService NotificationService => _notificationService;

        public NOMADDashboardView(NOMADConfig config, MAVLinkConnectionManager connectionManager,
            System.Threading.CancellationToken videoShutdown)
            : this(config, connectionManager, videoShutdown, MediaWorkerPipeline.Create) { }

        internal NOMADDashboardView(NOMADConfig config, MAVLinkConnectionManager connectionManager,
            System.Threading.CancellationToken videoShutdown, Func<IVideoPipeline> createPipeline)
        {
            _videoShutdown = videoShutdown;
            _createPipeline = createPipeline;
            _config = config ?? new NOMADConfig();
            _connectionManager = connectionManager;
            _notificationService = NotificationService.Shared;
            _ownsNotificationService = _notificationService == null;
            if (_notificationService == null)
            {
                _notificationService = new NotificationService();
                _notificationService.StartMonitoring();
            }

            InitializeUI();
        }

        internal void RefreshVideoInput() { _videoHost?.RefreshInput(); }

        public void UpdateData()
        {
            if (IsDisposed || !IsHandleCreated)
                return;
            UiAsync.RunSync(this, UpdateDataCore, "Dashboard update");
        }

        private void UpdateDataCore()
        {
            UpdateCard("Flight mode", _lblFlightMode, () => UpdateFlightModeCard(ConnectedAircraft()?.cs));
            UpdateCard("GPS", _lblGpsFix, () => UpdateGpsCard(ConnectedAircraft()?.cs));
            UpdateCard("Battery", _lblBattery, UpdateBattery);
            UpdateCard("Links", _lblLinks, UpdateLinksCard);
            UpdateCard("Gimbal", _lblGimbalCommand, UpdateGimbalCard);
            Guard.Try("Dashboard video input", RefreshVideoInput, Guard.Notify);
            Guard.Try("Termination status", () => _terminationWidget?.RefreshStatus(), Guard.Notify);
        }

        // An old value looks live, so a card that cannot update says so. The other cards still update.
        private static void UpdateCard(string name, TextBlock value, Action update) =>
            Guard.Try(name + " card", update, (work, error) =>
            {
                value.Text = "Unavailable";
                value.Foreground = WpfTheme.Error;
            });

        // Null when the selected aircraft is not connected.
        private static MAVState ConnectedAircraft()
        {
            var mav = MainV2.comPort?.MAV;
            return mav?.cs?.connected == true ? mav : null;
        }

        private void UpdateFlightModeCard(CurrentState cs)
        {
            if (cs == null)
            {
                _lblFlightMode.Text = "DISCONNECTED";
                _lblFlightMode.Foreground = WpfTheme.Error;
                return;
            }
            // Only the header shows the arm state. This card is slower, so the two could disagree.
            _lblFlightMode.Text = cs.mode ?? "UNKNOWN";
            _lblFlightMode.Foreground = WpfTheme.Text;
        }

        private void UpdateGpsCard(CurrentState cs)
        {
            if (cs == null)
            {
                _lblGpsFix.Text = "No telemetry";
                _lblGpsFix.Foreground = WpfTheme.SecondaryText;
                return;
            }
            int gpsFix = (int)cs.gpsstatus;
            string gpsText = gpsFix switch
            {
                0 => "No GPS",
                1 => "No Fix",
                2 => "2D Fix",
                3 => "3D Fix",
                4 => "DGPS",
                5 => "RTK Float",
                6 => "RTK Fixed",
                _ => "Unknown",
            };
            _lblGpsFix.Text = $"{gpsText} ({cs.satcount} sats)";
            _lblGpsFix.Foreground = gpsFix >= 3
                ? WpfTheme.Success
                : (gpsFix >= 1 ? WpfTheme.Warning : WpfTheme.Error);
        }

        private void UpdateBattery()
        {
            var mav = ConnectedAircraft();
            if (mav == null)
            {
                _lblBattery.Text = "--.- V";
                _lblBattery.Foreground = WpfTheme.SecondaryText;
                return;
            }
            UpdateBatteryCard(BatteryHealth.Read(mav, 1));
        }

        private void UpdateBatteryCard(BatteryStatus battery)
        {
            if (battery == null)
            {
                _lblBattery.Text = "Battery unavailable";
                _lblBattery.Foreground = WpfTheme.SecondaryText;
                return;
            }

            _lblBattery.Text = battery.HasRemainingCapacity
                ? $"{battery.Voltage:F1}V · {battery.RemainingMah:F0} mAh"
                : $"{battery.Voltage:F1}V";
            _lblBattery.Foreground = battery.Severity == 2
                ? WpfTheme.Error
                : (battery.Severity == 1 ? WpfTheme.Warning :
                    (battery.ThresholdsFromVehicle ? WpfTheme.Success : WpfTheme.SecondaryText));
        }

        private void UpdateLinksCard()
        {
            if (_connectionManager == null)
            {
                _lblLinks.Text = "Router unavailable";
                _lblLinks.Foreground = WpfTheme.SecondaryText;
                return;
            }

            _lblLinks.Text = _connectionManager.GetStatusSummary();
            // Retained active IDs can outlive fresh management data; keep this summary neutral.
            _lblLinks.Foreground = WpfTheme.Text;
        }

        private void UpdateGimbalCard()
        {
            _lblGimbalCommand.Text = GimbalController.LastCommandStatus;
            _lblGimbalCommand.Foreground = WpfTheme.SecondaryText;
        }

        protected override void Dispose(bool disposing)
        {
            if (disposing)
            {
                // WPF children: WinForms does not dispose them.
                _videoHost?.Dispose();
                _terminationWidget?.Dispose();
                _notificationPanel?.Dispose();
                if (_ownsNotificationService && _notificationService != null)
                {
                    _notificationService.StopMonitoring();
                    _notificationService.Dispose();
                }
                _notificationService = null;
            }
            base.Dispose(disposing);
        }
    }
}
