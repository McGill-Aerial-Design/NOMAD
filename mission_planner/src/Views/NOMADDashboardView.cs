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

        private const int SILENT_SECONDS = AircraftMessages.SILENT_SECONDS; // The same time as for the alert "Aircraft 1 Not Heard".

        internal void RefreshVideoInput() { _videoHost?.RefreshInput(); }

        public void UpdateData()
        {
            if (IsDisposed || !IsHandleCreated)
                return;
            UiAsync.RunSync(this, UpdateDataCore, "Dashboard update");
        }

        private void UpdateDataCore()
        {
            UpdateCard("Flight mode", _lblFlightMode, () => ShowValue(_lblFlightMode, (uint)MAVLink.MAVLINK_MSG_ID.HEARTBEAT,
                mav => UpdateFlightModeCard(mav.cs, MainV2.comPort.logreadmode), LastMode));
            UpdateCard("GPS", _lblGpsFix, () => ShowValue(_lblGpsFix, (uint)MAVLink.MAVLINK_MSG_ID.GPS_RAW_INT,
                mav => UpdateGpsCard(mav.cs), mav => Last(GpsText(mav.cs))));
            UpdateCard("Battery", _lblBattery, () => ShowValue(_lblBattery, AircraftMessages.BatteryKey(1),
                mav => UpdateBatteryCard(BatteryHealth.Read(mav, 1)),
                mav => Last(BatteryHealth.Read(mav, 1) is BatteryStatus battery ? $"{battery.Voltage:F1}V" : null)));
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

        // Mission Planner keeps the last values of a message that stopped, and of an aircraft that is silent or not connected.
        // They are not the state now, so a card then says that the state is not known, in the neutral color. The alerts use
        // the same age of the message.
        private void ShowValue(TextBlock card, uint message, Action<MAVState> now, Func<MAVState, string> last)
        {
            var link = MainV2.comPort;
            var mav = link?.MAV;
            // A paused log playback also has no new packets.
            if (mav?.cs?.connected == true && (link.logreadmode || (Heard(mav) && _notificationService.IsNew(link, mav, message))))
            { now(mav); return; }
            bool never = mav?.cs == null || mav.lastvalidpacket == default;
            card.Text = !never ? last(mav) :
                ReferenceEquals(card, _lblFlightMode) && mav?.cs?.connected != true ? "Not connected" : "Unknown";
            card.Foreground = WpfTheme.SecondaryText;
        }

        private static bool Heard(MAVState mav)
        {
            // First the packet: a newer one can come between the two reads.
            var packet = mav.lastvalidpacket;
            double age = (DateTime.UtcNow - packet).TotalSeconds;
            return mav.cs.connected && age >= 0 && age < SILENT_SECONDS;
        }

        private static string Last(string value) => string.IsNullOrEmpty(value) ? "Unknown" : "Unknown · last " + value;

        private static string LastMode(MAVState mav)
        {
            if (Heard(mav)) { return Last(mav.cs.mode); } // Only the heartbeat stopped.
            string time = mav.lastvalidpacket.ToLocalTime().ToString("HH:mm:ss");
            string mode = string.IsNullOrEmpty(mav.cs.mode) ? "" : " · last " + mav.cs.mode;
            return (mav.cs.connected ? "Not heard since " : "Not connected · last data ") + time + mode;
        }

        private void UpdateFlightModeCard(CurrentState cs, bool playback)
        {
            // The header shows the arm state of a live aircraft. This card is slower, so the two could disagree. A log playback has
            // no live aircraft, so the header says nothing about it.
            _lblFlightMode.Text = (cs.mode ?? "UNKNOWN") + (playback && cs.armed ? " · ARMED" : "");
            _lblFlightMode.Foreground = WpfTheme.Text;
        }

        private static string GpsText(CurrentState cs)
        {
            string fix = (int)cs.gpsstatus switch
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
            return $"{fix} ({cs.satcount} sats)";
        }

        private void UpdateGpsCard(CurrentState cs)
        {
            int gpsFix = (int)cs.gpsstatus;
            _lblGpsFix.Text = GpsText(cs);
            _lblGpsFix.Foreground = gpsFix >= 3
                ? WpfTheme.Success
                : (gpsFix >= 1 ? WpfTheme.Warning : WpfTheme.Error);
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
