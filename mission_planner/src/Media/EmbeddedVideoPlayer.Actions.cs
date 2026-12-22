// SPDX-License-Identifier: Apache-2.0
using System;
using System.Linq;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Controls.Primitives;

namespace NOMAD.MissionPlanner
{
    // Joystick buttons and switches for the Video page. Each one clicks the button on the page, so the same conditions apply.
    public partial class EmbeddedVideoPlayer
    {
        internal static void RunInputAction(string action, bool? on)
        {
            Log.Info("Joystick action " + action + (on == null ? "" : on.Value ? " on" : " off"));
            switch (action)
            {
                case "nomad:center": _ = ReportGimbalAsync(action, GimbalController.RequestScreenTargetAsync(0, 0, 0)); return;
                case "nomad:down": _ = ReportGimbalAsync(action, GimbalController.LookDownAsync()); return;
                case NomadActions.StopFollowing: foreach (var player in Hosts.ToList()) { player.StopFollowing(); } return;
            }
            string refusal = GoToHost == null ? "Open the NOMAD Video page first." : GoToHost.PressFor(action, on);
            if (refusal == null) { return; }
            Refuse(action, refusal); GoToHost?.SetTrackingStatus(refusal);
        }

        // The answer comes from the aircraft and can be late, so this does not wait for the UI thread.
        private static async Task ReportGimbalAsync(string action, Task<GimbalRequestResult> request)
        {
            try
            {
                var result = await request.ConfigureAwait(false);
                if (!result.Submitted) { Refuse(action, result.Message); }
            }
            catch (Exception error) { Refuse(action, error.Message); }
        }

        private static void Refuse(string action, string reason)
        {
            string name = NomadActions.All.First(item => item.Id == action).Label;
            NotificationService.Shared?.AddNotification(NotificationSeverity.Warning, NotificationCategory.System, name, reason);
            Log.Warn("Joystick action " + action + " refused: " + reason);
        }

        private void StopFollowing()
        {
            StopGoTo("operator stop");
            StopFlyFollow("operator stop");
            StopTracking();
            UpdateVisionStatus();
        }

        // Returns null, or why nothing happened.
        private string PressFor(string action, bool? on)
        {
            switch (action)
            {
                case "nomad:track": return Press(_trackButton, IsTracking, on);
                case "nomad:clear": return Press(_clearAreaButton);
                case "nomad:detect": return Press(_detectButton, _session.DetectionEnabled, on);
                case "nomad:autofollow": return Press(VideoControls.AutoFollowButton, _autoFollow, on);
                case "nomad:depth": return Press(VideoControls.DepthButton, _session.DepthEnabled, on);
                case "nomad:depthmap": return Press(VideoControls.DepthMapButton, _showDepthMap, on);
                case "nomad:geo": if (!_geoOn) { BeginGeo(); } return Press(VideoControls.GeoFreezeButton);
                case "nomad:snapshot": return Press(VideoControls.SnapshotButton);
                case "nomad:play": return Press(VideoControls.PlayButton, _playbackRequested, on);
                default: return Press(VideoControls.FullscreenButton);
            }
        }

        private static string Press(Button button, bool now = false, bool? wanted = null)
        {
            if (wanted == now) { return null; }
            if (!button.IsEnabled) { return button.ToolTip as string ?? "This is not available now."; }
            button.RaiseEvent(new RoutedEventArgs(ButtonBase.ClickEvent));
            return null;
        }
    }
}
