// SPDX-License-Identifier: Apache-2.0
using System;
using System.Linq;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Controls.Primitives;

namespace NOMAD.MissionPlanner
{
    // Joystick buttons and switches for the Video page. They use the buttons on the page, so the same conditions apply.
    public partial class EmbeddedVideoPlayer
    {
        private const string OpenPage = "Open the NOMAD Video page first.";

        internal static void RunInputAction(string action, bool? on)
        {
            Log.Info("Joystick action " + action + (on == null ? "" : on.Value ? " on" : " off"));
            if (action == NomadActions.StopFollowing)
            {
                foreach (var player in Hosts.ToList()) { Report(action, player.StopFollowing); }
                return;
            }
            switch (action)
            {
                case "nomad:center": _ = ReportGimbalAsync(action, () => GimbalController.RequestScreenTargetAsync(0, 0, 0)); break;
                case "nomad:down": _ = ReportGimbalAsync(action, GimbalController.LookDownAsync); break;
                default: Report(action, () => GoToHost == null ? OpenPage : GoToHost.RunVideoAction(action, on)); break;
            }
        }

        // One failed action must not stop the other controls of the joystick. The operator sees each reason.
        private static void Report(string action, Func<string> run)
        {
            string refusal;
            try { refusal = run(); }
            catch (Exception error) { refusal = "Failed: " + error.Message; }
            if (refusal != null) { Refuse(action, refusal); }
        }

        // The answer comes from the aircraft and can be late, so this does not wait for the UI thread.
        private static async Task ReportGimbalAsync(string action, Func<Task<GimbalRequestResult>> request)
        {
            try
            {
                var result = await request().ConfigureAwait(false);
                if (!result.Submitted) { Refuse(action, result.Message); }
            }
            catch (Exception error) { Refuse(action, "Failed: " + error.Message); }
        }

        // The reason is the title, because the service hides a repeated title for 30 s.
        private static void Refuse(string action, string reason)
        {
            string name = NomadActions.All.First(item => item.Id == action).Label;
            Log.Warn("Joystick action " + action + " refused: " + reason);
            NotificationService.Shared?.AddNotification(NotificationSeverity.Warning, NotificationCategory.System, reason, name);
        }

        private string StopFollowing()
        {
            StopGoTo("operator stop");
            StopFlyFollow("operator stop");
            StopTracking();
            UpdateVisionStatus();
            return null;
        }

        // Returns null, or why nothing happened.
        private string RunVideoAction(string action, bool? on)
        {
            switch (action)
            {
                case "nomad:track": return SetTracking(on ?? !IsTracking);
                case "nomad:clear": return SelectedRegion.HasValue ? Press(_clearAreaButton) : "No target is selected.";
                case "nomad:detect": return Press(_detectButton, _session.DetectionEnabled, on);
                case "nomad:autofollow":
                    return !_autoFollow && on != false && !WpfUi.OnScreen(this) ? OpenPage :
                        Press(VideoControls.AutoFollowButton, _autoFollow, on);
                case "nomad:depth": return Press(VideoControls.DepthButton, _session.DepthEnabled, on);
                case "nomad:depthmap":
                    return !_session.DepthEnabled && on != false ? "Turn on obstacle depth first." :
                        Press(VideoControls.DepthMapButton, _showDepthMap, on);
                case "nomad:geo": return FreezeGeo();
                case "nomad:snapshot":
                    // A failed snapshot gives its own notification.
                    bool picture = _displayFrame != null;
                    TakeSnapshot();
                    return picture ? null : _lblStatus.Text;
                case "nomad:play": return Press(VideoControls.PlayButton, _playbackRequested, on);
                default: return Press(VideoControls.FullscreenButton);
            }
        }

        private string SetTracking(bool on)
        {
            if (on && !IsTracking && !WpfUi.OnScreen(this)) { return OpenPage; }
            return Press(_trackButton, IsTracking, on) ??
                (IsTracking == on ? null : _trackingFeedback ?? "The selected target is not verified. Try again.");
        }

        private string FreezeGeo()
        {
            if (!_geoOn) { BeginGeo(); }
            string refusal = FreezeGeoSnapshot();
            ShowGeoResult(refusal);
            return refusal;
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
