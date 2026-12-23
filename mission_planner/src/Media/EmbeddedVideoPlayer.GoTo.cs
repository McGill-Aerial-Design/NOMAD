// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Linq;
using System.Drawing;
using Media = System.Windows.Media;

namespace NOMAD.MissionPlanner
{
    // NOMAD fly to here in the player with controls: the Mission Planner map menu starts it (NOMADPlugin.Startup), it
    // updates once per frame beside fly follow, draws its path and goal, and the fly follow button stops it.
    public partial class EmbeddedVideoPlayer
    {
        // Video pages of the aircraft. The map menu and the joystick use the newest one that is still open.
        private static readonly List<EmbeddedVideoPlayer> Hosts = new List<EmbeddedVideoPlayer>();
        internal static EmbeddedVideoPlayer GoToHost => Hosts.LastOrDefault();
        private PlannedGoToController _goTo;
        // True when the last NOMAD flight command started was fly to here: its status then fills the status bar.
        private bool _goToLast;
        private const string OneCommand = "Stop fly to here first: one NOMAD flight command runs at a time.";

        private void InitializeGoTo()
        {
            _goTo = new PlannedGoToController(_aircraft, _flightFollow);
            if (_aircraft != null) { Hosts.Add(this); }  // The simulation preview has no aircraft.
        }

        // A closed player sends no more frames: the go-to stops with one hold.
        private void ReleaseGoTo()
        {
            StopGoTo("video closed");
            Hosts.Remove(this);
        }

        // Null when fly to here may start; else why not.
        internal string GoToRefusal()
        {
            if (_goTo == null || IsDisposed) { return "open the NOMAD Video page first."; }
            if (!FlightReady.IsCompleted) { return FlightLoading; }
            if (_flightFollow.Active) { return "Stop fly follow first: one NOMAD flight command runs at a time."; }
            return FollowPreflight.Refusal(_goTo.Preflight(IsTracking, _session.DepthEnabled, ScanSecondsNow())) ??
                (GoToCamera(out _, out _) == null ? "Fly to here needs a current camera pose." : null);
        }

        // The go-to preflight warnings (the avoidance division, proximity advice) for the confirmation, one per line.
        internal string GoToWarnings() => _goTo == null ? "" : string.Join("\n", _goTo.Preflight(IsTracking,
            _session.DepthEnabled, ScanSecondsNow()).Where(item => item.State == PreflightState.Warn).Select(item => item.Fix));

        // Distance and bearing from the aircraft for the confirmation; null without a fresh aircraft position.
        internal string GoToSummary(double latitude, double longitude)
        {
            var target = OutputController.CaptureTarget(_aircraft);
            if (target == null || !target.IsCurrent || !TargetFollowController.TryAircraft(target, out double from,
                out double to, out _, out _, out _, out _) ||
                !PlannedGoToLaw.TryGoal(from, to, latitude, longitude, out double north, out double east)) { return null; }
            double bearing = (Math.Atan2(east, north) * 180 / Math.PI + 360) % 360;
            return Math.Sqrt(north * north + east * east).ToString("0") + " m at bearing " + bearing.ToString("0") + "°";
        }

        // Returns why fly to here did not start or did not stop, or null. A new go-to replaces a running one. After an error
        // of a started go-to, its command shows the cause and what the aircraft got.
        internal string StartGoTo(double latitude, double longitude)
        {
            ValidateUiThread();
            if (_goTo == null) { return "open the NOMAD Video page first."; }
            if (_goTo.Active) { _goTo.Stop("GO TO stopped: a new go-to was requested"); }
            string refusal = null;
            Guard.Try("Start of fly to here", () =>
            {
                refusal = _goTo.Start(latitude, longitude, GoToCamera(out _, out _), IsTracking,
                    _session.DepthEnabled, ScanSecondsNow());
                if (refusal == null) { _goToLast = true; }
                UpdateVisionStatus();
            }, (name, error) =>
            {
                string cause = ErrorText.WithoutFolders(error.GetBaseException().Message);
                if (!_goTo.Active) { refusal = refusal ?? "Fly to here did not start: " + cause; return; }
                Guard.Try("Stop of fly to here", () => _goTo.Stop("GO TO stopped after an error: " + cause, fault: true),
                    (stop, second) => refusal = "Fly to here stopped after an error: " + cause +
                        " NOMAD does not know if the hold went out. Take over by radio if the aircraft flies on.");
            });
            return refusal;
        }

        private void StopGoTo(string reason)
        {
            if (_goTo?.Active == true) { _goTo.Stop("GO TO stopped: " + reason); }
        }

        // Pose of the frame on screen and its aircraft heading less camera heading; null without a current pose.
        private GroundCameraEstimate GoToCamera(out double age, out double? aircraftMinusCamera)
        {
            var frame = _displayedVideoFrame;
            var motion = frame?.Motion?.IsCurrent == true ? frame.Motion : null;
            age = double.NaN; aircraftMinusCamera = null;
            if (motion?.Camera == null) { return null; }
            age = CaptureAge(frame.ReceivedTicks);
            if (motion.Aircraft != null)
            { aircraftMinusCamera = GeoMath.Wrap(motion.Aircraft.HeadingDegrees - motion.Camera.HeadingDegrees); }
            return motion.Camera;
        }

        // Once per UI frame. Gimbal tracking steers the camera elsewhere: it ends the go-to.
        private void UpdateGoTo()
        {
            if (_goTo?.Active != true) { return; }
            if (IsTracking) { StopGoTo("gimbal tracking started"); return; }
            var camera = GoToCamera(out double age, out double? aircraftMinusCamera);
            // While the camera closes, the go-to holds and stops as without this text, but it names the first cause.
            string fault = _session.StreamFault;
            if (fault != null) { _flightFollow.ObstacleGap = "the video failed: " + fault; }
            _goTo.Update(camera, age, aircraftMinusCamera, _input);
        }

        internal static string GoToBadge(string status) => status.Replace(FlightCommand.HoldWritten, "");

        // The goal as a label on its ground point in the frame on screen, or at the top when it is out of view.
        private void PaintGoToGoal(VideoSurface surface, Media.DrawingContext graphics)
        {
            var frame = _displayedVideoFrame;
            var camera = frame?.Fresh == true && frame.Motion?.IsCurrent == true ? frame.Motion.Camera : null;
            if (_goTo?.Active != true || camera == null) { return; }
            var area = VideoGeometry.ImageRectangle(frame.Image.Size, surface.Viewport);
            GeoMath.Offset(camera.Latitude, camera.Longitude, _goTo.GoalLatitude, _goTo.GoalLongitude,
                out double north, out double east);
            double down = camera.AltitudeMslMeters - camera.HomeAltitudeMslMeters - camera.GroundHeightAboveHomeMeters;
            string label = "GO TO goal " + Math.Sqrt(north * north + east * east).ToString("0") + " m";
            if (GroundProjection.TryProject(_input, frame.Image.Size, camera, north, east, down, out PointF pixel) &&
                area.Contains(area.X + pixel.X * area.Width / frame.Image.Width,
                    area.Y + pixel.Y * area.Height / frame.Image.Height))
            {
                DrawLabel(surface, graphics, label, WpfTheme.Info, area.X + pixel.X * area.Width / frame.Image.Width,
                    area.Y + pixel.Y * area.Height / frame.Image.Height, .5, 1, area);
                return;
            }
            DrawLabel(surface, graphics, label + ", out of view", WpfTheme.Info, area.X + area.Width / 2,
                area.Y + 8, .5, 0, area);
        }
    }
}
