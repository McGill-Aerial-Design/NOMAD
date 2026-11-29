// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Linq;
using System.Threading.Tasks;
using System.Windows.Forms;

namespace NOMAD.MissionPlanner
{
    // Airframe mask: the operator paints the propellers and legs that this camera sees on the live video, or lets
    // NOMAD learn them in flight. Strokes are saved as body-fixed directions for each gimbal pointing sector, so the
    // mask holds at every gimbal angle. Depth ignores those cells.
    public partial class EmbeddedVideoPlayer
    {
        private const string AirframeHint = "Paint the propellers and legs: left-drag adds, right-drag erases. " +
            "Tilt the gimbal up until the propellers show, and paint again at each angle.";
        private const string LearningGap = "learning the airframe mask; depth avoidance is paused";
        private const string LearningHint = "Learning: fly 5 m legs in 3 or more headings (or Fly 5 m square), " +
            "5 m or more over open ground. Depth avoidance is paused.";
        private static readonly string[] SectorNames = { "F", "FR", "R", "BR", "B", "BL", "L", "FL" };
        // Votes wait for the gimbal to settle after each sweep step, and skip fast turns (pose timing errors).
        private const double LearnSettleSeconds = .7, LearnTurnDegreesPerSecond = 30;
        private const int SweepHoldMilliseconds = 2000;
        private const double SweepLimitMinutes = 10;
        private AirframeMask _airframe = new AirframeMask(), _airframeDraft;
        private AirframeLearner _learner;
        private AirframeSquareFlight _square;
        private string _airframeText = "", _sweepNote;
        private PictureBox _airframeBox;
        private PointF _airframeLast;
        private bool _airframeAdding;
        private long _learnStepTicks, _learnPreviousStepTicks;
        private double _learnLastHeading = double.NaN, _learnLastSeconds;

        internal bool MarkingAirframe => _airframeDraft != null;
        internal bool LearningAirframe => _learner != null;
        internal bool FlyingAirframeSquare => _square?.Active == true;

        // The saved mask of this camera profile. A damaged text gives no mask, so the profile still loads and the
        // operator can mark it again.
        private AirframeMask ActiveAirframe()
        {
            string text = _input.AirframeMask ?? "";
            if (text == _airframeText) { return _airframe; }
            try { _airframe = AirframeMask.Decode(text); }
            catch (FormatException)
            {
                _airframe = new AirframeMask();
                Log.Error("Airframe mask of this camera is not valid; depth uses no mask. Mark it again.");
            }
            _airframeText = text;
            return _airframe;
        }

        // Grid cells where the camera sees the airframe; null when there is no mask. gap: why the mask cannot be
        // applied to this frame (the frame is then not used, because the airframe would read as an obstacle).
        private bool[] AirframeCells(int columns, int rows, Size image, VideoMotionSnapshot motion,
            GroundCameraEstimate camera, out string gap)
        {
            gap = null;
            var mask = ActiveAirframe();
            if (mask.IsEmpty) { return null; }
            if (motion?.Body == null) { gap = "no aircraft attitude for the airframe mask"; return null; }
            return mask.Cells(columns, rows, image, _input, camera, motion.Body);
        }

        internal void BeginAirframeMarking()
        {
            ValidateUiThread();
            if (_session.State != VideoState.Streaming || _displayedVideoFrame?.Fresh != true)
            { SetTrackingStatus("Play live video before marking the airframe"); return; }
            _airframeDraft = ActiveAirframe().Copy();
            VideoControls.AirframeBar.Visibility = System.Windows.Visibility.Visible;
            VideoControls.AirframeHint.Text = AirframeHint;
            Invalidate(true);
        }

        // The draft as profile text to save, and marking ends; null when not marking.
        internal string FinishAirframeMarking()
        {
            // Save while learning only stops it: the operator reviews the result first.
            if (_learner != null) { StopAirframeLearning(); return null; }
            var draft = _airframeDraft;
            EndAirframeMarking();
            return draft?.Encode();
        }

        internal void CancelAirframeMarking() => EndAirframeMarking();

        internal void ClearAirframeDraft()
        {
            _airframeDraft?.Clear();
            Invalidate(true);
        }

        // After the profile is saved: depth uses the new mask from the next frame.
        internal void ApplyAirframe(string text)
        {
            ValidateUiThread();
            _input.AirframeMask = text;
            int count = ActiveAirframe().Count;
            SetTrackingStatus(count == 0 ? "Airframe mask cleared"
                : "Airframe mask saved for this camera; clear the 3D map to drop old airframe hits");
        }

        private void EndAirframeMarking()
        {
            StopAirframeSquare("square stopped: marking ended; holding");
            _learner = null;
            _airframeDraft = null;
            if (_airframeBox != null) { _airframeBox.Capture = false; _airframeBox = null; }
            VideoControls.AirframeBar.Visibility = System.Windows.Visibility.Collapsed;
            VideoControls.AirframeLearnButton.Content = "Learn in flight";
            Invalidate(true);
        }

        // Starts or stops learning. While learning, NOMAD sweeps the gimbal yaw and every depth scan votes; the
        // unmasked propellers would read as obstacles, so depth avoidance and the 3D map pause until it stops.
        internal void ToggleAirframeLearning()
        {
            ValidateUiThread();
            if (_airframeDraft == null) { return; }
            if (_learner != null) { StopAirframeLearning(); return; }
            if (!_session.DepthEnabled)
            { VideoControls.AirframeHint.Text = "Turn on Depth before learning the airframe"; return; }
            CancelFollow();
            RetireTracking("Learning the airframe mask");
            _learner = new AirframeLearner();
            _square = null;
            _learnLastHeading = double.NaN; _learnStepTicks = _learnPreviousStepTicks = 0; _sweepNote = null;
            VideoControls.AirframeLearnButton.Content = "Stop learning";
            ShowLearning(null);
            _ = SweepAsync(_learner);
        }

        // The learned airframe joins the draft, for review: erase wrong cells, then Save mask.
        private void StopAirframeLearning()
        {
            StopAirframeSquare("square stopped: learning stopped; holding");
            var proposal = _learner.Proposal();
            string best = _learner.Best();
            _learner = null;
            VideoControls.AirframeLearnButton.Content = "Learn in flight";
            _airframeDraft?.Add(proposal);
            VideoControls.AirframeHint.Text = proposal.IsEmpty
                ? "No airframe found. Fly the 5 m square for longer, or paint it by hand." +
                  (best == null ? "" : "\n" + best)
                : "Learned airframe is shown in magenta. Check it at several gimbal angles, right-drag to erase " +
                  "wrong cells, then Save mask.";
            Invalidate(true);
        }

        // Starts or stops the automatic learning square (the operator has confirmed). Learning must be on: the
        // square exists to give the learner views from four headings. Returns a refusal reason, or null.
        internal string ToggleAirframeSquare()
        {
            ValidateUiThread();
            if (_square?.Active == true) { StopAirframeSquare("square stopped by the operator; holding"); return null; }
            if (_learner == null) { return "Start Learn in flight before the square."; }
            _square = _square ?? new AirframeSquareFlight(_aircraft);
            string refusal = _square.Start();
            if (refusal != null) { return refusal; }
            VideoControls.AirframeSquareButton.Content = "Stop square";
            _ = SquareAsync(_learner);
            return null;
        }

        private void StopAirframeSquare(string reason)
        {
            if (_square?.Active == true) { _square.Stop(reason); }
            VideoControls.AirframeSquareButton.Content = "Fly 5 m square";
        }

        // Sends a setpoint about every 0.1 s until the square or this learning run ends.
        private async Task SquareAsync(AirframeLearner learner)
        {
            var square = _square;
            while (square.Active)
            {
                if (_learner != learner) { square.Stop("square stopped: learning ended; holding"); break; }
                square.Tick();
                await Task.Delay(100);
                if (IsDisposed) { square.Stop("square stopped: video closed; holding"); return; }
                ValidateUiThread();
            }
            VideoControls.AirframeSquareButton.Content = "Fly 5 m square";
        }

        // Yaw targets across the profile's travel and back: the travel ends and every sector centre between them.
        // A pose at a sector edge would flip between two sectors.
        internal static List<float> SweepYaws(int minimum, int maximum)
        {
            var yaws = new List<float> { minimum };
            for (int centre = -180; centre <= 180; centre += (int)AirframeMask.SectorDegrees)
            { if (centre > minimum && centre < maximum) { yaws.Add(centre); } }
            yaws.Add(maximum);
            for (int index = yaws.Count - 2; index > 0; index--) { yaws.Add(yaws[index]); }
            return yaws;
        }

        // Levels the gimbal and steps its yaw, so every pointing sector gets views. A level camera sees the ground
        // (depth needs it to scale) and, as the nose goes down in forward flight, the airframe. Manual gimbal input
        // stops the sweep (learning goes on); otherwise the gimbal goes back where it was.
        private async Task SweepAsync(AirframeLearner learner)
        {
            float startPitch = GimbalController.TargetPitchDeg, roll = GimbalController.TargetRollDeg;
            float start = GimbalController.TargetYawDeg;
            float pitch = Math.Max(_input.PitchMinDeg, Math.Min(_input.PitchMaxDeg, 0));
            bool restore = true;
            var clock = Stopwatch.StartNew();
            try
            {
                while (_learner == learner)
                {
                    foreach (float yaw in SweepYaws(_input.YawMinDeg, _input.YawMaxDeg))
                    {
                        if (_session.State != VideoState.Streaming || !_session.DepthEnabled)
                        { _sweepNote = "gimbal sweep stopped: video or Depth is off"; return; }
                        if (clock.Elapsed.TotalMinutes > SweepLimitMinutes)
                        { _sweepNote = "gimbal sweep stopped after 10 minutes"; return; }
                        var result = await GimbalController.RequestScreenTargetAsync(pitch, roll, yaw);
                        ValidateUiThread();
                        if (_learner != learner) { return; }
                        if (!result.Submitted)
                        { restore = false; _sweepNote = "gimbal sweep stopped: " + result.Message; return; }
                        _learnPreviousStepTicks = _learnStepTicks; _learnStepTicks = Stopwatch.GetTimestamp();
                        long manual = GimbalController.ManualRevision;
                        await Task.Delay(SweepHoldMilliseconds);
                        ValidateUiThread();
                        if (_learner != learner || IsDisposed) { return; }
                        if (GimbalController.ManualRevision != manual)
                        { restore = false; _sweepNote = "gimbal sweep stopped by manual gimbal input"; return; }
                    }
                }
            }
            finally
            {
                if (restore && !IsDisposed) { _ = GimbalController.RequestScreenTargetAsync(startPitch, roll, start); }
            }
        }

        // Votes one unmasked scan into the learner; returns why the scan was not used, or null.
        private string LearnAirframe(VideoDepthSample depth, VideoMotionSnapshot motion, GroundCameraEstimate camera,
            DepthObstacleScan scan)
        {
            var body = motion.Body;
            if (body == null) { return "no aircraft attitude"; }
            // The pose time of the frame, against the sweep step that applied when it was taken.
            long capture = camera.CaptureTicks;
            long step = capture >= _learnStepTicks ? _learnStepTicks : _learnPreviousStepTicks;
            if ((capture - step) / (double)Stopwatch.Frequency < LearnSettleSeconds) { return "gimbal moving"; }
            double seconds = capture / (double)Stopwatch.Frequency;
            double last = _learnLastHeading, elapsed = seconds - _learnLastSeconds;
            _learnLastHeading = body.YawDegrees; _learnLastSeconds = seconds;
            if (!double.IsNaN(last) && elapsed > 0 &&
                Math.Abs(GroundProjection.Wrap(body.YawDegrees - last)) / elapsed > LearnTurnDegreesPerSecond)
            { return "turning faster than 30°/s"; }
            if (!_map.TryLocal(camera.Latitude, camera.Longitude,
                camera.AltitudeMslMeters - camera.HomeAltitudeMslMeters, out double east, out double north, out _))
            { return "no position from HOME"; }
            int sector = AirframeMask.Sector(AirframeMask.Pointing(depth.ImageSize, _input, camera, body));
            AirframeMask.CellDirections(MediaWorkerDepth.Columns, MediaWorkerDepth.Rows, depth.ImageSize, _input,
                camera, body, out var azimuths, out var elevations);
            for (int index = 0; index < azimuths.Length; index++)
            {
                double n = scan.North[index], e = scan.East[index], d = scan.Down[index];
                if (double.IsNaN(n)) { continue; }
                _learner.Vote(sector, azimuths[index], elevations[index], scan.Hits[index],
                    Math.Sqrt(n * n + e * e + d * d), body.YawDegrees, east, north);
            }
            return null;
        }

        // Progress per pointing sector: learned cells, listed once the sector has views.
        private void ShowLearning(string gap)
        {
            var touched = _learner.Touched(); var seen = _learner.Seen(); var found = _learner.Found();
            // One short line: airframe directions found / decided, for each gimbal sector with data.
            var sectors = Enumerable.Range(0, AirframeMask.Sectors).Where(sector => touched[sector] > 0)
                .Select(sector => SectorNames[sector] + " " + found[sector] + "/" + seen[sector]).ToList();
            string note = gap ?? _sweepNote;
            VideoControls.AirframeHint.Text = LearningHint + "\nFound/decided: " +
                (sectors.Count == 0 ? "no data yet" : string.Join("  ", sectors)) +
                (note == null ? "" : "  · waiting: " + note) + (_square?.Status == null ? "" : "  · " + _square.Status) +
                (_learner.Best() is string best ? "\n" + best : "");
        }

        // Mouse input while marking; true when it was used here (selection must ignore it).
        private bool AirframeMouse(object sender, MouseEventArgs args, bool down, bool up)
        {
            if (_airframeDraft == null) { return false; }
            var box = (PictureBox)sender;
            if (up)
            {
                if (ReferenceEquals(box, _airframeBox)) { box.Capture = false; _airframeBox = null; }
                return true;
            }
            if (down)
            {
                if (args.Button != MouseButtons.Left && args.Button != MouseButtons.Right) { return true; }
                _airframeAdding = args.Button == MouseButtons.Left;
                _airframeBox = box; box.Capture = true;
            }
            if (!ReferenceEquals(box, _airframeBox)) { return true; }
            var frame = _displayedVideoFrame;
            if (frame?.Fresh != true ||
                !VideoGeometry.TryImagePoint(args.Location, frame.Image.Size, box.ClientSize, out var pixel))
            { return true; }
            var motion = frame.Motion?.IsCurrent == true ? frame.Motion : null;
            var camera = motion?.Camera;
            if (camera == null || motion.Body == null)
            {
                VideoControls.AirframeHint.Text = "Marking needs the gimbal angle and aircraft attitude: connect the " +
                    "aircraft and use a gimbal that reports its angle, or command it from NOMAD.";
                return true;
            }
            if (_learner == null) { VideoControls.AirframeHint.Text = AirframeHint; }
            double pointing = AirframeMask.Pointing(frame.Image.Size, _input, camera, motion.Body);
            // A fast drag jumps; fill the stroke every 4 pixels of the image.
            var from = down ? pixel : _airframeLast;
            float dx = pixel.X - from.X, dy = pixel.Y - from.Y;
            int steps = Math.Max(1, (int)(Math.Sqrt(dx * dx + dy * dy) / 4));
            for (int step = 1; step <= steps; step++)
            {
                var point = new PointF(from.X + dx * step / steps, from.Y + dy * step / steps);
                AirframeMask.Ray(point, frame.Image.Size, _input, camera, out double north, out double east,
                    out double vertical);
                AirframeMask.ToBody(north, east, vertical, motion.Body, out double azimuth, out double elevation);
                _airframeDraft.Paint(azimuth, elevation, _airframeAdding, pointing);
            }
            _airframeLast = pixel;
            box.Invalidate();
            return true;
        }

        // Magenta cells: where depth sees the airframe at this gimbal angle. Shown while marking (the draft) and with
        // the depth overlay (the saved mask), so the blind directions stay visible.
        private void PaintAirframe(PictureBox box, Graphics graphics)
        {
            var mask = _airframeDraft ?? (_showDepthMap ? ActiveAirframe() : null);
            var frame = _displayedVideoFrame;
            if (mask == null || mask.IsEmpty || frame?.Fresh != true) { return; }
            var motion = frame.Motion?.IsCurrent == true ? frame.Motion : null;
            if (motion?.Camera == null || motion.Body == null) { return; }
            const int Columns = 96, Rows = 72;
            var hidden = mask.Cells(Columns, Rows, frame.Image.Size, _input, motion.Camera, motion.Body);
            var area = VideoGeometry.ImageRectangle(frame.Image.Size, box.ClientSize);
            float width = area.Width / Columns, height = area.Height / Rows;
            using (var brush = new SolidBrush(Color.FromArgb(110, 255, 0, 200)))
            {
                for (int index = 0; index < hidden.Length; index++)
                {
                    if (!hidden[index]) { continue; }
                    graphics.FillRectangle(brush, area.X + index % Columns * width, area.Y + index / Columns * height,
                        width + .5f, height + .5f);
                }
            }
        }
    }
}
