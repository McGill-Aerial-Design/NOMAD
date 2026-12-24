// SPDX-License-Identifier: Apache-2.0
using System;
using System.Drawing;
using System.Windows.Input;
using Media = System.Windows.Media;

namespace NOMAD.MissionPlanner
{
    // Airframe mask: the propellers and legs that this camera sees. NOMAD learns them on the ground or in a hover
    // while it sweeps the gimbal, and the operator paints the rest on the live video. Strokes are saved as body-fixed
    // directions for each gimbal pointing sector, so the mask holds at every gimbal angle. Depth ignores those cells.
    public partial class EmbeddedVideoPlayer
    {
        private const string AirframeHint = "Paint the propellers and legs: left-drag adds, right-drag erases. " +
            "Tilt the gimbal up until the propellers show, and paint again at each angle.";
        private AirframeMask _airframe = new AirframeMask(), _airframeDraft;
        private string _airframeText = "";
        private VideoSurface _airframeSurface;
        private PointF _airframeLast;
        private bool _airframeAdding;

        internal bool MarkingAirframe => _airframeDraft != null;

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

        // Depth cells where the camera sees the airframe; null when there is no mask. gap: why the mask cannot be
        // applied to this frame (the frame is then not used, because the airframe would read as an obstacle).
        private bool[] AirframeCells(Size image, VideoMotionSnapshot motion, GroundCameraEstimate camera,
            out string gap)
        {
            gap = null;
            var mask = ActiveAirframe();
            if (mask.IsEmpty) { return null; }
            if (motion?.Body == null) { gap = "no aircraft attitude for the airframe mask"; return null; }
            return mask.DepthCells(MediaWorkerDepth.Columns, MediaWorkerDepth.Rows,
                new AirframeView(image, _input, camera, motion.Body));
        }

        // How the displayed frame sees the aircraft body; null without the gimbal angle or the aircraft attitude.
        private AirframeView DisplayedView(VideoFrame frame)
        {
            var motion = frame.Motion?.IsCurrent == true ? frame.Motion : null;
            return motion?.Orientation == null || motion.Body == null ? null
                : new AirframeView(frame.Image.Size, _input, motion.Orientation, motion.Body);
        }

        internal void BeginAirframeMarking()
        {
            ValidateUiThread();
            if (_session.State != VideoState.Streaming || _displayedVideoFrame?.Fresh != true)
            { SetTrackingStatus("Play live video before marking the airframe"); return; }
            _airframeDraft = ActiveAirframe().Copy();
            VideoControls.AirframeBar.Visibility = System.Windows.Visibility.Visible;
            VideoControls.AirframeHint.Text = AirframeHint;
            _surface.InvalidateVisual();
        }

        // The draft as profile text to save; null when not marking. Marking ends when the camera has the mask, because the
        // profile can refuse it.
        internal string FinishAirframeMarking()
        {
            if (_learner != null) { StopAirframeLearning("Learning stopped"); return null; }
            return _airframeDraft?.Encode();
        }

        internal void CancelAirframeMarking() => EndAirframeMarking();

        internal void ClearAirframeDraft()
        {
            _airframeDraft?.Clear();
            _surface.InvalidateVisual();
        }

        // After the camera has the mask: depth uses the new mask from the next frame.
        internal void ApplyAirframe(string text)
        {
            ValidateUiThread();
            EndAirframeMarking();
            _input.AirframeMask = text;
            int count = ActiveAirframe().Count;
            SetTrackingStatus(count == 0 ? "Airframe mask cleared"
                : "Airframe mask used for this camera");
        }

        private void EndAirframeMarking()
        {
            _learner = null;
            _learnTurnWait = false;
            VideoControls.AirframeLearnButton.Content = "Learn automatically";
            _airframeDraft = null;
            if (_airframeSurface != null) { _airframeSurface.ReleaseMouseCapture(); _airframeSurface = null; }
            VideoControls.AirframeBar.Visibility = System.Windows.Visibility.Collapsed;
            _surface.InvalidateVisual();
        }

        // Mouse input while marking; true when it was used here (selection must ignore it).
        // button: the pressed or released button; null for a move.
        private bool AirframeMouse(VideoSurface surface, MouseButton? button, Point position, bool down, bool up)
        {
            if (_airframeDraft == null) { return false; }
            if (up)
            {
                if (ReferenceEquals(surface, _airframeSurface))
                { _airframeSurface = null; surface.ReleaseMouseCapture(); }
                return true;
            }
            if (down)
            {
                if (button != MouseButton.Left && button != MouseButton.Right) { return true; }
                _airframeAdding = button == MouseButton.Left;
                _airframeSurface = surface; surface.CaptureMouse();
            }
            if (!ReferenceEquals(surface, _airframeSurface)) { return true; }
            var frame = _displayedVideoFrame;
            if (frame?.Fresh != true ||
                !VideoGeometry.TryImagePoint(position, frame.Image.Size, surface.Viewport, out var pixel))
            { return true; }
            var view = DisplayedView(frame);
            if (view == null)
            {
                VideoControls.AirframeHint.Text = "Marking needs the gimbal angle and aircraft attitude: connect the " +
                    "aircraft and use a gimbal that reports its angle, or command it from NOMAD.";
                return true;
            }
            VideoControls.AirframeHint.Text = AirframeHint;
            // A fast drag jumps; fill the stroke every 4 pixels of the image.
            var from = down ? pixel : _airframeLast;
            float dx = pixel.X - from.X, dy = pixel.Y - from.Y;
            int steps = Math.Max(1, (int)(Math.Sqrt(dx * dx + dy * dy) / 4));
            for (int step = 1; step <= steps; step++)
            {
                view.Direction((from.X + dx * step / steps) / frame.Image.Width,
                    (from.Y + dy * step / steps) / frame.Image.Height, out double azimuth, out double elevation);
                _airframeDraft.Paint(azimuth, elevation, _airframeAdding, view.Pointing);
            }
            _airframeLast = pixel;
            surface.InvalidateVisual();
            return true;
        }

        // Magenta cells: where depth sees the airframe at this gimbal angle. Shown while marking (the draft) and with
        // the depth overlay (the saved mask), so the blind directions stay visible.
        private void PaintAirframe(VideoSurface surface, Media.DrawingContext graphics)
        {
            var mask = _airframeDraft ?? (_showDepthMap ? ActiveAirframe() : null);
            var frame = _displayedVideoFrame;
            if (mask == null || mask.IsEmpty || frame?.Fresh != true) { return; }
            var view = DisplayedView(frame);
            if (view == null) { return; }
            // The saved mask's image is kept per (mask, frame, lens): a saved mask is never changed in place (new
            // profile text decodes a new mask) and a frame's pose is fixed. The draft changes while marking: no cache.
            if (_airframeDraft != null || !ReferenceEquals(mask, _imageMask) || !ReferenceEquals(frame, _imageFrame) ||
                !ReferenceEquals(_input, _imageLens))
            {
                const int Columns = 96, Rows = 72;
                var hidden = mask.Cells(Columns, Rows, view);
                var cells = new int[hidden.Length];
                int magenta = Color.FromArgb(110, NOMADTheme.OVERLAY_AIRFRAME).ToArgb();
                for (int index = 0; index < hidden.Length; index++) { cells[index] = hidden[index] ? magenta : 0; }
                _airframeImage = CellImage(cells, Columns, Rows);
                bool saved = _airframeDraft == null;
                _imageMask = saved ? mask : null; _imageFrame = saved ? frame : null; _imageLens = saved ? _input : null;
            }
            DrawCells(graphics, _airframeImage, VideoGeometry.ImageRectangle(frame.Image.Size, surface.Viewport),
                Media.BitmapScalingMode.NearestNeighbor);
        }

        private AirframeMask _imageMask;
        private VideoFrame _imageFrame;
        private VideoInputProfile _imageLens;
        private Media.ImageSource _airframeImage;
    }
}
