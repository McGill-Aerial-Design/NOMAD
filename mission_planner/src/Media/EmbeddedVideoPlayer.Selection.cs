// SPDX-License-Identifier: Apache-2.0
using System;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Windows.Forms;

namespace NOMAD.MissionPlanner
{
    public partial class EmbeddedVideoPlayer
    {
        private PictureBox _dragBox;
        private Point _dragStart, _dragEnd;
        private Size _dragViewport, _dragImageSize;
        private long _dragGeneration;

        private void AttachSelectionMouse(PictureBox box)
        {
            box.MouseDown += OnSelectionDown;
            box.MouseMove += OnSelectionMove;
            box.MouseUp += OnSelectionUp;
        }

        private void OnSelectionDown(object sender, MouseEventArgs args)
        {
            if (AirframeMouse(sender, args, true, false)) { return; }
            var frame = _displayedVideoFrame;
            var box = (PictureBox)sender;
            if (!_showControls || args.Button != MouseButtons.Left || frame?.Fresh != true ||
                !VideoGeometry.TryImagePoint(args.Location, frame.Image.Size, box.ClientSize, out _)) { return; }
            ForgetFollowTarget();
            RetireTracking("Selecting a new region");
            _dragBox = box; _dragStart = args.Location; _dragEnd = args.Location;
            _dragViewport = box.ClientSize; _dragImageSize = frame.Image.Size; _dragGeneration = frame.Generation;
            box.Capture = true;
        }

        private void OnSelectionMove(object sender, MouseEventArgs args)
        {
            if (AirframeMouse(sender, args, false, false)) { return; }
            if (!ReferenceEquals(sender, _dragBox)) { return; }
            _dragEnd = args.Location;
            _dragBox.Invalidate();
        }

        private void OnSelectionUp(object sender, MouseEventArgs args)
        {
            if (AirframeMouse(sender, args, false, true)) { return; }
            if (args.Button != MouseButtons.Left || !ReferenceEquals(sender, _dragBox)) { return; }
            var box = _dragBox; _dragBox = null;
            box.Capture = false;
            var frame = _displayedVideoFrame;
            if (frame?.Fresh != true || frame.Generation != _dragGeneration ||
                frame.Image.Size != _dragImageSize || box.ClientSize != _dragViewport) { return; }
            if (Math.Abs(args.X - _dragStart.X) < 6 && Math.Abs(args.Y - _dragStart.Y) < 6)
            { SelectTargetAt(args.Location, box.ClientSize); }
            else if (VideoGeometry.TryImageRegion(_dragStart, args.Location, frame.Image.Size, box.ClientSize, out var region))
            { SelectRegion(region); }
            box.Invalidate();
        }

        // The latest fresh tracker result for the displayed frame and current selection, if verified.
        private RectangleF? VerifiedRegion(VideoFrame frame, out PointF? aim)
        {
            aim = null;
            var sample = _latestTrackingSample;
            var result = sample?.Region;
            bool verified = _regionReady && _selectedRegion.HasValue && frame?.Fresh == true &&
                sample?.Fresh == true && sample.Generation == frame.Generation && frame.Generation == _session.Generation &&
                sample.ImageSize == frame.Image.Size && result?.Revision == _regionRevision && result.Found &&
                _session.IsRegionCurrent(_regionRevision);
            if (!verified) { return null; }
            aim = result.AimPoint;
            return result.Bounds;
        }

        private void PaintSelectedRegion(PictureBox box, Graphics graphics, RectangleF area, float scale,
            RectangleF? tracked, PointF? aim, VideoDetection confirmed)
        {
            RectangleF? region = tracked;
            bool dragging = ReferenceEquals(box, _dragBox);
            if (dragging && VideoGeometry.TryImageRegion(_dragStart, _dragEnd, _dragImageSize,
                _dragViewport, out var drag)) { region = drag; }
            if (!region.HasValue) { return; }
            var bounds = region.Value;
            var display = new RectangleF(area.X + bounds.X * scale, area.Y + bounds.Y * scale,
                bounds.Width * scale, bounds.Height * scale);
            using (var pen = new Pen(Color.Yellow, 2))
            {
                if (dragging) { pen.DashStyle = DashStyle.Dash; }
                graphics.DrawRectangle(pen, display.X, display.Y, display.Width, display.Height);
                if (!dragging && aim.HasValue)
                {
                    var point = aim.Value;
                    graphics.DrawEllipse(pen, area.X + point.X * scale - 3, area.Y + point.Y * scale - 3, 6, 6);
                }
            }
            if (!dragging && confirmed != null) { PaintConfirmation(graphics, display, confirmed, Font); }
        }

        protected override void OnVisibleChanged(EventArgs args)
        {
            base.OnVisibleChanged(args);
            if (!_showControls || Visible) { return; }
            lock (_visionGate) { _trackingVisible = false; }
            RetireTracking("Video hidden; select again");
        }
    }
}
