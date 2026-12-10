// SPDX-License-Identifier: Apache-2.0
using System;
using Media = System.Windows.Media;

namespace NOMAD.MissionPlanner
{
    public partial class EmbeddedVideoPlayer
    {
        private string MotionEstimateDetail()
        {
            var frame = _displayedVideoFrame;
            bool current = frame?.Fresh == true && frame.Motion?.IsCurrent == true;
            var heading = current ? frame.Motion.Heading : null;
            string detail = heading == null ? " | Aircraft heading unavailable" :
                " | Aircraft heading relative to camera: " + heading.RelativeDegrees.ToString("0") +
                "° (estimated); " + heading.Source;
            if (current && _trackingMode == VisualTrackingMode.Area && frame.Region?.Revision == _regionRevision &&
                SelectedRegion.HasValue && frame.Region.GroundSearchHint.HasValue && frame.Motion.Camera != null)
            { detail += " | Estimated area search hint; ground " +
                frame.Motion.Camera.GroundHeightAboveHomeMeters.ToString("0.0") + " m above HOME (" +
                frame.Motion.Camera.GroundSource + "), camera delay " +
                _input.CameraDelayEstimateMs + " ms; no steering authority"; }
            System.Windows.Automation.AutomationProperties.SetHelpText(_surface, detail);
            return detail;
        }

        private static readonly Media.Pen HeadingHalo = Pen(Media.Color.FromArgb(170, 0, 0, 0), 4);
        private static readonly Media.Pen HeadingPen = Pen(WpfTheme.Info, 2);
        private static readonly Media.Pen HintPen = Pen(WpfTheme.Warning, 2, true);

        private void PaintMotionEstimates(VideoSurface surface, Media.DrawingContext graphics)
        {
            var frame = _displayedVideoFrame;
            bool current = frame?.Fresh == true && frame.Motion?.IsCurrent == true;
            PaintHeadingMarker(surface, graphics, current ? frame.Motion.Heading : null);
            if (current) { PaintGroundSearchHint(surface, graphics, frame); }
        }

        private static void PaintHeadingMarker(VideoSurface surface, Media.DrawingContext graphics,
            VideoHeadingEstimate heading)
        {
            if (heading == null || !VideoDetection.Finite(heading.RelativeDegrees)) { return; }
            float centerX = surface.Viewport.Width / 2f, centerY = surface.Viewport.Height / 2f;
            var offset = heading.RingOffset;
            var inner = At(centerX + offset.X * 25, centerY + offset.Y * 25);
            var outer = At(centerX + offset.X * 38, centerY + offset.Y * 38);
            graphics.DrawLine(HeadingHalo, inner, outer);
            graphics.DrawLine(HeadingPen, inner, outer);
        }

        private void PaintGroundSearchHint(VideoSurface surface, Media.DrawingContext graphics, VideoFrame frame)
        {
            if (_trackingMode != VisualTrackingMode.Area || frame.Region?.Revision != _regionRevision ||
                !frame.Region.GroundSearchHint.HasValue || !SelectedRegion.HasValue) { return; }
            var hint = frame.Region.GroundSearchHint.Value;
            var area = VideoGeometry.ImageRectangle(frame.Image.Size, surface.Viewport);
            float x = area.X + hint.X * area.Width / frame.Image.Width;
            float y = area.Y + hint.Y * area.Height / frame.Image.Height;
            x = Math.Max(area.Left + 8, Math.Min(area.Right - 8, x));
            y = Math.Max(area.Top + 8, Math.Min(area.Bottom - 8, y));
            var diamond = new Media.StreamGeometry();
            using (var outline = diamond.Open())
            {
                outline.BeginFigure(At(x, y - 7), false, true);
                outline.PolyLineTo(new[] { At(x + 7, y), At(x, y + 7), At(x - 7, y) }, true, false);
            }
            diamond.Freeze();
            graphics.DrawGeometry(null, HintPen, diamond);
            var text = OverlayText(surface, "Estimated area hint", WpfTheme.Warning);
            graphics.DrawText(text, new System.Windows.Point(Math.Min(area.Right - 120, Math.Max(area.Left, x + 10)),
                Math.Max(area.Top, y - text.Height)));
        }
    }
}
