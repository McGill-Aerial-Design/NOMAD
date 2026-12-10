// SPDX-License-Identifier: Apache-2.0
using System;
using System.Drawing;
using System.Windows.Input;
using Media = System.Windows.Media;

namespace NOMAD.MissionPlanner
{
    public partial class EmbeddedVideoPlayer
    {
        private VideoSurface _dragSurface;
        private Point _dragStart, _dragEnd;
        private Size _dragViewport, _dragImageSize;
        private long _dragGeneration;
        private static readonly Media.Pen RegionPen = Pen(Media.Colors.Yellow, 2);
        private static readonly Media.Pen DragPen = Pen(Media.Colors.Yellow, 2, true);

        private void AttachSelectionMouse(VideoSurface surface)
        {
            surface.MouseDown += OnSelectionDown;
            surface.MouseMove += OnSelectionMove;
            surface.MouseUp += OnSelectionUp;
        }

        private static Point Position(VideoSurface surface, MouseEventArgs args)
        {
            var point = args.GetPosition(surface);
            return new Point((int)point.X, (int)point.Y);
        }

        private void OnSelectionDown(object sender, MouseButtonEventArgs args)
        {
            var surface = (VideoSurface)sender;
            if (args.ChangedButton == MouseButton.Left && args.ClickCount == 2)
            {
                // Fullscreen moves this surface to another window: not inside its own mouse event.
                Dispatcher.BeginInvoke(new Action(ToggleFullscreen));
                return;
            }
            var position = Position(surface, args);
            if (AirframeMouse(surface, args.ChangedButton, position, true, false)) { return; }
            var frame = _displayedVideoFrame;
            if (!_showControls || args.ChangedButton != MouseButton.Left || frame?.Fresh != true ||
                !VideoGeometry.TryImagePoint(position, frame.Image.Size, surface.Viewport, out _)) { return; }
            ForgetFollowTarget();
            RetireTracking("Selecting a new region");
            _dragSurface = surface; _dragStart = position; _dragEnd = position;
            _dragViewport = surface.Viewport; _dragImageSize = frame.Image.Size; _dragGeneration = frame.Generation;
            surface.CaptureMouse();
        }

        private void OnSelectionMove(object sender, MouseEventArgs args)
        {
            var surface = (VideoSurface)sender;
            var position = Position(surface, args);
            if (AirframeMouse(surface, null, position, false, false)) { return; }
            if (!ReferenceEquals(sender, _dragSurface)) { return; }
            _dragEnd = position;
            surface.InvalidateVisual();
        }

        private void OnSelectionUp(object sender, MouseButtonEventArgs args)
        {
            var surface = (VideoSurface)sender;
            var position = Position(surface, args);
            if (AirframeMouse(surface, args.ChangedButton, position, false, true)) { return; }
            if (args.ChangedButton != MouseButton.Left || !ReferenceEquals(sender, _dragSurface)) { return; }
            _dragSurface = null;
            surface.ReleaseMouseCapture();
            var frame = _displayedVideoFrame;
            if (frame?.Fresh != true || frame.Generation != _dragGeneration ||
                frame.Image.Size != _dragImageSize || surface.Viewport != _dragViewport) { return; }
            if (Math.Abs(position.X - _dragStart.X) < 6 && Math.Abs(position.Y - _dragStart.Y) < 6)
            { SelectTargetAt(position, surface.Viewport); }
            else if (VideoGeometry.TryImageRegion(_dragStart, position, frame.Image.Size, surface.Viewport,
                out var region))
            { SelectRegion(region); }
            surface.InvalidateVisual();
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

        private void PaintSelectedRegion(VideoSurface surface, Media.DrawingContext graphics, RectangleF area,
            float scale, RectangleF? tracked, PointF? aim, VideoDetection confirmed)
        {
            RectangleF? region = tracked;
            bool dragging = ReferenceEquals(surface, _dragSurface);
            if (dragging && VideoGeometry.TryImageRegion(_dragStart, _dragEnd, _dragImageSize,
                _dragViewport, out var drag)) { region = drag; }
            if (!region.HasValue) { return; }
            var bounds = region.Value;
            var display = new RectangleF(area.X + bounds.X * scale, area.Y + bounds.Y * scale,
                bounds.Width * scale, bounds.Height * scale);
            graphics.DrawRectangle(null, dragging ? DragPen : RegionPen, ToRect(display));
            if (!dragging && aim.HasValue)
            {
                var point = aim.Value;
                graphics.DrawEllipse(null, RegionPen, At(area.X + point.X * scale, area.Y + point.Y * scale), 3, 3);
            }
            if (!dragging && confirmed != null) { PaintConfirmation(surface, graphics, display, confirmed); }
        }
    }
}
