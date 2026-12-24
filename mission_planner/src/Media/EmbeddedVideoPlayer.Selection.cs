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
        private VideoSurface _clickSurface;
        private long _flyFollowHintUntil;
        private Point _clickPosition;
        // False after a stop: the click still selects, but the gimbal does not move.
        private bool _clickFollows;
        private System.Windows.Threading.DispatcherTimer _clickTimer;
        private const string FlyFollowSelectionHint = "Stop fly follow to select a new target.";
        private static readonly Media.Pen RegionPen = Pen(WpfTheme.Brush(NOMADTheme.OVERLAY_TARGET, 255), 2);
        private static readonly Media.Pen DragPen = Pen(RegionPen.Brush, 2, true);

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

        private void OnSelectionDown(object sender, MouseButtonEventArgs args) =>
            SelectionDown((VideoSurface)sender, args.ChangedButton, Position((VideoSurface)sender, args), args.ClickCount);

        private void OnSelectionMove(object sender, MouseEventArgs args)
        {
            var surface = (VideoSurface)sender;
            var position = Position(surface, args);
            if (AirframeMouse(surface, null, position, false, false)) { return; }
            if (!ReferenceEquals(sender, _dragSurface)) { return; }
            _dragEnd = position;
            surface.InvalidateVisual();
        }

        private void OnSelectionUp(object sender, MouseButtonEventArgs args) =>
            SelectionUp((VideoSurface)sender, args.ChangedButton, Position((VideoSurface)sender, args));

        // A press never retires the current target: only a valid release selection replaces it.
        internal void SelectionDown(VideoSurface surface, MouseButton button, Point position, int clicks)
        {
            // A click on a frozen geo snapshot marks or unmarks; it never selects or goes fullscreen.
            if (GeoMouse(surface, button, position)) { return; }
            if (button == MouseButton.Left && clicks == 2)
            {
                // A double-click is fullscreen only: drop the drag and the pending click of its first press.
                _clickTimer?.Stop(); _dragSurface = null; surface.ReleaseMouseCapture();
                // Fullscreen moves this surface to another window: not inside its own mouse event.
                Dispatcher.BeginInvoke(new Action(ToggleFullscreen));
                return;
            }
            if (AirframeMouse(surface, button, position, true, false)) { return; }
            // A click on a live marker selects its object, and drops the pending click of an earlier press.
            if (GeoLiveMouse(surface, button, position)) { _clickTimer?.Stop(); _clickSurface = null; return; }
            var frame = _displayedVideoFrame;
            if (!_showControls || button != MouseButton.Left || frame?.Fresh != true ||
                !VideoGeometry.TryImagePoint(position, frame.Image.Size, surface.Viewport, out _)) { return; }
            if (_flightFollow?.Active == true) { ShowFlyFollowSelectionHint(); return; }
            _clickTimer?.Stop();
            _dragSurface = surface; _dragStart = position; _dragEnd = position;
            _dragViewport = surface.Viewport; _dragImageSize = frame.Image.Size; _dragGeneration = frame.Generation;
            surface.CaptureMouse();
        }

        internal void SelectionUp(VideoSurface surface, MouseButton button, Point position)
        {
            if (AirframeMouse(surface, button, position, false, true)) { return; }
            if (button != MouseButton.Left || !ReferenceEquals(surface, _dragSurface)) { return; }
            _dragSurface = null;
            surface.ReleaseMouseCapture();
            if (Math.Abs(position.X - _dragStart.X) < 6 && Math.Abs(position.Y - _dragStart.Y) < 6)
            {
                // A click waits one double-click time: the first press of a double-click must not select.
                _clickSurface = surface; _clickPosition = position; _clickFollows = true;
                if (_clickTimer == null)
                {
                    _clickTimer = new System.Windows.Threading.DispatcherTimer(
                        TimeSpan.FromMilliseconds(System.Windows.Forms.SystemInformation.DoubleClickTime),
                        System.Windows.Threading.DispatcherPriority.Input, (sender, args) => SelectPendingClick(),
                        Dispatcher);
                }
                _clickTimer.Stop(); _clickTimer.Start();
            }
            else if (SelectionStillValid(surface) && VideoGeometry.TryImageRegion(_dragStart, position,
                _dragImageSize, _dragViewport, out var region))
            { ForgetFollowTarget(); SelectRegion(region); }
            surface.InvalidateVisual();
        }

        private void SelectPendingClick()
        {
            _clickTimer.Stop();
            var surface = _clickSurface; _clickSurface = null;
            if (surface == null || !SelectionStillValid(surface)) { return; }
            ForgetFollowTarget();
            SelectTargetAt(_clickPosition, _dragViewport, _clickFollows);
            surface.InvalidateVisual();
        }

        // Feedback only, not the tracking status: UpdateVisionStatus drops it once fly follow stops.
        private void ShowFlyFollowSelectionHint()
        {
            lock (_visionGate) { _trackingFeedback = FlyFollowSelectionHint; }
            _flyFollowHintUntil = System.Diagnostics.Stopwatch.GetTimestamp() + 3 * System.Diagnostics.Stopwatch.Frequency;
            UpdateVisionStatus();
        }

        // The image and view of the press are still shown, and fly follow did not start meanwhile.
        private bool SelectionStillValid(VideoSurface surface)
        {
            if (_flightFollow?.Active == true) { ShowFlyFollowSelectionHint(); return false; }
            var frame = _displayedVideoFrame;
            // A frozen geo snapshot covers the live frame: a pending click or drag on it selects nothing.
            return _showControls && _geoShown == null && _dragSurface == null && frame?.Fresh == true &&
                frame.Generation == _dragGeneration && frame.Image.Size == _dragImageSize && surface.Viewport == _dragViewport;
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
            // The latest sample only gates; a displayed frame waits, so draw its own result for this selection.
            var own = frame.Region;
            if (own != null && own.Revision == result.Revision && own.Found) { result = own; }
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
            if (!dragging && confirmed != null) { PaintConfirmation(surface, graphics, display, confirmed, area); }
        }
    }
}
