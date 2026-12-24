// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors

// ============================================================
// NOMAD Embedded Video Player - UI partial
// ============================================================

using System;
using System.Drawing;
using System.Drawing.Imaging;
using System.Globalization;
using System.IO;
using System.Threading.Tasks;
using System.Windows.Forms;
using Media = System.Windows.Media;
using WpfPoint = System.Windows.Point;

namespace NOMAD.MissionPlanner
{
    public partial class EmbeddedVideoPlayer
    {
        internal VideoToolbarView VideoControls { get; private set; }
        internal System.Windows.Controls.Primitives.Popup VisionOptions => VideoControls.OptionsRow;
        private VideoStatusView _statusView;
        // Toolbar, status footer and video: the content that fullscreen moves into its own window.
        private System.Windows.Controls.DockPanel _root;
        // The displayed pixels: one bitmap per frame size, written in place for each new frame.
        private Media.Imaging.WriteableBitmap _frameBitmap;

        private void InitializeUI()
        {
            Background = Media.Brushes.Black;
            _surface = new VideoSurface(this);
            AttachSelectionMouse(_surface);
            // The Dashboard video has no Play button.
            if (!_showControls)
            { _surface.MouseLeftButtonUp += (sender, args) => { if (!_playbackRequested) { StartStream(); } }; }
            // The views always exist so status and tracking code can write to them; only a player with controls
            // shows them.
            _statusView = new VideoStatusView();
            _lblStatus = _statusView.PlaybackStatus;
            _lblVisionStatus = _statusView.TrackingStatus;
            VideoControls = new VideoToolbarView();
            VideoControls.PlayButton.Click += (sender, args) => { if (_playbackRequested) { StopStream(); } else { StartStream(); } };
            VideoControls.FullscreenButton.Click += (sender, args) => ToggleFullscreen();
            VideoControls.SnapshotButton.Click += (sender, args) => TakeSnapshot();
            _root = new System.Windows.Controls.DockPanel();
            _root.PreviewKeyDown += OnFullscreenKey;
            if (_showControls)
            {
                System.Windows.Controls.DockPanel.SetDock(VideoControls, System.Windows.Controls.Dock.Top);
                _root.Children.Add(VideoControls);
                System.Windows.Controls.DockPanel.SetDock(_statusView, System.Windows.Controls.Dock.Bottom);
                _root.Children.Add(_statusView);
            }
            _root.Children.Add(_surface);
            Child = _root;
        }

        // Frame first, then the overlays in the same image rectangle, so drawing and mouse input agree.
        internal void RenderVideo(VideoSurface surface, Media.DrawingContext graphics)
        {
            graphics.DrawRectangle(Media.Brushes.Black, null, new System.Windows.Rect(surface.RenderSize));
            // A frozen geo snapshot replaces the live picture; fly follow and go-to state still show on it.
            if (PaintGeoSnapshot(surface, graphics)) { PaintFollowBadge(surface, graphics); return; }
            var frame = _displayFrame;
            if (frame == null || _frameBitmap == null)
            {
                if (!_showControls) { PaintStatus(surface, graphics); }
                return;
            }

            graphics.DrawImage(_frameBitmap, ToRect(VideoGeometry.ImageRectangle(frame.Size, surface.Viewport)));
            PaintOverlays(surface, graphics);
            if (!_showControls && _displayedVideoFrame?.Fresh == false) { PaintStatus(surface, graphics); }
        }

        // The Dashboard video has no status line, so the picture tells why it is black or stands still.
        private void PaintStatus(VideoSurface surface, Media.DrawingContext graphics)
        {
            string text = _lblStatus.Text + (_playbackRequested ? "" : "\nClick to play again.");
            var status = new Media.FormattedText(text, CultureInfo.CurrentUICulture, System.Windows.FlowDirection.LeftToRight,
                new Media.Typeface(WpfTheme.Font.Source), 13, _lblStatus.Foreground,
                Media.VisualTreeHelper.GetDpi(surface).PixelsPerDip)
            {
                MaxTextWidth = Math.Max(1, surface.ActualWidth - 24), MaxTextHeight = Math.Max(1, surface.ActualHeight - 24),
                TextAlignment = System.Windows.TextAlignment.Center,
            };
            double top = Math.Max(12, (surface.ActualHeight - status.Height) / 2);
            graphics.DrawRoundedRectangle(LabelPlate, null, new System.Windows.Rect(
                (surface.ActualWidth - status.Width) / 2 - 6, top - 4, status.Width + 12, status.Height + 8), 3, 3);
            graphics.DrawText(status, new WpfPoint(12, top));
        }

        private void PaintOverlays(VideoSurface surface, Media.DrawingContext graphics)
        {
            PaintDepthMap(surface, graphics);
            PaintPlannedPath(surface, graphics);
            PaintGeoLive(surface, graphics);
            PaintAirframe(surface, graphics);
            PaintDetections(surface, graphics);
            PaintMotionEstimates(surface, graphics);
            float centerX = surface.Viewport.Width / 2, centerY = surface.Viewport.Height / 2;
            const int arm = 18;
            const int gap = 5;
            foreach (var pen in new[] { CrosshairOutline, CrosshairPen })
            {
                graphics.DrawLine(pen, At(centerX - arm, centerY), At(centerX - gap, centerY));
                graphics.DrawLine(pen, At(centerX + gap, centerY), At(centerX + arm, centerY));
                graphics.DrawLine(pen, At(centerX, centerY - arm), At(centerX, centerY - gap));
                graphics.DrawLine(pen, At(centerX, centerY + gap), At(centerX, centerY + arm));
            }
            PaintFollowBadge(surface, graphics);
            PaintGeoHover(surface, graphics);
        }

        // Fly follow state at the top centre of the image, from the controller's own status. Text, not only colour.
        // Not in a top corner: propellers and legs usually show there (the airframe mask).
        private void PaintFollowBadge(VideoSurface surface, Media.DrawingContext graphics)
        {
            var frame = _displayFrame;
            bool goTo = _goTo?.Active == true;
            if ((_flightFollow?.Active != true && !goTo) || frame == null) { return; }
            string badge = goTo ? GoToBadge(_goTo.Status) : FollowBadge(_flightFollow.Status);
            bool normal = goTo ? badge.StartsWith("GO TO: ", StringComparison.Ordinal) : badge == "FOLLOWING";
            var area = VideoGeometry.ImageRectangle(frame.Size, surface.Viewport);
            var plate = DrawLabel(surface, graphics, badge, normal ? WpfTheme.Info : WpfTheme.Warning,
                area.X + area.Width / 2, area.Top + 8, .5, 0, area);
            DrawLabel(surface, graphics, PlannerBadge, WpfTheme.Info, area.X + area.Width / 2, plate.Bottom + 2, .5, 0,
                area);
        }

        // While NOMAD's planner commands: who avoids obstacles (FlightCommand.Commanding).
        internal const string PlannerAvoids = "NOMAD planner avoids";
        internal const string PlannerBadge = PlannerAvoids + "; no points to ArduPilot";

        internal static string FollowBadge(string status) =>
            status.StartsWith("Following prediction", StringComparison.Ordinal) ? "PREDICTING" :
            status.StartsWith("Follow starting: ", StringComparison.Ordinal) ?
                "STARTING: " + status.Substring("Follow starting: ".Length) :
            status.StartsWith("Follow holding: ", StringComparison.Ordinal) ?
                "HOLDING: " + status.Substring("Follow holding: ".Length).TrimEnd('.') :
            status.StartsWith("Holding position", StringComparison.Ordinal) ? "HOLDING: inside standoff" : "FOLLOWING";

        // Copies the frame into the displayed bitmap. The frame stays the owned image for snapshots and observations.
        private void ShowPixels(Bitmap image)
        {
            if (_frameBitmap == null || _frameBitmap.PixelWidth != image.Width ||
                _frameBitmap.PixelHeight != image.Height)
            {
                _frameBitmap = new Media.Imaging.WriteableBitmap(image.Width, image.Height, 96, 96,
                    Media.PixelFormats.Bgr32, null);
            }
            var bits = image.LockBits(new Rectangle(Point.Empty, image.Size), ImageLockMode.ReadOnly,
                PixelFormat.Format32bppArgb);
            try
            {
                _frameBitmap.WritePixels(new System.Windows.Int32Rect(0, 0, image.Width, image.Height), bits.Scan0,
                    bits.Stride * image.Height, bits.Stride);
            }
            finally { image.UnlockBits(bits); }
        }

        private static readonly Media.Pen CrosshairOutline = Pen(Media.Color.FromArgb(140, 0, 0, 0), 4);
        private static readonly Media.Pen CrosshairPen = Pen(WpfTheme.Brush(NOMADTheme.OVERLAY_GUIDE, 220), 1.5);

        private static Media.Pen Pen(Media.Color color, double width, bool dashed = false)
        {
            var pen = new Media.Pen(new Media.SolidColorBrush(color), width);
            if (dashed) { pen.DashStyle = Media.DashStyles.Dash; }
            pen.Freeze();
            return pen;
        }

        private static Media.Pen Pen(Media.Brush brush, double width, bool dashed = false)
        {
            var pen = new Media.Pen(brush, width);
            if (dashed) { pen.DashStyle = Media.DashStyles.Dash; }
            pen.Freeze();
            return pen;
        }

        private static WpfPoint At(float x, float y) => new WpfPoint(x, y);

        private static System.Windows.Rect ToRect(RectangleF area) =>
            new System.Windows.Rect(area.X, area.Y, area.Width, area.Height);

        private static Media.FormattedText OverlayText(VideoSurface surface, string text, Media.Brush brush) =>
            new Media.FormattedText(text, CultureInfo.CurrentCulture, System.Windows.FlowDirection.LeftToRight,
                new Media.Typeface(NOMADTheme.FONT_FAMILY), NOMADTheme.SIZE_BODY * 96.0 / 72, brush,
                Media.VisualTreeHelper.GetDpi(surface).PixelsPerDip);

        private static readonly Media.Brush LabelPlate = WpfTheme.Brush(NOMADTheme.OVERLAY_PLATE, NOMADTheme.OVERLAY_PLATE.A);

        // All overlay text: on a 60 % black plate (theme corner radius 3), kept inside area. (x, y) is the anchor;
        // alignX and alignY place it: 0 = plate left/top at the anchor, .5 = centred, 1 = right/bottom.
        private static System.Windows.Rect DrawLabel(VideoSurface surface, Media.DrawingContext graphics, string text,
            Media.Brush brush, double x, double y, double alignX, double alignY, RectangleF area)
        {
            const double Pad = 3;
            var formatted = OverlayText(surface, text, brush);
            double width = formatted.Width + 2 * Pad, height = formatted.Height + 2 * Pad;
            x = Math.Max(area.Left, Math.Min(area.Right - width, x - alignX * width));
            y = Math.Max(area.Top, Math.Min(area.Bottom - height, y - alignY * height));
            var plate = new System.Windows.Rect(x, y, width, height);
            graphics.DrawRoundedRectangle(LabelPlate, null, plate, 3, 3);
            graphics.DrawText(formatted, new WpfPoint(x + Pad, y + Pad));
            return plate;
        }

        // A small grid of ARGB cells as a frozen image, to keep across repaints.
        private static Media.ImageSource CellImage(int[] argb, int columns, int rows)
        {
            var cells = Media.Imaging.BitmapSource.Create(columns, rows, 96, 96, Media.PixelFormats.Bgra32, null,
                argb, columns * 4);
            cells.Freeze();
            return cells;
        }

        // A cell image stretched over the image rectangle.
        private static void DrawCells(Media.DrawingContext graphics, Media.ImageSource cells, RectangleF area,
            Media.BitmapScalingMode scaling)
        {
            var group = new Media.DrawingGroup();
            Media.RenderOptions.SetBitmapScalingMode(group, scaling);
            group.Children.Add(new Media.ImageDrawing(cells, ToRect(area)));
            graphics.DrawDrawing(group);
        }

        public void ToggleFullscreen()
        {
            ValidateUiThread();
            if (IsDisposed)
            {
                return;
            }
            if (_fullscreenForm != null)
            {
                _fullscreenForm.Close();
                return;
            }

            var form = new NOMADForm
            {
                FormBorderStyle = FormBorderStyle.None,
                WindowState = FormWindowState.Maximized,
                BackColor = Color.Black,
                KeyPreview = true,
            };
            form.KeyDown += (s, e) =>
            {
                if (e.KeyCode == Keys.Escape)
                {
                    ToggleFullscreen();
                }
            };
            var slot = new System.Windows.Controls.Border { Background = Media.Brushes.Black };
            Child = null;
            slot.Child = _root;
            form.Controls.Add(WpfUi.Host(slot));
            form.FormClosed += (sender, args) =>
            {
                slot.Child = null;
                Child = _root;
                _fullscreenForm = null;
            };
            _fullscreenForm = form;
            form.Show();
            _surface.Focus();
        }

        private void OnFullscreenKey(object sender, System.Windows.Input.KeyEventArgs args)
        {
            if (GeoKey(args)) { return; }
            if (_fullscreenForm != null && args.Key == System.Windows.Input.Key.Escape)
            { args.Handled = true; ToggleFullscreen(); }
        }

        public void TakeSnapshot() => UiAsync.Run(null, () => SaveSnapshotAsync(null), "Snapshot");

        // Each one keeps its frame until the disk has it, and the frames of the video use the same memory.
        private const int WaitingSnapshots = 3;
        private int _snapshots;

        // Without a folder: the Desktop. Returns the path, or null. The Desktop can be a folder of OneDrive, so the pool does
        // all work with the disk.
        internal async Task<string> SaveSnapshotAsync(string directory)
        {
            ValidateUiThread();
            if (_displayedVideoFrame == null)
            {
                _lblStatus.Text = "No frame available";
                return null;
            }

            // The picture on screen and its time: a frozen geo snapshot covers the live video, and a frame can be old.
            var frozen = _geoPixels;
            var shown = (Frame: frozen == null ? _displayedVideoFrame : null,
                ReceivedUtc: _geoShown?.ReceivedUtc ?? _displayedVideoFrame.ReceivedUtc);
            const string Saving = "Saving the snapshot…";
            string path = null, file =
                $"NOMAD_{shown.ReceivedUtc.ToLocalTime():yyyyMMdd_HHmmss_fff}_{Guid.NewGuid():N}.png";
            ShowSaved(Saving, WpfTheme.SecondaryText);
            _snapshots++;
            bool saved = await Guard.TryAsync("Snapshot", () =>
            {
                if (_snapshots > WaitingSnapshots)
                { throw new InvalidOperationException("The last snapshots are not saved yet. Wait, then try again."); }
                var frame = shown.Frame?.Retain();
                return _pictures.Run(() =>
                {
                    try
                    {
                        string folder = directory ?? Environment.GetFolderPath(Environment.SpecialFolder.Desktop);
                        if (string.IsNullOrWhiteSpace(folder) || !Path.IsPathRooted(folder))
                        { throw new ArgumentException("An absolute snapshot folder is required."); }
                        path = Path.Combine(folder, file);
                        if (frame != null) { WriteSnapshot(frame.Image, path); }
                        else { NewFile.WritePng(path, frozen); }
                    }
                    finally { frame?.Dispose(); }
                });
            }, NewFile.Notify);
            _snapshots--;
            // The video can stop during the write. Then its text stays: no later frame would bring it back.
            if (!IsDisposed && (_session.IsActive || _lblStatus.Text == Saving))
            {
                ShowSaved(saved ? "Saved: " + file : "Snapshot could not be saved", saved ? WpfTheme.Success : WpfTheme.Error);
            }
            return saved ? path : null;
        }

        private void ShowSaved(string text, Media.Brush color)
        {
            _lblStatus.Text = text; _lblStatus.Foreground = color;
            _savedText = text;
            _savedStatusUntil = System.Diagnostics.Stopwatch.GetTimestamp() + 3 * System.Diagnostics.Stopwatch.Frequency;
        }

        internal static void WriteSnapshot(Bitmap source, string path)
        {
            using (var snapshot = (Bitmap)source.Clone()) { NewFile.WritePng(path, snapshot); }
        }

        internal void UpdateInput(VideoInputProfile input)
        {
            ValidateUiThread();
            input.Validate();
            var wasPlaying = _isPlaying || _playbackRequested;
            _session.ForgetInput();
            StopStream();
            // A draft belongs to the camera profile it started on.
            if (MarkingAirframe) { CancelAirframeMarking(); }
            _input = input.Copy();
            _session.ConfigureTracking(_input);
            SetTrackingMode(_input.TrackingMode == "Area" ? VisualTrackingMode.Area : VisualTrackingMode.Object);
            _session.ConfigureDetection(_session.DetectionEnabled, _input.DetectorModelProfilePath);
            // The Dashboard video has no Play button: it plays each input that the operator selects, also after an error.
            if (wasPlaying || (!_showControls && _host != null)) { StartStream(); }
        }

        public void UpdateStreamUrl(string newUrl)
        {
            ValidateUiThread();
            var wasPlaying = _isPlaying || _playbackRequested;
            StopStream();
            _input.SourceType = "Network";
            _input.CaptureDevicePath = "";
            _input.Url = newUrl ?? "";
            if (wasPlaying)
            {
                StartStream();
            }
        }
    }

    // The video and its overlays, drawn by the player. Black where there is no image, so every point takes the mouse.
    internal sealed class VideoSurface : System.Windows.FrameworkElement
    {
        private readonly EmbeddedVideoPlayer _player;

        internal VideoSurface(EmbeddedVideoPlayer player)
        {
            _player = player;
            Focusable = true;
            FocusVisualStyle = null;
            ClipToBounds = true;
            System.Windows.Input.KeyboardNavigation.SetIsTabStop(this, false);
        }

        // Whole device-independent pixels, the unit of the shared video geometry.
        internal Size Viewport => new Size((int)ActualWidth, (int)ActualHeight);

        protected override void OnRender(Media.DrawingContext graphics) => _player.RenderVideo(this, graphics);
    }
}
