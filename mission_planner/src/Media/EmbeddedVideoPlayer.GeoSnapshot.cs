// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Imaging;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Input;
using MissionPlanner;
using Newtonsoft.Json;
using Media = System.Windows.Media;

namespace NOMAD.MissionPlanner
{
    // Geo snapshots: freeze the live frame with its camera pose, click objects on it, and see the groups of the
    // marked objects as ground circles. Live video goes on behind the frozen frame. Marks of earlier frames show as
    // ghosts; a click on a ghost links to that object. The snapshots belong to one video stream, aircraft and
    // profile: a change clears them, after it saves unsaved ones. NOMAD sends no command from here.
    public partial class EmbeddedVideoPlayer
    {
        private const string GeoHint = "Space or Freeze keeps the live frame and its camera pose. Left-click an " +
            "object to mark it; a click on an amber ghost links to its earlier mark. Right-click removes a mark.";
        private GeoSnapshotSet _geo = new GeoSnapshotSet();
        private bool _geoOn, _geoUnsaved;
        // The frozen snapshot on screen and its pixels; null while the live video shows.
        private GeoSnapshot _geoShown;
        private Media.Imaging.BitmapSource _geoPixels;
        private long _geoVideoGeneration, _geoAircraftGeneration;
        // HOME and autopilot boot of the first freeze (the pose epoch).
        private object _geoEpoch;
        // Bumped at each change of marks or snapshots: a finished save clears _geoUnsaved only for its own revision.
        private int _geoRevision;
        // The live hover indicator, made on the UI timer (not while the view renders).
        private string _geoHover;
        private bool _geoHoverSteady;
        // Marked objects in the displayed live frame, made on the UI timer with that frame's pose; or why not.
        private IReadOnlyList<GeoGhost> _geoLive = Array.Empty<GeoGhost>();
        private GroundCameraEstimate _geoLiveCamera;
        private Size _geoLiveImage;
        private string _geoLiveGap;
        // The object in the label editor; 0 for none. _geoEditing: the editor is being filled, not typed in.
        private int _geoSelected;
        private bool _geoEditing;
        private string _geoFolder;
        private IReadOnlyList<GeoEntity> _geoEntities = Array.Empty<GeoEntity>();
        private GeoClusterReport _geoReport;
        // Parent folder of the snapshot folders; tests set it.
        internal string GeoDirectory { get; set; }
        internal GeoSnapshotSet GeoSnapshots => _geo;
        internal GeoSnapshot GeoShown => _geoShown;
        internal GeoClusterReport GeoReport => _geoReport;
        internal IReadOnlyList<MapPin> GeoPins { get; private set; } = Array.Empty<MapPin>();
        internal string GeoFolder => _geoFolder;
        internal IReadOnlyList<GeoGhost> GeoLiveMarkers => _geoLive;
        internal string GeoLiveGap => _geoLiveGap;
        internal int GeoSelected => _geoSelected;
        // The files of the geo snapshots; tests wait for them. The snapshots and the obstacles of the map have their own
        // queue, because the operator selects their folder, and it can be on a disk that does not answer.
        private readonly FileQueue _files = new FileQueue(), _pictures = new FileQueue();
        internal Task GeoWrites => _files.Last;

        private void InitializeGeo()
        {
            VideoControls.GeoSnapshotsButton.Click += (sender, args) => BeginGeo();
            VideoControls.GeoFreezeButton.Click += (sender, args) => ShowGeoResult(FreezeGeoSnapshot());
            VideoControls.GeoLiveButton.Click += (sender, args) => ShowGeoLive();
            VideoControls.GeoExportButton.Click += (sender, args) => ShowGeoResult(ExportGeo());
            VideoControls.GeoCloseButton.Click += (sender, args) => CloseGeo();
            VideoControls.GeoMarksOnVideo.Click += (sender, args) => { UpdateGeoLive(); _surface.InvalidateVisual(); };
            VideoControls.GeoLabel.TextChanged += (sender, args) => EditGeoObject(true);
            VideoControls.GeoDone.Checked += (sender, args) => EditGeoObject(false);
            VideoControls.GeoDone.Unchecked += (sender, args) => EditGeoObject(false);
        }

        // Opens the label editor for a marked object.
        internal void SelectGeoObject(int number)
        {
            ValidateUiThread();
            _geoSelected = number;
            _geoEditing = true;
            VideoControls.GeoObjectName.Text = "Object #" + number;
            VideoControls.GeoLabel.Text = _geo.Label(number);
            VideoControls.GeoDone.IsChecked = _geo.Done(number);
            _geoEditing = false;
            VideoControls.GeoObjectEditor.Visibility = System.Windows.Visibility.Visible;
            _surface.InvalidateVisual();
        }

        // The operator changed the label (label true) or Done of the selected object; each applies by itself.
        private void EditGeoObject(bool label)
        {
            if (_geoEditing || _geoSelected == 0) { return; }
            CheckGeoBinding();
            if (_geoSelected == 0) { return; }
            if (!label) { _geo.SetDone(_geoSelected, VideoControls.GeoDone.IsChecked == true); }
            string refusal = label ? _geo.SetLabel(_geoSelected, VideoControls.GeoLabel.Text) : null;
            if (refusal != null) { UpdateGeoHint(refusal); return; }
            _geoUnsaved = true;
            RefreshGeo();
        }

        internal void BeginGeo()
        {
            ValidateUiThread();
            _geoOn = true;
            VideoControls.GeoBar.Visibility = System.Windows.Visibility.Visible;
            UpdateGeoHint(null);
            _surface.Focus();
        }

        internal void CloseGeo()
        {
            ValidateUiThread();
            ClearGeo(null);
            _geoOn = false;
            VideoControls.GeoBar.Visibility = System.Windows.Visibility.Collapsed;
            _surface.InvalidateVisual();
        }

        // Freezes the displayed frame; returns null, or why not.
        internal string FreezeGeoSnapshot()
        {
            ValidateUiThread();
            CheckGeoBinding();
            var frame = _displayedVideoFrame;
            if (frame?.Fresh != true || frame.Generation != _session.Generation)
            { return "Play live video before you freeze a frame."; }
            if (!_input.TrackingCalibrated) { return "Calibrate this camera in Settings → Video first."; }
            if (!TryTargetHeight(out double target)) { return "Enter a target height from -5 to 50 m."; }
            var camera = frame.Motion?.IsCurrent == true ? frame.Motion.Camera : null;
            if (camera == null)
            { return "No camera pose for this frame: " + (frame.Motion?.CameraGap ?? "no aircraft telemetry") + "."; }
            double above = camera.AltitudeMslMeters - camera.HomeAltitudeMslMeters - camera.GroundHeightAboveHomeMeters -
                target;
            if (!(above >= 1)) { return "The camera must be at least 1 m above the target height."; }
            if (_geo.Snapshots.Count > 0 && !ReferenceEquals(_geoEpoch, camera.Epoch))
            { ClearGeo("Geo snapshots cleared: HOME or the autopilot changed."); }
            // ponytail: speed and turn rate at the freeze, not at the frame time; position packets come up to 1 s
            // apart, more than the camera delay. Interpolate in VideoMotionHistory if the indicator must be exact.
            HoverMotion(out double speed, out double rate);
            string hover = GeoSnapshotSet.Hover(speed, rate, camera, null, out var issues);
            // A click or drag started on the live video ends here: it must not select behind the frozen frame.
            _clickTimer?.Stop(); _clickSurface = null;
            if (_dragSurface != null) { _dragSurface.ReleaseMouseCapture(); _dragSurface = null; }
            if (_geo.Snapshots.Count == 0)
            {
                _geoVideoGeneration = frame.Generation;
                _geoAircraftGeneration = OutputController.Generation;
                _geoEpoch = camera.Epoch;
                string parent = GeoDirectory ?? Path.Combine(NOMADStorage.PluginsDirectory, "NOMAD", "geo-snapshots");
                _geoFolder = Path.Combine(parent, "geo_" + DateTime.UtcNow.ToString("yyyyMMdd_HHmmss",
                    CultureInfo.InvariantCulture) + "_" + Guid.NewGuid().ToString("N").Substring(0, 8));
            }
            // Before the change of the snapshots: this can fail, and the picture and its time belong together.
            var pixels = FrozenPixels(frame.Image);
            var snapshot = _geo.Add(camera, frame.Image.Size, frame.Sequence, frame.ReceivedUtc, target, hover, issues);
            snapshot.CameraDelayMs = _input.PictureDelayMs;
            _geoShown = snapshot;
            _geoPixels = pixels;
            var retained = frame.Retain();
            string png = Path.Combine(_geoFolder, "snapshot_" + snapshot.Number + ".png");
            QueueGeoWrite(() =>
            {
                try { Directory.CreateDirectory(Path.GetDirectoryName(png)); WriteSnapshot(retained.Image, png); }
                catch { snapshot.PictureLost = true; throw; }
                finally { retained.Dispose(); }
            });
            _geoUnsaved = true;
            RefreshGeo();
            return null;
        }

        internal void ShowGeoLive()
        {
            _geoShown = null; _geoPixels = null;
            UpdateGeoLive();
            UpdateGeoHint(null);
            _surface.InvalidateVisual();
        }

        // Adds a mark on the frozen frame at an image pixel; returns null, or why not. pick: image pixels.
        internal string AddGeoMark(PointF pixel, float pick = GeoSnapshotSet.PickPixels)
        {
            ValidateUiThread();
            CheckGeoBinding();
            if (_geoShown == null) { return "Freeze a frame first."; }
            string refusal = _geo.Mark(_geoShown, _input, pixel, pick);
            if (refusal == null) { _geoUnsaved = true; RefreshGeo(); }
            return refusal;
        }

        internal bool RemoveGeoMark(PointF pixel, float pick = GeoSnapshotSet.PickPixels)
        {
            ValidateUiThread();
            CheckGeoBinding();
            if (_geoShown == null || !_geo.Unmark(_geoShown, pixel, pick)) { return false; }
            _geoUnsaved = true;
            RefreshGeo();
            return true;
        }

        // Queues the JSON of every snapshot (its pose, marks and the groups); returns null, or why not. The hint
        // says "saved" only after the files are written. cleared: the reason the snapshots are cleared, for the hint.
        internal string ExportGeo(string cleared = null)
        {
            ValidateUiThread();
            if (_geo.Snapshots.Count == 0) { return "No geo snapshot to save."; }
            string folder = _geoFolder;
            var set = _geo;
            int revision = _geoRevision;
            var files = _geo.Snapshots.Select(snapshot => Tuple.Create(
                Path.Combine(folder, "snapshot_" + snapshot.Number + ".json"),
                JsonConvert.SerializeObject(GeoMetadata(snapshot), Formatting.Indented))).ToArray();
            QueueGeoWrite(() =>
            {
                Directory.CreateDirectory(folder);
                foreach (var file in files) { WriteReplacing(file.Item1, file.Item2); }
            }, failure =>
            {
                bool current = ReferenceEquals(set, _geo);
                // The writes run one after the other, so the result of each picture is known here.
                string lost = string.Join(", ", set.Snapshots.Where(item => item.PictureLost).Select(item => item.Number));
                if (failure == null && lost == "" && current && revision == _geoRevision) { _geoUnsaved = false; }
                // A new set owns the hint once the cleared set is replaced.
                if (!current && (cleared == null || _geo.Snapshots.Count > 0)) { return; }
                UpdateGeoHint((cleared == null ? "" : cleared + " ") +
                    (failure != null ? "They could not be saved in " + folder + ": " + failure.Message :
                    lost == "" ? "Saved in " + folder + "." : "Picture missing for snapshot " + lost +
                    ". The other files are in " + folder + ". Freeze again to get a picture."));
            });
            UpdateGeoHint((cleared == null ? "" : cleared + " ") + "Saving in " + folder + ".");
            return null;
        }

        // An antivirus can have a new file open for a moment, so a write tries again for 1 s. Runs away from the UI thread.
        private static void WriteReplacing(string path, string text)
        {
            var clock = System.Diagnostics.Stopwatch.StartNew();
            while (true)
            {
                try { ReplaceOnce(path, text); return; }
                catch (Exception error) when (MediaWorkerFolders.IsFileError(error) && clock.ElapsedMilliseconds < 1000)
                { Thread.Sleep(100); }
            }
        }

        // A whole new file or the old one: a write that fails leaves an earlier save as it was.
        private static void ReplaceOnce(string path, string text)
        {
            string temporary = path + ".tmp";
            try
            {
                File.WriteAllText(temporary, text);
                if (File.Exists(path)) { File.Replace(temporary, path, null); }
                else { File.Move(temporary, path); }
            }
            finally { if (File.Exists(temporary)) { File.Delete(temporary); } }
        }

        // Saves unsaved snapshots, then removes them all, their map pins and the frozen frame.
        private void ClearGeo(string reason)
        {
            if (_geo.Snapshots.Count == 0) { return; }
            bool save = _geoUnsaved;
            if (save) { ExportGeo(reason); }
            _geo = new GeoSnapshotSet();
            _geoShown = null; _geoPixels = null; _geoFolder = null; _geoUnsaved = false; _geoRevision++;
            _geoLive = Array.Empty<GeoGhost>(); _geoLiveCamera = null; _geoLiveGap = null;
            RefreshGeo();
            if (reason == null) { return; }
            if (!save) { UpdateGeoHint(reason); }
            SetTrackingStatus(reason);
        }

        // Snapshots belong to the video stream, aircraft, profile and pose epoch (HOME, autopilot boot) of the first
        // freeze. The epoch comes from the displayed frame while its pose is current.
        private void CheckGeoBinding()
        {
            if (_geo.Snapshots.Count == 0) { return; }
            var frame = _displayedVideoFrame;
            object epoch = frame?.Fresh == true && frame.Motion?.IsCurrent == true ? frame.Motion.Epoch : null;
            if (_geoVideoGeneration != _session.Generation)
            { ClearGeo("Geo snapshots cleared: the video stream changed."); }
            else if (_geoAircraftGeneration != OutputController.Generation)
            { ClearGeo("Geo snapshots cleared: the aircraft, connection or profile changed."); }
            else if (epoch != null && !ReferenceEquals(epoch, _geoEpoch))
            { ClearGeo("Geo snapshots cleared: HOME or the autopilot changed."); }
        }

        // After a change of marks or snapshots: groups, hint, map pins and the view.
        private void RefreshGeo()
        {
            _geoRevision++;
            _geoEntities = _geo.Entities();
            _geoReport = _geoEntities.Count == 0 ? null : _geo.Groups(_geoEntities);
            GeoPins = _geoReport == null ? Array.Empty<MapPin>() : _geo.MapPins(_geoEntities, _geoReport);
            FlightDataPins.Show(GeoPins);
            if (_geoSelected != 0 && _geoEntities.All(entity => entity.Number != _geoSelected))
            {
                _geoSelected = 0;
                if (VideoControls != null)
                { VideoControls.GeoObjectEditor.Visibility = System.Windows.Visibility.Collapsed; }
            }
            UpdateGeoHint(null);
            _surface.InvalidateVisual();
        }

        private void UpdateGeoHint(string message)
        {
            if (VideoControls == null) { return; }
            string text = message ?? GeoHint;
            if (message == null && _geo.Snapshots.Count > 0)
            {
                var report = _geoReport;
                text = (_geoShown == null ? "Live. " : "Frozen frame " + _geoShown.Number + " of " +
                    _geo.Snapshots.Count + ". ") + _geoEntities.Count + " objects" + (report == null ? "." :
                    " in groups of " + string.Join(", ", report.Connected.Select(group => group.Members.Count)
                    .OrderByDescending(size => size)) + " (" + report.RadiusMeters.ToString("0.#",
                    CultureInfo.InvariantCulture) + " m link).");
                if (_geoShown != null && _geoShown.HoverIssues.Count > 0)
                { text += " Not a steady hover: " + string.Join(", ", _geoShown.HoverIssues) + "."; }
                if (report != null && report.Warnings.Count > 0) { text += " " + string.Join(" ", report.Warnings); }
            }
            VideoControls.GeoHint.Text = text;
        }

        private void ShowGeoResult(string refusal) { if (refusal != null) { UpdateGeoHint(refusal); } }

        private bool TryTargetHeight(out double meters)
        {
            string text = VideoControls.GeoTargetHeight.Text?.Trim() ?? "";
            return (double.TryParse(text, NumberStyles.Float, CultureInfo.CurrentCulture, out meters) ||
                double.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out meters)) &&
                GeoMath.Finite(meters) && meters >= -5 && meters <= 50;
        }

        // Ground speed (m/s) and turn rate (deg/s) of the selected aircraft now; NaN when not fresh.
        private void HoverMotion(out double speed, out double rate)
        {
            speed = rate = double.NaN;
            var target = _aircraft == null ? null : OutputController.CaptureTarget(_aircraft);
            var mav = target?.Connection.MAV;
            if (!FreshAircraft(target, mav)) { return; }
            var position = FreshPacket(target, mav, MAVLink.MAVLINK_MSG_ID.GLOBAL_POSITION_INT,
                VideoMotionHistory.PositionGapSeconds);
            if (position != null)
            {
                var value = position.ToStructure<MAVLink.mavlink_global_position_int_t>();
                speed = Math.Sqrt((double)value.vx * value.vx + (double)value.vy * value.vy) / 100;
            }
            var attitude = FreshPacket(target, mav, MAVLink.MAVLINK_MSG_ID.ATTITUDE, .5);
            if (attitude != null)
            {
                var value = attitude.ToStructure<MAVLink.mavlink_attitude_t>();
                rate = Math.Sqrt(value.rollspeed * value.rollspeed + value.pitchspeed * value.pitchspeed +
                    value.yawspeed * value.yawspeed) * 180 / Math.PI;
            }
        }

        private static MAVLink.MAVLinkMessage FreshPacket(OutputController.NativeTarget target, MAVState mav,
            MAVLink.MAVLINK_MSG_ID id, double seconds)
        {
            var packet = mav.getPacketLast((uint)id);
            if (packet == null || packet.sysid != target.System || packet.compid != target.Component ||
                packet.rxtime.Kind != DateTimeKind.Utc) { return null; }
            double age = (DateTime.UtcNow - packet.rxtime).TotalSeconds;
            return age >= 0 && age <= seconds ? packet : null;
        }

        // done runs on the UI thread after the write, with its error or null.
        private void QueueGeoWrite(Action write, Action<Exception> done = null)
        {
            _files.Run(write).ContinueWith(finished =>
            {
                var failure = finished.Exception?.GetBaseException();
                if (failure != null) { Log.Error("Geo snapshot files could not be saved: " + failure.Message); }
                Dispatcher.BeginInvoke(new Action(() =>
                {
                    if (IsDisposed)
                    {
                        // A closed window has no status bar.
                        if (failure != null) { Guard.Notify("Geo snapshot save", failure); }
                        return;
                    }
                    if (failure != null)
                    { SetTrackingStatus("Geo snapshot files could not be saved; check the output folder"); }
                    done?.Invoke(failure);
                }));
            }, CancellationToken.None, TaskContinuationOptions.None, TaskScheduler.Default);
        }

        // Saves unsaved snapshots. At the plugin stop, waits up to 3 s for the files, because the process can end. The
        // close of one window does not wait: this thread also sends the setpoints of the other window.
        private void FlushFiles()
        {
            ClearGeo(null);
            if (!_pluginStopped) { return; }
            var clock = System.Diagnostics.Stopwatch.StartNew();
            bool geo = _files.Wait(3000), pictures = _pictures.Wait(Math.Max(0, 3000 - (int)clock.ElapsedMilliseconds));
            if (!geo || !pictures) { Log.Warn("NOMAD stopped before the disk had all pictures."); }
        }

        private object GeoMetadata(GeoSnapshot snapshot)
        {
            var camera = snapshot.Camera;
            var report = _geoReport;
            object Group(GeoGroup group) => new
            {
                Objects = group.Members.Select(index => _geoEntities[index].Number).ToArray(),
                CentreNorthMeters = group.North, CentreEastMeters = group.East, group.RadiusMeters, group.Warned,
            };
            return new
            {
                SchemaVersion = 1, SavedUtc = DateTime.UtcNow, InputName = _input.Name, Snapshot = snapshot.Number,
                FrameSequence = snapshot.Sequence, FrameReceivedUtc = snapshot.ReceivedUtc,
                Width = snapshot.Image.Width, Height = snapshot.Image.Height,
                HorizontalFovDeg = _input.HorizontalFovDeg, snapshot.CameraDelayMs,
                snapshot.TargetHeightMeters,
                Pose = new
                {
                    LatitudeDeg = camera.Latitude, LongitudeDeg = camera.Longitude, camera.AltitudeMslMeters,
                    camera.HomeAltitudeMslMeters, camera.GroundHeightAboveHomeMeters, camera.GroundSource,
                    snapshot.HeightAboveTargetMeters, PitchDeg = camera.PitchDegrees, RollDeg = camera.RollDegrees,
                    HeadingDeg = camera.HeadingDegrees, camera.Source,
                },
                snapshot.Hover, snapshot.HoverIssues,
                Marks = snapshot.Marks.Select(mark => new
                {
                    Object = mark.Number, PixelX = mark.Pixel.X, PixelY = mark.Pixel.Y, NorthMeters = mark.North,
                    EastMeters = mark.East, LatitudeDeg = mark.Latitude, LongitudeDeg = mark.Longitude,
                    LinkedToEarlierMark = mark.Linked, Label = _geo.Label(mark.Number), Done = _geo.Done(mark.Number),
                    PositionFromThisFrame = _geoEntities.Any(entity => ReferenceEquals(entity.Mark, mark)),
                }).ToArray(),
                // Group centres are metres north and east of the camera of snapshot 1.
                Groups = report == null ? null : new
                {
                    LinkMeters = report.RadiusMeters, Groups = report.Connected.Select(Group).ToArray(),
                    report.Warnings,
                },
                Note = "Camera estimates from telemetry and operator clicks; not a measured survey.",
            };
        }

        // A frozen copy of the frame pixels for the view.
        private static Media.Imaging.BitmapSource FrozenPixels(Bitmap image)
        {
            var bits = image.LockBits(new Rectangle(Point.Empty, image.Size), ImageLockMode.ReadOnly,
                PixelFormat.Format32bppArgb);
            try
            {
                var source = Media.Imaging.BitmapSource.Create(image.Width, image.Height, 96, 96,
                    Media.PixelFormats.Bgr32, null, bits.Scan0, bits.Stride * image.Height, bits.Stride);
                source.Freeze();
                return source;
            }
            finally { image.UnlockBits(bits); }
        }

        // A left click on a live marker selects its object; true when it was used here. A click outside every
        // marker goes on to target selection. Only for the displayed frame whose pose made the markers.
        private bool GeoLiveMouse(VideoSurface surface, MouseButton button, Point position)
        {
            if (_geoShown != null || button != MouseButton.Left) { return false; }
            CheckGeoBinding();
            var frame = _displayedVideoFrame;
            var camera = _geoLiveCamera;
            if (camera == null || _geoLive.Count == 0 || frame?.Fresh != true ||
                !ReferenceEquals(frame.Motion?.Camera, camera) ||
                !VideoGeometry.TryImagePoint(position, _geoLiveImage, surface.Viewport, out var live)) { return false; }
            var area = VideoGeometry.ImageRectangle(_geoLiveImage, surface.Viewport);
            float pick = GeoSnapshotSet.PickPixels * _geoLiveImage.Width / Math.Max(1, area.Width);
            var picked = GeoSnapshotSet.Pick(_geoLive, camera, _geoLiveImage, _input, live, pick);
            if (picked == null) { return false; }
            // The video takes the keys again: Space freezes, it does not type into the label box.
            surface.Focus();
            SelectGeoObject(picked.Number);
            return true;
        }

        // Mouse input on a frozen frame; true when it was used here (selection must ignore it).
        private bool GeoMouse(VideoSurface surface, MouseButton button, Point position)
        {
            var shown = _geoShown;
            if (shown == null) { return false; }
            surface.Focus();
            if (!VideoGeometry.TryImagePoint(position, shown.Image, surface.Viewport, out var pixel)) { return true; }
            // The pick distance is in view pixels, whatever the image size.
            var area = VideoGeometry.ImageRectangle(shown.Image, surface.Viewport);
            float pick = GeoSnapshotSet.PickPixels * shown.Image.Width / Math.Max(1, area.Width);
            if (button == MouseButton.Left) { ShowGeoResult(AddGeoMark(pixel, pick)); }
            else if (button == MouseButton.Right) { RemoveGeoMark(pixel, pick); }
            return true;
        }

        // Space freezes while geo snapshots are open, except while the operator types in a text box.
        private bool GeoKey(KeyEventArgs args)
        {
            if (!_geoOn || args.Key != Key.Space || args.OriginalSource is System.Windows.Controls.Primitives.TextBoxBase)
            { return false; }
            args.Handled = true;
            ShowGeoResult(FreezeGeoSnapshot());
            return true;
        }

        private static readonly Media.Pen GeoGroupPen = Pen(WpfTheme.Success, 2);
        private static readonly Media.Pen GeoWarnedPen = Pen(WpfTheme.Warning, 2);
        private static readonly Media.Pen GeoGhostPen = Pen(WpfTheme.Warning, 1.5, true);
        private static readonly Media.Pen GeoMarkPen = Pen(WpfTheme.Brush(NOMADTheme.OVERLAY_TARGET, 255), 2);

        // The frozen frame and its marks, ghosts and group circles; false while the live video shows.
        private bool PaintGeoSnapshot(VideoSurface surface, Media.DrawingContext graphics)
        {
            var shown = _geoShown;
            if (shown == null || _geoPixels == null) { return false; }
            var area = VideoGeometry.ImageRectangle(shown.Image, surface.Viewport);
            graphics.DrawImage(_geoPixels, ToRect(area));
            graphics.PushClip(new Media.RectangleGeometry(ToRect(area)));
            float scale = area.Width / shown.Image.Width;
            bool Inside(PointF pixel) => pixel.X >= 0 && pixel.Y >= 0 && pixel.X <= shown.Image.Width &&
                pixel.Y <= shown.Image.Height;
            System.Windows.Point At(PointF pixel) => new System.Windows.Point(area.X + pixel.X * scale,
                area.Y + pixel.Y * scale);
            var report = _geoReport;
            for (int index = 0; report != null && index < report.Connected.Count; index++)
            {
                var group = report.Connected[index];
                if (group.RadiusMeters <= 0) { continue; }
                var outline = _geo.GroupCircle(shown, _input, group);
                if (outline.Length < 2) { continue; }
                var pen = group.Warned ? GeoWarnedPen : GeoGroupPen;
                DrawOutline(graphics, pen, outline.Select(At).ToArray());
                var inside = outline.Where(Inside).OrderBy(point => point.Y).ToArray();
                if (inside.Length == 0) { continue; }
                var top = inside[0];
                DrawLabel(surface, graphics, "Group " + (index + 1) + ": " + group.Members.Count, pen.Brush,
                    At(top).X, At(top).Y, .5, 1, area);
            }
            foreach (var ghost in _geo.Ghosts(shown, _input))
            {
                if (ghost.Ring.Length > 1) { DrawOutline(graphics, GeoGhostPen, ghost.Ring.Select(At).ToArray()); }
                var centre = At(ghost.Pixel);
                graphics.DrawEllipse(null, GeoGhostPen, centre, 3, 3);
                DrawLabel(surface, graphics, _geo.Name(ghost.Number), GeoGhostPen.Brush, centre.X + 6, centre.Y, 0, .5,
                    area);
            }
            foreach (var mark in shown.Marks)
            {
                var centre = At(mark.Pixel);
                graphics.DrawEllipse(null, GeoMarkPen, centre, 5, 5);
                DrawLabel(surface, graphics, _geo.Name(mark.Number), GeoMarkPen.Brush, centre.X + 8, centre.Y, 0, .5,
                    area);
            }
            graphics.Pop();
            bool steady = shown.HoverIssues.Count == 0;
            DrawLabel(surface, graphics, "FROZEN " + shown.Number + (steady ? "" : " (not a steady hover)") + " | " +
                shown.Hover, steady ? WpfTheme.Info : WpfTheme.Warning, area.X + area.Width / 2, area.Bottom - 8, .5, 1,
                area);
            return true;
        }

        // On the UI timer: the marked objects in the displayed live frame, with that frame's own pose (camera delay
        // applied). No pose, a stale frame or another pose epoch: no markers, and the reason.
        private void UpdateGeoLive()
        {
            _geoLive = Array.Empty<GeoGhost>(); _geoLiveCamera = null; _geoLiveGap = null;
            var frame = _displayedVideoFrame;
            if (_geoShown != null || frame == null || _geoEntities.Count == 0 ||
                VideoControls?.GeoMarksOnVideo.IsChecked != true) { return; }
            var camera = frame.Fresh && frame.Motion?.IsCurrent == true ? frame.Motion.Camera : null;
            if (!frame.Fresh) { _geoLiveGap = "the video frame is stale"; }
            else if (camera == null) { _geoLiveGap = frame.Motion?.CameraGap ?? "no camera pose"; }
            else if (!ReferenceEquals(camera.Epoch, _geoEpoch)) { _geoLiveGap = "HOME or the autopilot changed"; }
            else if (!_input.TrackingCalibrated) { _geoLiveGap = "the camera is not calibrated"; }
            if (_geoLiveGap != null) { return; }
            _geoLiveCamera = camera;
            _geoLiveImage = frame.Image.Size;
            _geoLive = GeoSnapshotSet.LiveMarkers(_geoEntities, camera, _geoLiveImage, _input);
        }

        private static readonly Media.Pen GeoDonePen = Pen(WpfTheme.Success, 2);
        private static readonly Media.Pen GeoOpenPen = Pen(WpfTheme.Warning, 2);

        // The marked objects on the live video: a 2 m ground ring and the name; done green, others amber.
        private void PaintGeoLive(VideoSurface surface, Media.DrawingContext graphics)
        {
            var frame = _displayedVideoFrame;
            if (_geoShown != null || frame == null) { return; }
            var area = VideoGeometry.ImageRectangle(frame.Image.Size, surface.Viewport);
            if (_geoLiveGap != null)
            {
                DrawLabel(surface, graphics, "Marks not shown: " + _geoLiveGap, WpfTheme.Warning,
                    area.X + area.Width / 2, area.Y + 56, .5, 0, area);
                return;
            }
            if (_geoLive.Count == 0 || frame.Image.Size != _geoLiveImage) { return; }
            float scale = area.Width / frame.Image.Width;
            System.Windows.Point At(PointF pixel) => new System.Windows.Point(area.X + pixel.X * scale,
                area.Y + pixel.Y * scale);
            graphics.PushClip(new Media.RectangleGeometry(ToRect(area)));
            foreach (var marker in _geoLive)
            {
                var pen = _geo.Done(marker.Number) ? GeoDonePen : GeoOpenPen;
                if (marker.Ring.Length > 1) { DrawOutline(graphics, pen, marker.Ring.Select(At).ToArray()); }
                var centre = At(marker.Pixel);
                graphics.DrawEllipse(null, pen, centre, marker.Number == _geoSelected ? 5 : 3,
                    marker.Number == _geoSelected ? 5 : 3);
                DrawLabel(surface, graphics, _geo.Name(marker.Number), pen.Brush, centre.X + 7, centre.Y, 0, .5, area);
            }
            graphics.Pop();
        }

        // On the UI timer: the live hover indicator for the displayed frame.
        private void UpdateGeoHover()
        {
            var frame = _displayedVideoFrame;
            if (!_geoOn || frame == null) { _geoHover = null; return; }
            var camera = frame.Fresh && frame.Motion?.IsCurrent == true ? frame.Motion.Camera : null;
            string gap = frame.Fresh ? frame.Motion?.CameraGap : "the video frame is stale";
            HoverMotion(out double speed, out double rate);
            string text = GeoSnapshotSet.Hover(speed, rate, camera, gap, out var issues);
            _geoHoverSteady = issues.Count == 0;
            _geoHover = (_geoHoverSteady ? "Steady. " : "Not steady: " + string.Join(", ", issues) + ". ") + text;
        }

        // The hover indicator on the live video while geo snapshots are open.
        private void PaintGeoHover(VideoSurface surface, Media.DrawingContext graphics)
        {
            var frame = _displayedVideoFrame;
            string text = _geoHover;
            if (!_geoOn || _geoShown != null || frame == null || text == null) { return; }
            var area = VideoGeometry.ImageRectangle(frame.Image.Size, surface.Viewport);
            DrawLabel(surface, graphics, text, _geoHoverSteady ? WpfTheme.Success : WpfTheme.Warning,
                area.X + area.Width / 2, area.Bottom - 8, .5, 1, area);
        }

        private static void DrawOutline(Media.DrawingContext graphics, Media.Pen pen, System.Windows.Point[] points)
        {
            var outline = new Media.StreamGeometry();
            using (var context = outline.Open())
            {
                context.BeginFigure(points[0], false, true);
                context.PolyLineTo(points.Skip(1).ToArray(), true, false);
            }
            outline.Freeze();
            graphics.DrawGeometry(null, pen, outline);
        }
    }
}
