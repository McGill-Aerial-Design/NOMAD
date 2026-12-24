// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Media.Media3D;
using WinForms = System.Windows.Forms;

namespace NOMAD.MissionPlanner
{
    // Aircraft and camera pose in the map frame: ENU metres from HOME, degrees clockwise from north, pitch up positive.
    internal sealed class MapPose
    {
        internal double East { get; }
        internal double North { get; }
        internal double Up { get; }
        internal double AircraftHeading { get; }
        internal double CameraHeading { get; }
        internal double CameraPitch { get; }
        internal double HorizontalFov { get; }
        internal MapPose(double east, double north, double up, double aircraftHeading, double cameraHeading,
            double cameraPitch, double horizontalFov)
        {
            East = east; North = north; Up = up; AircraftHeading = aircraftHeading; CameraHeading = cameraHeading;
            CameraPitch = cameraPitch; HorizontalFov = horizontalFov;
        }
    }

    // 3D view of what depth found: confirmed obstacles (what ArduPilot gets) as columns coloured by height above
    // HOME, and open ground as flat tiles. The aircraft, its camera view and the camera ray move live (15 Hz); the
    // obstacles, ground and flight trail rebuild once per second. Orbit: drag to turn, wheel to zoom, centred on
    // the aircraft. Camera view: the scene from the gimbal camera pose and field of view.
    // WPF draws in (east, up, -north): Y is up and the frame is right-handed.
    [global::MissionPlanner.Utilities.PreventTheming]
    internal sealed class MapViewer : NOMADForm
    {
        internal const int MaximumShownCells = 20000, MaximumShownTiles = 40000, MaximumTrail = 2000;
        private static readonly (double Top, Color Colour)[] Bands =
        {
            (1.5, Color.FromRgb(120, 100, 70)), (5, Color.FromRgb(60, 150, 60)), (10, Color.FromRgb(220, 190, 40)),
            (double.MaxValue, Color.FromRgb(220, 70, 50)),
        };
        private readonly ObstacleMemory _map;
        private readonly GroundGrid _ground;
        private readonly Func<MapPose> _pose;
        private readonly Viewport3D _view = new Viewport3D();
        private readonly ModelVisual3D _cells = new ModelVisual3D(), _groundLayer = new ModelVisual3D(),
            _trailLayer = new ModelVisual3D(), _aircraft = new ModelVisual3D();
        private readonly PerspectiveCamera _camera = new PerspectiveCamera
        { FieldOfView = 60, NearPlaneDistance = .3, FarPlaneDistance = 3000 };
        private readonly TextBlock _status = new TextBlock { VerticalAlignment = VerticalAlignment.Center };
        private readonly TextBlock _saveStatus = new TextBlock { VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(6, 6, 0, 8) };
        private readonly ComboBox _mode = new ComboBox { Width = 130, Items = { "Orbit", "Camera view" } };
        private readonly CheckBox _showCells = new CheckBox { Content = "Obstacles", IsChecked = true };
        private readonly CheckBox _showGround = new CheckBox { Content = "Ground", IsChecked = true };
        private readonly WinForms.Timer _refresh = new WinForms.Timer { Interval = 1000 };
        private readonly WinForms.Timer _live = new WinForms.Timer { Interval = 66 };
        private readonly List<Point3D> _trail = new List<Point3D>();
        private readonly FileQueue _files;
        private double _azimuth = 45, _elevation = 35, _distance = 70;
        private Point _drag;
        private MapPose _lastPose;
        private int _groundVersion = -1;
        private int _obstacleCount, _pastCount, _groundCount, _scans, _turningScans;
        private int _generation;
        private bool _building, _rebuildPending, _closed;

        internal MapViewer(ObstacleMemory map, GroundGrid ground, Func<MapPose> pose, FileQueue files = null)
        {
            _files = files ?? new FileQueue();
            _map = map; _ground = ground; _pose = pose;
            Text = "NOMAD 3D map"; Width = 1000; Height = 700;
            _mode.SelectedIndex = 0;
            _mode.ToolTip = "Orbit: drag to turn and wheel to zoom around the aircraft. " +
                "Camera view: the map seen from the gimbal camera, as the aircraft sees it.";
            _mode.SelectionChanged += (sender, args) => Live();
            _showCells.ToolTip = "Confirmed obstacles. Coloured by height above HOME: confirmed in the last " +
                ObstacleMemory.MemorySeconds + " s, so ArduPilot gets them. Grey: confirmed before; ArduPilot no " +
                "longer gets them.";
            _showGround.ToolTip = "Ground the camera saw as open and level, drawn at the autopilot's ground height. " +
                "Depth from one camera cannot measure hills. For viewing only; it is not used to fly.";
            _showCells.Click += (sender, args) => { _generation++; Rebuild(); };
            _showGround.Click += (sender, args) => { _groundVersion = -1; _generation++; Rebuild(); };
            var saveCells = WpfUi.Action("Save obstacles", SaveObstacles);
            saveCells.ToolTip = "Save every confirmed obstacle cell as a PLY point cloud.";
            var clear = WpfUi.Action("Clear", ClearMap);
            clear.ToolTip = "Forget every obstacle, the ground and the trail.";
            var bar = new WrapPanel { Margin = new Thickness(6, 6, 6, 0) };
            foreach (UIElement item in new UIElement[] { _mode, _showCells, _showGround, saveCells, clear, _saveStatus })
            { bar.Children.Add(item); }
            _showCells.Margin = _showGround.Margin = new Thickness(6, 6, 12, 8);
            _status.Margin = new Thickness(8, 0, 8, 6);
            _status.TextWrapping = TextWrapping.Wrap;
            _view.Camera = _camera;
            // Only white ambient light: faces carry baked shading.
            _view.Children.Add(new ModelVisual3D { Content = new AmbientLight(Colors.White) });
            _view.Children.Add(new ModelVisual3D { Content = Floor() });
            _view.Children.Add(_groundLayer);
            _view.Children.Add(_cells);
            // Last, so the translucent trail and camera view blend over the rest.
            _view.Children.Add(_trailLayer);
            _view.Children.Add(_aircraft);
            // Dim sky over dim ground: unmapped space reads as unknown, not as a hole.
            var sky = new LinearGradientBrush(Color.FromRgb(44, 54, 70), Color.FromRgb(18, 21, 28), 90);
            sky.Freeze();
            var surface = new Border { Background = sky, Child = _view };
            surface.MouseLeftButtonDown += (sender, args) => { _drag = args.GetPosition(surface); surface.CaptureMouse(); };
            surface.MouseLeftButtonUp += (sender, args) => surface.ReleaseMouseCapture();
            surface.MouseMove += (sender, args) => Orbit(surface, args);
            surface.MouseWheel += (sender, args) =>
            { _distance = Math.Max(5, Math.Min(800, _distance * (args.Delta > 0 ? .85 : 1.18))); Live(); };
            var top = new StackPanel();
            top.Children.Add(bar); top.Children.Add(_status);
            var root = new DockPanel { Background = WpfTheme.Card };
            DockPanel.SetDock(top, System.Windows.Controls.Dock.Top);
            root.Children.Add(top); root.Children.Add(surface);
            var host = WpfUi.Host(root);
            host.Dock = WinForms.DockStyle.Fill;
            Controls.Add(host);
            _refresh.Tick += (sender, args) => Rebuild();
            _live.Tick += (sender, args) => Live();
            Shown += (sender, args) => { RefreshView(); _refresh.Start(); _live.Start(); };
            FormClosed += (sender, args) => CloseMap();
            AccessibleName = Text;
        }

        private void CloseMap()
        {
            _closed = true; _generation++; _rebuildPending = false;
            _refresh.Stop(); _live.Stop(); _refresh.Dispose(); _live.Dispose();
        }

        protected override void Dispose(bool disposing)
        {
            if (disposing) { CloseMap(); }
            base.Dispose(disposing);
        }

        internal bool IsBuilding => _building || _rebuildPending;
        private bool IsClosed => _closed || IsDisposed || Disposing;
        internal void RefreshView() { Live(); Rebuild(); }
        private bool CameraView => _mode.SelectedIndex == 1;
        private static double Now() => Stopwatch.GetTimestamp() / (double)Stopwatch.Frequency;
        private static Point3D At(double east, double north, double up) => new Point3D(east, up, -north);

        // Unit direction for a heading (clockwise from north) and a pitch (up positive), in WPF axes.
        internal static Vector3D Direction(double headingDegrees, double pitchDegrees)
        {
            double heading = headingDegrees * Math.PI / 180, pitch = pitchDegrees * Math.PI / 180;
            return new Vector3D(Math.Cos(pitch) * Math.Sin(heading), Math.Sin(pitch), -Math.Cos(pitch) * Math.Cos(heading));
        }

        private void Orbit(IInputElement surface, MouseEventArgs args)
        {
            if (args.LeftButton != MouseButtonState.Pressed || CameraView) { return; }
            var position = args.GetPosition(surface);
            _azimuth -= (position.X - _drag.X) * .4;
            _elevation = Math.Max(5, Math.Min(89, _elevation + (position.Y - _drag.Y) * .3));
            _drag = position;
            Live();
        }

        // 15 Hz: aircraft marker, camera ray and the view follow the live pose.
        private void Live()
        {
            var pose = _pose();
            if (pose != null)
            {
                var position = At(pose.East, pose.North, pose.Up);
                if (_trail.Count == 0 || (_trail[_trail.Count - 1] - position).Length > 1)
                {
                    _trail.Add(position);
                    if (_trail.Count > MaximumTrail) { _trail.RemoveAt(0); }
                }
                _lastPose = pose;
            }
            var shown = _lastPose;
            _aircraft.Content = shown == null || CameraView ? null : Aircraft(shown);
            if (CameraView && shown != null)
            {
                _camera.Position = At(shown.East, shown.North, shown.Up);
                _camera.LookDirection = Direction(shown.CameraHeading, shown.CameraPitch);
                _camera.UpDirection = new Vector3D(0, 1, 0);
                _camera.FieldOfView = Math.Max(10, Math.Min(150, shown.HorizontalFov));
            }
            else
            {
                double azimuth = _azimuth * Math.PI / 180, elevation = _elevation * Math.PI / 180;
                var offset = new Vector3D(Math.Cos(elevation) * Math.Sin(azimuth), Math.Sin(elevation),
                    Math.Cos(elevation) * Math.Cos(azimuth)) * _distance;
                var centre = shown == null ? new Point3D(0, 0, 0) : At(shown.East, shown.North, shown.Up);
                _camera.Position = centre + offset;
                _camera.LookDirection = -offset;
                _camera.UpDirection = new Vector3D(0, 1, 0);
                _camera.FieldOfView = 60;
            }
            if (pose == null && shown != null) { ShowStatus("No live pose: showing the last known aircraft position."); }
        }

        private const string MapUpdate = "3D map update";

        private void ClearMap()
        {
            _map.Clear(); _ground.Clear(); _trail.Clear();
            _generation++; _rebuildPending = false; _groundVersion = -1;
            _cells.Content = _groundLayer.Content = _trailLayer.Content = null;
            _obstacleCount = _pastCount = _groundCount = _scans = _turningScans = 0;
            ShowStatus(null);
        }

        // At most one pool build runs at a time; a request during a build queues one follow-up with the newest input.
        private void Rebuild()
        {
            if (IsClosed) { return; }
            if (_building) { _rebuildPending = true; return; }
            _building = true;
            _rebuildPending = false;
            UiAsync.Run(this, RunBuildsAsync, MapUpdate);
        }

        private async Task RunBuildsAsync()
        {
            try
            {
                while (!IsClosed)
                {
                    _rebuildPending = false;
                    int generation = _generation;
                    MapContent work = null;
                    bool ok = await Guard.TryAsync(MapUpdate, () =>
                    {
                        work = Snapshot();
                        return Task.Run(() => Build(work));
                    }, Guard.Notify).ConfigureAwait(true);
                    if (IsClosed) { return; }
                    if (ok && generation == _generation) { Apply(work); }
                    if (!_rebuildPending) { return; }
                }
            }
            finally { _building = false; }
        }

        // ObstacleMemory and GroundGrid have no locks, so the snapshot stays on the UI thread; meshes build on the pool.
        private MapContent Snapshot()
        {
            bool showCells = _showCells.IsChecked == true, showGround = _showGround.IsChecked == true;
            int groundVersion = _ground.Version;
            bool updateGround = !showGround ? _groundLayer.Content != null || _groundVersion != -1 :
                groundVersion != _groundVersion;
            return new MapContent
            {
                Pose = _lastPose,
                Cells = showCells ? _map.Mapped(Now()) : new List<double[]>(),
                UpdateGround = updateGround,
                GroundVersion = showGround ? groundVersion : -1,
                GroundTiles = showGround && updateGround ? _ground.Tiles() : null,
                TrailPoints = _trail.Count >= 2 ? _trail.ToArray() : Array.Empty<Point3D>(),
                GroundCount = showGround ? _ground.Count : 0,
                Scans = _map.Scans,
                TurningScans = _map.TurningScans,
            };
        }

        private static void Build(MapContent work)
        {
            work.CellModels = BuildCells(work.Cells, work.Pose, out work.Obstacles, out work.Past);
            if (work.UpdateGround && work.GroundTiles != null)
            { work.GroundModel = Tiles(Nearest(work.GroundTiles, work.Pose, MaximumShownTiles), GroundGrid.TileMeters); }
            work.TrailModel = Trail(work.TrailPoints);
        }

        private void Apply(MapContent work)
        {
            _cells.Content = work.CellModels;
            if (work.UpdateGround) { _groundLayer.Content = work.GroundModel; _groundVersion = work.GroundVersion; }
            _trailLayer.Content = work.TrailModel;
            _obstacleCount = work.Obstacles; _pastCount = work.Past; _groundCount = work.GroundCount;
            _scans = work.Scans; _turningScans = work.TurningScans;
            ShowStatus(null);
        }

        private static Model3DGroup BuildCells(List<double[]> cells, MapPose pose, out int obstacleCount,
            out int pastCount)
        {
            var buckets = new List<double[]>[Bands.Length + 1];
            for (int index = 0; index < buckets.Length; index++) { buckets[index] = new List<double[]>(); }
            obstacleCount = 0;
            for (int index = 0; index < cells.Count; index++)
            {
                var cell = cells[index];
                if (cell[4] == 1)
                {
                    obstacleCount++;
                    double top = cell[2];
                    if (top < double.MinValue || top >= double.MaxValue || double.IsNaN(top)) { continue; }
                    for (int band = 0; band < Bands.Length; band++)
                    {
                        if (top < Bands[band].Top) { buckets[band].Add(cell); break; }
                    }
                }
                else if (cell[4] == 0) { buckets[Bands.Length].Add(cell); }
            }
            pastCount = cells.Count - obstacleCount;
            var group = new Model3DGroup();
            for (int band = 0; band < Bands.Length; band++)
            {
                var inBand = Nearest(buckets[band], pose, MaximumShownCells);
                if (inBand.Count > 0) { AddShadedColumns(group, inBand, ObstacleMemory.CellMeters * .9, Bands[band].Colour); }
            }
            var past = Nearest(buckets[Bands.Length], pose, MaximumShownCells);
            if (past.Count > 0) { AddShadedColumns(group, past, ObstacleMemory.CellMeters * .9, Color.FromRgb(120, 124, 132)); }
            if (group.Children.Count == 0) { return null; }
            group.Freeze();
            return group;
        }

        // The cells nearest the aircraft, so a large map stays fast to draw.
        private static IList<double[]> Nearest(List<double[]> cells, MapPose pose, int count)
        {
            if (cells.Count <= count) { return cells; }
            if (pose == null) { return cells.GetRange(0, count); }
            double east = pose.East, north = pose.North;
            return cells.OrderBy(c => Math.Pow(c[0] - east, 2) + Math.Pow(c[1] - north, 2)).Take(count).ToList();
        }

        private sealed class MapContent
        {
            internal MapPose Pose;
            internal List<double[]> Cells, GroundTiles;
            internal Point3D[] TrailPoints;
            internal bool UpdateGround;
            internal int GroundVersion, GroundCount, Scans, TurningScans, Obstacles, Past;
            internal Model3DGroup CellModels;
            internal GeometryModel3D GroundModel, TrailModel;
        }

        private void ShowStatus(string warning)
        {
            _status.Text = (warning == null ? "" : warning + " ") + _obstacleCount + " confirmed cells (last " + ObstacleMemory.MemorySeconds + " s), " + _pastCount + " older (grey), " +
                _groundCount + " ground tiles, " + _scans + " scans" +
                (_turningScans > 0 ? " (" + _turningScans + " while turning: they add, never clear)" : "") +
                ". " +
                (CameraView ? "Camera view follows the gimbal camera." :
                    "Blue: aircraft, its trail and camera view. Drag to orbit, wheel to zoom.");
        }

        // Aircraft arrow along its heading, and the camera view as an outlined, faintly filled pyramid.
        private static Model3DGroup Aircraft(MapPose pose)
        {
            var group = new Model3DGroup();
            var position = At(pose.East, pose.North, pose.Up);
            var forward = Direction(pose.AircraftHeading, 0);
            var side = Vector3D.CrossProduct(forward, new Vector3D(0, 1, 0));
            var arrow = new MeshGeometry3D();
            foreach (var point in new[] { position + forward * 3, position - forward * 1.5 + side * 1.6,
                position - forward * .6, position - forward * 1.5 - side * 1.6, position + new Vector3D(0, .6, 0) })
            { arrow.Positions.Add(point); }
            foreach (int index in new[] { 0, 1, 4, 1, 2, 4, 2, 3, 4, 3, 0, 4, 0, 3, 2, 0, 2, 1 })
            { arrow.TriangleIndices.Add(index); }
            group.Children.Add(Solid(arrow, Color.FromRgb(60, 140, 255)));
            var look = Direction(pose.CameraHeading, pose.CameraPitch);
            var across = Vector3D.CrossProduct(look, new Vector3D(0, 1, 0));
            if (across.Length < 1e-3) { across = side; }
            across.Normalize();
            var upward = Vector3D.CrossProduct(across, look);
            double half = Math.Tan(Math.Max(5, Math.Min(150, pose.HorizontalFov)) * Math.PI / 360) * 12;
            var view = new MeshGeometry3D();
            view.Positions.Add(position);
            foreach (var corner in new[] { (-1, -1), (1, -1), (1, 1), (-1, 1) })
            { view.Positions.Add(position + look * 12 + across * half * corner.Item1 + upward * half * .75 * corner.Item2); }
            foreach (int index in new[] { 0, 1, 2, 0, 2, 3, 0, 3, 4, 0, 4, 1 }) { view.TriangleIndices.Add(index); }
            var edges = new MeshGeometry3D();
            for (int corner = 1; corner <= 4; corner++)
            {
                Line(edges, view.Positions[0], view.Positions[corner], .06);
                Line(edges, view.Positions[corner], view.Positions[corner % 4 + 1], .06);
            }
            group.Children.Add(Solid(edges, Color.FromRgb(120, 200, 255)));
            group.Children.Add(Solid(view, Color.FromArgb(22, 120, 200, 255)));
            group.Freeze();
            return group;
        }

        // The flight path as a thin, faint blue line.
        private static GeometryModel3D Trail(IList<Point3D> points)
        {
            if (points.Count < 2) { return null; }
            int segments = points.Count - 1;
            var mesh = new MeshGeometry3D
            {
                Positions = new Point3DCollection(segments * 8),
                TriangleIndices = new Int32Collection(segments * 12),
            };
            for (int index = 1; index < points.Count; index++) { Line(mesh, points[index - 1], points[index], .2); }
            var model = Solid(mesh, Color.FromArgb(90, 90, 160, 255));
            model.Freeze();
            return model;
        }

        // Flat 10 m grid just below HOME level (so ground tiles cover it), 400 m across, for scale and orientation.
        private const double FloorUp = -.1;
        private static GeometryModel3D Floor()
        {
            var mesh = new MeshGeometry3D();
            for (int step = -200; step <= 200; step += 10)
            {
                Quad(mesh, At(step - .08, -200, FloorUp), At(step + .08, -200, FloorUp),
                    At(step + .08, 200, FloorUp), At(step - .08, 200, FloorUp));
                Quad(mesh, At(-200, step - .08, FloorUp), At(200, step - .08, FloorUp),
                    At(200, step + .08, FloorUp), At(-200, step + .08, FloorUp));
            }
            var model = Solid(mesh, Color.FromRgb(48, 54, 66));
            model.Freeze();
            return model;
        }

        // A thin line as two crossed strips, so it shows from any side.
        private static void Line(MeshGeometry3D mesh, Point3D from, Point3D to, double width)
        {
            var along = to - from;
            var first = Vector3D.CrossProduct(along, new Vector3D(0, 1, 0));
            if (first.Length < 1e-6) { first = new Vector3D(1, 0, 0); }
            var second = Vector3D.CrossProduct(along, first);
            first.Normalize(); second.Normalize();
            var side1 = first * width / 2;
            var side2 = second * width / 2;
            Quad(mesh, from - side1, from + side1, to + side1, to - side1);
            Quad(mesh, from - side2, from + side2, to + side2, to - side2);
        }

        private static void Quad(MeshGeometry3D mesh, Point3D a, Point3D b, Point3D c, Point3D d)
        {
            int start = mesh.Positions.Count;
            mesh.Positions.Add(a); mesh.Positions.Add(b); mesh.Positions.Add(c); mesh.Positions.Add(d);
            var indices = mesh.TriangleIndices;
            indices.Add(start); indices.Add(start + 1); indices.Add(start + 2);
            indices.Add(start); indices.Add(start + 2); indices.Add(start + 3);
        }

        private static GeometryModel3D Solid(MeshGeometry3D mesh, Color colour)
        {
            if (!mesh.IsFrozen) { mesh.Freeze(); }
            var material = new DiffuseMaterial(new SolidColorBrush(colour));
            material.Freeze();
            return new GeometryModel3D(mesh, material) { BackMaterial = material };
        }

        // Ground tiles (east, north, up) as one flat mesh, slightly smaller than a tile so the grid shows.
        internal static GeometryModel3D Tiles(IList<double[]> tiles, double size)
        {
            if (tiles.Count == 0) { return null; }
            int count = tiles.Count;
            var positions = new Point3D[count * 4];
            var indices = new int[count * 6];
            double half = size * .46;
            for (int index = 0; index < count; index++)
            {
                var tile = tiles[index];
                double east = tile[0], north = tile[1], up = tile[2];
                double x0 = east - half, x1 = east + half, z0 = -(north - half), z1 = -(north + half);
                int p = index * 4, t = index * 6;
                positions[p] = new Point3D(x0, up, z0); positions[p + 1] = new Point3D(x1, up, z0);
                positions[p + 2] = new Point3D(x1, up, z1); positions[p + 3] = new Point3D(x0, up, z1);
                indices[t] = p; indices[t + 1] = p + 1; indices[t + 2] = p + 2;
                indices[t + 3] = p; indices[t + 4] = p + 2; indices[t + 5] = p + 3;
            }
            var mesh = new MeshGeometry3D { Positions = new Point3DCollection(positions), TriangleIndices = new Int32Collection(indices) };
            var model = Solid(mesh, Color.FromRgb(58, 84, 62));
            model.Freeze();
            return model;
        }

        // Box faces as corner indices; the top is lit, sides are mid and the bottom is dark (baked shading).
        private static readonly int[] TopFace = { 2, 3, 7, 2, 7, 6 }, BottomFace = { 0, 1, 5, 0, 5, 4 };
        private static readonly int[] SideFaces =
            { 0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 1, 2, 6, 1, 6, 5, 0, 4, 7, 0, 7, 3 };
        private static readonly (int[] Faces, double Shade)[] ColumnFaces =
            { (TopFace, 1.0), (SideFaces, .72), (BottomFace, .45) };

        // Top, side and bottom meshes of one band share one frozen vertex collection.
        private static void AddShadedColumns(Model3DGroup group, IList<double[]> cells, double size, Color colour)
        {
            var positions = ColumnPositions(cells, size);
            positions.Freeze();
            foreach (var face in ColumnFaces)
            {
                var mesh = new MeshGeometry3D { Positions = positions, TriangleIndices = FaceIndices(cells.Count, face.Faces) };
                var shade = Color.FromRgb((byte)(colour.R * face.Shade), (byte)(colour.G * face.Shade),
                    (byte)(colour.B * face.Shade));
                group.Children.Add(Solid(mesh, shade));
            }
        }

        // Cells are (east, north, top, ground): a column from the ground (or 1 m below the top) to the top.
        internal static MeshGeometry3D Columns(IEnumerable<double[]> cells, double size, int[] faces)
        {
            var list = cells as IList<double[]> ?? cells.ToList();
            return new MeshGeometry3D { Positions = ColumnPositions(list, size), TriangleIndices = FaceIndices(list.Count, faces) };
        }

        private static Point3DCollection ColumnPositions(IList<double[]> cells, double size)
        {
            int count = cells.Count;
            var positions = new Point3D[count * 8];
            double half = size / 2;
            for (int index = 0; index < count; index++)
            {
                var cell = cells[index];
                double top = cell[2], bottom = Math.Min(top - 1, cell[3]);
                double x = cell[0], z = -cell[1];
                double x0 = x - half, x1 = x + half, z0 = z - half, z1 = z + half;
                int p = index * 8;
                positions[p] = new Point3D(x0, bottom, z0); positions[p + 1] = new Point3D(x1, bottom, z0);
                positions[p + 2] = new Point3D(x1, top, z0); positions[p + 3] = new Point3D(x0, top, z0);
                positions[p + 4] = new Point3D(x0, bottom, z1); positions[p + 5] = new Point3D(x1, bottom, z1);
                positions[p + 6] = new Point3D(x1, top, z1); positions[p + 7] = new Point3D(x0, top, z1);
            }
            return new Point3DCollection(positions);
        }

        private static Int32Collection FaceIndices(int cellCount, int[] faces)
        {
            int faceLength = faces.Length;
            var indices = new int[cellCount * faceLength];
            int offset = 0;
            for (int cell = 0; cell < cellCount; cell++)
            {
                int start = cell * 8;
                for (int index = 0; index < faceLength; index++) { indices[offset++] = start + faces[index]; }
            }
            return new Int32Collection(indices);
        }

        private void SaveObstacles()
        {
            using (var dialog = new WinForms.SaveFileDialog
            {
                Title = "Save NOMAD 3D map", Filter = "PLY point cloud (*.ply)|*.ply",
                FileName = "nomad-obstacles-" + DateTime.Now.ToString("yyyyMMdd-HHmmss") + ".ply",
            })
            {
                if (dialog.ShowDialog(this) != WinForms.DialogResult.OK) { return; }
                UiAsync.Run(null, () => SaveObstacles(dialog.FileName), ObstacleSave);
            }
        }

        private const string ObstacleSave = "Save of the obstacles";
        internal async Task SaveObstacles(string path)
        {
            // The text of a full map takes 0.3 s, so the pool makes it too.
            var cells = _map.Mapped(Now());
            string result = "Saved: " + Path.GetFileName(path);
            _saveStatus.Text = "Saving…";
            await Guard.TryAsync(ObstacleSave, () => _files.Run(() => File.WriteAllText(path, ObstacleMemory.Ply(cells))),
                (name, error) => { result = "Not saved: " + NewFile.Cause(error); NewFile.Notify(name, error); });
            _saveStatus.Text = result;
        }
    }
}
