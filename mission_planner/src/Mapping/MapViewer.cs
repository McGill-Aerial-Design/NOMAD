// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Media.Imaging;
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

    // 3D view of the depth map. The aircraft, its camera view and the camera ray move live (15 Hz); obstacle cells
    // and the flight trail rebuild once per second. Orbit: drag to turn, wheel to zoom, centred on the aircraft.
    // Camera view: the scene from the gimbal camera pose and field of view. Ground: the video laid on the terrain
    // heights. Objects: coloured points of what stands above the ground.
    // WPF draws in (east, up, -north): Y is up and the frame is right-handed.
    internal sealed class MapViewer : WinForms.Form
    {
        internal const int MaximumShownCells = 40000, MaximumShownSplats = 60000, MaximumTrail = 2000;
        private const double SplatViewMeters = 250;
        private static readonly (double Top, Color Colour)[] Bands =
        {
            (1.5, Color.FromRgb(120, 100, 70)), (5, Color.FromRgb(60, 150, 60)), (10, Color.FromRgb(220, 190, 40)),
            (double.MaxValue, Color.FromRgb(220, 70, 50)),
        };
        private readonly DepthMap _map;
        private readonly TerrainMapper _mapper;
        private readonly Func<MapPose> _pose;
        private readonly Viewport3D _view = new Viewport3D();
        private readonly ModelVisual3D _cells = new ModelVisual3D(), _splatLayer = new ModelVisual3D(),
            _groundLayer = new ModelVisual3D(), _trailLayer = new ModelVisual3D(), _aircraft = new ModelVisual3D();
        private readonly PerspectiveCamera _camera = new PerspectiveCamera
        { FieldOfView = 60, NearPlaneDistance = .3, FarPlaneDistance = 3000 };
        private readonly TextBlock _status = new TextBlock { VerticalAlignment = VerticalAlignment.Center };
        private readonly ComboBox _mode = new ComboBox { Width = 130, Items = { "Orbit", "Camera view" } };
        private readonly CheckBox _showCells = new CheckBox { Content = "Obstacles", IsChecked = true };
        private readonly CheckBox _showSplats = new CheckBox { Content = "Objects", IsChecked = true };
        private readonly CheckBox _showGround = new CheckBox { Content = "Ground", IsChecked = true };
        private readonly WinForms.Timer _refresh = new WinForms.Timer { Interval = 1000 };
        private readonly WinForms.Timer _live = new WinForms.Timer { Interval = 66 };
        private readonly List<Point3D> _trail = new List<Point3D>();
        private double _azimuth = 45, _elevation = 35, _distance = 70;
        private Point _drag;
        private MapPose _lastPose;
        private int _splatVersion = -1;
        private Point3D _splatEye;
        private Vector3D _splatLook;
        private long _splatTicks, _groundTicks;
        private int _groundVersion = -1;
        private int _obstacleCount;

        internal MapViewer(DepthMap map, TerrainMapper mapper, Func<MapPose> pose)
        {
            _map = map; _mapper = mapper; _pose = pose;
            Text = "NOMAD 3D map"; Width = 1000; Height = 700;
            _mode.SelectedIndex = 0;
            _mode.ToolTip = "Orbit: drag to turn and wheel to zoom around the aircraft. " +
                "Camera view: the map seen from the gimbal camera, as the aircraft sees it.";
            _mode.SelectionChanged += (sender, args) => { _splatVersion = -1; Live(); };
            _showCells.ToolTip = "Obstacle cells that ArduPilot gets as proximity. Colours show height above HOME. " +
                "With objects on, cells below 1.5 m are hidden and the rest are drawn small.";
            _showSplats.ToolTip = "Coloured points of what stands above the ground. For viewing only; it is not used to fly.";
            _showGround.ToolTip = "Video laid on ground heights measured from parallax in flight. " +
                "For viewing only; it is not used to fly.";
            _showCells.Click += (sender, args) => Rebuild();
            _showSplats.Click += (sender, args) => { _splatVersion = -1; UpdateSplats(); Rebuild(); };
            _showGround.Click += (sender, args) => { _groundVersion = -1; _groundTicks = 0; UpdateGround(); };
            var saveCells = WpfUi.Action("Save obstacles", () => Save("nomad-map", path => _map.WritePly(path, Now())));
            saveCells.ToolTip = "Save the remembered obstacle cells as a PLY point cloud.";
            var saveSplats = WpfUi.Action("Save objects", () => Save("nomad-objects", path =>
            { lock (_mapper.Gate) { _mapper.Splats.WritePly(path); } }));
            saveSplats.ToolTip = "Save the coloured object points as a PLY point cloud.";
            var clear = WpfUi.Action("Clear", () =>
            { _map.Clear(); _mapper.Clear(); _trail.Clear(); _groundVersion = _splatVersion = -1; Rebuild(); });
            clear.ToolTip = "Forget every mapped cell, the ground, the objects and the trail.";
            var bar = new WrapPanel { Margin = new Thickness(6, 6, 6, 0) };
            foreach (UIElement item in new UIElement[]
                { _mode, _showCells, _showGround, _showSplats, saveCells, saveSplats, clear })
            { bar.Children.Add(item); }
            _showCells.Margin = _showSplats.Margin = _showGround.Margin = new Thickness(6, 6, 12, 8);
            _status.Margin = new Thickness(8, 0, 8, 6);
            _status.TextWrapping = TextWrapping.Wrap;
            _view.Camera = _camera;
            // Only white ambient light: splats keep their true colour, and cubes carry baked face shading.
            _view.Children.Add(new ModelVisual3D { Content = new AmbientLight(Colors.White) });
            _view.Children.Add(new ModelVisual3D { Content = Ground() });
            _view.Children.Add(_groundLayer);
            _view.Children.Add(_cells);
            _view.Children.Add(_splatLayer);
            // Last, so the translucent trail and camera view blend over the splats instead of hiding them.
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
            FormClosed += (sender, args) =>
            { _refresh.Stop(); _live.Stop(); _refresh.Dispose(); _live.Dispose(); };
            AccessibleName = Text;
        }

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
            UpdateSplats();
            UpdateGround();
            if (pose == null && shown != null) { ShowStatus("No live pose: showing the last known aircraft position."); }
        }

        private void Rebuild()
        {
            double now = Now();
            var cells = _showCells.IsChecked == true ? _map.Obstacles(now) : new List<double[]>();
            var centre = _lastPose == null ? new Point3D(0, 0, 0) : At(_lastPose.East, _lastPose.North, _lastPose.Up);
            var shown = cells.Count <= MaximumShownCells ? cells : cells
                .OrderBy(c => Math.Pow(c[0] - centre.X, 2) + Math.Pow(c[1] + centre.Z, 2)).Take(MaximumShownCells).ToList();
            var group = new Model3DGroup();
            // With splats on, the splats show the ground and the obstacle cells shrink to markers inside them.
            bool splats = _showSplats.IsChecked == true;
            for (int band = splats ? 1 : 0; band < Bands.Length; band++)
            {
                double bottom = band == 0 ? double.MinValue : Bands[band - 1].Top;
                var inBand = shown.Where(c => c[2] >= bottom && c[2] < Bands[band].Top).ToList();
                if (inBand.Count > 0)
                { AddShadedCubes(group, inBand, DepthMap.CellMeters * (splats ? .5 : .9), Bands[band].Colour); }
            }
            group.Freeze();
            _cells.Content = group;
            _trailLayer.Content = Trail(_trail);
            _obstacleCount = cells.Count;
            ShowStatus(null);
        }

        private void ShowStatus(string warning)
        {
            _status.Text = (warning == null ? "" : warning + " ") + _obstacleCount + " obstacle cells, " +
                _mapper.Splats.Count + " object points, " + _mapper.Ground.Count + " ground tiles, " + _map.Scans +
                " scans" + (_map.Full ? ", map full" : "") + ". " +
                (CameraView ? "Camera view follows the gimbal camera." :
                    "Blue: aircraft, its trail and camera view. Drag to orbit, wheel to zoom.");
        }

        // Splats face the viewer and are drawn far to near, so their soft edges blend. They are rebuilt only when
        // the cloud or the view changes, at most about 7 times per second, and never wait for the map worker.
        private void UpdateSplats()
        {
            if (_showSplats.IsChecked != true) { _splatLayer.Content = null; _splatVersion = -1; return; }
            var eye = _camera.Position;
            var look = _camera.LookDirection; look.Normalize();
            bool moved = (eye - _splatEye).Length > .5 || Vector3D.AngleBetween(look, _splatLook) > 2;
            if (_mapper.Splats.Version == _splatVersion && !moved) { return; }
            if ((Stopwatch.GetTimestamp() - _splatTicks) / (double)Stopwatch.Frequency < .15) { return; }
            if (!System.Threading.Monitor.TryEnter(_mapper.Gate)) { return; }
            SplatCloud.Splat[] splats;
            try { _splatVersion = _mapper.Splats.Version; splats = _mapper.Splats.Snapshot(); }
            finally { System.Threading.Monitor.Exit(_mapper.Gate); }
            _splatTicks = Stopwatch.GetTimestamp();
            _splatEye = eye; _splatLook = look;
            _splatLayer.Content = Splats(splats, eye, look);
        }

        // The ground texture changes with every map frame; it is copied to WPF at most twice per second.
        private void UpdateGround()
        {
            if (_showGround.IsChecked != true) { _groundLayer.Content = null; _groundVersion = -1; return; }
            if (_mapper.Ground.Version == _groundVersion ||
                (Stopwatch.GetTimestamp() - _groundTicks) / (double)Stopwatch.Frequency < .5) { return; }
            if (!System.Threading.Monitor.TryEnter(_mapper.Gate)) { return; }
            try { _groundVersion = _mapper.Ground.Version; _groundLayer.Content = _mapper.Ground.Model(); }
            finally { System.Threading.Monitor.Exit(_mapper.Gate); }
            _groundTicks = Stopwatch.GetTimestamp();
        }

        internal static GeometryModel3D Splats(SplatCloud.Splat[] splats, Point3D eye, Vector3D look)
        {
            var right = Vector3D.CrossProduct(look, new Vector3D(0, 1, 0));
            if (right.Length < 1e-3) { right = new Vector3D(1, 0, 0); }
            right.Normalize();
            var up = Vector3D.CrossProduct(right, look); up.Normalize();
            var keys = new List<double>(); var chosen = new List<int>();
            for (int index = 0; index < splats.Length; index++)
            {
                var offset = At(splats[index].East, splats[index].North, splats[index].Up) - eye;
                double distance = offset.Length;
                if (distance > SplatViewMeters || Vector3D.DotProduct(offset, look) < -2) { continue; }
                keys.Add(distance); chosen.Add(index);
            }
            var order = chosen.ToArray(); var distances = keys.ToArray();
            Array.Sort(distances, order);
            int count = Math.Min(order.Length, MaximumShownSplats);
            var positions = new Point3DCollection(count * 4);
            var uv = new PointCollection(count * 4);
            var triangles = new Int32Collection(count * 6);
            for (int rank = count - 1; rank >= 0; rank--)
            {
                var splat = splats[order[rank]];
                var centre = At(splat.East, splat.North, splat.Up);
                Vector3D across = right * splat.Size * .95, along = up * splat.Size * .95;
                int start = positions.Count;
                positions.Add(centre - across - along); positions.Add(centre + across - along);
                positions.Add(centre + across + along); positions.Add(centre - across + along);
                Palette.Tile((int)splat.Red, (int)splat.Green, (int)splat.Blue, out double u0, out double v0, out double u1,
                    out double v1);
                uv.Add(new Point(u0, v1)); uv.Add(new Point(u1, v1)); uv.Add(new Point(u1, v0)); uv.Add(new Point(u0, v0));
                triangles.Add(start); triangles.Add(start + 1); triangles.Add(start + 2);
                triangles.Add(start); triangles.Add(start + 2); triangles.Add(start + 3);
            }
            var mesh = new MeshGeometry3D { Positions = positions, TextureCoordinates = uv, TriangleIndices = triangles };
            mesh.Freeze();
            var model = new GeometryModel3D(mesh, Palette.Material) { BackMaterial = Palette.Material };
            model.Freeze();
            return model;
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
            var mesh = new MeshGeometry3D();
            for (int index = 1; index < points.Count; index++) { Line(mesh, points[index - 1], points[index], .2); }
            var model = Solid(mesh, Color.FromArgb(90, 90, 160, 255));
            model.Freeze();
            return model;
        }

        // Flat 10 m grid just below HOME level (so the ground texture covers it), 400 m across, for scale and orientation.
        private const double Floor = -.1;
        private static GeometryModel3D Ground()
        {
            var mesh = new MeshGeometry3D();
            for (int step = -200; step <= 200; step += 10)
            {
                Quad(mesh, At(step - .08, -200, Floor), At(step + .08, -200, Floor), At(step + .08, 200, Floor),
                    At(step - .08, 200, Floor));
                Quad(mesh, At(-200, step - .08, Floor), At(200, step - .08, Floor), At(200, step + .08, Floor),
                    At(-200, step + .08, Floor));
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
            foreach (var side in new[] { first * width / 2, second * width / 2 })
            { Quad(mesh, from - side, from + side, to + side, to - side); }
        }

        private static void Quad(MeshGeometry3D mesh, Point3D a, Point3D b, Point3D c, Point3D d)
        {
            int start = mesh.Positions.Count;
            mesh.Positions.Add(a); mesh.Positions.Add(b); mesh.Positions.Add(c); mesh.Positions.Add(d);
            foreach (int index in new[] { 0, 1, 2, 0, 2, 3 }) { mesh.TriangleIndices.Add(start + index); }
        }

        private static GeometryModel3D Solid(MeshGeometry3D mesh, Color colour)
        {
            if (!mesh.IsFrozen) { mesh.Freeze(); }
            var material = new DiffuseMaterial(new SolidColorBrush(colour));
            material.Freeze();
            return new GeometryModel3D(mesh, material) { BackMaterial = material };
        }

        // Cube faces as corner indices; the top is lit, sides are mid and the bottom is dark (baked shading).
        private static readonly int[] TopFace = { 2, 3, 7, 2, 7, 6 }, BottomFace = { 0, 1, 5, 0, 5, 4 };
        private static readonly int[] SideFaces = { 0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 1, 2, 6, 1, 6, 5, 0, 4, 7, 0, 7, 3 };

        private static void AddShadedCubes(Model3DGroup group, IList<double[]> cells, double size, Color colour)
        {
            foreach (var face in new[] { (TopFace, 1.0), (SideFaces, .72), (BottomFace, .45) })
            {
                var shade = Color.FromRgb((byte)(colour.R * face.Item2), (byte)(colour.G * face.Item2),
                    (byte)(colour.B * face.Item2));
                group.Children.Add(Solid(Cubes(cells, size, face.Item1), shade));
            }
        }

        // Cells are (east, north, up); a cell is drawn at (east, up, -north).
        internal static MeshGeometry3D Cubes(IEnumerable<double[]> cells, double size, int[] faces)
        {
            var mesh = new MeshGeometry3D();
            double half = size / 2;
            foreach (var cell in cells)
            {
                int start = mesh.Positions.Count;
                double x = cell[0], y = cell[2], z = -cell[1];
                foreach (var corner in new[] { (-1, -1, -1), (1, -1, -1), (1, 1, -1), (-1, 1, -1),
                    (-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1) })
                { mesh.Positions.Add(new Point3D(x + corner.Item1 * half, y + corner.Item2 * half, z + corner.Item3 * half)); }
                foreach (int index in faces) { mesh.TriangleIndices.Add(start + index); }
            }
            return mesh;
        }

        private void Save(string name, Action<string> write)
        {
            using (var dialog = new WinForms.SaveFileDialog
            {
                Title = "Save NOMAD 3D map", Filter = "PLY point cloud (*.ply)|*.ply",
                FileName = name + "-" + DateTime.Now.ToString("yyyyMMdd-HHmmss") + ".ply",
            })
            {
                if (dialog.ShowDialog(this) != WinForms.DialogResult.OK) { return; }
                write(dialog.FileName);
            }
        }

        // One texture holds every splat colour (5 bits per channel) as a soft round tile, so all splats share
        // one mesh and one material.
        internal static class Palette
        {
            private const int TilePixels = 8, PerRow = 256, Width = TilePixels * PerRow, Height = TilePixels * 128;
            internal static readonly DiffuseMaterial Material = Create();

            internal static void Tile(int red, int green, int blue, out double u0, out double v0, out double u1,
                out double v1)
            {
                int index = (Clamp(red) >> 3 << 10) | (Clamp(green) >> 3 << 5) | Clamp(blue) >> 3;
                double x = index % PerRow * TilePixels, y = index / PerRow * TilePixels;
                u0 = (x + .5) / Width; u1 = (x + TilePixels - .5) / Width;
                v0 = (y + .5) / Height; v1 = (y + TilePixels - .5) / Height;
            }

            private static int Clamp(int value) => Math.Max(0, Math.Min(255, value));

            private static DiffuseMaterial Create()
            {
                var pixels = new byte[Width * Height * 4];
                for (int index = 0; index < 32768; index++)
                {
                    // Each 5-bit level stands for the middle of its range, so colours do not darken.
                    byte red = (byte)((index >> 10) * 8 + 4), green = (byte)((index >> 5 & 31) * 8 + 4),
                        blue = (byte)((index & 31) * 8 + 4);
                    int left = index % PerRow * TilePixels, top = index / PerRow * TilePixels;
                    const double Half = TilePixels / 2.0;
                    for (int y = 0; y < TilePixels; y++)
                    {
                        for (int x = 0; x < TilePixels; x++)
                        {
                            double dx = (x + .5 - Half) / Half, dy = (y + .5 - Half) / Half;
                            double alpha = Math.Exp(-(dx * dx + dy * dy) / (2 * .42 * .42));
                            int at = ((top + y) * Width + left + x) * 4;
                            pixels[at] = (byte)(blue * alpha); pixels[at + 1] = (byte)(green * alpha);
                            pixels[at + 2] = (byte)(red * alpha); pixels[at + 3] = (byte)(255 * alpha);
                        }
                    }
                }
                var image = BitmapSource.Create(Width, Height, 96, 96, PixelFormats.Pbgra32, null, pixels, Width * 4);
                image.Freeze();
                var brush = new ImageBrush(image)
                { ViewportUnits = BrushMappingMode.Absolute, Viewport = new Rect(0, 0, 1, 1) };
                brush.Freeze();
                var material = new DiffuseMaterial(brush);
                material.Freeze();
                return material;
            }
        }
    }
}
