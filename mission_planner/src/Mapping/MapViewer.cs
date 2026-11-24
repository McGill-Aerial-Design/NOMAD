// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Media.Media3D;
using WinForms = System.Windows.Forms;

namespace NOMAD.MissionPlanner
{
    // 3D view of the depth map. Geometry is rebuilt once per second, and only while this window is open.
    // Drag to orbit, wheel to zoom. Colours show height above HOME.
    internal sealed class MapViewer : WinForms.Form
    {
        internal const int MaximumShownCells = 40000;
        private static readonly (double Top, Color Colour)[] Bands =
        {
            (1.5, Color.FromRgb(120, 100, 70)), (5, Color.FromRgb(60, 150, 60)), (10, Color.FromRgb(220, 190, 40)),
            (double.MaxValue, Color.FromRgb(220, 70, 50)),
        };
        private readonly DepthMap _map;
        private readonly Func<Point3D?> _aircraft;
        private readonly Viewport3D _view = new Viewport3D();
        private readonly ModelVisual3D _content = new ModelVisual3D();
        private readonly PerspectiveCamera _camera = new PerspectiveCamera { FieldOfView = 60 };
        private readonly TextBlock _status = new TextBlock { VerticalAlignment = VerticalAlignment.Center };
        private readonly WinForms.Timer _refresh = new WinForms.Timer { Interval = 1000 };
        private double _azimuth = 45, _elevation = 35, _distance = 120;
        private Point _drag;
        private Point3D _centre;

        // aircraft returns the aircraft ENU position as (east, up, -north), or null when unknown.
        internal MapViewer(DepthMap map, Func<Point3D?> aircraft)
        {
            _map = map; _aircraft = aircraft;
            Text = "NOMAD 3D map"; Width = 900; Height = 650;
            var save = WpfUi.Action("Save PLY", Save);
            save.ToolTip = "Save the remembered obstacle cells as a PLY point cloud.";
            var clear = WpfUi.Action("Clear map", () => { _map.Clear(); Rebuild(); });
            clear.ToolTip = "Forget every mapped cell.";
            var bar = new StackPanel { Orientation = Orientation.Horizontal, Margin = new Thickness(6) };
            bar.Children.Add(save); bar.Children.Add(clear); bar.Children.Add(_status);
            _status.Margin = new Thickness(12, 0, 0, 0);
            _view.Camera = _camera;
            _view.Children.Add(new ModelVisual3D { Content = Lights() });
            _view.Children.Add(_content);
            var surface = new Border { Background = Brushes.Black, Child = _view };
            surface.MouseLeftButtonDown += (sender, args) => { _drag = args.GetPosition(surface); surface.CaptureMouse(); };
            surface.MouseLeftButtonUp += (sender, args) => surface.ReleaseMouseCapture();
            surface.MouseMove += (sender, args) => Orbit(surface, args);
            surface.MouseWheel += (sender, args) =>
            { _distance = Math.Max(10, Math.Min(800, _distance * (args.Delta > 0 ? .85 : 1.18))); PlaceCamera(); };
            var root = new DockPanel();
            DockPanel.SetDock(bar, System.Windows.Controls.Dock.Top);
            root.Children.Add(bar); root.Children.Add(surface);
            Controls.Add(WpfUi.Host(root));
            _refresh.Tick += (sender, args) => Rebuild();
            Shown += (sender, args) => { Rebuild(); _refresh.Start(); };
            FormClosed += (sender, args) => { _refresh.Stop(); _refresh.Dispose(); };
            AccessibleName = Text;
        }

        private static Model3DGroup Lights()
        {
            var lights = new Model3DGroup();
            lights.Children.Add(new AmbientLight(Color.FromRgb(90, 90, 90)));
            lights.Children.Add(new DirectionalLight(Colors.White, new Vector3D(-.4, -1, -.3)));
            return lights;
        }

        private void Orbit(IInputElement surface, MouseEventArgs args)
        {
            if (args.LeftButton != MouseButtonState.Pressed) { return; }
            var position = args.GetPosition(surface);
            _azimuth -= (position.X - _drag.X) * .4;
            _elevation = Math.Max(5, Math.Min(89, _elevation + (position.Y - _drag.Y) * .3));
            _drag = position;
            PlaceCamera();
        }

        private void PlaceCamera()
        {
            double azimuth = _azimuth * Math.PI / 180, elevation = _elevation * Math.PI / 180;
            var offset = new Vector3D(Math.Cos(elevation) * Math.Sin(azimuth), Math.Sin(elevation),
                Math.Cos(elevation) * Math.Cos(azimuth)) * _distance;
            _camera.Position = _centre + offset;
            _camera.LookDirection = -offset;
            _camera.UpDirection = new Vector3D(0, 1, 0);
        }

        private void Rebuild()
        {
            double now = Stopwatch.GetTimestamp() / (double)Stopwatch.Frequency;
            var cells = _map.Obstacles(now);
            var aircraft = _aircraft();
            _centre = aircraft ?? new Point3D(0, 0, 0);
            var shown = cells.Count <= MaximumShownCells ? cells : cells
                .OrderBy(c => Math.Pow(c[0] - _centre.X, 2) + Math.Pow(c[1] + _centre.Z, 2)).Take(MaximumShownCells).ToList();
            var group = new Model3DGroup();
            foreach (var band in Bands)
            {
                double bottom = band == Bands[0] ? double.MinValue : Bands[Array.IndexOf(Bands, band) - 1].Top;
                var mesh = Cubes(shown.Where(c => c[2] >= bottom && c[2] < band.Top), DepthMap.CellMeters * .9);
                if (mesh.Positions.Count > 0) { group.Children.Add(Solid(mesh, band.Colour)); }
            }
            if (aircraft.HasValue)
            {
                var marker = Cubes(new[] { new[] { aircraft.Value.X, -aircraft.Value.Z, aircraft.Value.Y } }, 2);
                group.Children.Add(Solid(marker, Color.FromRgb(60, 140, 255)));
            }
            group.Freeze();
            _content.Content = group;
            PlaceCamera();
            _status.Text = shown.Count + " obstacle cells shown of " + cells.Count + " (" + _map.Cells + " mapped, " +
                _map.Scans + " scans" + (_map.Full ? ", map full" : "") + "). Blue: aircraft. Drag to orbit, wheel to zoom.";
        }

        private static GeometryModel3D Solid(MeshGeometry3D mesh, Color colour)
        {
            mesh.Freeze();
            var material = new DiffuseMaterial(new SolidColorBrush(colour));
            material.Freeze();
            return new GeometryModel3D(mesh, material) { BackMaterial = material };
        }

        // Cells are (east, north, up); WPF is Y-up and right-handed, so a cell is drawn at (east, up, -north).
        internal static MeshGeometry3D Cubes(IEnumerable<double[]> cells, double size)
        {
            var mesh = new MeshGeometry3D();
            double half = size / 2;
            int[] faces = { 0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 2, 3, 7, 2, 7, 6, 1, 2, 6, 1, 6, 5,
                0, 4, 7, 0, 7, 3 };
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

        private void Save()
        {
            using (var dialog = new WinForms.SaveFileDialog
            {
                Title = "Save NOMAD 3D map", Filter = "PLY point cloud (*.ply)|*.ply",
                FileName = "nomad-map-" + DateTime.Now.ToString("yyyyMMdd-HHmmss") + ".ply",
            })
            {
                if (dialog.ShowDialog(this) != WinForms.DialogResult.OK) { return; }
                _map.WritePly(dialog.FileName, Stopwatch.GetTimestamp() / (double)Stopwatch.Frequency);
            }
        }
    }
}
