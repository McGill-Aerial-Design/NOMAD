// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using NOMAD.MissionPlanner;

internal static partial class VideoLifetimeTests
{
    private const double MapHomeLatitude = 45, MapHomeLongitude = 0;

    // Aircraft at HOME, 10 m up, camera facing heading.
    private static GroundCameraEstimate MapCamera(object epoch, double heading) =>
        new GroundCameraEstimate(epoch, MapHomeLatitude, MapHomeLongitude, 110, 100, -10, 0, heading, 1, "test", 0,
            MapHomeLatitude, MapHomeLongitude);

    // A scan whose points are given as camera-relative (north, east, down) metres.
    private static DepthObstacleScan PointScan(IList<double[]> points)
    {
        var north = points.Select(p => p[0]).ToArray();
        var east = points.Select(p => p[1]).ToArray();
        var down = points.Select(p => p[2]).ToArray();
        return new DepthObstacleScan(new ushort[DepthObstacleScan.Sectors], double.PositiveInfinity, 0, 0, north, east,
            down);
    }

    // A 20 m-north pole from 2 m below to 3 m above the aircraft, plus level ground 10 m below.
    private static List<double[]> PoleScene()
    {
        var points = new List<double[]>();
        for (double down = -3; down <= 2; down += .5) { points.Add(new[] { 20.2, .2, down }); }
        for (double north = 5; north <= 25; north += 2) { points.Add(new[] { north, .2, 10.2 }); }
        return points;
    }

    private static void DepthMapMemory()
    {
        var map = new DepthMap();
        var epoch = new object();
        Check(map.Integrate(MapCamera(epoch, 0), PointScan(PoleScene()), 100), "First map scan was refused");
        var obstacles = map.Obstacles(100);
        Check(obstacles.Any(c => Math.Abs(c[1] - 20.5) < 1 && Math.Abs(c[0]) < 1 && Math.Abs(c[2] - 10.5) < 1),
            "The pole was not mapped at 20 m north, 10 m up");
        Check(!obstacles.Any(c => c[1] > 2 && c[1] < 13 && Math.Abs(c[2] - 10) < 2),
            "Free space in front of the pole was marked as an obstacle");
        var near = map.Near(0, 0, 10, 40, 3, 10, 100);
        Check(near.Count > 0 && near.All(c => c[0] > 19 && c[0] < 22), "Collision band must hold only the pole");
        var ahead = DepthMap.Sectors(near, 0, 1, 40);
        Check(ahead[0] < 2100 && ahead[0] > 1800, "Pole must read about 20 m in the nose sector, was " + ahead[0]);
        // Facing south, the camera no longer sees the pole, but the map still reports it behind the aircraft.
        var behind = DepthMap.Sectors(near, 180, 1, 40);
        Check(behind[36] < 2100 && behind.Where((value, index) => index != 36).All(v => v == DepthObstacleScan.NoObstacle),
            "Remembered pole must be reported behind the aircraft");

        // Turning 90 degrees in 0.2 s smears points: that scan is skipped.
        Check(!map.Integrate(MapCamera(epoch, 90), PointScan(PoleScene()), 100.2) && map.SkippedTurning == 1,
            "A scan taken during a fast turn was integrated");
        Check(map.Obstacles(100 + DepthMap.MemorySeconds + 1).Count == 0, "Obstacles not seen again must expire");
        Check(map.Integrate(MapCamera(new object(), 90), PointScan(PoleScene()), 200) && map.Scans == 1,
            "A new HOME or link epoch must clear the map");
        map.Clear();
        Check(map.Cells == 0 && map.Obstacles(200).Count == 0, "Clear must forget every cell");
        Check(!map.Integrate(new GroundCameraEstimate(epoch, 45, 0, 110, 100, -10, 0, 0, 1, "test"),
            PointScan(PoleScene()), 300), "A camera without HOME position must not start a map");

        string path = Path.Combine(Path.GetTempPath(), "nomad-map-" + Guid.NewGuid().ToString("N") + ".ply");
        try
        {
            map.Integrate(MapCamera(epoch, 0), PointScan(PoleScene()), 400);
            map.WritePly(path, 400);
            var lines = File.ReadAllLines(path);
            int count = int.Parse(lines.First(l => l.StartsWith("element vertex")).Split(' ')[2]);
            Check(count == map.Obstacles(400).Count && lines.Length == Array.IndexOf(lines, "end_header") + 1 + count,
                "PLY vertex count must match the obstacle cells");
        }
        finally { File.Delete(path); }

        // One full 32 x 24 scan of points 25 m away must integrate well inside a 30 FPS UI frame.
        var wide = new List<double[]>();
        for (int index = 0; index < 32 * 24; index++)
        { double angle = (index % 32 - 16) * 2 * Math.PI / 180; wide.Add(new[] { 25 * Math.Cos(angle), 25 * Math.Sin(angle), index / 32 - 12.0 }); }
        var timed = new DepthMap();
        timed.Integrate(MapCamera(epoch, 0), PointScan(wide), 0);
        var watch = Stopwatch.StartNew();
        for (int scan = 1; scan <= 10; scan++) { timed.Integrate(MapCamera(epoch, 0), PointScan(wide), scan); }
        double milliseconds = watch.Elapsed.TotalMilliseconds / 10;
        Console.WriteLine("  Depth map: " + milliseconds.ToString("F1") + " ms per 768-ray scan, " + timed.Cells + " cells");
        Check(milliseconds < 15, "Map integration took " + milliseconds.ToString("F1") + " ms per scan");
    }

    private static void MapSteering()
    {
        var pole = new List<double[]> { new[] { 8.0, 0.0 } };
        Check(TargetFollowLaw.Steer(3, 0, new List<double[]>(), 0, 40, out double n, out double e, out double turn) &&
            n == 3 && e == 0 && turn == 0, "An empty map must not change the command");
        Check(TargetFollowLaw.Steer(3, 0, pole, 0, 40, out n, out e, out turn) && Math.Abs(turn) >= 20 &&
            Math.Abs(Math.Sqrt(n * n + e * e) - 3) < 1e-9, "A pole 8 m ahead must be steered around at the same speed");
        Check(!TargetFollowLaw.Steer(3, 0, pole, 0, 10, out n, out e, out _) && n == 0 && e == 0,
            "With a narrow view and the pole ahead, steering must hold rather than leave the view");
        Check(TargetFollowLaw.Steer(3, 0, new List<double[]> { new[] { -5.0, 0.0 }, new[] { 30.0, 0.0 } }, 0, 40,
            out _, out _, out turn) && turn == 0, "Obstacles behind or beyond the lookahead must not steer");
        TargetFollowLaw.AtRange(45, 0, 45 + 100 / 6378137.0 * 180 / Math.PI, 0, 25, out double latitude, out double longitude);
        Check(Math.Abs(TargetFollowLaw.Range(45, 0, latitude, longitude) - 25) < 1e-6 && longitude == 0,
            "The depth range must move the target along the line of sight");
    }
    // 3D map: depth scaled on the terrain, objects stand, the ground is a texture, and stale input is dropped.
    // View grid as the depth model would see it from camera: level ground below metres down and, if wall, a 6 m-wide
    // wall 20 m north from the ground to 5 m above the aircraft. Wall cells are red, ground cells green, sky grey.
    private static float[] SplatGrid(GroundCameraEstimate camera, bool wall, out int[] colours, double below = 10)
    {
        int columns = DepthGrid.ViewColumns, rows = DepthGrid.ViewRows;
        double focal = SplatImage.Width / (2 * Math.Tan(SplatCalibration.HorizontalFovDeg * Math.PI / 360));
        var grid = new float[columns * rows]; colours = new int[grid.Length];
        for (int index = 0; index < grid.Length; index++)
        {
            double x = (index % columns + .5) * SplatImage.Width / columns;
            double y = (index / columns + .5) * SplatImage.Height / rows;
            GroundProjection.Rotate(camera, 1, (x - SplatImage.Width / 2.0) / focal, (y - SplatImage.Height / 2.0) / focal,
                out double n, out double e, out double d);
            double depth = d > 1e-6 ? below / d : double.PositiveInfinity;
            colours[index] = depth < 1000 ? Green : unchecked((int)0xFF808080);
            double atWall = n > 1e-6 ? 20 / n : double.PositiveInfinity;
            if (wall && atWall < depth && Math.Abs(e * atWall) < 3 && d * atWall > -5 && d * atWall < below)
            { depth = atWall; colours[index] = unchecked((int)0xFFFF0000); }
            grid[index] = (float)(double.IsInfinity(depth) ? .2 : 10 / depth + .2);
        }
        return grid;
    }

    private static readonly int Green = unchecked((int)0xFF00C000);
    private static readonly System.Drawing.Size SplatImage = new System.Drawing.Size(640, 360);
    private static readonly VideoInputProfile SplatCalibration =
        new VideoInputProfile { Name = "Splat test", HorizontalFovDeg = 80, PitchSign = 1, YawSign = 1 };

    // Aircraft 10 m above HOME at (east, north), camera 10 degrees down facing north.
    private static GroundCameraEstimate MapCameraAt(object epoch, double east, double north) =>
        new GroundCameraEstimate(epoch, MapHomeLatitude + north / 6378137.0 * 180 / Math.PI,
            MapHomeLongitude + east / (6378137.0 * Math.Cos(MapHomeLatitude * Math.PI / 180)) * 180 / Math.PI,
            110, 100, -10, 0, 0, 1, "test", 0, MapHomeLatitude, MapHomeLongitude);

    private static void SplatViewGeometry()
    {
        var terrain = new TerrainHeights(new System.Threading.Tasks.ParallelOptions());
        var cloud = new SplatCloud();
        var epoch = new object();
        var camera = MapCamera(epoch, 0);
        var walled = SplatGrid(camera, true, out var wallColours);
        var open = SplatGrid(camera, false, out var openColours);
        ScaledDepth Scale(float[] grid) => ScaledDepth.Create(camera, grid, SplatImage, SplatCalibration, terrain);
        Check(cloud.Add(Scale(walled), wallColours, terrain) && cloud.Count > 50,
            "Wall object points were not added: " + cloud.Count);
        List<SplatCloud.Splat> Wall() =>
            cloud.Snapshot().Where(p => Math.Abs(p.North - 20) < 1 && p.Up > 3 && Math.Abs(p.East) < 3.5).ToList();
        var wall = Wall();
        Check(wall.Count > 20 && wall.All(p => p.Red > 250 && p.Green < 5), "The wall must stand at 20 m north in red");
        Check(!cloud.Snapshot().Any(p => p.Up < .5), "Level ground must not become object points");
        Check(!cloud.Snapshot().Any(p => p.North > 20.6 && p.North < 60 && p.Up > 1),
            "Edge cells must not float between the wall and the ground behind it");
        int version = cloud.Version, count = cloud.Count;
        cloud.Add(Scale(walled), wallColours, terrain);
        Check(cloud.Count == count && cloud.Version != version, "The same view must merge into the same voxels");
        for (int frame = 0; frame < 3; frame++) { cloud.Add(Scale(open), openColours, terrain); }
        Check(Wall().Count == 0, "A wall seen through three times must go: " + Wall().Count + " left");
        Check(!cloud.Add(Scale(open), openColours.Take(3).ToArray(), terrain),
            "Colours that do not match the grid must be refused");
        var moving = new SplatCloud();
        Check(moving.Add(Scale(walled), wallColours, terrain,
            new System.Drawing.RectangleF(0, 0, SplatImage.Width, SplatImage.Height)) && moving.Count == 0,
            "Cells inside the moving target's box must not become object points");

        // Ground 3 m above HOME (7 m below the aircraft): scaled on the terrain, it stays ground. Scaled on HOME
        // level instead, the same depth reads 30% too far and the ground would sink 3 m below HOME.
        var raised = SplatGrid(camera, false, out var raisedColours, 7);
        terrain.Fallback = 3;
        var hill = new SplatCloud();
        var onHill = Scale(raised);
        Check(onHill != null && hill.Add(onHill, raisedColours, terrain) && hill.Count == 0,
            "Ground above HOME must scale on the terrain and stay ground: " + hill.Count + " object points");
        int centre = DepthGrid.ViewRows * 3 / 4 * DepthGrid.ViewColumns + DepthGrid.ViewColumns / 2;
        Check(Math.Abs(onHill.Up - onHill.RayDown[centre] * onHill.Depth[centre] - 3) < .2,
            "Ground cells must land on the terrain height");
        terrain.Fallback = 0;

        MapperFrames(walled, wallColours, open, openColours);
        MapperLivePath(open, openColours);

        Check((MapViewer.Direction(90, 0) - new System.Windows.Media.Media3D.Vector3D(1, 0, 0)).Length < 1e-9 &&
            (MapViewer.Direction(0, 0) - new System.Windows.Media.Media3D.Vector3D(0, 0, -1)).Length < 1e-9 &&
            Math.Abs(MapViewer.Direction(0, 90).Y - 1) < 1e-9, "Map directions must be east, north and up");
        var splats = new[] { 10.0, 40.0, 25.0 }.Select(north => new SplatCloud.Splat
            { North = (float)north, Up = 0, Size = 1, Red = 200, Weight = 1 }).ToArray();
        var model = MapViewer.Splats(splats, new System.Windows.Media.Media3D.Point3D(0, 0, 0),
            MapViewer.Direction(0, 0));
        var mesh = (System.Windows.Media.Media3D.MeshGeometry3D)model.Geometry;
        Check(mesh.Positions.Count == 12 && mesh.TriangleIndices.Count == 18, "Each splat must be one quad");
        Check(-mesh.Positions[0].Z > 39 && -mesh.Positions[4].Z > 24 && -mesh.Positions[8].Z < 11,
            "Splats must be drawn far to near so soft edges blend");
        var behind = MapViewer.Splats(splats, new System.Windows.Media.Media3D.Point3D(0, 0, 0), MapViewer.Direction(180, 0));
        Check(((System.Windows.Media.Media3D.MeshGeometry3D)behind.Geometry).Positions.Count == 0,
            "Splats behind the view must not be drawn");
    }

    // The map worker: texture on the ground, a new epoch starts over, a frame from before Clear is dropped, the
    // moving target stays off the texture, and the tile count stays bounded.
    private static void MapperFrames(float[] walled, int[] wallColours, float[] open, int[] openColours)
    {
        var pixels = Enumerable.Repeat(Green, SplatImage.Width * SplatImage.Height).ToArray();
        var mapper = new TerrainMapper();
        var epoch = new object();
        MapFrame Frame(GroundCameraEstimate camera, float[] grid, int[] colours, System.Drawing.RectangleF? mover = null) =>
            new MapFrame(camera, grid, colours, SplatImage, SplatCalibration, mover, pixels);
        Check(mapper.Process(Frame(MapCamera(epoch, 0), walled, wallColours)) && mapper.Splats.Count > 50 &&
            mapper.Ground.Count > 0, "The map worker must add objects and ground tiles");
        var ground = mapper.Ground.SeenHeights();
        Check(ground.Count > 50 && ground.All(p => Math.Abs(p[2]) < .01 && p[1] > 0),
            "Ground in view must be textured at HOME level ahead of the camera: " + ground.Count + " blocks");
        Check(mapper.Process(Frame(MapCamera(new object(), 0), open, openColours)) && mapper.Splats.Count == 0 &&
            mapper.Frames == 1, "A new HOME or link epoch must start the map over");
        var stale = Frame(MapCamera(epoch, 0), walled, wallColours);
        mapper.Clear();
        Check(!mapper.Process(stale) && mapper.Splats.Count == 0 && mapper.Ground.Count == 0,
            "A frame taken before Clear must be dropped");
        var hidden = Frame(MapCamera(epoch, 0), open, openColours,
            new System.Drawing.RectangleF(0, 0, SplatImage.Width, SplatImage.Height));
        hidden.Generation = stale.Generation + 1;
        Check(mapper.Process(hidden) && mapper.Ground.SeenHeights().Count == 0,
            "The moving target's box must stay off the ground texture");
        for (int step = 0; step < 12; step++)
        {
            var frame = Frame(MapCameraAt(epoch, -800 + 140 * step, 0), open, openColours);
            frame.Generation = hidden.Generation;
            mapper.Process(frame);
        }
        Check(mapper.Frames > 10 && mapper.Ground.Count <= GroundTexture.MaximumTiles,
            "Ground tiles must stay within the cap: " + mapper.Ground.Count + " after " + mapper.Frames + " frames");
    }

    // The live path: the depth lane captures pixels, the UI thread offers the matching sample and the worker runs it.
    private static void MapperLivePath(float[] open, int[] openColours)
    {
        var mapper = new TerrainMapper();
        var epoch = new object();
        MapFrame Frame(double heading) =>
            new MapFrame(MapCamera(epoch, heading), open, openColours, SplatImage, SplatCalibration, null);
        var image = MediaPixels.Own(new System.Drawing.Bitmap(SplatImage.Width, SplatImage.Height), 1);
        try
        {
            long capture = mapper.Capture(image);
            Check(capture > 0 && mapper.Capture(image) == 0, "A second capture within the interval must be refused");
            Check(!mapper.Offer(Frame(0), capture + 1), "An offer with another capture number must be refused");
            Check(mapper.Offer(Frame(0), capture), "The matching offer must start the map worker");
            var clock = Stopwatch.StartNew();
            while (mapper.Frames == 0 && clock.Elapsed.TotalSeconds < 10) { System.Threading.Thread.Sleep(10); }
            Check(mapper.Frames == 1, "The map worker must add the offered frame within 10 s");
            Check(!mapper.Offer(Frame(0), capture), "A capture must be offered only once");
            long next = 0;
            while ((next = mapper.Capture(image)) == 0 && clock.Elapsed.TotalSeconds < 10)
            { System.Threading.Thread.Sleep(10); }
            Check(next > 0 && !mapper.Offer(Frame(90), next), "A frame taken while the view turns fast must be refused");
        }
        finally { MediaPixels.Dispose(image); }
    }
}
