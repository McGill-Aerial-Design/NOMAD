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
    // Splat view: colours follow their voxels, a new epoch starts over, and billboards are drawn far to near.
    private static void SplatViewGeometry()
    {
        var cloud = new SplatCloud();
        var epoch = new object();
        var scene = PoleScene();
        var colours = scene.Select(p => p[2] < 5 ? unchecked((int)0xFFFF0000) : unchecked((int)0xFF00FF00)).ToArray();
        cloud.Add(MapCamera(epoch, 0), PointScan(scene), colours, .04);
        Check(cloud.Count > 0 && cloud.Count <= scene.Count, "Splats were not added");
        var pole = cloud.Snapshot().Where(p => Math.Abs(p.North - 20.2) < 1 && p.Up > 8).ToList();
        Check(pole.Count > 0 && pole.All(p => p.Red > 250 && p.Green < 5), "Pole splats lost their colour");
        int version = cloud.Version, count = cloud.Count;
        cloud.Add(MapCamera(epoch, 0), PointScan(scene), colours, .04);
        Check(cloud.Count == count && cloud.Version != version, "The same view must merge into the same voxels");
        cloud.Add(MapCamera(new object(), 0), PointScan(scene.Take(2).ToList()), colours.Take(2).ToArray(), .04);
        Check(cloud.Count <= 2, "A new HOME or link epoch must clear the splats");
        int before = cloud.Count;
        cloud.Add(MapCamera(epoch, 0), PointScan(scene), colours.Take(3).ToArray(), .04);
        Check(cloud.Count == before, "Colours that do not match the scan must be refused");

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
}
