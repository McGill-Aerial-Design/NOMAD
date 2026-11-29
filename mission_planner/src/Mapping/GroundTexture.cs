// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using System.Windows.Media.Media3D;

namespace NOMAD.MissionPlanner
{
    // Video projected onto the terrain at 0.1 m texels for the 3D map. The ground is cut into 51.2 m tiles; each
    // tile is a height mesh (3.2 m vertices from TerrainHeights) with its own 512 x 512 texture. A texel keeps the
    // sharpest view of it (fewest metres per pixel), and a sharper or a newer view replaces it. A worker thread
    // adds frames and the UI thread builds the WPF model; the owner holds one lock around both.
    // For viewing only: nothing here reaches flight control.
    internal sealed class GroundTexture
    {
        internal const int TileTexels = 512, Steps = 16, MaximumTiles = 36;
        internal const double TexelMeters = .1, TileMeters = TileTexels * TexelMeters, MaximumRangeMeters = 80;
        // A texel's score is log(metres per pixel) less this much per second of age: a view 30 s old counts as
        // half as sharp, so a deer that walked away is painted over by the next ordinary view.
        private const double AgeingPerSecond = .693 / 30;
        // A new view replaces a texel when it is no more than this much worse (log of 1.25).
        private const float Tolerance = .223f;
        // A vertex that moves more than this makes its texels' colours suspect: they were placed at the old height.
        private const double StaleMeters = .5;
        private const int BlockTexels = TileTexels / Steps;

        private sealed class Tile
        {
            internal readonly int[] Colours = new int[TileTexels * TileTexels];
            internal readonly float[] Score = Enumerable.Repeat(float.PositiveInfinity, TileTexels * TileTexels).ToArray();
            internal readonly double[] Vertex = Enumerable.Repeat(double.NaN, (Steps + 1) * (Steps + 1)).ToArray();
            internal readonly bool[] Seen = new bool[Steps * Steps];
            internal bool Dirty = true, MeshDirty = true;
            // UI thread only.
            internal WriteableBitmap Bitmap;
            internal GeometryModel3D Model;
        }

        private readonly Dictionary<(int X, int Y), Tile> _tiles = new Dictionary<(int X, int Y), Tile>();
        private readonly ParallelOptions _parallel;
        internal int Count => _tiles.Count;
        internal int Version { get; private set; }

        internal GroundTexture(ParallelOptions parallel) { _parallel = parallel; }

        internal void Clear() { _tiles.Clear(); Version++; }

        // pixels is the frame the depth came from (width x height ARGB). Texels inside mover (pixels of that frame)
        // are left out. seconds is any steady clock.
        internal void Add(ScaledDepth frame, int[] pixels, int width, int height, TerrainHeights terrain,
            RectangleF? mover, double seconds)
        {
            if (!Footprint(frame, out int left, out int right, out int bottom, out int top)) { return; }
            var used = new List<(int X, int Y)>();
            for (int tileY = Floor(bottom); tileY <= Floor(top); tileY++)
            {
                for (int tileX = Floor(left); tileX <= Floor(right); tileX++)
                {
                    if (!_tiles.TryGetValue((tileX, tileY), out var tile)) { _tiles[(tileX, tileY)] = tile = new Tile(); }
                    UpdateHeights(tile, tileX, tileY, terrain);
                    used.Add((tileX, tileY));
                }
            }
            Evict(frame.East, frame.North, used);
            Paint(frame, pixels, width, height, mover, seconds, left, right, bottom, top);
            Version++;
        }

        private static int Floor(int texel) => texel >> 9;

        // Texel bounds of the ground in view: the image corners' terrain hits cut at the range limit, and the camera.
        private static bool Footprint(ScaledDepth frame, out int left, out int right, out int bottom, out int top)
        {
            double minEast = frame.East, maxEast = frame.East, minNorth = frame.North, maxNorth = frame.North;
            int columns = frame.Columns, count = columns * frame.Rows;
            foreach (int index in new[] { 0, columns - 1, count - columns, count - 1 })
            {
                double reach = Math.Min(frame.GroundDepth[index], MaximumRangeMeters / frame.RayLength(index));
                minEast = Math.Min(minEast, frame.East + frame.RayEast[index] * reach);
                maxEast = Math.Max(maxEast, frame.East + frame.RayEast[index] * reach);
                minNorth = Math.Min(minNorth, frame.North + frame.RayNorth[index] * reach);
                maxNorth = Math.Max(maxNorth, frame.North + frame.RayNorth[index] * reach);
            }
            left = (int)Math.Floor(minEast / TexelMeters); right = (int)Math.Floor(maxEast / TexelMeters);
            bottom = (int)Math.Floor(minNorth / TexelMeters); top = (int)Math.Floor(maxNorth / TexelMeters);
            const int Limit = (int)(TerrainHeights.ExtentMeters / TexelMeters);
            return left >= -Limit && right <= Limit && bottom >= -Limit && top <= Limit;
        }

        // Vertex heights follow the terrain. Where one moves by more than StaleMeters, the texels of the blocks
        // around it may be painted again by any view.
        private static void UpdateHeights(Tile tile, int tileX, int tileY, TerrainHeights terrain)
        {
            for (int j = 0; j <= Steps; j++)
            {
                for (int i = 0; i <= Steps; i++)
                {
                    int at = j * (Steps + 1) + i;
                    double h = terrain.Height((tileX + (double)i / Steps) * TileMeters,
                        (tileY + (double)j / Steps) * TileMeters);
                    double old = tile.Vertex[at];
                    if (Math.Abs(h - old) <= .01) { continue; }
                    tile.Vertex[at] = h; tile.MeshDirty = true;
                    if (double.IsNaN(old) || Math.Abs(h - old) <= StaleMeters) { continue; }
                    for (int bj = Math.Max(0, j - 1); bj <= Math.Min(Steps - 1, j); bj++)
                    {
                        for (int bi = Math.Max(0, i - 1); bi <= Math.Min(Steps - 1, i); bi++) { Unscore(tile, bi, bj); }
                    }
                }
            }
        }

        // Texture rows run north to south (row 0 is the tile's north edge).
        private static void Unscore(Tile tile, int blockX, int blockY)
        {
            for (int y = 0; y < BlockTexels; y++)
            {
                int row = TileTexels - 1 - (blockY * BlockTexels + y);
                int start = row * TileTexels + blockX * BlockTexels;
                for (int x = 0; x < BlockTexels; x++) { tile.Score[start + x] = float.PositiveInfinity; }
            }
        }

        // Keeps at most MaximumTiles: the ones farthest from the camera go first, never one in view now.
        private void Evict(double east, double north, List<(int X, int Y)> used)
        {
            while (_tiles.Count > MaximumTiles)
            {
                var far = _tiles.Keys.Where(key => !used.Contains(key)).OrderByDescending(key =>
                    Math.Pow((key.X + .5) * TileMeters - east, 2) + Math.Pow((key.Y + .5) * TileMeters - north, 2))
                    .Cast<(int X, int Y)?>().FirstOrDefault();
                if (!far.HasValue) { return; }
                _tiles.Remove(far.Value);
            }
        }

        private void Paint(ScaledDepth frame, int[] pixels, int width, int height, RectangleF? mover, double seconds,
            int left, int right, int bottom, int top)
        {
            const double Radians = Math.PI / 180;
            var camera = frame.Camera; var calibration = frame.Calibration;
            double roll = camera.RollDegrees * Radians, pitch = camera.PitchDegrees * Radians;
            double yaw = camera.HeadingDegrees * Radians;
            double cr = Math.Cos(roll), sr = Math.Sin(roll), cp = Math.Cos(pitch), sp = Math.Sin(pitch);
            double cy = Math.Cos(yaw), sy = Math.Sin(yaw);
            double focal = width / (2 * Math.Tan(calibration.HorizontalFovDeg * Radians / 2));
            double kx = calibration.YawSign * focal, ky = calibration.PitchSign * focal;
            double centreX = width / 2.0, centreY = height / 2.0, edgeX = width - 2, edgeY = height - 2;
            double east = frame.East, north = frame.North, up = frame.Up, age = seconds * AgeingPerSecond;
            int columns = frame.Columns, rows = frame.Rows;
            var depth = frame.Depth;
            Parallel.For(bottom, top + 1, _parallel, iy =>
            {
                double n = (iy + .5) * TexelMeters - north;
                int tileY = Floor(iy), local = iy & (TileTexels - 1), rowInTile = TileTexels - 1 - local;
                double gy = (local + .5) / TileTexels * Steps;
                int j0 = Math.Min(Steps - 1, (int)gy); double fy = gy - j0;
                Tile tile = null; int tileX = int.MinValue;
                for (int ix = left; ix <= right; ix++)
                {
                    if (Floor(ix) != tileX)
                    {
                        tileX = Floor(ix);
                        if (!_tiles.TryGetValue((tileX, tileY), out tile)) { tile = null; }
                    }
                    if (tile == null) { continue; }
                    int lx = ix & (TileTexels - 1);
                    double gx = (lx + .5) / TileTexels * Steps;
                    int i0 = Math.Min(Steps - 1, (int)gx); double fx = gx - i0;
                    int at = j0 * (Steps + 1) + i0;
                    double h = (tile.Vertex[at] * (1 - fx) + tile.Vertex[at + 1] * fx) * (1 - fy) +
                        (tile.Vertex[at + Steps + 1] * (1 - fx) + tile.Vertex[at + Steps + 2] * fx) * fy;
                    double e = (ix + .5) * TexelMeters - east, v = up - h;
                    double horizontal = cy * n + sy * e, rolledRight = -sy * n + cy * e;
                    double forward = cp * horizontal - sp * v;
                    if (forward < .5) { continue; }
                    double range2 = n * n + e * e + v * v;
                    if (range2 > MaximumRangeMeters * MaximumRangeMeters) { continue; }
                    double rolledDown = sp * horizontal + cp * v;
                    double side = cr * rolledRight + sr * rolledDown, below = -sr * rolledRight + cr * rolledDown;
                    double x = side / forward * kx + centreX, y = below / forward * ky + centreY;
                    if (x < 1 || y < 1 || x > edgeX || y > edgeY) { continue; }
                    if (mover.HasValue && mover.Value.Contains((float)x, (float)y)) { continue; }
                    // Hidden: the surface seen at that pixel lies clearly nearer than this texel.
                    double seen = depth[(int)(y * rows / height) * columns + (int)(x * columns / width)];
                    if (double.IsNaN(seen) || forward > seen * 1.15 + 1) { continue; }
                    // Metres per pixel on the ground; a grazing view (the ray along the slope) is worse.
                    double range = Math.Sqrt(range2);
                    float score = (float)(Math.Log(range2 / (focal * Math.Max(.2 * range, v))) - age);
                    int texel = rowInTile * TileTexels + lx;
                    if (score > tile.Score[texel] + Tolerance) { continue; }
                    tile.Score[texel] = Math.Min(score, tile.Score[texel]);
                    tile.Colours[texel] = Sample(pixels, width, x - .5, y - .5);
                    int block = (int)gy * Steps + (int)gx;
                    if (!tile.Seen[block]) { tile.Seen[block] = true; tile.MeshDirty = true; }
                    tile.Dirty = true;
                }
            });
        }

        // Bilinear ARGB sample, fully opaque.
        private static int Sample(int[] pixels, int width, double x, double y)
        {
            int x0 = (int)x, y0 = (int)y, i = y0 * width + x0;
            double fx = x - x0, fy = y - y0;
            int a = pixels[i], b = pixels[i + 1], c = pixels[i + width], d = pixels[i + width + 1];
            int Channel(int shift) => (int)(((a >> shift & 255) * (1 - fx) + (b >> shift & 255) * fx) * (1 - fy) +
                ((c >> shift & 255) * (1 - fx) + (d >> shift & 255) * fx) * fy + .5);
            return unchecked((int)0xFF000000) | Channel(16) << 16 | Channel(8) << 8 | Channel(0);
        }

        // UI thread: copies changed textures and rebuilds changed meshes. Unseen texels are transparent, and only
        // blocks with a seen texel are drawn.
        internal Model3DGroup Model()
        {
            var group = new Model3DGroup();
            foreach (var entry in _tiles)
            {
                var tile = entry.Value;
                if (tile.Bitmap == null)
                { tile.Bitmap = new WriteableBitmap(TileTexels, TileTexels, 96, 96, PixelFormats.Bgra32, null); }
                if (tile.Dirty)
                {
                    tile.Bitmap.WritePixels(new Int32Rect(0, 0, TileTexels, TileTexels), tile.Colours, TileTexels * 4, 0);
                    tile.Dirty = false;
                }
                if (tile.MeshDirty || tile.Model == null)
                { tile.Model = Mesh(tile, entry.Key.X, entry.Key.Y); tile.MeshDirty = false; }
                group.Children.Add(tile.Model);
            }
            return group;
        }

        // WPF draws in (east, up, -north); the texture's top row is the tile's north edge.
        private static GeometryModel3D Mesh(Tile tile, int tileX, int tileY)
        {
            double west = tileX * TileMeters, south = tileY * TileMeters;
            var positions = new Point3DCollection(); var uv = new PointCollection(); var triangles = new Int32Collection();
            for (int j = 0; j <= Steps; j++)
            {
                for (int i = 0; i <= Steps; i++)
                {
                    double h = tile.Vertex[j * (Steps + 1) + i];
                    positions.Add(new Point3D(west + i * TileMeters / Steps, double.IsNaN(h) ? 0 : h,
                        -(south + j * TileMeters / Steps)));
                    uv.Add(new System.Windows.Point((double)i / Steps, 1 - (double)j / Steps));
                }
            }
            for (int j = 0; j < Steps; j++)
            {
                for (int i = 0; i < Steps; i++)
                {
                    if (!tile.Seen[j * Steps + i]) { continue; }
                    int a = j * (Steps + 1) + i, b = a + 1, c = a + Steps + 2, d = a + Steps + 1;
                    foreach (int index in new[] { a, b, c, a, c, d }) { triangles.Add(index); }
                }
            }
            var mesh = new MeshGeometry3D { Positions = positions, TextureCoordinates = uv, TriangleIndices = triangles };
            mesh.Freeze();
            var material = new DiffuseMaterial(new ImageBrush(tile.Bitmap)
            { ViewportUnits = BrushMappingMode.Absolute, Viewport = new Rect(0, 0, 1, 1) });
            return new GeometryModel3D(mesh, material) { BackMaterial = material };
        }

        // Test view: the terrain height under each seen block centre, as (east, north, height).
        internal List<double[]> SeenHeights()
        {
            var result = new List<double[]>();
            foreach (var entry in _tiles)
            {
                for (int j = 0; j < Steps; j++)
                {
                    for (int i = 0; i < Steps; i++)
                    {
                        if (!entry.Value.Seen[j * Steps + i]) { continue; }
                        int at = j * (Steps + 1) + i;
                        var v = entry.Value.Vertex;
                        result.Add(new[] { (entry.Key.X + (i + .5) / Steps) * TileMeters,
                            (entry.Key.Y + (j + .5) / Steps) * TileMeters,
                            (v[at] + v[at + 1] + v[at + Steps + 1] + v[at + Steps + 2]) / 4 });
                    }
                }
            }
            return result;
        }
    }
}
