// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;

namespace NOMAD.MissionPlanner
{
    // Coloured points of objects that stand above the terrain (trees, rocks, walls, vehicles) for the 3D map, in
    // the same ENU frame as DepthMap. The ground itself is the GroundTexture. Each cell of the view grid that lies
    // clearly above the terrain becomes one point with the mean frame colour of that cell; each voxel keeps a
    // weighted mean of position, colour and footprint, where a nearer view (a smaller footprint) counts for more.
    // For viewing only: nothing here reaches flight control.
    // ponytail: projected depth points drawn as soft discs, not optimised 3D Gaussian splatting (that needs
    // minutes of offline fitting per minute of video); upgrade path is a trained splat fit from a recorded flight.
    internal sealed class SplatCloud
    {
        internal const double VoxelMeters = .3, MaximumRangeMeters = 80;
        internal const int MaximumSplats = 300000;
        // Older evidence fades by this factor per new sample, so a voxel follows change (a deer walks away).
        private const float Fade = .9f;
        // A cell whose depth bends away from both neighbours by more than this fraction lies on an edge.
        private const double EdgeFraction = .08;
        private const double Radians = Math.PI / 180;
        // A point is an object when it stands this far above the terrain: depth noise grows with range, and
        // the terrain heights are only good to about a metre.
        internal const double ObjectBandMeters = .5, ObjectBandFraction = .02;
        // A splat that the camera sees through (its surface lies well behind it) this many times in a row is gone:
        // it was something that moved, such as a walking deer.
        private const int MaximumMisses = 3;
        // Seen through: nearer than the surface by more than the depth noise.
        private const double SeenThroughFraction = .05, SeenThroughMeters = .3;

        internal struct Splat
        {
            internal float East, North, Up, Size;
            internal float Red, Green, Blue;
            internal float Weight;
            internal int Misses;
        }

        private readonly Dictionary<long, Splat> _splats = new Dictionary<long, Splat>();
        internal int Count => _splats.Count;
        // Changes whenever the cloud changes, so a view rebuilds only when it must.
        internal int Version { get; private set; }

        internal void Clear() { _splats.Clear(); Version++; }

        // colours holds one ARGB value per cell of the frame's grid. Cells inside mover (image pixels, such as the
        // tracked target's box) are left out: it moves, so it would leave a trail. Returns false when the frame
        // was not added.
        internal bool Add(ScaledDepth frame, int[] colours, TerrainHeights terrain, RectangleF? mover = null)
        {
            int columns = frame.Columns, rows = frame.Rows;
            if (colours == null || colours.Length != columns * rows) { return false; }
            Carve(frame);
            double cellRadians = frame.Calibration.HorizontalFovDeg * Radians / columns;
            for (int index = 0; index < colours.Length; index++)
            {
                double d = frame.Depth[index];
                if (!GroundProjection.Finite(d) || frame.Edge(index, EdgeFraction)) { continue; }
                if (mover.HasValue && mover.Value.Contains((index % columns + .5f) * frame.Image.Width / columns,
                    (index / columns + .5f) * frame.Image.Height / rows)) { continue; }
                double range = d * frame.RayLength(index);
                if (range < .5 || range > MaximumRangeMeters) { continue; }
                double east = frame.East + frame.RayEast[index] * d, north = frame.North + frame.RayNorth[index] * d;
                double up = frame.Up - frame.RayDown[index] * d;
                // Ground not measured yet may lie metres off: nothing there is called an object.
                if (!terrain.Known(east, north) ||
                    up - terrain.Height(east, north) <= ObjectBandMeters + ObjectBandFraction * range) { continue; }
                Merge(east, north, up, range * cellRadians, colours[index]);
            }
            Version++;
            return true;
        }

        // After the terrain heights change: points that now lie within the ground band, or on ground not
        // measured, were judged against an older terrain or the fallback, and go. Range is taken from (east,
        // north, up), the camera now.
        internal void Settle(TerrainHeights terrain, double east, double north, double up)
        {
            var removed = new List<long>();
            foreach (var entry in _splats)
            {
                var splat = entry.Value;
                double range = Math.Sqrt(Math.Pow(splat.East - east, 2) + Math.Pow(splat.North - north, 2) +
                    Math.Pow(splat.Up - up, 2));
                if (!terrain.Known(splat.East, splat.North) || splat.Up - terrain.Height(splat.East, splat.North) <=
                    ObjectBandMeters + ObjectBandFraction * range) { removed.Add(entry.Key); }
            }
            foreach (long key in removed) { _splats.Remove(key); }
            if (removed.Count > 0) { Version++; }
        }

        // Counts a miss for each splat that lies clearly in front of the surface its cell sees now.
        private void Carve(ScaledDepth frame)
        {
            var camera = frame.Camera; var calibration = frame.Calibration; var depth = frame.Depth;
            double east = frame.East, north = frame.North, up = frame.Up, focal = frame.Focal;
            int columns = frame.Columns, rows = frame.Rows;
            var image = frame.Image;
            double roll = camera.RollDegrees * Radians, pitch = camera.PitchDegrees * Radians;
            double yaw = camera.HeadingDegrees * Radians;
            double cr = Math.Cos(roll), sr = Math.Sin(roll), cp = Math.Cos(pitch), sp = Math.Sin(pitch);
            double cy = Math.Cos(yaw), sy = Math.Sin(yaw);
            var removed = new List<long>(); var missed = new List<long>();
            foreach (var entry in _splats)
            {
                var splat = entry.Value;
                double n = splat.North - north, e = splat.East - east, v = up - splat.Up;
                if (Math.Abs(n) > MaximumRangeMeters || Math.Abs(e) > MaximumRangeMeters) { continue; }
                // The inverse of GroundProjection.Rotate: north, east, down to forward, right, down.
                double horizontal = cy * n + sy * e, rolledRight = -sy * n + cy * e;
                double forward = cp * horizontal - sp * v, rolledDown = sp * horizontal + cp * v;
                if (forward < .5) { continue; }
                double right = cr * rolledRight + sr * rolledDown, below = -sr * rolledRight + cr * rolledDown;
                double x = right / forward * calibration.YawSign * focal + image.Width / 2.0;
                double y = below / forward * calibration.PitchSign * focal + image.Height / 2.0;
                int column = (int)Math.Floor(x * columns / image.Width), row = (int)Math.Floor(y * rows / image.Height);
                if (column < 1 || row < 1 || column >= columns - 1 || row >= rows - 1) { continue; }
                // The nearest surface around the cell (sky counts as infinitely far): a splat clearly in front of
                // it lies in free space. Unknown cells decide nothing.
                int cell = row * columns + column;
                double nearest = Math.Min(Math.Min(depth[cell], Math.Min(depth[cell - 1], depth[cell + 1])),
                    Math.Min(depth[cell - columns], depth[cell + columns]));
                if (double.IsNaN(nearest) || forward > nearest * (1 - SeenThroughFraction) - SeenThroughMeters) { continue; }
                (splat.Misses + 1 >= MaximumMisses ? removed : missed).Add(entry.Key);
            }
            foreach (long key in removed) { _splats.Remove(key); }
            foreach (long key in missed)
            {
                var splat = _splats[key];
                splat.Misses++;
                _splats[key] = splat;
            }
        }

        private void Merge(double x, double y, double z, double footprint, int colour)
        {
            if (Math.Abs(x) > 900 || Math.Abs(y) > 900 || Math.Abs(z) > 900) { return; }
            long key = DepthMap.Key(x, y, z, VoxelMeters);
            bool known = _splats.TryGetValue(key, out var splat);
            if (!known && _splats.Count >= MaximumSplats) { return; }
            // A sample from twice as near carries four times the weight: its pixel covers a quarter of the area.
            float add = (float)(1 / Math.Max(.01, footprint * footprint)), kept = splat.Weight * Fade,
                total = kept + add;
            splat.East = (float)((splat.East * kept + x * add) / total);
            splat.North = (float)((splat.North * kept + y * add) / total);
            splat.Up = (float)((splat.Up * kept + z * add) / total);
            splat.Size = (float)((splat.Size * kept + Math.Max(VoxelMeters * .6, footprint * .6) * add) / total);
            splat.Red = (splat.Red * kept + (colour >> 16 & 255) * add) / total;
            splat.Green = (splat.Green * kept + (colour >> 8 & 255) * add) / total;
            splat.Blue = (splat.Blue * kept + (colour & 255) * add) / total;
            splat.Weight = total;
            splat.Misses = 0;
            _splats[key] = splat;
        }

        internal Splat[] Snapshot() => _splats.Values.ToArray();

        // ASCII PLY with colour: x east, y north, z up, metres from HOME.
        internal void WritePly(string path)
        {
            var text = new StringBuilder();
            text.Append("ply\nformat ascii 1.0\ncomment NOMAD splat view, ENU metres from HOME\n");
            text.Append("element vertex ").Append(_splats.Count).Append('\n');
            text.Append("property float x\nproperty float y\nproperty float z\n");
            text.Append("property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n");
            foreach (var splat in _splats.Values)
            {
                text.Append(splat.East.ToString("0.###", CultureInfo.InvariantCulture)).Append(' ')
                    .Append(splat.North.ToString("0.###", CultureInfo.InvariantCulture)).Append(' ')
                    .Append(splat.Up.ToString("0.###", CultureInfo.InvariantCulture)).Append(' ')
                    .Append((int)splat.Red).Append(' ').Append((int)splat.Green).Append(' ')
                    .Append((int)splat.Blue).Append('\n');
            }
            File.WriteAllText(path, text.ToString());
        }
    }
}
