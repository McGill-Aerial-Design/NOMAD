// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;

namespace NOMAD.MissionPlanner
{
    // Coloured surface points for the 3D map's splat view, in the same ENU frame as DepthMap. Each depth cell
    // becomes one point with the mean frame colour of that cell; each 0.5 m voxel keeps a running mean of position,
    // colour and pixel footprint. It is for viewing only: nothing here reaches flight control.
    // ponytail: projected depth points drawn as soft discs, not optimised 3D Gaussian splatting (that needs
    // minutes of offline fitting per minute of video); upgrade path is a trained splat fit from a recorded flight.
    internal sealed class SplatCloud
    {
        internal const double VoxelMeters = .5, MaximumRangeMeters = 80;
        internal const int MaximumSplats = 200000;
        // A voxel follows new views: older samples weigh at most 15 times one new sample.
        private const int MaximumWeight = 15;

        internal struct Splat
        {
            internal float East, North, Up, Size;
            internal float Red, Green, Blue;
            internal int Weight;
        }

        private readonly Dictionary<long, Splat> _splats = new Dictionary<long, Splat>();
        private object _epoch;
        internal int Count => _splats.Count;
        // Changes whenever the cloud changes, so a view rebuilds only when it must.
        internal int Version { get; private set; }

        internal void Clear() { _splats.Clear(); _epoch = null; Version++; }

        // cellRadians is the angle one depth cell covers, for the disc size at each range.
        internal void Add(GroundCameraEstimate camera, DepthObstacleScan scan, int[] colours, double cellRadians)
        {
            if (scan?.North == null || colours == null || colours.Length != scan.North.Length ||
                !DepthMap.TryLocal(camera, out double east, out double north, out double up)) { return; }
            if (!ReferenceEquals(_epoch, camera.Epoch)) { _splats.Clear(); _epoch = camera.Epoch; }
            for (int index = 0; index < colours.Length; index++)
            {
                double n = scan.North[index], e = scan.East[index], d = scan.Down[index];
                double range = Math.Sqrt(n * n + e * e + d * d);
                if (!GroundProjection.Finite(range) || range < .5 || range > MaximumRangeMeters) { continue; }
                double x = east + e, y = north + n, z = up - d;
                if (Math.Abs(x) > 900 || Math.Abs(y) > 900 || Math.Abs(z) > 900) { continue; }
                long key = DepthMap.Key(x, y, z, VoxelMeters);
                bool known = _splats.TryGetValue(key, out var splat);
                if (!known && _splats.Count >= MaximumSplats) { continue; }
                int colour = colours[index];
                float weight = splat.Weight, total = weight + 1;
                splat.East = (float)((splat.East * weight + x) / total);
                splat.North = (float)((splat.North * weight + y) / total);
                splat.Up = (float)((splat.Up * weight + z) / total);
                splat.Size = (float)((splat.Size * weight + Math.Max(.2, range * cellRadians)) / total);
                splat.Red = (splat.Red * weight + (colour >> 16 & 255)) / total;
                splat.Green = (splat.Green * weight + (colour >> 8 & 255)) / total;
                splat.Blue = (splat.Blue * weight + (colour & 255)) / total;
                splat.Weight = Math.Min(MaximumWeight, splat.Weight + 1);
                _splats[key] = splat;
            }
            Version++;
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
