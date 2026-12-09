// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;
using System.Linq;

namespace NOMAD.MissionPlanner
{
    // Aircraft roll, pitch and yaw (degrees, ArduPilot ATTITUDE) at the time of one video frame.
    internal sealed class BodyAttitude
    {
        internal double RollDegrees { get; }
        internal double PitchDegrees { get; }
        internal double YawDegrees { get; }
        internal BodyAttitude(double roll, double pitch, double yaw)
        { RollDegrees = roll; PitchDegrees = pitch; YawDegrees = yaw; }
    }

    // Directions, fixed to the aircraft body, in which this camera sees the aircraft itself (propellers, legs).
    // Depth there measures the airframe, not the world: those cells are unknown, never an obstacle and never clear.
    // The operator paints it on the video, or NOMAD learns it in flight, once per camera profile.
    // 2° bins of body azimuth (clockwise from the nose) and body elevation (up positive), kept separately for each
    // 22.5° sector of camera pointing (the optical axis azimuth in the body frame). The lens is not on the gimbal's
    // yaw axis, so the same propeller lies in other directions when the gimbal looks elsewhere.
    internal sealed class AirframeMask
    {
        internal const double BinDegrees = 2;
        // Paint radius. It also covers attitude timing and gimbal lag between the frame and its pose.
        internal const double BrushDegrees = 5;
        internal const int Sectors = 16;
        internal const double SectorDegrees = 360.0 / Sectors, EdgeDegrees = 5;
        // A hand stroke also goes into the neighbour sectors: the operator paints at about every 45° of gimbal yaw.
        private const double StrokeDegrees = 27.5;

        private const int Columns = 180, Rows = 90;
        internal const int Bins = Columns * Rows;
        private const string Version = "v3:";
        private const double Radians = Math.PI / 180;
        private readonly bool[] _bins;

        internal AirframeMask() { _bins = new bool[Sectors * Bins]; }
        private AirframeMask(bool[] bins) { _bins = bins; }

        internal int Count => Array.FindAll(_bins, bin => bin).Length;
        internal bool IsEmpty => Array.IndexOf(_bins, true) < 0;
        internal int SectorCount(int sector)
        {
            int count = 0;
            for (int bin = 0; bin < Bins; bin++) { if (_bins[sector * Bins + bin]) { count++; } }
            return count;
        }
        internal AirframeMask Copy() => new AirframeMask((bool[])_bins.Clone());
        internal void Clear() => Array.Clear(_bins, 0, _bins.Length);
        internal void Add(AirframeMask other)
        { for (int key = 0; key < _bins.Length; key++) { _bins[key] |= other._bins[key]; } }

        // The directions that are in both masks.
        internal static AirframeMask Both(AirframeMask a, AirframeMask b)
        {
            var both = a.Copy();
            for (int key = 0; key < both._bins.Length; key++) { both._bins[key] &= b._bins[key]; }
            return both;
        }

        // For each sector, the directions that it did not see come from its neighbours that did.
        internal void FillUnseen(AirframeMask seen)
        {
            var marked = (bool[])_bins.Clone();
            for (int key = 0; key < _bins.Length; key++)
            {
                if (seen._bins[key]) { continue; }
                int next = (key + Bins) % _bins.Length, last = (key + _bins.Length - Bins) % _bins.Length;
                _bins[key] = marked[next] || marked[last];
            }
        }

        // Sector of a camera pointing azimuth (body degrees): 0 = forward, 4 = right, 8 = tail, 12 = left.
        internal static int Sector(double pointing) =>
            (int)Math.Round(((pointing % 360) + 360) % 360 / SectorDegrees) % Sectors;

        // Profile text: "" for no mask, else "v3:" and the deflated bins as base64 bits. Throws FormatException.
        internal static AirframeMask Decode(string text)
        {
            if (string.IsNullOrEmpty(text)) { return new AirframeMask(); }
            if (!text.StartsWith(Version, StringComparison.Ordinal))
            { throw new FormatException("Unknown airframe mask."); }
            var bytes = new byte[(Sectors * Bins + 7) / 8];
            try
            {
                using (var packed = new MemoryStream(Convert.FromBase64String(text.Substring(Version.Length))))
                using (var inflate = new DeflateStream(packed, CompressionMode.Decompress))
                {
                    int read = 0, last;
                    while (read < bytes.Length && (last = inflate.Read(bytes, read, bytes.Length - read)) > 0)
                    { read += last; }
                    if (read != bytes.Length || inflate.ReadByte() != -1)
                    { throw new FormatException("Airframe mask has the wrong size."); }
                }
            }
            catch (InvalidDataException) { throw new FormatException("Airframe mask is damaged."); }
            var bins = new bool[Sectors * Bins];
            for (int index = 0; index < bins.Length; index++)
            { bins[index] = (bytes[index / 8] & (1 << index % 8)) != 0; }
            return new AirframeMask(bins);
        }

        internal string Encode()
        {
            if (IsEmpty) { return ""; }
            var bytes = new byte[(Sectors * Bins + 7) / 8];
            for (int index = 0; index < _bins.Length; index++)
            { if (_bins[index]) { bytes[index / 8] |= (byte)(1 << index % 8); } }
            using (var packed = new MemoryStream())
            {
                using (var deflate = new DeflateStream(packed, CompressionMode.Compress))
                { deflate.Write(bytes, 0, bytes.Length); }
                return Version + Convert.ToBase64String(packed.ToArray());
            }
        }

        internal bool Hides(double azimuth, double elevation, int sector) =>
            _bins[sector * Bins + Index(azimuth, elevation)];

        // Adds (or erases) every bin within the brush radius of one direction, at this camera pointing.
        internal void Paint(double azimuth, double elevation, bool add, double pointing)
        { foreach (int sector in SectorsWithin(StrokeDegrees, pointing)) { PaintSector(azimuth, elevation, add, sector); } }

        // Adds one direction bin at this camera pointing.
        internal void Mark(int bin, double pointing)
        { foreach (int sector in SectorsWithin(SectorDegrees / 2 + EdgeDegrees, pointing)) { _bins[sector * Bins + bin] = true; } }

        // The sectors whose centre is within degrees of this camera pointing.
        private static IEnumerable<int> SectorsWithin(double degrees, double pointing) =>
            Enumerable.Range(0, Sectors).Where(sector =>
                Math.Abs(GroundProjection.Wrap(pointing - sector * SectorDegrees)) < degrees);

        private void PaintSector(double azimuth, double elevation, bool add, int sector)
        {
            int rows = (int)Math.Ceiling(BrushDegrees / BinDegrees);
            double cosine = Math.Max(.05, Math.Cos(elevation * Radians));
            int columns = Math.Min(Columns / 2, (int)Math.Ceiling(BrushDegrees / BinDegrees / cosine));
            for (int row = -rows; row <= rows; row++)
            {
                double binElevation = elevation + row * BinDegrees;
                if (binElevation < -90 || binElevation > 90) { continue; }
                for (int column = -columns; column <= columns; column++)
                {
                    double binAzimuth = azimuth + column * BinDegrees;
                    if (Angle(azimuth, elevation, binAzimuth, binElevation) <= BrushDegrees)
                    { _bins[sector * Bins + Index(binAzimuth, binElevation)] = add; }
                }
            }
        }

        // True per cell (row-major) of a columns x rows grid over the image where the cell centre shows the airframe.
        internal bool[] Cells(int columns, int rows, AirframeView view)
        {
            var hidden = new bool[columns * rows];
            int sector = Sector(view.Pointing);
            for (int index = 0; index < hidden.Length; index++)
            {
                view.Direction((index % columns + .5) / columns, (index / columns + .5) / rows,
                    out double azimuth, out double elevation);
                hidden[index] = Hides(azimuth, elevation, sector);
            }
            return hidden;
        }

        // The same for a depth grid. Depth keeps a cell's nearest tenth (MonocularDepth.Pool), so a leg over one ninth
        // of a cell already reads as an obstacle: one masked ninth hides the cell.
        internal bool[] DepthCells(int columns, int rows, AirframeView view)
        {
            const int Split = 3;
            var ninths = Cells(columns * Split, rows * Split, view);
            var hidden = new bool[columns * rows];
            for (int index = 0; index < ninths.Length; index++)
            {
                int column = index % (columns * Split) / Split, row = index / (columns * Split) / Split;
                hidden[row * columns + column] |= ninths[index];
            }
            return hidden;
        }

        internal static int Index(double azimuth, double elevation)
        {
            int column = (int)Math.Floor((((azimuth + 180) % 360 + 360) % 360) / BinDegrees) % Columns;
            int row = Math.Max(0, Math.Min(Rows - 1, (int)Math.Floor((elevation + 90) / BinDegrees)));
            return row * Columns + column;
        }

        // The centre of a bin as a body vector (forward, right, down).
        internal static double[] Direction(int bin) => BinDirections[bin];
        private static readonly double[][] BinDirections = Enumerable.Range(0, Bins).Select(bin =>
        {
            double azimuth = ((bin % Columns + .5) * BinDegrees - 180) * Radians;
            double elevation = ((bin / Columns + .5) * BinDegrees - 90) * Radians, level = Math.Cos(elevation);
            return new[] { level * Math.Cos(azimuth), level * Math.Sin(azimuth), -Math.Sin(elevation) };
        }).ToArray();

        private static double Angle(double azimuthA, double elevationA, double azimuthB, double elevationB)
        {
            double cosine = Math.Sin(elevationA * Radians) * Math.Sin(elevationB * Radians) +
                Math.Cos(elevationA * Radians) * Math.Cos(elevationB * Radians) *
                Math.Cos((azimuthA - azimuthB) * Radians);
            return Math.Acos(Math.Max(-1, Math.Min(1, cosine))) / Radians;
        }
    }
}
