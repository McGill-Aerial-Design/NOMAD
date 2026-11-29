// SPDX-License-Identifier: Apache-2.0
using System;
using System.Drawing;
using System.IO;
using System.IO.Compression;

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
    // 45° sector of camera pointing (the optical axis azimuth in the body frame). The lens is not on the gimbal's
    // yaw axis, so the same propeller lies in other directions when the gimbal looks elsewhere.
    internal sealed class AirframeMask
    {
        internal const double BinDegrees = 2;
        // Paint radius. It also covers attitude timing and gimbal lag between the frame and its pose.
        internal const double BrushDegrees = 5;
        internal const int Sectors = 8;
        internal const double SectorDegrees = 360.0 / Sectors, EdgeDegrees = 5;

        private const int Columns = 180, Rows = 90;
        internal const int Bins = Columns * Rows;
        private const string Version = "v2:";
        private const double Radians = Math.PI / 180;
        private readonly bool[] _bins;

        internal AirframeMask() { _bins = new bool[Sectors * Bins]; }
        private AirframeMask(bool[] bins) { _bins = bins; }

        internal int Count => Array.FindAll(_bins, bin => bin).Length;
        internal bool IsEmpty => Count == 0;
        internal int SectorCount(int sector)
        {
            int count = 0;
            for (int bin = 0; bin < Bins; bin++) { if (_bins[sector * Bins + bin]) { count++; } }
            return count;
        }
        internal AirframeMask Copy() => new AirframeMask((bool[])_bins.Clone());
        internal void Clear() => Array.Clear(_bins, 0, _bins.Length);
        // Paints the brush around one bin (key: sector * Bins + Index(azimuth, elevation)) in its own sector.
        internal void Grow(int key)
        {
            int bin = key % Bins;
            PaintSector((bin % Columns + .5) * BinDegrees - 180, (bin / Columns + .5) * BinDegrees - 90, true,
                key / Bins);
        }
        internal void Add(AirframeMask other)
        { for (int key = 0; key < _bins.Length; key++) { _bins[key] |= other._bins[key]; } }

        // Sector of a camera pointing azimuth (body degrees): 0 = forward, 2 = right, 4 = tail, 6 = left.
        internal static int Sector(double pointing) =>
            (int)Math.Round(((pointing % 360) + 360) % 360 / SectorDegrees) % Sectors;

        // Profile text: "" for no mask, else "v2:" and the deflated bins as base64 bits. Throws FormatException.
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

        // An earth-frame ray (north, east, down) as body azimuth and elevation in degrees.
        internal static void ToBody(double north, double east, double down, BodyAttitude body,
            out double azimuth, out double elevation)
        {
            double yaw = body.YawDegrees * Radians, pitch = body.PitchDegrees * Radians;
            double roll = body.RollDegrees * Radians;
            // Undo yaw, then pitch, then roll (ArduPilot's Z-Y-X order).
            double x = Math.Cos(yaw) * north + Math.Sin(yaw) * east, y = -Math.Sin(yaw) * north + Math.Cos(yaw) * east;
            double forward = Math.Cos(pitch) * x - Math.Sin(pitch) * down;
            double below = Math.Sin(pitch) * x + Math.Cos(pitch) * down;
            double right = Math.Cos(roll) * y + Math.Sin(roll) * below;
            below = -Math.Sin(roll) * y + Math.Cos(roll) * below;
            azimuth = Math.Atan2(right, forward) / Radians;
            elevation = Math.Atan2(-below, Math.Sqrt(forward * forward + right * right)) / Radians;
        }

        internal bool Hides(double azimuth, double elevation, int sector) =>
            _bins[sector * Bins + Index(azimuth, elevation)];

        // Adds (or erases) every bin within the brush radius of one direction, in the sector of this camera pointing
        // and in the neighbour sector when the pointing is within 5° of its edge, so pose jitter there finds it in both.
        internal void Paint(double azimuth, double elevation, bool add, double pointing)
        {
            for (int sector = 0; sector < Sectors; sector++)
            {
                double away = Math.Abs(GroundProjection.Wrap(pointing - sector * SectorDegrees));
                if (sector == Sector(pointing) || away < SectorDegrees / 2 + EdgeDegrees)
                { PaintSector(azimuth, elevation, add, sector); }
            }
        }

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

        // Earth-frame ray of an image pixel: the same camera model as the obstacle scan.
        internal static void Ray(PointF pixel, Size image, VideoInputProfile calibration, GroundCameraEstimate camera,
            out double north, out double east, out double down)
        {
            double focal = image.Width / (2 * Math.Tan(calibration.HorizontalFovDeg * Radians / 2));
            double right = (pixel.X - image.Width / 2.0) / focal * calibration.YawSign;
            double below = (pixel.Y - image.Height / 2.0) / focal * calibration.PitchSign;
            GroundProjection.Rotate(camera, 1, right, below, out north, out east, out down);
        }

        // Body azimuth of the optical axis: where the gimbal points relative to the nose.
        internal static double Pointing(Size image, VideoInputProfile calibration, GroundCameraEstimate camera,
            BodyAttitude body)
        {
            Ray(new PointF(image.Width / 2f, image.Height / 2f), image, calibration, camera, out double north,
                out double east, out double down);
            ToBody(north, east, down, body, out double azimuth, out _);
            return azimuth;
        }

        // Body direction of each cell centre (row-major) of a columns x rows grid over the image.
        internal static void CellDirections(int columns, int rows, Size image, VideoInputProfile calibration,
            GroundCameraEstimate camera, BodyAttitude body, out double[] azimuths, out double[] elevations)
        {
            azimuths = new double[columns * rows]; elevations = new double[columns * rows];
            for (int index = 0; index < azimuths.Length; index++)
            {
                var pixel = new PointF((index % columns + .5f) * image.Width / columns,
                    (index / columns + .5f) * image.Height / rows);
                Ray(pixel, image, calibration, camera, out double north, out double east, out double down);
                ToBody(north, east, down, body, out azimuths[index], out elevations[index]);
            }
        }

        // True per cell (row-major, cell centres) of a columns x rows grid over the image where the camera sees
        // the airframe. Null when the mask is empty.
        internal bool[] Cells(int columns, int rows, Size image, VideoInputProfile calibration,
            GroundCameraEstimate camera, BodyAttitude body)
        {
            if (IsEmpty) { return null; }
            int sector = Sector(Pointing(image, calibration, camera, body));
            CellDirections(columns, rows, image, calibration, camera, body, out var azimuths, out var elevations);
            var hidden = new bool[columns * rows];
            for (int index = 0; index < hidden.Length; index++)
            { hidden[index] = Hides(azimuths[index], elevations[index], sector); }
            return hidden;
        }

        internal static int Index(double azimuth, double elevation)
        {
            int column = (int)Math.Floor((((azimuth + 180) % 360 + 360) % 360) / BinDegrees) % Columns;
            int row = Math.Max(0, Math.Min(Rows - 1, (int)Math.Floor((elevation + 90) / BinDegrees)));
            return row * Columns + column;
        }

        private static double Angle(double azimuthA, double elevationA, double azimuthB, double elevationB)
        {
            double cosine = Math.Sin(elevationA * Radians) * Math.Sin(elevationB * Radians) +
                Math.Cos(elevationA * Radians) * Math.Cos(elevationB * Radians) *
                Math.Cos((azimuthA - azimuthB) * Radians);
            return Math.Acos(Math.Max(-1, Math.Min(1, cosine))) / Radians;
        }
    }
}
