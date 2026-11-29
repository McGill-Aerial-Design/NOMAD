// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;

namespace NOMAD.MissionPlanner
{
    // Learns the airframe mask in flight from the unmasked depth scan. A body direction (per pointing sector) is
    // airframe when the scan reads an obstacle there in most views, from several aircraft headings, at a short range
    // that stays the same while the aircraft flies. A real obstacle changes body bearing when the aircraft turns and
    // changes range when it flies; the airframe does neither. The result is a proposal: the operator reviews it.
    internal sealed class AirframeLearner
    {
        // debt: thresholds come from synthetic cases only; revisit when a recorded flight gives real propeller hit
        // rates and ranges; then set them from that recording.
        internal const int MinimumViews = 20, MinimumHeadings = 3;
        internal const double HitFraction = .7, MaximumRangeMeters = 8, MaximumRangeSpread = .35;
        internal const double MinimumTravelMeters = 4;

        private sealed class Bin
        {
            internal int Views, Hits;
            internal byte Headings;
            internal double Sum, SumSquares;
            internal double MinEast = double.MaxValue, MaxEast = double.MinValue;
            internal double MinNorth = double.MaxValue, MaxNorth = double.MinValue;
        }

        private readonly Dictionary<int, Bin> _bins = new Dictionary<int, Bin>();

        // One depth cell: its body direction, whether the scan read an obstacle there, its range from the camera and
        // where the aircraft was (heading degrees; east and north metres from HOME).
        internal void Vote(int sector, double azimuth, double elevation, bool hit, double rangeMeters,
            double headingDegrees, double east, double north)
        {
            int key = sector * AirframeMask.Bins + AirframeMask.Index(azimuth, elevation);
            if (!_bins.TryGetValue(key, out var bin)) { bin = new Bin(); _bins.Add(key, bin); }
            bin.Views++;
            if (!hit) { return; }
            bin.Hits++;
            bin.Headings |= (byte)(1 << (int)((((headingDegrees % 360) + 360) % 360) / 45) % 8);
            bin.Sum += rangeMeters; bin.SumSquares += rangeMeters * rangeMeters;
            bin.MinEast = Math.Min(bin.MinEast, east); bin.MaxEast = Math.Max(bin.MaxEast, east);
            bin.MinNorth = Math.Min(bin.MinNorth, north); bin.MaxNorth = Math.Max(bin.MaxNorth, north);
        }

        // Learned airframe, grown by the paint brush so the depth cells between learned bins are covered too.
        internal AirframeMask Proposal()
        {
            var mask = new AirframeMask();
            foreach (var pair in _bins) { if (Airframe(pair.Value)) { mask.Grow(pair.Key); } }
            return mask;
        }

        // Per pointing sector: bins with enough views to decide, and bins learned as airframe.
        internal int[] Touched() => Count(bin => bin.Views > 0);
        internal int[] Seen() => Count(bin => bin.Views >= MinimumViews);

        internal int[] Found() => Count(Airframe);

        private int[] Count(Func<Bin, bool> include)
        {
            var counts = new int[AirframeMask.Sectors];
            foreach (var pair in _bins) { if (include(pair.Value)) { counts[pair.Key / AirframeMask.Bins]++; } }
            return counts;
        }

        private static bool Airframe(Bin bin) => Rejection(bin) == null;

        // The decided direction with the highest hit rate, its measures and the first rule it fails, so a flight
        // that learns nothing says why; null before any direction is decided.
        internal string Best()
        {
            Bin best = null;
            foreach (var bin in _bins.Values)
            {
                if (bin.Views >= MinimumViews && (best == null || bin.Hits * best.Views > best.Hits * bin.Views))
                { best = bin; }
            }
            if (best == null) { return null; }
            string text = "best direction: hits " + (100 * best.Hits / best.Views) + "%";
            if (best.Hits > 0)
            {
                Measure(best, out int headings, out double mean, out double spread, out double travel);
                text += ", " + headings + " headings, range " + mean.ToString("0.0") + " m ±" +
                    spread.ToString("0.00") + ", travel " + travel.ToString("0.0") + " m";
            }
            return text + " → " + (Rejection(best) ?? "learned");
        }

        private static string Rejection(Bin bin)
        {
            if (bin.Views < MinimumViews) { return "fewer than " + MinimumViews + " views"; }
            if (bin.Hits < HitFraction * bin.Views) { return "hits under " + (int)(HitFraction * 100) + "%"; }
            Measure(bin, out int headings, out double mean, out double spread, out double travel);
            if (headings < MinimumHeadings) { return "fewer than " + MinimumHeadings + " headings"; }
            if (mean > MaximumRangeMeters) { return "farther than " + MaximumRangeMeters + " m"; }
            if (spread > MaximumRangeSpread) { return "range varies more than " + MaximumRangeSpread; }
            if (travel < MinimumTravelMeters) { return "less than " + MinimumTravelMeters + " m of travel"; }
            return null;
        }

        // Over the hits: heading octants, mean range, range spread (relative, at 1 m or more) and travel.
        private static void Measure(Bin bin, out int headings, out double mean, out double spread, out double travel)
        {
            headings = 0;
            for (int octant = 0; octant < 8; octant++) { if ((bin.Headings & (1 << octant)) != 0) { headings++; } }
            mean = bin.Sum / bin.Hits;
            spread = Math.Sqrt(Math.Max(0, bin.SumSquares / bin.Hits - mean * mean)) / Math.Max(mean, 1);
            travel = Math.Sqrt(Math.Pow(bin.MaxEast - bin.MinEast, 2) + Math.Pow(bin.MaxNorth - bin.MinNorth, 2));
        }
    }
}
