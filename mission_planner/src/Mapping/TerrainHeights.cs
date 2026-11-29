// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;

namespace NOMAD.MissionPlanner
{
    // Ground heights above HOME built in flight from parallax alone: no outside elevation data, so it works offline.
    // For each 4 m node in view, the current frame and an earlier frame taken some metres away are compared over a
    // 4 m patch at a range of candidate heights. The height where both views agree best (normalised
    // cross-correlation) is the ground there. Textureless, occluded or ambiguous patches are left out. Unknown nodes
    // take the weighted mean of known nodes nearby, or the fallback (the ground height the aircraft reports).
    // For viewing only: nothing here reaches flight control. One worker thread uses it.
    // debt: 4 m nodes within 900 m of HOME, flat beyond; revisit when flights leave that square; then move the
    // grid with the aircraft.
    internal sealed class TerrainHeights
    {
        internal const double NodeMeters = 4, ExtentMeters = 900;
        internal const int Nodes = (int)(2 * ExtentMeters / NodeMeters) + 1;
        // A new keyframe after this much travel; the partner is the keyframe nearest the wanted baseline.
        internal const double KeyframeMeters = 2.5, BaselineMeters = 15, MinimumBaselineMeters = 6;
        internal const int MaximumKeyframes = 24;
        private const double MaximumRangeMeters = 70, OutlierMeters = 2.5;
        private const double MinimumScore = .6, MinimumMargin = .08;
        // Rays from the two frames to a node must part by at least this angle: far ground seen along the flight
        // line barely moves between the frames, so its height would be guesswork.
        private static readonly double MinimumParallax = Math.Cos(4 * Math.PI / 180);
        private const int Side = 7;
        private readonly double[] _sum = new double[Nodes * Nodes], _weight = new double[Nodes * Nodes];
        private readonly double[] _heights = new double[Nodes * Nodes];
        private readonly List<TerrainView> _views = new List<TerrainView>();
        private readonly ParallelOptions _parallel;
        private bool _measured;
        internal int Matched { get; private set; }
        internal int Tried { get; private set; }
        // Ground height used where no node is known yet.
        internal double Fallback { get; set; }

        internal TerrainHeights(ParallelOptions parallel) { _parallel = parallel; Clear(); }

        internal void Clear()
        {
            Array.Clear(_sum, 0, _sum.Length); Array.Clear(_weight, 0, _weight.Length);
            for (int i = 0; i < _heights.Length; i++) { _heights[i] = double.NaN; }
            _views.Clear(); Matched = Tried = 0; _measured = false;
        }

        private double Node(int column, int row)
        {
            double h = _heights[row * Nodes + column];
            return double.IsNaN(h) ? Fallback : h;
        }

        // True where a node next to the point was measured, and everywhere while nothing is measured (then the
        // fallback is the best guess everywhere alike). Filled-in nodes do not count: they extend the nearest
        // measurements flat and can be metres off on a slope.
        internal bool Known(double east, double north)
        {
            if (!_measured) { return true; }
            int column = (int)Math.Round((east + ExtentMeters) / NodeMeters);
            int row = (int)Math.Round((north + ExtentMeters) / NodeMeters);
            for (int r = Math.Max(0, row - 1); r <= Math.Min(Nodes - 1, row + 1); r++)
            {
                for (int c = Math.Max(0, column - 1); c <= Math.Min(Nodes - 1, column + 1); c++)
                { if (_weight[r * Nodes + c] > 0) { return true; } }
            }
            return false;
        }

        // Bilinear between nodes, clamped at the edge of the grid.
        internal double Height(double east, double north)
        {
            double c = Math.Max(0, Math.Min(Nodes - 1.0001, (east + ExtentMeters) / NodeMeters));
            double r = Math.Max(0, Math.Min(Nodes - 1.0001, (north + ExtentMeters) / NodeMeters));
            int c0 = (int)c, r0 = (int)r;
            double fc = c - c0, fr = r - r0;
            return (Node(c0, r0) * (1 - fc) + Node(c0 + 1, r0) * fc) * (1 - fr) +
                (Node(c0, r0 + 1) * (1 - fc) + Node(c0 + 1, r0 + 1) * fc) * fr;
        }

        // Forward distance along a ray (per metre forward) to the ground, or +inf within 400 m.
        internal double Hit(double east, double north, double up, double rayNorth, double rayEast, double rayDown)
        {
            // Steps grow with the ray's height above the ground (at most 8 m), so open air is crossed fast.
            double previous = 0, t = 1;
            while (t < 400)
            {
                double gap = up - rayDown * t - Height(east + rayEast * t, north + rayNorth * t);
                if (gap <= 0)
                {
                    double a = previous, b = t;
                    for (int k = 0; k < 8; k++)
                    {
                        double m = (a + b) / 2;
                        if (up - rayDown * m <= Height(east + rayEast * m, north + rayNorth * m)) { b = m; } else { a = m; }
                    }
                    return b;
                }
                previous = t; t += Math.Min(8, Math.Max(.5, .7 * gap / Math.Max(rayDown, .1)));
            }
            return double.PositiveInfinity;
        }

        // True when a frame at this camera position would be a new keyframe: the aircraft has moved far enough.
        internal bool Keyframe(double east, double north, double up)
        {
            if (_views.Count == 0) { return true; }
            var last = _views[_views.Count - 1];
            return Math.Sqrt(Math.Pow(last.East - east, 2) + Math.Pow(last.North - north, 2) +
                Math.Pow(last.Up - up, 2)) >= KeyframeMeters;
        }

        // Adds a keyframe (grey pixels and pose). Returns true when heights changed.
        internal bool Add(TerrainView view)
        {
            TerrainView partner = null; double best = double.MaxValue;
            foreach (var other in _views)
            {
                double distance = Distance(other, view);
                if (distance >= MinimumBaselineMeters && Math.Abs(distance - BaselineMeters) < best)
                { best = Math.Abs(distance - BaselineMeters); partner = other; }
            }
            _views.Add(view);
            if (_views.Count > MaximumKeyframes) { _views.RemoveAt(0); }
            if (partner == null || !Window(view, 0, out int c0, out int c1, out int r0, out int r1)) { return false; }
            Sweep(view, Refine(view, partner, c0, c1, r0, r1), c0, c1, r0, r1);
            Fill(c0, c1, r0, r1);
            return true;
        }

        private static double Distance(TerrainView a, TerrainView b) =>
            Math.Sqrt(Math.Pow(a.East - b.East, 2) + Math.Pow(a.North - b.North, 2) + Math.Pow(a.Up - b.Up, 2));

        // Nodes within range of the camera, grown by margin nodes; false when that is outside the grid.
        private static bool Window(TerrainView view, int margin, out int c0, out int c1, out int r0, out int r1)
        {
            c0 = Math.Max(0, (int)((view.East - MaximumRangeMeters + ExtentMeters) / NodeMeters) - margin);
            c1 = Math.Min(Nodes - 1, (int)((view.East + MaximumRangeMeters + ExtentMeters) / NodeMeters) + margin);
            r0 = Math.Max(0, (int)((view.North - MaximumRangeMeters + ExtentMeters) / NodeMeters) - margin);
            r1 = Math.Min(Nodes - 1, (int)((view.North + MaximumRangeMeters + ExtentMeters) / NodeMeters) + margin);
            return c0 <= c1 && r0 <= r1;
        }

        // Moves the earlier frame's camera by up to 2 m so that the two frames agree best over a sample of patches.
        // Heading or position error between the frames looks like such a shift; left in, it reads as height error.
        // Only sideways to the baseline: a shift along it, or up or down, trades against height and stays ambiguous.
        private TerrainView Refine(TerrainView current, TerrainView earlier, int c0, int c1, int r0, int r1)
        {
            var nodes = new List<(double East, double North, double Height)>();
            for (int row = r0; row <= r1; row += 2)
            {
                for (int column = c0; column <= c1; column += 2)
                {
                    double east = column * NodeMeters - ExtentMeters, north = row * NodeMeters - ExtentMeters;
                    double h = Node(column, row);
                    double reach = Math.Sqrt(Math.Pow(east - current.East, 2) + Math.Pow(north - current.North, 2));
                    if (reach < MaximumRangeMeters &&
                        current.Project(east, north, h, out _, out _) && earlier.Project(east, north, h, out _, out _))
                    { nodes.Add((east, north, h)); }
                }
            }
            double be = current.East - earlier.East, bn = current.North - earlier.North;
            double length = Math.Sqrt(be * be + bn * bn);
            if (nodes.Count < 10 || length < 1) { return earlier; }
            nodes = nodes.Where((_, i) => i % Math.Max(1, nodes.Count / 40) == 0).ToList();
            double se = -bn / length, sn = be / length;
            var steps = new[] { 0, -2, -1.5, -1, -.5, .5, 1, 1.5, 2 };
            var scores = new double[steps.Length];
            Parallel.For(0, steps.Length, _parallel, i =>
                scores[i] = Agreement(current, earlier.Shifted(se * steps[i], sn * steps[i]), nodes));
            int chosen = 0;
            for (int i = 1; i < steps.Length; i++) { if (scores[i] > scores[chosen] + .005) { chosen = i; } }
            return earlier.Shifted(se * steps[chosen], sn * steps[chosen]);
        }

        // Mean best match over the sample nodes, each swept over +-10 m in 1 m steps; -1 when none matched.
        private static double Agreement(TerrainView current, TerrainView candidate,
            List<(double East, double North, double Height)> nodes)
        {
            double total = 0; int counted = 0;
            var a = new float[Side * Side]; var b = new float[Side * Side];
            foreach (var node in nodes)
            {
                double best = -1;
                for (double h = node.Height - 10; h <= node.Height + 10; h += 1)
                { best = Math.Max(best, Score(current, candidate, node.East, node.North, h, a, b)); }
                if (best > -1) { total += best; counted++; }
            }
            return counted == 0 ? -1 : total / counted;
        }

        private void Sweep(TerrainView current, TerrainView earlier, int c0, int c1, int r0, int r1)
        {
            int width = c1 - c0 + 1, tried = 0;
            var found = new (double Height, double Score)[width * (r1 - r0 + 1)];
            Parallel.For(r0, r1 + 1, _parallel, row =>
            {
                var a = new float[Side * Side]; var b = new float[Side * Side];
                for (int column = c0; column <= c1; column++)
                {
                    double east = column * NodeMeters - ExtentMeters, north = row * NodeMeters - ExtentMeters;
                    double estimate = Node(column, row);
                    double range = Math.Sqrt(Math.Pow(east - current.East, 2) + Math.Pow(north - current.North, 2) +
                        Math.Pow(estimate - current.Up, 2));
                    if (range > MaximumRangeMeters || Parallax(current, earlier, east, north, estimate) > MinimumParallax ||
                        !current.Project(east, north, estimate, out _, out _) ||
                        !earlier.Project(east, north, estimate, out _, out _)) { continue; }
                    System.Threading.Interlocked.Increment(ref tried);
                    // Coarse sweep over +-20 m in 1 m steps, then fine around the best in 0.2 m steps. A clear
                    // winner only: the best match must beat every match 3 m or more away by a margin.
                    double bestHeight = 0, bestScore = -2, second = -2;
                    var scores = new double[41];
                    for (int step = 0; step <= 40; step++)
                    {
                        scores[step] = Score(current, earlier, east, north, estimate - 20 + step, a, b);
                        if (scores[step] > bestScore) { bestScore = scores[step]; bestHeight = estimate - 20 + step; }
                    }
                    for (int step = 0; step <= 40; step++)
                    { if (Math.Abs(estimate - 20 + step - bestHeight) >= 3) { second = Math.Max(second, scores[step]); } }
                    if (bestScore < MinimumScore || bestScore - second < MinimumMargin) { continue; }
                    double coarse = bestHeight;
                    for (double h = coarse - .8; h <= coarse + .8; h += .2)
                    {
                        double score = Score(current, earlier, east, north, h, a, b);
                        if (score > bestScore) { bestScore = score; bestHeight = h; }
                    }
                    found[(row - r0) * width + column - c0] = (bestHeight, bestScore);
                }
            });
            Tried += tried;
            for (int i = 0; i < found.Length; i++)
            {
                if (found[i].Score <= 0) { continue; }
                int node = (r0 + i / width) * Nodes + c0 + i % width;
                double weight = found[i].Score * found[i].Score;
                _sum[node] += found[i].Height * weight; _weight[node] += weight;
                Matched++;
            }
        }

        // Cosine of the angle between the rays from the two cameras to a point.
        private static double Parallax(TerrainView a, TerrainView b, double east, double north, double up)
        {
            double ae = east - a.East, an = north - a.North, au = up - a.Up;
            double be = east - b.East, bn = north - b.North, bu = up - b.Up;
            return (ae * be + an * bn + au * bu) /
                Math.Sqrt((ae * ae + an * an + au * au) * (be * be + bn * bn + bu * bu));
        }

        // NCC of the two views over a 4 m square patch of level ground at height h around (east, north); -1 when a
        // sample leaves either view or the patch has too little texture to say anything.
        private static double Score(TerrainView current, TerrainView earlier, double east, double north, double h,
            float[] a, float[] b)
        {
            int count = 0;
            const double Step = NodeMeters / (Side - 1);
            for (int j = 0; j < Side; j++)
            {
                for (int i = 0; i < Side; i++)
                {
                    double e = east - NodeMeters / 2 + i * Step, n = north - NodeMeters / 2 + j * Step;
                    if (!current.Project(e, n, h, out double x0, out double y0) ||
                        !earlier.Project(e, n, h, out double x1, out double y1)) { return -1; }
                    a[count] = current.Sample(x0, y0); b[count] = earlier.Sample(x1, y1); count++;
                }
            }
            double ma = 0, mb = 0;
            for (int k = 0; k < count; k++) { ma += a[k]; mb += b[k]; }
            ma /= count; mb /= count;
            double ab = 0, aa = 0, bb = 0;
            for (int k = 0; k < count; k++)
            { double da = a[k] - ma, db = b[k] - mb; ab += da * db; aa += da * da; bb += db * db; }
            if (aa < count * 4 || bb < count * 4) { return -1; }
            return ab / Math.Sqrt(aa * bb);
        }

        // Within the swept window: known nodes keep their weighted mean, unless they lie far from the median of
        // known nodes within 8 m (a false match, a boulder or a tree top). The rest take the inverse-square
        // weighted mean of known nodes within 24 m. ponytail: the median also flattens ditches narrower than 8 m.
        private void Fill(int c0, int c1, int r0, int r1)
        {
            const int Near = 2, Reach = 6;
            int fc0 = Math.Max(0, c0 - Reach), fc1 = Math.Min(Nodes - 1, c1 + Reach);
            int fr0 = Math.Max(0, r0 - Reach), fr1 = Math.Min(Nodes - 1, r1 + Reach);
            int width = fc1 - fc0 + 1, height = fr1 - fr0 + 1;
            var known = new double[width * height];
            for (int i = 0; i < known.Length; i++)
            {
                int node = (fr0 + i / width) * Nodes + fc0 + i % width;
                known[i] = _weight[node] > 0 ? _sum[node] / _weight[node] : double.NaN;
            }
            var kept = (double[])known.Clone();
            Parallel.For(0, height, _parallel, row =>
            {
                var near = new List<double>();
                for (int column = 0; column < width; column++)
                {
                    if (double.IsNaN(known[row * width + column])) { continue; }
                    near.Clear();
                    for (int r = Math.Max(0, row - Near); r <= Math.Min(height - 1, row + Near); r++)
                    {
                        for (int c = Math.Max(0, column - Near); c <= Math.Min(width - 1, column + Near); c++)
                        { if (!double.IsNaN(known[r * width + c])) { near.Add(known[r * width + c]); } }
                    }
                    near.Sort();
                    if (near.Count < 4 || Math.Abs(known[row * width + column] - near[near.Count / 2]) > OutlierMeters)
                    { kept[row * width + column] = double.NaN; }
                }
            });
            Parallel.For(0, height, _parallel, row =>
            {
                for (int column = 0; column < width; column++)
                {
                    int node = (fr0 + row) * Nodes + fc0 + column;
                    if (!double.IsNaN(kept[row * width + column]))
                    { _heights[node] = kept[row * width + column]; _measured = true; continue; }
                    double sum = 0, weight = 0;
                    for (int r = Math.Max(0, row - Reach); r <= Math.Min(height - 1, row + Reach); r++)
                    {
                        for (int c = Math.Max(0, column - Reach); c <= Math.Min(width - 1, column + Reach); c++)
                        {
                            double value = kept[r * width + c];
                            if (double.IsNaN(value)) { continue; }
                            double w = 1.0 / ((r - row) * (r - row) + (c - column) * (c - column));
                            sum += value * w; weight += w;
                        }
                    }
                    if (weight > 0) { _heights[node] = sum / weight; }
                }
            });
        }
    }

    // One downscaled grey frame with its camera pose, able to project a map point (ENU metres from HOME) to a pixel.
    internal sealed class TerrainView
    {
        internal const int Width = 640;
        private const double Radians = Math.PI / 180;
        internal double East { get; private set; }
        internal double North { get; private set; }
        internal double Up { get; private set; }
        internal int Height { get; }
        private readonly double _focal, _cr, _sr, _cp, _sp, _cy, _sy;
        private readonly int _yawSign, _pitchSign;
        private readonly byte[] _grey;

        // pixels is a sourceWidth-wide ARGB frame; each grey pixel is the mean of the source pixels it covers.
        internal TerrainView(double east, double north, double up, GroundCameraEstimate camera,
            VideoInputProfile calibration, int[] pixels, int sourceWidth, int sourceHeight)
        {
            East = east; North = north; Up = up;
            Height = Math.Max(1, sourceHeight * Width / sourceWidth);
            _focal = Width / (2 * Math.Tan(calibration.HorizontalFovDeg * Radians / 2));
            double roll = camera.RollDegrees * Radians, pitch = camera.PitchDegrees * Radians;
            double yaw = camera.HeadingDegrees * Radians;
            _cr = Math.Cos(roll); _sr = Math.Sin(roll); _cp = Math.Cos(pitch); _sp = Math.Sin(pitch);
            _cy = Math.Cos(yaw); _sy = Math.Sin(yaw);
            _yawSign = calibration.YawSign; _pitchSign = calibration.PitchSign;
            _grey = new byte[Width * Height];
            for (int y = 0; y < Height; y++)
            {
                int top = y * sourceHeight / Height, bottom = Math.Max(top + 1, (y + 1) * sourceHeight / Height);
                for (int x = 0; x < Width; x++)
                {
                    int left = x * sourceWidth / Width, right = Math.Max(left + 1, (x + 1) * sourceWidth / Width);
                    double sum = 0;
                    for (int sy = top; sy < bottom; sy++)
                    {
                        for (int sx = left; sx < right; sx++)
                        {
                            int p = pixels[sy * sourceWidth + sx];
                            sum += .299 * (p >> 16 & 255) + .587 * (p >> 8 & 255) + .114 * (p & 255);
                        }
                    }
                    _grey[y * Width + x] = (byte)Math.Round(sum / ((bottom - top) * (right - left)));
                }
            }
        }

        // The same frame with its camera moved sideways: to absorb pose error between two frames.
        internal TerrainView Shifted(double east, double north)
        {
            var copy = (TerrainView)MemberwiseClone();
            copy.East += east; copy.North += north;
            return copy;
        }

        // The inverse of GroundProjection.Rotate, then the pinhole camera; false when outside the frame.
        internal bool Project(double east, double north, double up, out double x, out double y)
        {
            double n = north - North, e = east - East, v = Up - up;
            double horizontal = _cy * n + _sy * e, rolledRight = -_sy * n + _cy * e;
            double forward = _cp * horizontal - _sp * v, rolledDown = _sp * horizontal + _cp * v;
            x = y = 0;
            if (forward < 1) { return false; }
            double side = _cr * rolledRight + _sr * rolledDown, below = -_sr * rolledRight + _cr * rolledDown;
            x = side / forward * _yawSign * _focal + Width / 2.0; y = below / forward * _pitchSign * _focal + Height / 2.0;
            return x >= 1 && y >= 1 && x <= Width - 2 && y <= Height - 2;
        }

        // Bilinear between pixel centres; x and y are image coordinates (a pixel spans one unit).
        internal float Sample(double x, double y)
        {
            x -= .5; y -= .5;
            int x0 = (int)x, y0 = (int)y, i = y0 * Width + x0;
            float fx = (float)(x - x0), fy = (float)(y - y0);
            return (_grey[i] * (1 - fx) + _grey[i + 1] * fx) * (1 - fy) +
                (_grey[i + Width] * (1 - fx) + _grey[i + Width + 1] * fx) * fy;
        }
    }
}
