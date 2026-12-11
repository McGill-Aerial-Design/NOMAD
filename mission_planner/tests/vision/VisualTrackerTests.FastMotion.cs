// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using System.Drawing;
using System.Drawing.Imaging;
using System.Threading;
using Newtonsoft.Json.Linq;
using NOMAD.MissionPlanner;

internal static partial class VisualTrackerTests
{
    // Cosine sweeps start at rest, then reach peak speed = amplitude * 2pi / period. A fast target must stay
    // verified on its independent truth; a verified aim anywhere else is always a failure.
    // ponytail: two speeds (about 1 and 2 deer lengths per frame); at period 27 (3 lengths) the template keeps ~50%.
    private static void FastMotion()
    {
        bool passed = true;
        foreach (int period in new[] { 80, 40 })
        {
            var deer = SweepDeer(period);
            var tile = SweepTexture(period);
            Console.WriteLine("  Fast sweep period=" + period + ": deer " + deer + "; texture " + tile);
            passed &= deer.Wrong == 0 && tile.Wrong == 0 &&
                deer.Followed >= deer.Frames * .95 && tile.Followed >= tile.Frames * .95;
        }
        Check(passed, "A smoothly accelerating fast target was lost or verified in the wrong place; see report above");
        DeerLeavesFrame();
        CameraTurnStep();
    }

    // A camera turn moves the whole scene, a textured field and the 26 px deer, by 150 px in one frame: far past the
    // deer's gate. The camera shift hint may only re-centre the search, and only when the measured background motion
    // agrees with it. A wrong (sign-inverted) hint must give exactly the no-hint result, also with a copy of the deer
    // where it points, and a hint on a frame without background texture must be ignored.
    private static void CameraTurnStep()
    {
        var none = TurnStep(null, false);
        var right = TurnStep(new PointF(150, 0), false);
        var wrong = TurnStep(new PointF(-150, 0), false);
        var decoyNone = TurnStep(null, true);
        var decoy = TurnStep(new PointF(-150, 0), true);
        Func<Sweep, string> text = x => x.Followed + "/" + x.Frames + " on the deer, wrong=" + x.Wrong +
            ", first verified frame " + x.PeakSpeed + ", " + x.Milliseconds.ToString("F1") + " ms/update";
        Console.WriteLine("  Camera turn step, 12 frames after it: no hint " + text(none) + "; correct hint " +
            text(right) + "; inverted hint " + text(wrong) + "; inverted hint on a copy " + text(decoy) + "; " + right.Trace);
        Check(none.Followed == 0 && none.Wrong == 0, "The control must lose the deer without the camera shift: " + none.Trace);
        Check(right.Wrong == 0 && right.Followed >= 9 && right.PeakSpeed <= 4,
            "The measured camera turn did not keep the deer within three confirmation frames: " + right.Trace);
        Check(wrong.Wrong == 0 && Flags(wrong) == Flags(none), "An inverted camera shift changed the result: " + wrong.Trace);
        Check(decoy.Wrong == 0 && Flags(decoy) == Flags(decoyNone),
            "An inverted camera shift locked onto a copy of the deer: " + decoy.Trace);
        TexturelessShift();
    }

    private static string Flags(Sweep sweep) => sweep.Trace.Split(' ')[0];

    // PeakSpeed reports the first verified frame after the turn (1-based; 0 = never).
    private static Sweep TurnStep(PointF? hint, bool copy)
    {
        var fixture = CpuDeerFixture();
        var selection = (JArray)fixture["selection"];
        string file = (string)((JArray)fixture["frames"])[0]["file"];
        var box = (JArray)((JArray)fixture["frames"])[0]["bounds"];
        var sweep = new Sweep { Trace = "" };
        using (var field = SmallObjectField())
        using (var crop = RenderedAreaImage(file))
        using (var tracker = VisualTrackerFactory.Create(CancellationToken.None))
        {
            Func<int, Bitmap> render = offset =>
            {
                var image = new Bitmap(1920, 1080);
                using (var graphics = Graphics.FromImage(image))
                {
                    graphics.DrawImageUnscaled(field, offset - 200, 0); graphics.DrawImageUnscaled(field, offset + 1720, 0);
                    graphics.DrawImageUnscaled(crop, 880 + offset, 455);
                    if (copy && offset != 0) { graphics.DrawImageUnscaled(crop, 880 - offset, 455); }
                }
                return image;
            };
            using (var first = render(0))
            {
                tracker.Initialize(first, new RectangleF(880 + (float)selection[0], 455 + (float)selection[1],
                    (float)selection[2], (float)selection[3]), CancellationToken.None);
                for (int frame = 1; frame <= 5; frame++)
                { Check(tracker.Update(first, CancellationToken.None).Found == (frame >= 3),
                    "The still deer was not admitted before the camera turn"); }
            }
            var truth = new RectangleF(880 + 150 + (float)box[0], 455 + (float)box[1], (float)box[2], (float)box[3]);
            for (int frame = 1; frame <= 12; frame++)
            using (var image = render(150))
            {
                var clock = Stopwatch.StartNew();
                var result = tracker.Update(image, CancellationToken.None,
                    new VisualFrameContext(frame == 1 ? hint : null));
                if (frame == 1) { sweep.Milliseconds = clock.Elapsed.TotalMilliseconds; }
                if (frame == 1) { sweep.Trace += ((ObjectVisualTracker)tracker).LastObjectDiagnostic + " | "; }
                sweep.Frames++;
                sweep.Trace += result.Found ? "V" : "-";
                if (!result.Found) { continue; }
                if (sweep.PeakSpeed == 0) { sweep.PeakSpeed = frame; }
                if (PointDistance(result.AimPoint.Value, Center(truth)) <= 6) { sweep.Followed++; } else { sweep.Wrong++; }
            }
        }
        sweep.Trace = sweep.Trace.Substring(sweep.Trace.LastIndexOf('|') + 2) + " (" +
            sweep.Trace.Substring(0, Math.Max(0, sweep.Trace.LastIndexOf('|'))) + ")";
        return sweep;
    }

    // A textured target on a plain background jumps 200 px: with the target masked there is no background motion to
    // measure, so even a correct camera shift must give exactly the no-hint result.
    private static void TexturelessShift()
    {
        Func<PointF?, string> run = hint =>
        {
            string trace = "";
            using (var tile = Texture())
            using (var tracker = VisualTrackerFactory.Create(CancellationToken.None))
            {
                Func<int, Bitmap> render = x =>
                {
                    var image = new Bitmap(960, 720, PixelFormat.Format24bppRgb);
                    using (var graphics = Graphics.FromImage(image))
                    { graphics.Clear(Color.FromArgb(40, 40, 40)); graphics.DrawImage(tile, x, 200, 144, 144); }
                    return image;
                };
                using (var first = render(200))
                {
                    tracker.Initialize(first, new RectangleF(200, 200, 144, 144), CancellationToken.None);
                    Check(tracker.Update(first, CancellationToken.None).Found, "Textureless-background target never verified");
                }
                for (int frame = 1; frame <= 6; frame++)
                using (var image = render(400))
                {
                    var result = tracker.Update(image, CancellationToken.None,
                        new VisualFrameContext(frame == 1 ? hint : null));
                    trace += result.Found ? "V" + Math.Round(result.AimPoint.Value.X) : "-";
                    if (frame == 1 && hint.HasValue)
                    { Check(((ObjectVisualTracker)tracker).LastObjectDiagnostic.Contains(" ignored"),
                        "A camera shift without background texture was not ignored: " +
                        ((ObjectVisualTracker)tracker).LastObjectDiagnostic); }
                }
            }
            return trace;
        };
        string none = run(null), hinted = run(new PointF(200, 0));
        Console.WriteLine("  Camera shift without background texture: no hint " + none + "; hint " + hinted);
        Check(none == hinted, "A camera shift without measurable background motion changed the result");
        // Cost of the check on the HD processing image: every update pays the downscale; a hint adds the correlation.
        using (var field = SmallObjectField())
        using (var image = VisualTrackingImage.Color(field, 1280))
        using (var check = new ImageShiftCheck())
        {
            foreach (bool hinted2 in new[] { false, true })
            {
                var times = new System.Collections.Generic.List<double>();
                check.Reset(image);
                for (int index = 0; index < 60; index++)
                {
                    var clock = Stopwatch.StartNew();
                    check.Check(image, new OpenCvSharp.Rect(600, 340, 20, 20), hinted2 ? new PointF(40, 0) : PointF.Empty);
                    times.Add(clock.Elapsed.TotalMilliseconds);
                }
                times.Sort();
                Console.WriteLine("  Camera shift check 1280x720, " + (hinted2 ? "with" : "without") + " a hint: p50 " +
                    times[30].ToString("F2") + " ms, p95 " + times[57].ToString("F2") + " ms");
            }
        }
    }

    // A fast deer accelerates out of the left edge, so its coasting search window then leaves the image entirely.
    // That must report no target, never fail the tracker.
    private static void DeerLeavesFrame()
    {
        var fixture = CpuDeerFixture();
        var selection = (JArray)fixture["selection"];
        string file = (string)((JArray)fixture["frames"])[0]["file"];
        var box = (JArray)((JArray)fixture["frames"])[0]["bounds"];
        using (var tracker = VisualTrackerFactory.Create(CancellationToken.None))
        {
            using (var first = CpuDeerFrame(file))
            {
                tracker.Initialize(first, new RectangleF(880 + (float)selection[0], 455 + (float)selection[1],
                    (float)selection[2], (float)selection[3]), CancellationToken.None);
            }
            bool nearEdge = false;
            for (int frame = 1; frame <= 45; frame++)
            {
                // Three admission frames at rest, then 3 px/frame^2: about 70 px/frame when it reaches the edge.
                int step = Math.Max(0, frame - 3), offset = -3 * step * step / 2;
                using (var image = CpuDeerFrame(file, offset))
                {
                    var result = tracker.Update(image, CancellationToken.None);
                    Check(!result.Found || 880 + offset + (float)box[0] + (float)box[2] > 0,
                        "A deer that left the image was still verified at frame " + frame);
                    nearEdge |= result.Found && result.AimPoint.Value.X < 200;
                }
            }
            Check(nearEdge, "The fast deer was not followed to the image edge, so its search never coasted off-image: " +
                ((ObjectVisualTracker)tracker).LastObjectDiagnostic);
        }
    }

    private struct Sweep
    {
        internal int Frames, Followed, Wrong; internal double Milliseconds, PeakSpeed; internal string Trace;
        public override string ToString() => Followed + "/" + Frames + " followed, wrong=" + Wrong +
            ", peak " + PeakSpeed.ToString("F0") + " px/frame, mean " +
            (Milliseconds / Math.Max(1, Frames)).ToString("F1") + " ms";
    }

    // 26 px rendered deer in HD: the CPU template path.
    private static Sweep SweepDeer(int period)
    {
        var fixture = CpuDeerFixture();
        var selection = (JArray)fixture["selection"];
        string file = (string)((JArray)fixture["frames"])[0]["file"];
        var box = (JArray)((JArray)fixture["frames"])[0]["bounds"];
        return RunSweep(period, 400, offset => CpuDeerFrame(file, offset),
            offset => new RectangleF(880 + offset + (float)selection[0], 455 + (float)selection[1],
                (float)selection[2], (float)selection[3]),
            offset => new RectangleF(880 + offset + (float)box[0], 455 + (float)box[1], (float)box[2], (float)box[3]));
    }

    // 120 px texture in 960x720: the foreground/appearance path.
    private static Sweep SweepTexture(int period)
    {
        using (var tile = Texture())
        {
            Func<int, RectangleF> truth = offset => new RectangleF(420 + offset, 300, 120, 120);
            return RunSweep(period, 250, offset =>
            {
                var image = new Bitmap(960, 720, PixelFormat.Format24bppRgb);
                using (var graphics = Graphics.FromImage(image))
                { graphics.Clear(Color.FromArgb(40, 40, 40)); graphics.DrawImage(tile, truth(offset)); }
                return image;
            }, truth, truth);
        }
    }

    private static Sweep RunSweep(int period, double amplitude, Func<int, Bitmap> render,
        Func<int, RectangleF> selection, Func<int, RectangleF> truth)
    {
        var sweep = new Sweep { PeakSpeed = amplitude * 2 * Math.PI / period };
        Func<int, int> offset = frame => (int)Math.Round(-amplitude * Math.Cos(2 * Math.PI * frame / period));
        using (var tracker = VisualTrackerFactory.Create(CancellationToken.None))
        {
            using (var first = render(offset(0))) { tracker.Initialize(first, selection(offset(0)), CancellationToken.None); }
            // Template admission takes three frames; they fall in the slow start of the sweep.
            for (int frame = 1; frame <= 2 * period; frame++)
            using (var image = render(offset(frame)))
            {
                var clock = Stopwatch.StartNew();
                var result = tracker.Update(image, CancellationToken.None);
                sweep.Milliseconds += clock.Elapsed.TotalMilliseconds;
                if (frame <= 3) { continue; }
                sweep.Frames++;
                if (!result.Found) { continue; }
                var expected = truth(offset(frame));
                if (PointDistance(result.AimPoint.Value, Center(expected)) <= Math.Max(6, expected.Width / 4))
                { sweep.Followed++; }
                else { sweep.Wrong++; }
            }
        }
        return sweep;
    }
}
