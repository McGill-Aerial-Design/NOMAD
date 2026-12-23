// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Drawing.Imaging;
using System.Globalization;
using System.Linq;
using System.Runtime.InteropServices;

namespace NOMAD.MissionPlanner
{
    // The calculations of the camera delay check, without the gimbal and the clock. In each step, the gimbal tilts and
    // the check finds the moment half way of the movement twice: in the gimbal reports and in the pictures. The command
    // link and the mount are in neither moment, so the difference is the pose delay. Half way needs no threshold, so a
    // slow start of the gimbal adds no error. Without a report of the real angle, the check takes the first changed
    // picture less the moment when the demand arrived; the start of the gimbal is then an error: up to 0.1 s for a fast
    // gimbal and 0.2 s for one with 20 deg/s.
    internal sealed class CameraDelayProbe
    {
        internal const int Columns = 16, Rows = 12, Steps = 8;
        internal const float StepDegrees = 10;
        internal const string Moving = "the scene is not still";
        internal const string NoReport = "the autopilot sent no gimbal attitude report";
        internal const string NoChange = "no scene change within 3 s; check that the gimbal moves this camera";
        private const string LowContrast = "the scene has too little contrast. Choose a brighter scene with more detail";
        private const string Unclear = "the picture does not show clearly when the gimbal is half way. Choose a scene " +
            "with more detail, or a higher gimbal speed";
        private const int Points = 8, StillPictures = 5, StepsEachWay = 3;
        private const double StillSeconds = .5, SteadyDegrees = .3, MaximumReportGapSeconds = .15;
        private const double MaximumAcknowledgeSeconds = 1.5, MaximumSpreadSeconds = .1;
        private const float MinimumThreshold = 1.5f, MaximumNoise = 8f / 3;
        // With less contrast than this, simulated checks gave errors of up to 0.15 s; with more, below 0.06 s.
        private const float MinimumContrast = 3.5f;

        // A still scene before or after a step: its mean picture, and the difference that is more than its noise.
        internal sealed class Scene
        {
            internal float[] Picture { get; }
            internal float Threshold { get; }
            internal Scene(float[] picture, float threshold) { Picture = picture; Threshold = threshold; }
            internal bool Shows(Scene other) => Difference(Picture, other.Picture) <= Threshold;
        }

        private readonly bool _acknowledged;
        private readonly List<(long Ticks, float[] Picture)> _pictures = new List<(long, float[])>();
        private readonly List<GimbalReport> _reports = new List<GimbalReport>();
        // Steps up and steps down apart: a scene is not the same above and below the middle of the step, and that error
        // has the other sign on the way back.
        private readonly List<double>[] _pose = { new List<double>(), new List<double>() };
        private readonly List<double> _command = new List<double>(), _travel = new List<double>();
        private int _steps;
        private bool _demand;
        private double _widestGap;

        // acknowledged: a gimbal on NOMAD servo outputs. It sends no report, but its commands are acknowledged.
        internal CameraDelayProbe(bool acknowledged) { _acknowledged = acknowledged; }

        internal bool HasReport => _acknowledged || _reports.Count > 0;

        internal void Add(long receivedTicks, float[] picture, GimbalReport report)
        {
            _pictures.Add((receivedTicks, picture));
            if (report != null && (_reports.Count == 0 || report.Ticks > _reports[_reports.Count - 1].Ticks))
            { _reports.Add(report); }
        }

        // The scene of the last 0.5 s, all of it after the given time; null while it moves. before: the scene before the
        // step, whose noise is the limit.
        internal Scene Still(long afterTicks, Scene before = null)
        {
            if (_pictures.Count == 0) { return null; }
            long start = _pictures[_pictures.Count - 1].Ticks - Ticks(StillSeconds);
            if (start < afterTicks || _pictures[0].Ticks > start) { return null; }
            var recent = _pictures.Where(item => item.Ticks >= start).ToArray();
            if (recent.Length < StillPictures) { return null; }
            var angles = _reports.Where(item => item.Ticks >= start).Select(item => item.Pitch).ToArray();
            if (angles.Length > 0 && angles.Max() - angles.Min() > SteadyDegrees) { return null; }
            var mean = new float[Columns * Rows];
            foreach (var item in recent)
            { for (int index = 0; index < mean.Length; index++) { mean[index] += item.Picture[index] / recent.Length; } }
            float noise = recent.Max(item => Difference(item.Picture, mean));
            return noise >= (before?.Threshold ?? MaximumNoise) ? null :
                new Scene(mean, Math.Max(MinimumThreshold, 3 * noise));
        }

        // Receipt of the first picture after the command that differs from the scene before it.
        internal long? FirstChange(Scene before, long sentTicks)
        {
            int index = _pictures.FindIndex(item => item.Ticks > sentTicks &&
                Difference(item.Picture, before.Picture) > before.Threshold);
            return index < 0 ? (long?)null : _pictures[index].Ticks;
        }

        // Adds one finished step. Returns why the check must stop, or null.
        internal string Step(Scene before, Scene after, long sentTicks, long? acknowledgedTicks)
        {
            if (Difference(before.Picture, after.Picture) < MinimumContrast * before.Threshold) { return LowContrast; }
            long changed = FirstChange(before, sentTicks).Value;
            _command.Add(Seconds(changed - sentTicks));
            var steps = _pose[_steps++ % 2];
            string problem = _acknowledged ? AcknowledgedStep(steps, sentTicks, acknowledgedTicks, changed) :
                ReportedStep(steps, before, after, sentTicks, changed);
            // The still pictures at the end are also the start of the next step.
            long old = _pictures[_pictures.Count - 1].Ticks - 2 * Ticks(StillSeconds);
            _pictures.RemoveAll(item => item.Ticks < old);
            return problem;
        }

        // Mission Planner sends a command again after 2 s, so a late acknowledgement does not tell when it arrived.
        private static string AcknowledgedStep(List<double> steps, long sentTicks, long? acknowledgedTicks,
            long changedTicks)
        {
            if (acknowledgedTicks.HasValue && Seconds(acknowledgedTicks.Value - sentTicks) <= MaximumAcknowledgeSeconds)
            { steps.Add(Seconds(changedTicks - acknowledgedTicks.Value)); }
            return null;
        }

        private string ReportedStep(List<double> steps, Scene before, Scene after, long sentTicks, long changedTicks)
        {
            int first = _reports.FindLastIndex(item => item.Ticks <= sentTicks);
            if (first < 0) { return NoReport; }
            double from = _reports[first].Pitch, to = _reports[_reports.Count - 1].Pitch, middle = (from + to) / 2;
            if (Math.Abs(to - from) < StepDegrees / 2)
            { return "the gimbal attitude report did not follow the command"; }
            int half = _reports.FindIndex(first + 1, item => (item.Pitch - middle) * (to - from) >= 0);
            var late = _reports[half]; var early = _reports[half - 1];
            double gap = Seconds(late.Ticks - early.Ticks);
            _widestGap = Math.Max(_widestGap, gap);
            if (gap > MaximumReportGapSeconds) { return null; }
            // A mount that reports its target jumps to it. Its report says nothing about the movement.
            if (late.Demand || !_reports.Skip(first).Any(item => Math.Abs(item.Pitch - middle) < .4 * Math.Abs(to - from)))
            { _demand = true; steps.Add(Seconds(changedTicks - late.Ticks)); return null; }
            double? picture = PictureHalfWay(before, after, changedTicks);
            if (picture == null) { return Moving; }
            double report = Crossing(early.Ticks, late.Ticks, middle - early.Pitch, late.Pitch - middle);
            steps.Add((picture.Value - report) / Stopwatch.Frequency);
            int nine = _reports.FindIndex(half, item => (item.Pitch - from) / (to - from) >= .9);
            int one = _reports.FindLastIndex(half, item => (item.Pitch - from) / (to - from) <= .1);
            _travel.Add(Seconds(_reports[nine].Ticks - _reports[one].Ticks));
            return null;
        }

        // The moment when the picture is as far from the scene before the step as from the scene after it. When there is
        // more than one, the middle of the first and the last: on the way back, these are the same two angles.
        private double? PictureHalfWay(Scene before, Scene after, long changedTicks)
        {
            float[] start = EqualContrast(before.Picture), end = EqualContrast(after.Picture);
            var balance = _pictures.Select(item => { var picture = EqualContrast(item.Picture);
                return (double)(Difference(picture, start) - Difference(picture, end)); }).ToArray();
            int changed = _pictures.FindIndex(item => item.Ticks == changedTicks);
            int first = Array.FindIndex(balance, changed, value => value >= 0);
            int last = Array.FindLastIndex(balance, value => value < 0) + 1;
            if (first < 1 || balance[first - 1] >= 0 || last < first || last == balance.Length) { return null; }
            double Moment(int index) => Crossing(_pictures[index - 1].Ticks, _pictures[index].Ticks,
                -balance[index - 1], balance[index]);
            return (Moment(first) + Moment(last)) / 2;
        }

        // The exposure control of the camera scales the picture during the step.
        private static float[] EqualContrast(float[] picture)
        {
            float size = Math.Max(1e-6f, picture.Average(value => Math.Abs(value)));
            return picture.Select(value => value / size).ToArray();
        }

        private static double Crossing(long early, long late, double toMiddle, double fromMiddle) =>
            early + (late - early) * (toMiddle + fromMiddle == 0 ? 0 : toMiddle / (toMiddle + fromMiddle));

        // The result of all steps. Returns why there is none, or null.
        internal string Result(out CameraDelay delay)
        {
            delay = null;
            if (_pose.Any(steps => steps.Count < StepsEachWay))
            {
                return _acknowledged ? "the aircraft acknowledged the gimbal commands too late" :
                    "the gimbal attitude reports are too far apart: " + Milliseconds(_widestGap) + " ms, " +
                    Rate().ToString("0.0", CultureInfo.InvariantCulture) + " per second. The limit is " +
                    Milliseconds(MaximumReportGapSeconds) + " ms. Use a better link";
            }
            foreach (var steps in _pose)
            {
                if (Quantile(steps, .75) - Quantile(steps, .25) > MaximumSpreadSeconds)
                {
                    return "the steps do not agree (" + Milliseconds(steps.Min()) + " to " + Milliseconds(steps.Max()) +
                        " ms). Use a scene with more detail, or a better link";
                }
            }
            double up = Quantile(_pose[0], .5), down = Quantile(_pose[1], .5);
            // The scene can move the middle by less than half of the travel, and with the other sign on the way back.
            if (_travel.Count > 0 && Math.Abs(up - down) > Quantile(_travel, .5) / 2 + .1) { return Unclear; }
            int pose = (int)Math.Round((up + down) / 2 * 1000);
            if (pose < VideoInputProfile.MinimumPoseDelayMs || pose > VideoInputProfile.MaximumPoseDelayMs)
            {
                return "the delay is " + pose + " ms, and NOMAD uses " + VideoInputProfile.MinimumPoseDelayMs + " to " +
                    VideoInputProfile.MaximumPoseDelayMs + " ms. Use a smaller jitter buffer or a faster link";
            }
            delay = new CameraDelay(pose, (int)Math.Round(Quantile(_command, .5) * 1000),
                _acknowledged || _demand);
            return null;
        }

        private double Rate() => _reports.Count < 2 ? 0 :
            (_reports.Count - 1) / Seconds(_reports[_reports.Count - 1].Ticks - _reports[0].Ticks);

        private static double Quantile(IEnumerable<double> values, double part)
        {
            var ordered = values.OrderBy(value => value).ToArray();
            double place = part * (ordered.Length - 1);
            int low = (int)place, high = Math.Min(low + 1, ordered.Length - 1);
            return ordered[low] + (ordered[high] - ordered[low]) * (place - low);
        }

        private static string Milliseconds(double seconds) =>
            (seconds * 1000).ToString("0", CultureInfo.InvariantCulture);
        private static long Ticks(double seconds) => (long)(seconds * Stopwatch.Frequency);
        private static double Seconds(long ticks) => ticks / (double)Stopwatch.Frequency;

        // The brightness of each area, less the mean of the picture.
        internal static float[] Sample(Bitmap image)
        {
            var areas = new float[Columns * Rows];
            var line = new byte[image.Width * 4];
            var bits = image.LockBits(new Rectangle(Point.Empty, image.Size), ImageLockMode.ReadOnly,
                PixelFormat.Format32bppArgb);
            try
            {
                for (int y = 0; y < Rows * Points; y++)
                {
                    int row = (int)((y + .5) * image.Height / (Rows * Points));
                    Marshal.Copy(bits.Scan0 + row * bits.Stride, line, 0, line.Length);
                    for (int x = 0; x < Columns * Points; x++)
                    {
                        int pixel = (int)((x + .5) * image.Width / (Columns * Points)) * 4;
                        float brightness = .114f * line[pixel] + .587f * line[pixel + 1] + .299f * line[pixel + 2];
                        areas[y / Points * Columns + x / Points] += brightness / (Points * Points);
                    }
                }
            }
            finally { image.UnlockBits(bits); }
            float mean = areas.Average();
            for (int index = 0; index < areas.Length; index++) { areas[index] -= mean; }
            return areas;
        }

        internal static float Difference(float[] left, float[] right)
        {
            float total = 0;
            for (int index = 0; index < left.Length; index++) { total += Math.Abs(left[index] - right[index]); }
            return total / left.Length;
        }

        // Tilt toward the middle of the calibrated range so the step never hits a limit.
        internal static float StepTarget(float pitch, int minimum, int maximum) =>
            pitch + StepDegrees <= maximum ? pitch + StepDegrees : Math.Max(minimum, pitch - StepDegrees);
    }
}
