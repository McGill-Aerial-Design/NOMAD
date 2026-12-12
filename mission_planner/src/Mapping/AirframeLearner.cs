// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;

namespace NOMAD.MissionPlanner
{
    // Learns the airframe mask from two gimbal sweeps at two aircraft headings. The embedded airframe model marks the
    // aircraft's own pixels in each frame. Each hold of a sweep is decided alone, from its own frames: the lens moves
    // between holds, so a leg shifts a little and their votes do not mix. A direction is airframe when a hold marks it
    // at both headings. A tree or pole near the aircraft can look like a leg, but it is fixed in the world: after the
    // aircraft turns, it shows at another body direction. The result is a proposal: the operator reviews it first.
    internal sealed class AirframeLearner
    {
        // A hold ends after this many frames. A direction needs HitFraction of them.
        internal const int HoldFrames = 6;
        internal const double HitFraction = .7;
        // A view votes in the first pass within SameHeading of the first heading, and in the second pass at Turn or
        // more from it. Views between the two do not vote.
        internal const double SameHeadingDegrees = 20, TurnDegrees = 60;
        // A grid cell is airframe when at least this share of its pixels is.
        internal const float AirframeShare = .1f;

        private readonly AirframeMask[] _headings = { new AirframeMask(), new AirframeMask() };
        private readonly AirframeMask _seen = new AirframeMask();
        private readonly int[] _hits = new int[AirframeMask.Bins], _views = new int[AirframeMask.Bins];
        private int _frames;
        private double? _firstHeading;

        // Holds decided, in both passes.
        internal int Holds { get; private set; }

        // The pass that a view at this aircraft heading votes in: 0 near the first heading, 1 after the turn, -1
        // between. The first heading asked for sets the first pass.
        internal int Pass(double heading)
        {
            if (_firstHeading == null) { _firstHeading = heading; }
            double turn = Math.Abs(GeoMath.Wrap(heading - _firstHeading.Value));
            return turn <= SameHeadingDegrees ? 0 : turn >= TurnDegrees ? 1 : -1;
        }

        internal void BeginHold()
        {
            _frames = 0;
            Array.Clear(_hits, 0, _hits.Length);
            Array.Clear(_views, 0, _views.Length);
        }

        // One frame of a hold: the model's airframe share per grid cell. Each direction in view votes, so the lens can
        // be wide or narrow. The last frame decides the hold.
        internal void Vote(AirframeView view, float[] shares, int columns, int rows, int pass)
        {
            if (pass != 0 && pass != 1) { throw new ArgumentOutOfRangeException(nameof(pass)); }
            _frames++;
            for (int bin = 0; bin < _hits.Length; bin++)
            {
                if (!view.TryPoint(AirframeMask.Direction(bin), out double x, out double y)) { continue; }
                _views[bin]++;
                if (shares[(int)(y * rows) * columns + (int)(x * columns)] >= AirframeShare) { _hits[bin]++; }
            }
            if (_frames < HoldFrames) { return; }
            for (int bin = 0; bin < _hits.Length; bin++)
            {
                if (_views[bin] < HitFraction * _frames) { continue; }
                _seen.Mark(bin, view.Pointing);
                if (_hits[bin] >= HitFraction * _frames) { _headings[pass].Mark(bin, view.Pointing); }
            }
            Holds++;
            BeginHold();
        }

        // Directions marked at one heading.
        internal int Found(int pass) => _headings[pass].Count;

        // The directions marked at both headings. At the image edges, a sector also takes the directions that only the
        // neighbour sectors saw.
        internal AirframeMask Proposal()
        {
            var mask = AirframeMask.Both(_headings[0], _headings[1]);
            mask.FillUnseen(_seen);
            return mask;
        }

        // Sweep tilts stay this far from straight down or up: there yaw only turns the image and the pose is singular.
        internal const double MaxSweepTiltDegrees = 85;
        // Largest step between sweep tilts. The lens is off the gimbal pitch axis, so a near part (the fuselage a few
        // centimetres away) shows at another body direction at each tilt. In Gazebo (lens 2 cm off the axis) a camera
        // about 20 degrees from the nearest hold left 28 of about 80 airframe depth cells visible; 5 degrees left
        // none. In flight the nose goes down and a horizon-locked camera tilts up in the body, between the holds.
        // debt: one mask for all tilts of a yaw sector, holds 15 degrees apart; revisit when a learned mask leaves
        // airframe cells visible between holds; then add tilt sectors to the mask.
        internal const double MaxTiltStepDegrees = 15;

        // Sweep targets (pitch up positive, yaw from the nose) for this lens. Steps are at most two thirds of the
        // field of view, so each direction is in view of a hold, and tilt steps are at most MaxTiltStepDegrees. The
        // yaws include the centre of each mask sector: each yaw fills other pointing sectors, also at the steepest
        // tilt. One tilt at a time, back and forth. The tilts start at the one nearest level and go out to one limit,
        // then to the other limit.
        internal static List<(float Pitch, float Yaw)> SweepTargets(VideoInputProfile camera, Size image)
        {
            var stops = Stops(Math.Max(-MaxSweepTiltDegrees, Math.Min(0, camera.PitchMinDeg)),
                Math.Min(MaxSweepTiltDegrees, Math.Max(0, camera.PitchMaxDeg)),
                Math.Min(MaxTiltStepDegrees, AirframeView.VerticalFovDegrees(image, camera) * 2 / 3));
            var down = stops.Where(tilt => tilt <= 0).OrderByDescending(tilt => tilt);
            var up = stops.Where(tilt => tilt > 0).OrderBy(tilt => tilt);
            bool downFirst = stops.OrderBy(Math.Abs).First() <= 0;
            var tilts = (downFirst ? down.Concat(up) : up.Concat(down)).ToList();
            var yaws = YawStops(camera.YawMinDeg, camera.YawMaxDeg, camera.HorizontalFovDeg * 2 / 3.0);
            var targets = new List<(float, float)>();
            foreach (float tilt in tilts)
            {
                foreach (float yaw in yaws) { targets.Add((tilt, yaw)); }
                yaws.Reverse();
            }
            return targets;
        }

        // Even steps from minimum to maximum, none larger than step.
        private static List<float> Stops(double minimum, double maximum, double step)
        {
            var stops = new List<float> { (float)minimum };
            int count = (int)Math.Ceiling((maximum - minimum) / step);
            for (int index = 1; index <= count; index++)
            { stops.Add((float)(minimum + (maximum - minimum) * index / count)); }
            return stops;
        }

        // Both travel ends, and between them each sector centre (and more for a narrow lens). A stop within EdgeDegrees
        // of an end is left out: the end serves it.
        private static List<float> YawStops(double minimum, double maximum, double step)
        {
            double even = AirframeMask.SectorDegrees / Math.Ceiling(AirframeMask.SectorDegrees / step);
            var stops = new List<float> { (float)minimum };
            for (double index = Math.Ceiling((minimum + AirframeMask.EdgeDegrees) / even);
                index * even <= maximum - AirframeMask.EdgeDegrees; index++) { stops.Add((float)(index * even)); }
            if (maximum > minimum) { stops.Add((float)maximum); }
            return stops;
        }
    }
}
