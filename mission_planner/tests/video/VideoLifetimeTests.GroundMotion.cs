// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;
using System.Threading;
using NOMAD.MissionPlanner;

internal static partial class VideoLifetimeTests
{
    private static void GroundProjectionGeometry()
    {
        var calibration = new VideoInputProfile { TrackingCalibrated = true, HorizontalFovDeg = 90 };
        var image = new Size(640, 480);
        var epoch = new object();
        var camera = new GroundCameraEstimate(epoch, 45, 179.9999, 200, 100, -45, 0, 0, 1, "test");
        Check(GroundProjection.TryCreateAnchor(calibration, image, new PointF(320, 240), camera, 0, out var anchor),
            "A downward calibrated center ray failed to intersect the HOME-height plane");
        double expectedLatitude = 45 + 100 / 6378137.0 * 180 / Math.PI;
        Check(Math.Abs(anchor.Latitude - expectedLatitude) < 1e-9 &&
            Math.Abs(anchor.Longitude - camera.Longitude) < 1e-9 && anchor.AltitudeMslMeters == 100,
            "Center ray did not hit independently calculated 100 m north / HOME altitude");
        Check(GroundProjection.TryProjectAnchor(calibration, image, anchor, camera, out var pixel) &&
            Distance(pixel, new PointF(320, 240)) < .001, "Stationary anchor projection failed");
        double longitudeShift = 100 / (6378137.0 * Math.Cos(45 * Math.PI / 180)) * 180 / Math.PI;
        var eastCamera = new GroundCameraEstimate(epoch, 45, GeoMath.Wrap(camera.Longitude + longitudeShift),
            200, 100, -45, 0, 0, 2, "test");
        Check(GroundProjection.TryProjectAnchor(calibration, image, anchor, eastCamera, out pixel) &&
            Math.Abs(pixel.X - (320 - 320 / Math.Sqrt(2))) < .01 && Math.Abs(pixel.Y - 240) < .01,
            "Eastward translation across the dateline did not move the anchor left by its independent projection");
        foreach (int sign in new[] { -1, 1 })
        {
            calibration.PitchSign = calibration.YawSign = sign;
            var tilted = new GroundCameraEstimate(epoch, 45, 0, 200, 100, -60, 20, 135, 3, "test");
            var selected = new PointF(430, 290);
            Check(GroundProjection.TryCreateAnchor(calibration, image, selected, tilted, 20, out var tiltedAnchor) &&
                GroundProjection.TryProjectAnchor(calibration, image, tiltedAnchor, tilted, out pixel) &&
                Distance(selected, pixel) < .01, "Rolled, mirrored, offset-plane projection failed");
        }
        calibration.PitchSign = calibration.YawSign = 1;
        var nadir = new GroundCameraEstimate(epoch, 45, 0, 200, 100, -90, 0, 0, 4, "test");
        Check(GroundProjection.TryCreateAnchor(calibration, image, new PointF(320, 240), nadir, 0, out var nadirAnchor) &&
            Math.Abs(nadirAnchor.Latitude - 45) < 1e-9, "Nadir added aircraft pitch or displaced the center ray");
        foreach (double pitch in new[] { -1.0, 0, 45, double.NaN })
        {
            var invalid = new GroundCameraEstimate(epoch, 45, 0, 200, 100, pitch, 0, 0, 5, "test");
            Check(!GroundProjection.TryCreateAnchor(calibration, image, new PointF(320, 240), invalid, 0, out _),
                "Shallow/upward/nonfinite ray was accepted: " + pitch);
        }
        var changed = new GroundCameraEstimate(new object(), 45, 0, 200, 100, -45, 0, 0, 6, "test");
        Check(!GroundProjection.TryProjectAnchor(calibration, image, anchor, changed, out _),
            "A changed home/source epoch reused an old ground anchor");
        var behind = new GroundCameraEstimate(epoch, 45, 179.9999, 200, 100, 45, 0, 180, 7, "test");
        Check(!GroundProjection.TryProjectAnchor(calibration, image, anchor, behind, out _),
            "An anchor behind the camera projected into the image");
        var offscreen = new GroundAreaAnchor(epoch, expectedLatitude, GeoMath.Wrap(camera.Longitude +
            3 * longitudeShift), 100);
        Check(GroundProjection.TryProjectAnchor(calibration, image, offscreen, camera, out pixel) && pixel.X > image.Width,
            "Finite offscreen prediction was discarded");
        var pole = new GroundCameraEstimate(epoch, 89, 0, 200, 100, -45, 0, 0, 8, "test");
        Check(!GroundProjection.TryCreateAnchor(calibration, image, new PointF(320, 240), pole, 0, out _),
            "Near-pole tangent estimate was accepted");
    }

    private static double Distance(PointF first, PointF second) =>
        Math.Sqrt(Math.Pow(first.X - second.X, 2) + Math.Pow(first.Y - second.Y, 2));

    private static void HeadingReportedFrames()
    {
        var position = new MAVLink.mavlink_global_position_int_t
        { lat = 450000000, lon = 100000000, alt = 100000, vx = 2000, vy = 1000, vz = -500 };
        Check(VideoMotionHistory.TryPredictPosition(position, .25, out double latitude, out double longitude,
            out double altitude) && Math.Abs((latitude - 45) * Math.PI / 180 * 6378137 - 5) < 1e-6 &&
            Math.Abs((longitude - 10) * Math.PI / 180 * 6378137 * Math.Cos(Math.PI / 4) - 2.5) < 1e-6 &&
            Math.Abs(altitude - 101.25) < 1e-9, "Zero-delay constant velocity prediction has incorrect units or signs");
        // MP's default 2 Hz position stream leaves samples 0.5-1 s apart; older ones are stale.
        Check(VideoMotionHistory.TryPredictPosition(position, .6, out _, out _, out _),
            "Position prediction refused a sample from MP's default 2 Hz stream");
        Check(!VideoMotionHistory.TryPredictPosition(position, VideoMotionHistory.PositionGapSeconds, out _, out _,
            out _), "Position prediction extrapolated stale velocity");

        var expected = new[] { new PointF(0, -1), new PointF(1, 0), new PointF(0, 1), new PointF(-1, 0) };
        for (int index = 0; index < expected.Length; ++index)
        { Check(Distance(VideoHeadingEstimate.RingPoint(index * 90), expected[index]) < .001, "Heading ring sign error"); }
        foreach (ushort flags in new ushort[] { 0, 2, 16, 32, 48, 64, 80 })
        {
            var report = new MAVLink.mavlink_gimbal_device_attitude_status_t
            { flags = flags, q = new[] { (float)Math.Sqrt(.5), 0, 0, (float)Math.Sqrt(.5) } };
            Check(VideoMotionHistory.TryReportedPose(report, out double pitch, out double roll, out double yaw,
                out bool earth) && Math.Abs(yaw - 90) < .001 && Math.Abs(pitch) < .001 && Math.Abs(roll) < .001 &&
                earth == (flags == 16 || (flags & 64) != 0), "Explicit/legacy reported yaw frame mismatch: " + flags);
        }
        foreach (var invalid in new[]
        {
            new MAVLink.mavlink_gimbal_device_attitude_status_t { flags = 96, q = new float[] { 1, 0, 0, 0 } },
            new MAVLink.mavlink_gimbal_device_attitude_status_t { flags = 1, q = new float[] { 1, 0, 0, 0 } },
            new MAVLink.mavlink_gimbal_device_attitude_status_t { failure_flags = 1, q = new float[] { 1, 0, 0, 0 } },
            new MAVLink.mavlink_gimbal_device_attitude_status_t { q = new float[] { 0, 0, 0, 0 } },
            new MAVLink.mavlink_gimbal_device_attitude_status_t { q = new float[] { float.NaN, 0, 0, 0 } },
        })
        { Check(!VideoMotionHistory.TryReportedPose(invalid, out _, out _, out _, out _), "Invalid mount report accepted"); }

        // Servo mount angles are relative to the body: a neutral (0, 0, 0) camera tilts and turns with the aircraft.
        VideoMotionHistory.Compose(new BodyAttitude(15, 10, 30), 0, 0, 0, out double r, out double p, out double h);
        Check(Math.Abs(r - 15) < .01 && Math.Abs(p - 10) < .01 && Math.Abs(h - 30) < .01,
            "A neutral servo camera must take the aircraft attitude: " + r + ", " + p + ", " + h);
        VideoMotionHistory.Compose(new BodyAttitude(0, 10, 0), 0, -30, 0, out r, out p, out h);
        Check(Math.Abs(p + 20) < .01 && Math.Abs(r) < .01 && Math.Abs(h) < .01,
            "Servo pitch must add to the aircraft pitch: " + p);
        // Camera yawed 90° right on an aircraft rolled 20° right: the camera now looks 20° down.
        VideoMotionHistory.Compose(new BodyAttitude(20, 0, 0), 0, 0, 90, out r, out p, out h);
        Check(Math.Abs(p + 20) < .01 && Math.Abs(h - 90) < .01, "Body roll must tilt a side-looking camera: " + p);
        // Joints nest yaw, roll, pitch: a rolled joint swings the pitched-down camera sideways (Z-Y-X would not).
        VideoMotionHistory.Compose(new BodyAttitude(0, 0, 0), 20, -30, 0, out r, out p, out h);
        Check(Math.Abs(p + 28.025) < .01 && Math.Abs(h + 11.17) < .01,
            "Servo joints must compose yaw, then roll, then pitch: " + p + ", " + h);
    }

    // An ArduPilot servo mount reports its joint demand as a Z-Y-X quaternion (AP_Mount_Servo). Past -90° pitch the
    // Euler extraction gives the same rotation with roll 180°; the composed camera must still look down.
    private static void ServoPoseThroughNadir()
    {
        foreach (var body in new[] { new BodyAttitude(0, 0, 0), new BodyAttitude(4, -3, 25), new BodyAttitude(-5, 6, -40) })
        {
            foreach (double jointPitch in new[] { -89.7, -90.0, -90.3, 90.3 })
            {
                foreach (double jointRoll in new[] { 0.0, 3.0 })
                {
                    // Exactly at ±90° the report cannot tell a roll joint from a yaw joint: roll there is lost.
                    if (Math.Abs(jointPitch) == 90 && jointRoll != 0) { continue; }
                    foreach (double jointYaw in new[] { 0.0, 40.0 })
                    {
                        var report = new MAVLink.mavlink_gimbal_device_attitude_status_t
                        { q = EulerQuaternion(jointRoll, jointPitch, jointYaw) };
                        Check(VideoMotionHistory.TryReportedPose(report, out double pitch, out double roll,
                            out double yaw, out _, true), "Servo report refused at pitch " + jointPitch);
                        VideoMotionHistory.Compose(body, roll, pitch, yaw, out _, out double p, out double h);
                        double cp = Math.Cos(p * Math.PI / 180);
                        var actual = new[] { cp * Math.Cos(h * Math.PI / 180), cp * Math.Sin(h * Math.PI / 180),
                            -Math.Sin(p * Math.PI / 180) };
                        var expected = Apply(Rotation(body.RollDegrees, body.PitchDegrees, body.YawDegrees),
                            Apply(Axis(2, jointYaw), Apply(Axis(0, jointRoll), Apply(Axis(1, jointPitch),
                            new[] { 1.0, 0, 0 }))));
                        double error = Math.Acos(Math.Min(1, actual[0] * expected[0] + actual[1] * expected[1] +
                            actual[2] * expected[2])) * 180 / Math.PI;
                        Check(error < .05, "Servo camera at joints (" + jointRoll + ", " + jointPitch + ", " +
                            jointYaw + ") on body (" + body.RollDegrees + ", " + body.PitchDegrees + ", " +
                            body.YawDegrees + ") composed to pitch " + p.ToString("0.0") + ", heading " +
                            h.ToString("0.0") + ": " + error.ToString("0.0") + "° from the true direction");
                    }
                }
            }
        }
    }

    // ArduPilot Quaternion::from_euler (Z-Y-X), as float like the MAVLink field.
    private static float[] EulerQuaternion(double roll, double pitch, double yaw)
    {
        double r = roll * Math.PI / 360, p = pitch * Math.PI / 360, y = yaw * Math.PI / 360;
        double cr = Math.Cos(r), sr = Math.Sin(r), cp = Math.Cos(p), sp = Math.Sin(p);
        double cy = Math.Cos(y), sy = Math.Sin(y);
        return new[] { (float)(cr * cp * cy + sr * sp * sy), (float)(sr * cp * cy - cr * sp * sy),
            (float)(cr * sp * cy + sr * cp * sy), (float)(cr * cp * sy - sr * sp * cy) };
    }

    // Rotation about one axis (0 x, 1 y, 2 z), right-handed, in degrees.
    private static double[,] Axis(int axis, double degrees)
    {
        double c = Math.Cos(degrees * Math.PI / 180), s = Math.Sin(degrees * Math.PI / 180);
        var m = new double[3, 3];
        int a = (axis + 1) % 3, b = (axis + 2) % 3;
        m[axis, axis] = 1; m[a, a] = c; m[b, b] = c; m[a, b] = -s; m[b, a] = s;
        return m;
    }

    private static double[,] Rotation(double roll, double pitch, double yaw) =>
        Multiply(Axis(2, yaw), Multiply(Axis(1, pitch), Axis(0, roll)));

    private static double[,] Multiply(double[,] a, double[,] b)
    {
        var m = new double[3, 3];
        for (int row = 0; row < 3; row++)
        { for (int column = 0; column < 3; column++) { m[row, column] = Apply(a, new[] { b[0, column], b[1, column], b[2, column] })[row]; } }
        return m;
    }

    private static double[] Apply(double[,] m, double[] v) => new[]
    {
        m[0, 0] * v[0] + m[0, 1] * v[1] + m[0, 2] * v[2], m[1, 0] * v[0] + m[1, 1] * v[1] + m[1, 2] * v[2],
        m[2, 0] * v[0] + m[2, 1] * v[1] + m[2, 2] * v[2],
    };

    // Gimbal limits and rate for motion history tests: a full travel takes 180 / 60 = 3 s.
    private static readonly VideoInputProfile MotionProfile = new VideoInputProfile { TrackingMaxRateDegSec = 60 };

    private static void DemandFollowerTiming()
    {
        var profile = new VideoInputProfile { PitchMinDeg = -90, PitchMaxDeg = 30, YawMinDeg = -160, YawMaxDeg = 160,
            TrackingMaxRateDegSec = 20 };
        long second = Stopwatch.Frequency, t = second;
        var follower = new VideoMotionHistory.DemandFollower(VideoMotionHistory.DemandFollower.ReportGapSeconds);
        Check(follower.Step(t, 0, 0, 0, profile) == t + 16 * second,
            "An unknown gimbal must hold a steady demand only after a full 320-degree travel at 20 deg/s");
        for (int report = 1; report <= 32; report++) { follower.Step(t + report * second / 2, 0, 0, 0, profile); }
        t += 16 * second + second / 2;
        long reached = follower.Step(t, 0, 0, 90, profile);
        Check(Math.Abs(reached - (t + (long)(89.0 / 20 * second))) <= 1,
            "A 90-degree yaw jump must hold only after (90 - 1) / 20 s: " + (reached - t) / (double)second);
        for (int report = 0; report < 10; report++) { t += second / 2; follower.Step(t, 0, 0, 90, profile); }
        t += second / 2;
        Check(follower.Step(t, 0, 0, 91, profile) == t, "A demand step within the tracking rate must hold at once");
        for (int step = 1; step <= 20; step++)
        {
            t += second / 20;
            Check(follower.Step(t, 0, 0, 91 + step, profile) == t, "A ramp at the tracking rate must keep holding");
        }
        t += 2 * second;
        Check(follower.Step(t, 0, 0, 111, profile) == t + 16 * second,
            "After a gap in the demand reports the gimbal position must be unknown again");
        t += 16 * second;
        Check(follower.Step(t, 0, 0, 111, profile) == t + 16 * second,
            "An unknown gimbal must not count unreported time as a steady demand");
    }

    private static void NativeMotionHistory()
    {
        using (var peer = new TrackingPeer())
        using (var history = new VideoMotionHistory(peer.Config))
        {
            peer.ReadClock();
            UseServoGimbal(peer, new VideoInputProfile { Name = "Servo camera", Url = "udp://@:5600",
                TrackingCalibrated = true });
            SentAngles(-45);
            peer.MotionPosition(45, 0, 200, 100); peer.Receive(30);
            history.Capture(Stopwatch.GetTimestamp(), MotionProfile);
            Check(history.Heading == null, "An unsent UI target became a camera pose");
            var command = GimbalController.RequestTrackingTargetAsync(-45, 90, OutputController.Generation,
                GimbalController.ManualRevision, () => true);
            peer.Until(() => command.IsCompleted, "submitted motion estimate");
            Check(command.Result.Submitted && GimbalController.LastSubmittedPose != null,
                "Successful target did not publish submission metadata");
            peer.Pump(20);  // The command needs half of the round trip to the aircraft.
            long firstTicks = Stopwatch.GetTimestamp(); history.Capture(firstTicks, MotionProfile);
            Check(history.Heading != null && Math.Abs(history.Heading.RelativeDegrees + 90) < .01,
                "Camera-right target did not place aircraft marker left");
            Check(!history.TryEstimate(firstTicks, 0, out _), "A newly submitted target was called settled");
            peer.Pump(3100); peer.MotionPosition(45, 0, 200, 100);
            long before = CaptureFirstFrame(peer, history);
            Check(history.TryEstimate(before, 0, out var estimate), "Fresh settled native estimate was unavailable: " +
                history.Snapshot(before, 0).CameraGap);
            var previousSnapshot = history.Snapshot(before, 0);
            Check(previousSnapshot.IsCurrent && previousSnapshot.Camera != null, "A current native snapshot was invalid");
            PositionGapRefused(peer, history);
            var epoch = estimate.Epoch;
            DelayedNativePosition(peer, history);
            peer.StreamAttitude = true;
            peer.MotionPosition(45.0001, 0, 200, 101); peer.Receive();
            history.Capture(Stopwatch.GetTimestamp(), MotionProfile);
            Check(!ReferenceEquals(epoch, history.Epoch) && !previousSnapshot.IsCurrent,
                "HOME height change did not invalidate anchors and published snapshots");
            command = GimbalController.RequestTrackingTargetAsync(-30, -90, OutputController.Generation,
                GimbalController.ManualRevision, () => true);
            peer.Until(() => command.IsCompleted, "changed pose step");
            peer.Pump(20);
            long after = Stopwatch.GetTimestamp(); history.Capture(after, MotionProfile);
            Check(history.Heading != null && Math.Abs(history.Heading.RelativeDegrees - 90) < .01 &&
                !history.TryEstimate(after, 0, out _), "A submitted pose step was blended or called settled");
            peer.MotionPosition(45, 0, 200, 101, fix: 2); peer.Receive();
            after = Stopwatch.GetTimestamp(); history.Capture(after, MotionProfile);
            bool placed = history.TryEstimate(after, 0, out _);
            Check(history.Heading != null && !placed, "GPS loss removed the independent heading or retained a " +
                "ground estimate: heading=" + history.Heading?.RelativeDegrees + " placed=" + placed);
            previousSnapshot = history.Snapshot(after, 0);
            peer.StreamAttitude = false;
            // Heading history needs an attitude under 0.5 s old. One can still arrive after the stream stops.
            peer.Until(() => (DateTime.UtcNow - peer.Latest(MAVLink.MAVLINK_MSG_ID.ATTITUDE).rxtime).TotalSeconds > .55,
                () => "an old attitude", dispatchUi: false);
            history.Capture(Stopwatch.GetTimestamp(), MotionProfile);
            Check(history.Heading == null && !history.TryEstimate(Stopwatch.GetTimestamp(), 0, out _),
                "Stale attitude retained heading or a ground hint");
            GimbalController.InvalidateInput();
            Check(GimbalController.LastSubmittedPose == null, "Input invalidation retained submitted metadata");
            OutputController.Initialize(new NOMADConfig { AircraftName = "Changed motion binding" });
            Check(!previousSnapshot.IsCurrent, "A different output profile retained an old heading snapshot");
        }
    }

    // Tracking moves a servo gimbal without an acknowledgement. On a link with 0.3 s each way, the gimbal gets the
    // command 0.3 s after NOMAD sent it. A frame from before that time has the old pose.
    private static void UnansweredGimbalStepWaitsForTheLink()
    {
        using (var peer = new TrackingPeer { ClockUpMs = 300, ClockDownMs = 300 })
        using (var history = new VideoMotionHistory(peer.Config))
        {
            peer.ReadClock();
            UseServoGimbal(peer, new VideoInputProfile { Name = "Servo camera", Url = "udp://@:5600",
                TrackingCalibrated = true });
            SentAngles(-45);
            peer.MotionPosition(45, 0, 200, 100); peer.Receive(30);
            // Tracking waits for the answer to its first command only.
            long Step(float yaw, bool answered)
            {
                var command = GimbalController.RequestTrackingTargetAsync(-45, yaw, OutputController.Generation,
                    GimbalController.ManualRevision, () => true);
                peer.Until(() => command.IsCompleted, "a gimbal step");
                Check(command.Result.Submitted && command.Result.AcknowledgedTicks.HasValue == answered,
                    "The step to " + yaw + " degrees: " + command.Result.Message);
                long sent = Stopwatch.GetTimestamp();
                for (int frame = 0; frame < 12; frame++)
                { history.Capture(Stopwatch.GetTimestamp(), MotionProfile); peer.Pump(50); }
                return sent;
            }
            Step(0, answered: true);
            long second = Step(90, answered: false);
            double? At(double seconds) =>
                history.Snapshot(second + (long)(seconds * Stopwatch.Frequency), 0).Heading?.RelativeDegrees;
            double? early = At(.2), late = At(.4);
            Check(early.HasValue && Math.Abs(early.Value) < .01, "0.2 s after the step the frame has the marker at " +
                (early?.ToString("0.0") ?? "none") + " degrees, not 0");
            Check(late.HasValue && Math.Abs(late.Value + 90) < .01, "0.4 s after the step the frame has the marker at " +
                (late?.ToString("0.0") ?? "none") + " degrees, not -90");
        }
    }

    // One frame after a pause must have the pose of the packets before it. The clock of the packets has steps of up to
    // 16 ms, and an attitude in the step of the frame counts as later than the frame. The stream would send one there,
    // so it waits, and the frame comes 60 ms after the last attitude.
    private static long CaptureFirstFrame(TrackingPeer peer, VideoMotionHistory history)
    {
        peer.StreamAttitude = false;
        peer.Attitude(0); peer.Receive(60);
        long ticks = Stopwatch.GetTimestamp(); history.Capture(ticks, MotionProfile);
        peer.StreamAttitude = true;
        return ticks;
    }

    // Two positions over 1 s apart do not tell where the aircraft was between them. The attitude stays fresh, and the
    // history keeps both positions (3 s), so only the distance between the positions can refuse this frame.
    private static void PositionGapRefused(TrackingPeer peer, VideoMotionHistory history)
    {
        DateTime first = peer.Latest(MAVLink.MAVLINK_MSG_ID.GLOBAL_POSITION_INT).rxtime;
        while ((DateTime.UtcNow - first).TotalSeconds < 1.4)
        { peer.Pump(50); history.Capture(Stopwatch.GetTimestamp(), MotionProfile); }
        peer.MotionPosition(45.0001, 0, 200, 100);
        long ticks = CaptureFirstFrame(peer, history);
        DateTime second = peer.Latest(MAVLink.MAVLINK_MSG_ID.GLOBAL_POSITION_INT).rxtime;
        double apart = (second - first).TotalMilliseconds;
        int middle = (int)((DateTime.UtcNow - second).TotalMilliseconds + apart / 2);
        string gap = history.Snapshot(ticks, middle).CameraGap;
        Check(apart > 1300 && apart < 2900 && gap == "no recent aircraft position",
            "A frame between two positions " + apart.ToString("F0") + " ms apart got a camera position: gap=" + gap);
        Check(history.TryEstimate(ticks, 0, out _), "The frame after the second position has no camera pose: " +
            history.Snapshot(ticks, 0).CameraGap);
    }

    // A gimbal on NOMAD servo outputs has no feedback: NOMAD's own command is its pose.
    private static void UseServoGimbal(TrackingPeer peer, VideoInputProfile input)
    {
        input.ServoGimbalAxes = new List<ServoGimbalAxis> { PitchServo(), new ServoGimbalAxis { Axis = "Yaw", Channel = 15 } };
        peer.Config.VideoInputs.Add(input); peer.Config.SelectedVideoInputName = input.Name;
        GimbalController.ApplyProfile(peer.Config);
    }

    // A picture between two reports gets a position between them. The truth is the clock of the test aircraft, which wrote the
    // boot times. NOMAD knows this clock only from TIMESYNC, so its times can be wrong by half of the round trip.
    private static void DelayedNativePosition(TrackingPeer peer, VideoMotionHistory history)
    {
        peer.StreamAttitude = false;
        var first = CaptureNativeMotionSample(peer, history, 45);
        peer.Until(() => Stopwatch.GetTimestamp() - Math.Max(first.Position, first.Attitude) > Stopwatch.Frequency / 10,
            "separated native motion samples");
        var second = CaptureNativeMotionSample(peer, history, 45.0001);
        double Milliseconds(long ticks) => ticks * 1000.0 / Stopwatch.Frequency;
        double interval = Milliseconds(second.Position - first.Position);
        long start = Math.Max(first.Position, first.Attitude), end = Math.Min(second.Position, second.Attitude);
        long now = Stopwatch.GetTimestamp();
        Check(AutopilotClock.TryLeft(OutputController.CaptureTarget(peer.Config), now, out long left), "The clock has no answer");
        // The boot times and the delay are whole milliseconds.
        double error = Milliseconds(now - left) + 2;
        string diagnostic = $"interval={interval:F2}ms overlap={Milliseconds(end - start):F2}ms clock error<={error:F2}ms";
        Check(interval < 500 && Milliseconds(second.Attitude - first.Attitude) < 500 && Milliseconds(end - start) > 40 + 2 * error,
            "Native interpolation fixture did not establish bounded overlapping samples: " + diagnostic);
        int delay = (int)Math.Round(Milliseconds(second.Capture - (start + end) / 2));
        double expected = 45 + .0001 * (Milliseconds(second.Capture - first.Position) - delay) / interval;
        bool found = history.TryEstimate(second.Capture, delay, out var estimate);
        Check(found && Math.Abs(estimate.Latitude - expected) <= .0001 * error / interval + 1e-9 &&
            estimate.Latitude > 45 && estimate.Latitude < 45.0001,
            "Delayed ground estimate did not interpolate observed packets: " + diagnostic +
            $" delay={delay}ms found={found} expected={expected:F9} actual={estimate?.Latitude:F9}");
    }

    // When the test aircraft made its new reports, and the time of the picture, in Stopwatch ticks.
    private static (long Position, long Attitude, long Capture) CaptureNativeMotionSample(TrackingPeer peer, VideoMotionHistory history,
        double latitude)
    {
        MAVLink.MAVLinkMessage Attitude() => peer.Latest(MAVLink.MAVLINK_MSG_ID.ATTITUDE);
        MAVLink.MAVLinkMessage Position() => peer.Latest(MAVLink.MAVLINK_MSG_ID.GLOBAL_POSITION_INT);
        var previousAttitude = Attitude(); var previousPosition = Position();
        peer.Attitude(0);
        peer.MotionPosition(latitude, 0, 200, 100);
        peer.Until(() => !ReferenceEquals(previousAttitude, Attitude()) && !ReferenceEquals(previousPosition, Position()),
            "matching new native position and attitude samples");
        long capture = Stopwatch.GetTimestamp();
        history.Capture(capture, MotionProfile);
        return (peer.Ticks(Position().ToStructure<MAVLink.mavlink_global_position_int_t>().time_boot_ms),
            peer.Ticks(Attitude().ToStructure<MAVLink.mavlink_attitude_t>().time_boot_ms), capture);
    }

    // A servo mount of a leaning aircraft: the angle that comes back is the command. ArduPilot takes the lean, turned to the pan
    // servo, from the pitch, and sends the yaw to the pan servo as it is.
    private static void ServoMountGivesItsCommand()
    {
        foreach (var (roll, pitch, yaw) in new[] { (10.0, 0.0, 0.0), (0.0, -10.0, 90.0), (-15.0, 8.0, -40.0) })
        {
            double turn = yaw * Math.PI / 180, tilt = -60 - (pitch * Math.Cos(turn) - roll * Math.Sin(turn));
            double command = VideoMotionHistory.ServoCommandPitch(new BodyAttitude(roll, pitch, 0), tilt, yaw, true);
            Check(Math.Abs(command + 60) < .001, "A command of -60 came back as " + command);
        }
        Check(Math.Abs(VideoMotionHistory.ServoCommandPitch(new BodyAttitude(10, 5, 0), -65, 90, false) + 60) < .001,
            "Without a pan servo, the lean was turned");
        using (var peer = new TrackingPeer())
        using (var history = new VideoMotionHistory(peer.Config))
        {
            foreach (var (name, value) in new[] { ("MNT1_TYPE", 1), ("SERVO9_FUNCTION", 6) })
            { peer.Connection.MAV.param[name] = new MAVLink.MAVLinkParam(name, value, MAVLink.MAV_PARAM_TYPE.INT16, null); }
            GimbalController.ApplyProfile(peer.Config);
            peer.StreamAttitude = false; // Only the attitudes of this test, with the roll.
            var clock = Stopwatch.StartNew();
            while (clock.ElapsedMilliseconds < 3500)
            {
                peer.Attitude(0, rollDegrees: 10); peer.MotionMount(1, pitchDegrees: -60); peer.Receive(30);
                history.Capture(Stopwatch.GetTimestamp(), MotionProfile);
            }
            // The report of the test peer has a yaw of 30 deg.
            Check(Math.Abs(GimbalController.TargetPitchDeg + 65) < .1 && Math.Abs(GimbalController.TargetYawDeg - 30) < .1,
                "A servo mount at 10 deg of roll gave " + GimbalController.TargetPitchDeg + " / " + GimbalController.TargetYawDeg +
                ", not -65 / 30");
            // Look Down on a leaning aircraft: the servo stops at its limit of -80 deg, and the command is still -90 deg.
            peer.Connection.MAV.param["MNT1_PITCH_MIN"] = new MAVLink.MAVLinkParam("MNT1_PITCH_MIN", -80, MAVLink.MAV_PARAM_TYPE.REAL32, null);
            SentAngles(-90); clock.Restart();
            while (clock.ElapsedMilliseconds < 6000)
            {
                peer.Heartbeat(0, false); peer.Attitude(0, rollDegrees: -20); peer.MotionMount(1, pitchDegrees: -80); peer.Receive(30);
                history.Capture(Stopwatch.GetTimestamp(), MotionProfile);
            }
            Check(history.Heading != null, "The aircraft was not heard, so its last reports did not count");
            Check(GimbalController.TargetPitchDeg == -90, "A servo at its limit changed the command of -90 to " +
                GimbalController.TargetPitchDeg);
        }
    }

    // The heading of the aircraft is 0, so the yaw to its nose is the reported yaw.
    private static void MountReportGivesTheGimbalAngles()
    {
        using (var peer = new TrackingPeer())
        using (var history = new VideoMotionHistory(peer.Config))
        {
            peer.Connection.MAV.param["MNT1_TYPE"] = new MAVLink.MAVLinkParam("MNT1_TYPE", 6,
                MAVLink.MAV_PARAM_TYPE.INT8, null);
            GimbalController.ApplyProfile(peer.Config);
            void Reports(int milliseconds, Func<double, double> pitch)
            {
                var clock = Stopwatch.StartNew();
                while (clock.ElapsedMilliseconds < milliseconds)
                {
                    peer.Attitude(0); peer.MotionMount(1, pitchDegrees: pitch(clock.Elapsed.TotalSeconds)); peer.Receive(30);
                    history.Capture(Stopwatch.GetTimestamp(), MotionProfile);
                }
            }
            Reports(2000, seconds => -10 - 10 * seconds);
            Check(float.IsNaN(GimbalController.TargetPitchDeg), "A mount that moves gave the gimbal pitch " +
                GimbalController.TargetPitchDeg);
            Reports(3500, seconds => -20 - 1.5 * seconds);
            Check(float.IsNaN(GimbalController.TargetPitchDeg), "A mount with a slow motor gave the gimbal pitch " +
                GimbalController.TargetPitchDeg);
            Reports(3500, seconds => -45);
            Check(Math.Abs(GimbalController.TargetPitchDeg + 45) < .1 && Math.Abs(GimbalController.TargetYawDeg - 30) < .1,
                "The report of a mount that stands still did not give the gimbal angles: " + GimbalController.TargetPitchDeg +
                " / " + GimbalController.TargetYawDeg);
        }
    }

    // A negative camera delay: the telemetry of the moment of the picture comes after the picture. Heading and position
    // are predicted, and the gimbal pose is the last report.
    private static void PoseAfterThePicture()
    {
        using (var peer = new TrackingPeer())
        using (var history = new VideoMotionHistory(peer.Config))
        {
            peer.ReadClock();
            peer.Connection.MAV.param["MNT1_TYPE"] = new MAVLink.MAVLinkParam("MNT1_TYPE", 6,
                MAVLink.MAV_PARAM_TYPE.INT8, null);
            peer.MotionPosition(45, 0, 200, 100); peer.MotionMount(1); peer.Attitude(1); peer.Receive();
            long ticks = Stopwatch.GetTimestamp(); history.Capture(ticks, MotionProfile);
            var pose = history.Snapshot(ticks, -70);
            Check(pose.Heading != null && pose.Aircraft != null && pose.Body != null && pose.Camera != null,
                "With a camera delay of -70 ms a picture has no pose: " + pose.CameraGap);
            Check(Math.Abs(pose.Camera.PitchDegrees + 45) < .01 && Math.Abs(pose.Aircraft.HeadingDegrees - 57.3) < .1 &&
                pose.Camera.CaptureTicks == ticks + (long)(.07 * Stopwatch.Frequency) && pose.Gimbal != null &&
                !pose.Gimbal.Demand && Math.Abs(pose.Gimbal.Pitch + 45) < .01, "The pose after the picture is wrong");
            Check(history.Snapshot(ticks, -301).Camera == null, "A delay below the limit gave a pose");
        }
        // The mounts that report their target. Their first report is no pose yet: the gimbal can still move to it.
        foreach (int type in new[] { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14 })
        {
            using (var peer = new TrackingPeer())
            using (var history = new VideoMotionHistory(peer.Config))
            {
                peer.ReadClock();
                peer.Connection.MAV.param["MNT1_TYPE"] = new MAVLink.MAVLinkParam("MNT1_TYPE", type,
                    MAVLink.MAV_PARAM_TYPE.INT8, null);
                // One attitude only: a later one from the stream could get a time after the picture.
                peer.StreamAttitude = false;
                peer.MotionPosition(45, 0, 200, 100); peer.MotionMount(1); peer.Attitude(1); peer.Receive();
                // The clock of the reports has steps of up to 16 ms. The picture must come after the report.
                Thread.Sleep(20);
                long ticks = Stopwatch.GetTimestamp(); history.Capture(ticks, MotionProfile);
                var pose = history.Snapshot(ticks, 0);
                bool target = type == 1 || type == 2 || type == 4 || type == 7 || type == 13;
                Check(pose.Gimbal?.Demand == target && (pose.Camera == null) == target, "Mount type " + type +
                    ": reports its target " + pose.Gimbal?.Demand + ", pose " + (pose.Camera != null) + ", " + pose.CameraGap);
            }
        }
    }

    private static void NativeMotionReferences()
    {
        using (var peer = new TrackingPeer())
        using (var history = new VideoMotionHistory(peer.Config))
        {
            peer.ReadClock();
            peer.Connection.MAV.param["MNT1_TYPE"] = new MAVLink.MAVLinkParam("MNT1_TYPE", 0,
                MAVLink.MAV_PARAM_TYPE.INT8, null);
            peer.Connection.MAV.param["MNT2_TYPE"] = new MAVLink.MAVLinkParam("MNT2_TYPE", 1,
                MAVLink.MAV_PARAM_TYPE.INT8, null);
            peer.MotionPosition(45, 0, 200, 100); peer.MotionMount(1); peer.Receive();
            var asking = Stopwatch.StartNew();
            history.Capture(Stopwatch.GetTimestamp(), MotionProfile);
            Check(history.Heading == null, "MNT2-only aircraft accepted a secondary device1 report");
            peer.MotionMount(2); peer.Receive();
            long ticks = Stopwatch.GetTimestamp(); history.Capture(ticks, MotionProfile);
            Check(history.Heading != null && Math.Abs(history.Heading.RelativeDegrees + 30) < .01 &&
                !history.TryEstimate(ticks, 0, out _), "Primary2 report did not supply heading alone");
            object epoch = history.Epoch;
            peer.MotionMount(1); peer.Receive(); history.Capture(Stopwatch.GetTimestamp(), MotionProfile);
            Check(history.Heading == null && ReferenceEquals(epoch, history.Epoch),
                "Secondary report retained heading or changed ground reference");
            peer.MotionMount(2, 202); peer.Receive(); history.Capture(Stopwatch.GetTimestamp(), MotionProfile);
            Check(history.Heading == null, "Wrong aircraft supplied a primary mount heading");
            Check(peer.IntervalRequests.Contains(((int)MAVLink.MAVLINK_MSG_ID.GIMBAL_DEVICE_ATTITUDE_STATUS,
                VideoMotionHistory.GimbalReportMicroseconds)), "NOMAD did not ask for 20 Hz gimbal attitude reports");
            Func<int> reportRequests = () => peer.IntervalRequests.Count(request => request.Message ==
                (int)MAVLink.MAVLINK_MSG_ID.GIMBAL_DEVICE_ATTITUDE_STATUS);
            peer.Attitude(0, boot: 5000); peer.MotionMount(2); peer.Receive();
            using (var other = new VideoMotionHistory(peer.Config))
            {
                // A second video session on the same link must not send its own requests: one each 2 s for both.
                other.Capture(Stopwatch.GetTimestamp(), MotionProfile); peer.Pump(200);
                Check(reportRequests() <= 1 + asking.ElapsedMilliseconds / 2000,
                    "Two video sessions each asked for gimbal attitude reports on one link");
            }
            // The autopilot restarts while no session captures: the next session must ask again.
            peer.Attitude(0, boot: 1); peer.MotionMount(2); peer.Receive();
            using (var later = new VideoMotionHistory(peer.Config))
            {
                int before = reportRequests();
                later.Capture(Stopwatch.GetTimestamp(), MotionProfile); peer.Pump(200);
                Check(reportRequests() > before, "A session after an autopilot restart did not ask for gimbal reports");
            }
            peer.Connection.MAV.getPacketLast((uint)MAVLink.MAVLINK_MSG_ID.HOME_POSITION).rxtime =
                DateTime.UtcNow.AddMinutes(-10);
            peer.Pump(3100); peer.Heartbeat(4);
            peer.MotionPosition(45, 0, 200, 100, sendHome: false); peer.MotionMount(2);
            ticks = CaptureFirstFrame(peer, history);
            // The servo report is a demand seen again after a gap: the gimbal may still be moving to it.
            string gap = history.Snapshot(ticks, 0).CameraGap;
            Check(!history.TryEstimate(ticks, 0, out _) && gap == "the gimbal is still moving to its target" &&
                history.Heading != null && Math.Abs(history.Heading.RelativeDegrees + 30) < .01 &&
                ReferenceEquals(epoch, history.Epoch),
                "A servo demand after a report gap placed the camera, or cached HOME expired: gap=" + gap +
                " heading=" + history.Heading?.RelativeDegrees + " epoch=" + ReferenceEquals(epoch, history.Epoch));
            // A mount without a fresh report has no pose: NOMAD never uses its own command for it.
            var command = GimbalController.RequestTrackingTargetAsync(-45, 0, OutputController.Generation,
                GimbalController.ManualRevision, () => true);
            peer.Until(() => command.IsCompleted, "mount target");
            peer.Connection.MAV.getPacketLast((uint)MAVLink.MAVLINK_MSG_ID.GIMBAL_DEVICE_ATTITUDE_STATUS).rxtime =
                DateTime.UtcNow.AddSeconds(-1);
            ticks = Stopwatch.GetTimestamp(); history.Capture(ticks, MotionProfile);
            gap = history.Snapshot(ticks, 0).CameraGap;
            Check(command.Result.Submitted && !history.TryEstimate(ticks, 0, out _) && history.Heading == null &&
                gap.StartsWith("no gimbal attitude report from the autopilot"),
                "A mount with a stale report used another pose: gap=" + gap);
            // Steady reports for one full travel make the demand a known pose again.
            for (int report = 0; report < 33; report++)
            {
                peer.MotionPosition(45, 0, 200, 100, sendHome: false); peer.MotionMount(2); peer.Receive(100);
                history.Capture(Stopwatch.GetTimestamp(), MotionProfile);
            }
            ticks = Stopwatch.GetTimestamp(); history.Capture(ticks, MotionProfile);
            Check(history.TryEstimate(ticks, 0, out var estimate) && estimate.Source.Contains("report") &&
                ReferenceEquals(epoch, history.Epoch),
                "A steady mount report did not give a pose: " + history.Snapshot(ticks, 0).CameraGap);
            peer.MotionPosition(45, 0, 200, 150, sendHome: false); peer.MotionMount(2); peer.Receive();
            ticks = Stopwatch.GetTimestamp(); history.Capture(ticks, MotionProfile);
            Check(!history.TryEstimate(ticks, 0, out _), "Inconsistent HOME/MSL/relative altitude was accepted");
            peer.MotionPosition(45, 0, 200, 101); peer.MotionMount(2); peer.Receive();
            ticks = Stopwatch.GetTimestamp(); history.Capture(ticks, MotionProfile);
            Check(history.TryEstimate(ticks, 0, out _) && !ReferenceEquals(epoch, history.Epoch),
                "Changed valid HOME did not replace the ground reference");
            peer.StreamAttitude = false;
            peer.Attitude(0, boot: 100); peer.MotionPosition(45, 0, 200, 101); peer.Receive();
            history.Capture(Stopwatch.GetTimestamp(), MotionProfile); epoch = history.Epoch;
            peer.Attitude(0, boot: 1); peer.MotionPosition(45, 0, 200, 101, boot: 1, sendHome: false); peer.Receive();
            ticks = Stopwatch.GetTimestamp(); history.Capture(ticks, MotionProfile);
            Check(!history.TryEstimate(ticks, 0, out _) && !ReferenceEquals(epoch, history.Epoch),
                "Reboot reused old HOME and pre-reboot pose");
        }
    }
}
