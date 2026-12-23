// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Net;
using System.Reflection;
using System.Text;
using System.Threading;
using System.Web.Script.Serialization;
using System.Windows.Forms;
using MissionPlanner;
using NOMAD.MissionPlanner;

namespace NOMAD.Simulation
{
    // Airframe evaluation (tier 1): the aircraft is fixed at the world's airframe pose. NOMAD learns its airframe mask
    // with its own two sweeps: Gazebo turns the aircraft TurnDegrees between them (as the operator would), and back to
    // the start heading after them. Then a validation sweep (and NEUTRAL) records, per displayed frame, NOMAD's camera pose and
    // the mask it would apply. score_airframe.py compares both with the Gazebo oracle (true camera pose and semantic
    // airframe pixels). Nothing here judges quality: it records; the scorer reports.
    internal sealed partial class NativeFixture
    {
        internal const int MaskColumns = 64, MaskRows = 36;
        private static readonly (float Pitch, float Yaw)[] ValidationPoses =
        {
            (-30, 0), (0, 0), (20, 0), (40, 0), (40, 90), (0, 90), (0, -90), (40, -90), (40, 160), (40, -160), (0, 160),
            // Between the sweep's own angles, where the mask was not learned.
            (10, 12), (30, -33), (40, 57), (-20, -80), (30, 100), (40, -124), (20, 148), (-60, 34),
        };
        // Obstacle evaluation (tier 2, world manifest "obstacles"): NOMAD learns the airframe and saves the mask
        // unreviewed, or applies a mask given in airframe-given.json (learned in open air by an earlier run), then
        // holds views toward the labelled trunks and toward open ground (the false-positive control). Each depth scan
        // NOMAD applies is recorded.
        private static readonly (float Pitch, float Yaw)[] ObstaclePoses =
        {
            (-10, 0), (-20, 0), (0, 0), (-10, 90), (-20, 90), (-10, -90), (-20, -90),
        };
        private const double HoldSeconds = 10, LearningDeadlineSeconds = 1500;
        // Tilt evaluation (NOMAD_SIMULATION_AIRFRAME_TILT=1): after learning (or with airframe-given.json), the body
        // tilts in steps at each gimbal pose, as in braking, turns and gusts: pitch (nose down positive) and roll
        // (right side down positive) in degrees and the body rate in deg/s. Each step holds TiltHoldSeconds. Stage
        // "tilt" keeps the profile's camera delay (0: not measured); then NOMAD measures the delay as the operator
        // would (More > Measure delay) and stage "tilt-measured" repeats the steps. A level gimbal in forward flight is
        // the documented case: the nose goes down and the camera tilts up in the body.
        private static readonly (float Pitch, float Yaw)[] TiltPoses = { (0, 0), (20, 0), (30, 90) };
        private static readonly (double Pitch, double Roll, double Rate)[] TiltSteps =
        {
            (15, 0, 10), (0, 0, 10), (20, 0, 30), (0, 0, 30), (-20, 0, 30), (0, 0, 30), (25, 0, 60), (0, 0, 60),
            (30, 0, 120), (0, 0, 120), (0, 20, 30), (0, 0, 30), (0, -20, 60), (0, 0, 60), (0, 25, 120), (0, 0, 120),
            (20, 20, 60), (0, 0, 60),
        };
        private const double TiltHoldSeconds = 2.5, TiltDeadlineSeconds = 600;
        // The aircraft turn between the two learning sweeps (Gazebo yaw, ENU), and how long each turn step may take.
        private const double TurnDegrees = 90, TurnSeconds = 20, SettleSeconds = 3;

        private void CheckAirframe(string run)
        {
            var scene = new JavaScriptSerializer().Deserialize<Dictionary<string, object>>(
                File.ReadAllText(Path.Combine(run, "world-manifest.json")));
            var camera = (Dictionary<string, object>)scene["camera"];
            int hfov = (int)Math.Round(Convert.ToDouble(camera["hfov_radians"]) * 180 / Math.PI);
            bool obstacles = scene.TryGetValue("obstacles", out object plan) && plan != null;
            bool tilt = Environment.GetEnvironmentVariable("NOMAD_SIMULATION_AIRFRAME_TILT") == "1";
            var poses = obstacles ? ObstaclePoses : tilt ? TiltPoses : ValidationPoses;
            StartRenderedMedia(run);
            // NOMAD itself asks the autopilot for 20 Hz gimbal attitude reports; the fixture does not.
            // MP loads the parameter list on connect; this fixture reads only the mount type NOMAD needs for reports.
            var mountType = _connection.GetParamAsync(201, 1, "MNT1_TYPE");
            Require(mountType.Wait(6000) && _connection.MAV.param.ContainsKey("MNT1_TYPE"), "mount_type_unread");
            if (obstacles)
            {
                // Depth scales from the camera height, so NOMAD needs position and GPS, which only MainV2's stream
                // loop requests in a real MP. Then wait for a fresh position before HOME uses it.
                // Also ArduPilot's object database items (ADSB_VEHICLE, OA_DB), proximity faces (DISTANCE_SENSOR) and
                // its own position above the EKF origin (LOCAL_POSITION_NED), which the items are relative to.
                foreach (var stream in new[] { new[] { 33, 100000 }, new[] { 24, 200000 }, new[] { 246, 50000 },
                    new[] { 132, 200000 }, new[] { 32, 100000 } })
                {
                    var request = _connection.doCommandAsync(201, 1, MAVLink.MAV_CMD.SET_MESSAGE_INTERVAL,
                        stream[0], stream[1], 0, 0, 0, 0, 0, true);
                    Require(request.Wait(5000) && request.GetAwaiter().GetResult(), "position_stream_rejected");
                }
                var positionDeadline = _clock.Elapsed.TotalSeconds + 5;
                while (_connection.MAV.cs.lat == 0 && _clock.Elapsed.TotalSeconds < positionDeadline)
                { Thread.Sleep(100); }
                Require(_connection.MAV.cs.lat != 0, "no_position_for_home");
                Thread.Sleep(500);
                // SITL sets HOME where the pinned body boots, so height above home is 0 and depth cannot scale.
                // HOME on the ground below the body gives NOMAD the true height, as after a real takeoff.
                double height = Convert.ToDouble(((System.Collections.IList)
                    ((Dictionary<string, object>)scene["airframe"])["pose"])[2]);
                var state = _connection.MAV.cs;
                var home = _connection.doCommandAsync(201, 1, MAVLink.MAV_CMD.DO_SET_HOME, 0, 0, 0, 0,
                    (float)state.lat, (float)state.lng, (float)(state.altasl - height), true);
                Require(home.Wait(5000) && home.GetAwaiter().GetResult(), "home_on_ground_rejected");
            }
            var profile = new VideoInputProfile { Name = "Owned rendered camera", Url = "udp://127.0.0.1:15600",
                TrackingMode = "Area", TrackingCalibrated = true, HorizontalFovDeg = hfov,
                PitchMinDeg = -85, PitchMaxDeg = 45, YawMinDeg = -160, YawMaxDeg = 160,
                TrackingMaxRateDegSec = 20, DropOldFrames = true, QueueMaxBuffers = 1 };
            ApplyManifestLens(profile, camera);
            int? rectifiedFov = profile.Lens == null ? (int?)null : profile.HorizontalFovDeg;
            var pipeline = new PipelineProbe();
            var json = new JavaScriptSerializer();
            using (var form = new OwnedForm { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
                Location = new Point(-2500, -2500), ClientSize = new Size(900, 700), Text = "NOMAD airframe evaluation" })
            using (var player = new EmbeddedVideoPlayer(profile, true, CancellationToken.None, () => pipeline, _config))
            using (var timer = new System.Windows.Forms.Timer { Interval = 33 })
            using (var bridge = new RtpBridge(IPAddress.Loopback, 15761, 15600))
            using (var records = new StreamWriter(Path.Combine(run, "airframe-frames.jsonl")))
            using (var scans = obstacles ? new StreamWriter(Path.Combine(run, "obstacle-frames.jsonl")) : null)
            using (var autopilot = obstacles ? new StreamWriter(Path.Combine(run, "autopilot-obstacles.jsonl")) : null)
            {
                // What ArduPilot made of NOMAD's points: written with the stage and pose current at the next tick.
                var received = new System.Collections.Concurrent.ConcurrentQueue<object>();
                var vehicleDown = new[] { double.NaN };
                var subscriptions = !obstacles ? new int[0] : new[]
                {
                    _connection.SubscribeToPacketType(MAVLink.MAVLINK_MSG_ID.LOCAL_POSITION_NED, packet =>
                    {
                        vehicleDown[0] = packet.ToStructure<MAVLink.mavlink_local_position_ned_t>().z;
                        return true;
                    }, 201, 1, false),
                    _connection.SubscribeToPacketType(MAVLink.MAVLINK_MSG_ID.ADSB_VEHICLE, packet =>
                    {
                        var item = packet.ToStructure<MAVLink.mavlink_adsb_vehicle_t>();
                        var state = _connection.MAV.cs;
                        received.Enqueue(new { kind = "oa_db", seconds = Math.Round(_clock.Elapsed.TotalSeconds, 3),
                            index = item.ICAO_address, latitude = item.lat / 1e7, longitude = item.lon / 1e7,
                            above_origin_m = item.altitude / 100.0, radius_m = item.squawk / 100.0,
                            callsign = Encoding.ASCII.GetString(item.callsign).TrimEnd((char)0),
                            vehicle = new[] { state.lat, state.lng, state.altasl },
                            vehicle_above_origin_m = Math.Round(-vehicleDown[0], 3) });
                        return true;
                    }, 201, 1, false),
                    _connection.SubscribeToPacketType(MAVLink.MAVLINK_MSG_ID.DISTANCE_SENSOR, packet =>
                    {
                        var face = packet.ToStructure<MAVLink.mavlink_distance_sensor_t>();
                        received.Enqueue(new { kind = "proximity", seconds = Math.Round(_clock.Elapsed.TotalSeconds, 3),
                            orientation = face.orientation, distance_m = face.current_distance / 100.0,
                            max_m = face.max_distance / 100.0 });
                        return true;
                    }, 201, 1, false),
                };
                form.Controls.Add(WpfUi.Host(player));
                string stage = "start";
                double started = _clock.Elapsed.TotalSeconds, stageStarted = started;
                int pose = -1;
                long sequence = 0;
                object depth = null;
                AirframeMask learned = null;
                string givenPath = Path.Combine(run, "airframe-given.json");
                string given = (obstacles || tilt) && File.Exists(givenPath) ? (string)json.Deserialize<Dictionary<string, object>>(
                    File.ReadAllText(givenPath))["mask"] : null;
                Exception failure = null;
                Func<string, object> field = name => typeof(EmbeddedVideoPlayer)
                    .GetField(name, BindingFlags.Instance | BindingFlags.NonPublic).GetValue(player);
                Action<string> next = name => { stage = name; stageStarted = _clock.Elapsed.TotalSeconds; };
                double poseUntil = 0;
                // Heading (ArduPilot, NED) before the turn; when the Gazebo turn was acknowledged, and its true yaw.
                double headingBefore = double.NaN, turnAcknowledged = double.NaN, turnYaw = 0;
                // Tilt evaluation: the current step (-1 while the gimbal moves to its pose), its request number and
                // when it was acknowledged; the camera delay check in progress.
                int tiltStep = -1, tiltRequest = 10;
                double tiltAcknowledged = double.NaN, tiltRequested = 0;
                System.Threading.Tasks.Task<CameraDelay> delayCheck = null;
                // Each pose holds for its travel at the profile's gimbal rate, then for HoldSeconds.
                Action<int> aim = index =>
                {
                    double travel = Math.Max(Math.Abs(poses[index].Pitch - GimbalController.TargetPitchDeg),
                        Math.Abs(poses[index].Yaw - GimbalController.TargetYawDeg));
                    Require(Complete(GimbalController.RequestScreenTargetAsync(poses[index].Pitch, 0,
                        poses[index].Yaw)).Submitted, "validation_pose_not_submitted");
                    pose = index;
                    poseUntil = _clock.Elapsed.TotalSeconds + travel / profile.TrackingMaxRateDegSec + HoldSeconds;
                };
                timer.Tick += (sender, args) =>
                {
                    try
                    {
                        double now = _clock.Elapsed.TotalSeconds, inStage = now - stageStarted;
                        var session = (VideoSession)field("_session");
                        string state = session.State + " " + session.Error + "; reads " + pipeline.Entered + "/" +
                            pipeline.Returned + "; packets " + bridge.Packets;
                        Require(now - started < LearningDeadlineSeconds + (tilt ? TiltDeadlineSeconds : 240),
                            "airframe_deadline_stage_" + stage + ": " + state);
                        Require(sequence != 0 || now - started < 90, "airframe_no_displayed_frame: " + state);
                        Require(bridge.Error == null, "rtp_bridge_failed: " + bridge.Error?.Message);
                        var frame = player.DisplayedVideoFrame;
                        if (frame != null && frame.Sequence != sequence)
                        {
                            sequence = frame.Sequence;
                            records.WriteLine(json.Serialize(Record(frame, stage, pose, profile,
                                stage == "validate" || stage == "neutral" || stage.StartsWith("tilt") ? learned : null,
                                pipeline.CaptureFor(frame.ReceivedTicks), stage.StartsWith("tilt") ? tiltStep : -1,
                                profile.PictureDelayMs)));
                        }
                        while (autopilot != null && received.TryDequeue(out object message))
                        { autopilot.WriteLine(json.Serialize(new { stage, pose, message })); }
                        var latest = (VideoDepthSample)field("_lastDepth");
                        if (scans != null && latest != null && !ReferenceEquals(latest, depth))
                        {
                            depth = latest;
                            scans.WriteLine(json.Serialize(ScanRecord(latest, (DepthObstacleScan)field("_lastScan"),
                                (string)field("_depthRefusal"), (List<float[]>)field("_lastSent"), stage, pose,
                                pipeline.CaptureFor(latest.ReceivedTicks), rectifiedFov)));
                        }
                        if (stage == "start")
                        {
                            if (frame?.Fresh != true || frame.Motion?.Orientation == null || inStage < 3) { return; }
                            // As the operator: learning and the poses start from an angle that NOMAD sent.
                            Require(Complete(GimbalController.RequestScreenTargetAsync(0, 0, 0)).Submitted, "center_not_submitted");
                            // Video stays in-process (PipelineProbe reads and erases the capture stamp); Depth runs in
                            // the real media worker, which the session allows only when it owns an isolated pipeline.
                            session.GetType().GetField("_isolated", BindingFlags.Instance | BindingFlags.NonPublic)
                                .SetValue(session, true);
                            typeof(EmbeddedVideoPlayer).GetMethod("EnableDepth", BindingFlags.Instance |
                                BindingFlags.NonPublic).Invoke(player, new object[] { true });
                            if (given == null) { player.BeginAirframeMarking(); }
                            next("depth");
                        }
                        else if (stage == "depth")
                        {
                            // Learning refuses until Depth runs; give the model time to load on first use.
                            if (inStage < 20) { return; }
                            if (given != null)
                            {
                                player.ApplyAirframe(given);
                                learned = AirframeMask.Decode(given);
                                next(tilt ? "tilt" : "validate"); aim(0);
                                return;
                            }
                            player.ToggleAirframeLearning();
                            Require(field("_learner") != null, "learning_refused: " + Hint(player));
                            next("learn");
                        }
                        else if (stage == "learn" || stage == "learn-turned")
                        {
                            if (field("_learner") == null)
                            {
                                Require(stage == "learn-turned", "learning_stopped_before_turn: " + Hint(player));
                                Require(Hint(player).StartsWith("Sweep finished", StringComparison.Ordinal),
                                    "second_sweep_stopped: " + Hint(player));
                                learned = ((AirframeMask)field("_airframeDraft")).Copy();
                                Require(!learned.IsEmpty, "learned_mask_empty: " + Hint(player));
                                File.WriteAllText(Path.Combine(run, "airframe-learned.json"), json.Serialize(new {
                                    hint = Hint(player), learned.Count, sectors = Enumerable.Range(0,
                                        AirframeMask.Sectors).Select(learned.SectorCount).ToArray(),
                                    mask = learned.Encode(), learn_seconds = now - started }));
                                // An operator would review the mask before Save; the obstacle score uses it as learned.
                                if (obstacles || tilt) { player.ApplyAirframe(player.FinishAirframeMarking()); }
                                // Validation (and the obstacle score) use the start heading of the world manifest.
                                RequestTurn(run, 2, 0);
                                turnAcknowledged = double.NaN;
                                next("return");
                                return;
                            }
                            if (stage == "learn-turned" || !(bool)field("_learnTurnWait")) { return; }
                            headingBefore = _connection.MAV.cs.yaw;
                            RequestTurn(run, 1, TurnDegrees);
                            turnAcknowledged = double.NaN;
                            next("turn");
                        }
                        else if (stage == "turn" || stage == "return")
                        {
                            int turn = stage == "turn" ? 1 : 2;
                            if (double.IsNaN(turnAcknowledged))
                            {
                                Require(inStage < TurnSeconds, "aircraft_turn_not_acknowledged_" + turn);
                                if (!TurnAcknowledged(run, turn, out turnYaw)) { return; }
                                turnAcknowledged = now;
                            }
                            // Gazebo yaw is counterclockwise; the ArduPilot heading is clockwise.
                            double expected = headingBefore - turnYaw;
                            double error = Math.Abs(Math.IEEERemainder(_connection.MAV.cs.yaw - expected, 360));
                            if (error > 3)
                            {
                                Require(now - turnAcknowledged < TurnSeconds, "autopilot_heading_did_not_follow_" +
                                    turn + ": " + _connection.MAV.cs.yaw.ToString("0.0") + " expected " +
                                    expected.ToString("0.0"));
                                return;
                            }
                            if (now - turnAcknowledged < SettleSeconds) { return; }
                            if (stage == "return") { next(tilt ? "tilt" : "validate"); aim(0); return; }
                            player.ToggleAirframeLearning();
                            Require(!(bool)field("_learnTurnWait"), "continue_refused: " + Hint(player));
                            next("learn-turned");
                        }
                        else if (stage == "delay")
                        {
                            if (delayCheck == null)
                            {
                                if (now < poseUntil - HoldSeconds + SettleSeconds) { return; }
                                delayCheck = player.MeasureCameraDelayAsync();
                                return;
                            }
                            if (!delayCheck.IsCompleted) { return; }
                            Require(delayCheck.Status == System.Threading.Tasks.TaskStatus.RanToCompletion &&
                                delayCheck.Result != null, "camera_delay_not_measured: " + Hint(player));
                            profile.SetCameraDelay(delayCheck.Result);
                            player.ApplyCameraDelay(profile);
                            File.WriteAllText(Path.Combine(run, "camera-delay.json"), json.Serialize(new {
                                camera_delay_ms = delayCheck.Result.PoseMs, receiver_latency_ms = profile.LatencyMs }));
                            next("tilt-measured"); aim(0);
                        }
                        else if (stage == "tilt" || stage == "tilt-measured")
                        {
                            if (tiltStep < 0)
                            {
                                if (now < poseUntil - HoldSeconds + SettleSeconds) { return; }
                                tiltStep = 0;
                                RequestTilt(run, ++tiltRequest, TiltSteps[0]);
                                tiltAcknowledged = double.NaN; tiltRequested = now;
                                return;
                            }
                            if (double.IsNaN(tiltAcknowledged))
                            {
                                Require(now - tiltRequested < 30, "tilt_step_not_acknowledged_" + tiltStep);
                                if (TurnAcknowledged(run, tiltRequest, out _)) { tiltAcknowledged = now; }
                                return;
                            }
                            if (now - tiltAcknowledged < TiltHoldSeconds) { return; }
                            if (++tiltStep < TiltSteps.Length)
                            {
                                RequestTilt(run, ++tiltRequest, TiltSteps[tiltStep]);
                                tiltAcknowledged = double.NaN; tiltRequested = now;
                                return;
                            }
                            tiltStep = -1;
                            if (pose + 1 < poses.Length) { aim(pose + 1); return; }
                            if (stage == "tilt") { next("delay"); aim(0); return; }
                            timer.Stop(); form.Close();
                        }
                        else if (stage == "validate")
                        {
                            if (now < poseUntil) { return; }
                            if (pose + 1 < poses.Length) { aim(pose + 1); return; }
                            Require(Complete(GimbalController.SetModeAsync(MountMode.Neutral)).Submitted,
                                "neutral_not_submitted");
                            next("neutral");
                        }
                        // NEUTRAL angles are the autopilot's: allow a full yaw travel before the hold.
                        else if (stage == "neutral" && inStage >= (profile.YawMaxDeg - profile.YawMinDeg) /
                            (double)profile.TrackingMaxRateDegSec + HoldSeconds) { timer.Stop(); form.Close(); }
                    }
                    catch (Exception error) { failure = error; timer.Stop(); form.Close(); }
                };
                form.Shown += (sender, args) => { player.StartStream(); timer.Start(); };
                Application.Run(form);
                foreach (int id in subscriptions) { _connection.UnSubscribeToPacketType(id); }
                if (failure != null) { throw failure; }
            }
            _cases.Add(new { name = "airframe_evaluation", recorded = true });
        }

        // One applied depth scan: its capture (joins the oracle), the refusal or per-cell hits with their horizontal
        // range, the scan's sectors and the remembered level (forward, right) points sent to ArduPilot.
        private static object ScanRecord(VideoDepthSample depth, DepthObstacleScan scan, string refusal, List<float[]> sent,
            string stage, int pose, long? capture, int? rectifiedFov)
        {
            var motion = depth.Motion;
            var camera = motion?.IsCurrent == true ? motion.Camera : null;
            var hits = new StringBuilder();
            var ranges = new List<double>();
            if (scan != null)
            {
                for (int index = 0; index < scan.Hits.Length; index++)
                {
                    hits.Append(scan.Hits[index] ? '1' : '0');
                    if (scan.Hits[index])
                    { ranges.Add(Math.Round(Math.Sqrt(Math.Pow(scan.North[index], 2) + Math.Pow(scan.East[index], 2)), 2)); }
                }
            }
            return new
            {
                stage, pose, capture_sequence = capture, age_seconds = Math.Round(depth.AgeSeconds, 3), refusal,
                columns = MediaWorkerDepth.Columns, rows = MediaWorkerDepth.Rows,
                width = depth.ImageSize.Width, height = depth.ImageSize.Height,
                rectified_hfov_deg = rectifiedFov,
                orientation = camera == null ? null : new[] { camera.PitchDegrees, camera.RollDegrees, camera.HeadingDegrees },
                aircraft_heading = camera == null || motion.Heading == null ? (double?)null :
                    camera.HeadingDegrees + motion.Heading.RelativeDegrees,
                ground_cells = scan?.GroundCells, hits = scan == null ? null : hits.ToString(), ranges,
                // Raw disparity grid, so a scale fit can be checked offline against the oracle.
                grid = depth.Grid.Select(value => Math.Round(value, 5)).ToArray(),
                height_above_ground = camera == null ? (double?)null : camera.AltitudeMslMeters -
                    camera.HomeAltitudeMslMeters - camera.GroundHeightAboveHomeMeters,
                distances_cm = scan?.DistancesCm, sent_points = sent,
            };
        }

        private static void RequestTurn(string run, int sequence, double degrees) =>
            RequestBody(run, sequence, degrees, 0, 0, 20);

        // Tilt steps keep the start heading of the world manifest.
        private static void RequestTilt(string run, int sequence, (double Pitch, double Roll, double Rate) step) =>
            RequestBody(run, sequence, 0, step.Pitch, step.Roll, step.Rate);

        private static void RequestBody(string run, int sequence, double yaw, double pitch, double roll, double rate)
        {
            string path = Path.Combine(run, "airframe-turn.request");
            File.WriteAllText(path + ".tmp", Path.GetFileName(run) + " " + sequence + " " + string.Join(" ",
                new[] { yaw, pitch, roll, rate }.Select(value =>
                    value.ToString(System.Globalization.CultureInfo.InvariantCulture))));
            File.Delete(path);
            File.Move(path + ".tmp", path);
        }

        // True once Gazebo holds the requested turn; yaw is the true body yaw from the start pose (degrees, ENU).
        private static bool TurnAcknowledged(string run, int sequence, out double yaw)
        {
            yaw = 0;
            string path = Path.Combine(run, "airframe-turn-ack.json");
            if (!File.Exists(path)) { return false; }
            string text;
            // Gazebo replaces the file while it may be read (frequent with the tilt steps): read it again next tick.
            try { text = File.ReadAllText(path); }
            catch (IOException) { return false; }
            var ack = new JavaScriptSerializer().Deserialize<Dictionary<string, object>>(text);
            if (Convert.ToInt32(ack["sequence"]) != sequence) { return false; }
            yaw = Convert.ToDouble(ack["yaw_degrees"]);
            return true;
        }

        private static string Hint(EmbeddedVideoPlayer player) => player.VideoControls.AirframeHint.Text;

        // One displayed frame: its capture sequence (joins the oracle), NOMAD's pose and, when given, the mask cells
        // and the depth cells that the mask hides (as Depth applies them).
        private static object Record(VideoFrame frame, string stage, int pose, VideoInputProfile profile,
            AirframeMask mask, long? capture, int step, int cameraDelayMs)
        {
            var motion = frame.Motion;
            var orientation = motion?.Orientation;
            var body = motion?.Body;
            string cells = null, depthCells = null;
            if (mask != null && orientation != null && body != null && !mask.IsEmpty)
            {
                var view = new AirframeView(frame.Image.Size, profile, orientation, body);
                cells = Bits(mask.Cells(MaskColumns, MaskRows, view));
                depthCells = Bits(mask.DepthCells(MediaWorkerDepth.Columns, MediaWorkerDepth.Rows, view));
            }
            return new
            {
                stage, pose, capture_sequence = capture, sequence = frame.Sequence, fresh = frame.Fresh,
                width = frame.Image.Size.Width, height = frame.Image.Size.Height,
                rectified_hfov_deg = profile.Lens == null ? (int?)null : profile.HorizontalFovDeg,
                orientation = orientation == null ? null : new[] { orientation.PitchDegrees, orientation.RollDegrees,
                    orientation.HeadingDegrees },
                source = orientation?.Source, gap = motion?.CameraGap,
                body = body == null ? null : new[] { body.RollDegrees, body.PitchDegrees, body.YawDegrees },
                mask_columns = MaskColumns, mask_rows = MaskRows, mask = cells, step, camera_delay_ms = cameraDelayMs,
                depth_columns = MediaWorkerDepth.Columns, depth_rows = MediaWorkerDepth.Rows, depth_mask = depthCells,
            };
        }

        private static string Bits(bool[] cells)
        {
            var bits = new StringBuilder(cells.Length);
            foreach (bool cell in cells) { bits.Append(cell ? '1' : '0'); }
            return bits.ToString();
        }
    }
}
