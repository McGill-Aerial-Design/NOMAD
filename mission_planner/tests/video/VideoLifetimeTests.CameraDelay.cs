// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Linq;
using System.Reflection;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;
using Newtonsoft.Json.Linq;
using NOMAD.MissionPlanner;

internal static partial class VideoLifetimeTests
{
    // An aircraft with a camera on its gimbal: a native mount without acknowledgements, or a servo gimbal with them.
    // The gimbal starts to move MountLagMs after the command and moves with 40 deg/s. The picture shows its angle DelayMs
    // later, and the report of the mount tells it ReportDelayMs later.
    private const string SecondStep = "step 2 of 8";

    private sealed class DelayScene : IDisposable
    {
        internal readonly TrackingPeer Peer = new TrackingPeer();
        internal readonly NotificationService Service = new NotificationService();
        internal readonly EmbeddedVideoPlayer Player;
        internal readonly int DelayMs, ReportDelayMs, MountLagMs;
        internal volatile bool Reporting = true;
        private readonly bool _servo;
        internal volatile bool Filming = true;
        // While it runs, the picture moves slowly, by 0.8 deg/s. That is only a little in each half second.
        internal volatile Stopwatch Drift;
        internal volatile int DegreesPerSecond = 40;
        // The angle of the mount before the first command.
        internal volatile int StartPitch;
        private readonly List<FakeVideoPipeline> _pipelines = new List<FakeVideoPipeline>();
        private readonly VideoInputProfile _input;
        private readonly List<EmbeddedVideoPlayer> _others = new List<EmbeddedVideoPlayer>();
        private readonly List<Notification> _notes = new List<Notification>();
        private readonly NotificationService _previousService = NotificationService.Shared;
        // Each gimbal command on the link: the aircraft it is for, and its pitch (no pitch: only the mount mode).
        private readonly List<(int System, double? Pitch, long Ticks)> _commands =
            new List<(int System, double? Pitch, long Ticks)>();
        private readonly Thread _camera;
        private readonly Form _form;
        private readonly NOMADMainScreen _screen;
        private FlightCommand _flight;
        private volatile bool _stopping;
        // Null, or the link on which a test can make a write fail.
        internal readonly FaultLink Link;
        private const string Address = "rtsp://video.invalid/delay-";
        private static int _scenes;

        // Null, or the receivers that a scene did not close. Players of one address share a receiver, so an open one can
        // stop the video of a later case. The case that left it open must fail.
        internal static string OpenReceiver()
        {
            object Shared(string field) => typeof(SharedVideoCapture).GetField(field, BindingFlags.Static |
                BindingFlags.NonPublic).GetValue(null);
            object gate = Shared("Gate");
            var captures = (System.Collections.IDictionary)Shared("Captures");
            string Open()
            {
                lock (gate)
                {
                    return captures.Keys.Cast<string>().FirstOrDefault(key =>
                        key.IndexOf(Address, StringComparison.OrdinalIgnoreCase) >= 0 && !_reported.Contains(key));
                }
            }
            if (SpinWait.SpinUntil(() => Open() == null, 5000)) { return null; }
            string left = Open();
            if (left != null) { _reported.Add(left); }
            return left;
        }

        private static readonly HashSet<string> _reported = new HashSet<string>();

        // screen: the player is on the Video page of the real NOMAD screen.
        internal DelayScene(int delayMs, bool servo = false, bool screen = false, bool faults = false,
            int reportDelayMs = 0, int mountLagMs = 0)
        {
            if (faults)
            {
                Link = new FaultLink(Peer.Connection.BaseStream);
                // The property closes the stream that it replaces.
                SetField(Peer.Connection, "_baseStream", Link.GetTransparentProxy());
                OutputController.RefreshConnection();
            }
            DelayMs = delayMs; ReportDelayMs = reportDelayMs; MountLagMs = mountLagMs; _servo = servo;
            NotificationService.Shared = Service;
            // A mount with its own attitude report.
            if (!servo)
            {
                Peer.Connection.MAV.param["MNT1_TYPE"] = new MAVLink.MAVLinkParam("MNT1_TYPE", 6,
                    MAVLink.MAV_PARAM_TYPE.INT8, null);
            }
            Service.NotificationAdded += (sender, args) => { lock (_notes) { _notes.Add(args.Notification); } };
            var input = _input = new VideoInputProfile { Name = "Delayed camera", TrackingCalibrated = true,
                Url = Address + ++_scenes };
            if (servo) { input.ServoGimbalAxes = new List<ServoGimbalAxis> { PitchServo() }; }
            Peer.Config.VideoInputs.Add(input); Peer.Config.SelectedVideoInputName = input.Name;
            GimbalController.ApplyProfile(Peer.Config); SentAngles(0);
            Peer.Observer = Record;
            _form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
                Location = new Point(-2000, -2000), Size = new Size(1000, 700) };
            if (screen)
            {
                var pipeline = new FakeVideoPipeline(); _pipelines.Add(pipeline);
                _screen = new NOMADMainScreen(Peer.Config) { Dock = DockStyle.Fill };
                var view = new NOMADVideoView(Peer.Config, CancellationToken.None, () => pipeline);
                SetField(_screen, "_videoView", view);
                _form.Controls.Add(_screen); _form.Show(); ShowPage("Video");
                Player = GetField<VideoInputPlayer>(view, "_videoHost").Player;
                // The real tracker starts the media worker, and the end of the scene would wait for that.
                SetField(GetField<VideoSession>(Player, "_session"), "_createTracker",
                    new Func<CancellationToken, VisualTrackingMode, IVisualTracker>((token, mode) => new FakeVisualTracker()));
                Player.StartStream(); Wait(pipeline.ReadEntered, "the camera of the Video page");
            }
            else
            {
                var pipeline = new FakeVideoPipeline(); _pipelines.Add(pipeline);
                _form.Show(); Player = Window(() => pipeline); Wait(pipeline.ReadEntered, "the delayed camera");
            }
            // Longer than the delay of each test camera. One case uses the time of the product.
            SetField(Player, "_earlierPictureSeconds", .6);
            _camera = new Thread(Film) { IsBackground = true };
            _camera.Start();
            Run(() => Player.DisplayedVideoFrame?.Fresh == true, "a picture of the delayed camera");
            // NOMAD asks one time each second for the clock, so an answer can come 1 s after the scene of before. The
            // product waits 3 s for a still picture before it needs the clock, and the wait above is shorter.
            var aircraft = OutputController.CaptureTarget(Peer.Config);
            Run(() => AutopilotClock.TryLeft(aircraft, Stopwatch.GetTimestamp(), out _), "the clock of the aircraft");
        }

        private EmbeddedVideoPlayer Window(Func<IVideoPipeline> createPipeline)
        {
            var player = new EmbeddedVideoPlayer(_input, true, CancellationToken.None, createPipeline, Peer.Config,
                createTracker: (token, mode) => new FakeVisualTracker());
            var host = WpfUi.Host(player); host.Dock = DockStyle.Top; host.Height = 300;
            _form.Controls.Add(host);
            player.StartStream();
            return player;
        }

        // A second video window with the same camera and aircraft. It has the same address, so it uses the receiver of the
        // first window and opens none.
        internal EmbeddedVideoPlayer SecondWindow()
        {
            var player = Window(() => throw new InvalidOperationException("The second window opened a receiver."));
            _others.Add(player);
            var session = GetField<VideoSession>(player, "_session");
            Run(() => player.DisplayedVideoFrame?.Fresh == true && session.TrackerReady, "a picture and a tracker in the " +
                "second window");
            return player;
        }

        // The page of the check itself tracks a target in the middle of the picture, and no gimbal command is on its way.
        internal void Track()
        {
            var session = GetField<VideoSession>(Player, "_session");
            Run(() => session.TrackerReady, "the tracker");
            Check(Player.SelectRegion(new RectangleF(40, 30, 20, 20)), "The selection was refused: " + Player.TrackingStatus);
            Run(() => Player.RegionReady, "a verified target");
            Check(Player.StartTracking(), "Tracking was refused: " + ArmingState(Player, Peer));
            RunFor(200); GimbalReady(Peer);
            Check(Player.IsTracking, "Tracking ended before the check: " + Player.TrackingStatus);
        }

        internal (int System, double? Pitch, long Ticks)[] Commands
        { get { lock (_commands) { return _commands.ToArray(); } } }
        // Null before the first command, and after one that has only a mode.
        internal double? LastPitch => Commands.LastOrDefault().Pitch;

        internal string Seen => string.Join("; ", Commands.Select(item => item.System + ": " +
            (item.Pitch?.ToString("0.0") ?? "mode"))) + ". Status: " + Player.TrackingStatus + ". Notifications: " +
            string.Join(" | ", Notes.Select(item => item.Title + ". " + item.Message));

        // Each notice of the two checks, also when a newer one took its place in the list.
        internal Notification[] Notes { get { lock (_notes) { return _notes.Where(item =>
            item.Title.StartsWith("Camera delay check", StringComparison.Ordinal) ||
            item.Title.StartsWith("Airframe sweep", StringComparison.Ordinal)).ToArray(); } } }

        internal void HideWindow() => _form.Hide();
        // The way of the sidebar buttons.
        internal void ShowPage(string name) => typeof(NOMADMainScreen).GetMethod("ShowView", BindingFlags.Instance |
            BindingFlags.NonPublic).Invoke(_screen, new object[] { name });

        internal void StartFlightCommand()
        {
            _flight = new FlightCommand(OutputController.CaptureTarget(Peer.Config), "fly to here", "Stopped: ", .5,
                new LatestSender(), ticks => { }, () => { });
            string refusal = _flight.Start();
            Check(refusal == null && FlightCommand.Commanding, "The flight command did not start: " + refusal);
        }

        internal void EndFlightCommand()
        {
            _flight.End("The test ended the flight");
            Check(SpinWait.SpinUntil(() => !FlightCommand.Commanding, 5000), "The test flight command did not end");
        }

        private void Record(MAVLink.MAVLinkMessage packet, long ticks)
        {
            (int System, double? Pitch)? command = null;
            if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.MOUNT_CONTROL)
            {
                var target = packet.ToStructure<MAVLink.mavlink_mount_control_t>();
                command = (target.target_system, target.input_a / 100.0);
            }
            else if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.COMMAND_LONG)
            {
                var value = packet.ToStructure<MAVLink.mavlink_command_long_t>();
                if (value.command == (ushort)MAVLink.MAV_CMD.DO_MOUNT_CONTROL)
                { command = (value.target_system, value.param1); }
                else if (value.command == (ushort)MAVLink.MAV_CMD.DO_MOUNT_CONFIGURE)
                { command = (value.target_system, null); }
                else if (value.command == (ushort)MAVLink.MAV_CMD.DO_SET_SERVO &&
                    PitchServo().TryAngle((int)value.param2, out float angle))
                { command = (value.target_system, Math.Round(angle)); }
            }
            if (command.HasValue)
            { lock (_commands) { _commands.Add((command.Value.System, command.Value.Pitch, ticks)); } }
        }

        private double Angle(long ticks)
        {
            double angle = StartPitch, target = StartPitch;
            long moving = 0;
            foreach (var item in Commands.Where(command => command.Pitch.HasValue && command.System == 201))
            {
                long start = item.Ticks + MountLagMs * Stopwatch.Frequency / 1000;
                if (start > ticks) { break; }
                angle = Moved(angle, target, start - moving); target = item.Pitch.Value; moving = start;
            }
            return Moved(angle, target, ticks - moving);
        }

        private double Moved(double angle, double target, long ticks) => angle + Math.Sign(target - angle) *
            Math.Min(Math.Abs(target - angle), (double)DegreesPerSecond * ticks / Stopwatch.Frequency);

        private void Film()
        {
            long reported = 0;
            while (!_stopping)
            {
                long now = Stopwatch.GetTimestamp();
                if (!_servo && Reporting && (now - reported) / (double)Stopwatch.Frequency > .05)
                {
                    reported = now;
                    Peer.MotionMount(1, yawDegrees: 0, pitchDegrees: Angle(now - ReportDelayMs * Stopwatch.Frequency / 1000));
                }
                double pitch = Angle(now - DelayMs * Stopwatch.Frequency / 1000) + .8 * (Drift?.Elapsed.TotalSeconds ?? 0);
                // One waiting picture at most: a queue would add its own delay.
                FakeVideoPipeline[] pipelines;
                lock (_pipelines) { pipelines = _pipelines.ToArray(); }
                foreach (var pipeline in pipelines)
                { if (Filming && pipeline.Frames.Count == 0) { pipeline.Frames.Add(StripedImage(pitch)); } }
                Thread.Sleep(10);
            }
        }

        // Slanted stripes that move up and down with the gimbal.
        private static Bitmap StripedImage(double pitch)
        {
            const int width = 100, height = 80;
            var pixels = new int[width * height];
            for (int index = 0; index < pixels.Length; index++)
            {
                int light = (int)(128 + 90 * Math.Sin(index / width / 10.0 + index % width / 15.0 + pitch / 6));
                pixels[index] = Color.FromArgb(light, light, light).ToArgb();
            }
            var image = new Bitmap(width, height);
            var bits = image.LockBits(new Rectangle(0, 0, width, height), System.Drawing.Imaging.ImageLockMode.WriteOnly,
                System.Drawing.Imaging.PixelFormat.Format32bppArgb);
            System.Runtime.InteropServices.Marshal.Copy(pixels, 0, bits.Scan0, pixels.Length);
            image.UnlockBits(bits);
            return image;
        }

        // Runs the player and the user interface until the condition holds.
        internal void Run(Func<bool> until, string name, int seconds = 30)
        {
            var clock = Stopwatch.StartNew();
            while (!until() && clock.Elapsed < TimeSpan.FromSeconds(seconds))
            { Tick(Player); foreach (var player in _others) { Tick(player); } Peer.Pump(5); }
            Check(until(), "Timed out: " + name + ". " + Seen);
        }

        // The mount reports that it stands at the last command. Before that, NOMAD correctly starts no new check.
        internal void AtCommand()
        {
            var seen = typeof(GimbalController).GetField("_seen", BindingFlags.Static | BindingFlags.NonPublic);
            Run(() => seen.GetValue(null) is ValueTuple<float, float?> report &&
                Math.Abs(report.Item1 - GimbalController.TargetPitchDeg) < 1 &&
                GimbalController.TryWrittenTarget(out _, out _, out _, out _), "the mount at its last command");
        }

        internal void RunFor(int milliseconds)
        {
            var clock = Stopwatch.StartNew();
            Run(() => clock.ElapsedMilliseconds >= milliseconds, "a pause");
        }

        public void Dispose()
        {
            _stopping = true;
            NotificationService.Shared = _previousService; Service.Dispose();
            if (_flight != null) { EndFlightCommand(); }
            Check(_camera.Join(2000), "The test camera did not stop");
            foreach (var player in _others) { player.Dispose(); }
            Player.Dispose(); _screen?.Dispose(); _form.Dispose();
            Peer.Dispose();
        }
    }

    // A change from outside stops the check. It says why one time, and the gimbal gets no more commands of the check.
    private static void CameraDelayCheckStopsFor(string change, string reason, bool servo = false)
    {
        using (var scene = new DelayScene(100, servo, screen: change == "page"))
        {
            var check = scene.Player.MeasureCameraDelayAsync();
            scene.Run(() => scene.Player.TrackingStatus.Contains(SecondStep), "the second trial");
            Check(scene.LastPitch == 10, "The first trial did not move the gimbal. " + scene.Seen);
            int before = scene.Commands.Length;
            switch (change)
            {
                case "aircraft": scene.Peer.Connection.sysidcurrent = 202; break;
                case "gimbal profile": GimbalController.ApplyProfile(scene.Peer.Config); break;
                case "stick": GimbalController.ApplyStick(0, 1, 60, .1f, true); break;
                case "mouse": GimbalController.NudgeScreenTarget(0, 1, 6); break;
                case "look down": _ = GimbalController.LookDownAsync(); break;
                case "Neutral": GimbalController.SetMode(MountMode.Neutral); break;
                case "Retract": GimbalController.SetMode(MountMode.Retract); break;
                case "tracking": GimbalController.ClaimTracking(); break;
                case "payload": GimbalController.NotifyServoInput(scene.Peer.Config, PitchServo().Channel, 1600); break;
                case "flight": scene.StartFlightCommand(); break;
                case "page": scene.ShowPage("Controls"); break;
                case "window": scene.HideWindow(); break;
            }
            // The angle that the operator commands with this change.
            double? own = change == "stick" || change == "mouse" ? 16 : change == "look down" ? -90 : (double?)null;
            bool mode = change == "Neutral" || change == "Retract", manual = own.HasValue || mode;
            scene.Run(() => check.IsCompleted, "the end of the check after a change: " + change);
            scene.RunFor(500);
            var sent = scene.Commands.Skip(before).Where(item => item.Pitch.HasValue || !manual).ToArray();
            Check(own.HasValue ? sent.Length == 1 && sent[0].Pitch == own && sent[0].System == 201 : sent.Length == 0,
                "The check sent gimbal commands after a change from outside (" + change + "): " + scene.Seen);
            Check(check.Result == null, "A stopped check gave a delay: " + check.Result?.PoseMs);
            Check(scene.Player.TrackingStatus == "Camera delay check stopped: " + reason,
                "The status does not say why the check stopped: " + scene.Player.TrackingStatus);
            Check(scene.Notes.Length == 1 && scene.Notes[0].Title == "Camera delay check stopped: " + reason &&
                scene.Notes[0].Message.EndsWith("so the gimbal did not go back.", StringComparison.Ordinal),
                "One notification must say why the check stopped and that the gimbal did not go back: " + scene.Seen);
            if (mode)
            {
                Check(scene.Commands.Length == before + 1 && !scene.LastPitch.HasValue,
                    "Only the " + change + " click may go out: " + scene.Seen);
                var again = scene.Player.MeasureCameraDelayAsync(); scene.RunFor(1500);
                Check(again.IsCompleted && again.Result == null && scene.Commands.Length == before + 1 &&
                    scene.Player.TrackingStatus == "Camera delay not measured: " + GimbalController.UnknownAngle,
                    "A check started from an angle that nobody knows: " + scene.Seen);
            }
            if (change != "aircraft") { return; }
            // Mission Planner can report the same change again after the check stopped.
            typeof(EmbeddedVideoPlayer).GetMethod("OnAircraftChanged", BindingFlags.Instance | BindingFlags.NonPublic)
                .Invoke(scene.Player, null);
            Check(scene.Player.TrackingStatus == "Camera delay check stopped: " + reason,
                "A second report of the change took the place of the reason: " + scene.Player.TrackingStatus);
        }
    }

    // A reason that came and ended while the check waited for an acknowledgement still counts.
    private static void CameraDelayCheckRemembers(string change, string reason)
    {
        using (var scene = new DelayScene(100, servo: true, screen: change == "page"))
        using (var ack = new ManualResetEventSlim())
        {
            scene.Peer.HeldServoAck = ack;
            var check = scene.Player.MeasureCameraDelayAsync();
            try
            {
                scene.Run(() => scene.Commands.Length == 1, "the first command, without its acknowledgement");
                if (change == "page") { scene.ShowPage("Controls"); scene.ShowPage("Video"); }
                else { scene.StartFlightCommand(); scene.EndFlightCommand(); }
                Check(!check.IsCompleted, "The change was not during the wait. " + scene.Seen);
            }
            finally { scene.Peer.HeldServoAck = null; ack.Set(); }
            scene.Run(() => check.IsCompleted, "the end of the check after a short change: " + change);
            scene.RunFor(500);
            Check(check.Result == null && scene.Commands.Length == 1,
                "The check went on after a short change (" + change + "): " + scene.Seen);
            Check(scene.Notes.Length == 1 && scene.Notes[0].Title == "Camera delay check stopped: " + reason,
                "One notification must give the reason that ended: " + scene.Seen);
        }
    }

    // A check without a change from outside: its value, its steps, and no other command. The gimbal starts late, and that
    // is not in the pose delay, which can be negative when the telemetry is slower than the picture.
    private static void CompleteCameraDelayCheck(int picture, int report)
    {
        using (var scene = new DelayScene(picture, reportDelayMs: report, mountLagMs: 200))
        {
            var check = scene.Player.MeasureCameraDelayAsync();
            scene.Run(() => check.IsCompleted, "the complete check"); scene.RunFor(500);
            Check(check.Result != null, "The check gave no value. " + scene.Seen);
            // A busy computer shows a picture some milliseconds late.
            Check(Math.Abs(check.Result.PoseMs - (picture - report)) <= 60 && !check.Result.LessExact, "The picture is " +
                (picture - report) + " ms later than the report, but the pose delay is " + check.Result.PoseMs + " ms. " +
                scene.Seen);
            Check(scene.Player.TrackingStatus == "Camera delay measured: " + check.Result.PoseMs + " ms. Before: not measured",
                "The status does not show the new and the saved value: " + scene.Player.TrackingStatus);
            Check(check.Result.CommandToPictureMs >= picture + 200, "The time from the command to the picture leaves out " +
                "the late start of the gimbal: " + check.Result.CommandToPictureMs);
            Check(string.Join(",", scene.Commands.Where(item => item.Pitch.HasValue).Select(item => item.Pitch)) ==
                "10,0,10,0,10,0,10,0" && scene.Notes.Length == 0, "The check sent other commands or a warning: " + scene.Seen);
        }
    }

    // A servo gimbal of NOMAD: the acknowledgement is 300 ms after the command, and the picture shows the movement before
    // it. The pictures during the wait count, and the delay starts at the acknowledgement.
    private static void CameraDelayCheckOfAServoGimbal()
    {
        using (var scene = new DelayScene(200, servo: true))
        {
            scene.Peer.ServoAckDelayMs = 300;
            var check = scene.Player.MeasureCameraDelayAsync();
            scene.Run(() => check.IsCompleted, "the complete check of a servo gimbal");
            Check(check.Result != null && check.Result.LessExact && check.Result.PoseMs >= -140 && check.Result.PoseMs <= 0,
                "The pose delay of a servo gimbal must be about -80 ms: " + check.Result?.PoseMs + ". " + scene.Seen);
            Check(scene.Player.TrackingStatus == "Camera delay measured: about " + check.Result.PoseMs +
                " ms, probably less. Before: not measured", "The status does not say that the value can be too long: " +
                scene.Player.TrackingStatus);
            Check(check.Result.CommandToPictureMs >= 200 && check.Result.CommandToPictureMs < 300,
                "The check waited for the acknowledgement before it looked at the pictures: " +
                check.Result.CommandToPictureMs);
        }
    }

    // The profile fields of a measurement: who uses which value, and when the operator must measure again.
    private static void CameraDelayInTheProfile()
    {
        VideoInputProfile Profile() => new VideoInputProfile { Name = "Camera", Url = "rtsp://video.invalid/live" };
        VideoInputProfile Reload(VideoInputProfile from)
        {
            var text = JObject.FromObject(from);
            NOMADConfig.ValidateInputDocument(new JObject { ["VideoInputs"] = new JArray(text) });
            var loaded = text.ToObject<VideoInputProfile>(); loaded.Validate();
            return loaded;
        }
        var old = Profile(); old.CameraDelayEstimateMs = 180;
        Check(old.PictureDelayMs == 180 && old.SteeringDelayMs == 280 && old.CameraDelayProblem.StartsWith(
            "An older NOMAD version", StringComparison.Ordinal), "The use of an old value changed, or it needs no " +
            "measurement: " + old.PictureDelayMs + ", " + old.SteeringDelayMs + ", " + old.CameraDelayProblem);
        Check(!JObject.FromObject(old).Properties().Any(field => field.Name == "PoseDelayMs" ||
            field.Name == "PoseDelayLessExact" || field.Name == "CommandToPictureMs" || field.Name == "DelayBufferMs" ||
            field.Name == "PoseDelayByAutopilotClock"),
            "An older NOMAD version cannot read a profile without a new measurement");
        Check(Profile().CameraDelayProblem == "The camera delay is not measured." &&
            Profile().CameraDelayText == "not measured", "A profile without a measurement does not say so");
        var measured = Profile(); measured.CameraDelayEstimateMs = 180;
        measured.SetCameraDelay(new CameraDelay(-70, 350, false));
        var loaded2 = Reload(measured);
        Check(loaded2.PictureDelayMs == -70 && loaded2.SteeringDelayMs == 350 && loaded2.CameraDelayProblem == null &&
            loaded2.SameCameraDelay(measured), "A measured delay was not saved: " + JObject.FromObject(loaded2));
        var arrival = Reload(measured); arrival.PoseDelayByAutopilotClock = null; arrival = Reload(arrival);
        Check(arrival.PictureDelayMs == -70 && !arrival.SameCameraDelay(measured) && arrival.CameraDelayProblem?.StartsWith(
            "An older NOMAD version", StringComparison.Ordinal) == true, "A delay against the arrival of the reports needs " +
            "no new measurement: " + arrival.CameraDelayProblem);
        measured.LatencyMs = 300;
        Check(measured.PictureDelayMs == -70 && measured.SteeringDelayMs == 550 && measured.CameraDelayProblem.StartsWith(
            "The jitter buffer changed", StringComparison.Ordinal), "A larger jitter buffer must slow the servo tracking " +
            "and ask for a measurement: " + measured.SteeringDelayMs + ", " + measured.CameraDelayProblem);
        measured.LatencyMs = 100;
        var moved = Profile(); moved.Url = "rtsp://other.invalid/live"; moved.KeepCameraDelay(measured);
        Check(moved.PictureDelayMs == -70 && moved.CameraDelayProblem.StartsWith("The video source changed",
            StringComparison.Ordinal) && Reload(moved).CameraDelayProblem == moved.CameraDelayProblem,
            "Another video source needs a new measurement: " + moved.CameraDelayProblem);
        var renamed = Profile(); renamed.Name = "Other name"; renamed.KeepCameraDelay(measured);
        Check(renamed.CameraDelayProblem == null, "Another name asks for a measurement: " + renamed.CameraDelayProblem);
        // Only RTSP has the jitter buffer.
        var direct = Profile(); direct.Url = "udp://@:5600"; direct.SetCameraDelay(new CameraDelay(50, 200, true));
        direct.LatencyMs = 900;
        Check(direct.CameraDelayProblem == null && direct.SteeringDelayMs == 200 &&
            direct.CameraDelayText == "about 50 ms, probably less (no gimbal angle report)", "UDP video has no jitter buffer: " +
            direct.CameraDelayText + ", " + direct.CameraDelayProblem);
    }

    // The delay of the saved profile goes to each open window of the camera, not only to the one that measured it.
    private static void MeasuredDelayReachesEachWindow()
    {
        var config = VideoConfig();
        using (var host = new VideoInputPlayer(config, true, CancellationToken.None, () => new FakeVideoPipeline(), null, null))
        {
            config.SelectedVideoInput.SetCameraDelay(new CameraDelay(120, 400, false));
            host.RefreshInput();
            Check(GetField<VideoInputProfile>(host.Player, "_input").PictureDelayMs == 120 &&
                GetField<VideoInputProfile>(GetField<VideoSession>(host.Player, "_session"), "_trackingProfile")
                .PictureDelayMs == 120, "An open window continues with the old camera delay");
        }
    }

    // A value from a gimbal without an angle report can be too long, so only the operator can save it.
    private static void UncertainDelayNeedsTheOperator()
    {
        foreach (var (exact, yes) in new[] { (false, false), (false, true), (true, false) })
        {
            var config = VideoConfig(); config.SelectedVideoInput.SetCameraDelay(new CameraDelay(80, 200, false));
            string asked = null;
            int saves = 0;
            using (var host = new VideoInputPlayer(config, true, CancellationToken.None, () => new FakeVideoPipeline(), null,
                (owner, name, change) => { saves++; change(owner.SelectedVideoInput); return Task.FromResult(true); },
                confirmDelay: text => { asked = text; return yes; }))
            {
                WaitUi((Task)typeof(VideoInputPlayer).GetMethod("SaveCameraDelayAsync", Private).Invoke(host,
                    new object[] { config.SelectedVideoInput, new CameraDelay(180, 400, !exact) }), "the save of the delay");
                bool saved = exact || yes;
                Check((asked == null) == exact && saves == (saved ? 1 : 0) &&
                    config.SelectedVideoInput.PictureDelayMs == (saved ? 180 : 80), "Exact value: " + exact + ", answer yes: " +
                    yes + ", but " + saves + " saves of " + config.SelectedVideoInput.CameraDelayText + ". Question: " + asked);
                if (exact) { continue; }
                Check(asked.StartsWith("The camera delay is about 180 ms, probably less. Saved now: 80 ms.", StringComparison.Ordinal) &&
                    asked.Contains("the error is 1 m at 10 m/s"), "The question does not tell the effect: " + asked);
                if (!yes)
                {
                    Check(host.Player.TrackingStatus ==
                        "Camera delay not saved: about 180 ms, probably less. Saved now: 80 ms",
                        "The status does not say that the old value stays: " + host.Player.TrackingStatus);
                }
            }
        }
    }

    // Without a gimbal report, NOMAD cannot know when the gimbal moved, so it does not move it.
    private static void CameraDelayCheckNeedsAReport()
    {
        using (var scene = new DelayScene(100))
        {
            scene.Reporting = false; scene.RunFor(700);
            var check = scene.Player.MeasureCameraDelayAsync();
            scene.Run(() => check.IsCompleted, "the check without a gimbal report"); scene.RunFor(200);
            Check(check.Result == null && scene.Commands.Length == 0 && scene.Player.TrackingStatus ==
                "Camera delay check stopped: the autopilot sent no gimbal attitude report", "The check moved a gimbal " +
                "without a report, or did not say why it stopped: " + scene.Seen);
        }
    }

    private static void OperatorStopsTheCameraDelayCheck()
    {
        using (var scene = new DelayScene(100))
        {
            var check = scene.Player.MeasureCameraDelayAsync();
            scene.Run(() => scene.Player.TrackingStatus.Contains(SecondStep), "the second trial");
            scene.Player.StopCameraDelayCheck();
            scene.Run(() => check.IsCompleted, "the end of the check"); scene.RunFor(300);
            Check(check.Result == null && scene.Commands.Last().Pitch == 0 && scene.Notes.Length == 0 &&
                scene.Player.TrackingStatus == "Camera delay check stopped: you stopped it",
                "The stop of the operator did not put the gimbal back: " + scene.Seen);
        }
    }

    // The operator moves the gimbal and starts the check before the picture of that movement arrives.
    private static void EarlierMovementDoesNotCount()
    {
        using (var scene = new DelayScene(1500))
        {
            SetField(scene.Player, "_earlierPictureSeconds", 3.0);
            var click = GimbalController.RequestScreenTargetAsync(10, 0, 0);
            scene.Run(() => click.IsCompleted, "the movement before the check");
            Check(scene.LastPitch == 10, "The gimbal did not move before the check: " + scene.Seen);
            int before = scene.Commands.Length;
            var clock = Stopwatch.StartNew();
            // NOMAD refuses a check until the report of the gimbal shows the last command. The picture is much later.
            scene.Run(() => GimbalController.TryWrittenTarget(out _, out _, out _, out _), "the gimbal at its last command");
            Check(clock.ElapsedMilliseconds < 1500, "The gimbal needed " + clock.ElapsedMilliseconds + " ms, so its picture is not late");
            var check = scene.Player.MeasureCameraDelayAsync();
            scene.Run(() => check.IsCompleted || scene.Commands.Length > before, "the first step after a movement");
            // The picture of the movement ends after 1750 ms, and then it must be still for 3 s.
            Check(!check.IsCompleted && clock.ElapsedMilliseconds >= 4500, "The first step started " +
                clock.ElapsedMilliseconds + " ms after an earlier movement. " + scene.Seen);
            scene.Player.StopCameraDelayCheck();
            scene.Run(() => check.IsCompleted, "the end of the check");
        }
    }

    // A gimbal that still moves slowly changes each picture only a little. The first step waits for its end.
    private static void SlowMovementIsNotStill()
    {
        using (var scene = new DelayScene(200))
        {
            SetField(scene.Player, "_earlierPictureSeconds", 1.5);
            scene.Drift = Stopwatch.StartNew(); scene.RunFor(300);
            int before = scene.Commands.Length;
            var check = scene.Player.MeasureCameraDelayAsync();
            scene.RunFor(4000);
            Check(scene.Commands.Length == before && !check.IsCompleted, "A slow movement counted as a still picture: " +
                scene.Seen);
            scene.Drift = null;
            SetField(scene.Player, "_earlierPictureSeconds", .6);
            scene.Run(() => check.IsCompleted, "the check after a slow movement", 60);
            Check(check.Result != null && Math.Abs(check.Result.PoseMs - 200) <= 60, "The delay is " +
                check.Result?.PoseMs + " ms, not 200 ms. " + scene.Seen);
        }
    }

    // Each movement takes 1.25 s, and the picture is 0.5 s late. A step that starts during the movement before it would
    // take the rest of that movement for its own.
    private static void SlowGimbalEndsEachMovement()
    {
        using (var scene = new DelayScene(500))
        {
            scene.DegreesPerSecond = 8;
            var check = scene.Player.MeasureCameraDelayAsync();
            scene.Run(() => check.IsCompleted, "the check of a slow gimbal", 60);
            Check(check.Result != null && Math.Abs(check.Result.PoseMs - 500) <= 60, "The delay is " +
                check.Result?.PoseMs + " ms, not 500 ms. " + scene.Seen);
        }
    }

    // The operator starts the check while this page tracks: tracking ends, and the check does not take its own start for a
    // change from outside.
    private static void CameraDelayCheckStartsDuringTracking()
    {
        using (var scene = new DelayScene(100))
        {
            scene.Track();
            double start = GimbalController.TargetPitchDeg;
            var check = scene.Player.MeasureCameraDelayAsync();
            Check(!check.IsCompleted && !scene.Player.IsTracking, "The check did not take the gimbal: " + scene.Seen);
            scene.Run(() => check.IsCompleted, "the check after tracking");
            Check(check.Result != null && !scene.Player.IsTracking && scene.Notes.Length == 0 &&
                Math.Abs((scene.LastPitch ?? double.NaN) - start) < .1, "The check stopped itself: " + scene.Seen);
        }
    }

    // Two stops in a row while the check waits for the picture to change: the gimbal is off its angle each time, and the
    // operator gets a notice for each.
    private static void EachStoppedCheckGivesANotice()
    {
        using (var scene = new DelayScene(60000))
        {
            for (int round = 1; round <= 2; round++)
            {
                scene.AtCommand();
                double start = GimbalController.TargetPitchDeg;
                var check = scene.Player.MeasureCameraDelayAsync();
                scene.Run(() => scene.LastPitch == start + 10, "the first movement of check " + round);
                scene.RunFor(100);
                Check(scene.Player.TrackingStatus.Contains("step 1 of 8"), "The check does not wait for the picture. " + scene.Seen);
                int before = scene.Commands.Length;
                GimbalController.NudgeScreenTarget(0, 1, 6);
                scene.Run(() => check.IsCompleted, "the stop of check " + round); scene.RunFor(300);
                Check(check.Result == null && scene.Commands.Skip(before).Count(item => item.Pitch.HasValue) == 1 &&
                    scene.LastPitch == start + 16, "Only the movement of the operator may go out: " + scene.Seen);
                Check(scene.Notes.Length == round && scene.Notes.Last().Message.EndsWith("so the gimbal did not go back.",
                    StringComparison.Ordinal), "Stop " + round + " left the gimbal off its angle without a notice: " +
                    scene.Seen);
            }
        }
    }

    // Mission Planner is busy for a short time when the check ends: the return goes out after that.
    private static void ShortBusyLinkDelaysTheReturn()
    {
        using (var scene = new DelayScene(60000))
        {
            SetField(scene.Player, "_busySeconds", 60.0);
            var check = scene.Player.MeasureCameraDelayAsync();
            scene.Run(() => scene.LastPitch == 10, "the first movement");
            scene.RunFor(200);
            scene.Peer.Connection.giveComport = true;
            try
            {
                scene.Run(() => scene.Player.TrackingStatus.Contains("no scene change within 3 s"), "the end of the check");
                scene.RunFor(500);
            }
            finally { scene.Peer.Connection.giveComport = false; }
            scene.Run(() => check.IsCompleted, "the end of the return");
            scene.Run(() => scene.LastPitch == 0, "the return after a short busy time");
            Check(scene.Notes.Length == 0, "A return that was sent gave a warning: " + scene.Seen);
        }
    }

    // A check in a second window is an operator input: the first check stops, and the second one is complete.
    private static void NewestCameraDelayCheckWins()
    {
        using (var scene = new DelayScene(100))
        {
            var other = scene.SecondWindow();
            var first = scene.Player.MeasureCameraDelayAsync();
            scene.Run(() => scene.Player.TrackingStatus.Contains(SecondStep), "the second trial of the first window");
            int before = scene.Commands.Length;
            var second = other.MeasureCameraDelayAsync();
            scene.Run(() => first.IsCompleted && second.IsCompleted, "the end of both checks", 60); scene.RunFor(300);
            Check(first.Result == null && second.Result != null, "The newest check must win: " + first.Result?.PoseMs + ", " +
                second.Result?.PoseMs + ". " + scene.Seen);
            Check(string.Join(",", scene.Commands.Skip(before).Where(item => item.Pitch.HasValue)
                .Select(item => item.Pitch)) == "20,10,20,10,20,10,20,10" && scene.Notes.Length == 1,
                "The first check sent commands into the second one: " + scene.Seen);
        }
    }

    // Real gimbal tracking in a second window owns the gimbal: the check stops.
    private static void TrackingInAnotherWindowStopsTheCheck()
    {
        using (var scene = new DelayScene(100))
        {
            var other = scene.SecondWindow();
            Check(other.SelectRegion(new RectangleF(40, 30, 20, 20)), "The second window refused the selection");
            scene.Run(() => other.RegionReady, "a verified target in the second window");
            var check = scene.Player.MeasureCameraDelayAsync();
            scene.Run(() => scene.Player.TrackingStatus.Contains(SecondStep) && other.RegionReady, "the second trial");
            Check(other.StartTracking(), "The second window refused tracking: " + ArmingState(other, scene.Peer));
            scene.Run(() => check.IsCompleted, "the stop of the check");
            Check(check.Result == null && other.IsTracking && scene.Notes.Length == 1 && scene.Notes[0].Title ==
                "Camera delay check stopped: gimbal tracking started", "Tracking did not stop the check: " + scene.Seen);
        }
    }

    // Full screen moves the picture to another window, but the page stays: the check goes on.
    private static void FullscreenKeepsTheCheck()
    {
        using (var scene = new DelayScene(100))
        {
            var check = scene.Player.MeasureCameraDelayAsync();
            scene.Run(() => scene.Player.TrackingStatus.Contains(SecondStep), "the second trial");
            scene.Player.ToggleFullscreen();
            scene.Run(() => check.IsCompleted, "the check in full screen");
            scene.Player.ToggleFullscreen();
            Check(check.Result != null && scene.Notes.Length == 0, "Full screen stopped the check: " + scene.Seen);
        }
    }

    // During a NOMAD flight command the check does not start, so the gimbal does not move.
    private static void CameraDelayCheckWaitsForTheFlight()
    {
        using (var scene = new DelayScene(100))
        {
            scene.StartFlightCommand();
            var check = scene.Player.MeasureCameraDelayAsync();
            scene.RunFor(1500);
            Check(scene.Commands.Length == 0 && check.IsCompleted && check.Result == null,
                "The check moved the gimbal during a flight command: " + scene.Seen);
            Check(scene.Player.TrackingStatus == "Camera delay not measured: a NOMAD flight command is active",
                "The status does not say why the check did not start: " + scene.Player.TrackingStatus);
        }
    }

    // A lost acknowledgement does not prove that the gimbal stayed, so the check sends it back.
    private static void CameraDelayCheckReturnsAfterALostAcknowledgement()
    {
        using (var scene = new DelayScene(100, servo: true))
        {
            scene.Peer.ServoAckLimit = 0;
            var check = scene.Player.MeasureCameraDelayAsync();
            // Mission Planner sends the command four times. The return is acknowledged again.
            scene.Run(() => scene.Peer.ServoTargets.Length >= 4, "the command without an acknowledgement");
            scene.Peer.ServoAckLimit = int.MaxValue;
            scene.Run(() => check.IsCompleted, "the end of the check without an acknowledgement");
            Check(check.Result == null && scene.Player.TrackingStatus.StartsWith("Camera delay check stopped: Gimbal not " +
                "confirmed", StringComparison.Ordinal), "The status is wrong: " + scene.Seen);
            scene.RunFor(500);
            Check(string.Join(",", scene.Commands.Select(item => item.Pitch)) == "10,10,10,10,0" && scene.Notes.Length == 0,
                "The gimbal can have moved, but the check did not send it back once: " + scene.Seen);
        }
    }

    // The check failed and Mission Planner is busy: the operator must know that the gimbal stays at the test angle.
    private static void CameraDelayCheckTellsOfAnUnsentReturn()
    {
        using (var scene = new DelayScene(60000))
        {
            var check = scene.Player.MeasureCameraDelayAsync();
            scene.Run(() => scene.LastPitch == 10, "the first movement");
            scene.RunFor(200);
            scene.Peer.Connection.giveComport = true;
            try { scene.Run(() => check.IsCompleted, "the check without a change of the picture"); scene.RunFor(300); }
            finally { scene.Peer.Connection.giveComport = false; }
            Check(scene.LastPitch == 10, "The return went out on a busy link. " + scene.Seen);
            Check(check.Result == null && scene.Player.TrackingStatus.Contains("no scene change within 3 s"),
                "The status is wrong: " + scene.Player.TrackingStatus);
            Check(scene.Notes.Length == 1 && scene.Notes[0].Title == "Camera delay check: the gimbal did not go back",
                "One notification must say that the gimbal did not go back: " + scene.Seen);
        }
    }

    // The write of the return fails on the link. Nobody knows if the gimbal got it, and the check can start again.
    private static void CameraDelayCheckTellsOfAFailedReturn()
    {
        using (var scene = new DelayScene(60000, faults: true))
        {
            var check = scene.Player.MeasureCameraDelayAsync();
            scene.Run(() => scene.Commands.Any(item => item.Pitch == 10), "the first movement");
            scene.Link.Fault = new TimeoutException("injected write timeout");
            scene.Run(() => check.IsCompleted, "the end of the check after a failed return");
            scene.Link.Fault = null;
            Check(check.Result == null && !scene.Player.MeasuringDelay && scene.Notes.Length == 1 && scene.Notes[0].Title ==
                "Camera delay check: NOMAD does not know if the gimbal went back" &&
                scene.Notes[0].Message.Contains("injected write timeout"),
                "One notification must give the fault of the return: " + scene.Seen);
        }
    }

    // A fault in the check while the gimbal is off its angle. The caller of the check (UiAsync) shows it to the operator,
    // the gimbal goes back, and the check can start again.
    private static void CameraDelayCheckEndsAfterAFault()
    {
        using (var scene = new DelayScene(60000))
        {
            var check = scene.Player.MeasureCameraDelayAsync();
            scene.Run(() => scene.Commands.Any(item => item.Pitch == 10), "the first movement");
            scene.Filming = false; scene.RunFor(50);
            var last = scene.Player.DisplayedVideoFrame;
            var broken = new Bitmap(1, 1); broken.Dispose();
            // Only the check may read the broken picture. The screen would fail in the test, not in the check.
            GetField<System.Windows.UIElement>(scene.Player, "_surface").Visibility = System.Windows.Visibility.Collapsed;
            SetField(scene.Player, "_displayedVideoFrame", new VideoFrame(broken, null, last.Sequence + 1000,
                last.Generation, Stopwatch.GetTimestamp(), DateTime.UtcNow, ""));
            scene.Run(() => check.IsCompleted, "the end of the check after a fault");
            Check(check.Exception?.GetBaseException() is ArgumentException, "The fault was hidden: " + check.Exception + ". " +
                scene.Seen);
            scene.Run(() => scene.LastPitch == 0, "the return of the gimbal after a fault");
            Check(!scene.Player.MeasuringDelay && scene.Notes.Length == 0, "After a fault, the check never starts again, or " +
                "it gave a warning: " + scene.Seen);
        }
    }

    // The acknowledgement is lost, and tracking takes the gimbal meanwhile: the check may not say where the gimbal is.
    private static void CameraDelayCheckDoesNotGuessThePose()
    {
        using (var scene = new DelayScene(100, servo: true))
        {
            scene.Peer.ServoAckLimit = 0;
            var check = scene.Player.MeasureCameraDelayAsync();
            scene.Run(() => scene.Commands.Length > 0, "the command without an acknowledgement");
            GimbalController.ClaimTracking();
            scene.Run(() => check.IsCompleted, "the end of the check without an acknowledgement");
            Check(scene.Commands.All(item => item.Pitch == 10) && scene.Notes.Length == 1 && scene.Notes[0].Title ==
                "Camera delay check stopped: gimbal tracking started" && scene.Notes[0].Message.EndsWith(
                "NOMAD does not know if the gimbal moved.", StringComparison.Ordinal),
                "The notification must not claim an angle: " + scene.Seen);
        }
    }

    // The return waits for a busy link, and the operator clicks Look Down: the click goes out, the return does not.
    private static void OperatorWinsDuringTheReturn()
    {
        using (var scene = new DelayScene(60000))
        {
            SetField(scene.Player, "_busySeconds", 60.0);
            var check = scene.Player.MeasureCameraDelayAsync();
            scene.Run(() => scene.LastPitch == 10, "the first movement");
            int before = scene.Commands.Length;
            scene.RunFor(200);
            scene.Peer.Connection.giveComport = true;
            Task<GimbalRequestResult> click;
            try
            {
                scene.Run(() => scene.Player.TrackingStatus.Contains("no scene change within 3 s"), "the end of the check");
                Check(!check.IsCompleted, "The return did not wait for the link. " + scene.Seen);
                click = GimbalController.LookDownAsync();
            }
            finally { scene.Peer.Connection.giveComport = false; }
            scene.Run(() => check.IsCompleted && click.IsCompleted, "the end of the return and of the click");
            scene.RunFor(500);
            Check(click.Result.Submitted && string.Join(",", scene.Commands.Skip(before).Where(item => item.Pitch.HasValue)
                .Select(item => item.Pitch)) == "-90", "Only the click of the operator may go out: " + scene.Seen);
            Check(scene.Notes.Length == 1 && scene.Notes[0].Title == "Camera delay check: the gimbal did not go back" &&
                scene.Notes[0].Message == "manual gimbal input", "One notification must say why the gimbal did not go back: " +
                scene.Seen);
        }
    }

    // The page closes while the check waits for the acknowledgement of the return. The command ends on the link, and
    // nothing uses the closed page.
    private static void CameraDelayCheckSurvivesAClosedPage()
    {
        using (var scene = new DelayScene(100, servo: true))
        using (var ack = new ManualResetEventSlim())
        {
            var check = scene.Player.MeasureCameraDelayAsync();
            scene.Run(() => scene.Player.TrackingStatus.Contains(SecondStep), "the second trial");
            scene.Filming = false; scene.Peer.HeldServoAck = ack;
            try
            {
                scene.Run(() => scene.LastPitch == 0, "the return without its acknowledgement");
                Check(!check.IsCompleted, "The check did not wait for the return. " + scene.Seen);
                scene.Player.Dispose();
            }
            finally { scene.Peer.HeldServoAck = null; ack.Set(); }
            scene.Peer.Until(() => check.IsCompleted, "the end of the check after its page closed");
            Check(!check.IsFaulted && check.Result == null && !scene.Player.MeasuringDelay && scene.Notes.Length == 0,
                "The closed page broke the check: " + check.Exception + ". " + scene.Seen);
        }
    }

    // Lost video is not a scene that moves. Nobody else took the gimbal, so it goes back.
    private static void CameraDelayCheckNamesLostVideo()
    {
        using (var scene = new DelayScene(100))
        {
            var check = scene.Player.MeasureCameraDelayAsync();
            scene.Run(() => scene.Player.TrackingStatus.Contains(SecondStep), "the second trial");
            scene.Filming = false;
            scene.Run(() => check.IsCompleted, "the check without video");
            Check(check.Result == null && scene.Player.TrackingStatus == "Camera delay check stopped: no live video",
                "The status does not name the lost video: " + scene.Player.TrackingStatus);
            scene.Run(() => scene.LastPitch == 0, "the return of the gimbal");
            Check(scene.Notes.Length == 0, "A return that was sent gave a warning: " + scene.Seen);
        }
    }

    // Null with the reason when NOMAD refuses the sweep.
    private static GimbalController.OperatorCheck StartSweepCheck(DelayScene scene, out string refusal)
    {
        var arguments = new object[] { true, null };
        var check = typeof(EmbeddedVideoPlayer).GetMethod("TryStartCheck", Private).Invoke(scene.Player, arguments);
        refusal = (string)arguments[1];
        return (GimbalController.OperatorCheck)check;
    }

    // One sweep of a disarmed aircraft over these pitch angles.
    private static Task StartSweep(DelayScene scene, params float[] pitches)
    {
        scene.Peer.Heartbeat(4, armed: false); scene.Peer.Refresh();
        // Without new pictures, no depth model starts.
        scene.Filming = false; scene.RunFor(200);
        var check = StartSweepCheck(scene, out string refusal);
        Check(check != null, "The sweep did not start: " + refusal);
        return RunSweep(scene, check, pitches);
    }

    private static Task RunSweep(DelayScene scene, GimbalController.OperatorCheck check, params float[] pitches)
    {
        var learner = new AirframeLearner();
        SetField(GetField<VideoSession>(scene.Player, "_session"), "_depthEnabled", true);
        SetField(scene.Player, "_learner", learner);
        return (Task)typeof(EmbeddedVideoPlayer).GetMethod("SweepAsync", Private).Invoke(scene.Player,
            new object[] { learner, pitches.Select(pitch => (Pitch: pitch, Yaw: 0f)).ToList(), check });
    }

    // The operator starts learning while this page tracks. The order is that of ToggleAirframeLearning.
    private static void AirframeSweepStartsDuringTracking()
    {
        using (var scene = new DelayScene(100))
        {
            scene.Peer.Heartbeat(4, armed: false); scene.Peer.Refresh();
            scene.Track();
            var check = StartSweepCheck(scene, out string refusal);
            Check(check != null && !scene.Player.IsTracking, "The sweep did not take the gimbal: " + refusal);
            typeof(EmbeddedVideoPlayer).GetMethod("RetireTracking", Private).Invoke(scene.Player,
                new object[] { "Learning the airframe mask", null, false });
            scene.Filming = false; scene.RunFor(200);
            var sweep = RunSweep(scene, check, -3);
            scene.Run(() => scene.LastPitch == -3 || sweep.IsCompleted, "the sweep target");
            Check(!sweep.IsCompleted && check.Stopped == null, "The sweep stopped itself: " + check.Stopped + ". " + scene.Seen);
            SetField(scene.Player, "_learner", null);
            scene.Run(() => sweep.IsCompleted, "the end of the sweep");
            scene.Run(() => Math.Abs((scene.LastPitch ?? double.NaN) - check.Pitch) < .1, "the return of the sweep");
            Check(scene.Notes.Length == 0, "A return that was sent gave a warning: " + scene.Seen);
        }
    }

    // The sweep moves the gimbal only on the ground, on a visible page and without a flight command.
    private static void AirframeSweepIsRefused()
    {
        using (var scene = new DelayScene(100))
        {
            string Refusal()
            {
                var check = StartSweepCheck(scene, out string refusal);
                Check(check == null, "The sweep started. " + scene.Seen);
                return refusal;
            }
            string armed = Refusal();
            Check(armed == "the aircraft is armed", "An armed aircraft: " + armed);
            scene.Peer.Heartbeat(4, armed: false); scene.Peer.Refresh();
            scene.StartFlightCommand();
            string flying = Refusal();
            Check(flying == "a NOMAD flight command is active", "A flight command: " + flying);
            scene.EndFlightCommand();
            Check(StartSweepCheck(scene, out string none) != null, "NOMAD refuses a sweep on the ground: " + none);
            scene.HideWindow();
            string hidden = Refusal();
            Check(hidden == "the Video page is hidden", "A hidden page: " + hidden);
        }
    }

    // The camera delay check, the airframe sweep and the check again. Each one puts the gimbal back.
    private static void GimbalChecksFollowEachOther()
    {
        using (var scene = new DelayScene(100))
        {
            for (int round = 1; round <= 2; round++)
            {
                scene.Filming = true;
                scene.Run(() => scene.Player.DisplayedVideoFrame?.Fresh == true, "a new picture");
                scene.AtCommand();
                var check = scene.Player.MeasureCameraDelayAsync();
                scene.Run(() => check.IsCompleted, "camera delay check " + round);
                Check(check.Result != null && scene.LastPitch == 0, "Check " + round + " failed: " + scene.Seen);
                if (round == 2) { break; }
                int before = scene.Commands.Length;
                scene.AtCommand();
                var sweep = StartSweep(scene, -3);
                scene.Run(() => scene.LastPitch == -3, "the sweep target");
                SetField(scene.Player, "_learner", null);
                scene.Run(() => sweep.IsCompleted && scene.LastPitch == 0, "the return of the sweep");
                Check(scene.Commands.Skip(before).Count(item => item.Pitch.HasValue) == 4,
                    "The sweep sent other commands than three steps and a return: " + scene.Seen);
                SetField(GetField<VideoSession>(scene.Player, "_session"), "_depthEnabled", false);
            }
            Check(scene.Notes.Length == 0, "A return that was sent gave a warning: " + scene.Seen);
        }
    }

    // A fault in a step of the sweep: learning ends, so the obstacle memory takes scans again, and the gimbal goes back.
    private static void SweepFaultEndsLearning()
    {
        using (var scene = new DelayScene(100))
        {
            SetField(scene.Player, "_sweepPause", new Func<int, Task>(wait =>
                throw new InvalidOperationException("injected sweep fault")));
            var sweep = StartSweep(scene, -60);
            scene.Run(() => sweep.IsCompleted, "the end of the sweep after a fault");
            Check(sweep.Exception?.GetBaseException().Message == "injected sweep fault",
                "The fault of the sweep was hidden: " + sweep.Exception);
            scene.Run(() => scene.LastPitch == 0, "the return of the gimbal after a fault");
            Check(GetField<AirframeLearner>(scene.Player, "_learner") == null,
                "After a fault, learning goes on, so the obstacle memory takes no scans");
        }
    }

    // The gate holds the sweep after its second step. The page closes, the operator stops and starts again, or Depth goes
    // off. No third step may go out.
    private static void SweepStopsInItsPause(string change)
    {
        bool close = change == "page closes";
        using (var scene = new DelayScene(100))
        {
            var gate = new TaskCompletionSource<bool>();
            int steps = 0;
            SetField(scene.Player, "_sweepPause", new Func<int, Task>(wait => ++steps == 2 ? gate.Task : Task.Delay(1)));
            SetField(scene.Player, "_airframeDraft", new AirframeMask());
            var sweep = StartSweep(scene, -60);
            scene.Run(() => steps == 2, "the pause after two steps of the sweep");
            if (close) { scene.Player.Dispose(); }
            else if (change == "Depth off")
            { SetField(GetField<VideoSession>(scene.Player, "_session"), "_depthEnabled", false); }
            else
            {
                scene.Player.ToggleAirframeLearning();
                scene.Player.ToggleAirframeLearning();
                string hint = scene.Player.VideoControls.AirframeHint.Text;
                Check(hint.StartsWith("Wait: the last gimbal command of the sweep has not ended", StringComparison.Ordinal) &&
                    GetField<AirframeLearner>(scene.Player, "_learner") == null, "A second sweep can start in the first " +
                    "one: " + hint);
            }
            gate.SetResult(true);
            scene.Peer.Until(() => sweep.IsCompleted, "the end of the sweep");
            Check(!sweep.IsFaulted && !GetField<bool>(scene.Player, "_sweeping"),
                "The sweep did not end well: " + sweep.Exception + ". " + scene.Seen);
            if (!close)
            {
                scene.Peer.Until(() => scene.LastPitch == 0, "the return of the sweep");
                Check(scene.Commands.Count(item => item.Pitch.HasValue) == 3, "The sweep sent a step after its stop (" +
                    change + "): " + scene.Seen);
                Check(scene.Notes.Length == 0, "A return that was sent gave a warning: " + scene.Seen);
                return;
            }
            scene.Peer.Pump(500);
            Check(scene.LastPitch < 0 && scene.Commands.Count(item => item.Pitch.HasValue) == 2 &&
                scene.Notes.Length == 1 && scene.Notes[0].Title == "Airframe sweep stopped: the Video page is hidden" &&
                scene.Notes[0].Message.EndsWith("so the gimbal did not go back.", StringComparison.Ordinal),
                "A closed page must not move the gimbal, and one notification must say so: " + scene.Seen);
        }
    }

    // While NOMAD waits for the turn, the operator selects another aircraft. Its views must not vote for the first one.
    private static void LearningEndsForAnotherAircraft()
    {
        using (var scene = new DelayScene(100))
        {
            SetField(scene.Player, "_airframeDraft", new AirframeMask());
            var sweep = StartSweep(scene);
            scene.Run(() => sweep.IsCompleted, "the end of the first sweep");
            Check(GetField<bool>(scene.Player, "_learnTurnWait"), "NOMAD does not wait for the turn");
            scene.Peer.Connection.sysidcurrent = 202;
            scene.Player.ToggleAirframeLearning();
            Check(GetField<AirframeLearner>(scene.Player, "_learner") == null,
                "The second sweep can vote for the airframe of another aircraft");
            string hint = scene.Player.VideoControls.AirframeHint.Text;
            Check(hint.StartsWith("Learning stopped: the aircraft, its connection or the saved settings changed",
                StringComparison.Ordinal), "The hint does not say why learning stopped: " + hint);
        }
    }

    // The operator forgets the second sweep and takes off: the obstacle memory must take scans again.
    private static void ArmingDuringTheTurnEndsLearning()
    {
        using (var scene = new DelayScene(100))
        {
            SetField(scene.Player, "_airframeDraft", new AirframeMask());
            var sweep = StartSweep(scene);
            scene.Run(() => sweep.IsCompleted, "the end of the first sweep");
            scene.RunFor(200);
            Check(GetField<bool>(scene.Player, "_learnTurnWait"), "NOMAD does not wait for the turn of a disarmed aircraft");
            scene.Peer.Heartbeat(4); scene.Peer.Refresh();
            scene.Run(() => GetField<AirframeLearner>(scene.Player, "_learner") == null, "the end of the learning after the arming");
            string hint = scene.Player.VideoControls.AirframeHint.Text;
            Check(hint.StartsWith("Learning stopped: the aircraft is armed", StringComparison.Ordinal), "The hint does not say why learning stopped: " + hint);
        }
    }

    // A servo step gets no acknowledgement for some seconds, and the aircraft arms: the obstacle memory takes scans at once.
    private static void ArmingDuringAStepEndsLearning()
    {
        using (var scene = new DelayScene(100, servo: true))
        {
            scene.Peer.ServoAckLimit = 2;
            SetField(scene.Player, "_sweepPause", new Func<int, Task>(wait => Task.Delay(1)));
            var sweep = StartSweep(scene, -60);
            scene.Run(() => scene.Peer.ServoTargets.Length >= 3, "a step without an acknowledgement");
            scene.Peer.Heartbeat(4); scene.Peer.Refresh();
            var clock = Stopwatch.StartNew();
            scene.Run(() => GetField<AirframeLearner>(scene.Player, "_learner") == null, "the end of the learning after the arming");
            Check(!sweep.IsCompleted && clock.ElapsedMilliseconds < 1000, "Learning ended only " + clock.ElapsedMilliseconds +
                " ms after the arming");
            scene.Run(() => sweep.IsCompleted, "the end of the sweep");
            scene.RunFor(300);
            Check(scene.Notes.Length == 1 && scene.Notes[0].Title == "Airframe sweep stopped: the aircraft is armed",
                "One notification must say why the sweep stopped: " + scene.Seen);
        }
    }

    // A change from outside during the pause between two steps of the airframe sweep, in the middle of a movement. The
    // sweep sends no more steps and no return.
    private static void AirframeSweepStopsFor(string change, string reason)
    {
        using (var scene = new DelayScene(100, screen: change == "page"))
        {
            // The gate holds the sweep in the pause after its second step.
            var gate = new TaskCompletionSource<bool>();
            int steps = 0;
            SetField(scene.Player, "_sweepPause", new Func<int, Task>(wait => ++steps == 2 ? gate.Task : Task.Delay(1)));
            var sweep = StartSweep(scene, -60);
            scene.Run(() => steps == 2, "the pause after two steps of the sweep");
            scene.Run(() => scene.Commands.Count(item => item.Pitch.HasValue) == 2, "two steps on the link");
            int before = scene.Commands.Length;
            switch (change)
            {
                case "mouse": GimbalController.NudgeScreenTarget(0, -1, 6); break;
                case "Retract": GimbalController.SetMode(MountMode.Retract); break;
                case "aircraft": scene.Peer.Connection.sysidcurrent = 202; break;
                case "arm": scene.Peer.Heartbeat(4); scene.Peer.Refresh(); break;
                case "silence": scene.Peer.StreamHeartbeat = false; scene.Peer.Latest(MAVLink.MAVLINK_MSG_ID.HEARTBEAT).rxtime = DateTime.UtcNow.AddSeconds(-4); break;
                case "flight": scene.StartFlightCommand(); break;
                case "page": scene.ShowPage("Controls"); break;
            }
            scene.RunFor(100); gate.SetResult(true);
            scene.Run(() => sweep.IsCompleted, "the end of the sweep after a change: " + change);
            scene.RunFor(500);
            var sent = scene.Commands.Skip(before).ToArray();
            Check(change == "Retract" ? sent.Length == 1 && !sent[0].Pitch.HasValue :
                change == "mouse" ? sent.Length == 1 && sent[0].System == 201 && Math.Abs(sent[0].Pitch.Value -
                GimbalController.TargetPitchDeg) < .01 : sent.Length == 0,
                "The sweep moved the gimbal after a change from outside (" + change + "): " + scene.Seen);
            string hint = scene.Player.VideoControls.AirframeHint.Text;
            Check(hint.StartsWith("Sweep stopped: " + reason, StringComparison.Ordinal),
                "The hint does not say why the sweep stopped: " + hint);
            Check(scene.Notes.Length == 1 && scene.Notes[0].Title == "Airframe sweep stopped: " + reason &&
                scene.Notes[0].Message.EndsWith("so the gimbal did not go back.", StringComparison.Ordinal),
                "One notification must say why the sweep stopped and that the gimbal did not go back: " + scene.Seen);
        }
    }

    // The page is left while the gimbal is still at its start angle. The hint is not on the screen, so a notification
    // gives the reason. It does not say that the gimbal is off its angle.
    private static void SweepStopsBeforeItsFirstStep()
    {
        using (var scene = new DelayScene(100))
        {
            var sweep = StartSweep(scene, 0);
            scene.RunFor(200);
            Check(!sweep.IsCompleted && scene.Commands.Length == 0, "The sweep does not hold at its start. " + scene.Seen);
            scene.HideWindow();
            scene.Run(() => sweep.IsCompleted, "the end of the sweep on a hidden page");
            Check(scene.Commands.Length == 0 && scene.Notes.Length == 1 && scene.Notes[0].Title ==
                "Airframe sweep stopped: the Video page is hidden" && scene.Notes[0].Message ==
                "NOMAD stopped its gimbal commands.", "One notification must give the reason only: " + scene.Seen);
        }
    }

    // The third step gets no acknowledgement, so the gimbal can be at the old or at the new angle. The sweep sends it back,
    // but not when tracking takes the gimbal meanwhile.
    private static void SweepStepWithoutAnAnswer(bool taken)
    {
        using (var scene = new DelayScene(100, servo: true))
        {
            scene.Peer.ServoAckLimit = 2;
            SetField(scene.Player, "_sweepPause", new Func<int, Task>(wait => Task.Delay(1)));
            var sweep = StartSweep(scene, -60);
            // Mission Planner sends the third step four times. The return is acknowledged again.
            scene.Run(() => scene.Peer.ServoTargets.Length >= (taken ? 3 : 6), "a step without an acknowledgement");
            if (taken) { GimbalController.ClaimTracking(); } else { scene.Peer.ServoAckLimit = int.MaxValue; }
            scene.Run(() => sweep.IsCompleted, "the end of the sweep without an acknowledgement");
            scene.RunFor(500);
            if (!taken)
            {
                Check(scene.Commands.Length == 7 && scene.LastPitch == 0 && scene.Notes.Length == 0,
                    "The gimbal can have moved, but the sweep did not send it back once: " + scene.Seen);
                return;
            }
            Check(scene.LastPitch < 0 && scene.Notes.Length == 1 && scene.Notes[0].Title ==
                "Airframe sweep stopped: gimbal tracking started" && scene.Notes[0].Message.EndsWith(
                "NOMAD does not know if the gimbal moved.", StringComparison.Ordinal),
                "The notification must not claim an angle: " + scene.Seen);
        }
    }

    // A step past the limit is refused. The gimbal stays, and the operator must know it.
    private static void SweepTellsOfARefusedStep()
    {
        using (var scene = new DelayScene(100))
        {
            // The mount stands at the last command, else the sweep must not start.
            SentAngles(-88); scene.StartPitch = -88; scene.RunFor(300);
            SetField(scene.Player, "_sweepPause", new Func<int, Task>(wait => Task.Delay(1)));
            var sweep = StartSweep(scene, -95);
            scene.Run(() => sweep.IsCompleted, "the end of the sweep after a refused step");
            scene.RunFor(300);
            Check(scene.LastPitch < -88 && scene.LastPitch >= -90, "The sweep sent a different command after the refused " +
                "step: " + scene.Seen);
            Check(scene.Notes.Length == 1 && scene.Notes[0].Title == "Airframe sweep: the gimbal did not go back" &&
                scene.Notes[0].Message.StartsWith("Invalid gimbal mode or target", StringComparison.Ordinal),
                "One notification must say that the gimbal stays, and why: " + scene.Seen);
        }
    }

    // The link is busy when the sweep starts, as during the last command of tracking. The first step waits for it. A stop
    // in this time sends nothing.
    private static void SweepWaitsForTheLink(bool stopped)
    {
        using (var scene = new DelayScene(100))
        {
            SetField(scene.Player, "_busySeconds", 60.0);
            SetField(scene.Player, "_sweepPause", new Func<int, Task>(wait => Task.Delay(1)));
            scene.Peer.Heartbeat(4, armed: false); scene.Peer.Refresh();
            scene.Filming = false; scene.RunFor(200);
            var check = StartSweepCheck(scene, out string refusal);
            Check(check != null, "The sweep did not start: " + refusal);
            Task sweep;
            scene.Peer.Connection.giveComport = true;
            try
            {
                sweep = RunSweep(scene, check, -3);
                scene.RunFor(500);
                Check(!sweep.IsCompleted && scene.Commands.Length == 0, "The sweep did not wait for the link. Hint: " +
                    scene.Player.VideoControls.AirframeHint.Text + ". " + scene.Seen);
                if (stopped) { SetField(scene.Player, "_learner", null); }
            }
            finally { scene.Peer.Connection.giveComport = false; }
            if (!stopped)
            {
                scene.Run(() => scene.LastPitch == -3, "the sweep target after a short busy time");
                SetField(scene.Player, "_learner", null);
                scene.Run(() => sweep.IsCompleted && scene.LastPitch == 0, "the return of the sweep");
            }
            scene.Run(() => sweep.IsCompleted, "the end of the sweep"); scene.RunFor(300);
            Check(scene.Notes.Length == 0 && scene.Commands.Count(item => item.Pitch.HasValue) == (stopped ? 0 : 4),
                "The sweep sent other commands, or a warning: " + scene.Seen);
        }
    }

    // The link stays busy in the middle of the sweep. The sweep stops, and the gimbal goes back when the link is free again.
    // When it stays busy, the operator must know that the gimbal is off its angle.
    private static void SweepStopsOnABusyLink(bool freed)
    {
        using (var scene = new DelayScene(100))
        {
            var gate = new TaskCompletionSource<bool>();
            int steps = 0;
            SetField(scene.Player, "_busySeconds", .3);
            SetField(scene.Player, "_airframeDraft", new AirframeMask());
            SetField(scene.Player, "_sweepPause", new Func<int, Task>(wait => ++steps == 2 ? gate.Task : Task.Delay(1)));
            var sweep = StartSweep(scene, -60);
            scene.Run(() => steps == 2 && scene.Commands.Count(item => item.Pitch.HasValue) == 2, "two steps on the link");
            double? last = scene.LastPitch;
            scene.Peer.Connection.giveComport = true;
            try
            {
                gate.SetResult(true);
                scene.Run(() => scene.Player.VideoControls.AirframeHint.Text.StartsWith("Sweep stopped: gimbal command",
                    StringComparison.Ordinal), "the stop on a busy link");
                if (freed) { SetField(scene.Player, "_busySeconds", 60.0); }
                else { scene.Run(() => sweep.IsCompleted, "the end of the sweep on a busy link"); }
            }
            finally { scene.Peer.Connection.giveComport = false; }
            scene.Run(() => sweep.IsCompleted, "the end of the sweep"); scene.RunFor(300);
            if (freed)
            {
                Check(scene.LastPitch == 0 && scene.Notes.Length == 0, "The gimbal did not go back after a busy time: " +
                    scene.Seen);
                return;
            }
            Check(scene.LastPitch == last && scene.Notes.Length == 1 && scene.Notes[0].Title ==
                "Airframe sweep: the gimbal did not go back", "One notification must say that the gimbal did not go back: " +
                scene.Seen);
        }
    }

    // The operator selects a different aircraft at one of the looks at the connection while the sweep starts. NOMAD saw only
    // the first aircraft disarmed, so the sweep must not start, or it must stop before its first command.
    private static void SweepStartsForOneAircraftOnly()
    {
        using (var scene = new DelayScene(100))
        {
            scene.Peer.Heartbeat(4, armed: false); scene.Peer.Refresh();
            var connection = scene.Peer.Connection;
            var select = OutputController.CurrentConnection;
            var ui = Thread.CurrentThread;
            int look = 0;
            for (bool changed = true; changed;)
            {
                changed = false; look++;
                connection.sysidcurrent = 201; OutputController.RefreshConnection(); SentAngles(0);
                int looks = 0;
                GimbalController.OperatorCheck check;
                string refusal;
                OutputController.CurrentConnection = () =>
                {
                    if (Thread.CurrentThread == ui && ++looks == look) { changed = true; connection.sysidcurrent = 202; }
                    return select();
                };
                try { check = StartSweepCheck(scene, out refusal); }
                finally { OutputController.CurrentConnection = select; }
                Check(changed || check != null, "The sweep of a disarmed aircraft did not start: " + refusal);
                Check(!changed || check?.Stopped != null || check == null,
                    "A change of the aircraft at look " + look + " does not stop the sweep");
            }
            Check(look > 2, "The start of a sweep looks at the connection only " + (look - 1) + " times");
            // No heartbeat came from aircraft 202.
            connection.sysidcurrent = 202;
            Check(StartSweepCheck(scene, out string unknown) == null &&
                unknown == "NOMAD does not know if the aircraft is disarmed", "An aircraft without a heartbeat: " + unknown);
        }
    }

    // The way of the button after its question. A check that stops does not change the saved delay, a complete one does.
    private static void OnlyACompleteCheckChangesTheDelay()
    {
        using (var scene = new DelayScene(300, screen: true))
        {
            var host = GetField<VideoInputPlayer>(GetField<NOMADVideoView>(GetField<NOMADMainScreen>(scene, "_screen"),
                "_videoView"), "_videoHost");
            var input = scene.Peer.Config.SelectedVideoInput;
            var used = GetField<VideoInputProfile>(scene.Player, "_input");
            var saved = new List<int>();
            SetField(host, "_updateInput", new Func<NOMADConfig, string, Action<VideoInputProfile>, Task<bool>>(
                (config, name, change) =>
                {
                    change(input); saved.Add(input.PictureDelayMs);
                    return Task.FromResult(true);
                }));
            int before = used.PictureDelayMs;
            Task Measure() => (Task)typeof(VideoInputPlayer).GetMethod("SaveMeasuredDelayAsync", Private).Invoke(host,
                new object[] { input });
            var stopped = Measure();
            scene.Run(() => scene.Player.TrackingStatus.Contains(SecondStep), "the second trial");
            GimbalController.NudgeScreenTarget(0, 1, 6);
            scene.Run(() => stopped.IsCompleted, "the end of the stopped check");
            Check(!stopped.IsFaulted && saved.Count == 0 && used.PictureDelayMs == before,
                "A stopped check changed the delay: " + string.Join(",", saved) + ". " + scene.Seen);
            scene.AtCommand();
            var complete = Measure();
            scene.Run(() => complete.IsCompleted, "the complete check");
            Check(!complete.IsFaulted && saved.Count == 1 && saved[0] >= 200 && used.PictureDelayMs == saved[0],
                "A complete check did not save its delay one time: " + string.Join(",", saved) + ". " + scene.Seen);
        }
    }

    // The page closes while the check waits for the picture to change. What runs after it uses no closed control.
    private static void CameraDelayCheckEndsWithItsPage()
    {
        using (var scene = new DelayScene(60000))
        {
            var check = scene.Player.MeasureCameraDelayAsync();
            scene.Run(() => scene.LastPitch == 10, "the first movement");
            scene.RunFor(100);
            scene.Player.Dispose();
            scene.Peer.Until(() => check.IsCompleted, "the end of the check after its page closed");
            scene.Peer.Pump(300);
            Check(!check.IsFaulted && check.Result == null && scene.LastPitch == 10 && scene.Notes.Length == 1 &&
                scene.Notes[0].Title == "Camera delay check stopped: the Video page is hidden" &&
                scene.Notes[0].Message.EndsWith("so the gimbal did not go back.", StringComparison.Ordinal),
                "The closed page broke the check or moved the gimbal: " + check.Exception + ". " + scene.Seen);
        }
    }
}
