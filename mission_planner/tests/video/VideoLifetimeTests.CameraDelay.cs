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
    // An aircraft with a camera on its gimbal. The brightness of the still scene changes DelayMs after each gimbal
    // target that the aircraft received, so the true delay is known.
    private sealed class DelayScene : IDisposable
    {
        internal readonly TrackingPeer Peer = new TrackingPeer();
        internal readonly NotificationService Service = new NotificationService();
        internal readonly EmbeddedVideoPlayer Player;
        internal readonly int DelayMs;
        private readonly FakeVideoPipeline _pipeline = new FakeVideoPipeline();
        private readonly NotificationService _previousService = NotificationService.Shared;
        // Each gimbal command on the link: the aircraft it is for, and its pitch (no pitch: only the mount mode).
        private readonly List<(int System, double? Pitch, long Ticks)> _commands =
            new List<(int System, double? Pitch, long Ticks)>();
        private readonly Thread _camera;
        private volatile bool _stopping;

        internal DelayScene(int delayMs)
        {
            DelayMs = delayMs; NotificationService.Shared = Service;
            var input = new VideoInputProfile { Name = "Delayed camera", Url = "rtsp://video.invalid/delay" };
            Peer.Config.VideoInputs.Add(input); Peer.Config.SelectedVideoInputName = input.Name;
            GimbalController.ApplyProfile(Peer.Config);
            Peer.Observer = Record;
            Player = new EmbeddedVideoPlayer(input, true, CancellationToken.None, () => _pipeline, Peer.Config,
                createTracker: (token, mode) => new FakeVisualTracker());
            Player.StartStream(); Wait(_pipeline.ReadEntered, "the delayed camera");
            _camera = new Thread(Film) { IsBackground = true };
            _camera.Start();
            Run(() => Player.DisplayedVideoFrame?.Fresh == true, "a picture of the delayed camera");
        }

        internal (int System, double? Pitch, long Ticks)[] Commands
        { get { lock (_commands) { return _commands.ToArray(); } } }

        internal string Seen => string.Join("; ", Commands.Select(item => item.System + ": " +
            (item.Pitch?.ToString("0.0") ?? "mode"))) + ". Status: " + Player.TrackingStatus;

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
            }
            if (command.HasValue)
            { lock (_commands) { _commands.Add((command.Value.System, command.Value.Pitch, ticks)); } }
        }

        private void Film()
        {
            while (!_stopping)
            {
                long shown = Stopwatch.GetTimestamp() - DelayMs * Stopwatch.Frequency / 1000;
                int moves = Commands.Count(item => item.Pitch.HasValue && item.Ticks <= shown);
                // One waiting picture at most: a queue would add its own delay.
                if (_pipeline.Frames.Count == 0)
                { _pipeline.Frames.Add(SolidVideoImage(moves % 2 == 0 ? Color.DimGray : Color.White)); }
                Thread.Sleep(10);
            }
        }

        // Runs the player and the user interface until the condition holds.
        internal void Run(Func<bool> until, string name)
        {
            var clock = Stopwatch.StartNew();
            while (!until() && clock.Elapsed < TimeSpan.FromSeconds(30)) { Tick(Player); Peer.Pump(5); }
            Check(until(), "Timed out: " + name + ". " + Seen);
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
            Check(_camera.Join(2000), "The test camera did not stop");
            Player.Dispose();
            Peer.Dispose();
        }
    }

    // The stored delay is the full time to the receipt of the picture, because its users subtract it from the receipt
    // time. The receiver buffer is a part of it.
    private static void CameraDelayIsMeasuredToTheReceipt()
    {
        using (var scene = new DelayScene(300))
        {
            var check = scene.Player.MeasureCameraDelayAsync();
            scene.Run(() => check.IsCompleted, "the camera delay check");
            Check(check.Result.HasValue && check.Result >= scene.DelayMs, "The picture changed " + scene.DelayMs +
                " ms after each command, but the measured delay is " + check.Result + " ms. " + scene.Seen);
            scene.Player.ApplyCameraDelay(check.Result.Value);
            var row = CameraDelayRow(scene.Player);
            Check(row.State == PreflightState.Pass && row.Current == check.Result + " ms",
                "The preflight does not show the new measurement: " + row.State + ", " + row.Current);
            Check(scene.Commands.Last().Pitch == 0, "The gimbal did not go back to its angle. " + scene.Seen);
        }
    }

    // A change from outside stops the check. It says why, and the gimbal gets no more commands of the check.
    private static void CameraDelayCheckStopsFor(string change, string reason)
    {
        using (var scene = new DelayScene(100))
        {
            var check = scene.Player.MeasureCameraDelayAsync();
            scene.Run(() => scene.Player.TrackingStatus.Contains("2/4"), "the second trial");
            Check(scene.Commands.Last().Pitch == 10, "The first trial did not move the gimbal. " + scene.Seen);
            int before = scene.Commands.Length;
            switch (change)
            {
                case "aircraft": scene.Peer.Connection.sysidcurrent = 202; break;
                case "gimbal profile": GimbalController.ApplyProfile(scene.Peer.Config); break;
                case "stick": GimbalController.ApplyStick(0, 1, 60, .1f, true); break;
                case "mouse": GimbalController.NudgeTarget(6, 0); break;
                case "tracking": GimbalController.ClaimTracking(); break;
            }
            bool manual = change == "stick" || change == "mouse";
            scene.Run(() => check.IsCompleted, "the end of the check after a change: " + change);
            scene.RunFor(500);
            var sent = scene.Commands.Skip(before).Where(item => item.Pitch.HasValue || !manual).ToArray();
            Check(manual ? sent.Length == 1 && sent[0].Pitch == 16 && sent[0].System == 201 : sent.Length == 0,
                "The check sent gimbal commands after a change from outside (" + change + "): " + scene.Seen);
            Check(check.Result == null, "A stopped check gave a delay: " + check.Result);
            Check(scene.Player.TrackingStatus == "Camera delay check stopped: " + reason,
                "The status does not say why the check stopped: " + scene.Player.TrackingStatus);
            Check(scene.Service.Notifications.Any(item => item.Title == "Camera delay check stopped: " + reason),
                "No notification says why the check stopped");
        }
    }

    // Without a change from outside, a check that fails puts the gimbal back.
    private static void FailedCameraDelayCheckPutsTheGimbalBack()
    {
        using (var scene = new DelayScene(60000))
        {
            var check = scene.Player.MeasureCameraDelayAsync();
            scene.Run(() => check.IsCompleted, "the check without a change of the picture");
            Check(check.Result == null && scene.Player.TrackingStatus.StartsWith("No scene change within 3 s",
                StringComparison.Ordinal), "The status is wrong: " + scene.Player.TrackingStatus);
            scene.Run(() => scene.Commands.Last().Pitch == 0, "the return of the gimbal");
            Check(string.Join(",", scene.Commands.Where(item => item.Pitch.HasValue).Select(item => item.Pitch)) == "10,0",
                "The check sent other gimbal commands: " + scene.Seen);
        }
    }

    private static PreflightItem CameraDelayRow(EmbeddedVideoPlayer player)
    {
        var items = (List<PreflightItem>)typeof(EmbeddedVideoPlayer).GetMethod("FlyFollowPreflight",
            BindingFlags.Instance | BindingFlags.NonPublic).Invoke(player, null);
        var row = items.SingleOrDefault(item => item.Name == "Camera delay");
        Check(row != null, "The fly follow preflight has no camera delay row");
        return row;
    }

    // A value of an older version left out the receiver buffer. NOMAD keeps it and asks for a new measurement.
    private static void OldCameraDelayMustBeMeasuredAgain()
    {
        const string Marker = "CameraDelayLatencyMs";
        NOMADConfig Load(string fields) => NOMADConfig.Deserialize("{\"VideoInputs\":[{\"Name\":\"Camera\"," +
            "\"Url\":\"rtsp://video.invalid/live\"" + fields + "}],\"SelectedVideoInputName\":\"Camera\"}");
        string SettingsText(NOMADConfig config)
        {
            using (var form = new NOMADSettingsForm(new NOMADProfiles(config)))
            { return GetField<System.Windows.Controls.TextBlock>(form, "_lblCameraDelay").Text; }
        }
        PreflightItem Row(NOMADConfig config)
        {
            var pipeline = new FakeVideoPipeline();
            using (var player = new EmbeddedVideoPlayer(config.SelectedVideoInput, true, CancellationToken.None,
                () => pipeline, config, createTracker: (token, mode) => new FakeVisualTracker()))
            { return CameraDelayRow(player); }
        }

        var old = Load(",\"CameraDelayEstimateMs\":180");
        Check(old.SelectedVideoInput.CameraDelayEstimateMs == 180, "The old value changed");
        string text = SettingsText(old);
        Check(text.StartsWith("180 ms", StringComparison.Ordinal) && text.Contains("measure it again"),
            "Settings does not say that an old value must be measured again: " + text);
        var row = Row(old);
        Check(row.State == PreflightState.Warn && row.Current == "180 ms" && row.Fix.Contains("easure it again"),
            "The preflight does not say that an old value must be measured again: " + row.Current + "; " + row.Fix);
        // Without a new measurement, the file has no new field, so the version before this one still loads it.
        Check(!JObject.FromObject(old).ToString().Contains(Marker), "An old profile got a new field");

        Check(SettingsText(Load("")).StartsWith("Not measured", StringComparison.Ordinal) &&
            Row(Load("")).Current == "not measured" && Row(Load("")).State == PreflightState.Warn,
            "A camera without a measurement reads as measured");

        const string Measured = ",\"CameraDelayEstimateMs\":300,\"" + Marker + "\":100";
        var current = Load(Measured + ",\"LatencyMs\":100").Clone();
        Check((int)JObject.FromObject(current)["VideoInputs"][0][Marker] == 100, "A copy lost the measurement marker");
        Check(SettingsText(current) == "300 ms (measured on the Video page)" && Row(current).State == PreflightState.Pass,
            "A new measurement is not accepted: " + SettingsText(current) + "; " + Row(current).Fix);
        using (var form = new NOMADSettingsForm(new NOMADProfiles(current)))
        {
            // The buffer is a part of the measured delay, so another buffer needs a new measurement.
            GetField<WpfNumberBox>(form, "_numVideoLatency").Value = 400;
            typeof(NOMADSettingsForm).GetMethod("SaveVideoInput", BindingFlags.Instance | BindingFlags.NonPublic)
                .Invoke(form, null);
            Check(form.Config.SelectedVideoInput.CameraDelayEstimateMs == 300 &&
                SettingsText(form.Config).Contains("measure it again") && Row(form.Config).State == PreflightState.Warn,
                "Another jitter buffer kept the old measurement: " + SettingsText(form.Config));
        }
        foreach (string wrong in new[] { "-1", "5001", "\"100\"", "1.5", "true" })
        {
            bool refused = false;
            try { Load(",\"" + Marker + "\":" + wrong); }
            catch (Newtonsoft.Json.JsonSerializationException) { refused = true; }
            Check(refused, "A wrong measurement marker was accepted: " + wrong);
        }
    }

    // The gain falls with the total delay. An old value has the buffer beside it, a new one includes it: the same
    // total must give the same step.
    private static void ServoGainCountsTheBufferOnce()
    {
        float Step(int latency, int delay, bool measured)
        {
            var profile = ServoResponseProfile();
            profile.LatencyMs = latency; profile.CameraDelayEstimateMs = delay;
            if (measured) { profile = Measured(profile); }
            Check(new ServoTrackingController().TryStep(profile, TrackingImageSize, new PointF(660, 360), 0, 0, .033,
                out _, out float yaw), "The servo controller refused a valid step");
            return yaw;
        }
        float old = Step(200, 300, false);
        Check(old > 0 && Step(200, 500, true) == old && Step(0, 500, true) == old, "A total delay of 500 ms gives a step of " +
            Step(200, 500, true) + "° with a new measurement and " + old + "° with an old one");
        Check(Step(200, 0, false) < Step(0, 0, false), "A camera without a measurement lost its receiver buffer");
    }

    private static VideoInputProfile Measured(VideoInputProfile profile)
    {
        var fields = JObject.FromObject(profile);
        fields["CameraDelayLatencyMs"] = profile.LatencyMs;
        return fields.ToObject<VideoInputProfile>();
    }
}
