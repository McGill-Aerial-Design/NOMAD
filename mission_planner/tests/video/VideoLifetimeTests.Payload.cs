// SPDX-License-Identifier: Apache-2.0
using System;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Windows.Forms;
using Newtonsoft.Json.Linq;
using NOMAD.MissionPlanner;

internal static partial class VideoLifetimeTests
{
    private static void ContinuousPayloadSlider()
    {
        using (var peer = new TrackingPeer())
        using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new Point(-2000, -2000), ClientSize = new Size(900, 200) })
        {
            peer.Config.ActuatorDefinitions = new JArray(new JObject
            {
                ["id"] = "camera", ["name"] = "Camera pitch", ["behavior"] = "ServoPosition", ["channel"] = 14,
                ["pwm_min"] = 1000, ["pwm_max"] = 1800, ["pwm_neutral"] = 1300, ["safe_pwm"] = 1000,
                ["hazardous"] = false, ["confirmation_count"] = 0,
            });
            PayloadController.ApplyProfile(peer.Config);
            try
            {
                using (var panel = new ActuatorControlPanel(peer.Config) { Dock = DockStyle.Fill })
                {
                    form.Controls.Add(panel); form.Show(); peer.Pump(80);
                    var slider = FindPayloadControl<System.Windows.Controls.Slider>(panel, "camera:slider");
                    var pwm = FindPayloadControl<System.Windows.Controls.TextBlock>(panel, "camera:pwm");
                    var safe = FindPayloadControl<System.Windows.Controls.Button>(panel, "camera:safe");
                    // The controller has the new target before the view shows it. The view is current with this status.
                    var status = GetField<System.Windows.Controls.TextBlock>(panel, "_status");
                    Check(FindPayloadControls(panel.WpfRoot, "camera:position").Count() == 0 && slider.Value == 1300 &&
                        pwm.Text == "Target —" && peer.ServoTargets.Length == 0,
                        "Continuous payload retained Activate, changed neutral, sent during construction or showed a target: " + pwm.Text);
                    var unsent = FindPayloadControl<System.Windows.Controls.TextBlock>(panel, "camera:unsent-safe");
                    Check(!unsent.IsVisible, "The panel shows an unsent Safe that does not exist");
                    PayloadController.Current.SetUnsentSafe("camera", true);
                    using (var later = new ActuatorControlPanel(peer.Config))
                    {
                        Check(unsent.IsVisible && FindPayloadControl<System.Windows.Controls.TextBlock>(later, "camera:unsent-safe")
                            .Visibility == System.Windows.Visibility.Visible, "The panel does not show that an input at Safe sent nothing");
                    }
                    PayloadController.Current.SetUnsentSafe("camera", false);
                    Check(!unsent.IsVisible, "The panel still shows an unsent Safe");
                    double originalWidth = slider.ActualWidth;
                    form.ClientSize = new Size(1100, 200); peer.Pump(10);
                    Check(slider.ActualWidth > originalWidth && slider.ActualWidth >= 350,
                        "Payload slider did not use the available horizontal space");
                    var image = new System.Windows.Media.Imaging.RenderTargetBitmap(
                        (int)panel.WpfRoot.ActualWidth, (int)panel.WpfRoot.ActualHeight, 96, 96,
                        System.Windows.Media.PixelFormats.Pbgra32);
                    image.Render(panel.WpfRoot);
                    var encoder = new System.Windows.Media.Imaging.PngBitmapEncoder();
                    encoder.Frames.Add(System.Windows.Media.Imaging.BitmapFrame.Create(image));
                    using (var output = File.Create(Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "payload-continuous.png")))
                    { encoder.Save(output); }
                    slider.Value = 1100;
                    slider.Value = 1800;
                    Check(pwm.Text == "Selected 1800 µs", "Slider did not preview the requested PWM immediately");
                    peer.Until(() => peer.ServoTargets.Length == 1 && status.Text == "Command accepted." &&
                        PayloadController.Current.TargetPwm("camera") == 1800, "direct slider command and acknowledgement");
                    Check(peer.ServoTargets[0] == (14, 1800), "Slider sent intermediate or uncalibrated PWM");
                    safe.RaiseEvent(new System.Windows.RoutedEventArgs(System.Windows.Controls.Primitives.ButtonBase.ClickEvent));
                    peer.Until(() => PayloadController.Current.TargetPwm("camera") == 1000 &&
                        peer.ServoTargets.Length == 2 && status.Text == "Camera pitch: Safe accepted.", "explicit Safe after slider movement");
                    Check(pwm.Text.Contains("1000") && slider.Value == 1000 && peer.ServoTargets[1] == (14, 1000),
                        "Safe did not update the payload target and PWM readout");
                    // Nobody reads the link, so no ACK comes and nobody knows the target.
                    peer.Connection.giveComport = true;
                    safe.RaiseEvent(new System.Windows.RoutedEventArgs(System.Windows.Controls.Primitives.ButtonBase.ClickEvent));
                    peer.Until(() => pwm.Text == "Target —", "unknown target during a direct Safe");
                    peer.Connection.giveComport = false;
                    peer.Until(() => PayloadController.Current.TargetPwm("camera") == 1000 && pwm.Text.Contains("1000"), "target after the ACK");
                    // A Safe from a joystick or a different page stops a slider value that waits in the panel.
                    int sent = peer.ServoTargets.Length;
                    slider.Value = 1600;
                    var other = PayloadController.Current.ActAsync("camera", "safe");
                    peer.Until(() => other.IsCompleted, "Safe from a different source"); peer.Pump(300);
                    Check(other.Result.Contains("Safe accepted") && peer.ServoTargets.Skip(sent).All(target => target == (14, 1000)),
                        "An old slider value moved the payload off an accepted Safe");
                    peer.Until(() => slider.Value == 1000 && pwm.Text.Contains("1000"), "slider at Safe");
                    SafeDuringSliderDrag(peer, slider, pwm);
                    sent = peer.ServoTargets.Length;
                    slider.Value = 1600;
                    panel.Dispose(); peer.Pump(100);
                    Check(peer.ServoTargets.Length == sent, "Disposed payload view sent its pending slider value");
                }
            }
            finally { PayloadController.Shutdown(); }
        }
    }
    // The operator holds the slider while a joystick sends Safe. The movement after the Safe does not move the payload.
    private static void SafeDuringSliderDrag(TrackingPeer peer, System.Windows.Controls.Slider slider, System.Windows.Controls.TextBlock pwm)
    {
        void Mouse(System.Windows.RoutedEvent action) => slider.RaiseEvent(new System.Windows.Input.MouseButtonEventArgs(
            System.Windows.Input.Mouse.PrimaryDevice, Environment.TickCount, System.Windows.Input.MouseButton.Left) { RoutedEvent = action });
        int sent = peer.ServoTargets.Length;
        Mouse(System.Windows.Input.Mouse.PreviewMouseDownEvent);
        slider.Value = 1500;
        peer.Until(() => peer.ServoTargets.Length == sent + 1 && pwm.Text.Contains("1500") && !PayloadController.HasPendingWork,
            "slider position before the Safe");
        var safe = PayloadController.Current.ActAsync("camera", "safe");
        peer.Until(() => safe.IsCompleted && slider.Value == 1000, "Safe during the slider movement");
        sent = peer.ServoTargets.Length;
        foreach (int value in new[] { 1550, 1600, 1650 }) { slider.Value = value; peer.Pump(120); }
        Check(peer.ServoTargets.Length == sent && pwm.Text.Contains("1000"), "A held slider moved the payload off an accepted Safe: " + pwm.Text);
        Mouse(System.Windows.Input.Mouse.PreviewMouseUpEvent);
        Check(slider.Value == 1000 && pwm.Text.Contains("1000"), "The slider does not show the Safe position after its release: " + slider.Value);
        Mouse(System.Windows.Input.Mouse.PreviewMouseDownEvent);
        slider.Value = 1400;
        peer.Until(() => peer.ServoTargets.Length == sent + 1 && peer.ServoTargets.Last() == (14, 1400), "slider position after a new press");
        Mouse(System.Windows.Input.Mouse.PreviewMouseUpEvent);
        peer.Until(() => !PayloadController.HasPendingWork, "end of the slider command");
    }
    // The common line shows only the last action. Each payload keeps its own result until its accepted Safe.
    private static void OwnPayloadResults()
    {
        using (var peer = new TrackingPeer())
        using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new Point(-2000, -2000), ClientSize = new Size(900, 400) })
        {
            peer.Config.ActuatorDefinitions = new JArray(
                new JObject { ["id"] = "drop", ["name"] = "Drop", ["behavior"] = "ServoToggle", ["channel"] = 9, ["safe_pwm"] = 1000,
                    ["hazardous"] = false, ["confirmation_count"] = 0 },
                new JObject { ["id"] = "lamp", ["name"] = "Lamp", ["behavior"] = "RelayToggle", ["channel"] = 2, ["safe_pwm"] = 1000,
                    ["hazardous"] = false, ["confirmation_count"] = 0 });
            PayloadController.ApplyProfile(peer.Config);
            try
            {
                using (var panel = new ActuatorControlPanel(peer.Config) { Dock = DockStyle.Fill })
                {
                    form.Controls.Add(panel); form.Show(); peer.Pump(80);
                    var owner = PayloadController.Current;
                    var drop = FindPayloadControl<System.Windows.Controls.TextBlock>(panel, "drop:outcome");
                    var lamp = FindPayloadControl<System.Windows.Controls.TextBlock>(panel, "lamp:outcome");
                    Check(!drop.IsVisible && !lamp.IsVisible, "A payload without a command shows a result");
                    peer.Connection.giveComport = true;
                    var both = new[] { owner.ActAsync("lamp", "safe"), owner.ActAsync("drop", "safe") };
                    peer.Until(() => drop.Text.StartsWith("Drop: Safe sent, not confirmed") && lamp.Text.StartsWith("Lamp: Safe sent, not confirmed") &&
                        drop.IsVisible && lamp.IsVisible, "own status of each payload");
                    // The end of the aircraft ends both Safes without an ACK.
                    peer.Connection.sysidcurrent = 202; peer.Until(() => both.All(safe => safe.IsCompleted), "end of both Safes");
                    peer.Until(() => !drop.IsVisible && !lamp.IsVisible, "no lock on a different aircraft");
                    peer.Connection.sysidcurrent = 201; peer.Connection.giveComport = false;
                    peer.Until(() => drop.IsVisible && lamp.IsVisible, "locks of the first aircraft after its selection");
                    var accepted = owner.ActAsync("drop", "safe");
                    peer.Until(() => accepted.IsCompleted && !drop.IsVisible, "accepted Safe of the first payload");
                    Check(accepted.Result.Contains("Safe accepted") && lamp.IsVisible && lamp.Text.StartsWith("Lamp: Aircraft or link changed"),
                        "The accepted Safe hid the result of a different payload: " + lamp.Text);
                    using (var later = new ActuatorControlPanel(peer.Config))
                    {
                        Check(FindPayloadControl<System.Windows.Controls.TextBlock>(later, "lamp:outcome").Text == lamp.Text &&
                            FindPayloadControl<System.Windows.Controls.TextBlock>(later, "drop:outcome").Visibility == System.Windows.Visibility.Collapsed,
                            "A new panel does not show which payload has no accepted Safe");
                    }
                }
            }
            finally { PayloadController.Shutdown(); }
        }
    }
    // A click shows no target before NOMAD sends it: not the first of three clicks, and not a refused click.
    private static void PayloadClicksShowNoTarget()
    {
        using (var peer = new TrackingPeer())
        using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new Point(-2000, -2000), ClientSize = new Size(900, 400) })
        {
            JObject Payload(string id, string behavior, int channel, int clicks) => new JObject { ["id"] = id, ["name"] = id,
                ["behavior"] = behavior, ["channel"] = channel, ["safe_pwm"] = 1000, ["hazardous"] = clicks > 1, ["confirmation_count"] = clicks };
            peer.Config.ActuatorDefinitions = new JArray(Payload("drop", "ServoToggle", 9, 3), Payload("arm", "ServoPosition", 10, 2));
            PayloadController.ApplyProfile(peer.Config);
            try
            {
                using (var panel = new ActuatorControlPanel(peer.Config) { Dock = DockStyle.Fill })
                {
                    form.Controls.Add(panel); form.Show(); peer.Pump(80);
                    var owner = PayloadController.Current;
                    var drop = FindPayloadControl<System.Windows.Controls.TextBlock>(panel, "drop:pwm");
                    var arm = FindPayloadControl<System.Windows.Controls.TextBlock>(panel, "arm:pwm");
                    var slider = FindPayloadControl<System.Windows.Controls.Slider>(panel, "arm:slider");
                    void Click(string id) { FindPayloadControl<System.Windows.Controls.Button>(panel, id).RaiseEvent(
                        new System.Windows.RoutedEventArgs(System.Windows.Controls.Primitives.ButtonBase.ClickEvent)); peer.Pump(120); }
                    Click("drop:activate"); Click("drop:activate");
                    Check(drop.Text == "Target —" && peer.ServoTargets.Length == 0, "A click that sent nothing shows a target: " + drop.Text);
                    Click("drop:activate");
                    peer.Until(() => drop.Text == "Target 2000 µs", "target after the third click");
                    peer.Connection.giveComport = true;
                    Click("arm:position"); Click("arm:position");
                    Check(owner.Status("arm").Contains("busy") && arm.Text == "Selected 1500 µs · Target —" && peer.ServoTargets.Length == 1,
                        "A refused click shows a target: " + arm.Text);
                    peer.Connection.giveComport = false;
                    slider.Value = 1700;
                    Check(arm.Text == "Selected 1700 µs", "The panel shows the slider value as a target: " + arm.Text);
                    Click("arm:safe");
                    peer.Until(() => arm.Text == "Target 1000 µs" && slider.Value == 1000, "target of the accepted Safe");
                    slider.Value = 1600; peer.Pump(120);
                    Check(arm.Text == "Selected 1600 µs · Target 1000 µs", "The panel lost the target or the slider value: " + arm.Text);
                }
            }
            finally { PayloadController.Shutdown(); }
        }
    }
    // The servo gimbal waits during a slider command, so its stream does not put the ACK in doubt. A Safe still goes first.
    private static void SliderDuringServoStream()
    {
        using (var peer = new TrackingPeer())
        using (var form = new Form { ShowInTaskbar = false, StartPosition = FormStartPosition.Manual,
            Location = new Point(-2000, -2000), ClientSize = new Size(900, 200) })
        {
            peer.Config.VideoInputs.Add(new VideoInputProfile { Name = "Servo camera",
                ServoGimbalAxes = new System.Collections.Generic.List<ServoGimbalAxis> { PitchServo(), new ServoGimbalAxis { Axis = "Yaw", Channel = 15 } } });
            peer.Config.SelectedVideoInputName = "Servo camera";
            GimbalController.ApplyProfile(peer.Config); GimbalController.ClaimTracking();
            peer.Config.ActuatorDefinitions = new JArray(new JObject
            { ["id"] = "winch", ["name"] = "Winch", ["behavior"] = "ServoPosition", ["channel"] = 10, ["safe_pwm"] = 1000,
                ["hazardous"] = false, ["confirmation_count"] = 0 });
            PayloadController.ApplyProfile(peer.Config);
            try
            {
                using (var panel = new ActuatorControlPanel(peer.Config) { Dock = DockStyle.Fill })
                {
                    form.Controls.Add(panel); form.Show(); peer.Pump(80);
                    var slider = FindPayloadControl<System.Windows.Controls.Slider>(panel, "winch:slider");
                    var pwm = FindPayloadControl<System.Windows.Controls.TextBlock>(panel, "winch:pwm");
                    var safe = FindPayloadControl<System.Windows.Controls.Button>(panel, "winch:safe");
                    var owner = PayloadController.Current;
                    int angle = 0;
                    int[] Winch() => peer.ServoTargets.Where(target => target.Channel == 10).Select(target => target.Pwm).ToArray();
                    void Stream()
                    {
                        int before = peer.ServoTargets.Length;
                        angle = (angle + 1) % 40;
                        var frame = GimbalController.RequestTrackingTargetAsync(angle, angle, OutputController.Generation,
                            GimbalController.ManualRevision, () => true);
                        peer.Until(() => frame.IsCompleted, "servo stream frame");
                        Check(frame.Result.Submitted, "The servo stream stopped: " + frame.Result.Message);
                        peer.Until(() => peer.ServoTargets.Length >= before + 2, "servo stream at the aircraft");
                    }
                    void Slide()
                    {
                        for (int step = 1; step <= 20; step++)
                        {
                            int target = 1500 + step * 20, sent = Winch().Length;
                            Stream();
                            slider.Value = target;
                            peer.Until(() => Winch().Length > sent && !PayloadController.HasPendingWork, "slider position " + step);
                            Check(Winch().Length == sent + 1 && Winch().Last() == target, "The slider sent a different position");
                            Check(owner.Status("winch") == "Command accepted." && owner.TargetPwm("winch") == target,
                                "The gimbal stream put the slider in doubt: " + owner.Status("winch"));
                            // The panel gets the change through the message queue.
                            peer.Until(() => pwm.Text == "Target " + target + " µs", "target in the panel");
                        }
                    }
                    // The first frame of the stream waits for its own ACK. The next frames do not.
                    Stream();
                    Slide();
                    safe.RaiseEvent(new System.Windows.RoutedEventArgs(System.Windows.Controls.Primitives.ButtonBase.ClickEvent));
                    peer.Until(() => owner.Status("winch").Contains("Safe accepted"), "Safe between the slider positions");
                    Check(Winch().Last() == 1000 && owner.TargetPwm("winch") == 1000 && slider.Value == 1000,
                        "The Safe did not win against the slider");
                    Slide();
                    peer.Connection.sysidcurrent = 202;
                    peer.Until(() => pwm.Text == "Target —", "no target after a change of the aircraft");
                }
            }
            finally { PayloadController.Shutdown(); }
        }
    }
    // The payload commands depend on this property of Mission Planner: a packet reader gets each ACK, also while a request of
    // Mission Planner holds the link and reads the packets itself. The sequence numbers stay complete.
    private static void AckReachesReaderOnHeldLink()
    {
        using (var peer = new TrackingPeer())
        {
            var sequence = new System.Collections.Concurrent.ConcurrentQueue<byte>();
            peer.Observer = (packet, time) => sequence.Enqueue(packet.seq);
            int acks = 0;
            Action<MissionPlanner.MAVLinkInterface, MAVLink.MAVLinkMessage> reader = (link, packet) =>
            {
                if (link == peer.Connection && packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.COMMAND_ACK &&
                    packet.ToStructure<MAVLink.mavlink_command_ack_t>().command == (ushort)MAVLink.MAV_CMD.DO_SET_SERVO)
                { System.Threading.Interlocked.Increment(ref acks); }
            };
            LinkPackets.Watch(peer.Connection); LinkPackets.Received += reader;
            try
            {
                // The synthetic aircraft answers neither request, so each one holds the link until its own timeout.
                var holders = new Func<System.Threading.Tasks.Task>[]
                {
                    () => peer.Connection.GetParamAsync(201, 42, "NO_ANSWER"),
                    () => peer.Connection.doCommandAsync(201, 42, MAVLink.MAV_CMD.DO_SET_RELAY, 1, 0, 0, 0, 0, 0, 0),
                };
                foreach (var hold in holders)
                {
                    int before = System.Threading.Volatile.Read(ref acks);
                    var holder = System.Threading.Tasks.Task.Run(hold);
                    peer.Until(() => peer.Connection.giveComport, "held link");
                    for (int write = 1; write <= 3; write++)
                    {
                        peer.Connection.sendPacket(new MAVLink.mavlink_command_long_t { target_system = 201, target_component = 42,
                            command = (ushort)MAVLink.MAV_CMD.DO_SET_SERVO, param1 = 9, param2 = 1000 + write }, 201, 42);
                        peer.Until(() => System.Threading.Volatile.Read(ref acks) == before + write, "ACK of the direct write " + write);
                    }
                    Check(peer.Connection.giveComport && !holder.IsCompleted, "The holder did not hold the link during the direct writes");
                    var clock = System.Diagnostics.Stopwatch.StartNew();
                    while (!holder.IsCompleted && clock.ElapsedMilliseconds < 20000) { peer.Pump(20); }
                    Check(holder.IsFaulted && !peer.Connection.giveComport, "The holder did not end with its own timeout: " + holder.Status);
                }
                peer.Pump(50);
                var numbers = sequence.ToArray();
                Check(numbers.Length >= 6 && numbers.Skip(1).Select((number, index) => (byte)(number - numbers[index])).All(step => step == 1),
                    "The frames have gaps or repeats in their sequence numbers: " + string.Join(" ", numbers));
            }
            finally { LinkPackets.Received -= reader; }
        }
    }
    // At the end of a command with an ACK, Mission Planner removes the oldest subscription to COMMAND_ACK of the same aircraft.
    // NOMAD must still get the ACK of its Safe after that.
    private static void SafeAfterMissionPlannerCommand()
    {
        using (var peer = new TrackingPeer())
        {
            peer.Config.ActuatorDefinitions = new JArray(new JObject
            { ["id"] = "drop", ["name"] = "Drop", ["behavior"] = "ServoToggle", ["channel"] = 9, ["safe_pwm"] = 1000,
                ["hazardous"] = false, ["confirmation_count"] = 0 });
            PayloadController.ApplyProfile(peer.Config);
            try
            {
                for (int round = 1; round <= 2; round++)
                {
                    var command = System.Threading.Tasks.Task.Run(() => peer.Connection.doCommandAsync(201, 42,
                        MAVLink.MAV_CMD.DO_SET_SERVO, 11, 1500, 0, 0, 0, 0, 0));
                    peer.Until(() => command.IsCompleted, "command of Mission Planner");
                    Check(command.Result, "The aircraft did not accept the command of Mission Planner");
                    var safe = PayloadController.Current.ActAsync("drop", "safe");
                    peer.Until(() => safe.IsCompleted, "ACK of the Safe after a command of Mission Planner, round " + round);
                    Check(safe.Result.Contains("Safe accepted") && peer.ServoTargets.Count(target => target == (9, 1000)) == round,
                        "The Safe after a command of Mission Planner: " + safe.Result);
                }
            }
            finally { PayloadController.Shutdown(); }
        }
    }
    // Mission Planner's own link class on a loopback peer. Its own request holds the link all the time and gets no answer.
    private static void SafeOnBusyMissionPlannerLink()
    {
        using (var peer = new TrackingPeer())
        {
            peer.Config.ActuatorDefinitions = new JArray(new JObject
            { ["id"] = "drop", ["name"] = "Drop", ["behavior"] = "ServoToggle", ["channel"] = 9, ["safe_pwm"] = 1000,
                ["hazardous"] = false, ["confirmation_count"] = 0 });
            PayloadController.ApplyProfile(peer.Config);
            try
            {
                var owner = PayloadController.Current;
                var holder = System.Threading.Tasks.Task.Run(() => peer.Connection.doCommandAsync(201, 42,
                    MAVLink.MAV_CMD.DO_SET_RELAY, 1, 0, 0, 0, 0, 0, 0));
                peer.Until(() => peer.Connection.giveComport, "held link");
                var refused = owner.ActAsync("drop", "activate");
                peer.Until(() => refused.IsCompleted, "refused activation");
                Check(refused.Result.Contains("busy") && peer.ServoTargets.Length == 0, "An activation went out on a busy link: " + refused.Result);
                peer.ServoAckLimit = 1;
                foreach (int frames in new[] { 1, 3 })
                {
                    // The second Safe gets no answer at first.
                    var safe = owner.ActAsync("drop", "safe");
                    if (frames == 3)
                    {
                        peer.Until(() => peer.ServoTargets.Length == 3, "Safe without an answer, sent again");
                        Check(!safe.IsCompleted && owner.Status("drop").Contains("Safe sent, not confirmed"), "A Safe without an answer: " + owner.Status("drop"));
                        peer.ServoAckLimit = int.MaxValue;
                    }
                    peer.Until(() => safe.IsCompleted, "answer to the Safe on the held link");
                    Check(safe.Result.Contains("Safe accepted") && peer.Connection.giveComport && !holder.IsCompleted &&
                        peer.ServoTargets.All(target => target == (9, 1000)), "The Safe needed the link for itself: " + safe.Result);
                    if (frames == 1) { Check(peer.ServoTargets.Length == 1, "The first ACK did not count: " + peer.ServoTargets.Length); }
                }
                var clock = System.Diagnostics.Stopwatch.StartNew();
                while (!holder.IsCompleted && clock.ElapsedMilliseconds < 20000) { peer.Pump(20); }
                Check(holder.IsFaulted && !peer.Connection.giveComport, "The request of Mission Planner did not end by itself: " + holder.Status);
                var activation = owner.ActAsync("drop", "activate");
                peer.Until(() => activation.IsCompleted, "activation on the free link");
                Check(activation.Result == "Command accepted." && !peer.Connection.giveComport, "Activation on the free link: " + activation.Result);
            }
            finally { PayloadController.Shutdown(); }
        }
    }
    private static void GimbalReportsWaitForSlot()
    {
        using (var peer = new TrackingPeer())
        using (var history = new VideoMotionHistory(peer.Config))
        {
            peer.Connection.MAV.param["MNT1_TYPE"] = new MAVLink.MAVLinkParam("MNT1_TYPE", 1, MAVLink.MAV_PARAM_TYPE.INT8, null);
            var busy = typeof(OutputController).GetField("_payloadBusy", BindingFlags.NonPublic | BindingFlags.Static);
            busy.SetValue(null, true);
            try
            {
                history.Capture(System.Diagnostics.Stopwatch.GetTimestamp(), MotionProfile); peer.Pump(300);
                Check(peer.IntervalRequests.Length == 0, "The gimbal report request went out while a different request used the link");
            }
            finally { busy.SetValue(null, false); }
            history.Capture(System.Diagnostics.Stopwatch.GetTimestamp(), MotionProfile);
            peer.Until(() => peer.IntervalRequests.Length == 1, "gimbal report request on the free link");
        }
    }
    private static T FindPayloadControl<T>(ActuatorControlPanel panel, string id) where T : System.Windows.DependencyObject =>
        FindPayloadControls(panel.WpfRoot, id).OfType<T>().Single();

    private static System.Collections.Generic.IEnumerable<System.Windows.DependencyObject> FindPayloadControls(
        System.Windows.DependencyObject parent, string id)
    {
        if (System.Windows.Automation.AutomationProperties.GetAutomationId(parent) == id) { yield return parent; }
        foreach (object child in System.Windows.LogicalTreeHelper.GetChildren(parent))
        {
            if (child is System.Windows.DependencyObject element)
            {
                foreach (var result in FindPayloadControls(element, id)) { yield return result; }
            }
        }
    }

}
