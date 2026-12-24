// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Threading;
using System.Windows.Forms;
using MissionPlanner;
using MissionPlanner.Comms;
using NOMAD.MissionPlanner;

internal static partial class VideoLifetimeTests
{
    // Why gimbal tracking is or is not armed, for a failed check.
    private static string ArmingState(EmbeddedVideoPlayer player, TrackingPeer peer)
    {
        var attitude = peer.Connection.MAV.getPacketLast((uint)MAVLink.MAVLINK_MSG_ID.ATTITUDE);
        return player.TrackingStatus + "; tracking=" + player.IsTracking + ", ready=" + player.RegionReady +
            ", commands=" + player.SubmittedTrackingCommands + ", sample age=" + LatestSampleAge(player).ToString("F2") +
            " s, attitude age=" + (attitude == null ? "none" :
            (DateTime.UtcNow - attitude.rxtime).TotalSeconds.ToString("F2") + " s") + ", request in flight=" +
            (GetField<int>(player, "_trackingInFlight") != 0) + ", events=" + string.Join("; ",
            GetField<Queue<TrackingTransition>>(player, "_trackingEvents")
                .Select(item => item.Transition + ":" + item.Reason));
    }

    // The first passes of a new window compile and lay out its controls, which takes over 0.5 s on a cold or slow
    // computer. Tracking then refuses the video and telemetry of before, as it must. This shows frames until one frame
    // and its layout take under half of that limit, so the case starts with a window that is ready. It accepts and
    // prints at most 3 slow passes: a pass that stays slow is a fault of the video view.
    private static void SettleWindow(TrackingPeer peer, EmbeddedVideoPlayer player, FakeVideoPipeline pipeline)
    {
        // The first call loads code. The cases call it directly after the start of the tracking, also when nothing is wrong.
        ArmingState(player, peer);
        for (int slow = 1; ; slow++)
        {
            var clock = Stopwatch.StartNew();
            PlayerVisionFrame(player, pipeline, Color.Blue); peer.Pump(20);
            long pass = clock.ElapsedMilliseconds;
            if (pass < 250) { return; }
            Console.WriteLine("  slow window pass " + slow + ": " + pass + " ms");
            Check(slow <= 3, "The window did not settle: one frame and its layout took " + pass + " ms after 3 slow passes");
        }
    }

    // NOMAD knows the angles, as after a click on Center. Sends nothing.
    private static void SentAngles(float pitch) =>
        GimbalController.Record(GimbalController.BindingRevision, new GimbalDispatch(null, pitch, 0, 0));

    private sealed class TrackingPeer : IDisposable
    {
        internal readonly NOMADConfig Config = new NOMADConfig { AircraftName = "Synthetic tracking peer" };
        internal readonly MAVLinkInterface Connection = new MAVLinkInterface();
        private readonly TcpListener _listener = new TcpListener(IPAddress.Loopback, 0);
        private readonly TcpClient _server;
        private readonly TcpSerial _serial = new TcpSerial { autoReconnect = false };
        // _worker is the aircraft's receiver. _link is its transmitter and Mission Planner's packet reader: Mission
        // Planner reads a link on its own thread too, so a slow UI step never makes the telemetry old.
        private readonly Thread _worker, _link;
        private readonly MAVLink.MavlinkParse _encoder = new MAVLink.MavlinkParse();
        private readonly object _gate = new object();
        private readonly Func<MAVLinkInterface> _previousConnection;
        private volatile bool _stopping;
        // Where the worker is, for the diagnostic when it does not stop.
        private volatile string _workerState = "not started";
        private volatile Exception _failure;
        private int _mountTargets;
        private readonly List<(int Channel, int Pwm)> _servoTargets = new List<(int Channel, int Pwm)>();
        internal (int Channel, int Pwm)[] ServoTargets { get { lock (_gate) { return _servoTargets.ToArray(); } } }
        private readonly List<(int Message, int Microseconds)> _intervals = new List<(int, int)>();
        internal (int Message, int Microseconds)[] IntervalRequests { get { lock (_gate) { return _intervals.ToArray(); } } }
        internal volatile bool StreamAttitude = true, StreamHeartbeat = true;
        // The boot clock of the autopilot, and how it answers TIMESYNC: the delay of the request and of the answer.
        private long _bootTicks = Stopwatch.GetTimestamp();
        internal uint BootMs => 1 + (uint)((Stopwatch.GetTimestamp() - Interlocked.Read(ref _bootTicks)) * 1000 /
            Stopwatch.Frequency);
        // The time of this boot time, in Stopwatch ticks.
        internal long Ticks(uint bootMs) => Interlocked.Read(ref _bootTicks) + (bootMs - 1L) * Stopwatch.Frequency / 1000;
        internal volatile bool AnswerClock = true, AnswerIntervals = true;
        internal volatile int ClockUpMs, ClockDownMs;
        // Another station uses TIMESYNC too: its answer comes directly after the one for NOMAD.
        internal volatile bool OtherStation;
        internal void Reboot() => Interlocked.Exchange(ref _bootTicks, Stopwatch.GetTimestamp());
        // Optional: sees each packet NOMAD sent, with the Stopwatch time the peer decoded it (on the peer thread).
        internal volatile Action<MAVLink.MAVLinkMessage, long> Observer;
        internal int ServoAckLimit = int.MaxValue, ServoAckDelayMs;
        // False: the aircraft gets no time or report request, so it does not confirm a payload command.
        internal volatile bool Reports = true;
        private readonly Stopwatch _clock = Stopwatch.StartNew();
        // Optional: the peer gives no servo ACK before this event.
        internal volatile ManualResetEventSlim HeldServoAck;
        private float _heading;
        private uint? _boot;
        private uint _marker;
        private long _attitudeTicks, _heartbeatTicks;
        private (uint Mode, bool Armed)? _heartbeat;
        internal int MountTargets => Volatile.Read(ref _mountTargets);

        internal TrackingPeer()
        {
            _stalls.Aircraft(true);
            string metadata = MissionPlanner.Utilities.Settings.GetDataDirectory();
            Check(Path.GetFileName(metadata.TrimEnd(Path.DirectorySeparatorChar)).StartsWith("NOMAD-VideoTests-"),
                "Synthetic tracking metadata must never use the operator's host cache");
            Directory.CreateDirectory(metadata);
            foreach (string vehicle in new[] { "SITL", "AP_Periph", "ArduSub", "Rover", "ArduCopter",
                "ArduPlane", "AntennaTracker", "Blimp", "Heli" })
            {
                File.WriteAllText(Path.Combine(metadata, vehicle + ".apm.pdef.xml"),
                    "<paramfile><vehicles><parameters name=\"" + vehicle + "\"><param name=\"" + vehicle +
                    ":FLTMODE1\"><values><value code=\"4\">Guided</value><value code=\"9\">Land</value>" +
                    "</values></param></parameters></vehicles></paramfile>");
            }
            _previousConnection = OutputController.CurrentConnection;
            // A new aircraft got no obstacle points of an earlier case, so a command has no quiet start.
            typeof(TargetFollowController).GetField("_obstacleWrittenTicks", System.Reflection.BindingFlags.Static |
                System.Reflection.BindingFlags.NonPublic).SetValue(null, 0L);
            // NOMAD asked an earlier aircraft for its clock: the next request must not wait for that.
            typeof(AutopilotClock).GetField("_asked", System.Reflection.BindingFlags.Static |
                System.Reflection.BindingFlags.NonPublic).SetValue(null, 0L);
            _listener.Start();
            _serial.client = new TcpClient("127.0.0.1", ((IPEndPoint)_listener.LocalEndpoint).Port);
            _server = _listener.AcceptTcpClient();
            _server.ReceiveTimeout = 100;
            Connection.BaseStream = _serial;
            Connection.sysidcurrent = 201; Connection.compidcurrent = 42;
            // As the plugin does: before the link has data. The reader finds the aircraft, and Mission Planner then subscribes.
            LinkPackets.Watch(Connection);
            _worker = new Thread(Respond) { IsBackground = true };
            _worker.Start();
            _link = new Thread(Link) { IsBackground = true };
            _link.Start();
            OutputController.CurrentConnection = () => Connection;
            Config.AudioAlerts = false; AudioAlerts.Shutdown();  // No speech on the computer that runs the tests.
            OutputController.Initialize(Config);
            GimbalController.ApplyProfile(Config);
            SentAngles(0);  // Tracking needs a known angle.
            Heartbeat(4); Pump(80);
            Until(() => Connection.MAV.getPacketLast((uint)MAVLink.MAVLINK_MSG_ID.ATTITUDE) != null,
                "initial selected attitude");
        }

        internal void Heartbeat(uint mode, bool armed = true)
        {
            lock (_gate)
            {
                _heartbeat = (mode, armed); _heartbeatTicks = Stopwatch.GetTimestamp();
                Send(MAVLink.MAVLINK_MSG_ID.HEARTBEAT, new MAVLink.mavlink_heartbeat_t
                {
                    autopilot = (byte)MAVLink.MAV_AUTOPILOT.ARDUPILOTMEGA, type = (byte)MAVLink.MAV_TYPE.QUADROTOR,
                    base_mode = (byte)(armed ? 129 : 1), custom_mode = mode, mavlink_version = 3,
                    system_status = (byte)MAVLink.MAV_STATE.ACTIVE,
                });
            }
        }

        internal void Pump(int milliseconds, bool dispatchUi = true, bool precise = false)
        {
            var clock = Stopwatch.StartNew();
            while (clock.ElapsedMilliseconds < milliseconds)
            {
                if (precise) { Thread.Yield(); } else { Thread.Sleep(1); }
                if (dispatchUi) { Application.DoEvents(); }
                if (_failure != null) { throw new InvalidOperationException("Synthetic tracking peer failed", _failure); }
            }
        }

        private void Link()
        {
            try
            {
                while (!_stopping)
                {
                    Stream();
                    // Not readPacket(): it waits for a free thread of the pool. With all of them busy, .NET adds one
                    // each 0.5 s, which stopped this link, and before it the UI thread, on computers with few cores.
                    if (!Connection.giveComport && _serial.BytesToRead > 0)
                    { Connection.readPacketAsync().GetAwaiter().GetResult(); }
                    else { Thread.Sleep(1); }
                }
            }
            catch (Exception error) { if (!_stopping) { _failure = error; } }
        }

        // The autopilot streams its attitude at 10 Hz and its heartbeat at 1 Hz. Under _gate, so an older heading or
        // mode never follows a newer one.
        private void Stream()
        {
            lock (_gate)
            {
                long now = Stopwatch.GetTimestamp();
                if (!StreamAttitude) { return; }
                if ((now - _attitudeTicks) / (double)Stopwatch.Frequency > .1) { Attitude(_heading, boot: _boot); }
                if (StreamHeartbeat && _heartbeat.HasValue && (now - _heartbeatTicks) / (double)Stopwatch.Frequency > 1)
                { Heartbeat(_heartbeat.Value.Mode, _heartbeat.Value.Armed); }
            }
        }

        internal void Attitude(float radians, byte system = 201, uint? boot = null, float rollDegrees = 0)
        {
            lock (_gate)
            {
                if (system == 201) { _heading = radians; _boot = boot; _attitudeTicks = Stopwatch.GetTimestamp(); }
                Send(MAVLink.MAVLINK_MSG_ID.ATTITUDE,
                    new MAVLink.mavlink_attitude_t { time_boot_ms = boot ?? BootMs, yaw = radians,
                        roll = rollDegrees * (float)Math.PI / 180 }, system);
            }
        }

        // Waits until Mission Planner holds a heartbeat and an attitude sent now, with the current mode and heading. It
        // runs no UI work, so the video on screen does not get old meanwhile.
        internal void Refresh()
        {
            var heartbeat = Latest(MAVLink.MAVLINK_MSG_ID.HEARTBEAT);
            var attitude = Latest(MAVLink.MAVLINK_MSG_ID.ATTITUDE);
            Heartbeat(_heartbeat.Value.Mode, _heartbeat.Value.Armed); Attitude(_heading);
            Until(() => !ReferenceEquals(Latest(MAVLink.MAVLINK_MSG_ID.HEARTBEAT), heartbeat) &&
                !ReferenceEquals(Latest(MAVLink.MAVLINK_MSG_ID.ATTITUDE), attitude) &&
                Latest(MAVLink.MAVLINK_MSG_ID.ATTITUDE).ToStructure<MAVLink.mavlink_attitude_t>().yaw == _heading,
                () => "a new heartbeat and attitude in Mission Planner", dispatchUi: false);
        }

        // Waits until Mission Planner holds all packets that the aircraft sent before, then this time more, so that the
        // next step is later than the packets. The link keeps the order: a marker that is sent now arrives last.
        internal void Receive(int milliseconds = 20)
        {
            uint marker = ++_marker;
            Send(MAVLink.MAVLINK_MSG_ID.DEBUG, new MAVLink.mavlink_debug_t { time_boot_ms = marker });
            Until(() => Latest(MAVLink.MAVLINK_MSG_ID.DEBUG)?.ToStructure<MAVLink.mavlink_debug_t>().time_boot_ms ==
                marker, "the packets of the aircraft in Mission Planner");
            Pump(milliseconds);
        }

        // A frame uses the newest pose that Mission Planner holds when the frame arrives. This waits until it holds
        // this position and new telemetry, then 20 ms (over one step of the packet clock), so that the next frame is
        // later than the position. The UI messages that wait run first. A pose needs the clock of the aircraft, and NOMAD
        // asks for it with the first frame, so without this wait the first pose is a matter of luck.
        internal void Position(double latitude, double longitude, double altitude, double homeAltitude)
        {
            // After NOMAD closed or got a new profile, it has no aircraft with this configuration.
            if (OutputController.CaptureTarget(Config) != null) { ReadClock(); }
            Pump(20);
            var position = Latest(MAVLink.MAVLINK_MSG_ID.GLOBAL_POSITION_INT);
            MotionPosition(latitude, longitude, altitude, homeAltitude);
            Until(() => !ReferenceEquals(Latest(MAVLink.MAVLINK_MSG_ID.GLOBAL_POSITION_INT), position),
                () => "a new position in Mission Planner", dispatchUi: false);
            Refresh(); Pump(20, dispatchUi: false);
        }

        internal MAVLink.MAVLinkMessage Latest(MAVLink.MAVLINK_MSG_ID id) => Connection.MAV.getPacketLast((uint)id);

        internal void MotionPosition(double latitude, double longitude, double altitude, double homeAltitude,
            byte fix = 3, uint? boot = null, bool sendHome = true, double northSpeed = 0)
        {
            if (sendHome) { Send(MAVLink.MAVLINK_MSG_ID.HOME_POSITION, new MAVLink.mavlink_home_position_t
            { latitude = 450000000, longitude = 0, altitude = (int)(homeAltitude * 1000) }); }
            Send(MAVLink.MAVLINK_MSG_ID.GPS_RAW_INT, new MAVLink.mavlink_gps_raw_int_t { fix_type = fix });
            Send(MAVLink.MAVLINK_MSG_ID.GLOBAL_POSITION_INT, new MAVLink.mavlink_global_position_int_t
            { lat = (int)(latitude * 1e7), lon = (int)(longitude * 1e7), alt = (int)(altitude * 1000),
                relative_alt = (int)((altitude - homeAltitude) * 1000), time_boot_ms = boot ?? BootMs,
                vx = (short)(northSpeed * 100) });
        }

        // What a NOMAD flight command needs from the aircraft: a fresh position and the answer of its clock.
        internal void ReadyToFly()
        {
            ReadClock();
            MotionPosition(45, 0, 150, 100); Receive(100);
        }

        internal void ReadClock()
        {
            var target = OutputController.CaptureTarget(Config);
            Until(() => { AutopilotClock.Ask(target); return AutopilotClock.TryAge(target, BootMs, out _); },
                "the answer to TIMESYNC");
        }

        // NOMAD asks for the clock each second on a thread of its own. A test that stalls the next write must not get that one.
        internal void NoClockRequest()
        {
            object Clock(string name, object value = null)
            {
                var field = typeof(AutopilotClock).GetField(name, System.Reflection.BindingFlags.Static | System.Reflection.BindingFlags.NonPublic);
                if (value != null) { field.SetValue(null, value); }
                return field.GetValue(null);
            }
            Until(() => { Clock("_asked", Stopwatch.GetTimestamp()); return Clock("_sending") == null; }, "the end of the clock request");
        }

        internal void Clock(long tc1, long ts1) =>
            Send(MAVLink.MAVLINK_MSG_ID.TIMESYNC, new MAVLink.mavlink_timesync_t { tc1 = tc1, ts1 = ts1 });

        internal void MotionMount(byte device, byte system = 201, double yawDegrees = 30, double pitchDegrees = -45,
            uint? boot = null)
        {
            double yaw = yawDegrees * Math.PI / 360, pitch = pitchDegrees * Math.PI / 360;
            Send(MAVLink.MAVLINK_MSG_ID.GIMBAL_DEVICE_ATTITUDE_STATUS,
                new MAVLink.mavlink_gimbal_device_attitude_status_t { gimbal_device_id = device, flags = 32,
                    time_boot_ms = boot ?? BootMs,
                    q = new[] { (float)(Math.Cos(yaw) * Math.Cos(pitch)), (float)(-Math.Sin(yaw) * Math.Sin(pitch)),
                        (float)(Math.Cos(yaw) * Math.Sin(pitch)), (float)(Math.Sin(yaw) * Math.Cos(pitch)) } }, system);
        }

        internal void Until(Func<bool> condition, string diagnostic) => Until(condition, () => diagnostic);

        internal void Until(Func<bool> condition, Func<string> diagnostic, bool dispatchUi = true)
        {
            var clock = Stopwatch.StartNew();
            while (!condition() && clock.ElapsedMilliseconds < 8000) { Pump(5, dispatchUi); }
            Check(condition(), "Timed out: " + diagnostic());
        }

        private void Respond()
        {
            var parser = new MAVLink.MavlinkParse();
            var socket = _server.Client;
            while (!_stopping)
            {
                try
                {
                    // The reader owns its stop: it waits at most 20 ms at a time and enters the parser only when
                    // bytes have arrived. It is never inside a blocking receive on a quiet socket when Dispose
                    // closes it, so it does not depend on the close to interrupt that receive.
                    _workerState = "waiting for data";
                    if (!socket.Poll(20000, SelectMode.SelectRead)) { continue; }
                    if (socket.Available == 0) { _workerState = "closed by Mission Planner"; return; }
                    _workerState = "reading a packet";
                    var packet = parser.ReadPacket(_server.GetStream());
                    if (packet == null) { continue; }
                    _workerState = "handling message " + packet.msgid;
                    Observer?.Invoke(packet, Stopwatch.GetTimestamp());
                    if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.TIMESYNC)
                    {
                        var request = packet.ToStructure<MAVLink.mavlink_timesync_t>();
                        if (request.tc1 != 0 || !AnswerClock) { continue; }
                        if (ClockUpMs > 0) { Thread.Sleep(ClockUpMs); }
                        long clock = BootMs * 1000000L;
                        if (ClockDownMs > 0) { Thread.Sleep(ClockDownMs); }
                        Clock(clock, request.ts1);
                        if (OtherStation) { Clock(clock, request.ts1 + 12345); }
                    }
                    else if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.MOUNT_CONTROL)
                    { Interlocked.Increment(ref _mountTargets); }
                    else if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.TIMESYNC && Reports)
                    {
                        Send(MAVLink.MAVLINK_MSG_ID.TIMESYNC, new MAVLink.mavlink_timesync_t
                        { tc1 = _clock.ElapsedMilliseconds * 1000000 + 1, ts1 = packet.ToStructure<MAVLink.mavlink_timesync_t>().ts1 });
                    }
                    else if (packet.msgid == (uint)MAVLink.MAVLINK_MSG_ID.COMMAND_LONG)
                    {
                        var command = packet.ToStructure<MAVLink.mavlink_command_long_t>();
                        if (command.command == (ushort)MAVLink.MAV_CMD.REQUEST_MESSAGE && Reports) { SendReport((int)command.param1); }
                        if (command.command == (ushort)MAVLink.MAV_CMD.DO_MOUNT_CONTROL)
                        { Interlocked.Increment(ref _mountTargets); }
                        else if (command.command == (ushort)MAVLink.MAV_CMD.SET_MESSAGE_INTERVAL)
                        {
                            lock (_gate) { _intervals.Add(((int)command.param1, (int)command.param2)); }
                            if (!AnswerIntervals) { continue; }
                            Send(MAVLink.MAVLINK_MSG_ID.COMMAND_ACK, new MAVLink.mavlink_command_ack_t
                            { command = command.command, result = (byte)MAVLink.MAV_RESULT.ACCEPTED });
                        }
                        else if (command.command == (ushort)MAVLink.MAV_CMD.DO_SET_SERVO)
                        {
                            bool acknowledge;
                            lock (_gate)
                            {
                                _servoTargets.Add(((int)command.param1, (int)command.param2));
                                acknowledge = _servoTargets.Count <= ServoAckLimit;
                            }
                            if (acknowledge)
                            {
                                if (ServoAckDelayMs > 0) { Thread.Sleep(ServoAckDelayMs); }
                                HeldServoAck?.Wait(1500);
                                Send(MAVLink.MAVLINK_MSG_ID.COMMAND_ACK, new MAVLink.mavlink_command_ack_t
                                { command = command.command, result = (byte)MAVLink.MAV_RESULT.ACCEPTED });
                            }
                        }
                    }
                }
                catch (IOException) { }
                catch (ObjectDisposedException) { }
                catch (SocketException) { }
                catch (Exception error) { _failure = error; _workerState = "failed: " + error.GetType().Name; return; }
            }
            _workerState = "stopped";
        }

        // The aircraft does each servo command at once. It has no RELAY_STATUS.
        private void SendReport(int message)
        {
            int Pwm(int channel) { lock (_gate) { return _servoTargets.LastOrDefault(target => target.Channel == channel).Pwm; } }
            if (message == (int)MAVLink.MAVLINK_MSG_ID.SYS_STATUS)
            {
                Send(MAVLink.MAVLINK_MSG_ID.SYS_STATUS, new MAVLink.mavlink_sys_status_t
                { onboard_control_sensors_enabled = (uint)MAVLink.MAV_SYS_STATUS_SENSOR.MOTOR_OUTPUTS });
            }
            else if (message == (int)MAVLink.MAVLINK_MSG_ID.SERVO_OUTPUT_RAW)
            {
                Send(MAVLink.MAVLINK_MSG_ID.SERVO_OUTPUT_RAW, new MAVLink.mavlink_servo_output_raw_t
                {
                    time_usec = (uint)(_clock.ElapsedMilliseconds * 1000), servo9_raw = (ushort)Pwm(9), servo10_raw = (ushort)Pwm(10),
                    servo14_raw = (ushort)Pwm(14), servo15_raw = (ushort)Pwm(15),
                });
            }
        }

        internal void Send(MAVLink.MAVLINK_MSG_ID id, object payload, byte system = 201)
        {
            lock (_gate)
            {
                byte[] bytes = _encoder.GenerateMAVLinkPacket20(id, payload, false, system, 42, -1);
                _server.GetStream().Write(bytes, 0, bytes.Length);
            }
        }

        public void Dispose()
        {
            _stalls.Aircraft(false);
            _stopping = true;
            Observer = null;
            Check(_link.Join(2000), "Synthetic tracking link failed to stop in 2 s: " + _link.ThreadState);
            _server.Close();
            Connection.Close();
            // The worker checks _stopping at least every 20 ms; 2 s leaves room for a loaded host.
            Check(_worker.Join(2000), "Synthetic tracking peer failed to stop in 2 s: worker was " + _workerState +
                ", thread state " + _worker.ThreadState);
            _listener.Stop();
            OutputController.Shutdown();
            OutputController.CurrentConnection = _previousConnection;
        }
    }
}
