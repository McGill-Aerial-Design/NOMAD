// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Reflection;
using System.Threading;
using System.Threading.Tasks;
using NOMAD.MissionPlanner;

internal static partial class GroundRouterTests
{
    private sealed class TimingClock
    {
        private double _seconds;
        internal double Seconds
        {
            get { return Volatile.Read(ref _seconds); }
            set { Volatile.Write(ref _seconds, value); }
        }
        internal DateTime Utc = new DateTime(2026, 1, 1, 0, 0, 0, DateTimeKind.Utc);
        internal RouterClock Source => new RouterClock(() => Seconds, () => Utc);
        internal void Jump(double hours) { Utc = Utc.AddHours(hours); }
    }

    // Drive the actual worker operations without a background thread or real-time sleeps.
    private sealed class TimingRouter : IDisposable
    {
        internal readonly TimingClock Clock = new TimingClock();
        internal readonly GroundLinkRouter Router;
        internal readonly List<PhysicalLink> Links;

        internal TimingRouter(Action<GroundLinkRouter.RouterConfig> tweak = null)
        {
            var config = MultiConfig(32400);
            config.Links = config.Links.Take(2).ToList();
            config.Consumers = config.Consumers.Take(1).ToList();
            config.StatsTickMs = 250;
            config.PacketTimeoutSec = 3;
            config.FailoverCooldownSec = 2;
            config.PreferredLinkReconnectDelaySec = 1;
            tweak?.Invoke(config);
            Router = new GroundLinkRouter(config, Clock.Source);
            Links = TimingField<List<PhysicalLink>>(Router, "_links");
            foreach (var consumer in TimingField<List<LocalConsumer>>(Router, "_consumers"))
            {
                consumer.Open();
            }
            foreach (var link in Links)
            {
                link.Open(Clock.Seconds);
            }
            TimingCall(Router, "SetActiveLink", "cell", "timing fixture");
        }

        internal void Receive(int index, byte sequence = 0)
        {
            var bytes = Frames.Heartbeat(1, 1, sequence);
            TimingCall(Router, "ProcessIncoming", Links[index], bytes, bytes.Length);
        }

        internal void Poll() { TimingCall(Router, "Poll"); }
        internal void Select() { TimingCall(Router, "SelectLink", Clock.Seconds); }
        public void Dispose() { Router.Dispose(); }
    }

    private static void CheckTimingEqual(double actual, double expected, string message)
    {
        Check(Math.Abs(actual - expected) < .000001, message + ": observed " + actual + ", expected " + expected);
    }

    private static object TimingCall(object target, string name, params object[] arguments)
    {
        return target.GetType().GetMethod(name, BindingFlags.NonPublic | BindingFlags.Instance)
            .Invoke(target, arguments);
    }

    private static T TimingField<T>(object target, string name)
    {
        return (T)target.GetType().GetField(name, BindingFlags.NonPublic | BindingFlags.Instance).GetValue(target);
    }

    private static void TimingSet(object target, string name, object value)
    {
        target.GetType().GetField(name, BindingFlags.NonPublic | BindingFlags.Instance).SetValue(target, value);
    }

    private static void PhysicalFreshnessClockJumps()
    {
        foreach (var jump in new[] { 48.0, -96.0 })
        using (var fixture = new TimingRouter())
        {
            fixture.Receive(0);
            var observedUtc = fixture.Clock.Utc;
            fixture.Clock.Jump(jump);
            fixture.Clock.Seconds = 1;
            fixture.Receive(0, 1);
            CheckTimingEqual(fixture.Links[0].Stats.LatencyMs, 0.0, "UTC jump does not create heartbeat jitter");
            Check(fixture.Links[0].Stats.LastPacketTime == fixture.Clock.Utc, "public packet timestamp remains UTC");
            Check(fixture.Links[0].Stats.LastHeartbeatTime != observedUtc,
                "public heartbeat timestamp follows UTC jump");
            fixture.Clock.Seconds = 2.5;
            fixture.Poll();
            CheckTimingEqual((fixture.Clock.Seconds - fixture.Links[0].LastPacket) * 1000, 1500,
                "physical freshness uses monotonic time");
            Check(fixture.Links[0].Stats.Health == LinkHealth.Excellent, "heartbeat age exactly 1.5s is Excellent");
            fixture.Clock.Seconds = 2.751;
            fixture.Poll();
            Check(fixture.Links[0].Stats.Health == LinkHealth.Good, "heartbeat age above 1.5s is Good");
            fixture.Clock.Seconds = 3.999;
            fixture.Select();
            Check(fixture.Router.ActiveLink == "cell", "packet age below 3s remains usable");
            fixture.Clock.Seconds = 4;
            fixture.Select();
            Check(fixture.Router.ActiveLink == LinkType.None, "packet age exactly 3s is unavailable");
            fixture.Poll();
            Check(!fixture.Links[0].Stats.IsConnected, "stats report disconnected at packet timeout");
            Check(fixture.Router.FailoverLog.Last().Timestamp == fixture.Clock.Utc, "failover timestamp remains UTC");
        }
    }

    private static void LossFollowsTheLink()
    {
        using (var fixture = new TimingRouter())
        {
            var stats = fixture.Links[0].Stats;
            byte sequence = 0;
            // Heartbeats at 4 Hz: each step of the sequence number above 1 is a loss.
            void Fly(int seconds, byte step)
            {
                for (int i = 0; i < seconds * 4; i++)
                {
                    fixture.Clock.Seconds += .25;
                    fixture.Receive(0, sequence += step);
                    TimingCall(fixture.Router, "Tick", fixture.Clock.Seconds);
                }
            }
            Fly(1200, 1);
            CheckTimingEqual(stats.PacketLossPercent, 0, "a clean flight has no loss");
            Fly(15, 2);
            CheckTimingEqual(stats.PacketLossPercent, 50, "15 s after half of the frames stop, the loss is 50%");
            Check(stats.Health == LinkHealth.Fair, "50% loss after a long clean flight is Fair: " + stats.Health);
            Fly(15, 10);
            CheckTimingEqual(stats.PacketLossPercent, 90, "the loss follows a link that gets worse");
            Check(stats.Health == LinkHealth.Poor, "90% loss is Poor: " + stats.Health);
            Fly(15, 1);
            CheckTimingEqual(stats.PacketLossPercent, 0, "15 s after the link is good again, the loss is 0%");
            Fly(1, 10);
            Check(stats.PacketLossPercent > 0, "a new loss counts");
            fixture.Clock.Seconds += 15;
            TimingCall(fixture.Router, "Tick", fixture.Clock.Seconds);
            CheckTimingEqual(stats.PacketLossPercent, 0, "a link without frames does not keep an old loss");
        }
    }

    private static void AircraftHeartbeats()
    {
        const byte quadrotor = 2, station = 6, companion = 18, gimbal = 26, ardupilot = 3, invalid = 8;
        byte[] Payload(byte type, byte autopilot) => new byte[] { 0, 0, 0, 0, type, autopilot, 0, 4, 3 };
        void Heard(string name, bool expected, byte[] frame)
        {
            using (var fixture = new TimingRouter())
            {
                var link = fixture.Links[0];
                TimingCall(fixture.Router, "ProcessIncoming", link, frame, frame.Length);
                fixture.Clock.Seconds = 1;
                TimingCall(fixture.Router, "Tick", fixture.Clock.Seconds);
                Check(link.Stats.IsHeard == expected, name + ": IsHeard is " + link.Stats.IsHeard);
                Check(link.Stats.IsConnected && link.Stats.HeartbeatCount == (expected ? 1 : 0) &&
                    link.Stats.Health == (expected ? LinkHealth.Excellent : LinkHealth.Critical),
                    name + ": the health is " + link.Stats.Health + " with " + link.Stats.HeartbeatCount + " heartbeats");
                fixture.Clock.Seconds = 2;
                TimingCall(fixture.Router, "ProcessIncoming", link, Frames.Marker(1, 1), Frames.Marker(1, 1).Length);
                fixture.Clock.Seconds = 2.5;
                TimingCall(fixture.Router, "Tick", fixture.Clock.Seconds);
                Check(link.Stats.IsHeard == expected, name + ": other traffic changed IsHeard");
            }
        }
        Heard("autopilot", true, Frames.V2(1, 1, 0, 0, Payload(quadrotor, ardupilot)));
        Heard("autopilot, MAVLink 1", true, Frames.V1(1, 1, 0, 0, Payload(quadrotor, ardupilot)));
        Heard("autopilot with a different component", true, Frames.V2(1, 5, 0, 0, Payload(quadrotor, ardupilot)));
        Heard("component 1 without an autopilot type", true, Frames.V2(1, 1, 0, 0, Payload(quadrotor, invalid)));
        Heard("ground station", false, Frames.V2(255, 190, 0, 0, Payload(station, invalid)));
        Heard("ground station with component 1", false, Frames.V2(255, 1, 0, 0, Payload(station, invalid)));
        Heard("ground station, MAVLink 1", false, Frames.V1(255, 190, 0, 0, Payload(station, invalid)));
        Heard("ground station, autopilot 0", false, Frames.V2(255, 190, 0, 0, Payload(station, 0)));
        Heard("companion computer", false, Frames.V2(1, 191, 0, 0, Payload(companion, invalid)));
        Heard("gimbal", false, Frames.V2(1, 154, 0, 0, Payload(gimbal, invalid)));
        // The payload ends after the type, so the autopilot is 0. The CRC bytes after it are not payload.
        var cut = Frames.V2(255, 190, 0, 0, new byte[] { 0, 0, 0, 0, station });
        cut[15] = ardupilot;
        Heard("ground station, short payload", false, cut);
        Heard("autopilot 0 and type 0, short payload", true, Frames.V2(1, 5, 0, 0, new byte[] { 1 }));
        cut = Frames.V2(1, 5, 0, 0, new byte[] { 0, 0, 0, 0, quadrotor });
        cut[15] = invalid;
        Heard("autopilot 0, short payload", true, cut);
    }

    private static async Task LearnedPhysicalPeer()
    {
        using (var fixture = new TimingRouter())
        using (var aircraft = UdpSink.ConnectedTo(fixture.Links[0].Config.Port))
        using (var foreign = UdpSink.ConnectedTo(fixture.Links[0].Config.Port))
        using (var mp = UdpSink.ConnectedTo(32400))
        {
            var link = fixture.Links[0];
            var socket = TimingField<UdpClient>(link, "_udp");
            Func<UdpSink, byte[], Task> deliver = async (peer, bytes) =>
            {
                peer.Send(bytes);
                Check(await WaitUntil(() => socket.Available > 0, 1000), "UDP fixture packet never arrived");
                fixture.Poll();
            };
            var heartbeat = Frames.Heartbeat(1, 1, 0);
            await deliver(foreign, heartbeat.Take(10).ToArray());
            await deliver(aircraft, heartbeat.Skip(10).ToArray());
            Check(link.Stats.LastRemote == null && link.Stats.FramesReceived == 0,
                "Different UDP senders combined a frame or learned a partial frame");
            await deliver(aircraft, heartbeat);
            var learned = (IPEndPoint)aircraft.Client.Client.LocalEndPoint;
            Check(learned.Equals(link.Stats.LastRemote), "Complete aircraft frame did not establish the return peer");
            await deliver(foreign, new byte[] { 0x55 });
            await deliver(foreign, heartbeat.Take(10).ToArray());
            await deliver(foreign, Frames.Heartbeat(2, 1, 1));
            Check(learned.Equals(link.Stats.LastRemote) && link.Stats.FramesReceived == 1,
                "Foreign malformed or complete traffic replaced a live aircraft peer");
            mp.Send(Frames.Marker(70001, 1, 255, 190));
            var received = new List<uint>();
            Check(await WaitUntil(() => { fixture.Poll(); DrainMarkers(aircraft, received);
                return received.Contains(70001); }, 1000), "Command did not reach the learned aircraft peer");
            await Task.Delay(80); DrainMarkers(aircraft, received);
            Check(received.Count(id => id == 70001) == 1 && foreign.Drain().Count == 0,
                "Command was duplicated or redirected to foreign UDP traffic");
            fixture.Clock.Seconds = 3;
            await deliver(foreign, Frames.Heartbeat(1, 1, 2));
            Check(((IPEndPoint)foreign.Client.Client.LocalEndPoint).Equals(link.Stats.LastRemote),
                "A replacement UDP source port could not recover at the packet timeout");
            mp.Send(Frames.Marker(70002, 2, 255, 190)); received.Clear();
            Check(await WaitUntil(() => { fixture.Poll(); DrainMarkers(foreign, received);
                return received.Contains(70002); }, 1000), "Recovered peer did not receive the next command");
            Check(aircraft.Drain().Count == 0, "Command also reached the retired aircraft endpoint");
        }
    }

    private static void StatsClockJumps()
    {
        foreach (var jump in new[] { 48.0, -96.0 })
        using (var fixture = new TimingRouter())
        {
            fixture.Receive(0);
            var bytes = fixture.Links[0].Stats.BytesReceived;
            fixture.Clock.Jump(jump);
            fixture.Poll();
            CheckTimingEqual(TimingField<double>(fixture.Router,
                "_lastTick"), 0.0, "UTC jump alone does not tick stats");
            fixture.Clock.Seconds = .249;
            fixture.Poll();
            CheckTimingEqual(fixture.Links[0].Stats.DataRateBps, 0.0, "stats wait until 250ms");
            fixture.Clock.Seconds = .250;
            fixture.Poll();
            CheckTimingEqual(fixture.Links[0].Stats.DataRateBps, bytes / .25 * .4,
                "stats rate uses 250ms elapsed window");
            CheckEq(TimingField<Queue<Action>>(fixture.Router, "_notifications").Count, 3,
                "initial selection plus exactly one stats notification");
            fixture.Clock.Jump(-jump);
            fixture.Poll();
            CheckTimingEqual(TimingField<double>(fixture.Router,
                "_lastTick"), .25, "reverse UTC jump does not tick again");
            fixture.Clock.Seconds = .5;
            fixture.Poll();
            CheckTimingEqual(fixture.Links[0].Stats.DataRateBps, bytes / .25 * .4 * .6,
                "normal next tick applies rate smoothing");
        }
    }

    private static void ReconnectClockJumps()
    {
        foreach (var jump in new[] { 48.0, -96.0 })
        using (var fixture = new TimingRouter())
        {
            var link = fixture.Links[0];
            link.Config.ReconnectSeconds = 2;
            link.Dispose();
            fixture.Clock.Jump(jump);
            fixture.Poll();
            Check(!link.Stats.IsOpen, "UTC jump alone does not reconnect");
            fixture.Clock.Seconds = 1.999;
            fixture.Poll();
            Check(!link.Stats.IsOpen, "reconnect waits below 2s");
            fixture.Clock.Seconds = 2;
            fixture.Poll();
            Check(link.Stats.IsOpen, "reconnect is eligible exactly at 2s");
            CheckTimingEqual(link.LastAttempt, 2.0, "attempt time is monotonic");
            Check(fixture.Links[0].LastPacket == RouterClock.Unset,
                "reopened link has no packet age before receiving");
        }
    }

    private static void OpeningClockJumps()
    {
        foreach (var jump in new[] { 48.0, -96.0 })
        foreach (var operation in new[] { "_connecting", "_resolving" })
        using (var fixture = new TimingRouter())
        {
            var link = fixture.Links[0];
            link.Dispose();
            object task = operation == "_connecting" ? (object)new TaskCompletionSource<bool>().Task
                : new TaskCompletionSource<IPAddress[]>().Task;
            TimingSet(link, operation, task);
            fixture.Clock.Jump(jump);
            link.Poll((bytes, count) => { }, 1.999);
            var timedOut = false;
            try { link.Poll((bytes, count) => { }, 2); }
            catch (TimeoutException) { timedOut = true; }
            Check(timedOut, operation + " deadline is exactly 2s despite UTC jump");
        }
    }

    private static void FailoverClockJumps()
    {
        foreach (var jump in new[] { 48.0, -96.0 })
        using (var fixture = new TimingRouter())
        {
            fixture.Receive(0);
            fixture.Receive(1);
            TimingCall(fixture.Router, "SetActiveLink", "radio", "recovery fixture");
            fixture.Links[0].HealthySince = 0;
            fixture.Clock.Jump(jump);
            fixture.Clock.Seconds = 1.999;
            fixture.Select();
            Check(fixture.Router.ActiveLink == "radio", "recovered preferred link waits for 2s cooldown");
            fixture.Clock.Seconds = 2;
            fixture.Select();
            Check(fixture.Router.ActiveLink == "cell", "preferred link recovers at cooldown boundary");
            TimingCall(fixture.Router, "SetActiveLink", "radio", "dwell fixture");
            fixture.Clock.Seconds = 4;
            fixture.Receive(1, 1);
            fixture.Links[0].LastPacket = fixture.Links[0].Aircraft[1] = 4;
            fixture.Links[0].HealthySince = 3.001;
            fixture.Select();
            Check(fixture.Router.ActiveLink == "radio", "preferred link waits below 1s healthy dwell");
            fixture.Clock.Jump(-jump);
            fixture.Select();
            Check(fixture.Router.ActiveLink == "radio", "reverse UTC jump does not complete dwell");
            fixture.Links[0].HealthySince = 3;
            fixture.Select();
            Check(fixture.Router.ActiveLink == "cell", "preferred link recovers exactly at 1s healthy dwell");
            fixture.Clock.Seconds = 7;
            fixture.Receive(1, 2);
            Check(fixture.Router.ActiveLink == "radio", "dead active link fails over immediately despite cooldown");
        }
    }

    private static void ExpiryClockJumps()
    {
        foreach (var jump in new[] { 48.0, -96.0 })
        using (var fixture = new TimingRouter())
        {
            fixture.Receive(0);
            fixture.Clock.Jump(jump);
            fixture.Receive(1);
            CheckEq(fixture.Links[1].Stats.FramesDuplicate, 1L, "UTC jump does not expire cross-link duplicate window");
            var echo = TimingField<Dictionary<string, Tuple<string, double>>>(fixture.Router, "_forwarded");
            fixture.Clock.Seconds = .749;
            TimingCall(fixture.Router, "Sweep", fixture.Clock.Seconds);
            CheckEq(echo.Count, 1, "duplicate window retains frame below 750ms");
            fixture.Clock.Seconds = .750;
            fixture.Receive(1);
            CheckEq(fixture.Links[1].Stats.FramesDuplicate, 1L, "duplicate expires exactly at 750ms");
            TimingCall(fixture.Router, "Sweep", fixture.Clock.Seconds);
            CheckEq(echo.Count, 1, "sweep waits until its next 250ms cadence despite UTC jump");
            fixture.Clock.Seconds = .999;
            TimingCall(fixture.Router, "Sweep", fixture.Clock.Seconds);
            CheckEq(echo.Count, 0, "next sweep removes expired duplicate record");
            TimingSet(fixture.Router, "_paramLink", "cell");
            TimingSet(fixture.Router, "_paramActivity", 0.0);
            fixture.Clock.Seconds = 4;
            fixture.Links[0].LastPacket = fixture.Links[0].Aircraft[1] = 4;
            fixture.Receive(1, 1);
            Check(TimingField<string>(fixture.Router, "_paramLink") == "cell", "parameter pin remains at exactly 4s");
            fixture.Clock.Jump(-jump);
            fixture.Clock.Seconds = 4.001;
            fixture.Receive(1, 2);
            Check(TimingField<string>(fixture.Router, "_paramLink") == null, "parameter pin expires above 4s");
        }
    }

    private static void EchoClockJumps()
    {
        foreach (var jump in new[] { 48.0, -96.0 })
        using (var fixture = new TimingRouter())
        using (var peer = new UdpClient(new IPEndPoint(IPAddress.Loopback, 0)))
        {
            fixture.Links[0].Stats.LastRemote = (IPEndPoint)peer.Client.LocalEndPoint;
            fixture.Receive(0);
            var bytes = Frames.Heartbeat(1, 1, 0);
            MavlinkFrame frame = default;
            new MavlinkFrameParser().Push(bytes, bytes.Length, parsed => frame = parsed);
            var consumer = new ConsumerConfig { AllowOutbound = true };
            fixture.Clock.Jump(jump);
            TimingCall(fixture.Router, "ForwardOutbound", consumer, frame);
            CheckEq(fixture.Links[0].Stats.BytesSentOutbound, 0, "UTC jump does not expire echo protection");
            fixture.Clock.Seconds = .749;
            TimingCall(fixture.Router, "ForwardOutbound", consumer, frame);
            CheckEq(fixture.Links[0].Stats.BytesSentOutbound, 0, "echo is blocked below 750ms");
            fixture.Clock.Seconds = .750;
            TimingCall(fixture.Router, "ForwardOutbound", consumer, frame);
            CheckEq(fixture.Links[0].Stats.BytesSentOutbound, bytes.Length, "echo window expires at exactly 750ms");
            if (fixture.Links[0].Stats.BytesSentOutbound == bytes.Length)
            {
                peer.Client.ReceiveTimeout = 1000;
                IPEndPoint sender = null;
                Check(peer.Receive(ref sender).SequenceEqual(bytes), "only the expired echo reaches physical peer");
            }
        }
    }

    private static async Task ConsumerEndpointClockJumps()
    {
        var clock = new TimingClock();
        using (var consumer = new LocalConsumer(new ConsumerConfig { Id = "timing", RouterPort = 32410 }, clock.Source))
        using (var first = new UdpClient(new IPEndPoint(IPAddress.Loopback, 0)))
        using (var second = new UdpClient(new IPEndPoint(IPAddress.Loopback, 0)))
        {
            consumer.Open();
            int received = 0;
            Action<MavlinkFrame> observe = frame => received++;
            await SendTimingConsumer(first, consumer, observe);
            CheckEq(received, 1, "first consumer endpoint is learned at monotonic zero");
            clock.Jump(48);
            await SendTimingConsumer(second, consumer, observe);
            CheckEq(received, 1, "UTC forward jump does not replace live consumer endpoint");
            clock.Seconds = 2.999;
            await SendTimingConsumer(second, consumer, observe);
            CheckEq(received, 1, "consumer endpoint remains pinned below 3s");
            clock.Jump(-96);
            clock.Seconds = 3;
            await SendTimingConsumer(second, consumer, observe);
            CheckEq(received, 2, "consumer endpoint may change at exactly 3s after backward UTC jump");
        }
    }

    private static async Task SendTimingConsumer(UdpClient peer, LocalConsumer consumer, Action<MavlinkFrame> observe)
    {
        var bytes = Frames.Heartbeat(255, 190, 0);
        peer.Send(bytes, bytes.Length, new IPEndPoint(IPAddress.Loopback, consumer.Config.RouterPort));
        var socket = TimingField<UdpClient>(consumer, "_socket");
        Check(await WaitUntil(() => socket.Available > 0, 1000), "consumer datagram arrives");
        consumer.Poll(observe);
    }

}
