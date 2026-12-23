// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors

using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Threading;
using System.Threading.Tasks;
using NOMAD.MissionPlanner;

internal static partial class GroundRouterTests
{
    private static async Task LinkCollectionSizes()
    {
        foreach (int count in new[] { 1, 2, 4 })
        {
            int port = 31300 + count * 10;
            var config = MultiConfig(port);
            config.Links = Enumerable.Range(0, count).Select(i => new LinkConfig
                { Id = "path-" + i, Port = port + i + 1, Priority = 100 - i }).ToList();
            config.PreferredLink = "path-0";
            config.Consumers = new List<ConsumerConfig> { new ConsumerConfig { Id = "mp", RouterPort = port } };
            var peers = new List<UdpSink>();
            var pumps = new List<Pump>();
            try
            {
                using (var router = new GroundLinkRouter(config))
                using (var mp = UdpSink.ConnectedTo(port))
                {
                    router.Start();
                    mp.Send(Frames.Heartbeat(255, 190, 0));
                    foreach (var link in config.Links)
                    {
                        var peer = UdpSink.ConnectedTo(link.Port);
                        peers.Add(peer);
                        pumps.Add(new Pump(peer.Send, 10));
                    }
                    Check(await WaitUntil(() => router.Links.All(l => l.IsConnected), 2000),
                        count + " configured links are live");
                    await SelectEveryLink(router, config, peers, mp);
                }
            }
            finally
            {
                foreach (var pump in pumps) { pump.Dispose(); }
                foreach (var peer in peers) { peer.Dispose(); }
            }
        }
    }

    private static async Task SelectEveryLink(GroundLinkRouter router, GroundLinkRouter.RouterConfig config,
        List<UdpSink> peers, UdpSink mp)
    {
        for (int i = 0; i < peers.Count; i++)
        {
            Check(router.SetManualOverride(config.Links[i].Id), "any configured ID can be selected");
            mp.Drain();
            uint value = (uint)(90000 + i);
            peers[i].Send(Frames.Marker(value, (byte)i, 1, 71));
            var received = new List<uint>();
            Check(await WaitUntil(() => { DrainMarkers(mp, received); return received.Contains(value); }, 1000),
                "telemetry delivered from " + config.Links[i].Id);
            foreach (var peer in peers) { peer.Drain(); }
            mp.Send(Frames.Marker(value + 100, (byte)i, 255, 190));
            received.Clear();
            Check(await WaitUntil(() => { DrainMarkers(peers[i], received);
                return received.Contains(value + 100); }, 1000), "selected outbound transport receives command");
            await Task.Delay(30);
            Check(peers.Where((peer, index) => index != i).All(peer => DrainMarkers(peer).Count == 0),
                "no command fan-out with " + peers.Count + " enabled links");
        }
    }

    private static GroundLinkRouter.RouterConfig MultiConfig(int port)
    {
        return new GroundLinkRouter.RouterConfig
        {
            PreferredLink = "cell", PacketTimeoutSec = .6, StatsTickMs = 20,
            FailoverCooldownSec = .1, PreferredLinkReconnectDelaySec = 1,
            Links = new List<LinkConfig>
            {
                new LinkConfig { Id = "cell", Port = port + 1, Priority = 100 },
                new LinkConfig { Id = "radio", Port = port + 2, Priority = 80 },
                new LinkConfig { Id = "wifi", Port = port + 3, Priority = 60 },
                new LinkConfig { Id = "disabled", Port = port + 4, Enabled = false }
            },
            Consumers = new List<ConsumerConfig>
            {
                new ConsumerConfig { Id = "mp", RouterPort = port },
                new ConsumerConfig { Id = "core", RouterPort = port + 5 },
                new ConsumerConfig { Id = "absent", RouterPort = port + 6, ClientPort = port + 7 }
            }
        };
    }

    private static void MultiConfigValidation()
    {
        Action<Action<GroundLinkRouter.RouterConfig>> rejects = change =>
        {
            var config = MultiConfig(31000);
            change(config);
            bool rejected = false;
            try { using (var router = new GroundLinkRouter(config)) { } }
            catch (ArgumentException) { rejected = true; }
            Check(rejected, "invalid configuration rejected before opening sockets");
        };
        rejects(c => c.Links[1].Id = "cell");
        rejects(c => c.Links[1].Port = c.Links[0].Port);
        rejects(c => c.Links[0].Transport = "BOGUS");
        rejects(c => c.Links[0].Port = 65536);
        rejects(c => c.PacketTimeoutSec = double.NaN);
        rejects(c => c.PreferredLink = "disabled");
        rejects(c => c.Consumers[0].RouterPort = c.Links[0].Port);
        rejects(c => c.Consumers[0].ClientPort = c.Consumers[1].RouterPort);
        rejects(c => c.Consumers[0].ClientPort = c.Links[0].Port);
        rejects(c => { c.Links[0].RemoteHost = "127.0.0.1"; c.Links[0].RemotePort = c.Consumers[0].RouterPort; });
    }

    private static async Task MultiLinkRouting()
    {
        const int port = 31000;
        using (var router = new GroundLinkRouter(MultiConfig(port)))
        using (var cell = UdpSink.ConnectedTo(port + 1))
        using (var radio = UdpSink.ConnectedTo(port + 2))
        using (var wifi = UdpSink.ConnectedTo(port + 3))
        using (var mp = UdpSink.ConnectedTo(port))
        using (var core = UdpSink.ConnectedTo(port + 5))
        {
            router.Start();
            mp.Send(Frames.Heartbeat(255, 190, 0));
            core.Send(Frames.Heartbeat(254, 191, 0));
            using (var pump = new Pump(cell.Send, 10))
            using (var backup = new Pump(radio.Send, 10))
            using (var third = new Pump(wifi.Send, 10))
            {
                Check(await WaitUntil(() => router.Links.Count(s => s.IsConnected) == 3, 3000), "three links live");
                Check(!router.SetManualOverride("unknown"), "unknown override rejected");
                Check(!router.SetManualOverride("disabled"), "disabled override rejected");
                Check(router.ManualOverride == "", "rejected override leaves auto unchanged");
                await CheckSequenceIsolation(router, cell, radio, wifi);
                await CheckHandoverDedup(router, cell, radio, wifi, mp, core);
                await CheckConsumerIsolation(router, cell, radio, wifi, mp, core);
                await CheckCommandNoFanout(router, cell, radio, wifi, core);
                await CheckParameterPin(router, cell, radio, wifi, mp);
            }
            router.Stop();
            foreach (var number in new[] { port, port + 1, port + 2, port + 3, port + 5, port + 6 })
            { using (var rebound = new UdpClient(new IPEndPoint(IPAddress.Loopback, number))) { } }
            router.Start();
            Check(router.Links.All(s => !s.IsConnected), "restart discards old liveness");
            router.Stop();
        }
    }

    private static async Task ReadOnlyConsumerOutboundAdmission()
    {
        const int port = 32100;
        var config = MultiConfig(port);
        config.Links = new List<LinkConfig>
        {
            new LinkConfig { Id = "cell", Port = port + 1, Priority = 100 }
        };
        config.PreferredLink = "cell";
        var configuredConsumers = new List<ConsumerConfig>
        {
            new ConsumerConfig { Id = "mission_planner", RouterPort = port, AllowOutbound = false },
            new ConsumerConfig { Id = "secondary", RouterPort = port + 5 },
            new ConsumerConfig { Id = "pilot_native", RouterPort = port + 6 }
        };
        config.Consumers = configuredConsumers;
        Check(!config.Consumers[0].AllowOutbound,
            "host configuration keeps the Mission Planner consumer receive-only");
        Check(config.Consumers[1].AllowOutbound && config.Consumers[2].AllowOutbound,
            "host configuration keeps core and external pilot consumers command-capable");

        using (var router = new GroundLinkRouter(config))
        using (var aircraft = UdpSink.ConnectedTo(port + 1))
        using (var missionPlanner = UdpSink.ConnectedTo(port))
        using (var core = UdpSink.ConnectedTo(port + 5))
        using (var pilotNative = UdpSink.ConnectedTo(port + 6))
        {
            router.Start();
            using (var heartbeat = new Pump(aircraft.Send, 10))
            {
                missionPlanner.Send(Frames.Heartbeat(255, 190, 0));
                core.Send(Frames.Heartbeat(254, 191, 0));
                Check(await WaitUntil(() => router.Links[0].IsConnected, 2000),
                    "physical peer is live before checking outbound admission");

                bool missionPlannerReady = await WaitUntil(
                    () => HasLearnedConsumerEndpoint(router, "mission_planner"), 1000);
                Check(missionPlannerReady,
                    "Mission Planner consumer endpoint is learned before testing downlink delivery");

                if (missionPlannerReady)
                {
                    aircraft.Send(Frames.Marker(91001, 4, 1, 1));
                    var missionPlannerTelemetry = new List<uint>();
                    Check(await WaitUntil(() =>
                    {
                        DrainMarkers(missionPlanner, missionPlannerTelemetry);
                        return missionPlannerTelemetry.Contains(91001);
                    }, 1000), "receive-only Mission Planner consumer still receives aircraft telemetry");
                }

                var commandLong = MakeArmCommandLong(21);
                var commandInt = Frames.V2(255, 190, 75, 22, new byte[35]);
                missionPlanner.Send(commandLong);
                missionPlanner.Send(commandInt);
                await Task.Delay(150);
                var rejected = aircraft.Drain();
                CheckEq(rejected.Count(frame => Frames.MsgIdOf(frame) == 76 || Frames.MsgIdOf(frame) == 75), 0,
                    "receive-only Mission Planner consumer sends no COMMAND_LONG or COMMAND_INT to aircraft");

                var coreCommand = MakeArmCommandLong(23);
                core.Send(coreCommand);
                var receivedCoreCommands = new List<byte[]>();
                Check(await WaitUntil(() =>
                {
                    receivedCoreCommands.AddRange(aircraft.Drain());
                    return receivedCoreCommands.Any(frame => frame.SequenceEqual(coreCommand));
                }, 1000), "command-capable NOMAD core consumer still reaches the selected physical peer");
                CheckEq(receivedCoreCommands.Count(frame => frame.SequenceEqual(coreCommand)), 1,
                    "the admitted core command crosses the physical boundary once");

                var pilotCommand = MakeArmCommandLong(24);
                pilotNative.Send(pilotCommand);
                var receivedPilotCommands = new List<byte[]>();
                Check(await WaitUntil(() =>
                {
                    receivedPilotCommands.AddRange(aircraft.Drain());
                    return receivedPilotCommands.Any(frame => frame.SequenceEqual(pilotCommand));
                }, 1000), "external pilot consumer still reaches the selected physical peer");
                CheckEq(receivedPilotCommands.Count(frame => frame.SequenceEqual(pilotCommand)), 1,
                    "external pilot command crosses the router peer once");
            }
        }

        // Model an explicit software-source revoke by rebuilding the router
        // with the secondary consumer inhibited. This is router evidence only; it
        // does not model flight-controller RC/native input selection.
        config.Consumers = new List<ConsumerConfig>
        {
            new ConsumerConfig { Id = "mission_planner", RouterPort = port, AllowOutbound = false },
            new ConsumerConfig { Id = "secondary", RouterPort = port + 5, AllowOutbound = false },
            new ConsumerConfig { Id = "pilot_native", RouterPort = port + 6, AllowOutbound = true }
        };
        using (var router = new GroundLinkRouter(config))
        using (var aircraft = UdpSink.ConnectedTo(port + 1))
        using (var missionPlanner = UdpSink.ConnectedTo(port))
        using (var core = UdpSink.ConnectedTo(port + 5))
        using (var pilotNative = UdpSink.ConnectedTo(port + 6))
        {
            router.Start();
            using (var heartbeat = new Pump(aircraft.Send, 10))
            {
                missionPlanner.Send(Frames.Heartbeat(255, 190, 0));
                core.Send(Frames.Heartbeat(254, 191, 0));
                Check(await WaitUntil(() => router.Links[0].IsConnected, 2000),
                    "physical peer is live after simulated NOMAD source revoke");

                var staleCoreCommand = MakeArmCommandLong(25);
                core.Send(staleCoreCommand);
                await Task.Delay(150);
                var afterRevoke = aircraft.Drain();
                CheckEq(afterRevoke.Count(frame => frame.SequenceEqual(staleCoreCommand)), 0,
                    "reconfigured router blocks a command from the inhibited secondary consumer");

                var pilotCommand = MakeArmCommandLong(26);
                pilotNative.Send(pilotCommand);
                var receivedPilotCommands = new List<byte[]>();
                Check(await WaitUntil(() =>
                {
                    receivedPilotCommands.AddRange(aircraft.Drain());
                    return receivedPilotCommands.Any(frame => frame.SequenceEqual(pilotCommand));
                }, 1000), "external pilot software consumer passes while secondary consumer is inhibited");
                CheckEq(receivedPilotCommands.Count(frame => frame.SequenceEqual(pilotCommand)), 1,
                    "pilot software command reaches the peer exactly once after NOMAD inhibition");
            }
        }

        Check(new ConsumerConfig { Id = "mission_planner", RouterPort = port }.AllowOutbound,
            "Mission Planner consumers default to bidirectional routing");
    }

    // The user interface reads the status and stops the router while the driver of a port still opens it.
    private static async Task SlowSerialPort()
    {
        var config = MultiConfig(32500);
        config.Links = new List<LinkConfig>
        {
            new LinkConfig { Id = "cell", Port = 32501, Priority = 100 },
            new LinkConfig { Id = "radio", Transport = "COM", Device = "COM-test", BaudRate = 57600, ReconnectSeconds = .1 },
        };
        const string late = "radio: COM-test still opens. The driver does not answer.";
        var logged = new ConcurrentQueue<string>();
        // The time of the router moves only with the test.
        double seconds = 0;
        long reads = 0;
        var clock = new RouterClock(() => { Interlocked.Increment(ref reads); return Volatile.Read(ref seconds); });
        async Task<int> LateMessagesAt(double time)
        {
            Volatile.Write(ref seconds, time);
            long enough = Interlocked.Read(ref reads) + 100;
            Check(await WaitUntil(() => Interlocked.Read(ref reads) > enough, 5000), "the router works at " + time + " s");
            return logged.Count(message => message == late);
        }
        SemaphoreSlim entered = new SemaphoreSlim(0), release = new SemaphoreSlim(0);
        using (var aircraft = UdpSink.ConnectedTo(32501))
        using (var router = new GroundLinkRouter(config, clock))
        {
            int disposed = 0;
            router.LogMessage += (sender, message) => logged.Enqueue(message);
            TimingField<List<PhysicalLink>>(router, "_links")[1].OpenPort = port =>
            {
                port.Disposed += (sender, args) => Interlocked.Increment(ref disposed);
                entered.Release();
                release.Wait(30000);
                throw new System.IO.IOException("the test port did not open");
            };
            var started = Task.Run(() => router.Start());
            Check(await entered.WaitAsync(5000), "the router opens the port");
            var status = Task.Run(() => router.Links);
            bool answered = await Task.WhenAny(status, Task.Delay(5000)) == status;
            Check(answered, "the status waits for the port");
            if (!answered) { release.Release(100); return; }
            await started;
            Check(!status.Result[1].IsOpen, "a port that still opens is not open");
            using (var pump = new Pump(aircraft.Send, 10))
            {
                Check(await WaitUntil(() =>
                {
                    Volatile.Write(ref seconds, Volatile.Read(ref seconds) + .04);
                    return router.Links[0].IsConnected;
                }, 3000), "the other link works while the port opens");
            }
            CheckEq(await LateMessagesAt(9.9), 0, "a port can take 10 s without a message");
            CheckEq(await LateMessagesAt(10.1), 1, "the log names the port that does not open");
            CheckEq(await LateMessagesAt(60), 1, "one open gives one message");
            CheckEq(entered.CurrentCount, 0, "a port that still opens gets no second open");

            release.Release();
            Check(await WaitUntil(() => logged.Contains("radio: the test port did not open"), 3000), "the log gives the cause");
            Check(await entered.WaitAsync(5000), "the router tries the port again");
            Check(await WaitUntil(() => Volatile.Read(ref disposed) == 1, 3000), "the failed port is closed");
            CheckEq(await LateMessagesAt(69.9), 1, "the next open has its own 10 s");
            CheckEq(await LateMessagesAt(70.1), 2, "the next open has its own message");

            var stopped = Task.Run(() => router.Stop());
            Check(await Task.WhenAny(stopped, Task.Delay(5000)) == stopped, "the stop waits for the port");
            CheckEq(Volatile.Read(ref disposed), 1, "a port closes only after its open ends");
            release.Release();
            Check(await WaitUntil(() => Volatile.Read(ref disposed) == 2, 3000), "a port that opens after the stop is closed");
        }
    }

    private static bool HasLearnedConsumerEndpoint(GroundLinkRouter router, string consumerId)
    {
        var gate = TimingField<object>(router, "_gate");
        lock (gate)
        {
            var consumer = TimingField<List<LocalConsumer>>(router, "_consumers")
                .FirstOrDefault(candidate => candidate.Config.Id == consumerId);
            return consumer != null && TimingField<IPEndPoint>(consumer, "_client") != null;
        }
    }

    private static byte[] MakeArmCommandLong(byte sequence)
    {
        var payload = new byte[33];
        payload[28] = 144;
        payload[29] = 1;
        return Frames.V2(255, 190, 76, sequence, payload);
    }

    private static async Task CheckSequenceIsolation(GroundLinkRouter router, UdpSink cell, UdpSink radio,
        UdpSink wifi)
    {
        router.ResetCounters();
        foreach (var link in new[] { cell, radio, wifi })
        {
            for (int i = 0; i < 20; i++)
            {
                link.Send(Frames.Marker((uint)i, (byte)(250 + i), 1, 70));
                link.Send(Frames.Marker((uint)i, (byte)(100 + i), 2, 70));
            }
        }
        Check(await WaitUntil(() => router.Links.Take(3).All(l => l.FramesReceived >= 40), 2000),
            "every physical link observes independent system/component streams");
        Check(router.Links.Take(3).All(l => l.PacketLossPercent < .5), "sequence wrap has no phantom loss");
        // A partial frame on one source must not consume another source's bytes.
        cell.Send(Frames.Marker(88111, 1).Take(5).ToArray());
        var before = router.Links[2].FramesReceived;
        wifi.Send(Frames.Marker(88112, 1));
        Check(await WaitUntil(() => router.Links[2].FramesReceived > before, 1000),
            "one partial parser cannot corrupt another link");
        cell.Send(Frames.Marker(88111, 1).Skip(5).ToArray());
    }

    private static async Task CheckHandoverDedup(GroundLinkRouter router, UdpSink cell, UdpSink radio,
        UdpSink wifi, UdpSink mp, UdpSink core)
    {
        router.SetManualOverride("cell");
        mp.Drain(); core.Drain();
        var frame = Frames.Marker(88001, 8);
        cell.Send(frame);
        var first = new List<uint>();
        Check(await WaitUntil(() => {
            DrainMarkers(mp, first);
            return first.Contains(88001);
        }, 2000), "first delivery");
        router.SetManualOverride("radio");
        radio.Send(frame);
        await Task.Delay(30);
        router.SetManualOverride("wifi");
        wifi.Send(frame);
        await Task.Delay(150);
        DrainMarkers(mp, first);
        CheckEq(first.Count(m => m == 88001), 1, "three-link handover delivers one copy to MP");
        CheckEq(DrainMarkers(core).Count(m => m == 88001), 1, "three-link handover delivers one copy to core");
        // Standby-first arrival must not hide the later active copy.
        var next = Frames.Marker(88002, 9);
        cell.Send(next); radio.Send(next); await Task.Delay(30); wifi.Send(next);
        var received = new List<uint>();
        Check(await WaitUntil(() => { DrainMarkers(core, received); return received.Contains(88002); }, 2000),
            "standby-first copy cannot suppress active delivery");
    }

    private static async Task CheckConsumerIsolation(GroundLinkRouter router, UdpSink cell, UdpSink radio,
        UdpSink wifi, UdpSink mp, UdpSink core)
    {
        router.SetManualOverride("wifi");
        cell.Drain(); radio.Drain(); wifi.Drain(); mp.Drain(); core.Drain();
        var command = Frames.Marker(89001, 10, 255, 190);
        mp.Send(command.Take(7).ToArray());
        core.Send(Frames.Marker(89002, 11, 254, 191));
        mp.Send(command.Skip(7).ToArray());
        var received = new List<uint>();
        Check(await WaitUntil(() => { DrainMarkers(wifi, received); return received.Count >= 2; }, 2000),
            "both local parsers complete independently");
        await Task.Delay(100);
        DrainMarkers(wifi, received);
        CheckEq(received.Count(m => m == 89001), 1, "MP command emitted once");
        CheckEq(received.Count(m => m == 89002), 1, "core command emitted once");
        CheckEq(DrainMarkers(cell).Count, 0, "command never reaches cell standby");
        CheckEq(DrainMarkers(radio).Count, 0, "command never reaches radio standby");
        CheckEq(DrainMarkers(core).Count, 0, "local command not reflected to another consumer");
        var telemetry = Frames.Marker(89003, 12);
        wifi.Send(telemetry);
        var downlink = new List<uint>();
        Check(await WaitUntil(() => { DrainMarkers(mp, downlink); return downlink.Contains(89003); }, 2000),
            "absent third consumer does not block telemetry");
        mp.Send(telemetry); core.Send(telemetry);
        await Task.Delay(100);
        CheckEq(DrainMarkers(wifi).Count, 0, "reflected downlink is not sent back to aircraft");
    }

    private static async Task CheckCommandNoFanout(GroundLinkRouter router, UdpSink cell, UdpSink radio,
        UdpSink wifi, UdpSink core)
    {
        router.SetManualOverride("radio");
        cell.Drain(); radio.Drain(); wifi.Drain();
        // COMMAND_LONG: command field 400 (arm/disarm), all other payload fields zero.
        var payload = new byte[33];
        payload[28] = 144; payload[29] = 1;
        var command = Frames.V2(255, 190, 76, 33, payload);
        core.Send(command);
        var received = new List<byte[]>();
        Check(await WaitUntil(() => { received.AddRange(radio.Drain());
            return received.Any(f => f.SequenceEqual(command)); }, 2000), "ARM command reaches selected radio");
        await Task.Delay(150);
        received.AddRange(radio.Drain());
        CheckEq(received.Count(f => f.SequenceEqual(command)), 1, "ARM appears once on selected radio");
        CheckEq(cell.Drain().Count(f => Frames.MsgIdOf(f) == 76), 0, "ARM never reaches cell standby");
        CheckEq(wifi.Drain().Count(f => Frames.MsgIdOf(f) == 76), 0, "ARM never reaches Wi-Fi standby");
    }

    private static async Task CheckParameterPin(GroundLinkRouter router, UdpSink cell, UdpSink radio,
        UdpSink wifi, UdpSink mp)
    {
        router.SetManualOverride("cell");
        cell.Drain(); radio.Drain(); wifi.Drain();
        mp.Send(Frames.ParamRequestList(20));
        var frames = new List<byte[]>();
        Check(await WaitUntil(() => { frames.AddRange(cell.Drain()); return frames.Any(f => Frames.MsgIdOf(f) == 21); },
            2000), "parameter transaction starts on cell");
        router.SetManualOverride("wifi");
        mp.Send(Frames.V2(255, 190, 23, 21, new byte[23]));
        frames.Clear();
        Check(await WaitUntil(() => { frames.AddRange(cell.Drain()); return frames.Any(f => Frames.MsgIdOf(f) == 23); },
            2000), "PARAM_SET stays pinned despite manual selection change");
        CheckEq(wifi.Drain().Count(f => Frames.MsgIdOf(f) == 23), 0, "parameter write not copied to new active link");
        CheckEq(radio.Drain().Count(f => Frames.MsgIdOf(f) == 23), 0, "parameter write not copied to standby");
    }

    private static async Task InitialAnnouncement()
    {
        const int port = 31200;
        using (var aircraft = new UdpSink())
        using (var standby = new UdpSink())
        using (var mp = UdpSink.ConnectedTo(port))
        {
            var config = MultiConfig(port);
            config.Links[0].RemoteHost = "localhost";
            config.Links[0].RemotePort = ((IPEndPoint)aircraft.Client.Client.LocalEndPoint).Port;
            config.Links[1].RemoteHost = "127.0.0.1";
            config.Links[1].RemotePort = ((IPEndPoint)standby.Client.Client.LocalEndPoint).Port;
            using (var router = new GroundLinkRouter(config))
            {
                router.Start();
                Check(await WaitUntil(() => router.Links[0].IsOpen, 2000), "UDP hostname resolves");
                mp.Send(Frames.Heartbeat(255, 190, 1));
                var received = new List<byte[]>();
                Check(await WaitUntil(() => { received.AddRange(aircraft.Drain()); return received.Count == 1; },
                    2000), "configured UDP peer receives initial GCS announcement before telemetry");
                var other = new List<byte[]>();
                Check(await WaitUntil(() => { other.AddRange(standby.Drain()); return other.Count == 1; }, 2000),
                    "a standby peer that waits for a first packet also receives the announcement");
                mp.Send(MakeArmCommandLong(2));
                await Task.Delay(150);
                Check(aircraft.Drain().Count == 0 && standby.Drain().Count == 0,
                    "a command does not go to a link that was never heard");
            }
        }
    }

    private static async Task TcpIsolation()
    {
        const int port = 31100;
        var config = MultiConfig(port);
        config.Links[0].Transport = "TCP";
        config.Links[0].RemoteHost = "127.0.0.1";
        config.Links[0].ReconnectSeconds = .1;
        var listener = new TcpListener(IPAddress.Loopback, port + 1);
        var messages = new ConcurrentQueue<string>();
        listener.Start();
        try
        {
            using (var router = new GroundLinkRouter(config))
            using (var wifi = UdpSink.ConnectedTo(port + 3))
            using (var mp = UdpSink.ConnectedTo(port))
            using (var pump = new Pump(wifi.Send, 10))
            {
                router.LogMessage += (sender, message) => messages.Enqueue(message);
                router.Start();
                using (var peer = await AcceptTcpPeer(listener))
                {
                    Check(router.SetManualOverride("cell"), "TCP link selected for split-frame exchanges");
                    bool ready = await WaitUntil(() => router.Links[0].IsOpen, 2000);
                    Check(ready, "TCP router publishes its open transport before the GCS send; " +
                        DescribeTcpState(router, messages));
                    if (!ready)
                    {
                        return;
                    }
                    mp.Send(Frames.Heartbeat(255, 190, 0));
                    Check(await WaitUntil(() => peer.Available > 0, 2000),
                        "TCP server receives GCS announcement before sending telemetry; " +
                        DescribeTcpState(router, messages));
                    if (!await VerifyTcpSplitFrames(router, peer, messages))
                    {
                        return;
                    }
                    router.SetManualOverride("");
                    peer.Client.Shutdown(SocketShutdown.Send);
                    Check(await WaitUntil(() => messages.Contains("cell: TCP peer closed"), 2000),
                        "TCP EOF is observed after the live split-frame exchanges");
                }
                await VerifyTcpReconnect(router, listener, wifi, mp);
            }
        }
        catch
        {
            Console.WriteLine("    TCP router messages: " + string.Join("; ", messages));
            throw;
        }
        finally { listener.Stop(); }
    }

    private static async Task<TcpClient> AcceptTcpPeer(TcpListener listener)
    {
        if (!await WaitUntil(listener.Pending, 2000))
        {
            throw new TimeoutException("TCP peer did not connect within two seconds");
        }
        return listener.AcceptTcpClient();
    }

    private static async Task<bool> VerifyTcpSplitFrames(GroundLinkRouter router, TcpClient peer,
        ConcurrentQueue<string> messages)
    {
        const int count = 64;
        long framesBefore = router.Links[0].FramesReceived;
        // Repeated arrivals cover idle polling, without forcing the Available/Poll instruction window.
        for (int i = 0; i < count; i++)
        {
            var heartbeat = Frames.Heartbeat(1, 1, (byte)(i + 1));
            long bytesBefore = router.Links[0].BytesReceived;
            await peer.GetStream().WriteAsync(heartbeat, 0, 4);
            bool prefixReceived = await WaitUntil(() => router.Links[0].BytesReceived >= bytesBefore + 4, 2000);
            Check(prefixReceived, "TCP prefix received for exchange " + (i + 1) + "; " +
                DescribeTcpState(router, messages));
            long prefixFrames = router.Links[0].FramesReceived;
            CheckEq(prefixFrames, framesBefore + i, "TCP prefix does not emit a partial frame");
            if (!prefixReceived || prefixFrames != framesBefore + i)
            {
                return false;
            }
            await peer.GetStream().WriteAsync(heartbeat, 4, heartbeat.Length - 4);
            bool parsed = await WaitUntil(() => router.Links[0].FramesReceived >= framesBefore + i + 1, 2000);
            Check(parsed, "TCP split frame parsed for exchange " + (i + 1) + "; " +
                DescribeTcpState(router, messages));
            if (!parsed)
            {
                return false;
            }
        }
        var stats = router.Links[0];
        CheckEq(stats.FramesReceived, framesBefore + count, "each TCP split frame is parsed exactly once");
        Check(stats.IsOpen, "live TCP peer remains open across repeated split-frame exchanges");
        bool noPrematureClose = !messages.Any(message => message.StartsWith("cell:", StringComparison.Ordinal));
        Check(noPrematureClose,
            "live TCP peer has no premature close; router messages: " + string.Join("; ", messages));
        return stats.FramesReceived == framesBefore + count && stats.IsOpen && noPrematureClose;
    }

    private static string DescribeTcpState(GroundLinkRouter router, ConcurrentQueue<string> messages)
    {
        var stats = router.Links[0];
        return $"cell open={stats.IsOpen}, connected={stats.IsConnected}, sent={stats.BytesSentOutbound}, " +
            $"received={stats.BytesReceived}, frames={stats.FramesReceived}, active={router.ActiveLink}, " +
            $"manual={router.ManualOverride}; router messages: {string.Join("; ", messages)}";
    }

    private static async Task VerifyTcpReconnect(GroundLinkRouter router, TcpListener listener,
        UdpSink wifi, UdpSink mp)
    {
        Check(await WaitUntil(() => router.ActiveLink == "wifi", 3000), "TCP close leaves UDP routing live");
        mp.Drain();
        wifi.Send(Frames.Marker(92001, 90));
        var received = new List<uint>();
        Check(await WaitUntil(() =>
        {
            DrainMarkers(mp, received);
            return received.Contains(92001);
        }, 2000), "UDP telemetry reaches the consumer after TCP closes");
        using (var reconnected = await AcceptTcpPeer(listener))
        {
            Check(router.SetManualOverride("cell"), "reconnected TCP link selected for fresh telemetry");
            long framesBefore = router.Links[0].FramesReceived;
            var marker = Frames.Marker(92002, 91);
            await reconnected.GetStream().WriteAsync(marker, 0, marker.Length);
            Check(await WaitUntil(() => router.Links[0].FramesReceived > framesBefore, 2000),
                "reconnected TCP peer supplies a fresh complete frame");
            CheckEq(router.Links[0].FramesReceived, framesBefore + 1, "reconnected TCP frame is parsed exactly once");
            Check(await WaitUntil(() =>
            {
                DrainMarkers(mp, received);
                return received.Contains(92002);
            }, 2000), "reconnected TCP telemetry reaches the consumer");
            router.SetManualOverride("");
            reconnected.Client.LingerState = new LingerOption(true, 0);
        }
        Check(await WaitUntil(() => router.ActiveLink == "wifi", 3000), "TCP reset leaves UDP routing live");
        wifi.Send(Frames.Marker(92003, 92));
        Check(await WaitUntil(() =>
        {
            DrainMarkers(mp, received);
            return received.Contains(92003);
        }, 2000), "UDP telemetry reaches the consumer after TCP resets");
    }
}
