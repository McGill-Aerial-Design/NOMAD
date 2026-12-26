// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
// The rule "this link has the aircraft" and the hello to a silent link. The README of the router has the same rows.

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
    private const byte Quadrotor = 2, Station = 6, Companion = 18, Gimbal = 26, ArduPilot = 3, NoAutopilot = 8;

    private static byte[] TypedHeartbeat(byte system, byte component, byte type, byte autopilot, byte sequence = 0) =>
        Frames.V2(system, component, 0, sequence, new byte[] { 0, 0, 0, 0, type, autopilot, 0, 4, 3 });

    private static byte[] AircraftHeartbeat(byte system = 1) => TypedHeartbeat(system, 1, Quadrotor, ArduPilot);
    private static byte[] StationHeartbeat(byte sequence = 0) => TypedHeartbeat(255, 190, Station, NoAutopilot, sequence);
    private static byte[] RadioStatus() => Frames.V2(51, 68, 109, 0, new byte[9]);

    private static void Deliver(TimingRouter fixture, int link, byte[] bytes) =>
        TimingCall(fixture.Router, "ProcessIncoming", fixture.Links[link], bytes, bytes.Length);

    private static void Outbound(TimingRouter fixture, byte[] bytes, bool waitForGreetings = true)
    {
        new MavlinkFrameParser().Push(bytes, bytes.Length, frame =>
            TimingCall(fixture.Router, "ForwardOutbound", new ConsumerConfig { AllowOutbound = true }, frame));
        if (!waitForGreetings) { return; }
        var greeting = typeof(PhysicalLink).GetField("_greeting", BindingFlags.NonPublic | BindingFlags.Instance);
        foreach (var link in fixture.Links)
        { ((IAsyncResult)greeting?.GetValue(link))?.AsyncWaitHandle.WaitOne(1000); }
    }

    private static UdpClient LocalPeer() => new UdpClient(new IPEndPoint(IPAddress.Loopback, 0));

    // A fixed remote address, so that the router can speak first.
    private static void FixedPeer(GroundLinkRouter.RouterConfig config, int link, UdpClient peer)
    {
        config.Links[link].RemoteHost = "127.0.0.1";
        config.Links[link].RemotePort = ((IPEndPoint)peer.Client.LocalEndPoint).Port;
    }

    // system: 0 counts each sender.
    private static int Received(UdpClient socket, uint message, byte system = 0)
    {
        int count = 0;
        IPEndPoint sender = null;
        SpinWait.SpinUntil(() => socket.Available > 0, 5);
        while (socket.Available > 0)
        {
            var bytes = socket.Receive(ref sender);
            if (Frames.MsgIdOf(bytes) == message && (system == 0 || bytes[bytes[0] == 0xFD ? 5 : 3] == system)) { count++; }
        }
        return count;
    }

    // Runs the router clock in steps of 100 ms, with the ticks of the router.
    private static void Advance(TimingRouter fixture, double until, Action<int> step = null)
    {
        for (int i = (int)Math.Round(fixture.Clock.Seconds * 10) + 1; i <= (int)Math.Round(until * 10); i++)
        {
            fixture.Clock.Seconds = i / 10.0;
            step?.Invoke(i);
            fixture.Poll();
        }
    }

    // After 10 s with the aircraft on both links, the preferred link gets only "others", 10 times each second.
    private static void PreferredLinkLosesAircraft(string name, bool aircraftOnBackup, double latest, params byte[][] others)
    {
        using (var fixture = new TimingRouter())
        {
            Advance(fixture, 10, i => { Deliver(fixture, 0, AircraftHeartbeat()); Deliver(fixture, 1, AircraftHeartbeat()); });
            Check(fixture.Router.ActiveLink == "cell", name + ": the fixture does not start on the preferred link");
            double left = double.PositiveInfinity;
            Advance(fixture, 70, i =>
            {
                foreach (var frame in others) { Deliver(fixture, 0, frame); }
                if (aircraftOnBackup) { Deliver(fixture, 1, AircraftHeartbeat()); }
                else { Deliver(fixture, 1, RadioStatus()); }
                if (fixture.Router.ActiveLink != "cell") { left = Math.Min(left, fixture.Clock.Seconds - 10); }
            });
            Console.WriteLine("      " + name + ": the router left the link after " + left + " s");
            if (!aircraftOnBackup)
            {
                Check(double.IsInfinity(left), name + ": the router left a link for one that also has no aircraft");
                return;
            }
            Check(left <= latest, name + ": the router left the link after " + left + " s, not " + latest + " s");
            Check(fixture.Router.ActiveLink == "radio", name + ": active link is '" + fixture.Router.ActiveLink + "'");
            var lost = fixture.Links[0].Stats;
            Check(!lost.IsHeard && lost.Health == (others.Length > 0 ? LinkHealth.Critical : LinkHealth.Disconnected),
                name + ": the lost link shows heard " + lost.IsHeard + ", health " + lost.Health);
        }
    }

    private static void ForeignSendersDoNotHoldLink()
    {
        const double limit = 3.6; // The limit of 3.5 s and one step of the test.
        PreferredLinkLosesAircraft("a second ground station", true, limit, StationHeartbeat());
        PreferredLinkLosesAircraft("a ground station with component 1", true, limit, TypedHeartbeat(255, 1, Station, NoAutopilot));
        PreferredLinkLosesAircraft("a companion computer", true, limit, TypedHeartbeat(1, 191, Companion, NoAutopilot));
        PreferredLinkLosesAircraft("a gimbal", true, limit, TypedHeartbeat(1, 154, Gimbal, NoAutopilot));
        PreferredLinkLosesAircraft("a radio without an aircraft", true, limit, RadioStatus());
        PreferredLinkLosesAircraft("a radio that uses the numbers of the aircraft", true, limit,
            Frames.V2(1, 1, 109, 0, new byte[9]));
        PreferredLinkLosesAircraft("a silent link", true, 3.1);
        PreferredLinkLosesAircraft("no link has the aircraft", false, 0, StationHeartbeat(), RadioStatus());
    }

    // Two aircraft use one station. Only the one that is selected in Mission Planner counts.
    private static void SelectedAircraftCounts()
    {
        string ActiveWith(int selected)
        {
            using (var fixture = new TimingRouter())
            {
                fixture.Router.SelectedAircraft = () => selected;
                Advance(fixture, 10, i =>
                {
                    Deliver(fixture, 0, AircraftHeartbeat(1)); Deliver(fixture, 0, AircraftHeartbeat(2));
                    Deliver(fixture, 1, AircraftHeartbeat(1));
                });
                Advance(fixture, 15, i => { Deliver(fixture, 0, AircraftHeartbeat(2)); Deliver(fixture, 1, AircraftHeartbeat(1)); });
                string active = fixture.Router.ActiveLink;
                fixture.Router.SelectedAircraft = () => 3 - selected;
                Advance(fixture, 15.1, i => { Deliver(fixture, 0, AircraftHeartbeat(2)); Deliver(fixture, 1, AircraftHeartbeat(1)); });
                if (selected == 2)
                { Check(fixture.Router.ActiveLink == "radio", "a new selection does not change the link at once"); }
                return active;
            }
        }
        Check(ActiveWith(1) == "radio", "a second aircraft holds the link that lost the selected one");
        Check(ActiveWith(2) == "cell", "the router left the link that has the selected aircraft");
        Check(ActiveWith(0) == "cell", "without a selection, each aircraft counts");
        Check(ActiveWith(255) == "cell", "a selected sender that is no aircraft hides the aircraft");
    }

    // A manual choice stays, and a link gets the aircraft back only after the healthy time.
    private static void ManualChoiceAndReturn()
    {
        using (var fixture = new TimingRouter())
        {
            // The worker does not run in this fixture.
            TimingSet(fixture.Router, "_running", true);
            Advance(fixture, 1, i => { Deliver(fixture, 0, AircraftHeartbeat()); Deliver(fixture, 1, AircraftHeartbeat()); });
            Check(fixture.Router.SetManualOverride("cell"), "the preferred link can be selected");
            Advance(fixture, 20, i => { Deliver(fixture, 0, StationHeartbeat()); Deliver(fixture, 1, AircraftHeartbeat()); });
            Check(fixture.Router.ActiveLink == "cell", "the router changed the choice of the operator");
            Check(!fixture.Links[0].Stats.IsHeard, "the chosen link without the aircraft shows as heard");
            fixture.Router.SetManualOverride("");
            Check(fixture.Router.ActiveLink == "radio", "after the choice ends, the router keeps the link without the aircraft");
            double back = double.PositiveInfinity;
            Advance(fixture, 40, i =>
            {
                Deliver(fixture, 0, AircraftHeartbeat()); Deliver(fixture, 1, AircraftHeartbeat());
                if (fixture.Router.ActiveLink == "cell") { back = Math.Min(back, fixture.Clock.Seconds - 20); }
            });
            Check(back >= 1 && back < 4, "the router went back to the preferred link after " + back + " s");
        }
    }

    // The aircraft is not heard on the preferred link for 3.3 to 3.8 s, again and again. The radio still sends its status.
    private static void GapsNearTheLimit()
    {
        using (var fixture = new TimingRouter(config => config.PreferredLinkReconnectDelaySec = 10))
        {
            var gaps = new[] { 3.3, 3.6, 3.4, 3.7, 3.3, 3.8, 3.6, 3.4, 3.8, 3.7 };
            var wrong = new List<string>();
            Advance(fixture, 10, i => { Deliver(fixture, 0, AircraftHeartbeat()); Deliver(fixture, 1, AircraftHeartbeat()); });
            for (int cycle = 0; cycle < 40; cycle++)
            {
                double gap = gaps[cycle % gaps.Length], start = fixture.Clock.Seconds, left = double.NaN, back = double.NaN;
                Advance(fixture, start + 20, i =>
                {
                    double time = fixture.Clock.Seconds - start;
                    Deliver(fixture, 1, AircraftHeartbeat());
                    Deliver(fixture, 0, RadioStatus());
                    if (double.IsNaN(left) && fixture.Router.ActiveLink == "radio") { left = time; }
                    if (time > gap - .01) { Deliver(fixture, 0, AircraftHeartbeat()); }
                    if (!double.IsNaN(left) && double.IsNaN(back) && fixture.Router.ActiveLink == "cell") { back = time; }
                });
                bool leaves = gap > 3.5;
                if (leaves != !double.IsNaN(left)) { wrong.Add("gap " + gap + " s: left the link after " + left + " s"); }
                else if (leaves && !(back - left >= 9.95 && back - left <= 11))
                { wrong.Add("gap " + gap + " s: back after " + (back - left) + " s, not 10 s"); }
            }
            Check(wrong.Count == 0, wrong.Count + " of 40 gaps are wrong: " + string.Join("; ", wrong.Take(4)));
        }
    }

    // The aircraft is replaced by one with a different ID. Mission Planner still selects the old ID.
    private static void SelectedAircraftIsGone()
    {
        using (var fixture = new TimingRouter())
        {
            int selected = 1;
            fixture.Router.SelectedAircraft = () => selected;
            Advance(fixture, 10, i => { Deliver(fixture, 0, AircraftHeartbeat(1)); Deliver(fixture, 1, AircraftHeartbeat(1)); });
            // The commands of the selected aircraft can still arrive on its link.
            Advance(fixture, 39.9, i => { Deliver(fixture, 0, RadioStatus()); Deliver(fixture, 1, AircraftHeartbeat(2)); });
            Check(fixture.Router.ActiveLink == "cell", "the router gives the link to a different aircraft too early");
            Advance(fixture, 41, i => { Deliver(fixture, 0, RadioStatus()); Deliver(fixture, 1, AircraftHeartbeat(2)); });
            Check(fixture.Router.ActiveLink == "radio", "the router stays on a link without an aircraft: " + fixture.Router.ActiveLink);
            Check(!fixture.Links[1].Stats.IsHeard, "a different aircraft shows as the selected one");
            selected = 2;
            Advance(fixture, 41.1, i => Deliver(fixture, 1, AircraftHeartbeat(2)));
            Check(fixture.Links[1].Stats.IsHeard, "the new selection does not count at once");
        }
    }

    // The link of the selected aircraft closes. The other link has only a different aircraft.
    private static void ClosedLinkKeepsSelection()
    {
        using (var fixture = new TimingRouter())
        {
            fixture.Router.SelectedAircraft = () => 1;
            Advance(fixture, 5, i => { Deliver(fixture, 0, AircraftHeartbeat(2)); Deliver(fixture, 1, AircraftHeartbeat(1)); });
            Check(fixture.Router.ActiveLink == "radio" && !fixture.Links[0].Stats.IsHeard, "the fixture does not follow aircraft 1");
            fixture.Links[1].Dispose();
            Advance(fixture, 6, i => Deliver(fixture, 0, AircraftHeartbeat(2)));
            Check(fixture.Router.ActiveLink == "cell", "the router does not use the link that is left: " + fixture.Router.ActiveLink);
            Check(!fixture.Links[0].Stats.IsHeard, "after a link closed, a different aircraft shows as the selected one");
        }
    }

    // Mission Planner repeats a parameter write, or asks for the missing parameters of a list, each second.
    private static void ParametersLeaveLostLink()
    {
        void Transaction(string name, byte[] first, Func<int, byte[]> repeat)
        {
            using (var peer = LocalPeer())
            using (var fixture = new TimingRouter())
            {
                foreach (var link in fixture.Links) { link.Stats.LastRemote = (IPEndPoint)peer.Client.LocalEndPoint; }
                Advance(fixture, 5, i => { Deliver(fixture, 0, AircraftHeartbeat()); Deliver(fixture, 1, AircraftHeartbeat()); });
                Outbound(fixture, first);
                Check(fixture.Links[0].Stats.BytesSentOutbound == first.Length, name + " does not start on the active link");
                int[] requests = new int[2];
                int answers = 0;
                Advance(fixture, 15, i =>
                {
                    Deliver(fixture, 0, RadioStatus()); Deliver(fixture, 1, AircraftHeartbeat());
                    if (i % 10 != 0) { return; }
                    var before = fixture.Links.Select(link => link.Stats.BytesSentOutbound).ToArray();
                    Outbound(fixture, repeat(i));
                    for (int link = 0; link < 2; link++)
                    { if (fixture.Links[link].Stats.BytesSentOutbound > before[link]) { requests[link]++; } }
                    if (fixture.Links[1].Stats.BytesSentOutbound == before[1]) { return; }
                    // The aircraft answers on the link of the request.
                    long forwarded = fixture.Links[1].Stats.FramesForwarded;
                    Deliver(fixture, 1, Frames.ParamValue((ushort)i, (byte)i));
                    answers += (int)(fixture.Links[1].Stats.FramesForwarded - forwarded);
                });
                // The link is lost at 5 s, so the requests of 6, 7 and 8 s are too early.
                Check(requests[0] == 3 && requests[1] == 7, name + ": " + requests[0] + " requests on the lost link, " +
                    requests[1] + " on the link with the aircraft, not 3 and 7");
                CheckEq(answers, 7, name + ": answers that reach Mission Planner");
            }
        }
        Transaction("parameter write", Frames.V2(255, 190, 23, 1, new byte[23]), i => Frames.V2(255, 190, 23, (byte)i, new byte[23]));
        Transaction("parameter list", Frames.ParamRequestList(1), i => Frames.V2(255, 190, 20, (byte)i, new byte[20]));
    }
    // The peer waits for a first packet. After a battery change, it forgets the station.
    private static void SilentPeerGetsHello()
    {
        using (var peer = LocalPeer())
        using (var standby = LocalPeer())
        using (var fixture = new TimingRouter(config => { FixedPeer(config, 0, peer); FixedPeer(config, 1, standby); }))
        {
            byte sequence = 0;
            // Mission Planner sends one heartbeat and one command each second.
            (int Hello, int Command, int Standby) Second(double time)
            {
                // A good link gets the heartbeat of the station itself.
                bool good = fixture.Links[0].LastPacket != RouterClock.Unset && time - fixture.Links[0].LastPacket < 3;
                fixture.Clock.Seconds = time;
                fixture.Poll();
                Outbound(fixture, StationHeartbeat(sequence++));
                int hello = Received(peer, 0, (byte)(good ? 255 : 254)), other = Received(standby, 0, 254);
                Outbound(fixture, MakeArmCommandLong(sequence));
                CheckEq(Received(standby, 76), 0, "a command reached the silent standby link at " + time + " s");
                return (hello, Received(peer, 76), other);
            }
            Check(Second(0) == (1, 0, 1), "before the first packet, a link does not get the heartbeat, or it gets a command");
            Deliver(fixture, 0, AircraftHeartbeat());
            Deliver(fixture, 1, AircraftHeartbeat());
            Check(Second(1) == (1, 1, 0), "a good link gets the heartbeat and the command one time, the standby link nothing");
            int hellos = 0, commands = 0, standbys = 0;
            for (int time = 4; time <= 40; time++)
            {
                var got = Second(time);
                hellos += got.Hello; commands += got.Command; standbys += got.Standby;
            }
            // From 4 s, both links lost the aircraft and give no data, so each second has one hello.
            Check(hellos == 37 && standbys == 37, "silent links got " + hellos + " and " + standbys + " hellos, not 37");
            CheckEq(commands, 0, "a silent link gets no command");
            // The peer hears the station and answers.
            Deliver(fixture, 0, AircraftHeartbeat());
            Check(Second(41) is var back && back.Hello == 1 && back.Command == 1, "the link does not work after the peer came back");
        }
    }

    // Only data that nobody confirms tells Windows that the peer of a TCP link lost its power.
    private static async Task SilentTcpStandbyGetsHello()
    {
        var listener = new TcpListener(IPAddress.Loopback, 0);
        listener.Start();
        try
        {
            using (var fixture = new TimingRouter(config =>
            {
                config.Links[1].Transport = "TCP";
                config.Links[1].RemoteHost = "127.0.0.1";
                config.Links[1].Port = ((IPEndPoint)listener.LocalEndpoint).Port;
            }))
            using (var peer = await AcceptTcpPeer(listener))
            {
                Check(await WaitUntil(() => { fixture.Poll(); return fixture.Links[1].Stats.IsOpen; }, 2000), "the TCP link opens");
                Deliver(fixture, 0, AircraftHeartbeat());
                Deliver(fixture, 1, AircraftHeartbeat());
                fixture.Clock.Seconds = 11;
                Deliver(fixture, 0, AircraftHeartbeat());
                Outbound(fixture, MakeArmCommandLong(1));
                Outbound(fixture, StationHeartbeat());
                Check(await WaitUntil(() => peer.Available > 0, 2000), "a silent TCP standby link gets no heartbeat");
                if (peer.Available == 0) { return; }
                var bytes = new byte[256];
                int count = peer.GetStream().Read(bytes, 0, bytes.Length);
                Check(count == StationHeartbeat().Length && Frames.MsgIdOf(bytes.Take(count).ToArray()) == 0 && bytes[5] == 254,
                    "a silent TCP standby link got more than the hello");
            }
        }
        finally { listener.Stop(); }
    }

    // The number of heartbeats that a standby link gets in about 38 s, while the main link has the aircraft.
    private static long StandbyGreetings(Action<TimingRouter, int> step)
    {
        using (var peer = LocalPeer())
        using (var fixture = new TimingRouter(config => FixedPeer(config, 1, peer)))
        {
            Deliver(fixture, 0, AircraftHeartbeat()); Deliver(fixture, 1, AircraftHeartbeat());
            Advance(fixture, 40, i =>
            {
                Deliver(fixture, 0, AircraftHeartbeat());
                step(fixture, i);
                if (i % 10 == 0) { Outbound(fixture, StationHeartbeat()); }
            });
            return fixture.Links[1].Stats.BytesSentOutbound / StationHeartbeat().Length;
        }
    }

    private static void GreetingRate()
    {
        long opened = StandbyGreetings((fixture, i) => { if (i == 20) { fixture.Links[1].Dispose(); } });
        Check(opened >= 30, "a link that opened again got only " + opened + " hellos in 38 s");
        long foreign = StandbyGreetings((fixture, i) => Deliver(fixture, 1, StationHeartbeat()));
        Check(foreign >= 30, "a standby link with only a second station got only " + foreign + " hellos in 38 s");
        CheckEq(StandbyGreetings((fixture, i) => Deliver(fixture, 1, AircraftHeartbeat())), 0,
            "a standby link that has the aircraft gets no heartbeat");
        CheckEq(StandbyGreetings((fixture, i) => Deliver(fixture, 1, AircraftHeartbeat(2))), 0,
            "a standby link that has a different aircraft gets no heartbeat");
    }

    // ArduPilot must read the hello, and it must not count as a heartbeat of its station. pymavlink made these frames, all with
    // the sequence 7, so the CRC is correct.
    private static void GreetingIsOtherStation()
    {
        byte[] Bytes(string text) => Enumerable.Range(0, text.Length / 2).Select(i => Convert.ToByte(text.Substring(2 * i, 2), 16)).ToArray();
        const string station254 = "fd09000007febe00000000000000060800040354b2";
        void Hello(string name, byte[] sent, string expected)
        {
            string hello = null;
            new MavlinkFrameParser().Push(sent, sent.Length,
                frame => hello = BitConverter.ToString(frame.AsOtherStation()).Replace("-", "").ToLowerInvariant());
            Check(hello == expected, "the hello for " + name + " is " + hello + ", not " + expected);
        }
        var heartbeat = Bytes("fd09000007ffbe0000000000000006080004037efa");
        Hello("a station", heartbeat, station254);
        Hello("a station with the ID 254", Bytes(station254), "fd09000007fdbe0000000000000006080004032a6a");
        Hello("a station with MAVLink 1", Bytes("fe0907ffbe00000000000608000403ce51"), "fe0907febe000000000006080004036354");
        var signed = heartbeat.Concat(new byte[13]).ToArray();
        signed[2] = 1;
        Frames.WithChecksum(signed, 19, 0);
        Hello("a station that signs", signed, station254);
    }

    // The driver of the standby port does not take the data.
    private static void BlockedStandbyWrite()
    {
        using (var peer = LocalPeer())
        using (var standby = LocalPeer())
        using (var release = new ManualResetEventSlim())
        using (var fixture = new TimingRouter(config => { FixedPeer(config, 0, peer); FixedPeer(config, 1, standby); }))
        {
            Deliver(fixture, 0, AircraftHeartbeat());
            fixture.Links[1].Write = bytes => release.Wait(3000);
            var watch = Stopwatch.StartNew();
            Outbound(fixture, StationHeartbeat(), false);
            Outbound(fixture, MakeArmCommandLong(1), false);
            fixture.Links[1].Dispose();
            long elapsed = watch.ElapsedMilliseconds;
            CheckEq(Received(peer, 76), 1, "the command on the active link");
            Check(elapsed < 1000, "a blocked standby port held the command or the close for " + elapsed + " ms");
            release.Set();
        }
        using (var standby = LocalPeer())
        using (var fixture = new TimingRouter(config => FixedPeer(config, 1, standby)))
        {
            var log = new List<string>();
            fixture.Router.LogMessage += (sender, message) => log.Add(message);
            fixture.Links[1].Write = bytes => throw new System.IO.IOException("the port is gone");
            Outbound(fixture, StationHeartbeat());
            fixture.Poll();
            Check(!fixture.Links[1].Stats.IsOpen && log.Any(message => message.Contains("the port is gone")),
                "a failed heartbeat does not close the link with a message");
        }
    }
}
