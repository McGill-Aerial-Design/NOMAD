// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
// The rule "this link has the aircraft" and the hello to a silent link. The README of the router has the same rows.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Net;
using System.Net.Sockets;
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

    private static void Outbound(TimingRouter fixture, byte[] bytes) =>
        new MavlinkFrameParser().Push(bytes, bytes.Length, frame =>
            TimingCall(fixture.Router, "ForwardOutbound", new ConsumerConfig { AllowOutbound = true }, frame));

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
                fixture.Router.SelectedSystem = selected;
                Advance(fixture, 10, i =>
                {
                    Deliver(fixture, 0, AircraftHeartbeat(1)); Deliver(fixture, 0, AircraftHeartbeat(2));
                    Deliver(fixture, 1, AircraftHeartbeat(1));
                });
                Advance(fixture, 15, i => { Deliver(fixture, 0, AircraftHeartbeat(2)); Deliver(fixture, 1, AircraftHeartbeat(1)); });
                string active = fixture.Router.ActiveLink;
                fixture.Router.SelectedSystem = 3 - selected;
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

    // For 10 minutes, the preferred link loses 30 % of the frames. The aircraft sends 10 frames each second.
    private static void BadRadioDoesNotFlap()
    {
        using (var fixture = new TimingRouter())
        {
            var random = new Random(7);
            int changes = 0;
            string last = "cell";
            Advance(fixture, 600, i =>
            {
                byte[] frame = i % 10 == 0 ? AircraftHeartbeat() : Frames.Marker((uint)i, (byte)i);
                if (random.NextDouble() >= .3) { Deliver(fixture, 0, frame); }
                Deliver(fixture, 1, frame);
                if (fixture.Router.ActiveLink != last) { changes++; last = fixture.Router.ActiveLink; }
            });
            CheckEq(changes, 0, "changes of the link in 10 minutes with 30 % loss");
        }
    }

    // The peer waits for a first packet. After a battery change, it forgets the station.
    private static void SilentPeerGetsHello()
    {
        using (var peer = new UdpClient(new IPEndPoint(IPAddress.Loopback, 0)))
        using (var standby = new UdpClient(new IPEndPoint(IPAddress.Loopback, 0)))
        using (var fixture = new TimingRouter(config =>
        {
            foreach (var pair in new[] { (Link: 0, Peer: peer), (Link: 1, Peer: standby) })
            {
                config.Links[pair.Link].RemoteHost = "127.0.0.1";
                config.Links[pair.Link].RemotePort = ((IPEndPoint)pair.Peer.Client.LocalEndPoint).Port;
            }
        }))
        {
            byte sequence = 0;
            int Received(UdpClient socket, uint message)
            {
                int count = 0;
                IPEndPoint sender = null;
                SpinWait.SpinUntil(() => socket.Available > 0, 5);
                while (socket.Available > 0) { if (Frames.MsgIdOf(socket.Receive(ref sender)) == message) { count++; } }
                return count;
            }
            // Mission Planner sends one heartbeat and one command each second.
            (int Hello, int Command, int Standby) Second(double time)
            {
                fixture.Clock.Seconds = time;
                fixture.Poll();
                Outbound(fixture, StationHeartbeat(sequence++));
                int hello = Received(peer, 0), other = Received(standby, 0);
                Outbound(fixture, MakeArmCommandLong(sequence));
                CheckEq(Received(standby, 76), 0, "a command reached the silent standby link at " + time + " s");
                return (hello, Received(peer, 76), other);
            }
            Check(Second(0) == (1, 0, 1), "before the first packet, a link does not get the heartbeat, or it gets a command");
            Deliver(fixture, 0, AircraftHeartbeat());
            Deliver(fixture, 1, AircraftHeartbeat());
            Check(Second(1) == (1, 1, 0), "a good link gets the heartbeat and the command one time, the standby link nothing");
            int hellos = 0, commands = 0, standbys = 0;
            var times = new List<double>();
            for (int time = 4; time <= 40; time++)
            {
                var got = Second(time);
                hellos += got.Hello; commands += got.Command; standbys += got.Standby;
                if (got.Hello > 0) { times.Add(time); }
            }
            Check(hellos > 0, "a link that was heard one time and is silent gets no heartbeat again");
            Check(standbys == hellos, "the standby link got " + standbys + " heartbeats, the other link " + hellos);
            CheckEq(commands, 0, "a silent link gets no command");
            Check(times.Count > 1 && times[0] <= 10, "the first heartbeat comes at " + times.FirstOrDefault() + " s");
            // ArduPilot starts its ground station failsafe after 5 s without a heartbeat. The hello must not prevent it.
            Check(times.Zip(times.Skip(1), (first, next) => next - first).All(gap => gap >= 10),
                "heartbeats to a silent link come too often: " + string.Join(", ", times));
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
                Check(bytes.Take(count).SequenceEqual(StationHeartbeat()), "a silent TCP standby link got more than the heartbeat");
            }
        }
        finally { listener.Stop(); }
    }
}
