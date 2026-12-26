// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
// ============================================================
// Plugin-owned ground-router tests
// ============================================================
// Compiled with infra/transport/ground_router and the plugin owner
// by scripts/build/test_ground_router.ps1 (plain csc, no test
// framework — exits non-zero on failure).
// Run via `pixi run test-ground-router-logic`.
//
// Exercises the router over real loopback UDP sockets:
//   - MAVLink v1/v2 frame parsing (splits, batching, garbage)
//   - health grading thresholds
//   - cross-link dedup: mirrored streams reach MP exactly once
//   - automatic failover and preferred-link recovery
//   - manual link override (inbound + outbound pinning)
//   - outbound routing to the active link only (a GCS command
//     must never be duplicated onto both links)
//   - parameter transaction pinning: reads stay on one link and
//     re-pin to the surviving link after the pinned link dies
//   - bind-failure fallback + watchdog socket reopen
//   - stop/restart rebinding
//   - high-rate mirrored stress with strict no-loss/no-dup checks
// ============================================================

using System;
using System.Collections.Concurrent;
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

    private static int Main()
    {
        RunAll().GetAwaiter().GetResult();
        Console.WriteLine(_failures == 0
            ? "All ground-router tests passed."
            : $"{_failures} ground-router assertion(s) FAILED.");
        return _failures == 0 ? 0 : 1;
    }

    private static async Task RunAll()
    {
        await RunAsync("owner: native outbound and profile replacement", PluginOwnerLifecycle);
        await RunAsync("timing: learned consumer endpoint across UTC jumps", ConsumerEndpointClockJumps);
        await RunAsync("router: learned UDP peer resists foreign traffic and recovers after timeout", LearnedPhysicalPeer);
        Run("timing: physical freshness, health and jitter across UTC jumps", PhysicalFreshnessClockJumps);
        Run("timing: periodic stats and rate windows across UTC jumps", StatsClockJumps);
        Run("timing: reconnect boundary across UTC jumps", ReconnectClockJumps);
        Run("timing: TCP and DNS opening deadlines across UTC jumps", OpeningClockJumps);
        await RunAsync("router: a slow serial port does not hold the status or the stop", SlowSerialPort);
        Run("timing: failover cooldown and recovery dwell across UTC jumps", FailoverClockJumps);
        Run("timing: echo prevention across UTC jumps", EchoClockJumps);
        Run("timing: duplicate sweep and parameter expiry across UTC jumps", ExpiryClockJumps);
        await RunAsync("multi-link: one, two and four enabled links", LinkCollectionSizes);
        Run("review: local address and topology guard", LocalAddressGuardChecks);
        Run("review: generic link status and membership", LinkStatusDisplayChecks);
        await RunAsync("review: resolved local destination rejected", ResolvedLocalDestination);
        Run("multi-link: configuration rejection", MultiConfigValidation);
        Run("multi-link: explicit Links and Consumers are required", RouterRequiresExplicitTopology);
        await RunAsync("multi-link: three links, consumers, pinning and cleanup", MultiLinkRouting);
        await RunAsync("multi-link: receive-only consumer outbound admission", ReadOnlyConsumerOutboundAdmission);
        await RunAsync("multi-link: initial announcement", InitialAnnouncement);
        await RunAsync("multi-link: TCP isolation and reconnect", TcpIsolation);
        Run("parser: single v2 frame", ParserSingleV2);
        Run("parser: single v1 frame", ParserSingleV1);
        Run("parser: byte-by-byte split delivery", ParserByteSplit);
        Run("parser: back-to-back frames in one buffer", ParserBackToBack);
        Run("parser: garbage before frame is skipped", ParserGarbageSkipped);
        Run("parser: signed v2 frame", ParserSignedV2);
        Run("parser: frame split across chunk boundary", ParserChunkBoundary);
        Run("parser: a damaged length loses one frame", ParserDamagedLength);
        Run("parser: a stray start byte loses no frame", ParserStrayStart);
        Run("parser: a damaged frame is not passed on", ParserDamagedFrame);
        Run("health: classification thresholds", HealthClassification);
        Run("health: only an autopilot heartbeat is the aircraft", AircraftHeartbeats);
        Run("aircraft: other senders do not hold a link that lost the aircraft", ForeignSendersDoNotHoldLink);
        Run("aircraft: the selected aircraft counts", SelectedAircraftCounts);
        Run("aircraft: manual choice and return to the preferred link", ManualChoiceAndReturn);
        Run("aircraft: gaps near the limit", GapsNearTheLimit);
        Run("aircraft: the selected aircraft is replaced", SelectedAircraftIsGone);
        Run("aircraft: a closed link does not change the selection", ClosedLinkKeepsSelection);
        Run("aircraft: parameters leave a link that lost the aircraft", ParametersLeaveLostLink);
        Run("hello: only a link without an aircraft gets it", GreetingRate);
        Run("hello: a different station, without a signature", GreetingIsOtherStation);
        Run("hello: a blocked standby port does not hold a command", BlockedStandbyWrite);
        Run("hello: a silent peer gets heartbeats and no commands", SilentPeerGetsHello);
        await RunAsync("hello: a silent TCP standby link gets heartbeats", SilentTcpStandbyGetsHello);

        await RunAsync("router: single-link forwarding, no loss / no dup", SingleLinkNoLossNoDup);
        await RunAsync("router: mirrored traffic deduped to exactly one copy", DedupMirrored);
        await RunAsync("router: per-component sequence loss tracking", SeqLossPerComponent);
        await RunAsync("router: failover to healthy link + preferred recovery", FailoverAndRecovery);
        await RunAsync("router: manual override pins inbound and outbound", ManualOverride);
        await RunAsync("router: outbound goes to active link only", OutboundActiveOnly);
        await RunAsync("router: outbound split frame reassembled once", OutboundSplitFrame);
        await RunAsync("router: bind failure falls back, watchdog reopens", BindFailureWatchdog);
        await RunAsync("router: param transaction pinning and re-pin", ParamPinningAndRepin);
        await RunAsync("router: stop/restart rebinds cleanly", StopRestart);
        await RunAsync("router: stress — mirrored high-rate, strict no dup/loss", StressMirrored);
        await RunAsync("router: stress — bidirectional concurrent traffic", StressBidirectional);
    }

    // ============================================================
    // Harness
    // ============================================================


    // ============================================================
    // Parser tests
    // ============================================================

    private static void ParserSingleV2()
    {
        var p = new MavlinkFrameParser();
        var f = Frames.V2(7, 8, 0x12345, 42, new byte[] { 1, 2, 3, 4, 5 });
        var got = new List<MavlinkFrame>();
        p.Push(f, f.Length, got.Add);
        CheckEq(got.Count, 1, "v2 emits one frame");
        if (got.Count == 1)
        {
            var m = got[0];
            Check(m.IsV2, "v2 flag set");
            CheckEq(m.Sysid, 7, "sysid");
            CheckEq(m.Compid, 8, "compid");
            CheckEq(m.Msgid, 0x12345, "24-bit msgid");
            CheckEq(m.Seq, 42, "seq");
            CheckEq(m.RawLength, f.Length, "raw length");
            Check(m.Raw.Take(f.Length).SequenceEqual(f), "raw bytes preserved");
            CheckEq(m.PayloadOffset, 10, "payload offset");
            CheckEq(m.PayloadLength, 5, "payload length");
        }
        CheckEq(p.FramesEmitted, 1, "FramesEmitted counter");
        CheckEq(p.ResyncCount, 0, "no resyncs");
    }

    private static void ParserSingleV1()
    {
        var p = new MavlinkFrameParser();
        var f = Frames.V1(3, 4, 33, 11, new byte[] { 9, 8, 7 });
        var got = new List<MavlinkFrame>();
        p.Push(f, f.Length, got.Add);
        CheckEq(got.Count, 1, "v1 emits one frame");
        if (got.Count == 1)
        {
            var m = got[0];
            Check(!m.IsV2, "v1 flag");
            CheckEq(m.Sysid, 3, "sysid");
            CheckEq(m.Compid, 4, "compid");
            CheckEq(m.Msgid, 33, "msgid");
            CheckEq(m.Seq, 11, "seq");
            CheckEq(m.RawLength, f.Length, "raw length");
            CheckEq(m.PayloadOffset, 6, "payload offset");
        }
    }

    private static void ParserByteSplit()
    {
        var p = new MavlinkFrameParser();
        var f = Frames.V2(1, 1, 33, 5, new byte[7]);
        int emitted = 0;
        bool premature = false;
        for (int i = 0; i < f.Length; i++)
        {
            int idx = i;
            p.Push(new[] { f[i] }, 1, _ =>
            {
                if (idx < f.Length - 1) premature = true;
                emitted++;
            });
        }
        CheckEq(emitted, 1, "byte-by-byte push emits exactly one frame");
        Check(!premature, "frame only emitted once complete");
    }

    private static void ParserBackToBack()
    {
        var p = new MavlinkFrameParser();
        var buf = Frames.V2(1, 1, 1, 0, new byte[3])
            .Concat(Frames.V1(1, 1, 2, 1, new byte[4]))
            .Concat(Frames.V2(1, 1, 3, 2, new byte[5]))
            .ToArray();
        var msgids = new List<uint>();
        p.Push(buf, buf.Length, m => msgids.Add(m.Msgid));
        Check(msgids.SequenceEqual(new uint[] { 1, 2, 3 }),
              $"three frames parsed in order (got [{string.Join(",", msgids)}])");
    }

    private static void ParserGarbageSkipped()
    {
        var p = new MavlinkFrameParser();
        var garbage = new byte[] { 0x00, 0x12, 0x34, 0x56, 0x99, 0x10 }; // no STX bytes
        var f = Frames.V2(1, 1, 77, 9, new byte[2]);
        var got = new List<MavlinkFrame>();
        p.Push(garbage, garbage.Length, got.Add);
        CheckEq(got.Count, 0, "garbage alone emits nothing");
        p.Push(f, f.Length, got.Add);
        CheckEq(got.Count, 1, "frame after garbage parses");
        if (got.Count == 1) CheckEq(got[0].Msgid, 77, "msgid after garbage");
    }

    private static void ParserSignedV2()
    {
        var p = new MavlinkFrameParser();
        var f = Frames.V2(1, 1, 5, 3, new byte[5], signedFrame: true);
        CheckEq(f.Length, 30, "signed v2 frame is header+payload+crc+13B signature");
        var got = new List<MavlinkFrame>();
        p.Push(f, f.Length - 1, got.Add);
        CheckEq(got.Count, 0, "signed frame not emitted before signature complete");
        p.Push(new[] { f[f.Length - 1] }, 1, got.Add);
        CheckEq(got.Count, 1, "signed frame emitted after final byte");
        if (got.Count == 1) CheckEq(got[0].RawLength, 30, "signed frame raw length includes signature");
    }

    private static void ParserChunkBoundary()
    {
        var p = new MavlinkFrameParser();
        var f1 = Frames.V2(1, 1, 10, 0, new byte[6]);
        var f2 = Frames.V2(1, 1, 11, 1, new byte[8]);
        var chunk1 = f1.Concat(f2.Take(7)).ToArray();
        var chunk2 = f2.Skip(7).ToArray();
        var msgids = new List<uint>();
        p.Push(chunk1, chunk1.Length, m => msgids.Add(m.Msgid));
        CheckEq(msgids.Count, 1, "only complete frame emitted from first chunk");
        p.Push(chunk2, chunk2.Length, m => msgids.Add(m.Msgid));
        Check(msgids.SequenceEqual(new uint[] { 10, 11 }), "both frames recovered across chunk boundary");
    }

    // ATTITUDE from pymavlink: a message that the router does not read, with a payload of 28 bytes.
    private static readonly byte[] Attitude =
    {
        0xFD, 0x1C, 0x00, 0x00, 0x07, 0x01, 0x01, 0x1E, 0x00, 0x00, 0x40, 0xE2, 0x01, 0x00, 0xCD, 0xCC, 0xCC, 0x3D, 0xCD, 0xCC,
        0x4C, 0xBE, 0x00, 0x00, 0xC0, 0x3F, 0x0A, 0xD7, 0x23, 0x3C, 0x0A, 0xD7, 0xA3, 0x3C, 0x8F, 0xC2, 0xF5, 0x3C, 0xC1, 0xD7,
    };

    private static List<MavlinkFrame> Parse(MavlinkFrameParser parser, IEnumerable<byte> bytes)
    {
        var frames = new List<MavlinkFrame>();
        var data = bytes.ToArray();
        parser.Push(data, data.Length, frames.Add);
        return frames;
    }

    private static void ParserDamagedLength()
    {
        foreach (byte length in new byte[] { 0, 60, 255 })
        {
            var parser = new MavlinkFrameParser();
            var bytes = Enumerable.Range(0, 12).SelectMany(_ => Attitude).ToArray();
            bytes[Attitude.Length + 1] = length;
            var frames = Parse(parser, bytes);
            CheckEq(frames.Count, 11, "length " + length + ": the good frames");
            Check(frames.All(frame => frame.Raw.SequenceEqual(Attitude)), "length " + length + ": the frames are unchanged");
            CheckEq(parser.ResyncCount, 1, "length " + length + ": the frame errors");
        }
    }

    private static void ParserStrayStart()
    {
        foreach (byte start in new byte[] { 0xFD, 0xFE })
        {
            var parser = new MavlinkFrameParser();
            var frames = Parse(parser, new[] { start }.Concat(Enumerable.Range(0, 12).SelectMany(_ => Attitude)));
            CheckEq(frames.Count, 12, "stray " + start + ": the good frames");
            Check(parser.ResyncCount > 0, "stray " + start + ": the frame error is counted");
        }
    }

    private static void ParserDamagedFrame()
    {
        // Each byte after the length, in a message that the router reads and in one that it does not.
        foreach (var good in new[] { Frames.Heartbeat(1, 1, 5), Attitude })
        {
            for (int index = 3; index < good.Length; index++)
            {
                var damaged = (byte[])good.Clone();
                damaged[index] ^= 0x10;
                var parser = new MavlinkFrameParser();
                CheckEq(Parse(parser, damaged).Count, 0, "damaged byte " + index + " of " + good.Length);
                CheckEq(parser.ResyncCount, 1, "damaged byte " + index + " of " + good.Length + ": the frame errors");
            }
        }
    }

    // ============================================================
    // Health classification (private static — invoked via reflection)
    // ============================================================

    private static void HealthClassification()
    {
        var mi = typeof(GroundLinkRouter).GetMethod("ClassifyHealth", BindingFlags.NonPublic | BindingFlags.Static);
        Check(mi != null, "ClassifyHealth method found");
        if (mi == null) return;
        var now = DateTime.UtcNow;

        LinkHealth Grade(Action<LinkSourceStats> set)
        {
            var s = new LinkSourceStats
            {
                IsOpen = true,
                IsConnected = true,
                IsHeard = true,
                LastPacketTime = now,
                LastHeartbeatTime = now,
                FramesReceived = 1000,
                DataRateBps = 5000,
                PacketLossPercent = 0,
                LatencyMs = 0,
            };
            set(s);
            mi.Invoke(null, new object[] { s, (now - s.LastPacketTime).TotalSeconds,
                (now - s.LastHeartbeatTime).TotalSeconds });
            return s.Health;
        }

        Check(Grade(s => s.IsOpen = false) == LinkHealth.Disconnected, "closed link → Disconnected");
        Check(Grade(s => s.IsConnected = false) == LinkHealth.Disconnected, "silent link → Disconnected");
        Check(Grade(s => s.IsHeard = false) == LinkHealth.Critical, "link without the aircraft → Critical");
        Check(Grade(s => { }) == LinkHealth.Excellent, "fresh fast link → Excellent");
        Check(Grade(s => s.LastHeartbeatTime = now.AddSeconds(-2)) == LinkHealth.Good, "heartbeat 2s stale → Good");
        Check(Grade(s => s.LastHeartbeatTime = now.AddSeconds(-3)) == LinkHealth.Fair, "heartbeat 3s stale → Fair");
        Check(Grade(s => s.LastHeartbeatTime = now.AddSeconds(-5)) == LinkHealth.Poor, "heartbeat 5s stale → Poor");
        Check(Grade(s => s.LastHeartbeatTime = now.AddSeconds(-9)) == LinkHealth.Critical,
              "heartbeat 9s stale → Critical");
        Check(Grade(s => s.LastPacketTime = now.AddSeconds(-6)) == LinkHealth.Critical, "packets 6s stale → Critical");
        Check(Grade(s => s.PacketLossPercent = 10) == LinkHealth.Good, "10% loss → Good");
        Check(Grade(s => s.PacketLossPercent = 30) == LinkHealth.Fair, "30% loss → Fair");
        Check(Grade(s => s.PacketLossPercent = 70) == LinkHealth.Poor, "70% loss → Poor");
        Check(Grade(s => s.LatencyMs = 600) == LinkHealth.Good, "600ms jitter → Good");
        Check(Grade(s => s.LatencyMs = 1600) == LinkHealth.Fair, "1600ms jitter → Fair");
        Check(Grade(s => s.DataRateBps = 10) == LinkHealth.Poor, "10 B/s on a busy link → Poor");
        Check(Grade(s => s.DataRateBps = 50) == LinkHealth.Fair, "50 B/s → Fair");
        Check(Grade(s => s.DataRateBps = 100) == LinkHealth.Good, "100 B/s → Good");
    }
}
