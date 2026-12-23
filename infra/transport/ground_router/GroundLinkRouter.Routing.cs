// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors

using System;
using System.Collections.Generic;
using System.Linq;

namespace NOMAD.MissionPlanner
{
    public partial class GroundLinkRouter
    {
        // Only delivered frames enter this bounded window: a standby copy cannot suppress the active copy.
        private readonly Dictionary<string, Tuple<string, double>> _forwarded =
            new Dictionary<string, Tuple<string, double>>();
        private double _nextSweep;
        private string _paramLink;
        private double _paramActivity = RouterClock.Unset;
        private const double ParamTimeout = 4;
        // The senders that were an autopilot since the start of the router: system ID * 256 + component ID.
        private readonly HashSet<int> _autopilots = new HashSet<int>();
        // A link that lost the selected aircraft keeps its place for this time before a link with only a different aircraft.
        // The uplink of a radio can still work when nothing comes back.
        private const double OtherAircraftSeconds = 30;

        private void ProcessIncoming(PhysicalLink link, byte[] bytes, int count)
        {
            link.Stats.BytesReceived += count;
            link.Parser.Push(bytes, count, frame => ProcessFrame(link, frame));
            link.Stats.FrameErrors = link.Parser.ResyncCount;
        }

        private void ProcessFrame(PhysicalLink link, MavlinkFrame frame)
        {
            var now = _clock.Seconds();
            var s = link.Stats;
            if (!Usable(link, now))
            {
                link.HealthySince = RouterClock.Unset;
            }
            s.LastPacketTime = _clock.UtcNow();
            link.LastPacket = now;
            s.IsConnected = true;
            s.FramesReceived++;
            UpdateSequence(link, frame);
            UpdateFrameMetrics(link, frame, now);
            ForwardInbound(link, frame, now);
        }

        private void UpdateFrameMetrics(PhysicalLink link, MavlinkFrame frame, double now)
        {
            var s = link.Stats;
            int sender = (frame.Sysid << 8) | frame.Compid;
            if (frame.IsAircraftHeartbeat)
            {
                _autopilots.Add(sender);
                if (link.LastHeartbeat != RouterClock.Unset)
                {
                    double jitter = Math.Abs((now - link.LastHeartbeat) * 1000 - 1000);
                    s.LatencyMs = s.LatencyMs * 0.7 + jitter * 0.3;
                }
                s.LastHeartbeatTime = s.LastPacketTime;
                link.LastHeartbeat = now;
                s.HeartbeatCount++;
            }
            // A radio makes RADIO_STATUS itself, with any sender.
            if (!frame.IsRadioStatus && _autopilots.Contains(sender)) { link.Aircraft[frame.Sysid] = now; }
            if (frame.IsRadioStatus && frame.PayloadLength >= 6)
            {
                // MAVLink uses size-sorted fields for both v1 and v2 RADIO_STATUS.
                s.Rssi = frame.Raw[frame.PayloadOffset + 4];
                s.RemRssi = frame.Raw[frame.PayloadOffset + 5];
            }
        }

        private void ForwardInbound(PhysicalLink link, MavlinkFrame frame, double now)
        {
            var s = link.Stats;
            SelectLink(now);
            string source = link.Config.Id;
            string selected = ActiveLink;
            ReleaseParameters(now);
            if (IsParameter(frame) && _paramLink != null)
            {
                selected = _paramLink;
            }
            if (source != selected)
            {
                CountDuplicate(link, frame, now); return;
            }
            if (CountDuplicate(link, frame, now))
            {
                return;
            }
            if (IsParameter(frame) && _paramLink != null)
            {
                _paramActivity = now;
            }
            Sweep(now);
            if (_forwarded.Count >= 16384)
            {
                return;
            }
            _forwarded[Convert.ToBase64String(frame.Raw)] = Tuple.Create(source, now);
            s.FramesForwarded++;
            foreach (var consumer in _consumers)
            {
                consumer.Send(frame.Raw);
            }
            Sweep(now);
        }

        private bool CountDuplicate(PhysicalLink link, MavlinkFrame frame, double now)
        {
            if (!_cfg.DedupEnabled)
            {
                return false;
            }
            if (_forwarded.TryGetValue(Convert.ToBase64String(frame.Raw), out var seen) &&
                seen.Item1 != link.Config.Id && (now - seen.Item2) * 1000 < 750)
            {
                link.Stats.FramesDuplicate++; return true;
            }
            return false;
        }

        private void Sweep(double now)
        {
            if (now < _nextSweep && _forwarded.Count < 16384)
            {
                return;
            }
            foreach (var key in _forwarded.Where(p => (now - p.Value.Item2) * 1000 >= 750)
                .Select(p => p.Key).ToList()) { _forwarded.Remove(key); }
            // Fail closed on overflow: drop new unseen telemetry until entries age out.
            _nextSweep = now + .250;
        }

        private static void UpdateSequence(PhysicalLink link, MavlinkFrame frame)
        {
            int key = (frame.Sysid << 8) | frame.Compid;
            if (link.Sequences.TryGetValue(key, out var previous))
            {
                int delta = (frame.Seq - previous + 256) & 255;
                if (delta == 0 || delta >= 128)
                {
                    return;
                }
                link.Seen++;
                link.Lost += delta - 1;
            }
            link.Sequences[key] = frame.Seq;
            long total = link.Seen + link.Lost;
            link.Stats.PacketLossPercent = total == 0 ? 0 : link.Lost * 100.0 / total;
        }

        private static bool IsParameter(MavlinkFrame frame) =>
            (frame.Msgid >= 20 && frame.Msgid <= 23) || (frame.Msgid >= 320 && frame.Msgid <= 324);

        // Parameters stay on their link until the transaction ends or the active link is nearer to the aircraft.
        private void ReleaseParameters(double now)
        {
            if (_paramLink == null) { return; }
            PhysicalLink Find(string id) => _links.FirstOrDefault(l => l.Config.Id == id);
            if (now - _paramActivity > ParamTimeout || AircraftRank(Find(_paramLink), now) < AircraftRank(Find(ActiveLink), now))
            {
                _paramLink = null;
            }
        }

        private void ForwardOutbound(ConsumerConfig consumer, MavlinkFrame frame)
        {
            if (!consumer.AllowOutbound)
            {
                return;
            }
            var now = _clock.Seconds();
            if (_forwarded.TryGetValue(Convert.ToBase64String(frame.Raw), out var echo) &&
                (now - echo.Item2) * 1000 < 750) { return; }
            SelectLink(now);
            string selected = SelectOutboundLink();
            ReleaseParameters(now);
            if (IsParameter(frame))
            {
                if (_paramLink == null)
                {
                    _paramLink = selected; _paramActivity = now;
                }
                selected = _paramLink;
            }
            var link = _links.FirstOrDefault(l => l.Config.Id == selected);
            bool written = Usable(link, now) && Send(link, frame);
            if (written && IsParameter(frame)) { _paramActivity = now; }
            if (frame.IsHeartbeat) { GreetSilentLinks(frame, written ? link : null, now); }
        }

        private bool Send(PhysicalLink link, MavlinkFrame frame)
        {
            try
            {
                link.Send(frame.Raw);
                return true;
            }
            catch (Exception ex)
            {
                link.Dispose();
                EmitLog(link.Config.Id + " send failed; frame not retried: " + ex.Message);
                return false;
            }
        }

        // A peer can wait for a first packet, and only a write shows that a TCP peer is gone. A link without an aircraft
        // gets this heartbeat and nothing else, so no command can arrive on two links.
        private void GreetSilentLinks(MavlinkFrame heartbeat, PhysicalLink written, double now)
        {
            byte[] greeting = heartbeat.AsOtherStation();
            foreach (var link in _links.Where(l => l != written && l.CanGreet && AircraftRank(l, now) == 0)) { link.Greet(greeting); }
        }

        private string SelectOutboundLink()
        {
            if (ManualOverride != LinkType.None)
            {
                return ManualOverride;
            }
            if (ActiveLink != LinkType.None)
            {
                return ActiveLink;
            }
            var initial = _links.Where(l => l.Config.Enabled && l.CanAnnounce)
                .OrderByDescending(l => l.Config.Id == _cfg.PreferredLink)
                .ThenByDescending(l => l.Config.Priority)
                .ThenBy(l => l.Config.Id, StringComparer.Ordinal).FirstOrDefault();
            if (initial != null)
            {
                SetActiveLink(initial.Config.Id, "initial GCS announcement");
            }
            return ActiveLink;
        }

        private bool Usable(PhysicalLink link, double now) => link != null && link.Config.Enabled &&
            link.Stats.IsOpen && (now - link.LastPacket) < _cfg.PacketTimeoutSec;

        // 2: the link has the selected aircraft. 1: it has only a different aircraft, or it lost the selected one a short time
        // ago. 0: it has no aircraft.
        // If the selected system was never an aircraft, for example a different station, each aircraft counts as selected.
        private int AircraftRank(PhysicalLink link, double now)
        {
            if (!Usable(link, now)) { return 0; }
            var systems = link.Aircraft.Where(a => now - a.Value <= AircraftLostSec).Select(a => a.Key).ToList();
            if (systems.Count > 0 && (systems.Contains(_selected) || !_autopilots.Any(sender => sender >> 8 == _selected)))
            { return 2; }
            bool recent = link.Aircraft.TryGetValue(_selected, out double last) && now - last <= OtherAircraftSeconds;
            return systems.Count > 0 || recent ? 1 : 0;
        }

        // The rule "this link has the aircraft" for the health and the notices.
        private bool HasAircraft(PhysicalLink link, double now) => AircraftRank(link, now) == 2;

        private void Tick(double now)
        {
            foreach (var link in _links)
            {
                var s = link.Stats;
                double rate = (s.BytesReceived - link.PreviousBytes) / Math.Max(.001, (now - _lastTick));
                s.DataRateBps = s.DataRateBps * .6 + rate * .4;
                link.PreviousBytes = s.BytesReceived;
                s.IsConnected = Usable(link, now);
                s.IsHeard = HasAircraft(link, now);
                ClassifyHealth(s, now - link.LastPacket, now - link.LastHeartbeat);
                bool healthy = s.IsConnected && s.Health <= LinkHealth.Fair;
                if (!healthy)
                {
                    link.HealthySince = RouterClock.Unset;
                }
                else if (link.HealthySince == RouterClock.Unset)
                {
                    link.HealthySince = now;
                }
            }
            _lastTick = now;
            SelectLink(now);
            EnqueueNotification(() => StatsUpdated?.Invoke(this, EventArgs.Empty));
        }

        private void SelectLink(double now)
        {
            if (ManualOverride != LinkType.None || !_cfg.AutoFailoverEnabled)
            {
                return;
            }
            var ranked = _links.Where(l => Usable(l, now)).OrderByDescending(l => AircraftRank(l, now))
                .ThenBy(l => l.Stats.Health == LinkHealth.Critical)
                .ThenByDescending(l => l.Config.Id == _cfg.PreferredLink)
                .ThenByDescending(l => l.Config.Priority).ThenBy(l => l.Config.Id, StringComparer.Ordinal).ToList();
            var best = ranked.FirstOrDefault();
            var current = _links.FirstOrDefault(l => l.Config.Id == ActiveLink);
            if (best == null && current != null && current.CanAnnounce)
            {
                return;
            }
            if (!Usable(current, now))
            {
                SetActiveLink(best?.Config.Id ?? LinkType.None, "active link unavailable");
                return;
            }
            if (AircraftRank(best, now) > AircraftRank(current, now))
            {
                // The return needs the complete healthy time, also if no tick saw the loss.
                current.HealthySince = RouterClock.Unset;
                SetActiveLink(best.Config.Id, "active link lost the aircraft");
                return;
            }
            if (best == null || best == current || !_cfg.AutoReconnectPreferred)
            {
                return;
            }
            if ((now - _lastSwitch) < _cfg.FailoverCooldownSec)
            {
                return;
            }
            if (best.HealthySince != RouterClock.Unset &&
                (now - best.HealthySince) >= _cfg.PreferredLinkReconnectDelaySec)
            {
                SetActiveLink(best.Config.Id, "preferred priority link recovered");
            }
        }
    }
}
