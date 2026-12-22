// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors

using System;
using System.Collections.Generic;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Threading;

namespace NOMAD.MissionPlanner
{
    public partial class GroundLinkRouter : IDisposable
    {
        private readonly RouterConfig _cfg;
        private readonly List<PhysicalLink> _links;
        private readonly List<LocalConsumer> _consumers;
        private readonly object _gate = new object();
        private readonly Queue<Action> _notifications = new Queue<Action>();
        private readonly Queue<FailoverEventArgs> _failovers = new Queue<FailoverEventArgs>();
        private Thread _worker;
        private CancellationTokenSource _stop;
        private volatile bool _running;
        private readonly RouterClock _clock;
        private double _lastTick, _lastSwitch = RouterClock.Unset;
        public string ActiveLink { get; private set; } = LinkType.None;
        public string ManualOverride { get; private set; } = LinkType.None;
        // Gives the system ID that is selected in Mission Planner, 0 for none. The router thread calls it, so it must not wait.
        internal Func<int> SelectedAircraft = () => 0;
        private int _selected;
        public bool IsRunning => _running;
        public RouterConfig Config => _cfg;
        public IPEndPoint LocalEndpoint => new IPEndPoint(IPAddress.Loopback, _consumers[0].Config.RouterPort);
        public IReadOnlyList<LinkSourceStats> Links
        { get { lock (_gate) { return _links.Select(l => CopyStats(l.Stats)).ToList(); } } }
        public IReadOnlyCollection<FailoverEventArgs> FailoverLog
        { get { lock (_gate) { return _failovers.ToArray(); } } }
        public event EventHandler<string> ActiveLinkChanged;
        public event EventHandler<FailoverEventArgs> FailoverOccurred;
        public event EventHandler StatsUpdated;
        // The operator selected a different aircraft. The next StatsUpdated has the state for it.
        internal event EventHandler AircraftChanged;
        public event EventHandler<string> LogMessage;

        public GroundLinkRouter(RouterConfig config) : this(config, new RouterClock()) { }

        internal GroundLinkRouter(RouterConfig config, RouterClock clock)
        {
            _clock = clock;
            _cfg = config ?? throw new ArgumentNullException(nameof(config));
            var links = config.Links;
            var consumers = config.Consumers;
            Validate(config, links, consumers);
            var localPorts = new HashSet<int>(links.Where(l => l.Enabled && l.Transport == "UDP")
                .Select(l => l.Port).Concat(consumers.Select(c => c.RouterPort))
                .Concat(consumers.Where(c => c.ClientPort != 0).Select(c => c.ClientPort)));
            _links = links.Select(l => new PhysicalLink(l.Snapshot(), localPorts)).ToList();
            _consumers = consumers.Select(c => new LocalConsumer(c.Snapshot(), _clock)).ToList();
        }

        private static LinkSourceStats CopyStats(LinkSourceStats stats) => stats.Snapshot();

        public void Start()
        {
            lock (_gate)
            {
                if (_running)
                {
                    return;
                }
                try
                {
                    _notifications.Clear();
                    ResetCounters();
                    _selected = 0; _autopilots.Clear(); _lastGreeting = RouterClock.Unset;
                    foreach (var link in _links) { link.WasHeard = false; }
                    foreach (var consumer in _consumers)
                    {
                        consumer.Open();
                    }
                    foreach (var link in _links.Where(l => l.Config.Enabled))
                    {
                        TryOpen(link, _clock.Seconds());
                    }
                    ActiveLink = string.IsNullOrEmpty(_cfg.PreferredLink)
                        ? _links.Where(l => l.Config.Enabled).OrderByDescending(l => l.Config.Priority)
                            .ThenBy(l => l.Config.Id, StringComparer.Ordinal).First().Config.Id
                        : _cfg.PreferredLink;
                    ManualOverride = LinkType.None;
                    _lastTick = _clock.Seconds();
                    _lastSwitch = RouterClock.Unset;
                    _running = true;
                    _stop = new CancellationTokenSource();
                    var token = _stop.Token;
                    _worker = new Thread(() => Run(token)) { IsBackground = true, Name = "NOMAD MAVLink router" };
                    _worker.Start();
                }
                catch
                {
                    CloseSockets(); throw;
                }
            }
        }

        public void Stop()
        {
            Thread worker;
            CancellationTokenSource stop;
            lock (_gate)
            {
                _running = false;
                worker = _worker;
                stop = _stop;
                _worker = null;
                _stop = null;
                stop?.Cancel();
                CloseSockets();
            }
            if (worker != null && worker != Thread.CurrentThread)
            {
                worker.Join();
            }
            stop?.Dispose();
        }
        public void Dispose() => Stop();
        private void CloseSockets()
        {
            foreach (var link in _links)
            {
                link.Dispose();
            }
            foreach (var consumer in _consumers)
            {
                consumer.Dispose();
            }
        }

        private void Run(CancellationToken stop)
        {
            while (!stop.IsCancellationRequested)
            {
                try
                {
                    lock (_gate)
                    {
                        if (!stop.IsCancellationRequested)
                        {
                            Poll();
                        }
                    }
                    PublishNotifications(stop);
                }
                catch (Exception ex)
                {
                    EmitLog("Router worker: " + ex.Message);
                }
                Thread.Sleep(2);
            }
        }

        private void EnqueueNotification(Action notification)
        {
            if (_notifications.Count >= 128)
            {
                _notifications.Dequeue();
            }
            _notifications.Enqueue(notification);
        }

        private void PublishNotifications(CancellationToken stop)
        {
            Action[] notifications;
            lock (_gate)
            {
                notifications = _notifications.ToArray();
                _notifications.Clear();
            }
            foreach (var notification in notifications)
            {
                if (stop.IsCancellationRequested)
                {
                    return;
                }
                try { notification(); }
                catch (Exception ex) { EmitLog("Status subscriber: " + ex.Message); }
            }
        }

        private void Poll()
        {
            var now = _clock.Seconds();
            FollowSelection(now);
            foreach (var link in _links.Where(l => l.Config.Enabled))
            {
                try
                {
                    if (!link.Stats.IsOpen && !link.Opening &&
                        (now - link.LastAttempt) >= link.Config.ReconnectSeconds) { TryOpen(link, now); }
                    link.Poll((bytes, count) => ProcessIncoming(link, bytes, count), now, _cfg.PacketTimeoutSec);
                    if (link.OpenBecameLate(now))
                    { EmitLog($"{link.Config.Id}: {link.Config.Device} still opens. The driver does not answer."); }
                }
                catch (Exception ex)
                {
                    link.Dispose(); EmitLog(link.Config.Id + ": " + ex.Message);
                }
            }
            if ((now - _lastTick) * 1000 >= _cfg.StatsTickMs)
            {
                Tick(now);
            }
            foreach (var consumer in _consumers)
            {
                try { consumer.Poll(frame => ForwardOutbound(consumer.Config, frame)); }
                catch (Exception ex)
                {
                    EmitLog(consumer.Config.Id + ": " + ex.Message);
                }
            }
        }

        // Without a selection, for example during a new connection of Mission Planner, the last aircraft stays selected.
        private void FollowSelection(double now)
        {
            int selected = SelectedAircraft();
            if (selected == 0 || selected == _selected) { return; }
            if (_selected != 0) { EnqueueNotification(() => AircraftChanged?.Invoke(this, EventArgs.Empty)); }
            _selected = selected;
            Tick(now);
        }

        private void TryOpen(PhysicalLink link, double now)
        {
            try { link.Open(now); }
            catch (Exception ex)
            {
                link.Dispose(); EmitLog(link.Config.Id + " open: " + ex.Message);
            }
        }

        public bool SetManualOverride(string target)
        {
            return TrySetManualOverride(target, out _, out _);
        }

        public bool TrySetManualOverride(string target, out string errorCode, out string error)
        {
            lock (_gate)
            {
                errorCode = null;
                error = null;
                if (!_running)
                {
                    errorCode = "router_stopped";
                    error = "The router is not running.";
                    return false;
                }
                if (target == null)
                {
                    errorCode = "invalid_link";
                    error = "A link ID is required.";
                    EmitLog("Override rejected: missing link ID");
                    return false;
                }
                var link = _links.FirstOrDefault(l => l.Config.Id == target);
                if (target != LinkType.None && link == null)
                {
                    errorCode = "unknown_link";
                    error = "The requested link ID is not configured.";
                    EmitLog("Override rejected: unknown link");
                    return false;
                }
                if (target != LinkType.None && !link.Config.Enabled)
                {
                    errorCode = "link_disabled";
                    error = "The requested link is disabled.";
                    EmitLog("Override rejected: disabled link");
                    return false;
                }
                ManualOverride = target;
                if (target != LinkType.None)
                {
                    SetActiveLink(target, "manual override");
                }
                else
                {
                    SelectLink(_clock.Seconds());
                }
                return true;
            }
        }

        private void SetActiveLink(string id, string reason)
        {
            if (id == ActiveLink)
            {
                return;
            }
            var change = new FailoverEventArgs { FromLink = ActiveLink, ToLink = id,
                Reason = reason, Timestamp = _clock.UtcNow() };
            ActiveLink = id;
            _lastSwitch = _clock.Seconds();
            _failovers.Enqueue(change);
            while (_failovers.Count > 50)
            {
                _failovers.Dequeue();
            }
            EnqueueNotification(() => FailoverOccurred?.Invoke(this, change));
            EnqueueNotification(() => ActiveLinkChanged?.Invoke(this, id));
        }

        public void ResetCounters()
        {
            lock (_gate)
            {
                foreach (var link in _links)
                {
                    var s = link.Stats;
                    s.FramesReceived = s.FramesForwarded = s.FramesDuplicate = s.FrameErrors = 0;
                    s.HeartbeatCount = 0;
                    s.BytesReceived = s.BytesSentOutbound = link.PreviousBytes = link.Seen = link.Lost = 0;
                    s.PacketLossPercent = s.DataRateBps = 0;
                    link.Sequences.Clear();
                }
                _forwarded.Clear(); _paramLink = null; _paramActivity = RouterClock.Unset;
            }
        }
        public string GetStatusSummary() => "Active: " + ActiveLink + " | " +
            string.Join(" | ", Links.Select(s => s.Name + ": " + s.Health));
        private void EmitLog(string message) { try { LogMessage?.Invoke(this, message); } catch { } }
    }
}
