// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors

using System;
using System.IO.Ports;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Threading;
using System.Threading.Tasks;

namespace NOMAD.MissionPlanner
{
    // Owned by the router worker. Reconnect never waits for a TCP connection or a serial port.
    internal sealed class PhysicalLink : IDisposable
    {
        internal readonly LinkConfig Config;
        internal readonly LinkSourceStats Stats;
        internal MavlinkFrameParser Parser = new MavlinkFrameParser();
        internal readonly System.Collections.Generic.Dictionary<int, byte> Sequences =
            new System.Collections.Generic.Dictionary<int, byte>();
        internal long PreviousBytes;
        // The loss is for this time only, so that the health shows the link as it is now and not the average of the flight.
        private const double LossSeconds = 15;
        // One entry for each second: its start, the frames that came and the frames that did not.
        private readonly System.Collections.Generic.List<(double At, int Seen, int Lost)> _loss =
            new System.Collections.Generic.List<(double At, int Seen, int Lost)>();
        internal double HealthySince = RouterClock.Unset, LastAttempt = RouterClock.Unset;
        internal double LastPacket = RouterClock.Unset, LastHeartbeat = RouterClock.Unset;
        // For each aircraft (system ID): the time of the last frame of its autopilot on this link.
        internal readonly System.Collections.Generic.Dictionary<int, double> Aircraft =
            new System.Collections.Generic.Dictionary<int, double>();
        private UdpClient _udp;
        private TcpClient _tcp;
        private Task _connecting;
        private Task<IPAddress[]> _resolving;
        private readonly System.Collections.Generic.HashSet<int> _localPorts;
        private SerialPort _serial;
        private Task _portOpening;
        private bool _lateOpenReported;
        // A field, so that a test can have a slow port.
        internal Action<SerialPort> OpenPort = port => port.Open();
        // A field, so that a test can have a slow link.
        internal Action<byte[]> Write;
        private Task _greeting;
        private IPEndPoint _remote;
        private IPEndPoint _parserPeer;
        private readonly byte[] _buffer = new byte[8192];

        internal PhysicalLink(LinkConfig config, System.Collections.Generic.HashSet<int> localPorts)
        {
            Config = config;
            _localPorts = localPorts;
            Write = WriteTransport;
            Stats = new LinkSourceStats { Type = config.Id, Name = config.Name ?? config.Id,
                Transport = config.Transport, Enabled = config.Enabled,
                Endpoint = config.Transport == "COM" ? config.Device : config.Transport + ":" + config.Port };
        }

        internal void CountFrame(int lost, double now)
        {
            int last = _loss.Count - 1;
            if (last < 0 || now - _loss[last].At >= 1) { _loss.Add((now, 1, lost)); return; }
            _loss[last] = (_loss[last].At, _loss[last].Seen + 1, _loss[last].Lost + lost);
        }

        internal double LossPercent(double now)
        {
            _loss.RemoveAll(second => now - second.At >= LossSeconds);
            double lost = _loss.Sum(second => second.Lost);
            return lost == 0 ? 0 : lost * 100 / (lost + _loss.Sum(second => second.Seen));
        }

        internal void ClearLoss() { _loss.Clear(); }

        internal void Open(double now)
        {
            LastAttempt = now;
            Dispose();
            Parser = new MavlinkFrameParser();
            Sequences.Clear();
            if (Config.Transport == "UDP")
            {
                _udp = OpenUdp(IPAddress.Parse(Config.BindAddress), Config.Port);
                if (!string.IsNullOrEmpty(Config.RemoteHost))
                {
                    if (IPAddress.TryParse(Config.RemoteHost, out var address))
                    {
                        SetRemote(address);
                    }
                    else
                    {
                        _resolving = Dns.GetHostAddressesAsync(Config.RemoteHost);
                    }
                }
                Stats.IsOpen = _resolving == null;
            }
            else if (Config.Transport == "TCP")
            {
                _tcp = new TcpClient { NoDelay = true };
                _connecting = _tcp.ConnectAsync(Config.RemoteHost, Config.Port);
            }
            else
            {
                _serial = new SerialPort(Config.Device, Config.BaudRate) { ReadTimeout = 20, WriteTimeout = 100 };
                // A driver can take many seconds, and the user interface reads the status with the router lock.
                var port = _serial;
                _lateOpenReported = false;
                _portOpening = Task.Factory.StartNew(() => OpenPort(port), CancellationToken.None,
                    TaskCreationOptions.LongRunning, TaskScheduler.Default);
            }
        }

        internal static UdpClient OpenUdp(IPAddress address, int port)
        {
            var socket = new UdpClient();
            try
            {
                socket.ExclusiveAddressUse = true;
                socket.Client.Bind(new IPEndPoint(address, port));
                socket.Client.ReceiveBufferSize = 1024 * 1024;
                socket.Client.SendTimeout = 100;
                if (Environment.OSVersion.Platform == PlatformID.Win32NT)
                {
                    socket.Client.IOControl(-1744830452, new byte[4], null);
                }
                return socket;
            }
            catch
            {
                socket.Close(); throw;
            }
        }

        internal void Poll(Action<byte[], int> receive, double now, double packetTimeout = 3)
        {
            // The error of a greeting closes the link, as the error of each other write.
            if (_greeting?.IsFaulted == true) { _greeting.GetAwaiter().GetResult(); }
            if (!ResolveRemote(now))
            {
                return;
            }
            if (_connecting != null)
            {
                if (!_connecting.IsCompleted && (now - LastAttempt) < 2)
                {
                    return;
                }
                if (!_connecting.IsCompleted)
                {
                    throw new TimeoutException("TCP connect timeout");
                }
                _connecting.GetAwaiter().GetResult();
                _connecting = null;
                _tcp.SendTimeout = 100;
                Stats.IsOpen = true;
            }
            if (_portOpening != null)
            {
                if (!_portOpening.IsCompleted)
                {
                    return;
                }
                _portOpening.GetAwaiter().GetResult();
                _portOpening = null;
                Stats.IsOpen = true;
            }
            for (int i = 0; i < 64 && Stats.IsOpen; i++)
            {
                if (_udp != null)
                {
                    if (_udp.Available == 0)
                    {
                        return;
                    }
                    IPEndPoint sender = null;
                    var bytes = _udp.Receive(ref sender);
                    if (_remote != null && !_remote.Equals(sender))
                    {
                        continue;
                    }
                    if (_remote == null && Stats.LastRemote != null && !Stats.LastRemote.Equals(sender) &&
                        now - LastPacket < packetTimeout) { continue; }
                    if (_parserPeer == null || !_parserPeer.Equals(sender))
                    {
                        Parser = new MavlinkFrameParser();
                        _parserPeer = sender;
                    }
                    long frames = Parser.FramesEmitted;
                    receive(bytes, bytes.Length);
                    if (Parser.FramesEmitted > frames) { Stats.LastRemote = sender; }
                }
                else
                {
                    int available = _tcp != null ? _tcp.Available : _serial.BytesToRead;
                    if (available == 0)
                    {
                        // Data can arrive after the earlier snapshot; readability alone does not mean EOF.
                        if (_tcp != null && _tcp.Client.Poll(0, SelectMode.SelectRead) && _tcp.Available == 0)
                        {
                            throw new System.IO.IOException("TCP peer closed");
                        }
                        return;
                    }
                    int count = Math.Min(available, _buffer.Length);
                    int read = _tcp != null ? _tcp.GetStream().Read(_buffer, 0, count) : _serial.Read(_buffer, 0, count);
                    receive(_buffer, read);
                }
            }
        }

        private bool ResolveRemote(double now)
        {
            if (_resolving == null)
            {
                return true;
            }
            if (!_resolving.IsCompleted)
            {
                if ((now - LastAttempt) >= 2)
                {
                    throw new TimeoutException("UDP peer lookup timeout");
                }
                return false;
            }
            var address = _resolving.GetAwaiter().GetResult()
                .FirstOrDefault(ip => ip.AddressFamily == AddressFamily.InterNetwork);
            if (address == null)
            {
                throw new ArgumentException("UDP peer must resolve to IPv4");
            }
            SetRemote(address);
            _resolving = null;
            Stats.IsOpen = true;
            return true;
        }

        private void SetRemote(IPAddress address)
        {
            LocalAddressGuard.ValidateRemote(address, Config.RemotePort, _localPorts);
            _remote = new IPEndPoint(address, Config.RemotePort);
        }

        internal void Send(byte[] bytes)
        {
            if (!Stats.IsOpen || (_udp != null && (_remote ?? Stats.LastRemote) == null))
            {
                return;
            }
            if (_greeting?.IsCompleted == false && !((IAsyncResult)_greeting).AsyncWaitHandle.WaitOne(100))
            {
                throw new TimeoutException("the write before this one did not end");
            }
            Write(bytes);
            Stats.BytesSentOutbound += bytes.Length;
        }

        // A silent port can block a write. This write has its own thread, so that no command waits for it.
        internal void Greet(byte[] bytes)
        {
            if (_greeting?.IsCompleted == false) { return; }
            _greeting = Task.Factory.StartNew(() => Write(bytes), CancellationToken.None,
                TaskCreationOptions.LongRunning, TaskScheduler.Default);
            Stats.BytesSentOutbound += bytes.Length;
        }

        private void WriteTransport(byte[] bytes)
        {
            if (_udp != null)
            {
                _udp.Send(bytes, bytes.Length, _remote ?? Stats.LastRemote);
            }
            else if (_tcp != null)
            {
                _tcp.GetStream().Write(bytes, 0, bytes.Length);
            }
            else
            {
                _serial.Write(bytes, 0, bytes.Length);
            }
        }

        // Without a fixed remote address, the peer of a UDP link speaks first.
        internal bool CanGreet => Stats.IsOpen && (Config.Transport != "UDP" || _remote != null);
        internal bool CanAnnounce => CanGreet && LastPacket == RouterClock.Unset;

        internal bool Opening => _connecting != null || _resolving != null || _portOpening != null;

        // True one time for each open of a serial port that takes 10 s. Nothing can stop that open.
        internal bool OpenBecameLate(double now)
        {
            if (_portOpening == null || _lateOpenReported || now - LastAttempt < 10) { return false; }
            _lateOpenReported = true;
            return true;
        }

        public void Dispose()
        {
            _udp?.Close(); _tcp?.Close();
            var busy = _portOpening?.IsCompleted == false ? _portOpening : _greeting?.IsCompleted == false ? _greeting : null;
            if (busy != null)
            {
                // The port closes when its open or its write ends.
                var port = _serial;
                busy.ContinueWith(ended => { _ = ended.Exception; port?.Dispose(); }, TaskScheduler.Default);
            }
            else { _serial?.Dispose(); }
            _portOpening = null; _greeting = null;
            _udp = null; _tcp = null; _serial = null; _connecting = null; _resolving = null; _remote = null;
            Stats.IsOpen = false; Stats.IsConnected = false; Stats.Health = LinkHealth.Disconnected;
            Stats.LastRemote = null; Stats.LastPacketTime = DateTime.MinValue;
            _parserPeer = null;
            Stats.LastHeartbeatTime = DateTime.MinValue; HealthySince = RouterClock.Unset;
            LastPacket = LastHeartbeat = RouterClock.Unset;
            Aircraft.Clear();
        }
    }
}
