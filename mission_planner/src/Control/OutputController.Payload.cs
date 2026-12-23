// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using System.Linq;
using System.Threading.Tasks;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    internal static partial class OutputController
    {
        internal sealed class NativeRequestBusyException : InvalidOperationException
        {
            internal NativeRequestBusyException() : base("Mission Planner is busy with a native request.") { }
        }
        // The aircraft or the input changed before the write.
        internal sealed class CommandNotSentException : InvalidOperationException
        {
            internal CommandNotSentException() : base("Aircraft or input changed; no new command was sent.") { }
        }
        internal sealed class ParameterNotSentException : InvalidOperationException
        {
            internal readonly bool Busy;
            internal ParameterNotSentException(bool busy) : base(busy ?
                "Mission Planner is busy with a different request. No parameter was sent."
                : "The aircraft, its armed state or the input changed. No parameter was sent.") { Busy = busy; }
        }
        // One native attempt: a normal ACK comes in this time. A request without an ACK keeps the link for 8 s or more.
        // A test can use a longer time to make its changes on a slow PC.
        internal static int TerminationWaitMs = 2000;
        // From here to EndTermination, no other NOMAD request takes the link. True: a NOMAD request uses the link now.
        internal static bool BeginTermination() { lock (Gate) { _terminations++; return _payloadBusy; } }
        // False: the NOMAD request still uses the link after the limit.
        internal static async Task<bool> WaitForRequestAsync()
        {
            var clock = Stopwatch.StartNew();
            while (true)
            {
                lock (Gate) { if (!_payloadBusy) { return true; } }
                if (clock.ElapsedMilliseconds >= TerminationWaitMs) { return false; }
                await Task.Delay(20).ConfigureAwait(false);
            }
        }
        internal static void EndTermination() { lock (Gate) { _terminations--; } }
        // One permanent reader for all links. A subscription with SubscribeToPacketType does not last: Mission Planner removes
        // the oldest one of the same packet type and aircraft at the end of each command with an ACK.
        static OutputController()
        {
            LinkPackets.Received += OnPacketReceived;
            LinkPackets.Sent += OnPacketSent;
        }
        static partial void WatchLink() => LinkPackets.Watch(_connection);
        private static void OnPacketReceived(MAVLinkInterface link, MAVLink.MAVLinkMessage packet)
        {
            if (packet.msgid != (uint)MAVLink.MAVLINK_MSG_ID.COMMAND_ACK) { return; }
            var ack = packet.ToStructure<MAVLink.mavlink_command_ack_t>();
            // The answer to a different ground station. 0: the aircraft does not say to whom it answers.
            bool own = (ack.target_system == 0 || ack.target_system == MAVLinkInterface.gcssysid) &&
                (ack.target_component == 0 || ack.target_component == (byte)MAVLink.MAV_COMPONENT.MAV_COMP_ID_MISSIONPLANNER);
            if (!own || ack.result == (byte)MAVLink.MAV_RESULT.IN_PROGRESS) { return; }
            Answer(new OutputCommand { Stream = link.BaseStream, System = packet.sysid, Component = packet.compid,
                Type = (MAVLink.MAV_CMD)ack.command }, ack.result == (byte)MAVLink.MAV_RESULT.ACCEPTED);
        }
        // Write adds its own frame. This adds the gimbal commands and those of Mission Planner itself, with each repeat.
        [ThreadStatic] private static bool _writesPayload;
        private static void OnPacketSent(MAVLinkInterface link, MAVLink.MAVLinkMessage packet)
        {
            // A sender of a different packet can hold a lock that comes after Gate, so that packet must not take Gate.
            if (_writesPayload || packet.msgid != (uint)MAVLink.MAVLINK_MSG_ID.COMMAND_LONG) { return; }
            var sent = packet.ToStructure<MAVLink.mavlink_command_long_t>();
            var type = (MAVLink.MAV_CMD)sent.command;
            if (type != MAVLink.MAV_CMD.DO_SET_SERVO && type != MAVLink.MAV_CMD.DO_SET_RELAY &&
                type != MAVLink.MAV_CMD.DO_REPEAT_SERVO && type != MAVLink.MAV_CMD.DO_REPEAT_RELAY) { return; }
            lock (Gate)
            {
                EndWrite(BeginWrite(new OutputCommand { Stream = link.BaseStream, System = sent.target_system,
                    Component = sent.target_component, Type = type }));
            }
        }
        internal const int AnswerPollMs = 10;
        // The aircraft that Mission Planner selects, also when its link is closed.
        internal static (int System, int Component) SelectedAircraft
        { get { RefreshConnection(); lock (Gate) { return (_system, _component); } } }
        internal sealed class NativeTarget
        {
            internal MAVLinkInterface Connection;
            internal object Stream;
            internal byte System, Component;
            internal long Generation;
            internal NOMADConfig Profile;

            internal bool IsCurrent
            {
                get
                {
                    RefreshConnection();
                    lock (Gate)
                    {
                        return Generation == _generation && ReferenceEquals(Profile, _config) &&
                            Connection == _connection && Stream == _stream && _open && _writable;
                    }
                }
            }

            // A request holds the link, or a termination waits for it. A payload Safe does not hold the link.
            internal bool NativeRequestBusy
            {
                get { lock (Gate) { return LinkBusy || _terminations != 0; } }
            }
            private bool LinkBusy => _payloadBusy || Connection.giveComport;

            // Payload commands do not use doCommandAsync: without an answer it holds the link for 8 s, a Safe could not go
            // out in that time, and nobody could stop its repeats. NOMAD writes one whole frame and leaves giveComport alone.
            internal OutputCommand Open(MAVLink.MAV_CMD type, bool safe)
            {
                var command = new OutputCommand { Stream = Stream, System = System, Component = Component, Type = type, Safe = safe };
                lock (Gate) { RemoveOldWrites(); OpenCommands.Add(command); }
                return command;
            }
            internal static void Close(OutputCommand command) { lock (Gate) { OpenCommands.Remove(command); } }

            // False: allowed refused the write, or the aircraft changed. A stalled link holds this call, so never make it on
            // the user interface thread or under Gate. Mission Planner hides a closed link, so check IsCurrent after it.
            internal bool Write(OutputCommand command, Func<bool> allowed, float p1, float p2, float p3 = 0, float p4 = 0,
                byte confirmation = 0)
            {
                SentWrite write;
                lock (Gate)
                {
                    if (!IsCurrent || !allowed()) { return false; }
                    write = BeginWrite(command);
                }
                try
                {
                    _writesPayload = true;
                    Connection.sendPacket(new MAVLink.mavlink_command_long_t { target_system = System, target_component = Component,
                        command = (ushort)command.Type, confirmation = confirmation, param1 = p1, param2 = p2, param3 = p3,
                        param4 = p4 }, System, Component);
                }
                finally { _writesPayload = false; EndWrite(write); }
                return true;
            }

            // One activation: refused on a busy link, then written as doCommandAsync does it, 4 times at most, 2 s apart.
            // Null: the ACK can be that of a different command. stopped ends the repeats: nobody sends the command after that.
            // doCommandAsync stops at each ACK. A second repeat command can move the payload again, and a new position replaces
            // the one before. So these two stop 0.5 s after an ACK that is not certain. The others go out again.
            internal async Task<bool?> SendPayloadAsync(MAVLink.MAV_CMD type, float p1, float p2, float p3, float p4,
                Func<bool> current, Func<bool> stopped, bool continuous)
            {
                bool once = continuous || type == MAVLink.MAV_CMD.DO_REPEAT_SERVO || type == MAVLink.MAV_CMD.DO_REPEAT_RELAY;
                bool Free() => NativeRequestBusy ? throw new NativeRequestBusyException() : true;
                lock (Gate) { if (!IsCurrent || !current()) { throw new CommandNotSentException(); } Free(); }
                var command = Open(type, false);
                try
                {
                    for (byte repeat = 0; repeat < 4; repeat++)
                    {
                        byte confirmation = repeat;
                        bool written = await Task.Run(() => Write(command, () => confirmation == 0 ? current() && Free() :
                            !stopped(), p1, p2, p3, p4, confirmation)).ConfigureAwait(false);
                        if (!written && repeat == 0) { throw new CommandNotSentException(); }
                        while (written && Stopwatch.GetTimestamp() - command.WriteTime < AckWait)
                        {
                            lock (Gate)
                            {
                                if (command.Accepted.HasValue || command.InDoubt || (once && command.DoubtTime != 0 &&
                                    Stopwatch.GetTimestamp() - command.DoubtTime >= AckWait / 4)) { return command.Accepted; }
                            }
                            if (stopped() || !IsCurrent) { written = false; break; }
                            await Task.Delay(AnswerPollMs).ConfigureAwait(false);
                        }
                        if (!written) { throw new InvalidOperationException("The aircraft or link changed before the answer."); }
                    }
                }
                finally { Close(command); }
                throw new TimeoutException("Timeout on read: the aircraft did not answer.");
            }

            // The turn of this Safe. Its first write goes at once. After that, one of the open Safes goes each second, or 4
            // each second at most. The oldest Safe gets two of three turns: with equal turns and a lost frame, nobody could
            // know which Safe an ACK accepts and which one it rejects.
            internal bool SafeIsNext(OutputCommand safe)
            {
                lock (Gate)
                {
                    if (safe.WriteTime == 0) { return true; }
                    var open = OpenCommands.Where(command => command.Safe && command.SameAck(safe)).ToList();
                    var next = open.Count == 1 || _safeWrites % 3 != 0 ? open[0] :
                        open.Skip(1).OrderBy(command => command.WriteTime).First();
                    return next == safe && Stopwatch.GetTimestamp() - open.Max(command => command.WriteTime) >=
                        Stopwatch.Frequency / Math.Min(4, open.Count);
                }
            }

            // first: a termination request. Only a request that already uses the link can stop it.
            internal async Task<bool> SendAsync(MAVLink.MAV_CMD command, float p1, float p2,
                float p3 = 0, float p4 = 0, Func<bool> current = null, bool first = false)
            {
                long request;
                lock (Gate)
                {
                    if (!IsCurrent || current?.Invoke() == false)
                    {
                        throw new CommandNotSentException();
                    }
                    if (first ? LinkBusy : NativeRequestBusy) { throw new NativeRequestBusyException(); }
                    request = BeginRequest(Connection);
                }
                try
                {
                    return await Task.Run(async () =>
                    {
                        lock (Gate)
                        {
                            if (!IsCurrent || current?.Invoke() == false)
                            { throw new CommandNotSentException(); }
                            if (Connection.giveComport || (!first && _terminations != 0)) { throw new NativeRequestBusyException(); }
                        }
                        return await ReleaseOnFaultAsync(Connection, () => Connection.doCommandAsync(System, Component, command,
                            p1, p2, p3, p4, 0, 0, 0, true)).ConfigureAwait(false);
                    }).ConfigureAwait(false);
                }
                finally { EndRequest(request); }
            }

            internal async Task<float> ReadParameterAsync(string name)
            {
                long request;
                lock (Gate)
                {
                    if (!IsCurrent) { throw new InvalidOperationException("Aircraft changed; no parameter request was sent."); }
                    if (NativeRequestBusy) { throw new NativeRequestBusyException(); }
                    request = BeginRequest(Connection);
                }
                try
                {
                    return await Task.Run(async () =>
                    {
                        lock (Gate)
                        {
                            if (!IsCurrent)
                            { throw new InvalidOperationException("Aircraft changed; no parameter request was sent."); }
                            if (Connection.giveComport || _terminations != 0) { throw new NativeRequestBusyException(); }
                        }
                        return await ReleaseOnFaultAsync(Connection, () => Connection.GetParamAsync(System, Component, name))
                            .ConfigureAwait(false);
                    }).ConfigureAwait(false);
                }
                finally { EndRequest(request); }
            }

            internal async Task<bool> WriteParameterAsync(string name, float value, Func<bool> current)
            {
                long request;
                lock (Gate)
                {
                    if (!IsCurrent || current?.Invoke() != true || float.IsNaN(value) || float.IsInfinity(value))
                    { throw new ParameterNotSentException(false); }
                    if (NativeRequestBusy) { throw new ParameterNotSentException(true); }
                    request = BeginRequest(Connection);
                }
                try
                {
                    return await Task.Run(async () =>
                    {
                        lock (Gate)
                        {
                            if (!IsCurrent || current?.Invoke() != true) { throw new ParameterNotSentException(false); }
                            if (Connection.giveComport || _terminations != 0) { throw new ParameterNotSentException(true); }
                        }
                        // This helper clears giveComport also after a fault.
                        return await Connection.setParamAsync(System, Component, name, value, true).ConfigureAwait(false);
                    }).ConfigureAwait(false);
                }
                finally { EndRequest(request); }
            }
        }

        internal static NativeTarget CaptureTarget(NOMADConfig config)
        {
            RefreshConnection();
            lock (Gate)
            {
                if (!ReferenceEquals(config, _config) || _config == null || !_open || !_writable ||
                    _system < 1 || _system > 255 || _component < 1 || _component > 255)
                { return null; }
                return new NativeTarget { Connection = _connection, Stream = _stream,
                    System = (byte)_system, Component = (byte)_component, Generation = _generation, Profile = config };
            }
        }
    }
}
