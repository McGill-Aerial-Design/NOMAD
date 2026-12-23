// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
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
        // One native attempt: a normal ACK comes in this time. A command without an ACK keeps the link for 8 s or more.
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
        internal static void EndTermination()
        { lock (Gate) { _terminations--; _terminationEnded = Stopwatch.GetTimestamp(); } }
        private static long _terminationEnded;
        internal static bool TerminationIn(int milliseconds)
        {
            lock (Gate)
            {
                return _terminations != 0 || (_terminationEnded != 0 &&
                    Stopwatch.GetTimestamp() - _terminationEnded < milliseconds * (Stopwatch.Frequency / 1000.0));
            }
        }
        internal static bool SafeUsesLink { get { lock (Gate) { return _safeUsesLink; } } }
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

            internal bool NativeRequestBusy
            {
                get { lock (Gate) { return LinkBusy || SafetyRequest; } }
            }
            // A Safe waits only for a request that uses the link now and for a termination request.
            internal bool SafeMustWait
            {
                get { lock (Gate) { return LinkBusy || _terminations != 0; } }
            }
            // A request uses the link now.
            internal bool LinkBusy
            {
                get { lock (Gate) { return _payloadBusy || Connection.giveComport; } }
            }

            // One direct write for a Safe on a busy link: one whole frame, no ACK, no retry, giveComport unchanged.
            // Mission Planner hides a closed link, so false means that the aircraft or link is not the same after the write.
            // This can wait for a stalled link. Never call it on the user interface thread or under Gate.
            internal bool WriteDirect(MAVLink.MAV_CMD command, float p1, float p2)
            {
                long start = Stopwatch.GetTimestamp();
                // The ACK can come before sendPacket returns, and a stalled write can end late.
                ExpectLateAck(Stream, command, p1, p2, start);
                try
                {
                    Connection.sendPacket(new MAVLink.mavlink_command_long_t { target_system = System,
                        target_component = Component, command = (ushort)command, param1 = p1, param2 = p2 }, System, Component);
                }
                finally { ExpectLateAck(Stream, command, p1, p2, start); }
                return IsCurrent;
            }

            // An ACK of an earlier command of this type can still come.
            internal bool LateAckPossible(MAVLink.MAV_CMD command) =>
                LateAckSince(Stream, command, Stopwatch.GetTimestamp() - AckWait);

            // Mission Planner received a heartbeat of this aircraft after this time.
            internal bool HeardSince(DateTime time) => Connection.MAVlist[System, Component]?
                .getPacketLast((uint)MAVLink.MAVLINK_MSG_ID.HEARTBEAT)?.rxtime > time;

            // first: a termination request. Only a request that already uses the link can stop it.
            internal async Task<bool> SendAsync(MAVLink.MAV_CMD command, float p1, float p2,
                float p3 = 0, float p4 = 0, Func<bool> current = null, bool first = false) =>
                (await RequestAsync(command, p1, p2, p3, p4, current, first, null).ConfigureAwait(false)).Accepted;

            // For payloads. Null: an ACK came, but it can be that of a different command. safeAfter: as in CommandAsync.
            internal async Task<bool?> SendPayloadAsync(MAVLink.MAV_CMD command, float p1, float p2,
                float p3 = 0, float p4 = 0, Func<bool> current = null, long? safeAfter = null)
            {
                var ack = await RequestAsync(command, p1, p2, p3, p4, current, safeAfter.HasValue, safeAfter).ConfigureAwait(false);
                return ack.Own ? ack.Accepted : (bool?)null;
            }

            private async Task<(bool Accepted, bool Own)> RequestAsync(MAVLink.MAV_CMD command, float p1, float p2,
                float p3, float p4, Func<bool> current, bool first, long? safeAfter)
            {
                bool safe = safeAfter.HasValue;
                long request;
                lock (Gate)
                {
                    if (!IsCurrent || current?.Invoke() == false)
                    {
                        throw new CommandNotSentException();
                    }
                    if (safe ? SafeMustWait : first ? LinkBusy : NativeRequestBusy) { throw new NativeRequestBusyException(); }
                    request = BeginRequest(Connection, safe);
                }
                try
                {
                    return await Task.Run(async () =>
                    {
                        lock (Gate)
                        {
                            if (!IsCurrent || current?.Invoke() == false)
                            { throw new CommandNotSentException(); }
                            if (Connection.giveComport || (!first && SafetyRequest)) { throw new NativeRequestBusyException(); }
                        }
                        return await CommandAsync(Connection, System, Component, command, p1, p2, p3, p4, true, safeAfter)
                            .ConfigureAwait(false);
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
                            if (Connection.giveComport || SafetyRequest) { throw new NativeRequestBusyException(); }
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
                            if (Connection.giveComport || SafetyRequest) { throw new ParameterNotSentException(true); }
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
