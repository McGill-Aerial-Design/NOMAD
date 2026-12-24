// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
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
            internal CommandNotSentException(string text = "Aircraft or input changed; no new command was sent.") : base(text) { }
        }
        internal sealed class ParameterNotSentException : InvalidOperationException
        {
            internal readonly bool Busy;
            internal ParameterNotSentException(bool busy) : base(busy ?
                "Mission Planner is busy with a different request. No parameter was sent."
                : "The aircraft, its armed state or the input changed. No parameter was sent.") { Busy = busy; }
        }
        // One permanent reader for all links (see LinkPackets).
        static OutputController()
        {
            LinkPackets.Received += OnPacketReceived;
            LinkPackets.Sent += OnPacketSent;
        }
        static partial void WatchLink() => LinkPackets.Watch(_connection);

        // The payload commands that wait for a report. The readers use the list without a lock.
        private static readonly object ChecksGate = new object();
        private static volatile OutputCheck[] _checks = new OutputCheck[0];
        private static void AddCheck(OutputCheck check) { lock (ChecksGate) { _checks = _checks.Append(check).ToArray(); } }
        private static void RemoveCheck(OutputCheck check)
        { lock (ChecksGate) { _checks = _checks.Where(item => item != check).ToArray(); } }

        private static void OnPacketReceived(MAVLinkInterface link, MAVLink.MAVLinkMessage packet)
        {
            var type = (MAVLink.MAVLINK_MSG_ID)packet.msgid;
            if (type != MAVLink.MAVLINK_MSG_ID.SERVO_OUTPUT_RAW && type != MAVLink.MAVLINK_MSG_ID.RELAY_STATUS &&
                type != MAVLink.MAVLINK_MSG_ID.TIMESYNC && type != MAVLink.MAVLINK_MSG_ID.COMMAND_ACK &&
                type != MAVLink.MAVLINK_MSG_ID.SYS_STATUS) { return; }
            foreach (var check in _checks)
            {
                if (check.Stream == link.BaseStream && check.System == packet.sysid && check.Component == packet.compid)
                { check.Read(packet); }
            }
        }

        // For each output, the last servo or relay command of this computer that is not a payload command: from the gimbal or
        // from Mission Planner itself. The payload is not at its own value after it.
        private static readonly Dictionary<(int System, int Component, bool Relay, int Channel), long> OtherWrites =
            new Dictionary<(int, int, bool, int), long>();
        [ThreadStatic] private static bool _writesPayload;
        private static void OnPacketSent(MAVLinkInterface link, MAVLink.MAVLinkMessage packet)
        {
            // The sender of a different packet can hold a lock. A termination holds the write lock. So check the type before the lock.
            if (_writesPayload || packet.msgid != (uint)MAVLink.MAVLINK_MSG_ID.COMMAND_LONG) { return; }
            var sent = packet.ToStructure<MAVLink.mavlink_command_long_t>();
            var type = (MAVLink.MAV_CMD)sent.command;
            bool relay = type == MAVLink.MAV_CMD.DO_SET_RELAY || type == MAVLink.MAV_CMD.DO_REPEAT_RELAY;
            if (!relay && type != MAVLink.MAV_CMD.DO_SET_SERVO && type != MAVLink.MAV_CMD.DO_REPEAT_SERVO) { return; }
            lock (OtherWrites)
            { OtherWrites[(sent.target_system, sent.target_component, relay, (int)sent.param1)] = Stopwatch.GetTimestamp(); }
        }
        internal static bool OtherWroteSince((int System, int Component) aircraft, bool relay, int channel, long time)
        {
            lock (OtherWrites)
            { return OtherWrites.TryGetValue((aircraft.System, aircraft.Component, relay, channel), out long last) && last > time; }
        }

        internal const int PollMs = 10;
        // NOMAD writes a command again after WriteMs, asks for the report AskMs after each write, and stops after LimitMs.
        // A test can use shorter times.
        internal static int WriteMs = 1000, AskMs = 300, LimitMs = 8000;
        internal const int SetWrites = 4;
        internal enum SetResult { Confirmed, NotConfirmed, Stopped }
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

            // As IsCurrent, but from the live link: no lock and no ConnectionChanged handlers. For use in the write lock.
            internal bool IsUnchanged
            {
                get
                {
                    try
                    {
                        var connection = CurrentConnection();
                        return Interlocked.Read(ref _generation) == Generation && connection == Connection &&
                            connection.BaseStream == Stream && connection.BaseStream.IsOpen &&
                            connection.sysidcurrent == System && connection.compidcurrent == Component &&
                            !connection.ReadOnly && !connection.logreadmode;
                    }
                    // Another thread can close the link in the middle of this.
                    catch (Exception) { return false; }
                }
            }

            // A request holds the link, or a termination goes first. A payload command does not hold the link.
            internal bool NativeRequestBusy
            {
                get { lock (Gate) { return _payloadBusy || Connection.giveComport || TerminationWaits; } }
            }

            // Payload commands do not use doCommandAsync: without an answer it holds the link for 8 s, a Safe could not go
            // out in that time, and nobody could stop its repeats. NOMAD writes whole frames and leaves giveComport alone.
            internal OutputCheck Check(MAVLink.MAV_CMD type, bool relay, int channel, int value, float p2, float p3 = 0, float p4 = 0) =>
                new OutputCheck { Stream = Stream, System = System, Component = Component, Type = type, Relay = relay,
                    Channel = channel, Value = value, P1 = channel, P2 = p2, P3 = p3, P4 = p4 };

            // Writes the frames in one piece. The checks run in the write lock of Mission Planner, so no frame goes out with old
            // checks after a wait for a stalled link, and the order of the writes is the order of the checks. allowed takes no
            // lock (see OutputController.Gate). False: nothing went out. A stalled link holds this call, so never make it on the
            // user interface thread or under Gate. Mission Planner hides a closed link.
            private bool Write(OutputCheck check, Func<bool> allowed, params object[] packets)
            {
                long binding = GimbalController.BindingRevision;
                lock (Connection.writelock)
                {
                    if (!IsUnchanged || TerminationWaits || allowed?.Invoke() == false) { return false; }
                    if (check != null) { check.Written = Stopwatch.GetTimestamp(); }
                    try
                    {
                        _writesPayload = true;
                        foreach (object packet in packets) { Connection.sendPacket(packet, System, Component); }
                    }
                    finally { _writesPayload = false; }
                }
                // A payload can share an output with the gimbal. This raises events, so not in the write lock.
                if (check?.Type == MAVLink.MAV_CMD.DO_SET_SERVO && check.TakeBack == null)
                { check.TakeBack = GimbalController.RecordServoWrite(Profile, binding, check.Channel, check.Value); }
                return true;
            }
            private void RequestReport(bool relay)
            {
                try { Write(null, null, OutputCheck.ReportRequests(System, Component, relay)); }
                catch (Exception error) { Log.Warn("Output report request failed: " + error.GetType().Name); }
            }

            // Writes the command one time and waits for an ACK, waitMs at most. False: nothing went out.
            // goesOn runs before each try and can take locks. allowed runs in the write lock.
            internal async Task<bool> WriteOnceAsync(OutputCheck check, Func<bool> goesOn, Func<bool> allowed, int waitMs)
            {
                AddCheck(check);
                try
                {
                    while (!await Task.Run(() => goesOn() && Write(check, allowed, check.Commands())).ConfigureAwait(false))
                    {
                        if (!goesOn()) { return false; }
                        await Task.Delay(PollMs).ConfigureAwait(false);
                    }
                    var clock = Stopwatch.StartNew();
                    while (!check.Accepted && !check.Refused && clock.ElapsedMilliseconds < waitMs && goesOn())
                    { await Task.Delay(PollMs).ConfigureAwait(false); }
                    return true;
                }
                finally { RemoveCheck(check); }
            }

            // Writes a servo or relay value again until a new report shows it. A second frame changes nothing. A Safe goes on until
            // the aircraft reports the output. Each other command goes out 4 times at most, but a pulse only one time: the report
            // then shows the output after the pulse. A position that went out before gets only the time request first.
            internal async Task<SetResult> SetAsync(OutputCheck check, bool safe, Func<bool> goesOn, Func<bool> allowed,
                Action<Exception> written = null)
            {
                var clock = Stopwatch.StartNew();
                long next = 0, ask = long.MaxValue, asked = long.MaxValue, first = 0, last = 0;
                int writes = 0, most = safe ? int.MaxValue : check.Once ? 1 : SetWrites, asks = 0;
                // Since when the aircraft tells that the output is different, or answers without this relay. An outage starts
                // this time again: a Safe must not end during it or at the first answer after it.
                long? problem = null;
                object time = null;
                AddCheck(check);
                try
                {
                    while (goesOn())
                    {
                        long now = clock.ElapsedMilliseconds;
                        bool answers = check.Answers(3 * WriteMs);
                        if (!answers) { asks = 0; }
                        if (!answers || (!check.Differs && !check.NotReported)) { problem = null; } else if (!problem.HasValue) { problem = now; }
                        if (writes != 0 && safe && OtherWroteSince((System, Component), check.Relay, check.Channel, check.Written))
                        {
                            // The other command can move the output after the Safe. So the Safe goes out again, 10 times each
                            // second at most, and only what the aircraft tells after that counts.
                            check.Restart(); time = null; ask = long.MaxValue; next = Math.Min(next, last + WriteMs / 10);
                        }
                        else if (check.Confirmed) { return SetResult.Confirmed; }
                        // Nothing more can come: after a pulse the output is not at Safe, or the aircraft accepted the command and
                        // does not report this relay. The second case is not sufficient for a hazardous payload.
                        else if ((writes != 0 && (safe ? now - problem >= LimitMs : now - first >= LimitMs)) || (check.Once && check.Differs) ||
                            (!safe && !check.Hazardous && check.NotReported && check.Accepted && now - asked >= WriteMs))
                        {
                            if (check.Refused) { check.TakeBack?.Invoke(); }
                            return SetResult.NotConfirmed;
                        }
                        if (now >= next)
                        {
                            bool again = writes < most && (writes != 0 || check.Written == 0), went = true;
                            Exception fault = null;
                            // The time request goes behind the command: its answer shows that the aircraft received the frames
                            // before it.
                            time = time ?? check.TimeRequest();
                            try
                            {
                                went = await Task.Run(() => again ? Write(check, allowed, check.Commands().Append(time).ToArray()) :
                                    Write(null, allowed, time)).ConfigureAwait(false);
                            }
                            // An automatic Safe has no operator who sends it again.
                            catch (Exception error) when (safe) { fault = error; }
                            if (went)
                            {
                                time = null; last = clock.ElapsedMilliseconds; next = last + WriteMs;
                                ask = Math.Min(ask, last + AskMs + check.PulseMs);
                                if (writes++ == 0) { first = last; }
                                written?.Invoke(fault);
                            }
                        }
                        else if (now >= ask)
                        {
                            ask = long.MaxValue;
                            // The check of the termination also uses REQUEST_MESSAGE, and a refusal does not name its message. So an
                            // aircraft that answers and does not know RELAY_STATUS gets only 3 of them.
                            if (answers && check.NotReported) { asked = Math.Min(asked, now); asks++; }
                            if (asks <= 3 || !check.NotReported)
                            { await Task.Run(() => RequestReport(check.Relay)).ConfigureAwait(false); }
                        }
                        await Task.Delay(PollMs).ConfigureAwait(false);
                    }
                    return SetResult.Stopped;
                }
                finally { RemoveCheck(check); }
            }

            internal async Task<bool> SendAsync(MAVLink.MAV_CMD command, float p1, float p2,
                float p3 = 0, float p4 = 0, Func<bool> current = null)
            {
                long request;
                lock (Gate)
                {
                    if (!IsCurrent || current?.Invoke() == false)
                    {
                        throw new CommandNotSentException();
                    }
                    if (NativeRequestBusy) { throw new NativeRequestBusyException(); }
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
                            if (Connection.giveComport || TerminationWaits) { throw new NativeRequestBusyException(); }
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
                            if (Connection.giveComport || TerminationWaits) { throw new NativeRequestBusyException(); }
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
                            if (Connection.giveComport || TerminationWaits) { throw new ParameterNotSentException(true); }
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
