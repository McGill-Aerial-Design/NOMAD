// SPDX-License-Identifier: Apache-2.0
using System;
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
        internal sealed class ParameterNotSentException : InvalidOperationException
        {
            internal readonly bool Busy;
            internal ParameterNotSentException(bool busy) : base(busy ?
                "Mission Planner is busy with a different request. No parameter was sent."
                : "The aircraft, its armed state or the input changed. No parameter was sent.") { Busy = busy; }
        }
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

            internal bool NativeRequestBusy
            {
                get { lock (Gate) { return _payloadBusy || Connection.giveComport; } }
            }

            internal async Task<bool> SendAsync(MAVLink.MAV_CMD command, float p1, float p2,
                float p3 = 0, float p4 = 0, Func<bool> current = null)
            {
                lock (Gate)
                {
                    if (!IsCurrent || current?.Invoke() == false)
                    {
                        throw new InvalidOperationException("Aircraft or input changed; no new command was sent.");
                    }
                    if (_payloadBusy || Connection.giveComport) { throw new NativeRequestBusyException(); }
                    _payloadBusy = true;
                }
                try
                {
                    return await Task.Run(async () =>
                    {
                        long binding;
                        lock (Gate)
                        {
                            if (!IsCurrent || current?.Invoke() == false)
                            { throw new InvalidOperationException("Aircraft or input changed; no new command was sent."); }
                            if (Connection.giveComport) { throw new NativeRequestBusyException(); }
                            binding = GimbalController.BindingRevision;
                        }
                        // A payload can share an output with the gimbal.
                        return await RecordAsync(Connection.doCommandAsync(System, Component, command,
                            p1, p2, p3, p4, 0, 0, 0, true), () => command == MAVLink.MAV_CMD.DO_SET_SERVO
                            ? GimbalController.RecordServoWrite(Profile, binding, (int)p1, (int)p2) : null).ConfigureAwait(false);
                    }).ConfigureAwait(false);
                }
                finally { lock (Gate) { _payloadBusy = false; } }
            }

            internal async Task<float> ReadParameterAsync(string name)
            {
                lock (Gate)
                {
                    if (!IsCurrent) { throw new InvalidOperationException("Aircraft changed; no parameter request was sent."); }
                    if (_payloadBusy || Connection.giveComport) { throw new NativeRequestBusyException(); }
                    _payloadBusy = true;
                }
                try
                {
                    return await Task.Run(async () =>
                    {
                        lock (Gate)
                        {
                            if (!IsCurrent)
                            { throw new InvalidOperationException("Aircraft changed; no parameter request was sent."); }
                            if (Connection.giveComport) { throw new NativeRequestBusyException(); }
                        }
                        return await Connection.GetParamAsync(System, Component, name).ConfigureAwait(false);
                    }).ConfigureAwait(false);
                }
                finally { lock (Gate) { _payloadBusy = false; } }
            }

            internal async Task<bool> WriteParameterAsync(string name, float value, Func<bool> current)
            {
                lock (Gate)
                {
                    if (!IsCurrent || current?.Invoke() != true || float.IsNaN(value) || float.IsInfinity(value))
                    { throw new ParameterNotSentException(false); }
                    if (_payloadBusy || Connection.giveComport) { throw new ParameterNotSentException(true); }
                    _payloadBusy = true;
                }
                try
                {
                    return await Task.Run(async () =>
                    {
                        lock (Gate)
                        {
                            if (!IsCurrent || current?.Invoke() != true) { throw new ParameterNotSentException(false); }
                            if (Connection.giveComport) { throw new ParameterNotSentException(true); }
                        }
                        return await Connection.setParamAsync(System, Component, name, value, true).ConfigureAwait(false);
                    }).ConfigureAwait(false);
                }
                finally { lock (Gate) { _payloadBusy = false; } }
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
