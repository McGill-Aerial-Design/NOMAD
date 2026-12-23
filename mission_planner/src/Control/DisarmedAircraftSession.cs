// SPDX-License-Identifier: Apache-2.0
using System;
using System.Diagnostics;
using System.Threading.Tasks;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    // Parameter writes for one native aircraft. Each write needs a fresh disarmed heartbeat from that same aircraft.
    internal abstract class DisarmedAircraftSession : IDisposable
    {
        protected readonly object _gate = new object();
        protected readonly OutputController.NativeTarget _target;
        private long _heartbeat;
        private bool _armed = true, _disposed;
        protected bool _requiresRead;
        internal string TargetDescription => $"{_target.Profile.AircraftName} (system {_target.System}, component {_target.Component})";

        protected DisarmedAircraftSession(NOMADConfig config, string purpose)
        {
            _target = OutputController.CaptureTarget(config) ??
                throw new InvalidOperationException("Select a live writable aircraft before " + purpose + ".");
            LinkPackets.Watch(_target.Connection);
            LinkPackets.Received += Observe;
        }

        private void Observe(MAVLinkInterface link, MAVLink.MAVLinkMessage packet)
        {
            if (!ReferenceEquals(link, _target.Connection) || packet.msgid != (uint)MAVLink.MAVLINK_MSG_ID.HEARTBEAT ||
                packet.sysid != _target.System || packet.compid != _target.Component) { return; }
            var heartbeat = packet.ToStructure<MAVLink.mavlink_heartbeat_t>();
            double age = (DateTime.UtcNow - packet.rxtime).TotalSeconds;
            if (heartbeat.autopilot != (byte)MAVLink.MAV_AUTOPILOT.ARDUPILOTMEGA ||
                packet.rxtime.Kind != DateTimeKind.Utc || age < 0 || age > 3.5) { return; }
            lock (_gate)
            {
                if (_disposed) { return; }
                _heartbeat = Stopwatch.GetTimestamp() - (long)(age * Stopwatch.Frequency);
                _armed = (heartbeat.base_mode & (byte)MAVLink.MAV_MODE_FLAG.SAFETY_ARMED) != 0;
            }
        }

        internal bool IsCurrent => _target.IsCurrent;
        internal bool CanApply
        {
            get
            {
                if (!_target.IsCurrent || !Responding) { return false; }
                lock (_gate) { return !_disposed && !_requiresRead && !_armed; }
            }
        }
        internal bool Responding
        {
            get
            {
                lock (_gate)
                { return _heartbeat != 0 && (Stopwatch.GetTimestamp() - _heartbeat) / (double)Stopwatch.Frequency <= 3.5; }
            }
        }

        protected void EnsureCurrentRead()
        {
            lock (_gate) { if (_disposed) { throw new InvalidOperationException("Settings page closed; read stopped."); } }
            if (!_target.IsCurrent) { throw new InvalidOperationException("Aircraft changed; read again."); }
        }

        // Mission Planner and NOMAD share one request at a time. A busy connection sent nothing, so try again for 3 s.
        private static async Task<T> WhenFreeAsync<T>(Func<Task<T>> request)
        {
            for (int attempt = 1; ; attempt++)
            {
                try { return await request().ConfigureAwait(false); }
                catch (OutputController.NativeRequestBusyException) when (attempt < 60) { }
                catch (OutputController.ParameterNotSentException error) when (error.Busy && attempt < 60) { }
                await Task.Delay(50).ConfigureAwait(false);
            }
        }

        protected Task<float> ReadParameterAsync(string name) => WhenFreeAsync(() => _target.ReadParameterAsync(name));

        // The operator reviewed "expected"; stop if the aircraft no longer has it.
        protected async Task RequireUnchangedAsync(string name, float expected, Func<bool> active)
        {
            if (!CanApply || active?.Invoke() != true) { throw new InvalidOperationException("Fresh disarmed aircraft required."); }
            float before = await ReadParameterAsync(name).ConfigureAwait(false);
            if (before != expected)
            {
                throw new InvalidOperationException(FormattableString.Invariant(
                    $"The setting on the aircraft changed from {expected} to {before}. Look at the new value, then try again."));
            }
        }

        protected async Task WriteVerifiedAsync(string name, float value, Func<bool> active, Func<bool> allowed = null)
        {
            bool accepted = await WhenFreeAsync(() => _target.WriteParameterAsync(name, value,
                () => CanApply && active?.Invoke() == true && allowed?.Invoke() != false)).ConfigureAwait(false);
            if (!accepted) { throw new InvalidOperationException("Mission Planner did not accept the setting."); }
            float observed = await ReadParameterAsync(name).ConfigureAwait(false);
            if (!CanApply || active?.Invoke() != true || observed != value)
            { throw new InvalidOperationException("Requested value was not verified on the current disarmed aircraft."); }
        }

        public void Dispose()
        {
            lock (_gate) { if (_disposed) { return; } _disposed = true; }
            LinkPackets.Received -= Observe;
        }
    }
}
