// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using System.Threading.Tasks;
using MissionPlanner.Utilities;

namespace NOMAD.MissionPlanner
{
    internal sealed class ParameterChange
    {
        internal string Name;
        internal float Before, After;
    }

    // Reads the parameters that Mission Planner already loaded, and writes corrections to the disarmed aircraft.
    internal sealed class ControlMappingSession : DisarmedAircraftSession
    {
        internal ControlMappingSession(NOMADConfig config) : base(config, "checking the controls") { }

        private global::MissionPlanner.MAVState State => _target.Connection.MAVlist[_target.System, _target.Component];
        // A new number for each connection and each selected aircraft, and not for a change of the NOMAD settings.
        internal long Connection { get; } = OutputController.PlanGeneration;
        internal bool Loaded => State.param.TotalReported > 0 && State.param.TotalReceived >= State.param.TotalReported;
        // The settings that Mission Planner read, and all of them. All is 0 until the aircraft gives its number.
        internal (int Read, int All) Progress => (State.param.TotalReceived, State.param.TotalReported);
        internal string SystemText => "System " + _target.System + (_target.Component == 1 ? "" : ", component " + _target.Component);
        internal string ProfileName => _target.Profile.AircraftName;
        // A parameter is a 32-bit value on the aircraft. Mission Planner can return 28.000000000000004 for 28, and less than 29
        // for 29, so each comparison must use the 32-bit value.
        internal double? Read(string name) => State.param.ContainsKey(name) ? (float)State.param[name].Value : (double?)null;
        internal bool Armed => State.cs.armed;
        // Zero when the aircraft reports that its receiver has no signal: Mission Planner keeps the last values.
        internal double Channel(int number) => State.cs.sensors_enabled.rc_receiver && !State.cs.sensors_health.rc_receiver ? 0 :
            (float)typeof(global::MissionPlanner.CurrentState).GetProperty("ch" + number + "in").GetValue(State.cs);
        internal string Mode => State.cs.mode;
        // The number of the flight mode in the last heartbeat, and when that heartbeat came.
        internal (int Mode, DateTime Received)? ReportedMode
        {
            get
            {
                var packet = State.getPacketLast((uint)MAVLink.MAVLINK_MSG_ID.HEARTBEAT);
                return packet == null ? ((int, DateTime)?)null :
                    ((int)packet.ToStructure<MAVLink.mavlink_heartbeat_t>().custom_mode, packet.rxtime);
            }
        }

        // When the aircraft started, from the clock in its attitude messages: seconds on a clock that a correction of the PC time
        // does not move. A later time is a restart. Null without a new message.
        internal double? Started
        {
            get
            {
                var packet = State.getPacketLast((uint)MAVLink.MAVLINK_MSG_ID.ATTITUDE);
                double? age = (DateTime.UtcNow - packet?.rxtime)?.TotalSeconds;
                return age >= 0 && age <= 3.5 ? Stopwatch.GetTimestamp() / (double)Stopwatch.Frequency - age -
                    packet.ToStructure<MAVLink.mavlink_attitude_t>().time_boot_ms / 1000d : null;
            }
        }
        // The heartbeat says what the vehicle is. Null for an aircraft type, and for a type that NOMAD does not know.
        internal string OtherVehicle
        {
            get
            {
                var heartbeat = State.getPacketLast((uint)MAVLink.MAVLINK_MSG_ID.HEARTBEAT);
                switch (heartbeat == null ? MAVLink.MAV_TYPE.GENERIC : (MAVLink.MAV_TYPE)heartbeat.ToStructure<MAVLink.mavlink_heartbeat_t>().type)
                {
                    case MAVLink.MAV_TYPE.GROUND_ROVER: return "a rover";
                    case MAVLink.MAV_TYPE.SURFACE_BOAT: return "a boat";
                    case MAVLink.MAV_TYPE.SUBMARINE: return "a submarine";
                    case MAVLink.MAV_TYPE.ANTENNA_TRACKER: return "an antenna tracker";
                    case MAVLink.MAV_TYPE.AIRSHIP: return "an airship";
                    default: return null;
                }
            }
        }

        // Mission Planner keeps the old value when the answer to a write is lost. A read from the aircraft corrects it.
        internal Task RefreshAsync(string name) => ReadParameterAsync(name);

        // The words for a value, such as a flight mode or a switch function, and its number. The words of the team standard
        // are first, so the same function has one name on the page. Then the name from Mission Planner, if it has its data.
        internal string Describe(string name, double? value)
        {
            if (value == null) { return "Not on this aircraft"; }
            string known = ControlMapping.Describe(ControlMapping.Identify(Read), name, value.Value);
            if (known != null) { return known; }
            string label = ParameterMetaDataRepository.GetParameterOptionsInt(name, State.cs.firmware.ToString())
                .Where(option => option.Key == value).Select(option => option.Value).FirstOrDefault();
            string number = value.Value.ToString("0.###", CultureInfo.CurrentCulture);
            return !string.IsNullOrEmpty(label) ? label + " (" + number + ")" :
                name.EndsWith("_OPTION") ? "Function " + number : name.StartsWith("FLTMODE") ? "Mode " + number : number;
        }

        // Writes in order and stops at the first problem: the result says why, for the operator. "sent" also gets a change that
        // was sent but not verified. The log has the technical cause.
        internal async Task<string> WriteAsync(IReadOnlyList<ParameterChange> changes, Func<bool> active, List<ParameterChange> sent)
        {
            ParameterChange pending = null; int verified = 0;
            try
            {
                foreach (var change in changes)
                {
                    pending = change;
                    await RequireUnchangedAsync(change.Name, change.Before, active).ConfigureAwait(false);
                    sent.Add(change);
                    await WriteVerifiedAsync(change.Name, change.After, active).ConfigureAwait(false);
                    verified++;
                }
                return null;
            }
            catch (Exception error)
            {
                if (error is OutputController.ParameterNotSentException) { sent.RemoveAt(sent.Count - 1); }
                lock (_gate) { _requiresRead = true; }
                Log.Warn($"Control mapping write stopped at {pending?.Name} after {verified} of {changes.Count} changes: {error.Message}");
                return pending == null ? "NOMAD sent nothing." :
                    ControlMapping.Title(pending.Name) + ": " + Reason(pending, sent.Count > verified);
            }
        }

        private string Reason(ParameterChange change, bool sent) =>
            sent ? "NOMAD could not confirm the new value." :
            Armed ? "the aircraft armed, so NOMAD did not send the new value." :
            !Responding ? "the aircraft does not respond, so NOMAD did not send the new value." :
            Read(change.Name) != change.Before ? "the value on the aircraft changed, so NOMAD did not send the new value." :
            "NOMAD did not send the new value.";
    }
}
