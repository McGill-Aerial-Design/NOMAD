// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Linq;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    // None: Mission Planner has no open connection. Unknown: no aircraft heartbeat in the last seconds.
    internal enum ArmState { None, Unknown, Disarmed, Armed }

    // The newest heartbeat of each aircraft, over all links. The state belongs to the aircraft and not to a link: an aircraft can
    // have two links, and Mission Planner forgets a link that closed.
    internal sealed class ArmMemory
    {
        // Longer than a flight of the team. After this time, an old "armed" says nothing about the aircraft.
        internal static readonly TimeSpan Limit = TimeSpan.FromMinutes(30);
        private readonly Dictionary<int, (bool Armed, DateTime Received, bool Simulated)> _heard =
            new Dictionary<int, (bool, DateTime, bool)>();

        internal void Hear(int system, bool armed, DateTime received, DateTime now, bool simulated = false)
        {
            // After a change of the computer clock, a stored time can be in the future.
            if (_heard.TryGetValue(system, out var last) && received < last.Received && last.Received <= now) { return; }
            _heard[system] = (armed, received, simulated);
        }

        internal void Clear() => _heard.Clear();

        // The state of the selected aircraft, and the words when they are not the normal ones. "Others" has each different
        // aircraft that is armed, or that was armed when its signal stopped. "linked" has the aircraft on the open links.
        internal (ArmState State, string Words, ArmState OtherState, string OtherWords) View(int selected, bool open,
            ICollection<int> linked, DateTime now)
        {
            // A simulation ends with its connection, so nothing of it can still fly.
            bool Known(int system) => _heard.TryGetValue(system, out var last) && (!last.Simulated || linked.Contains(system));
            bool Fresh(int system) => Math.Abs((now - _heard[system].Received).TotalSeconds) <= FlightSample.FreshSeconds;
            bool Missing(int system) => _heard[system].Armed && !Fresh(system) && (now - _heard[system].Received).Duration() <= Limit;
            string Old(int system) => "System " + system + " was armed " + Age((now - _heard[system].Received).Duration()) + " ago, " +
                (linked.Contains(system) ? "no signal" : "disconnected");

            var others = _heard.Keys.Where(system => system != selected && Known(system)).OrderBy(system => system).ToList();
            var armed = others.Where(system => _heard[system].Armed && Fresh(system)).ToList();
            var parts = others.Where(Missing).Select(Old).ToList();
            if (armed.Count > 0)
            { parts.Insert(0, armed.Count == 1 ? "System " + armed[0] + " is ARMED" : "Systems " + string.Join(", ", armed) + " are ARMED"); }
            var other = (State: armed.Count > 0 ? ArmState.Armed : parts.Count > 0 ? ArmState.Unknown : ArmState.None, Words: string.Join(" · ", parts));

            if (Known(selected))
            {
                if (Fresh(selected)) { return (_heard[selected].Armed ? ArmState.Armed : ArmState.Disarmed, null, other.State, other.Words); }
                if (Missing(selected)) { return (ArmState.Unknown, Old(selected), other.State, other.Words); }
            }
            return (open ? ArmState.Unknown : ArmState.None, null, other.State, other.Words);
        }

        private static string Age(TimeSpan age) => age.TotalSeconds < 60 ? (int)age.TotalSeconds + " s" : (int)age.TotalMinutes + " min";
    }

    // Reads the links of Mission Planner into the memory. All calls come from the UI thread.
    internal static class ArmReader
    {
        // It stays when the page closes and when the profile changes.
        internal static readonly ArmMemory Memory = new ArmMemory();

        internal static ArmState Now => Read().State;

        // The system that is selected in Mission Planner. The NOMAD profile can have the name of a different aircraft.
        internal static string SelectedSystem => OutputController.CurrentConnection() is MAVLinkInterface connection &&
            FlightSample.IsOpen(connection) && connection.sysidcurrent > 0 ? "System " + connection.sysidcurrent : "";

        internal static (ArmState State, string Words, ArmState OtherState, string OtherWords) Read()
        {
            var now = DateTime.UtcNow;
            var selected = OutputController.CurrentConnection();
            // A closed link can have a heartbeat that NOMAD did not read yet. A log playback is not an aircraft.
            var links = MainV2.Comports.ToArray().Concat(new[] { selected }).Distinct()
                .Where(link => link != null && !link.logreadmode && link.logplaybackfile == null).ToArray();
            foreach (var mav in links.SelectMany(link => link.MAVlist))
            {
                if (FlightSample.LastHeartbeat(mav) is var (armed, received)) { Memory.Hear(mav.sysid, armed, received, now, FlightSample.IsSimulated(mav)); }
            }
            var open = links.Where(FlightSample.IsOpen).ToArray();
            return Memory.View(links.Contains(selected) ? selected.sysidcurrent : 0, open.Contains(selected),
                new HashSet<int>(open.SelectMany(link => link.MAVlist).Select(mav => (int)mav.sysid)), now);
        }
    }
}
