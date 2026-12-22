// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.CompilerServices;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    // None: Mission Planner has no open connection. Unknown: no aircraft heartbeat in the last seconds.
    internal enum ArmState { None, Unknown, Disarmed, Armed }

    // The last heartbeat of each source: one autopilot on one link. Two aircraft can have the same system id, one aircraft can have
    // two links, and Mission Planner forgets a link that closed. A system id has one state from all of its sources:
    //   one of them is new and armed                     ARMED
    //   one of them is new, and no new one is armed      DISARMED
    //   none is new, and the newest one was armed        "System 1 was armed 12 s ago", for 30 minutes
    //   none is new, and the newest one was disarmed     nothing to say
    // After a real disarm, a second link can keep ARMED for some seconds. That is the safe direction.
    internal sealed class ArmMemory
    {
        // Longer than a flight of the team. After this time, an old "armed" says nothing about the aircraft.
        internal static readonly TimeSpan Limit = TimeSpan.FromMinutes(30);
        // The plugin loop writes, and the screens read. No call to Mission Planner is inside this lock.
        private readonly object _gate = new object();
        private readonly Dictionary<(object Link, int System, int Component), (bool Armed, DateTime Received, bool Simulated)> _heard =
            new Dictionary<(object, int, int), (bool, DateTime, bool)>();
        // The links that Forget removed. A read that started before that must not bring them back.
        private readonly ConditionalWeakTable<object, object> _forgotten = new ConditionalWeakTable<object, object>();

        internal void Hear(object link, int system, int component, bool armed, DateTime received, bool simulated = false)
        {
            lock (_gate)
            {
                if (_forgotten.TryGetValue(link, out _)) { return; }
                // The loop and a screen can read at the same time, and the slower one can have the heartbeat before this one. A
                // larger step back is a change of the computer clock.
                if (_heard.TryGetValue((link, system, component), out var last) && received < last.Received &&
                    (last.Received - received).TotalSeconds <= FlightSample.FreshSeconds) { return; }
                _heard[(link, system, component)] = (armed, received, simulated);
            }
        }

        // "open" has the open links. A simulation ends with its connection, so nothing of it can still fly.
        internal void Clean(ICollection<object> open, DateTime now)
        {
            lock (_gate)
            {
                foreach (var source in _heard.Where(item => (now - item.Value.Received).Duration() > Limit ||
                    (item.Value.Simulated && !open.Contains(item.Key.Link))).Select(item => item.Key).ToList()) { _heard.Remove(source); }
            }
        }

        // For a link that NOMAD made and closed itself: its aircraft was a simulation.
        internal void Forget(object link)
        {
            lock (_gate)
            {
                _forgotten.GetValue(link, key => key);
                foreach (var source in _heard.Keys.Where(source => source.Link == link).ToList()) { _heard.Remove(source); }
            }
        }

        internal void Clear() { lock (_gate) { _heard.Clear(); } }

        // The state of the selected system, and the words when they are not the normal ones. "Others" has each different system
        // that is armed, or that was armed when its signal stopped.
        internal (ArmState State, string Words, ArmState OtherState, string OtherWords) View(int selected, bool selectedOpen,
            ICollection<object> open, DateTime now)
        {
            List<(int System, ArmState State, TimeSpan Age, bool Open)> systems;
            lock (_gate)
            {
                systems = _heard.GroupBy(item => item.Key.System).OrderBy(system => system.Key).Select(system =>
                {
                    var (state, age) = Judge(system.Select(item => (item.Value.Armed, (now - item.Value.Received).Duration())));
                    return (system.Key, state, age, system.Any(item => open.Contains(item.Key.Link)));
                }).ToList();
            }
            string Old((int System, ArmState State, TimeSpan Age, bool Open) item, bool connected) => "System " + item.System + " was armed " +
                (item.Age.TotalSeconds < 60 ? (int)item.Age.TotalSeconds + " s" : (int)item.Age.TotalMinutes + " min") + " ago, " +
                (connected ? "no signal" : "disconnected");

            var armed = systems.Where(item => item.System != selected && item.State == ArmState.Armed).Select(item => item.System).ToList();
            var parts = systems.Where(item => item.System != selected && item.State == ArmState.Unknown).Select(item => Old(item, item.Open)).ToList();
            var otherState = armed.Count > 0 ? ArmState.Armed : parts.Count > 0 ? ArmState.Unknown : ArmState.None;
            if (armed.Count > 0)
            { parts.Insert(0, armed.Count == 1 ? "System " + armed[0] + " is ARMED" : "Systems " + string.Join(", ", armed) + " are ARMED"); }

            var own = systems.FirstOrDefault(item => item.System == selected);
            string words = own.State == ArmState.Unknown ? Old(own, selectedOpen) : null;
            return (own.State != ArmState.None ? own.State : selectedOpen ? ArmState.Unknown : ArmState.None, words,
                otherState, string.Join(" · ", parts));
        }

        // One system from its sources. Unknown is "was armed", and None says nothing. The age is of the newest source.
        private static (ArmState State, TimeSpan Age) Judge(IEnumerable<(bool Armed, TimeSpan Age)> sources)
        {
            var all = sources.OrderBy(source => source.Age).ThenByDescending(source => source.Armed).ToList();
            var fresh = all.Where(source => source.Age.TotalSeconds <= FlightSample.FreshSeconds).ToList();
            return (fresh.Any(source => source.Armed) ? ArmState.Armed : fresh.Count > 0 ? ArmState.Disarmed :
                all[0].Armed && all[0].Age <= Limit ? ArmState.Unknown : ArmState.None, all[0].Age);
        }
    }

    // Reads the links of Mission Planner into the memory. The plugin calls Refresh one time each second, because Mission Planner
    // disposes the NOMAD screen when the operator goes to a different page.
    internal static class ArmReader
    {
        internal static readonly ArmMemory Memory = new ArmMemory();

        internal static ArmState Now => Read().State;

        // The system that is selected in Mission Planner. The NOMAD profile can have the name of a different aircraft.
        internal static string SelectedSystem => OutputController.CurrentConnection() is MAVLinkInterface connection &&
            FlightSample.IsOpen(connection) && connection.sysidcurrent > 0 ? "System " + connection.sysidcurrent : "";

        internal static void Refresh() => Refresh(OutputController.CurrentConnection(), DateTime.UtcNow);

        internal static (ArmState State, string Words, ArmState OtherState, string OtherWords) Read()
        {
            var selected = OutputController.CurrentConnection(); var now = DateTime.UtcNow;
            var open = Refresh(selected, now);
            // A log playback has no live aircraft to select.
            return Memory.View(selected == null || IsPlayback(selected) ? 0 : selected.sysidcurrent, open.Contains(selected), open, now);
        }

        private static bool IsPlayback(MAVLinkInterface link) => link.logreadmode || link.logplaybackfile != null;

        // Returns the open links.
        private static HashSet<object> Refresh(MAVLinkInterface selected, DateTime now)
        {
            // A closed link can have a heartbeat that NOMAD did not read yet.
            var links = MainV2.Comports.ToArray().Concat(new[] { selected }).Distinct()
                .Where(link => link != null && !IsPlayback(link)).ToArray();
            foreach (var link in links)
            {
                foreach (var mav in link.MAVlist)
                {
                    if (FlightSample.LastHeartbeat(mav) is var (armed, received))
                    { Memory.Hear(link, mav.sysid, mav.compid, armed, received, FlightSample.IsSimulated(mav)); }
                }
            }
            var open = new HashSet<object>(links.Where(FlightSample.IsOpen));
            Memory.Clean(open, now);
            return open;
        }
    }
}
