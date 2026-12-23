// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Runtime.CompilerServices;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    // None: Mission Planner has no open connection. Unknown: no heartbeat of the autopilot in the last seconds. Conflict: two
    // aircraft use one system id.
    internal enum ArmState { None, Unknown, Disarmed, Armed, Conflict }

    // The arm state of the selected system, and what the operator must also know. "Words" replaces the normal words of the state.
    internal struct ArmView
    {
        internal ArmState State, OtherState;
        internal string System, Words, OtherWords;
    }

    // The arm state from each heartbeat of each source: one component on one stream. A heartbeat does not tell which aircraft sent
    // it, so DISARMED stands alone only after a disarm that NOMAD saw:
    //   an armed heartbeat in the last 3.5 s                                  ARMED
    //   the autopilot is silent                                               not known, or "System 1 was armed 12 s ago"
    //   it is disarmed, and each armed source ended with a disarm             DISARMED
    //   it is disarmed, but an armed source went silent                       DISARMED, and "System 1 was armed 12 s ago, its signal was lost"
    // The last line ends after 30 minutes, or when a different stream shows the same autopilot (the same uid) disarmed.
    // One aircraft sends one heartbeat each second, so armed, disarmed and armed in 1.5 s, two times in 3 s, are two aircraft. One
    // time can also be a link that delivers late heartbeats together. After two times, no disarm on that stream proves that both
    // are disarmed.
    internal sealed class ArmMemory
    {
        // Longer than a flight of the team. After this time, an old "armed" says nothing about the aircraft.
        internal static readonly TimeSpan Limit = TimeSpan.FromMinutes(30);
        private static readonly TimeSpan Fresh = TimeSpan.FromSeconds(FlightSample.FreshSeconds);
        // A slow link can deliver a heartbeat from before the arming after the faster link delivered the armed one.
        private static readonly TimeSpan LateLink = TimeSpan.FromSeconds(3);

        // Finds two aircraft in the heartbeats of one component.
        private sealed class Conflict
        {
            private static readonly TimeSpan Return = TimeSpan.FromSeconds(1.5), Again = TimeSpan.FromSeconds(3),
                Hold = TimeSpan.FromSeconds(10);
            private TimeSpan? _armed, _returned, _seen;
            private bool _disarmed;
            internal bool IsActive(TimeSpan now) => now - _seen <= Hold;
            internal bool WasSeen(TimeSpan now) => now - _seen <= Limit;
            internal bool CanBe(TimeSpan now) => WasSeen(now) || now - _returned <= Again;
            internal bool MayHaveBeen(TimeSpan now) => now - _returned <= Limit;

            internal void Hear(bool armed, TimeSpan now)
            {
                if (!armed) { _disarmed = true; return; }
                if (_disarmed && now - _armed <= Return)
                {
                    if (now - _returned <= Again) { _seen = now; }
                    _returned = now;
                }
                _armed = now; _disarmed = false;
            }
        }

        private sealed class Source
        {
            internal object Stream;
            internal int System, Component, Order;
            internal string Uid = "";
            // The answer with the uid of the aircraft before a silence. It says nothing about the aircraft after it.
            internal object OldAnswer;
            internal bool Armed, Simulated;
            internal TimeSpan Heard;
            // The last armed heartbeat, and the last one of an aircraft that did not show its disarm.
            internal TimeSpan? ArmedAt, LostAt;
            // The uid of the aircraft of LostAt; empty if two aircraft can have used the stream.
            internal string LostUid = "";
            internal readonly Conflict Conflict = new Conflict();

            internal bool IsFresh(TimeSpan now) => now - Heard <= Fresh;
            internal TimeSpan? Lost(TimeSpan now) => Armed && !IsFresh(now) ? ArmedAt : LostAt;
            // A stream with two aircraft has only one uid.
            internal bool IsSameAircraft(Source other, TimeSpan now) => Stream != other.Stream && Uid != "" && Uid == other.Uid &&
                !Conflict.WasSeen(now) && !other.Conflict.WasSeen(now);

            // "later" just sent a disarmed heartbeat on a different stream. If it is the aircraft that was armed here, NOMAD saw the
            // disarm. This is stored, because the uid of "later" is not known any more after a silence.
            internal void EndLost(Source later, TimeSpan now)
            {
                if (Stream == later.Stream || later.Uid == "" || Conflict.MayHaveBeen(now) || later.Conflict.MayHaveBeen(now)) { return; }
                if (LostUid == later.Uid && now - LostAt > LateLink) { LostAt = null; }
                if (Armed && Uid == later.Uid && now - ArmedAt > LateLink) { Armed = false; }
            }
        }

        // The readers of the links write, and the screens read. No call to Mission Planner is inside this lock.
        private readonly object _gate = new object();
        private readonly Dictionary<(object Stream, int System, int Component), Source> _sources =
            new Dictionary<(object, int, int), Source>();
        // Two aircraft with one id can have different streams.
        private readonly Dictionary<(int System, int Component), Conflict> _conflicts = new Dictionary<(int, int), Conflict>();
        private readonly ConditionalWeakTable<object, object> _simulations = new ConditionalWeakTable<object, object>();
        private int _order;

        // "now" is from a clock that never jumps. "answer" is the packet with the uid: a new answer is a new object.
        internal void Hear(object stream, int system, int component, bool armed, bool simulated, string uid, TimeSpan now,
            object answer = null)
        {
            lock (_gate)
            {
                bool known = _sources.TryGetValue((stream, system, component), out var source);
                if (!known)
                {
                    RemoveOld(now);
                    _sources.Add((stream, system, component), source =
                        new Source { Stream = stream, System = system, Component = component, Order = _order++ });
                }
                string before = source.Uid;
                source.Simulated = simulated || _simulations.TryGetValue(stream, out _);
                if (!known || !source.IsFresh(now)) { source.Uid = ""; source.OldAnswer = answer; }
                if (!string.IsNullOrEmpty(uid) && (answer == null || !ReferenceEquals(source.OldAnswer, answer))) { source.Uid = uid; }
                source.Conflict.Hear(armed, now);
                // One aircraft on two links: the heartbeats of the slower link are late, so only the oldest stream counts.
                if (!source.Simulated && !_sources.Values.Any(other => other.System == system && other.Component == component &&
                    other.Order < source.Order && other.IsFresh(now) && other.IsSameAircraft(source, now)))
                {
                    if (!_conflicts.TryGetValue((system, component), out var conflict))
                    { _conflicts.Add((system, component), conflict = new Conflict()); }
                    conflict.Hear(armed, now);
                }
                // The heartbeat of a second aircraft is not a disarm of the first one.
                if (!armed && source.Armed && (!source.IsFresh(now) || source.Conflict.CanBe(now)))
                { source.LostAt = source.ArmedAt; source.LostUid = source.Conflict.CanBe(now) ? "" : before; }
                if (armed) { source.ArmedAt = now; }
                source.Armed = armed; source.Heard = now;
                if (armed || component != 1) { return; }
                foreach (var old in _sources.Values)
                { if (old.System == system && old.Simulated == source.Simulated) { old.EndLost(source, now); } }
            }
        }

        // For a connection that NOMAD makes to its own simulator.
        internal void Simulation(object stream) { lock (_gate) { _simulations.GetValue(stream, key => key); } }

        internal void Clear() { lock (_gate) { _sources.Clear(); _conflicts.Clear(); } }

        private void RemoveOld(TimeSpan now)
        { foreach (var old in _sources.Where(item => now - item.Value.Heard > Limit).ToList()) { _sources.Remove(old.Key); } }

        // "stream" is the stream of the selected connection, or null if it is not open. "open" has the open streams.
        internal ArmView View(int selected, object stream, ICollection<object> open, TimeSpan now)
        {
            bool selectedOpen = stream != null;
            var view = new ArmView { State = selectedOpen ? ArmState.Unknown : ArmState.None };
            var armed = new List<int>(); var others = new List<(bool Conflict, string Words)>();
            lock (_gate)
            {
                // A simulation ends with its connection, so nothing of it can still fly.
                foreach (var old in _sources.Where(item => item.Value.Simulated && !open.Contains(item.Value.Stream)).ToList())
                { _sources.Remove(old.Key); }
                RemoveOld(now);
                foreach (var system in _sources.Values.GroupBy(source => source.System).OrderBy(system => system.Key))
                {
                    bool other = system.Key != selected;
                    var (state, words) = Judge(system.Where(source => !source.Simulated).ToList(), other, stream, now);
                    // A simulation shows its state only when there is nothing to say about a real aircraft with the same id.
                    if (state == ArmState.Unknown && words == null) { (state, words) = Judge(system.Where(source => source.Simulated).ToList(), other, stream, now); }
                    if (_conflicts.Any(item => item.Key.System == system.Key && item.Value.IsActive(now)))
                    { state = ArmState.Armed; others.Add((true, "Two aircraft use id " + system.Key + ". Give each aircraft its own id.")); }
                    else if (words != null)
                    {
                        words = "System " + system.Key + " was armed " + words + (state == ArmState.Disarmed ? ", its signal was lost" :
                            (other ? system.Any(source => open.Contains(source.Stream)) : selectedOpen) ? ", no signal" : ", disconnected");
                        if (other || state == ArmState.Disarmed) { others.Add((false, words)); }
                    }
                    if (!other && (state != ArmState.Unknown || words != null)) { view.State = state; view.Words = state == ArmState.Unknown ? words : null; }
                    if (other && state == ArmState.Armed) { armed.Add(system.Key); }
                }
            }
            view.OtherState = others.Any(item => item.Conflict) ? ArmState.Conflict : armed.Count > 0 ? ArmState.Armed :
                others.Count > 0 ? ArmState.Unknown : ArmState.None;
            // The most important is first, and so is the state in each part: a small window cuts the end.
            view.OtherWords = string.Join(" · ", others.Where(item => item.Conflict).Select(item => item.Words)
                .Concat(armed.Count == 0 ? new string[0] : new[] { "ARMED: system" + (armed.Count == 1 ? " " : "s ") + string.Join(", ", armed) })
                .Concat(others.Where(item => !item.Conflict).Select(item => item.Words)));
            return view;
        }

        // The state of one system. The words are the age of an armed heartbeat that has no disarm after it.
        private static (ArmState State, string Words) Judge(List<Source> sources, bool other, object stream, TimeSpan now)
        {
            if (sources.Any(source => now - source.ArmedAt <= Fresh)) { return (ArmState.Armed, null); }
            var lost = sources.Where(source => now - source.Lost(now) <= Limit).Max(source => source.Lost(now));
            // Component 1 is the autopilot. A companion computer does not know that the aircraft is disarmed. A different stream can
            // have a different aircraft with the id of the selected one.
            bool disarmed = sources.Any(source => source.Component == 1 && source.IsFresh(now) && (other || source.Stream == stream ||
                sources.Any(own => own.Component == 1 && own.Stream == stream && own.IsSameAircraft(source, now))));
            var age = now - lost;
            return (disarmed ? ArmState.Disarmed : ArmState.Unknown, age is TimeSpan time ?
                (time.TotalSeconds < 60 ? (int)time.TotalSeconds + " s ago" : (int)time.TotalMinutes + " min ago") : null);
        }
    }

    // Gives each heartbeat of each link of Mission Planner to the memory. Mission Planner keeps only the last heartbeat, which is
    // not sufficient for two aircraft on one stream.
    internal static class ArmReader
    {
        internal static readonly ArmMemory Memory = new ArmMemory();
        private static readonly Stopwatch Clock = Stopwatch.StartNew();

        internal static TimeSpan Time => Clock.Elapsed;

        // The reader of the link calls this for each packet, so other messages must cost nothing. Mission Planner can store the
        // values of this packet later, so only the packet has the new state.
        internal static void Receive(MAVLinkInterface link, MAVLink.MAVLinkMessage message)
        {
            if (message.msgid != (uint)MAVLink.MAVLINK_MSG_ID.HEARTBEAT) { return; }
            var heartbeat = message.ToStructure<MAVLink.mavlink_heartbeat_t>();
            object stream = link.BaseStream;
            // A log playback is not an aircraft. Ground stations and cameras are not aircraft, and some of them set the armed bit.
            if (link.logreadmode || stream == null || heartbeat.autopilot == (byte)MAVLink.MAV_AUTOPILOT.INVALID) { return; }
            var mav = link.MAVlist[message.sysid, message.compid];
            var answer = mav.getPacketLast((uint)MAVLink.MAVLINK_MSG_ID.AUTOPILOT_VERSION);
            Memory.Hear(stream, message.sysid, message.compid, (heartbeat.base_mode & (byte)MAVLink.MAV_MODE_FLAG.SAFETY_ARMED) != 0,
                FlightSample.IsSimulated(mav), Uid(answer), Time, answer);
        }

        // The number of the autopilot board. Mission Planner asks for it one time after it connects, and it forgets the answer of
        // the connection before. Empty when there is none.
        private static string Uid(MAVLink.MAVLinkMessage packet)
        {
            if (packet == null) { return ""; }
            var version = packet.ToStructure<MAVLink.mavlink_autopilot_version_t>();
            return version.uid2?.Any(part => part != 0) == true ? BitConverter.ToString(version.uid2) :
                version.uid != 0 ? version.uid.ToString() : "";
        }

        internal static ArmView Read()
        {
            var selected = OutputController.CurrentConnection();
            var open = new HashSet<object>(MainV2.Comports.ToArray().Concat(new[] { selected }).Where(FlightSample.IsOpen)
                .Select(link => (object)link.BaseStream));
            bool isOpen = FlightSample.IsOpen(selected);
            // Mission Planner reads a loaded log only while logreadmode is set. A log playback has no live aircraft to select.
            bool playback = selected?.logreadmode == true || (selected?.logplaybackfile != null && !isOpen);
            int system = selected == null || playback ? 0 : selected.sysidcurrent;
            var view = Memory.View(system, isOpen ? selected.BaseStream : null, open, Time);
            view.System = isOpen && system > 0 ? "System " + system : "";
            return view;
        }
    }
}
