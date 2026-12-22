// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Runtime.CompilerServices;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    // None: Mission Planner has no open connection. Unknown: no aircraft heartbeat in the last seconds.
    internal enum ArmState { None, Unknown, Disarmed, Armed }

    // The last heartbeat of one autopilot. Mission Planner uses its link object again for a new connection, but the stream is new.
    internal sealed class ArmHeartbeat
    {
        internal object Link, Stream;
        internal int System, Component;
        internal bool Armed, Simulated;
        internal DateTime Received;
    }

    // What NOMAD knows of each source: one autopilot on one stream. Two aircraft can have the same system id, and one aircraft can
    // have two links. DISARMED must never stand alone while an armed aircraft of that id can be in the air:
    //   a source is armed now                                        ARMED
    //   a source was armed when it went silent                       "System 1 was armed 12 s ago"
    //   the same, but its autopilot is also heard disarmed           DISARMED, and "System 1 was armed 12 s ago on another link"
    //   a source is disarmed now                                     DISARMED
    // The second and third line end after 30 minutes, or when a different stream shows that the same autopilot disarmed.
    // Two aircraft of one id that are armed at the same time look like one aircraft on two links, so a disarm of one ends both.
    internal sealed class ArmMemory
    {
        // Longer than a flight of the team. After this time, an old "armed" says nothing about the aircraft.
        internal static readonly TimeSpan Limit = TimeSpan.FromMinutes(30);
        private static readonly TimeSpan Fresh = TimeSpan.FromSeconds(FlightSample.FreshSeconds);

        // The times are from a clock that never jumps. A time in a heartbeat is from the clock of the computer.
        private sealed class Source
        {
            internal ArmHeartbeat Last;
            internal TimeSpan Heard;
            internal TimeSpan? Armed;
            // How many times it was armed again in some seconds. A router can give two aircraft of one id on one stream, and then the
            // state goes back and forth. A pilot does not do that.
            internal int Returns;
            internal bool Shared => Returns >= 2;

            internal bool IsFresh(TimeSpan now) => now - Heard <= Fresh;
            internal bool IsArmed(TimeSpan now) => (Last.Armed || Shared) && now - Armed <= Fresh;
            internal bool WasArmed(TimeSpan now) => (Last.Armed || Shared) && now - Armed > Fresh && now - Armed <= Limit;
            // This source heard the same autopilot armed after the other one stopped, and then disarmed.
            internal bool Ends(Source other) => !Last.Armed && !Shared && !other.Shared && Last.Component == other.Last.Component &&
                Armed >= other.Armed;
        }

        // The plugin loop writes, and the screens read. No call to Mission Planner is inside this lock.
        private readonly object _gate = new object();
        private readonly Dictionary<(object Stream, int System, int Component), Source> _sources =
            new Dictionary<(object, int, int), Source>();
        // The streams that Forget removed. A read that started before that must not bring them back.
        private readonly ConditionalWeakTable<object, object> _forgotten = new ConditionalWeakTable<object, object>();

        // "wall" is the time of the computer clock now, and "now" is the time of the clock that never jumps.
        internal void Hear(ArmHeartbeat beat, DateTime wall, TimeSpan now)
        {
            lock (_gate)
            {
                if (_forgotten.TryGetValue(beat.Stream, out _)) { return; }
                var key = (beat.Stream, beat.System, beat.Component);
                if (_sources.TryGetValue(key, out var source))
                {
                    // The loop and a screen can read at the same time, and the slower one can have the heartbeat before this one. A
                    // larger step back is a change of the computer clock.
                    var back = source.Last.Received - beat.Received;
                    if (back > TimeSpan.Zero && back <= Fresh) { return; }
                    // The same heartbeat again. Two aircraft can also send at the same time.
                    if (back == TimeSpan.Zero && beat.Armed == source.Last.Armed) { source.Last = beat; return; }
                }
                else
                {
                    // A new connection has the old heartbeats of its link object until Mission Planner clears them.
                    if (_sources.Values.Any(old => old.Last.Link == beat.Link && old.Last.System == beat.System &&
                        old.Last.Component == beat.Component && old.Last.Received == beat.Received)) { return; }
                    _sources.Add(key, source = new Source());
                }
                var age = wall - beat.Received;
                source.Heard = now - (age > TimeSpan.Zero ? age : TimeSpan.Zero);
                if (beat.Armed)
                {
                    bool soon = source.Heard - source.Armed <= Fresh;
                    if (!soon && (!source.Shared || source.Heard - source.Armed > Limit)) { source.Returns = 0; }
                    else if (soon && !source.Last.Armed) { source.Returns++; }
                    source.Armed = source.Heard;
                }
                source.Last = beat;
            }
        }

        // "open" has the open streams. A simulation ends with its connection, so nothing of it can still fly.
        internal void Clean(ICollection<object> open, TimeSpan now)
        {
            lock (_gate)
            {
                foreach (var item in _sources.Where(item => now - item.Value.Heard > Limit ||
                    (item.Value.Last.Simulated && !open.Contains(item.Key.Stream))).ToList()) { _sources.Remove(item.Key); }
            }
        }

        // For a connection that NOMAD made and closed itself: its aircraft was a simulation.
        internal void Forget(object stream)
        {
            lock (_gate)
            {
                _forgotten.GetValue(stream, key => key);
                foreach (var key in _sources.Keys.Where(key => key.Stream == stream).ToList()) { _sources.Remove(key); }
            }
        }

        internal void Clear() { lock (_gate) { _sources.Clear(); } }

        // The state of the selected system, and the words when they are not the normal ones. "Others" has what the operator must
        // also know: each different system that is armed or was armed, and a second aircraft with the id of the selected one.
        internal (ArmState State, string Words, ArmState OtherState, string OtherWords) View(int selected, bool selectedOpen,
            ICollection<object> open, TimeSpan now)
        {
            var own = (State: selectedOpen ? ArmState.Unknown : ArmState.None, Words: (string)null);
            var armed = new List<int>(); var old = new List<string>();
            lock (_gate)
            {
                foreach (var system in _sources.Values.GroupBy(source => source.Last.System).OrderBy(system => system.Key))
                {
                    var (state, words) = Judge(system.ToList(), now,
                        stream => system.Key == selected ? selectedOpen : open.Contains(stream));
                    bool other = system.Key != selected;
                    if (!other && state == ArmState.Unknown) { own = (state, words); }
                    else if (!other && state != ArmState.None) { own = (state, null); }
                    else if (state == ArmState.Armed) { armed.Add(system.Key); }
                    if (words != null && (other || state == ArmState.Disarmed)) { old.Add(words); }
                }
            }
            // The state is first, because a small window cuts the end.
            if (armed.Count > 0) { old.Insert(0, (armed.Count == 1 ? "ARMED: system " : "ARMED: systems ") + string.Join(", ", armed)); }
            return (own.State, own.Words, armed.Count > 0 ? ArmState.Armed : old.Count > 0 ? ArmState.Unknown : ArmState.None,
                string.Join(" · ", old));
        }

        // One system from its sources. The words are about an aircraft that was armed when it went silent.
        private static (ArmState State, string Words) Judge(List<Source> sources, TimeSpan now, Func<object, bool> isOpen)
        {
            if (sources.Any(source => source.IsArmed(now))) { return (ArmState.Armed, null); }
            var fresh = sources.Where(source => source.IsFresh(now)).ToList();
            var lost = sources.Where(source => source.WasArmed(now) && !sources.Any(other => other.Ends(source)))
                .OrderByDescending(source => source.Armed).FirstOrDefault();
            if (lost == null) { return (fresh.Count > 0 ? ArmState.Disarmed : ArmState.None, null); }
            var age = (now - lost.Armed).Value;
            string words = "System " + lost.Last.System + " was armed " +
                (age.TotalSeconds < 60 ? (int)age.TotalSeconds + " s" : (int)age.TotalMinutes + " min") + " ago";
            return fresh.Any(source => source.Last.Component == lost.Last.Component) ?
                (ArmState.Disarmed, words + (lost.Shared ? ", two aircraft use this id" : " on another link")) :
                (ArmState.Unknown, words + (isOpen(lost.Last.Stream) ? ", no signal" : ", disconnected"));
        }
    }

    // Reads the links of Mission Planner into the memory. The plugin calls Refresh one time each second, because Mission Planner
    // disposes the NOMAD screen when the operator goes to a different page.
    internal static class ArmReader
    {
        internal static readonly ArmMemory Memory = new ArmMemory();
        private static readonly Stopwatch Clock = Stopwatch.StartNew();

        // The time for the memory. It does not change with the clock of the computer.
        internal static TimeSpan Time => Clock.Elapsed;

        internal static ArmState Now => Read().State;

        // The system that is selected in Mission Planner. The NOMAD profile can have the name of a different aircraft.
        internal static string SelectedSystem => OutputController.CurrentConnection() is MAVLinkInterface connection &&
            FlightSample.IsOpen(connection) && connection.sysidcurrent > 0 ? "System " + connection.sysidcurrent : "";

        internal static void Refresh() => Refresh(OutputController.CurrentConnection());

        internal static (ArmState State, string Words, ArmState OtherState, string OtherWords) Read()
        {
            var selected = OutputController.CurrentConnection();
            var open = Refresh(selected);
            // A log playback has no live aircraft to select.
            return Memory.View(selected == null || IsPlayback(selected) ? 0 : selected.sysidcurrent, FlightSample.IsOpen(selected),
                open, Time);
        }

        // Mission Planner reads the log only while logreadmode is set. An open link with a loaded log is still live.
        private static bool IsPlayback(MAVLinkInterface link) => link.logreadmode ||
            (link.logplaybackfile != null && !FlightSample.IsOpen(link));

        // Returns the open streams.
        private static HashSet<object> Refresh(MAVLinkInterface selected)
        {
            var open = new HashSet<object>();
            // A closed link can have a heartbeat that NOMAD did not read yet.
            foreach (var link in MainV2.Comports.ToArray().Concat(new[] { selected }).Distinct()
                .Where(link => link != null && !IsPlayback(link)))
            {
                object stream = (object)link.BaseStream ?? link;
                if (FlightSample.IsOpen(link)) { open.Add(stream); }
                foreach (var mav in link.MAVlist)
                {
                    if (FlightSample.LastHeartbeat(mav) is var (armed, received))
                    {
                        Memory.Hear(new ArmHeartbeat { Link = link, Stream = stream, System = mav.sysid, Component = mav.compid,
                            Armed = armed, Received = received, Simulated = FlightSample.IsSimulated(mav) }, DateTime.UtcNow, Time);
                    }
                }
            }
            Memory.Clean(open, Time);
            return open;
        }
    }
}
