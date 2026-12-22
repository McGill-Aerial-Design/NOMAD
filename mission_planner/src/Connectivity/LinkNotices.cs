// SPDX-License-Identifier: Apache-2.0
using System.Collections.Generic;
using System.Linq;

namespace NOMAD.MissionPlanner
{
    // Tells the operator if the aircraft is heard. It reads only which links hear the aircraft after each router tick. The
    // choice of the router is not proof: a radio without an aircraft still sends data, and a port can open again silent.
    internal sealed class LinkNotices
    {
        internal const string Work = "Link";
        // The first heartbeat of the active link can come after the one of a different link. If it does not come, the router
        // changes the link after its reconnect delay, so this wait is one second longer.
        internal static readonly int StartTicks = TicksOfStart(MAVLinkConnectionManager.BuildRouterConfig(
            new MAVLinkConnectionManager.ConnectionConfig()));

        private static int TicksOfStart(GroundLinkRouter.RouterConfig config) =>
            (config.PreferredLinkReconnectDelaySec + 1) * 1000 / config.StatsTickMs;

        internal sealed class Notice
        {
            internal bool Warning;
            internal string Title = "", Text = "";
            internal string Key => Title + "\n" + Text;
        }

        internal sealed class State
        {
            // The link that was the last one with the aircraft while it was active; null before the first.
            internal string Last;
            internal bool Lost;
            // The link that lost the aircraft while it was active, until it is active again. Back: it hears the aircraft again.
            internal string Gone;
            internal bool Back;
            // Ticks since a link heard the aircraft for the first time, up to StartTicks.
            internal int Ticks;
            internal Notice Shown;
        }

        // "heard" has the IDs of the links that hear the aircraft. Returns null for the notice when nothing changed.
        internal static (State State, Notice Notice) Next(State old, string active, IReadOnlyCollection<string> heard)
        {
            if (heard.Contains(active))
            {
                bool back = old.Gone != null && heard.Contains(old.Gone);
                bool changed = active != old.Last;
                if (!changed && !old.Lost && back == old.Back) { return (old, null); }
                // The active link changed because of a loss, or the link that came back is lost again.
                string loser = changed ? (old.Last != null && !heard.Contains(old.Last) ? old.Last : null) :
                    !old.Lost && old.Back ? old.Gone : null;
                var notice = loser != null ?
                    new Notice { Warning = true, Title = loser + " lost the aircraft", Text = "Active link: " + active } :
                    new Notice { Title = (old.Last == null || (old.Lost && !changed) ? "Link connected: " : "Active link: ") + active };
                string gone = loser ?? (old.Gone == active ? null : old.Gone);
                return (new State { Last = active, Gone = gone, Back = gone != null && heard.Contains(gone),
                    Ticks = StartTicks, Shown = notice }, notice);
            }
            int ticks = old.Ticks == 0 && heard.Count == 0 ? 0 : System.Math.Min(old.Ticks + 1, StartTicks);
            var waiting = new State { Last = old.Last, Lost = old.Lost, Gone = old.Gone, Back = old.Back,
                Ticks = ticks, Shown = old.Shown };
            // Without a heartbeat, the router can select a link that never had the aircraft, only to announce itself.
            string silent = active == LinkType.None || (heard.Count == 0 && old.Last != null) ? old.Last : active;
            // The router selects a link again before the next tick when the last link still hears the aircraft.
            if (ticks < StartTicks || (silent != null && heard.Contains(silent))) { return (waiting, null); }
            var lost = new Notice
            {
                Warning = true, Title = "Aircraft not heard" + (silent == null ? "" : " on " + silent),
                Text = heard.Count == 0 ? "No other link has the aircraft." :
                    string.Join(", ", heard) + (heard.Count == 1 ? " has" : " have") + " the aircraft.",
            };
            bool same = old.Lost && old.Shown.Key == lost.Key;
            return (new State { Last = old.Last, Lost = true, Gone = old.Gone, Back = old.Back, Ticks = ticks,
                Shown = same ? old.Shown : lost }, same ? null : lost);
        }

        private State _state = new State();

        // Each new loss opens the toast again. The new toast replaces the old one, and a recovery closes it.
        internal void Update(string active, IReadOnlyCollection<string> heard)
        {
            Notice notice;
            (_state, notice) = Next(_state, active, heard);
            if (notice == null) { return; }
            NotificationService.Shared?.ShowFailure(Work, notice.Title, notice.Text,
                notice.Warning ? NotificationSeverity.Warning : NotificationSeverity.Info, NotificationCategory.Link);
        }
    }
}
