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
            // The link that lost the aircraft while it was active, until it is active again. BackTicks: how long it hears the
            // aircraft again, up to StartTicks. Only then it is back, so a link that comes and goes has one warning.
            internal string Gone;
            internal int BackTicks;
            // Ticks since a link heard the aircraft for the first time, up to StartTicks.
            internal int Ticks;
            internal Notice Shown;

            internal State Copy() => (State)MemberwiseClone();
        }

        // "heard" has the IDs of the links that hear the aircraft. "name" gives the name of an ID for the texts; two links can
        // have the same name. Returns null for the notice when nothing changed.
        internal static (State State, Notice Notice) Next(State old, string active, IReadOnlyCollection<string> heard,
            System.Func<string, string> name = null)
        {
            name = name ?? (id => id);
            int backTicks = old.Gone == null || !heard.Contains(old.Gone) ? 0 : System.Math.Min(old.BackTicks + 1, StartTicks);
            var waiting = old.Copy();
            waiting.BackTicks = backTicks;
            if (heard.Contains(active))
            {
                bool changed = active != old.Last, wasBack = old.BackTicks == StartTicks, isBack = backTicks == StartTicks;
                if (!changed && !old.Lost && isBack == wasBack) { return (waiting, null); }
                // The active link changed because of a loss, or the link that came back is lost again.
                string loser = changed ? (old.Last != null && !heard.Contains(old.Last) ? old.Last : null) :
                    !old.Lost && wasBack ? old.Gone : null;
                var notice = loser != null ?
                    new Notice { Warning = true, Title = "Link lost: " + name(loser), Text = "Active link: " + name(active) } :
                    new Notice { Title = (old.Last == null || (old.Lost && !changed) ? "Link connected: " : "Active link: ") + name(active) };
                string gone = loser ?? (old.Gone == active ? null : old.Gone);
                bool returned = gone != null && heard.Contains(gone);
                if (loser == null && gone != null && !returned) { notice.Text = name(gone) + " still does not hear the aircraft."; }
                return (new State { Last = active, Gone = gone, BackTicks = returned ? StartTicks : 0,
                    Ticks = StartTicks, Shown = notice }, notice);
            }
            int ticks = old.Ticks == 0 && heard.Count == 0 ? 0 : System.Math.Min(old.Ticks + 1, StartTicks);
            waiting.Ticks = ticks;
            // Without a heartbeat, the router can select a link that never had the aircraft, only to announce itself.
            string silent = active == LinkType.None || (heard.Count == 0 && old.Last != null) ? old.Last : active;
            // The router selects a link again before the next tick when the last link still hears the aircraft.
            if (ticks < StartTicks || (silent != null && heard.Contains(silent))) { return (waiting, null); }
            var lost = new Notice
            {
                Warning = true, Title = "Aircraft not heard" + (silent == null ? "" : " on " + name(silent)),
                Text = heard.Count == 0 ? "No other link has the aircraft." :
                    string.Join(", ", heard.Select(name)) + (heard.Count == 1 ? " has" : " have") + " the aircraft.",
            };
            bool same = old.Lost && old.Shown.Key == lost.Key;
            waiting.Lost = true;
            if (!same) { waiting.Shown = lost; }
            return (waiting, same ? null : lost);
        }

        private State _state;

        // expected: the operator selected this aircraft, so the first notice does not wait until a link hears it.
        internal LinkNotices(bool expected = false) { _state = new State { Ticks = expected ? 1 : 0 }; }

        // Each new loss opens the toast again. The new toast replaces the old one, and a recovery closes it.
        internal void Update(string active, IReadOnlyCollection<string> heard, System.Func<string, string> name = null)
        {
            Notice notice;
            (_state, notice) = Next(_state, active, heard, name);
            if (notice == null) { return; }
            NotificationService.Shared?.ShowFailure(Work, notice.Title, notice.Text,
                notice.Warning ? NotificationSeverity.Warning : NotificationSeverity.Info, NotificationCategory.Link);
        }
    }
}
