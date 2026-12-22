// SPDX-License-Identifier: Apache-2.0
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;

namespace NOMAD.MissionPlanner
{
    // Tells the operator if the aircraft is heard. It reads only which links hear the aircraft after each router tick. The
    // choice of the router is not proof: a radio without an aircraft still sends data, and a port can open again silent.
    internal sealed class LinkNotices
    {
        internal const string Work = "Link";
        private const int ToastSeconds = 30;
        // About 8 s of ticks: the first heartbeat of the active link can come after the one of a different link.
        internal const int StartTicks = 32;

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
            // Ticks since a link heard the aircraft for the first time, up to StartTicks.
            internal int Ticks;
            internal Notice Shown;
        }

        // "heard" has the IDs of the links that hear the aircraft. Returns null for the notice when nothing changed.
        internal static (State State, Notice Notice) Next(State old, string active, IReadOnlyCollection<string> heard)
        {
            if (heard.Contains(active))
            {
                if (active == old.Last && !old.Lost) { return (old, null); }
                var notice = old.Last == null || active == old.Last ? new Notice { Title = "Link connected: " + active } :
                    heard.Contains(old.Last) ? new Notice { Title = "Active link: " + active } :
                    new Notice { Warning = true, Title = old.Last + " lost the aircraft", Text = "Active link: " + active };
                return (new State { Last = active, Ticks = StartTicks, Shown = notice }, notice);
            }
            int ticks = old.Ticks == 0 && heard.Count == 0 ? 0 : System.Math.Min(old.Ticks + 1, StartTicks);
            var waiting = new State { Last = old.Last, Lost = old.Lost, Ticks = ticks, Shown = old.Shown };
            string silent = active == LinkType.None ? old.Last : active;
            // The router selects a link again before the next tick when the last link still hears the aircraft.
            if (ticks < StartTicks || (silent != null && heard.Contains(silent))) { return (waiting, null); }
            var lost = new Notice
            {
                Warning = true, Title = "Aircraft not heard" + (silent == null ? "" : " on " + silent),
                Text = heard.Count == 0 ? "No other link has the aircraft." :
                    string.Join(", ", heard) + (heard.Count == 1 ? " has" : " have") + " the aircraft.",
            };
            bool same = old.Lost && old.Shown.Key == lost.Key;
            return (new State { Last = old.Last, Lost = true, Ticks = ticks, Shown = same ? old.Shown : lost }, same ? null : lost);
        }

        private State _state = new State();
        private readonly Dictionary<string, long> _toasts = new Dictionary<string, long>();
        private bool _toastWaits;

        // The row always shows the newest notice. A link that comes and goes opens one toast at most each 30 s for the same
        // text. A warning that is still true after that time gets the toast that it did not get.
        internal void Update(string active, IReadOnlyCollection<string> heard)
        {
            Notice notice;
            (_state, notice) = Next(_state, active, heard);
            if (notice == null && !_toastWaits) { return; }
            var shown = _state.Shown;
            bool toast = shown.Warning && (!_toasts.TryGetValue(shown.Key, out long last) ||
                Stopwatch.GetTimestamp() - last >= ToastSeconds * Stopwatch.Frequency);
            if (notice == null && !toast) { return; }
            if (toast) { _toasts[shown.Key] = Stopwatch.GetTimestamp(); }
            _toastWaits = shown.Warning && !toast;
            NotificationService.Shared?.ShowFailure(Work, shown.Title, shown.Text,
                shown.Warning ? NotificationSeverity.Warning : NotificationSeverity.Info, toast);
        }
    }
}
