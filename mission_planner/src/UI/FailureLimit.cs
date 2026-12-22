// SPDX-License-Identifier: Apache-2.0
using System.Collections.Generic;
using System.Diagnostics;

namespace NOMAD.MissionPlanner
{
    // Limits the reports of work that fails again and again. The log and the notifications each have one.
    internal sealed class FailureLimit
    {
        internal const int WindowSeconds = 30;
        private const int MaxCauses = 5;

        // The last causes that each work reported, oldest first.
        private readonly Dictionary<string, List<Cause>> _works = new Dictionary<string, List<Cause>>();

        private sealed class Cause
        {
            internal string Text;
            internal long ShownTicks;
            internal int Count;
            internal int ShownCount;
        }

        // True for a new cause at once, and for an equal cause again after repeatSeconds. After 5 causes of one work in
        // 30 s, a new cause also waits for repeatSeconds. "count" is the number of equal failures, with the hidden ones.
        internal bool Allow(string work, string text, int repeatSeconds, out int count)
        {
            long now = Stopwatch.GetTimestamp();
            bool Within(Cause item, int seconds) => now - item.ShownTicks < seconds * Stopwatch.Frequency;
            lock (_works)
            {
                if (!_works.TryGetValue(work, out var causes)) { _works[work] = causes = new List<Cause>(); }
                var cause = causes.Find(item => item.Text == text);
                var last = cause ?? (causes.Count == MaxCauses && Within(causes[0], WindowSeconds) ? causes[MaxCauses - 1] : null);
                if (cause == null) { cause = new Cause { Text = text }; }
                // An old failure without repeats is a different event.
                else if (cause.Count == cause.ShownCount && !Within(cause, WindowSeconds)) { cause.Count = 0; }
                count = ++cause.Count;
                if (last != null && Within(last, repeatSeconds)) { return false; }
                causes.Remove(cause);
                if (causes.Count == MaxCauses) { causes.RemoveAt(0); }
                cause.ShownTicks = now;
                cause.ShownCount = count;
                causes.Add(cause);
                return true;
            }
        }

        internal static string Times(int count) => count == 1 ? "" : " (" + count + " times)";
    }
}
