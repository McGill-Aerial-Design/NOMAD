// SPDX-License-Identifier: Apache-2.0
// Only for the A/B soak of the throwaway branch soak-hold: counts the thread starts of the sender in one case.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Reflection;
using System.Threading;

internal static class SoakProbe
{
    private const BindingFlags Hidden = BindingFlags.Instance | BindingFlags.NonPublic;
    private static readonly List<(long At, double Ms)> Starts = new List<(long, double)>();
    private static bool _watched;

    // Main sends on the thread pool: its sender has no start to count.
    internal static void Watch(object follow)
    {
        object sender = follow.GetType().GetField("_output", Hidden).GetValue(follow);
        var field = sender.GetType().GetField("_start", Hidden);
        if (field == null) { return; }
        _watched = true;
        var start = (Action<Thread>)field.GetValue(sender);
        field.SetValue(sender, (Action<Thread>)(thread =>
        {
            long before = Stopwatch.GetTimestamp();
            start(thread);
            double ms = (Stopwatch.GetTimestamp() - before) * 1000.0 / Stopwatch.Frequency;
            lock (Starts) { Starts.Add((before, ms)); }
        }));
    }

    internal static string Json(long caseStart)
    {
        lock (Starts)
        {
            var slow = Starts.Where(start => start.Ms > 20).Select(start => "[" + Offset(start.At, caseStart) + "," +
                Number(start.Ms) + "]");
            return "\"starts\":" + (_watched ? Starts.Count.ToString() : "null") + ",\"longest_start_ms\":" +
                (Starts.Count == 0 ? "null" : Number(Starts.Max(start => start.Ms))) + ",\"slow_starts\":[" +
                string.Join(",", slow) + "]";
        }
    }

    internal static string Offset(long ticks, long from) => ((ticks - from) * 1000 / Stopwatch.Frequency).ToString();
    internal static string Number(double value) =>
        value.ToString("0.0", System.Globalization.CultureInfo.InvariantCulture);
}
