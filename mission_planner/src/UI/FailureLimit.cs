// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;

namespace NOMAD.MissionPlanner
{
    // Limits the reports of work that fails again and again. The log and the notifications each have one.
    internal sealed class FailureLimit
    {
        internal const int WindowSeconds = 30;

        private readonly Dictionary<string, Report> _reports = new Dictionary<string, Report>();

        private sealed class Report
        {
            internal long ShownTicks;
            internal int Count;
            internal int ShownCount;
        }

        // True for a new cause at once, and for an equal cause again after repeatSeconds. "count" is the number of equal
        // failures, with the hidden ones.
        internal bool Allow(string work, Exception error, int repeatSeconds, out int count)
        {
            string key = work + "\n" + Cause(error.GetBaseException());
            long now = Stopwatch.GetTimestamp();
            lock (_reports)
            {
                if (!_reports.TryGetValue(key, out var report)) { _reports[key] = report = new Report(); }
                bool Within(int seconds) => report.ShownCount > 0 && now - report.ShownTicks < seconds * Stopwatch.Frequency;
                // An old failure without repeats is a different event.
                if (report.Count == report.ShownCount && !Within(WindowSeconds)) { report.Count = 0; }
                count = ++report.Count;
                if (Within(repeatSeconds)) { return false; }
                report.ShownTicks = now;
                report.ShownCount = count;
                return true;
            }
        }

        // The type, the code, and the deepest NOMAD method with its IL offset, which separates two throws of one method.
        // Not the text, which can contain a number that changes. No file information, so this does not use the disk.
        private static string Cause(Exception error)
        {
            var frame = new StackTrace(error, false).GetFrames()?
                .FirstOrDefault(item => item.GetMethod()?.DeclaringType?.Assembly == typeof(FailureLimit).Assembly);
            var method = frame?.GetMethod();
            return error.GetType().FullName + " " + error.HResult + " " + method?.DeclaringType.FullName + "." + method?.Name +
                " " + frame?.GetILOffset();
        }

        internal static string Times(int count) => count == 1 ? "" : " (" + count + " times)";
    }
}
