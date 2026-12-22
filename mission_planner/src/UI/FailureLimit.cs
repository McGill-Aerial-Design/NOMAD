// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Text.RegularExpressions;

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
            string key = work + "\n" + Cause(error);
            long now = Stopwatch.GetTimestamp();
            lock (_reports)
            {
                bool Within(Report item, int seconds) => now - item.ShownTicks < seconds * Stopwatch.Frequency;
                // An old report without hidden repeats is complete: the next failure is a different event. This also
                // limits the number of texts in the memory.
                foreach (string old in _reports.Where(item => item.Value.Count == item.Value.ShownCount &&
                    !Within(item.Value, WindowSeconds)).Select(item => item.Key).ToList()) { _reports.Remove(old); }
                if (!_reports.TryGetValue(key, out var report)) { _reports[key] = report = new Report(); }
                count = ++report.Count;
                if (count > 1 && Within(report, repeatSeconds)) { return false; }
                report.ShownTicks = now;
                report.ShownCount = count;
                return true;
            }
        }

        // The type, the code, the text without digits, and the deepest NOMAD method with its IL offset. The text separates
        // two throws after a "throw;", which gives them one offset. A digit can change each time, so it does not count.
        private static string Cause(Exception error)
        {
            var cause = error.GetBaseException();
            // An error from a task or a library can have no NOMAD method. Then the nearest wrapper that has one gives it.
            StackFrame frame = null;
            for (var item = error; item != null; item = item == cause ? null : item.InnerException)
            { frame = NomadFrame(item) ?? frame; }
            var method = frame?.GetMethod();
            string text = Regex.Replace(cause.Message ?? "", @"\d", "");
            return cause.GetType().FullName + " " + cause.HResult + " " + text + " " +
                method?.DeclaringType.FullName + "." + method?.Name + " " + frame?.GetILOffset();
        }

        // Without file information, so this does not use the disk.
        private static StackFrame NomadFrame(Exception error) => new StackTrace(error, false).GetFrames()?
            .FirstOrDefault(item => item.GetMethod()?.DeclaringType?.Assembly == typeof(FailureLimit).Assembly);

        internal static string Times(int count) => count == 1 ? "" : " (" + count + " times)";
    }
}
