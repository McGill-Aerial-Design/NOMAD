// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading.Tasks;

namespace NOMAD.MissionPlanner
{
    // The last line of defense for an event handler, a timer or a queued update. The caller must state what the operator
    // sees: Notify, LogOnly or its own report. Code that shows notifications must use LogOnly.
    internal static class Guard
    {
        private const int RepeatSeconds = 30;
        private const int MaxReports = 200;
        private static readonly Dictionary<string, Report> _reports = new Dictionary<string, Report>();

        private sealed class Report
        {
            internal long LoggedTicks;
            internal int Hidden;
        }

        // Returns false when the work failed or was canceled. "failed" runs for each failure, also when the log hides a
        // repeat, so it can put a control or an output in a safe state. It does not run for canceled work.
        internal static bool Try(string name, Action work, Action<string, Exception> failed)
        {
            try { work(); return true; }
            catch (Exception error) { Handle(name, error, failed); return false; }
        }

        // The same for async work. The report runs in the context of the caller, for example the UI thread.
        internal static async Task<bool> TryAsync(string name, Func<Task> work, Action<string, Exception> failed)
        {
            try { await work().ConfigureAwait(true); return true; }
            catch (Exception error) { Handle(name, error, failed); return false; }
        }

        // The service hides an equal title for 30 s, so a timer that fails gives one notification in that time.
        internal static void Notify(string name, Exception error) => NotificationService.Shared?.AddNotification(
            NotificationSeverity.Warning, NotificationCategory.System, name + " failed", error.Message);

        // Handle already wrote the error to the log.
        internal static void LogOnly(string name, Exception error) { }

        private static void Handle(string name, Exception error, Action<string, Exception> failed)
        {
            bool canceled = error is OperationCanceledException;
            if (ShouldLog(name, error, out int hidden))
            {
                string repeats = hidden == 0 ? "" : " (" + hidden + " more since the last report)";
                if (canceled) { Log.Info(name + " was canceled" + repeats + "."); }
                else { Log.Error(name + " failed" + repeats + ": " + error); }
            }
            if (canceled) { return; }
            // An error in the report goes to the log. LogOnly cannot fail, so this ends after one more level.
            Try(name + " report", () => failed(name, error), LogOnly);
        }

        // False when the same error of the same work is in the log for less than 30 s.
        private static bool ShouldLog(string name, Exception error, out int hidden)
        {
            string key = name + "\n" + error.GetType().FullName + "\n" + error.Message;
            long now = Stopwatch.GetTimestamp();
            hidden = 0;
            lock (_reports)
            {
                if (_reports.TryGetValue(key, out var report))
                {
                    if (now - report.LoggedTicks < RepeatSeconds * Stopwatch.Frequency) { report.Hidden++; return false; }
                    hidden = report.Hidden;
                }
                // Messages that always change must not fill the memory. The counts of old errors are lost here.
                else if (_reports.Count >= MaxReports) { _reports.Clear(); }
                _reports[key] = new Report { LoggedTicks = now };
                return true;
            }
        }
    }
}
