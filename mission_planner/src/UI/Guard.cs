// SPDX-License-Identifier: Apache-2.0
using System;
using System.Threading.Tasks;

namespace NOMAD.MissionPlanner
{
    // The last line of defense for an event handler, a timer or a queued update. The caller must state what the operator
    // sees: Notify, NotifyClick, LogOnly or its own report. Code that shows notifications must use LogOnly.
    internal static class Guard
    {
        private static readonly FailureLimit _logged = new FailureLimit();

        // Returns false when the work failed. "failed" runs for each failure, also when the log hides a repeat, so it can
        // put a control or an output in a safe state. A timeout can arrive as a cancellation, so that is a failure too.
        // An owner that cancels its own work catches that itself, with a "when" on its token.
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

        // For a timer or a queued update: an equal cause at most one time in 30 s, and a new cause at once.
        internal static void Notify(string name, Exception error) =>
            NotificationService.Shared?.AddFailure(name, error, FailureLimit.WindowSeconds);

        // For a click. An equal cause in the same second has its notification on the screen already.
        internal static void NotifyClick(string name, Exception error) =>
            NotificationService.Shared?.AddFailure(name, error, 1);

        // Handle writes the error to the log.
        internal static void LogOnly(string name, Exception error) { }

        private static void Handle(string name, Exception error, Action<string, Exception> failed)
        {
            // The report comes first, because it can put an output in a safe state. An error in the report goes to the log.
            // LogOnly cannot fail, so this ends after one more level.
            Try(name + " report", () => failed(name, error), LogOnly);
            if (_logged.Allow(name, error, FailureLimit.WindowSeconds, out int count))
            { Log.Error(name + " failed" + FailureLimit.Times(count), error); }
        }
    }
}
