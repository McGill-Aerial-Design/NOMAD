// SPDX-License-Identifier: Apache-2.0
using System.Collections.Generic;
using System.Diagnostics;

namespace NOMAD.MissionPlanner
{
    // Notifications of failed NOMAD work. They have their own limits, so the cooldown of the flight alerts stays as it is.
    public partial class NotificationService
    {
        private const int MAX_CAUSES = 5;

        // The causes that each failed work showed in the last 30 s, oldest first.
        private readonly Dictionary<string, List<FailureCause>> _failures = new Dictionary<string, List<FailureCause>>();

        private sealed class FailureCause
        {
            internal string Message;
            internal long ShownTicks;
            internal int Count;
        }

        // Shows a new cause at once and an equal cause again after repeatSeconds. After 5 causes of one work in 30 s, a new
        // cause also waits for repeatSeconds. An equal cause replaces its row, so repeats cannot push alerts off the list.
        internal void AddFailure(string work, string message, int repeatSeconds)
        {
            var notification = new Notification
            {
                Severity = NotificationSeverity.Warning, Category = NotificationCategory.System,
                Title = work + " failed", Message = message, FailedWork = work,
            };
            lock (_lock)
            {
                long now = Stopwatch.GetTimestamp();
                if (!_failures.TryGetValue(work, out var causes)) { _failures[work] = causes = new List<FailureCause>(); }
                causes.RemoveAll(item => now - item.ShownTicks >= NOTIFICATION_COOLDOWN_SECONDS * Stopwatch.Frequency);
                var cause = causes.Find(item => item.Message == message);
                if (cause != null) { cause.Count++; }
                var last = cause ?? (causes.Count >= MAX_CAUSES ? causes[causes.Count - 1] : null);
                if (last != null && now - last.ShownTicks < repeatSeconds * Stopwatch.Frequency) { return; }
                if (cause == null) { cause = new FailureCause { Message = message, Count = 1 }; } else { causes.Remove(cause); }
                if (causes.Count >= MAX_CAUSES) { causes.RemoveAt(0); }
                cause.ShownTicks = now;
                causes.Add(cause);
                if (cause.Count > 1) { notification.Title += " (" + cause.Count + " times)"; }
                _notifications.RemoveAll(item => item.FailedWork == work && item.Message == message);
                _notifications.Add(notification);
                while (_notifications.Count > MAX_NOTIFICATIONS) { _notifications.RemoveAt(0); }
            }
            NotificationAdded?.Invoke(this, new NotificationEventArgs { Notification = notification });
        }
    }
}
