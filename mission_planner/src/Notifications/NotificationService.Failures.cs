// SPDX-License-Identifier: Apache-2.0
using System;

namespace NOMAD.MissionPlanner
{
    // Notifications of failed NOMAD work. They have their own limit, so the cooldown of the flight alerts stays as it is.
    public partial class NotificationService
    {
        private readonly FailureLimit _failures = new FailureLimit();

        // One failed work has one row: a new report replaces the old one. The row has the text of the base exception,
        // because the text of an AggregateException does not name the cause.
        internal void AddFailure(string work, Exception error, int repeatSeconds)
        {
            if (_failures.Allow(work, error, repeatSeconds, out int count))
            {
                ShowFailure(work, work + " failed" + FailureLimit.Times(count),
                    ErrorText.WithoutFolders(error.GetBaseException().Message));
            }
        }

        // Has no limit of its own: the caller decides when to show the failure again. With Info, the row says that the
        // failure ended, and the toast of the failure closes. Without a toast, only the row changes.
        internal void ShowFailure(string work, string title, string message,
            NotificationSeverity severity = NotificationSeverity.Warning,
            NotificationCategory category = NotificationCategory.System, bool toast = true)
        {
            var notification = new Notification
            {
                Severity = severity, Category = category, Title = title, Message = message, FailedWork = work,
            };
            lock (_lock)
            {
                _notifications.RemoveAll(item => item.FailedWork == work);
                AddRow(notification);
            }
            if (!toast) { NotificationsCleared?.Invoke(this, EventArgs.Empty); return; }
            NotificationAdded?.Invoke(this, new NotificationEventArgs { Notification = notification });
        }

        internal void RemoveFailure(string work)
        {
            lock (_lock) { _notifications.RemoveAll(item => item.FailedWork == work); }
            NotificationsCleared?.Invoke(this, EventArgs.Empty);
        }

        // Call this with _lock. A full list loses its oldest failure first, then its oldest alert that is not open.
        private void AddRow(Notification notification)
        {
            _notifications.Add(notification);
            if (_notifications.Count <= MAX_NOTIFICATIONS) { return; }
            int failure = _notifications.FindIndex(item => item.GivesWay);
            _notifications.RemoveAt(failure >= 0 ? failure : _notifications.FindIndex(item => !item.Open));
        }
    }
}
