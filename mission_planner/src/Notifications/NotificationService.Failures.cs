// SPDX-License-Identifier: Apache-2.0
namespace NOMAD.MissionPlanner
{
    // Notifications of failed NOMAD work. They have their own limit, so the cooldown of the flight alerts stays as it is.
    public partial class NotificationService
    {
        private readonly FailureLimit _failures = new FailureLimit();

        // One failed work has one row: a new report replaces the old one.
        internal void AddFailure(string work, string message, int repeatSeconds)
        {
            if (!_failures.Allow(work, message, repeatSeconds, out int count)) { return; }
            var notification = new Notification
            {
                Severity = NotificationSeverity.Warning, Category = NotificationCategory.System,
                Title = work + " failed" + FailureLimit.Times(count), Message = message, FailedWork = work,
            };
            lock (_lock)
            {
                _notifications.RemoveAll(item => item.FailedWork == work);
                AddRow(notification);
            }
            NotificationAdded?.Invoke(this, new NotificationEventArgs { Notification = notification });
        }

        // Call this with _lock. A full list loses its oldest failure first, then its oldest alert.
        private void AddRow(Notification notification)
        {
            _notifications.Add(notification);
            if (_notifications.Count <= MAX_NOTIFICATIONS) { return; }
            int failure = _notifications.FindIndex(item => item.FailedWork != null);
            _notifications.RemoveAt(failure < 0 ? 0 : failure);
        }
    }
}
