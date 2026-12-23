// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
// ============================================================
// NOMAD Notification Service
// ============================================================
// Centralized notification system for flight-critical warnings.
// Monitors GPS health, EKF position validity, battery, rangefinder,
// with non-intrusive timestamped alerts.
// ============================================================

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Timers;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    public enum NotificationSeverity
    {
        Info,
        Warning,
        Critical
    }

    public enum NotificationCategory
    {
        GPS,
        VIO,
        OpticalFlow,
        EKF,
        Battery,
        Link,
        System
    }

    public class Notification
    {
        public DateTime Timestamp { get; set; }
        public NotificationSeverity Severity { get; set; }
        public NotificationCategory Category { get; set; }
        public string Title { get; set; }
        public string Message { get; set; }
        public bool IsRead { get; set; }
        public string Id { get; set; }
        // The name of the NOMAD work that failed; null for all other notifications.
        internal string FailedWork { get; set; }
        // The state of this alert did not end. Its row is the first one, and a full list does not drop it.
        internal bool Open { get; set; }
        // The voice and the notice of this open alert come again until the operator acknowledges it.
        internal bool Repeats { get; set; }
        // Each key has one toast.
        internal string Key => FailedWork ?? $"{Category}_{Title}";
        // Failed NOMAD work makes room for the flight alerts. The loss of a link is a flight alert.
        internal bool GivesWay => FailedWork != null && Category != NotificationCategory.Link;

        public Notification()
        {
            Timestamp = DateTime.Now;
            Id = Guid.NewGuid().ToString("N").Substring(0, 8);
        }

        public string TimestampFormatted => Timestamp.ToString("HH:mm:ss");
    }

    public class NotificationEventArgs : EventArgs
    {
        public Notification Notification { get; set; }
    }

    public partial class NotificationService : IDisposable
    {
        /// <summary>
        /// Process-wide instance set by NOMADPlugin at load time. Views should prefer
        /// this over constructing their own so monitoring runs regardless of the tab.
        /// </summary>
        public static NotificationService Shared { get; set; }

        private const int GPS_MIN_SATS_WARNING = 8;
        private const int GPS_MIN_SATS_CRITICAL = 5;
        private const int GPS_START_SECONDS = 30;
        private const double GPS_HDOP_WARNING = 2.0;
        private const double GPS_HDOP_CRITICAL = 4.0;
        private const int RETURN_SECONDS = 3; // For the first message of a critical battery after a return.
        private const int SILENT_SECONDS = AircraftMessages.SILENT_SECONDS;
        private const int MISSED_CHECKS = 5;
        // The voice for the same alert of one aircraft. The alarm of a critical battery that cannot run repeats faster.
        private const int VOICE_SECONDS = 60, CRITICAL_REPEAT_SECONDS = 30;
        private const int NOTIFICATION_COOLDOWN_SECONDS = 30;
        private const int MAX_NOTIFICATIONS = 100;

        private readonly List<Notification> _notifications = new List<Notification>();
        private readonly object _lock = new object();
        private readonly Dictionary<string, long> _lastNotificationTime = new Dictionary<string, long>();
        private Timer _monitorTimer;
        private volatile bool _disposed;
        internal Func<long> Clock = Stopwatch.GetTimestamp; // A test gives its own clock.
        private int _pollGuard;

        private MAVLinkInterface _observedConnection;
        private MAVState _observedMav;
        private CurrentState _observedState;
        private AircraftMessages _messages;
        private long _heardTicks; // The start or the return of this aircraft that the checks know; 0: none.
        // The last known arm state, also in a silence.
        private readonly AircraftRecords _records;
        private long ArmedTicks => _messages == null ? 0 : _records.ArmedTicks(RecordKey); // 0: disarmed.
        private bool Armed => ArmedTicks != 0;
        private (byte, byte) RecordKey => (_messages.Aircraft.System, _messages.Aircraft.Component);
        // The aircraft with the alert "Aircraft Not Heard", until they are back. Two aircraft can have the same system id.
        private readonly HashSet<(MAVLinkInterface Link, byte System, byte Component)> _silentAircraft =
            new HashSet<(MAVLinkInterface Link, byte System, byte Component)>();
        // Why no check runs, if this is told for this selection.
        private enum Outage { None, NotHeard, AlertsOff }
        private Outage _outage;
        private DateTime _lastValidPacket;
        private long _packetTicks; // The last packet for Mission Planner.
        private int _missedChecks; // Checks for which only Mission Planner got packets.
        private int _lastEkfPositionValidity = -1;
        private int _lastGpsFix = -1;
        private bool _gpsSeen;
        private int _noSatellites;
        private long _observedTicks;
        private readonly Dictionary<int, int> _lastBatterySeverity = new Dictionary<int, int>();
        // The alarms that cannot run and the outage, by title, with the arming for which it was told. One bit for each battery:
        // Critical for the row, Spoken for the voice.
        private readonly Dictionary<string, (long Arming, int Critical, int Spoken)> _stoppedAlarms =
            new Dictionary<string, (long Arming, int Critical, int Spoken)>();
        // The titles of the open alerts that the operator acknowledged. Use it with _lock.
        private readonly HashSet<string> _acknowledged = new HashSet<string>();
        // The last voice for each title. A critical phrase has its own time, so a warning before it does not delay it.
        private readonly Dictionary<((MAVLinkInterface Link, byte System, byte Component) Aircraft, string Title, bool Critical),
            long> _voiceTicks = new Dictionary<((MAVLinkInterface, byte, byte), string, bool), long>();
        private readonly Dictionary<int, long> _lastBatterySpeechTicks = new Dictionary<int, long>();
        private readonly Dictionary<int, int> _lastSpokenSeverity = new Dictionary<int, int>();
        private static readonly TimeSpan BatterySpeechInterval = TimeSpan.FromSeconds(10);

        public event EventHandler<NotificationEventArgs> NotificationAdded;
        public event EventHandler NotificationsCleared;

        public IReadOnlyList<Notification> Notifications
        {
            get
            {
                lock (_lock)
                {
                    return _notifications.AsEnumerable().Reverse().ToList();
                }
            }
        }

        public int UnreadCount
        {
            get
            {
                lock (_lock)
                {
                    return _notifications.Count(n => !n.IsRead);
                }
            }
        }

        // True if this message of the aircraft came and is not old. After a change of the selected aircraft, the messages are
        // those of the old one until the next check.
        internal bool IsNew(MAVLinkInterface link, MAVState mav, uint message) =>
            _messages is AircraftMessages messages && messages.Aircraft.Equals((link, mav.sysid, mav.compid)) && messages.IsNew(message);

        public bool IsMonitoring { get; private set; }

        public NotificationService() { _records = new AircraftRecords(() => Clock()); }

        public void StartMonitoring(int intervalMs = 1000)
        {
            if (IsMonitoring) return;

            _monitorTimer = new Timer(intervalMs);
            _monitorTimer.Elapsed += MonitorTimer_Elapsed;
            _monitorTimer.AutoReset = true;
            _monitorTimer.Start();
            IsMonitoring = true;

            AddNotification(NotificationSeverity.Info, NotificationCategory.System,
                "Monitoring Started", "Notification service is now active");
        }

        public void StopMonitoring()
        {
            if (!IsMonitoring) return;

            _monitorTimer?.Stop();
            _monitorTimer?.Dispose();
            _monitorTimer = null;
            IsMonitoring = false;
        }

        // Returns false when the cooldown dropped the notification. The cooldown is for a state that stays; atOnce is for a
        // change that the operator must see each time. In the cooldown, such a change replaces its row, so a value that changes
        // each second does not push the other alerts out of the list. Only a critical alert replaces a critical row.
        // open: the state stays until CloseRows. Its repeat replaces its row.
        public bool AddNotification(NotificationSeverity severity, NotificationCategory category, string title, string message,
            bool atOnce = false, bool open = false, bool repeats = false)
        {
            var notification = new Notification
            {
                Severity = severity,
                Category = category,
                Title = title,
                Message = message,
                Open = open,
                Repeats = repeats
            };

            string key = notification.Key;
            lock (_lock)
            {
                long now = Clock();
                bool cooling = _lastNotificationTime.TryGetValue(key, out long last) &&
                    (now - last) / (double)Stopwatch.Frequency < NOTIFICATION_COOLDOWN_SECONDS;
                if (cooling && !atOnce) { return false; }
                // A click on the old row does not count for the new one.
                if (open) { _notifications.RemoveAll(item => item.Open && item.Key == key); _acknowledged.Remove(title); }
                int row = cooling ? _notifications.FindLastIndex(item => item.Key == key &&
                    (severity == NotificationSeverity.Critical || item.Severity != NotificationSeverity.Critical)) : -1;
                if (row >= 0) { _notifications.RemoveAt(row); }
                AddRow(notification);
                if (!cooling) { _lastNotificationTime[key] = now; }
            }

            NotificationAdded?.Invoke(this, new NotificationEventArgs { Notification = notification });
            return true;
        }

        public void MarkAllRead()
        {
            lock (_lock)
            {
                foreach (var notification in _notifications)
                    notification.IsRead = true;
            }
        }

        // For this event only: the end of the alert, a new arming, the return of the aircraft or a different critical battery
        // starts the repeat again.
        internal void Acknowledge(Notification row)
        {
            lock (_lock)
            {
                // A repeat replaced the row while its old button was still on the screen.
                if (!row.Open || !row.Repeats || !_notifications.Contains(row)) { return; }
                _acknowledged.Add(row.Title);
                row.Repeats = false;
                row.IsRead = true;
                row.Message += $" Acknowledged at {DateTime.Now:HH:mm:ss}.";
            }
            NotificationsCleared?.Invoke(this, EventArgs.Empty);
        }

        public void ClearAll()
        {
            lock (_lock)
            {
                _notifications.Clear();
            }
            NotificationsCleared?.Invoke(this, EventArgs.Empty);
        }

        private string GetGpsFixName(int fix)
        {
            return fix switch
            {
                0 => "No GPS",
                1 => "No Fix",
                2 => "2D Fix",
                3 => "3D Fix",
                4 => "DGPS",
                5 => "RTK Float",
                6 => "RTK Fixed",
                _ => "Unknown"
            };
        }

        public void Dispose()
        {
            if (_disposed) return;
            _disposed = true;
            StopMonitoring();
            _records.Dispose();
        }
    }
}
