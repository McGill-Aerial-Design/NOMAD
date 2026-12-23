// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
// ============================================================
// NOMAD Notification Toast Overlay
// ============================================================
// Small auto-dismissing popup shown bottom-right of the Mission
// Planner main window for Warning/Critical notifications, so the
// operator sees boundary/battery alerts even when a non-NOMAD page
// (FlightData, FlightPlan, ...) is active. Wired to
// NotificationService.NotificationAdded by the plugin at Init.
// ============================================================

using System;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;
using System.Windows.Forms;

namespace NOMAD.MissionPlanner
{
    internal static class NotificationToast
    {
        private const int TOAST_WIDTH = 340;
        private const int TOAST_HEIGHT = 78; // The smallest height. A toast grows with its text.
        // 11 lines together, and 5 of them at most for the title. The Dashboard has the full text of a longer one.
        private const int MAX_TITLE_HEIGHT = 96, MAX_TEXT_HEIGHT = 208;
        private const int TOAST_MARGIN = 10;
        private const int MAX_VISIBLE = 4;

        private static readonly List<ToastForm> _open = new List<ToastForm>();
        private static NotificationService _service;
        private static Form _mainForm;
        private static long _attachment;

        /// <summary>
        /// Subscribe to a notification service; Warning/Critical notifications
        /// pop a toast anchored to the main form's screen.
        /// </summary>
        public static void Attach(NotificationService service, Form mainForm)
        {
            Detach();
            _service = service;
            _mainForm = mainForm;
            if (_service != null)
            {
                _service.NotificationAdded += OnNotificationAdded;
            }
        }

        public static void Detach()
        {
            System.Threading.Interlocked.Increment(ref _attachment);
            if (_service != null)
            {
                _service.NotificationAdded -= OnNotificationAdded;
                _service = null;
            }
            foreach (var t in _open.ToArray())
            {
                // No later notice needs this one, so only the log needs a failure.
                Guard.Try("Close notice", () => t.Close(), Guard.LogOnly);
            }
            _open.Clear();
            _mainForm = null;
        }

        private static void OnNotificationAdded(object sender, NotificationEventArgs e)
        {
            long attachment = System.Threading.Interlocked.Read(ref _attachment);
            var n = e?.Notification;
            if (n == null || (n.Severity == NotificationSeverity.Info && n.FailedWork == null)) return;

            var form = _mainForm;
            if (form == null || form.IsDisposed || !ReferenceEquals(sender, _service)) return;
            // A notice about a failed notice fails too, so these failures go only to the log. The Dashboard list still
            // has the notification. A queued call needs its own guard.
            Action show = () => Guard.Try("Show notice", () =>
            {
                if (attachment == System.Threading.Interlocked.Read(ref _attachment) &&
                    ReferenceEquals(sender, _service) && ReferenceEquals(form, _mainForm)) { ShowToast(n); }
            }, Guard.LogOnly);
            Guard.Try("Queue notice", () =>
            {
                if (form.InvokeRequired) { form.BeginInvoke(show); }
                else { show(); }
            }, Guard.LogOnly);
        }

        /// <summary>UI thread. Shows one toast at once, without the 30 s limit of the service.</summary>
        internal static void ShowToast(Notification n)
        {
            if (_mainForm == null || _mainForm.IsDisposed) return;

            // One alert and one failed work have one toast: a new report replaces the old one. A warning never closes a critical
            // alert.
            bool critical = n.Severity == NotificationSeverity.Critical;
            _open.Find(t => t.Key == n.Key && (critical || !t.Critical || n.FailedWork != null))?.Close();
            if (n.Severity == NotificationSeverity.Info) { return; }

            // Cap how many stack up. The order is: failed work, the oldest warning, and only for a critical alert the oldest
            // critical one. If nothing can close, the new toast is one more. All of them must fit on the screen.
            var toast = new ToastForm(n);
            int room = Screen.FromControl(_mainForm).WorkingArea.Height - TOAST_MARGIN;
            while (_open.Count >= MAX_VISIBLE ||
                _open.Count > 0 && _open.Append(toast).Sum(t => t.Height + TOAST_MARGIN) > room)
            {
                var oldest = _open.Find(t => t.GivesWay);
                if (oldest == null && !n.GivesWay) { oldest = _open.Find(t => !t.Critical) ?? (critical && _open.Count >= MAX_VISIBLE ? _open[0] : null); }
                if (oldest == null) { break; }
                oldest.Close();
            }

            toast.FormClosed += (s, e) =>
            {
                _open.Remove(toast);
                Reposition();
            };
            _open.Add(toast);
            Reposition();
            toast.Show(_mainForm);
            Reposition(); // size known only after handle creation
        }

        /// <summary>Stack open toasts upward from the bottom-right corner.</summary>
        private static void Reposition()
        {
            if (_mainForm == null || _mainForm.IsDisposed) return;
            var area = Screen.FromControl(_mainForm).WorkingArea;
            int y = area.Bottom - TOAST_MARGIN;
            for (int i = _open.Count - 1; i >= 0; i--)
            {
                var t = _open[i];
                if (t.IsDisposed) continue;
                y -= t.Height + TOAST_MARGIN;
                // More critical alerts than the screen has room for overlap at the top. None of them leaves the screen.
                t.Location = new Point(area.Right - t.Width - TOAST_MARGIN, Math.Max(area.Top, y));
            }
        }

        /// <summary>
        /// Borderless click-to-dismiss popup; never steals focus from the GCS.
        /// </summary>
        [global::MissionPlanner.Utilities.PreventTheming]
        private sealed class ToastForm : Form
        {
            private readonly Timer _dismissTimer;
            internal readonly string Key;
            internal readonly bool GivesWay, Critical;

            protected override bool ShowWithoutActivation => true;

            // The TopMost property cancels ShowWithoutActivation: the toast then takes the keyboard focus.
            protected override CreateParams CreateParams
            {
                get
                {
                    const int WS_EX_TOPMOST = 0x8;
                    var value = base.CreateParams;
                    value.ExStyle |= WS_EX_TOPMOST;
                    return value;
                }
            }

            public ToastForm(Notification n)
            {
                bool critical = n.Severity == NotificationSeverity.Critical;
                Key = n.Key;
                GivesWay = n.GivesWay;
                Critical = critical;

                FormBorderStyle = FormBorderStyle.None;
                StartPosition = FormStartPosition.Manual;
                ShowInTaskbar = false;
                var root = new System.Windows.Controls.Border
                {
                    Background = WpfTheme.Card,
                    BorderBrush = critical ? WpfTheme.Error : WpfTheme.Warning,
                    BorderThickness = new System.Windows.Thickness(5, 1, 1, 1),
                    Padding = new System.Windows.Thickness(9, 6, 8, 4),
                };
                var content = new System.Windows.Controls.DockPanel();
                var mark = new StateMark(16) { Level = critical ? StateLevel.Critical : StateLevel.Warning,
                    Margin = new System.Windows.Thickness(0, 2, NOMADTheme.GAP, 0) };
                System.Windows.Controls.DockPanel.SetDock(mark, System.Windows.Controls.Dock.Left);
                content.Children.Add(mark);
                var words = new System.Windows.Controls.StackPanel();
                content.Children.Add(words);
                var title = new System.Windows.Controls.TextBlock
                {
                    Text = $"{(critical ? "CRITICAL" : "WARNING")} — {n.Title}",
                    FontWeight = System.Windows.FontWeights.Bold,
                    Foreground = WpfTheme.Text,
                    TextWrapping = System.Windows.TextWrapping.Wrap,
                    TextTrimming = System.Windows.TextTrimming.CharacterEllipsis,
                    MaxHeight = MAX_TITLE_HEIGHT,
                };
                var message = new System.Windows.Controls.TextBlock
                {
                    Text = n.Message ?? "", Foreground = WpfTheme.SecondaryText,
                    TextWrapping = System.Windows.TextWrapping.Wrap,
                    TextTrimming = System.Windows.TextTrimming.CharacterEllipsis,
                    MaxHeight = MAX_TEXT_HEIGHT,
                };
                words.Children.Add(title); words.Children.Add(message);
                root.Child = content;
                root.MouseLeftButtonUp += (s, e) => Close();
                Controls.Add(WpfUi.Host(root));
                // The host sets the font, so the measurement comes after it.
                var room = new System.Windows.Size(TOAST_WIDTH, double.PositiveInfinity);
                root.Measure(room);
                message.MaxHeight = MAX_TEXT_HEIGHT - title.DesiredSize.Height;
                // A changed child does not make its parents measure again.
                foreach (var part in new System.Windows.UIElement[] { words, content, root }) { part.InvalidateMeasure(); }
                root.Measure(room);
                Size = new Size(TOAST_WIDTH, Math.Max(TOAST_HEIGHT, (int)Math.Ceiling(root.DesiredSize.Height)));

                _dismissTimer = new Timer { Interval = critical ? 12000 : 7000 };
                _dismissTimer.Tick += (s, e) => Close();
                _dismissTimer.Start();
            }

            protected override void Dispose(bool disposing)
            {
                if (disposing)
                {
                    _dismissTimer?.Stop();
                    _dismissTimer?.Dispose();
                }
                base.Dispose(disposing);
            }
        }
    }
}
