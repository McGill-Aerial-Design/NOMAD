// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System;
using System.Linq;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;

namespace NOMAD.MissionPlanner
{
    // A Dashboard card. Its owner disposes it: WinForms does not dispose WPF children.
    public class NotificationPanel : Border, IDisposable
    {
        private bool _disposed;
        private readonly NotificationService _notificationService;
        private readonly StackPanel _notificationListPanel = new StackPanel();
        private readonly TextBlock _lblUnreadCount = new TextBlock();

        public NotificationPanel(NotificationService notificationService)
        {
            _notificationService = notificationService ?? throw new ArgumentNullException(nameof(notificationService));
            var root = new DockPanel();
            var header = new DockPanel { Margin = new Thickness(0, 0, 0, NOMADTheme.GAP) };
            DockPanel.SetDock(header, System.Windows.Controls.Dock.Top);
            var clear = WpfUi.Action("Clear", () => _notificationService.ClearAll());
            clear.Margin = new Thickness(0);
            DockPanel.SetDock(clear, System.Windows.Controls.Dock.Right);
            header.Children.Add(clear);
            var title = new StackPanel { Orientation = Orientation.Horizontal, VerticalAlignment = VerticalAlignment.Center };
            title.Children.Add(WpfUi.CardTitle("Notifications"));
            _lblUnreadCount.Margin = new Thickness(8, 0, 0, 0);
            _lblUnreadCount.Padding = new Thickness(5, 1, 5, 1);
            _lblUnreadCount.Foreground = WpfTheme.Text;
            _lblUnreadCount.Background = WpfTheme.Hover;
            title.Children.Add(_lblUnreadCount);
            header.Children.Add(title);
            root.Children.Add(header);
            root.Children.Add(new ScrollViewer
            {
                VerticalScrollBarVisibility = ScrollBarVisibility.Auto,
                HorizontalScrollBarVisibility = ScrollBarVisibility.Disabled,
                Content = _notificationListPanel,
            });
            SetResourceReference(StyleProperty, "NomadCard");
            Child = root;
            _notificationService.NotificationAdded += OnNotificationAdded;
            _notificationService.NotificationsCleared += OnNotificationsCleared;
            RefreshNotificationList();
        }

        private void OnNotificationAdded(object sender, NotificationEventArgs e) => RefreshNotificationList();
        private void OnNotificationsCleared(object sender, EventArgs e) => RefreshNotificationList();

        // The service raises its events on any thread.
        public void RefreshNotificationList()
        {
            if (!Dispatcher.CheckAccess())
            {
                Dispatcher.BeginInvoke(new Action(RefreshNotificationList));
                return;
            }
            if (_disposed) { return; }
            _notificationListPanel.Children.Clear();
            // Open alerts come first and failed NOMAD work comes last, so an alert stays in the 50 rows. OrderBy keeps the time
            // order.
            var rows = _notificationService.Notifications.OrderBy(item => item.Open ? 0 : item.GivesWay ? 2 : 1).Take(50);
            foreach (var notification in rows)
            {
                _notificationListPanel.Children.Add(CreateItem(notification));
            }
            UpdateUnreadCount();
        }

        public void MarkAllAsRead()
        {
            _notificationService.MarkAllRead();
            UpdateUnreadCount();
        }

        private FrameworkElement CreateItem(Notification notification)
        {
            var severity = notification.Severity == NotificationSeverity.Critical ? WpfTheme.Error :
                notification.Severity == NotificationSeverity.Warning ? WpfTheme.Warning : WpfTheme.Info;
            var row = new DockPanel { Background = WpfTheme.Input, Margin = new Thickness(0, 0, 0, 2),
                Tag = notification, Cursor = System.Windows.Input.Cursors.Hand };
            var bar = new Border { Width = 4, Background = severity, Margin = new Thickness(0, 0, 8, 0) };
            DockPanel.SetDock(bar, System.Windows.Controls.Dock.Left);
            row.Children.Add(bar);
            var meta = new StackPanel { Width = 58, Margin = new Thickness(0, 6, 6, 6) };
            DockPanel.SetDock(meta, System.Windows.Controls.Dock.Left);
            meta.Children.Add(new TextBlock { Text = notification.Category.ToString(), Foreground = WpfTheme.Text,
                FontWeight = FontWeights.Bold, TextTrimming = TextTrimming.CharacterEllipsis });
            meta.Children.Add(new TextBlock { Text = notification.TimestampFormatted, Foreground = WpfTheme.SecondaryText,
                FontSize = NOMADTheme.TEXT_META });
            row.Children.Add(meta);
            var content = new StackPanel { Margin = new Thickness(0, 6, 8, 6) };
            content.Children.Add(new TextBlock { Text = notification.Title ?? "", Foreground = WpfTheme.Text,
                FontWeight = FontWeights.Bold, TextWrapping = TextWrapping.Wrap });
            content.Children.Add(new TextBlock { Text = notification.Message ?? "", Foreground = WpfTheme.SecondaryText,
                TextWrapping = TextWrapping.Wrap });
            if (notification.Repeats)
            {
                var acknowledge = WpfUi.Action("Acknowledge", () => _notificationService.Acknowledge(notification.Title));
                acknowledge.HorizontalAlignment = HorizontalAlignment.Left;
                acknowledge.Margin = new Thickness(0, 6, 0, 0);
                content.Children.Add(acknowledge);
            }
            row.Children.Add(content);
            row.MouseLeftButtonUp += (sender, args) => { notification.IsRead = true; UpdateUnreadCount(); };
            return row;
        }

        private void UpdateUnreadCount()
        {
            int count = _notificationService.UnreadCount;
            _lblUnreadCount.Text = count > 99 ? "99+" : count.ToString();
            _lblUnreadCount.Visibility = count > 0 ? Visibility.Visible : Visibility.Collapsed;
        }

        public void Dispose()
        {
            _disposed = true;
            _notificationService.NotificationAdded -= OnNotificationAdded;
            _notificationService.NotificationsCleared -= OnNotificationsCleared;
        }
    }
}
