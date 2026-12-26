// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System;
using System.Collections.Generic;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using Forms = System.Windows.Forms;

namespace NOMAD.MissionPlanner
{
    public class LinkHealthPanel : Forms.UserControl
    {
        private readonly IRouterStatusProvider _provider;
        private readonly Forms.Timer _refresh;
        private readonly Dictionary<string, LinkCard> _cards = new Dictionary<string, LinkCard>();
        private readonly TextBlock _active = WpfUi.Text("Active: —"), _status = WpfUi.Text("Router: …"),
            _endpoint = WpfUi.Text(""), _copied = WpfUi.Text(""), _override = WpfUi.Text("");
        private readonly WrapPanel _links = new WrapPanel();
        private readonly ListBox _log = new ListBox();
        private readonly Button _release;

        public LinkHealthPanel(IRouterStatusProvider connectionManager, NOMADConfig config)
        {
            _provider = connectionManager ?? throw new ArgumentNullException(nameof(connectionManager));
            if (config == null) throw new ArgumentNullException(nameof(config));
            Dock = Forms.DockStyle.Fill;
            var root = new Grid();
            root.RowDefinitions.Add(new RowDefinition { Height = GridLength.Auto });
            root.RowDefinitions.Add(new RowDefinition());
            root.RowDefinitions.Add(new RowDefinition { Height = new GridLength(190) });
            var header = new StackPanel();
            header.Children.Add(WpfUi.Section("MAVLink Link Status")); header.Children.Add(_active); header.Children.Add(_status);
            var endpointRow = new WrapPanel(); endpointRow.Children.Add(_endpoint);
            endpointRow.Children.Add(WpfUi.Action("Copy", CopyEndpoint)); endpointRow.Children.Add(_copied);
            header.Children.Add(endpointRow);
            var headerCard = WpfUi.Card(header); headerCard.Margin = new Thickness(0, 0, 0, 8); root.Children.Add(headerCard);
            var scroll = new ScrollViewer { Content = _links, VerticalScrollBarVisibility = ScrollBarVisibility.Auto };
            Grid.SetRow(scroll, 1); root.Children.Add(scroll);
            var bottom = new Grid(); bottom.ColumnDefinitions.Add(new ColumnDefinition()); bottom.ColumnDefinitions.Add(new ColumnDefinition());
            var settings = new WrapPanel();
            _release = WpfUi.Action("Release override", () => _provider.SwitchToLink(LinkType.None));
            settings.Children.Add(_release); settings.Children.Add(_override);
            var settingsCard = WpfUi.Card(settings); settingsCard.Margin = new Thickness(0, 4, 4, 0); bottom.Children.Add(settingsCard);
            var logPanel = new DockPanel();
            var logHeader = new DockPanel { Margin = new Thickness(0, 0, 0, NOMADTheme.GAP) };
            var clear = WpfUi.Action("Clear", () => _log.Items.Clear()); DockPanel.SetDock(clear, System.Windows.Controls.Dock.Right);
            clear.Margin = new Thickness(0);
            logHeader.Children.Add(clear); logHeader.Children.Add(WpfUi.CardTitle("Failover log"));
            DockPanel.SetDock(logHeader, System.Windows.Controls.Dock.Top); logPanel.Children.Add(logHeader); logPanel.Children.Add(_log);
            var logCard = WpfUi.Card(logPanel); logCard.Margin = new Thickness(4, 4, 0, 0);
            Grid.SetColumn(logCard, 1); bottom.Children.Add(logCard); Grid.SetRow(bottom, 2); root.Children.Add(bottom);
            Controls.Add(WpfUi.Host(root));
            _provider.LinkStatusChanged += OnLinkStatusChanged; _provider.FailoverOccurred += OnFailoverOccurred;
            _provider.ActiveLinkChanged += OnActiveLinkChanged; _provider.LogMessage += OnLogMessage;
            _refresh = new Forms.Timer { Interval = Math.Max(200, config.LinkMonitorInterval) };
            _refresh.Tick += (s, e) => RefreshAll(); _refresh.Start(); RefreshAll();
        }

        private void OnLinkStatusChanged(object sender, LinkStatusChangedEventArgs e) => UiAsync.RunSync(this, RefreshAll, "Link status");
        private void OnFailoverOccurred(object sender, FailoverEventArgs e) => UiAsync.RunSync(this,
            () => AppendLog(e.Timestamp.ToLocalTime(),
                $"{_provider.LinkName(e.FromLink)} → {_provider.LinkName(e.ToLink)}   {e.Reason}"), "Link failover log");
        private void OnActiveLinkChanged(object sender, string link) => UiAsync.RunSync(this, RefreshAll, "Link status");
        private void OnLogMessage(object sender, string message) => UiAsync.RunSync(this,
            () => AppendLog(DateTime.Now, message), "Link log");

        private void RefreshAll() => Guard.Try("Link status", ShowLinks, (name, error) =>
        {
            _active.Text = "Active: unavailable"; _active.Foreground = WpfTheme.Warning;
            _status.Text = "Link status is not updated: " + error.GetBaseException().Message;
            _status.Foreground = WpfTheme.Error;
        });

        private void ShowLinks()
        {
            var links = _provider.LinkStatistics; var active = _provider.ActiveLink; var ovr = _provider.ManualOverride;
            _active.Text = !_provider.IsRouterAvailable ? "Active: unavailable" : $"Active: {(active == LinkType.None ? "—" : _provider.LinkName(active))}";
            _active.Foreground = !_provider.IsRouterAvailable || string.IsNullOrEmpty(active) ? WpfTheme.Warning : WpfTheme.Text;
            _status.Text = LinkStatusDisplay.FormatRouterStatus(_provider.IsMonitoring, links);
            _status.Foreground = _provider.IsRouterAvailable ? WpfTheme.SecondaryText : WpfTheme.Error;
            _endpoint.Text = $"Mode: {_provider.RouterMode}   Local: {_provider.LocalMergedEndpoint}   " +
                "(set Mission Planner to UDP Client / UDPCl to this port)";
            if (LinkStatusDisplay.HasMembershipChanged(links, _cards.Keys))
            {
                _cards.Clear(); _links.Children.Clear();
                foreach (var stats in links)
                {
                    var id = stats.Type; var card = new LinkCard(stats.Name);
                    card.SetActiveRequested += (s, e) => _provider.SwitchToLink(id);
                    _cards.Add(id, card); _links.Children.Add(card);
                }
            }
            foreach (var stats in links)
                if (_cards.TryGetValue(stats.Type, out var card)) card.Update(stats, active == stats.Type, ovr == stats.Type);
            _override.Text = ovr == LinkType.None ? "" : $"Manual override → {_provider.LinkName(ovr)}";
            _release.Visibility = ovr == LinkType.None ? Visibility.Collapsed : Visibility.Visible;
        }
        // All lines show local time. The router stamps a failover in UTC.
        private void AppendLog(DateTime localTime, string text)
        {
            _log.Items.Add($"[{localTime:HH:mm:ss}] {text}"); while (_log.Items.Count > 200) _log.Items.RemoveAt(0);
            _log.ScrollIntoView(_log.Items[_log.Items.Count - 1]);
        }
        // The button reports a failure, for example when a different program holds the clipboard.
        private void CopyEndpoint()
        {
            Forms.Clipboard.SetText(_provider.LocalMergedEndpoint); _copied.Text = "copied";
            var timer = new Forms.Timer { Interval = 1500 };
            timer.Tick += (s, e) => { _copied.Text = ""; timer.Stop(); timer.Dispose(); }; timer.Start();
        }
        protected override void Dispose(bool disposing)
        {
            if (disposing)
            {
                _provider.LinkStatusChanged -= OnLinkStatusChanged; _provider.FailoverOccurred -= OnFailoverOccurred;
                _provider.ActiveLinkChanged -= OnActiveLinkChanged; _provider.LogMessage -= OnLogMessage;
                _refresh?.Stop(); _refresh?.Dispose();
            }
            base.Dispose(disposing);
        }
    }
}
