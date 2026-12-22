// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
// ============================================================
// NOMAD Links View
// ============================================================

using System.Windows.Forms;
using System.Windows;
using System.Windows.Controls;

namespace NOMAD.MissionPlanner
{
    public class NOMADLinksView : NOMADViewBase
    {
        private readonly MAVLinkConnectionManager _connectionManager;
        private readonly NOMADConfig _config;
        private LinkHealthPanel _linkPanel;

        public NOMADLinksView(MAVLinkConnectionManager connectionManager, NOMADConfig config)
        {
            _connectionManager = connectionManager;
            _config = config;
            InitializeUI();
        }

        private void InitializeUI()
        {
            bool disabled = _config != null && !_config.RouterClientEnabled;
            string guidance = disabled ? "Router disabled. Enable it in Settings → Links." :
                "Router unavailable. Check Settings → Links.";
            if (!disabled && _connectionManager != null && Guard.Try("Link status", () =>
            {
                _linkPanel = new LinkHealthPanel(_connectionManager, _config);
                _linkPanel.Dock = DockStyle.Fill;
                Controls.Add(_linkPanel);
            }, (name, error) => guidance = "Link status did not open: " + error.GetBaseException().Message)) { return; }

            // Show guidance when the router status panel is unavailable.
            var layout = new StackPanel();
            layout.Children.Add(WpfUi.Section("Links"));
            layout.Children.Add(WpfUi.Text(guidance));
            Controls.Add(WpfUi.Host(new ScrollViewer { Content = layout }));
        }
    }
}
