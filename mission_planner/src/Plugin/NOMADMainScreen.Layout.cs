// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using Forms = System.Windows.Forms;

namespace NOMAD.MissionPlanner
{
    public partial class NOMADMainScreen
    {
        // The header is above the page, so the page has less space at its top.
        private static readonly Forms.Padding PagePadding = new Forms.Padding(NOMADTheme.PAD, NOMADTheme.GAP / 2, NOMADTheme.PAD, NOMADTheme.PAD);

        private void InitializeUI()
        {
            BackColor = NOMADTheme.BG_DARK;
            Dock = Forms.DockStyle.Fill;
            _contentPanel = new Forms.Panel { Dock = Forms.DockStyle.Fill, BackColor = NOMADTheme.BG_DARK };
            _viewContainer = new Forms.Panel
            { Dock = Forms.DockStyle.Fill, BackColor = NOMADTheme.BG_DARK, Padding = PagePadding };
            _pageHeaderHost = WpfUi.Host(_pageHeader);
            // It has no control, so Tab must not stop here.
            _pageHeaderHost.TabStop = false;
            _pageHeaderHost.Dock = Forms.DockStyle.Top; _pageHeaderHost.Height = 40;
            _contentPanel.Controls.Add(_viewContainer);
            _contentPanel.Controls.Add(_pageHeaderHost);
            Controls.Add(_contentPanel);

            var navigation = new StackPanel { Margin = new Thickness(0, NOMADTheme.GROUP_GAP, 0, NOMADTheme.GAP) };
            navigation.Children.Add(Brand());
            _aircraftLabel = new TextBlock { TextTrimming = TextTrimming.WordEllipsis };
            ShowAircraftLabel();
            _aircraftLabel.Name = "ActiveAircraft";
            _aircraftLabel.FontSize = NOMADTheme.TEXT_META;
            _aircraftLabel.Foreground = WpfTheme.SecondaryText;
            _aircraftLabel.Margin = new Thickness(NOMADTheme.GROUP_GAP, 0, NOMADTheme.GAP, NOMADTheme.GAP);
            navigation.Children.Add(_aircraftLabel);
            _btnDashboard = SidebarButton("Dashboard", () => ShowView("Dashboard"));
            navigation.Children.Add(_btnDashboard);
            navigation.Children.Add(SidebarGroup("Setup"));
            _btnControls = SidebarButton("Controls", () => ShowView("Controls"));
            navigation.Children.Add(_btnControls);
            _btnBoundaries = SidebarButton("Fence setup", () => ShowView("Boundaries"));
            navigation.Children.Add(_btnBoundaries);
            navigation.Children.Add(SidebarGroup("Tools"));
            _btnVideo = SidebarButton("Video & payloads", () => ShowView("Video"));
            navigation.Children.Add(_btnVideo);
            _btnLinks = SidebarButton("Link status", () => ShowView("Links"));
            navigation.Children.Add(_btnLinks);
            // A row that opens a window ends with "…".
            navigation.Children.Add(SidebarButton("Gimbal…", () => GimbalJoystickWindow.ShowSingleton(_config, FindForm())));
            _btnSimulation = SidebarButton("Testing & simulation", () => ShowView("Simulation"));
            navigation.Children.Add(_btnSimulation);
            navigation.Children.Add(SidebarGroup("Preferences"));
            var settings = SidebarButton("Settings…", () =>
            { if (!_videoShutdown.IsCancellationRequested) { _showSettings?.Invoke(); } });
            settings.Name = "OpenSettings";
            navigation.Children.Add(settings);
            var scroll = new ScrollViewer
            {
                Content = navigation, Background = WpfTheme.Sidebar,
                VerticalScrollBarVisibility = ScrollBarVisibility.Auto,
                HorizontalScrollBarVisibility = ScrollBarVisibility.Disabled, Focusable = false,
            };
            _sidebarPanel = new Forms.Panel
            { Dock = Forms.DockStyle.Left, Width = NOMADTheme.SIDEBAR_WIDTH, BackColor = NOMADTheme.SIDEBAR_BG };
            _sidebarPanel.Controls.Add(WpfUi.Host(scroll));
            Controls.Add(_sidebarPanel);
        }

        private string AircraftName => string.IsNullOrWhiteSpace(_config.AircraftName) ? "no name" : _config.AircraftName;

        private void ShowAircraftLabel()
        {
            _aircraftLabel.Text = "Profile: " + AircraftName;
            _aircraftLabel.ToolTip = AircraftName;
        }

        // The product mark is the only red thing that is not a danger, so only its small shape is red.
        private static StackPanel Brand()
        {
            var mark = new System.Windows.Shapes.Path { Data = Geometry.Parse("M 0,14 L 7,0 L 14,14 L 7,10 Z"), Fill = WpfTheme.Brand,
                VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(0, 0, NOMADTheme.GAP, 0) };
            var name = new TextBlock { Text = "NOMAD", FontSize = NOMADTheme.TEXT_HEADING, FontWeight = FontWeights.SemiBold };
            var brand = new StackPanel { Orientation = Orientation.Horizontal, Margin = new Thickness(NOMADTheme.GROUP_GAP, 0, 0, NOMADTheme.GAP / 2) };
            brand.Children.Add(mark); brand.Children.Add(name);
            return brand;
        }

        private static TextBlock SidebarGroup(string text) => new TextBlock
        {
            Text = text, FontSize = NOMADTheme.TEXT_META, Foreground = WpfTheme.SecondaryText,
            Margin = new Thickness(NOMADTheme.GROUP_GAP, NOMADTheme.GROUP_GAP, 0, NOMADTheme.GAP / 2),
        };

        private static Button SidebarButton(string caption, System.Action action)
        {
            var button = WpfUi.Action(caption, action);
            button.SetResourceReference(FrameworkElement.StyleProperty, "NomadNavigationRow");
            return button;
        }

        // The open page has a raised row with a light bar.
        private static void SelectRow(Button button, bool selected)
        {
            button.Background = selected ? WpfTheme.Input : Brushes.Transparent;
            button.BorderBrush = selected ? WpfTheme.Text : Brushes.Transparent;
            System.Windows.Automation.AutomationProperties.SetItemStatus(button, selected ? "Open" : "");
        }
    }
}
