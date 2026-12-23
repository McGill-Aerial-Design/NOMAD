// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
// ============================================================
// NOMADDashboardView.Layout.cs - Dashboard layout construction
// ============================================================

using System.Windows;
using Wpf = System.Windows.Controls;

namespace NOMAD.MissionPlanner
{
    public partial class NOMADDashboardView
    {
        // Below this width, a third of the page is too narrow for the title, the button and the instruction of the termination card.
        private const double NarrowPage = 500;

        // One WPF grid of cards in one host: flight state, then links and safety, then video and notifications.
        private void InitializeUI()
        {
            var grid = new Wpf.Grid();
            for (int column = 0; column < 3; column++)
            { grid.ColumnDefinitions.Add(new Wpf.ColumnDefinition()); }
            // In a narrow page, the first row has the termination card. Otherwise it is empty.
            grid.RowDefinitions.Add(new Wpf.RowDefinition { Height = GridLength.Auto });
            // These rows grow, so a flight state or the termination instruction can wrap and stay fully visible.
            grid.RowDefinitions.Add(new Wpf.RowDefinition { Height = GridLength.Auto, MinHeight = 92 });
            grid.RowDefinitions.Add(new Wpf.RowDefinition { Height = GridLength.Auto, MinHeight = 92 });
            grid.RowDefinitions.Add(new Wpf.RowDefinition());

            Place(grid, CreateStatusCard("Flight Mode", "Unknown", out _lblFlightMode, WpfTheme.SecondaryText), 1, 0);
            Place(grid, CreateStatusCard("GPS", "Unknown", out _lblGpsFix, WpfTheme.SecondaryText), 1, 1);
            Place(grid, CreateStatusCard("Battery", "Unknown", out _lblBattery, WpfTheme.SecondaryText), 1, 2);

            var links = CreateStatusCard("Links", "--", out _lblLinks, WpfTheme.SecondaryText, fontSize: 13);
            Place(grid, links, 2, 0);
            // A uniform grid gives the space of a hidden termination card to the gimbal card.
            var gimbalAndTermination = new Wpf.Primitives.UniformGrid { Rows = 1 };
            var gimbal = CreateStatusCard("Gimbal", "Idle", out _lblGimbalCommand, WpfTheme.SecondaryText, fontSize: 13);
            _terminationWidget = new TerminationWidget(NOMADMainScreen.Termination, _videoShutdown);
            gimbal.Margin = _terminationWidget.Margin = new Thickness(4);
            gimbalAndTermination.Children.Add(gimbal);
            gimbalAndTermination.Children.Add(_terminationWidget);
            Place(grid, gimbalAndTermination, 2, 1);
            gimbalAndTermination.Margin = new Thickness(0);
            Wpf.Grid.SetColumnSpan(gimbalAndTermination, 2);

            _videoHost = new VideoInputPlayer(_config, false, _videoShutdown, _createPipeline,
                NOMADMainScreen.SelectVideoInput);
            var video = WpfUi.Card(_videoHost);
            Place(grid, video, 3, 0);
            Wpf.Grid.SetColumnSpan(video, 2);

            _notificationPanel = new NotificationPanel(_notificationService);
            Place(grid, _notificationPanel, 3, 2);
            Wpf.Grid.SetColumnSpan(_terminationWidget, 3);
            grid.SizeChanged += (sender, args) =>
            {
                bool narrow = args.NewSize.Width < NarrowPage;
                Wpf.Panel parent = narrow ? grid : (Wpf.Panel)gimbalAndTermination;
                if (_terminationWidget.Parent == parent) { return; }
                ((Wpf.Panel)_terminationWidget.Parent).Children.Remove(_terminationWidget);
                parent.Children.Add(_terminationWidget);
                // The page does not scroll. The states of the links need the space that the gimbal card does not use.
                Wpf.Grid.SetColumnSpan(links, narrow ? 2 : 1);
                Wpf.Grid.SetColumn(gimbalAndTermination, narrow ? 2 : 1); Wpf.Grid.SetColumnSpan(gimbalAndTermination, narrow ? 1 : 2);
            };
            Controls.Add(WpfUi.Host(grid));
        }

        // Cards keep a 4 px margin, so neighbours are 8 px apart.
        private static void Place(Wpf.Grid grid, FrameworkElement card, int row, int column)
        {
            card.Margin = new Thickness(4);
            Wpf.Grid.SetRow(card, row);
            Wpf.Grid.SetColumn(card, column);
            grid.Children.Add(card);
        }

        private static FrameworkElement CreateStatusCard(string title, string initialValue,
            out Wpf.TextBlock valueLabel, System.Windows.Media.Brush color, double fontSize = 16)
        {
            var content = new Wpf.StackPanel();
            content.Children.Add(WpfUi.CardTitle(title));
            valueLabel = new Wpf.TextBlock { Text = initialValue, FontSize = fontSize,
                FontWeight = FontWeights.Bold, TextWrapping = TextWrapping.Wrap, Foreground = color };
            content.Children.Add(valueLabel);
            return WpfUi.Card(content);
        }
    }
}
