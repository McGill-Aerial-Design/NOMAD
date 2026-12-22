// SPDX-License-Identifier: Apache-2.0
using System.Linq;
using System.Windows;
using System.Windows.Controls;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    // The first line of each page: its title, and the system that is selected in Mission Planner.
    internal sealed class PageHeader : DockPanel
    {
        internal TextBlock Title { get; } = new TextBlock { FontSize = NOMADTheme.TEXT_TITLE, FontWeight = FontWeights.SemiBold,
            Margin = new Thickness(0, 0, NOMADTheme.GROUP_GAP, 0), VerticalAlignment = VerticalAlignment.Center };
        internal TextBlock Subject { get; } = new TextBlock { Foreground = WpfTheme.SecondaryText, TextTrimming = TextTrimming.WordEllipsis,
            TextAlignment = TextAlignment.Right, VerticalAlignment = VerticalAlignment.Center };

        internal PageHeader()
        {
            MinHeight = NOMADTheme.TARGET;
            SetDock(Title, Dock.Left);
            Children.Add(Title); Children.Add(Subject);
        }

        // The NOMAD profile can have the name of a different aircraft, so this is not the name of the profile.
        private static string SelectedSystem => OutputController.CurrentConnection() is MAVLinkInterface connection &&
            FlightSample.IsOpen(connection) && connection.sysidcurrent > 0 ? "System " + connection.sysidcurrent : "";

        // The facts are about the selected system, for example its type. A long text ends with "…", and the tooltip has all of it.
        internal void Show(string title, string facts = "")
        {
            // When the read fails, the system from before must not stay. The caller reports the failure.
            Title.Text = title; Subject.Text = "";
            Subject.Text = string.Join(" · ", new[] { SelectedSystem, facts }.Where(text => text != ""));
            Subject.ToolTip = Subject.Text == "" ? null : Subject.Text;
        }
    }
}
