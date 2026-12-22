// SPDX-License-Identifier: Apache-2.0
using System;
using System.Windows;
using System.Windows.Automation;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Shapes;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    // None: Mission Planner has no open connection. Unknown: there is one, but no heartbeat in the last seconds.
    internal enum ArmState { None, Unknown, Disarmed, Armed }

    // The arm state of the selected aircraft, only from a new heartbeat. Mission Planner keeps the last value after the
    // aircraft goes silent, and it shows "disarmed" before the first heartbeat. NOMAD shows neither of them as current.
    internal static class ArmReader
    {
        private const double FreshSeconds = 3.5;
        internal static ArmState Now => Read(OutputController.CurrentConnection(), DateTime.UtcNow);

        internal static ArmState Read(MAVLinkInterface connection, DateTime now)
        {
            if (connection?.BaseStream?.IsOpen != true || connection.logreadmode) { return ArmState.None; }
            var packet = connection.MAV?.getPacketLast((uint)MAVLink.MAVLINK_MSG_ID.HEARTBEAT);
            if (packet == null) { return ArmState.Unknown; }
            double age = (now - packet.rxtime).TotalSeconds;
            var heartbeat = packet.ToStructure<MAVLink.mavlink_heartbeat_t>();
            // A ground station or a camera is not an aircraft, and some of them set the armed bit.
            if (age < -FreshSeconds || age > FreshSeconds || heartbeat.autopilot == (byte)MAVLink.MAV_AUTOPILOT.INVALID) { return ArmState.Unknown; }
            return (heartbeat.base_mode & (byte)MAVLink.MAV_MODE_FLAG.SAFETY_ARMED) != 0 ? ArmState.Armed : ArmState.Disarmed;
        }
    }

    // ARMED is a filled badge with its own mark, so it is the first thing in the header. DISARMED stays quiet.
    internal sealed class ArmBadge : Border
    {
        private readonly Path _bolt = new Path { Data = Geometry.Parse("M 9,0 L 2,9 H 7 L 5.5,16 L 13,6.5 H 8 Z"), Fill = WpfTheme.MainText,
            Width = 14, Height = 16, Margin = new Thickness(0, 0, NOMADTheme.GAP / 2, 0), VerticalAlignment = VerticalAlignment.Center };
        private readonly StateMark _mark = new StateMark(16) { Margin = new Thickness(0, 0, NOMADTheme.GAP, 0),
            VerticalAlignment = VerticalAlignment.Center };
        internal TextBlock Words { get; } = new TextBlock { VerticalAlignment = VerticalAlignment.Center };

        internal ArmBadge()
        {
            var line = new StackPanel { Orientation = Orientation.Horizontal };
            line.Children.Add(_bolt); line.Children.Add(_mark); line.Children.Add(Words);
            Child = line; MinHeight = NOMADTheme.TARGET; CornerRadius = new CornerRadius(NOMADTheme.TARGET / 2);
            VerticalAlignment = VerticalAlignment.Center;
            AutomationProperties.SetLiveSetting(Words, AutomationLiveSetting.Assertive);
            Show(ArmState.None);
        }

        internal void Show(ArmState state)
        {
            bool armed = state == ArmState.Armed, unknown = state == ArmState.Unknown;
            string words = armed ? "ARMED" : unknown ? "Arm state not known" : state == ArmState.Disarmed ? "DISARMED" : "No aircraft";
            bool changed = Words.Text != words;
            Words.Text = words;
            Words.FontWeight = armed || unknown ? FontWeights.SemiBold : FontWeights.Normal;
            Words.Foreground = armed ? WpfTheme.MainText : unknown ? WpfTheme.Warning : WpfTheme.SecondaryText;
            Background = armed ? WpfTheme.Text : Brushes.Transparent;
            Padding = armed ? new Thickness(NOMADTheme.PAD, 2, NOMADTheme.PAD, 2) : new Thickness(0, 2, 0, 2);
            _bolt.Visibility = armed ? Visibility.Visible : Visibility.Collapsed;
            _mark.Visibility = unknown || state == ArmState.Disarmed ? Visibility.Visible : Visibility.Collapsed;
            _mark.Level = unknown ? StateLevel.Warning : StateLevel.Off;
            if (changed) { NoteLine.Announce(Words); }
        }
    }

    // The first line of each page: its title, the aircraft that it talks about, and the arm state.
    internal sealed class PageHeader : DockPanel
    {
        internal TextBlock Title { get; } = new TextBlock { FontSize = NOMADTheme.TEXT_TITLE, FontWeight = FontWeights.SemiBold,
            Margin = new Thickness(0, 0, NOMADTheme.SECTION_GAP, 0), VerticalAlignment = VerticalAlignment.Center };
        internal TextBlock Subject { get; } = new TextBlock { Foreground = WpfTheme.SecondaryText, TextTrimming = TextTrimming.WordEllipsis,
            TextAlignment = TextAlignment.Right, VerticalAlignment = VerticalAlignment.Center };
        internal ArmBadge Arm { get; } = new ArmBadge { Margin = new Thickness(NOMADTheme.GROUP_GAP, 0, 0, 0) };

        internal PageHeader()
        {
            SetDock(Title, Dock.Left); SetDock(Arm, Dock.Right);
            Children.Add(Title); Children.Add(Arm); Children.Add(Subject);
        }

        // A long name ends with "…", and the tooltip has all of it.
        internal void Show(string title, string subject, string detail = null)
        {
            Title.Text = title; Subject.Text = subject; Arm.Show(ArmReader.Now);
            Subject.ToolTip = string.IsNullOrEmpty(detail) ? subject : subject + "\n" + detail;
        }
    }
}
