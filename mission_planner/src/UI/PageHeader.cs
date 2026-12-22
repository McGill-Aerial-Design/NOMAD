// SPDX-License-Identifier: Apache-2.0
using System.Collections.Generic;
using System.Linq;
using System.Windows;
using System.Windows.Automation;
using System.Windows.Automation.Peers;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Shapes;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    // None: Mission Planner has no open connection. Unknown: there is one, but no heartbeat in the last seconds.
    internal enum ArmState { None, Unknown, Disarmed, Armed }

    // The arm states, only from a new heartbeat. Mission Planner keeps the last value after the aircraft goes silent, and it
    // shows "disarmed" before the first heartbeat. NOMAD shows neither of them as current.
    internal static class ArmReader
    {
        internal static ArmState Now => Read(OutputController.CurrentConnection());

        // The system that is selected in Mission Planner. The NOMAD profile can have the name of a different aircraft.
        internal static string SelectedSystem => OutputController.CurrentConnection() is MAVLinkInterface connection &&
            FlightSample.IsOpen(connection) && connection.sysidcurrent > 0 ? "System " + connection.sysidcurrent : "";

        internal static ArmState Read(MAVLinkInterface connection)
        {
            if (!FlightSample.IsOpen(connection)) { return ArmState.None; }
            bool? armed = FlightSample.IsArmed(connection.MAV);
            return armed == null ? ArmState.Unknown : armed.Value ? ArmState.Armed : ArmState.Disarmed;
        }

        // The other aircraft on all links that are armed. A silent one that was armed counts too: it can be in the air.
        internal static (ArmState State, string Words) Others()
        {
            var selected = OutputController.CurrentConnection();
            var links = MainV2.Comports.ToArray().Concat(new[] { selected }).Where(FlightSample.IsOpen).Distinct().ToArray();
            // A second link to the selected aircraft adds nothing when that aircraft already shows as armed.
            var others = links.SelectMany(link => link.MAVlist).Where(mav => mav != selected?.MAV &&
                !(mav.sysid == selected?.MAV.sysid && Now == ArmState.Armed)).ToArray();
            string armed = Names(others.Where(mav => FlightSample.IsArmed(mav) == true), " is ARMED", " are ARMED");
            if (armed != "") { return (ArmState.Armed, armed); }
            string silent = Names(others.Where(mav => FlightSample.IsArmed(mav) == null &&
                FlightSample.IsArmed(mav, double.MaxValue) == true), " was armed and is silent", " were armed and are silent");
            return (silent == "" ? ArmState.None : ArmState.Unknown, silent);
        }

        private static string Names(IEnumerable<MAVState> aircraft, string one, string more)
        {
            var systems = aircraft.Select(mav => mav.sysid).Distinct().OrderBy(system => system).ToArray();
            return systems.Length == 0 ? "" : systems.Length == 1 ? "System " + systems[0] + one :
                "Systems " + string.Join(", ", systems) + more;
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

        internal void Show(ArmState state, string words = null)
        {
            bool armed = state == ArmState.Armed, unknown = state == ArmState.Unknown;
            words = words ?? (armed ? "ARMED" : unknown ? "Arm state not known" : state == ArmState.Disarmed ? "DISARMED" : "No aircraft");
            bool changed = Words.Text != words;
            Words.Text = words;
            Words.FontWeight = armed || unknown ? FontWeights.SemiBold : FontWeights.Normal;
            Words.Foreground = armed ? WpfTheme.MainText : unknown ? WpfTheme.Text : WpfTheme.SecondaryText;
            Background = armed ? WpfTheme.Text : Brushes.Transparent;
            Padding = armed ? new Thickness(NOMADTheme.PAD, 2, NOMADTheme.PAD, 2) : new Thickness(0, 2, 0, 2);
            _bolt.Visibility = armed ? Visibility.Visible : Visibility.Collapsed;
            _mark.Visibility = unknown || state == ArmState.Disarmed ? Visibility.Visible : Visibility.Collapsed;
            _mark.Level = unknown ? StateLevel.Warning : StateLevel.Off;
            // A screen reader reads a new state without a move of the focus.
            if (changed) { UIElementAutomationPeer.FromElement(Words)?.RaiseAutomationEvent(AutomationEvents.LiveRegionChanged); }
        }
    }

    // The first line of each page: its title, the system that is selected in Mission Planner, and its arm state. Beside the
    // title, it shows a different aircraft that is armed.
    internal sealed class PageHeader : DockPanel
    {
        internal TextBlock Title { get; } = new TextBlock { FontSize = NOMADTheme.TEXT_TITLE, FontWeight = FontWeights.SemiBold,
            Margin = new Thickness(0, 0, NOMADTheme.GROUP_GAP, 0), VerticalAlignment = VerticalAlignment.Center };
        internal TextBlock Subject { get; } = new TextBlock { Foreground = WpfTheme.SecondaryText, TextTrimming = TextTrimming.WordEllipsis,
            TextAlignment = TextAlignment.Right, VerticalAlignment = VerticalAlignment.Center };
        internal ArmBadge Arm { get; } = new ArmBadge { Margin = new Thickness(NOMADTheme.GROUP_GAP, 0, 0, 0) };
        internal ArmBadge Others { get; } = new ArmBadge { Margin = new Thickness(0, 0, NOMADTheme.GROUP_GAP, 0) };

        internal PageHeader()
        {
            SetDock(Title, Dock.Left); SetDock(Others, Dock.Left); SetDock(Arm, Dock.Right);
            Children.Add(Title); Children.Add(Others); Children.Add(Arm); Children.Add(Subject);
        }

        // The facts are about the selected system, for example its type. A long text ends with "…", and the tooltip has all of it.
        internal void Show(string title, string facts = "")
        {
            Title.Text = title;
            Subject.Text = string.Join(" · ", new[] { ArmReader.SelectedSystem, facts }.Where(text => text != ""));
            Subject.ToolTip = Subject.Text == "" ? null : Subject.Text;
            Arm.Show(ArmReader.Now);
            var others = ArmReader.Others();
            Others.Show(others.State, others.Words);
            Others.Visibility = others.Words == "" ? Visibility.Collapsed : Visibility.Visible;
        }
    }
}
