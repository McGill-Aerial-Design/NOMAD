// SPDX-License-Identifier: Apache-2.0
using System.Linq;
using System.Text.RegularExpressions;
using System.Windows;
using System.Windows.Automation;
using System.Windows.Automation.Peers;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Shapes;

namespace NOMAD.MissionPlanner
{
    // ARMED is a filled badge with its own mark, so it is the first thing in the header. DISARMED stays quiet.
    internal sealed class ArmBadge : Border
    {
        private readonly Path _bolt = new Path { Data = Geometry.Parse("M 9,0 L 2,9 H 7 L 5.5,16 L 13,6.5 H 8 Z"), Fill = WpfTheme.MainText,
            Width = 14, Height = 16, Margin = new Thickness(0, 0, NOMADTheme.GAP / 2, 0), VerticalAlignment = VerticalAlignment.Center };
        private readonly StateMark _mark = new StateMark(16) { Margin = new Thickness(0, 0, NOMADTheme.GAP, 0),
            VerticalAlignment = VerticalAlignment.Center };
        internal TextBlock Words { get; } = new TextBlock { VerticalAlignment = VerticalAlignment.Center,
            TextTrimming = TextTrimming.WordEllipsis };

        internal ArmBadge()
        {
            var line = new DockPanel();
            line.Children.Add(_bolt); line.Children.Add(_mark); line.Children.Add(Words);
            Child = line; MinHeight = NOMADTheme.TARGET; CornerRadius = new CornerRadius(NOMADTheme.TARGET / 2);
            VerticalAlignment = VerticalAlignment.Center;
            AutomationProperties.SetLiveSetting(Words, AutomationLiveSetting.Assertive);
            Show(ArmState.None);
        }

        // "words" replaces the normal words. It can be too long for a small window, so the tooltip has all of it.
        internal void Show(ArmState state, string words = null)
        {
            ToolTip = string.IsNullOrEmpty(words) ? null : words;
            // Unknown and Conflict have a mark and strong words, because the operator must do something.
            bool armed = state == ArmState.Armed, unknown = state == ArmState.Unknown || state == ArmState.Conflict;
            words = words ?? (armed ? "ARMED" : unknown ? "Arm state not known" : state == ArmState.Disarmed ? "DISARMED" : "No aircraft");
            // The time of an old state counts up, and that is not a new state for a screen reader.
            string WithoutTime(string text) => Regex.Replace(text, @"\d+ (s|min) ago", "");
            bool changed = WithoutTime(Words.Text) != WithoutTime(words);
            Words.Text = words;
            Words.FontWeight = armed || unknown ? FontWeights.SemiBold : FontWeights.Normal;
            Words.Foreground = armed ? WpfTheme.MainText : unknown ? WpfTheme.Text : WpfTheme.SecondaryText;
            Background = armed ? WpfTheme.Text : Brushes.Transparent;
            Padding = armed ? new Thickness(NOMADTheme.PAD, 2, NOMADTheme.PAD, 2) : new Thickness(0, 2, 0, 2);
            _bolt.Visibility = armed ? Visibility.Visible : Visibility.Collapsed;
            _mark.Visibility = unknown || state == ArmState.Disarmed ? Visibility.Visible : Visibility.Collapsed;
            _mark.Level = state == ArmState.Conflict ? StateLevel.Critical : unknown ? StateLevel.Warning : StateLevel.Off;
            // A screen reader reads a new state without a move of the focus.
            if (changed) { UIElementAutomationPeer.FromElement(Words)?.RaiseAutomationEvent(AutomationEvents.LiveRegionChanged); }
        }
    }

    // The first line of each page: its title, the system that is selected in Mission Planner, and its arm state. Beside the
    // title, it shows a different aircraft that is armed, one that was armed when its signal stopped, and a second aircraft
    // with the same system id.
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
            // The selected aircraft gets its space first.
            Children.Add(Title); Children.Add(Arm); Children.Add(Others); Children.Add(Subject);
        }

        // The facts are about the selected system, for example its type. A long text ends with "…", and the tooltip has all of it.
        internal void Show(string title, string facts = "")
        {
            Title.Text = title;
            ArmView arm;
            try { arm = ArmReader.Read(); }
            catch
            {
                // The state from before must not stay. The caller reports the failure.
                Arm.Show(ArmState.Unknown); Others.Visibility = Visibility.Collapsed; Subject.Text = "";
                throw;
            }
            // The words of an old state name the system already.
            Subject.Text = string.Join(" · ", new[] { arm.Words == null ? arm.System : "", facts }.Where(text => text != ""));
            Subject.ToolTip = Subject.Text == "" ? null : Subject.Text;
            Arm.Show(arm.State, arm.Words);
            Others.Show(arm.OtherState, arm.OtherWords);
            Others.Visibility = arm.OtherWords == "" ? Visibility.Collapsed : Visibility.Visible;
        }
    }
}
