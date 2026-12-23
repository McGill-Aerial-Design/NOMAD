// SPDX-License-Identifier: Apache-2.0
using System.Windows;
using System.Windows.Automation;
using System.Windows.Automation.Peers;
using System.Windows.Controls;
using System.Windows.Documents;
using System.Windows.Media;

namespace NOMAD.MissionPlanner
{
    // A short text with its state: a result, a remark or an error at the control that caused it. Only the mark has a color.
    internal sealed class NoteLine : DockPanel
    {
        private readonly StateMark _mark = new StateMark(16) { Margin = new Thickness(0, 2, NOMADTheme.GAP, 0) };
        internal TextBlock Words { get; } = new TextBlock { TextWrapping = TextWrapping.Wrap };

        internal NoteLine()
        {
            SetDock(_mark, Dock.Left);
            Children.Add(_mark); Children.Add(Words);
            AutomationProperties.SetLiveSetting(Words, AutomationLiveSetting.Polite);
            Typography.SetNumeralAlignment(Words, FontNumeralAlignment.Tabular);
            Visibility = Visibility.Collapsed;
        }

        // Without a level, the text has no mark. "aligned" keeps the place of the mark, for a text below others that have one.
        internal void Show(StateLevel? level, string words, bool aligned = false)
        {
            bool changed = Words.Text != words;
            _mark.Visibility = level != null ? Visibility.Visible : aligned ? Visibility.Hidden : Visibility.Collapsed;
            _mark.Level = level ?? StateLevel.Off;
            Words.Text = words;
            Visibility = words == "" ? Visibility.Collapsed : Visibility.Visible;
            if (changed) { Announce(Words); }
        }

        // A screen reader reads a new state without a move of the focus.
        internal static void Announce(TextBlock words) =>
            UIElementAutomationPeer.FromElement(words)?.RaiseAutomationEvent(AutomationEvents.LiveRegionChanged);
    }

    // The first line of each page: what the state is, and what to do next. The words are always white, and only the mark has
    // the color of the state. A danger also has a red edge, so it does not look like a caution.
    internal sealed class StateLine : Border
    {
        private readonly StateMark _mark = new StateMark(24) { Margin = new Thickness(0, 2, NOMADTheme.GROUP_GAP, 0) };
        private readonly ProgressBar _progress = new ProgressBar { Margin = new Thickness(0, NOMADTheme.PAD, 0, 0), Maximum = 1 };
        private readonly StackPanel _text = new StackPanel { VerticalAlignment = VerticalAlignment.Center };
        internal TextBlock Words { get; } = new TextBlock { FontWeight = FontWeights.SemiBold, TextWrapping = TextWrapping.Wrap };
        internal TextBlock Next { get; } = new TextBlock { TextWrapping = TextWrapping.Wrap };
        internal WrapPanel Actions { get; } = new WrapPanel { VerticalAlignment = VerticalAlignment.Center };

        internal StateLine()
        {
            SetResourceReference(StyleProperty, "NomadCard");
            AutomationProperties.SetLiveSetting(Words, AutomationLiveSetting.Polite);
            Typography.SetNumeralAlignment(Words, FontNumeralAlignment.Tabular);
            _text.Children.Add(Words); _text.Children.Add(Next);
            var line = new Grid();
            line.ColumnDefinitions.Add(new ColumnDefinition { Width = GridLength.Auto });
            line.ColumnDefinitions.Add(new ColumnDefinition());
            line.ColumnDefinitions.Add(new ColumnDefinition { Width = GridLength.Auto });
            for (int row = 0; row < 3; row++) { line.RowDefinitions.Add(new RowDefinition { Height = GridLength.Auto }); }
            Grid.SetColumn(_text, 1); Grid.SetRow(_progress, 2); Grid.SetColumnSpan(_progress, 3);
            line.Children.Add(_mark); line.Children.Add(_text); line.Children.Add(Actions); line.Children.Add(_progress);
            Child = line;
            Show(StateLevel.Off, "", "");
        }

        // "progress" is from 0 to 1. "large" is for words that the operator reads while the hands and eyes do the work.
        internal void Show(StateLevel level, string words, string next, double? progress = null, bool large = false)
        {
            bool changed = Words.Text != words;
            _mark.Level = level;
            Words.Text = words;
            Words.FontSize = large ? NOMADTheme.TEXT_FLIGHT : NOMADTheme.TEXT_TITLE;
            _mark.Width = _mark.Height = large ? 32 : 24;
            bool danger = level == StateLevel.Critical;
            BorderBrush = danger ? WpfTheme.Error : WpfTheme.Outline;
            // The page sets the space inside. A thicker edge must not move the text.
            BorderThickness = new Thickness(danger ? 2 : 1); Margin = new Thickness(danger ? -1 : 0);
            Next.Text = next;
            Next.Margin = new Thickness(0, large ? 0 : NOMADTheme.GAP / 2, 0, 0);
            Next.Visibility = next == "" ? Visibility.Collapsed : Visibility.Visible;
            _progress.Visibility = progress == null ? Visibility.Collapsed : Visibility.Visible;
            _progress.Value = progress ?? 0;
            if (changed) { NoteLine.Announce(Words); }
        }

        // The actions go below the words when they would take more than a third of the line.
        protected override Size MeasureOverride(Size constraint)
        {
            Actions.Measure(new Size(double.PositiveInfinity, double.PositiveInfinity));
            bool below = Actions.DesiredSize.Width > constraint.Width * .35;
            Grid.SetRow(Actions, below ? 1 : 0); Grid.SetColumn(Actions, below ? 1 : 2);
            Actions.Margin = below ? new Thickness(0, NOMADTheme.PAD, 0, 0) : new Thickness(NOMADTheme.GROUP_GAP, 0, 0, 0);
            return base.MeasureOverride(constraint);
        }
    }
}
