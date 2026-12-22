// SPDX-License-Identifier: Apache-2.0
using System.Windows;
using System.Windows.Automation;
using System.Windows.Automation.Peers;
using System.Windows.Controls;
using System.Windows.Documents;
using System.Windows.Media;

namespace NOMAD.MissionPlanner
{
    // Off and On are facts, not problems: an open and a filled circle, as for DISARMED and ARMED.
    // Normal needs no attention. Confirmed is only for a result that the operator waits for.
    internal enum StateLevel { Off, On, Normal, Working, Confirmed, Warning, Critical }

    // The shape of a state. A state is never shown by its color alone, so words always stand beside this mark.
    internal sealed class StateMark : FrameworkElement
    {
        // The shapes are drawn on a grid of 16 x 16.
        private static readonly Geometry Check = Frozen("M 2.5,8.5 L 6.5,12.5 L 13.5,4");
        private static readonly Geometry Triangle = Frozen("M 8,2 L 15,14 L 1,14 Z");
        private static readonly Geometry Exclamation = Frozen("M 7.1,5.8 H 8.9 V 10 H 7.1 Z M 7.1,11.2 H 8.9 V 13 H 7.1 Z");
        private StateLevel _level;

        internal StateMark(double size) { Width = Height = size; VerticalAlignment = VerticalAlignment.Top; }

        internal StateLevel Level
        {
            get => _level;
            set { if (_level != value) { _level = value; InvalidateVisual(); } }
        }

        internal static Brush Ink(StateLevel level)
        {
            switch (level)
            {
                case StateLevel.Off: return WpfTheme.SecondaryText;
                case StateLevel.Working: return WpfTheme.Info;
                case StateLevel.Confirmed: return WpfTheme.Success;
                case StateLevel.Warning: return WpfTheme.Warning;
                case StateLevel.Critical: return WpfTheme.Error;
                default: return WpfTheme.Text;
            }
        }

        protected override void OnRender(DrawingContext context)
        {
            var ink = Ink(_level);
            context.PushTransform(new ScaleTransform(ActualWidth / 16, ActualHeight / 16));
            switch (_level)
            {
                case StateLevel.Off: context.DrawEllipse(null, new Pen(ink, 1.5), new Point(8, 8), 5, 5); break;
                case StateLevel.On:
                case StateLevel.Working: context.DrawEllipse(ink, null, new Point(8, 8), 5.75, 5.75); break;
                case StateLevel.Normal:
                case StateLevel.Confirmed: context.DrawGeometry(null, new Pen(ink, 2), Check); break;
                case StateLevel.Warning:
                    context.DrawGeometry(ink, new Pen(ink, 1.5) { LineJoin = PenLineJoin.Round }, Triangle);
                    context.DrawGeometry(WpfTheme.Background, null, Exclamation);
                    break;
                case StateLevel.Critical:
                    context.DrawRoundedRectangle(ink, null, new Rect(1, 1, 14, 14), 2, 2);
                    context.PushTransform(new TranslateTransform(0, -1.4));
                    context.DrawGeometry(WpfTheme.Background, null, Exclamation);
                    context.Pop();
                    break;
            }
            context.Pop();
        }

        private static Geometry Frozen(string path) { var shape = Geometry.Parse(path); shape.Freeze(); return shape; }
    }

    // A short text with its state: a result, a remark or an error at the control that caused it.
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

        // Without a level, the text has no mark.
        internal void Show(StateLevel? level, string words)
        {
            bool changed = Words.Text != words;
            _mark.Visibility = level == null ? Visibility.Collapsed : Visibility.Visible;
            _mark.Level = level ?? StateLevel.Off;
            Words.Text = words;
            Words.Foreground = level == StateLevel.Warning || level == StateLevel.Critical ? StateMark.Ink(level.Value) : WpfTheme.Text;
            Visibility = words == "" ? Visibility.Collapsed : Visibility.Visible;
            if (changed) { Announce(Words); }
        }

        // A screen reader reads a new state without a move of the focus.
        internal static void Announce(TextBlock words) =>
            UIElementAutomationPeer.FromElement(words)?.RaiseAutomationEvent(AutomationEvents.LiveRegionChanged);
    }

    // The first line of each page: what the state is, and what to do next. The actions of the page are at its right.
    internal sealed class StateLine : Border
    {
        private readonly StateMark _mark = new StateMark(24) { Margin = new Thickness(0, 2, NOMADTheme.GROUP_GAP, 0) };
        private readonly ProgressBar _progress = new ProgressBar { Margin = new Thickness(0, NOMADTheme.GAP / 2, 0, 0), Maximum = 1 };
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

        // With progress (0 to 1), the words are large: the operator reads them while the hands and eyes do the work.
        internal void Show(StateLevel level, string words, string next, double? progress = null)
        {
            bool changed = Words.Text != words;
            _mark.Level = level;
            Words.Text = words;
            Words.FontSize = progress == null ? NOMADTheme.TEXT_TITLE : NOMADTheme.TEXT_FLIGHT;
            _mark.Width = _mark.Height = progress == null ? 24 : 32;
            Words.Foreground = level == StateLevel.Off || level == StateLevel.Working ? WpfTheme.Text : StateMark.Ink(level);
            Next.Text = next;
            Next.Margin = new Thickness(0, progress == null ? NOMADTheme.GAP / 2 : 0, 0, 0);
            Next.Visibility = next == "" ? Visibility.Collapsed : Visibility.Visible;
            _progress.Visibility = progress == null ? Visibility.Collapsed : Visibility.Visible;
            _progress.Value = progress ?? 0;
            _progress.Foreground = level == StateLevel.Confirmed ? WpfTheme.Success : WpfTheme.Info;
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
