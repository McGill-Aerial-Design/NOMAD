// SPDX-License-Identifier: Apache-2.0
using System.Windows;
using System.Windows.Media;

namespace NOMAD.MissionPlanner
{
    // Off is a fact and not a problem: an open circle, as for DISARMED.
    // Normal needs no attention, so its check mark has no color.
    internal enum StateLevel { Off, Normal, Working, Warning, Critical }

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
                case StateLevel.Working: context.DrawEllipse(ink, null, new Point(8, 8), 5.75, 5.75); break;
                case StateLevel.Normal: context.DrawGeometry(null, new Pen(ink, 2), Check); break;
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
}
