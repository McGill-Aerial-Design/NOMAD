// SPDX-License-Identifier: Apache-2.0
using System;
using System.Windows;
using System.Windows.Media;

namespace NOMAD.MissionPlanner
{
    // The brushes and shapes that WpfTheme.xaml and the views use. The values are in NOMADTheme.
    public static class WpfTheme
    {
        public static Brush Sidebar { get; } = Brush(NOMADTheme.SIDEBAR_BG);
        public static Brush Background { get; } = Brush(NOMADTheme.BG_DARK);
        public static Brush Card { get; } = Brush(NOMADTheme.CARD_BG);
        public static Brush Input { get; } = Brush(NOMADTheme.INPUT_BG);
        public static Brush Button { get; } = Brush(NOMADTheme.BUTTON_BG);
        public static Brush Hover { get; } = Brush(NOMADTheme.HOVER_BG);
        public static Brush Outline { get; } = Brush(NOMADTheme.CARD_BORDER);
        public static Brush Edge { get; } = Brush(NOMADTheme.CONTROL_EDGE);
        // A button with this background is the selected one of a group: the button template gives it a light edge.
        public static Brush Accent { get; } = Brush(NOMADTheme.ACCENT);
        public static Brush Main { get; } = Brush(NOMADTheme.TEXT_PRIMARY);
        public static Brush MainHover { get; } = Brush(NOMADTheme.MAIN_HOVER);
        public static Brush MainText { get; } = Brush(NOMADTheme.MAIN_TEXT);
        public static Brush Success { get; } = Brush(NOMADTheme.SUCCESS);
        public static Brush Warning { get; } = Brush(NOMADTheme.WARNING);
        public static Brush Error { get; } = Brush(NOMADTheme.ERROR);
        public static Brush Info { get; } = Brush(NOMADTheme.INFO);
        public static Brush Brand { get; } = Brush(NOMADTheme.BRAND);
        public static Brush Text { get; } = Brush(NOMADTheme.TEXT_PRIMARY);
        public static Brush SecondaryText { get; } = Brush(NOMADTheme.TEXT_SECONDARY);
        public static Brush DisabledText { get; } = Brush(NOMADTheme.TEXT_DISABLED);

        public static FontFamily Font { get; } = new FontFamily(NOMADTheme.FONT_FAMILY);
        public static CornerRadius Radius { get; } = new CornerRadius(4);
        public static CornerRadius CardRadius { get; } = new CornerRadius(8);
        public static Thickness CardPadding { get; } = new Thickness(NOMADTheme.PAD);

        // A theme colour with the given opacity, for overlays drawn over video.
        internal static Brush Brush(System.Drawing.Color color, byte alpha) =>
            Brush(System.Drawing.Color.FromArgb(alpha, color));

        private static Brush Brush(System.Drawing.Color color)
        {
            var brush = new SolidColorBrush(Color.FromArgb(color.A, color.R, color.G, color.B));
            brush.Freeze();
            return brush;
        }

        // One parsed theme per UI thread; WPF styles are thread-affine until sealed.
        [ThreadStatic] private static ResourceDictionary _resources;

        internal static ResourceDictionary Resources() => _resources ?? (_resources = (ResourceDictionary)
            Application.LoadComponent(new Uri("/NOMADPlugin;component/UI/WpfTheme.xaml", UriKind.Relative)));
    }

    // The parsed theme for a XAML file that needs its styles. A Source would parse the theme again for each instance.
    public sealed class SharedTheme : ResourceDictionary
    {
        public SharedTheme() { MergedDictionaries.Add(WpfTheme.Resources()); }
    }
}
