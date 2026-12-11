// SPDX-License-Identifier: Apache-2.0
using System;
using System.Windows;
using System.Windows.Media;

namespace NOMAD.MissionPlanner
{
    public static class WpfTheme
    {
        public static Brush Background { get; } = Brush(NOMADTheme.BG_DARK);
        public static Brush Card { get; } = Brush(NOMADTheme.CARD_BG);
        public static Brush Input { get; } = Brush(NOMADTheme.INPUT_BG);
        public static Brush Button { get; } = Brush(NOMADTheme.BUTTON_BG);
        public static Brush Outline { get; } = Brush(NOMADTheme.CARD_BORDER);
        public static Brush Accent { get; } = Brush(NOMADTheme.ACCENT);
        public static Brush Success { get; } = Brush(NOMADTheme.SUCCESS);
        public static Brush Warning { get; } = Brush(NOMADTheme.WARNING);
        public static Brush Error { get; } = Brush(NOMADTheme.ERROR);
        public static Brush Info { get; } = Brush(NOMADTheme.INFO);
        public static Brush Text { get; } = Brush(NOMADTheme.TEXT_PRIMARY);
        public static Brush SecondaryText { get; } = Brush(NOMADTheme.TEXT_SECONDARY);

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
}
