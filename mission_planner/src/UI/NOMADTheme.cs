// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System.Drawing;

namespace NOMAD.MissionPlanner
{
    /// <summary>Plugin palette, fonts and spacing. WpfTheme derives its brushes from these colors.</summary>
    public static class NOMADTheme
    {
        // Surfaces: black-first scheme.
        public static readonly Color BG_DARK = Color.FromArgb(10, 10, 12);
        public static readonly Color CARD_BG = Color.FromArgb(24, 24, 27);
        public static readonly Color CARD_BORDER = Color.FromArgb(48, 48, 52);
        public static readonly Color INPUT_BG = Color.FromArgb(30, 30, 34);
        public static readonly Color BUTTON_BG = Color.FromArgb(42, 42, 46);

        // States: red accent.
        public static readonly Color ACCENT = Color.FromArgb(220, 30, 40);
        public static readonly Color SUCCESS = Color.FromArgb(76, 175, 80);
        public static readonly Color WARNING = Color.FromArgb(255, 152, 0);
        public static readonly Color ERROR = Color.FromArgb(244, 67, 54);
        public static readonly Color INFO = Color.FromArgb(33, 150, 243);

        public static readonly Color TEXT_PRIMARY = Color.White;
        public static readonly Color TEXT_SECONDARY = Color.FromArgb(150, 150, 150);

        // Video overlay: saturated hues that read over any image. Overlay text sits on OVERLAY_PLATE.
        public static readonly Color OVERLAY_DETECTION = Color.FromArgb(50, 205, 50);
        public static readonly Color OVERLAY_TARGET = Color.FromArgb(255, 255, 0);
        public static readonly Color OVERLAY_GUIDE = Color.FromArgb(0, 255, 255);
        public static readonly Color OVERLAY_ROUTE = Color.FromArgb(0, 200, 255);
        public static readonly Color OVERLAY_AIRFRAME = Color.FromArgb(255, 0, 200);
        public static readonly Color OVERLAY_PLATE = Color.FromArgb(153, 0, 0, 0);

        public const string FONT_FAMILY = "Segoe UI";
        public const float SIZE_HEADING = 11f; // card / section headings, points
        public const float SIZE_BODY = 9f;     // default body text, points

        /// <summary>Themed UI font. The caller owns the returned Font.</summary>
        public static Font Font(float size = SIZE_BODY, FontStyle style = FontStyle.Regular) =>
            new Font(FONT_FAMILY, size, style);

        public const int PAD = 12; // card / view inner padding
        public const int GAP = 6;  // gap between stacked cards / controls
    }
}
