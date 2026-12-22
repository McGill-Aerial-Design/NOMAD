// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System.Drawing;

namespace NOMAD.MissionPlanner
{
    /// <summary>All values of the interface: colors, type, space and sizes. WpfTheme makes the brushes from the colors.</summary>
    // Dark cockpit: a normal state is neutral text. A color shows only a state that needs attention, or work in progress.
    // PluginUiTests measures the contrast of each pair that carries text or an edge.
    public static class NOMADTheme
    {
        // Surfaces, from the lowest to the highest.
        public static readonly Color SIDEBAR_BG = Color.FromArgb(15, 15, 16);
        public static readonly Color BG_DARK = Color.FromArgb(20, 20, 21);
        public static readonly Color CARD_BG = Color.FromArgb(25, 25, 27);
        public static readonly Color INPUT_BG = Color.FromArgb(35, 35, 37);
        public static readonly Color BUTTON_BG = INPUT_BG;
        public static readonly Color HOVER_BG = Color.FromArgb(46, 46, 49);

        // CARD_BORDER is a decoration between parts. CONTROL_EDGE shows where a field, button or check box is.
        public static readonly Color CARD_BORDER = HOVER_BG;
        public static readonly Color CONTROL_EDGE = Color.FromArgb(110, 110, 116);

        public static readonly Color TEXT_PRIMARY = Color.FromArgb(237, 237, 237);
        public static readonly Color TEXT_SECONDARY = Color.FromArgb(168, 168, 173);
        // A disabled control also loses its fill and its edge: this text alone is near the secondary text.
        public static readonly Color TEXT_DISABLED = Color.FromArgb(142, 142, 148);

        // Selection and emphasis are light, never a state color. The main action is the only light button on a page.
        public static readonly Color ACCENT = TEXT_PRIMARY;
        public static readonly Color MAIN_HOVER = Color.White;
        public static readonly Color MAIN_TEXT = BG_DARK;

        // States. Each one also has a shape and a word: see StateMark.
        // The live video draws obstacles in ERROR and the heading in INFO, so both stay saturated: a pale red is not a warning
        // over a bright image.
        public static readonly Color ERROR = Color.FromArgb(255, 96, 96);
        public static readonly Color ERROR_FILL = Color.FromArgb(179, 38, 30);
        public static readonly Color WARNING = Color.FromArgb(255, 181, 71);
        public static readonly Color SUCCESS = Color.FromArgb(92, 203, 150);
        public static readonly Color INFO = Color.FromArgb(85, 170, 255);

        // The product mark only: large text or a shape.
        public static readonly Color BRAND = Color.FromArgb(220, 30, 40);

        // Video overlay: saturated hues that read over any image. Overlay text sits on OVERLAY_PLATE.
        public static readonly Color OVERLAY_DETECTION = Color.FromArgb(50, 205, 50);
        public static readonly Color OVERLAY_TARGET = Color.FromArgb(255, 255, 0);
        public static readonly Color OVERLAY_GUIDE = Color.FromArgb(0, 255, 255);
        public static readonly Color OVERLAY_ROUTE = Color.FromArgb(0, 200, 255);
        public static readonly Color OVERLAY_AIRFRAME = Color.FromArgb(255, 0, 200);
        public static readonly Color OVERLAY_PLATE = Color.FromArgb(153, 0, 0, 0);

        // Type, in WPF pixels. Weights are normal and semibold only.
        public const string FONT_FAMILY = "Segoe UI";
        public const double TEXT_META = 12;
        public const double TEXT_DETAIL = 13; // the function below the name of a control
        public const double TEXT_BODY = 14;
        public const double TEXT_HEADING = 16;
        public const double TEXT_TITLE = 20;  // page title and state line
        public const double TEXT_FLIGHT = 28; // a value that is read from a distance
        public const float SIZE_BODY = 10.5f; // TEXT_BODY in points, for WinForms fonts

        /// <summary>Themed UI font. The caller owns the returned Font.</summary>
        public static Font Font(float size = SIZE_BODY, FontStyle style = FontStyle.Regular) =>
            new Font(FONT_FAMILY, size, style);

        // Space: 4, 8, 12, 16, 24, 32.
        public const int GAP = 8;          // inside a group
        public const int PAD = 12;         // inside a card or a window
        public const int GROUP_GAP = 16;   // between groups
        public const int SECTION_GAP = 24; // between sections, and at the page edge
        public const int EDGE_SMALL = 16;  // at the page edge of a small window

        // Sizes.
        public const double CONTROL_HEIGHT = 32;
        public const double ROW_HEIGHT = 36;
        public const double TARGET = 24;
        public const double PAGE_WIDTH = 1200; // a line of a table stays readable on a wide screen
        public const int SIDEBAR_WIDTH = 220;
    }
}
