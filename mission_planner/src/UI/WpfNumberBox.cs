// SPDX-License-Identifier: Apache-2.0
using System;
using System.Globalization;
using System.Windows.Controls;

namespace NOMAD.MissionPlanner
{
    internal sealed class WpfNumberBox : TextBox
    {
        private string _loadedText;
        internal WpfNumberBox() { SetResourceReference(StyleProperty, typeof(TextBox)); }
        // For the message of each field that refuses a number.
        internal static string DecimalHint(CultureInfo culture) => "Use \"" + culture.NumberFormat.NumberDecimalSeparator +
            "\" for decimals.";
        internal decimal Minimum { get; set; }
        internal decimal Maximum { get; set; }
        internal int DecimalPlaces { get; set; }
        internal decimal Value
        {
            get
            {
                // No thousands separator: with it, "2,5" on an English computer is 25.
                if (!decimal.TryParse(Text, NumberStyles.AllowLeadingWhite | NumberStyles.AllowTrailingWhite |
                    NumberStyles.AllowLeadingSign | NumberStyles.AllowDecimalPoint, CultureInfo.CurrentCulture, out decimal value) ||
                    value < Minimum || value > Maximum || (Text != _loadedText && decimal.Round(value, DecimalPlaces) != value))
                {
                    throw new FormatException("\"" + Text + "\" is not accepted. Enter a value from " + Minimum + " to " + Maximum +
                        (DecimalPlaces == 0 ? " without decimals." : ". " + DecimalHint(CultureInfo.CurrentCulture)));
                }
                return value;
            }
            set { Text = value.ToString(CultureInfo.CurrentCulture); _loadedText = Text; }
        }
    }
}
