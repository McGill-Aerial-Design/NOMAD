// SPDX-License-Identifier: Apache-2.0
using System;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Documents;
using System.Windows.Forms.Integration;
using System.Windows.Interop;
using System.Windows.Media;

namespace NOMAD.MissionPlanner
{
    internal static class WpfUi
    {
        [System.Runtime.InteropServices.DllImport("user32.dll")]
        private static extern bool IsWindowVisible(IntPtr window);

        // A WinForms parent hides its native window, not the WPF element: check both. False without a host window.
        internal static bool OnScreen(UIElement element) => element.IsVisible &&
            PresentationSource.FromVisual(element) is HwndSource source && IsWindowVisible(source.Handle);

        // The WinForms form that hosts the element; null without a host window.
        internal static System.Windows.Forms.Form OwnerForm(Visual element) =>
            PresentationSource.FromVisual(element) is HwndSource source
                ? System.Windows.Forms.Control.FromChildHandle(source.Handle)?.FindForm() : null;

        internal static ElementHost Host(FrameworkElement content)
        {
            var margin = content.Margin;
            content.Resources.MergedDictionaries.Add(WpfTheme.Resources());
            TextElement.SetFontFamily(content, new FontFamily(NOMADTheme.FONT_FAMILY));
            TextElement.SetFontSize(content, NOMADTheme.SIZE_BODY * 96.0 / 72);
            TextElement.SetForeground(content, WpfTheme.Text);
            var host = new ElementHost
            {
                Dock = System.Windows.Forms.DockStyle.Fill, Child = content,
                BackColor = NOMADTheme.BG_DARK, Font = NOMADTheme.Font(),
            };
            // ElementHost clears the root margin when assigning Child.
            content.Margin = margin;
            return host;
        }

        // A click that fails gives a notification with the button text and the cause.
        internal static Button Action(string text, Action action) =>
            ActionButton(text, () => Guard.Try(text, action, Guard.NotifyClick));

        internal static Button Action(string text, Func<Task> action) =>
            ActionButton(text, () => _ = Guard.TryAsync(text, action, Guard.NotifyClick));

        private static Button ActionButton(string text, Action click)
        {
            var button = new Button { Content = text };
            System.Windows.Automation.AutomationProperties.SetName(button, text);
            button.Click += (sender, args) => click();
            return button;
        }

        internal static Border Card(UIElement child)
        {
            var card = new Border { Child = child };
            card.SetResourceReference(FrameworkElement.StyleProperty, "NomadCard");
            return card;
        }

        internal static TextBlock CardTitle(string text)
        {
            var title = new TextBlock { Text = text.ToUpperInvariant() };
            title.SetResourceReference(FrameworkElement.StyleProperty, "NomadCardTitle");
            return title;
        }

        internal static TextBlock Text(string text) => new TextBlock
        { Text = text, TextWrapping = TextWrapping.Wrap, Margin = new Thickness(0, 0, 0, NOMADTheme.GAP) };

        internal static TextBlock Section(string text) => new TextBlock
        {
            Text = text, TextWrapping = TextWrapping.Wrap, FontWeight = FontWeights.SemiBold,
            FontSize = NOMADTheme.SIZE_HEADING * 96.0 / 72, Foreground = WpfTheme.Accent,
            Margin = new Thickness(0, NOMADTheme.PAD, 0, NOMADTheme.GAP),
        };
    }
}
