// SPDX-License-Identifier: Apache-2.0
using System;
using System.Linq;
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
            ThemeMenus(content);
            TextElement.SetFontFamily(content, WpfTheme.Font);
            TextElement.SetFontSize(content, NOMADTheme.TEXT_BODY);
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

        // A menu opens in its own window, outside the tree that has the theme.
        private static void ThemeMenus(DependencyObject item)
        {
            (item as FrameworkElement)?.ContextMenu?.Resources.MergedDictionaries.Add(WpfTheme.Resources());
            foreach (var child in LogicalTreeHelper.GetChildren(item).OfType<DependencyObject>()) { ThemeMenus(child); }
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

        // The look of a button. A page has one main action. A danger button says what it does.
        internal static void SetMain(Button button, bool main) => SetLook(button, main ? "NomadMainButton" : "NomadButton");
        internal static Button Danger(Button button) { SetLook(button, "NomadDangerButton"); return button; }
        internal static Button Quiet(Button button) { SetLook(button, "NomadQuietButton"); return button; }
        private static void SetLook(Button button, string style) => button.SetResourceReference(FrameworkElement.StyleProperty, style);

        internal static Border Card(UIElement child)
        {
            var card = new Border { Child = child };
            card.SetResourceReference(FrameworkElement.StyleProperty, "NomadCard");
            return card;
        }

        internal static TextBlock CardTitle(string text)
        {
            var title = new TextBlock { Text = text };
            title.SetResourceReference(FrameworkElement.StyleProperty, "NomadCardTitle");
            return title;
        }

        internal static TextBlock Text(string text) => new TextBlock
        { Text = text, TextWrapping = TextWrapping.Wrap, Margin = new Thickness(0, 0, 0, NOMADTheme.GAP) };

        internal static TextBlock Section(string text) => new TextBlock
        {
            Text = text, TextWrapping = TextWrapping.Wrap, FontWeight = FontWeights.SemiBold, FontSize = NOMADTheme.TEXT_HEADING,
            Margin = new Thickness(0, NOMADTheme.GROUP_GAP, 0, NOMADTheme.GAP),
        };
    }
}
