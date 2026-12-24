// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Linq;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using Forms = System.Windows.Forms;

namespace NOMAD.MissionPlanner
{
    // Asks before NOMAD writes settings to the aircraft. Cancel has the focus, so Enter alone writes nothing.
    internal sealed class ControlChangeDialog : NOMADForm
    {
        private const int DialogWidth = 760, HighestDialog = 640;
        private const string Safety = "Remove the propellers first.";

        // All words of the question. A test reads them in place of the window.
        internal string Summary { get; }

        // "question" names the aircraft as on the page. "profile" is the NOMAD profile, which can be for a different aircraft.
        internal ControlChangeDialog(string question, string profile, string action, string note,
            IReadOnlyList<(string Setting, string Now, string New, string Meaning)> changes)
        {
            Text = "Aircraft settings";
            Summary = string.Join("\n", new[] { question, profile, Safety }.Concat(changes.Select(change =>
                change.Setting + ": " + change.Now + " → " + change.New + " " + change.Meaning)).Concat(new[] { note }));
            FormBorderStyle = Forms.FormBorderStyle.FixedDialog; StartPosition = Forms.FormStartPosition.CenterParent;
            MinimizeBox = MaximizeBox = ShowInTaskbar = false;
            var root = new DockPanel { Margin = new Thickness(NOMADTheme.SECTION_GAP) };
            var title = new TextBlock { Text = question, FontSize = NOMADTheme.TEXT_TITLE, FontWeight = FontWeights.SemiBold,
                TextWrapping = TextWrapping.Wrap };
            var subject = new TextBlock { Text = profile, Foreground = WpfTheme.SecondaryText, TextTrimming = TextTrimming.WordEllipsis,
                Margin = new Thickness(0, 0, 0, NOMADTheme.PAD) };
            var safety = new NoteLine { Margin = new Thickness(0, 0, 0, NOMADTheme.GROUP_GAP) };
            safety.Show(StateLevel.Warning, Safety);
            var remark = new TextBlock { Text = note, TextWrapping = TextWrapping.Wrap, Margin = new Thickness(0, NOMADTheme.GROUP_GAP, 0, 0) };
            var cancel = WpfUi.Action("Cancel", () => DialogResult = Forms.DialogResult.Cancel);
            var write = WpfUi.Action(action, () => DialogResult = Forms.DialogResult.OK);
            // The light look shows the next step. Cancel keeps the focus.
            WpfUi.SetMain(write, true);
            cancel.Margin = new Thickness(0); write.Margin = new Thickness(NOMADTheme.GAP, 0, 0, 0);
            var buttons = new StackPanel { Orientation = Orientation.Horizontal, HorizontalAlignment = HorizontalAlignment.Right,
                Margin = new Thickness(0, NOMADTheme.GROUP_GAP, 0, 0) };
            buttons.Children.Add(cancel); buttons.Children.Add(write);

            foreach (var part in new FrameworkElement[] { title, subject, safety }) { DockPanel.SetDock(part, System.Windows.Controls.Dock.Top); root.Children.Add(part); }
            foreach (var part in new FrameworkElement[] { buttons, remark }) { DockPanel.SetDock(part, System.Windows.Controls.Dock.Bottom); root.Children.Add(part); }
            root.Children.Add(new ScrollViewer { Content = Table(changes), VerticalScrollBarVisibility = ScrollBarVisibility.Auto, Focusable = false });
            root.PreviewKeyDown += (sender, args) =>
            { if (args.Key == Key.Escape) { DialogResult = Forms.DialogResult.Cancel; args.Handled = true; } };
            Controls.Add(WpfUi.Host(root));
            root.Measure(new Size(DialogWidth, double.PositiveInfinity));
            ClientSize = new System.Drawing.Size(DialogWidth, (int)Math.Min(HighestDialog, Math.Ceiling(root.DesiredSize.Height)));
            Shown += (sender, args) => cancel.Focus();
        }

        private static TableGrid Table(IReadOnlyList<(string Setting, string Now, string New, string Meaning)> changes)
        {
            var table = new TableGrid(("Setting", 1.2), ("Now", 1.2), ("New value", 1.4), ("What it means", 2.2));
            table.AddGroup(null);
            foreach (var change in changes) { table.AddRow(null, change.Setting, change.Now, change.New, change.Meaning); }
            return table;
        }
    }
}
