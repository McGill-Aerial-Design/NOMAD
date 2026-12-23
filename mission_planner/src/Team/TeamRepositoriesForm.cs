// SPDX-License-Identifier: Apache-2.0
using System;
using System.Drawing;
using System.Threading;
using System.Windows.Forms;
using Thickness = System.Windows.Thickness;
using Wpf = System.Windows.Controls;

namespace NOMAD.MissionPlanner
{
    // The two optional team repositories of this computer.
    [global::MissionPlanner.Utilities.PreventTheming]
    internal sealed class TeamRepositoriesForm : NOMADForm
    {
        private readonly CancellationTokenSource _closing = new CancellationTokenSource();
        private readonly Wpf.TextBox _configuration, _logs;
        private readonly Wpf.TextBlock _status;
        private readonly TeamSettings _settings;

        internal TeamRepositoriesForm(TeamSettings settings)
        {
            _settings = settings;
            Text = "Team repositories"; ClientSize = new Size(680, 380); MinimumSize = new Size(560, 360);
            StartPosition = FormStartPosition.CenterParent;
            var root = new Wpf.DockPanel { Margin = new Thickness(12) };
            var body = new Wpf.StackPanel();
            body.Children.Add(
                WpfUi.Text("Use private repositories of your team. Leave an address empty to turn that function off. " +
                "Git for Windows does the sign-in, and NOMAD does not store it."));
            _configuration = AddAddress(body, "Aircraft configurations", settings.ConfigurationRepository, false);
            _logs = AddAddress(body, "Flight logs", settings.FlightLogRepository, true);
            _status = WpfUi.Text(""); body.Children.Add(_status);
            var save = WpfUi.Action("Save", () => Guard.Try("Save of the team repositories", () =>
            {
                _settings.SetConfigurationRepository(_configuration.Text);
                _settings.FlightLogRepository = _logs.Text;
                _settings.Save(); DialogResult = DialogResult.OK;
            }, (name, error) => _status.Text = ErrorText.WithoutFolders(error.GetBaseException().Message)));
            var cancel = WpfUi.Action("Cancel", Close);
            save.IsDefault = true; cancel.IsCancel = true;
            root.PreviewKeyDown += (sender, args) =>
                { if (args.Key == System.Windows.Input.Key.Escape) { Close(); args.Handled = true; } };
            var buttons = new Wpf.WrapPanel(); buttons.Children.Add(save); buttons.Children.Add(cancel);
            Wpf.DockPanel.SetDock(buttons, Wpf.Dock.Bottom); root.Children.Add(buttons);
            root.Children.Add(new Wpf.ScrollViewer
                { Content = body, VerticalScrollBarVisibility = Wpf.ScrollBarVisibility.Auto });
            Controls.Add(WpfUi.Host(root));
            FormClosed += (sender, args) => _closing.Cancel();
        }

        private Wpf.TextBox AddAddress(Wpf.StackPanel body, string label, string address, bool onlyNewFiles)
        {
            body.Children.Add(WpfUi.Text(label));
            var box = new Wpf.TextBox { Text = address, ToolTip = "Example: https://github.com/team/repository" };
            System.Windows.Automation.AutomationProperties.SetName(box, label + " repository address");
            Wpf.Button test = null;
            test = WpfUi.Action("Test", async () =>
            {
                test.IsEnabled = false; _status.Text = "Test of " + label.ToLowerInvariant() +
                    "… Git can open a sign-in window.";
                string result = "";
                await Guard.TryAsync("Test of " + label, async () =>
                {
                    try
                    {
                        await new TeamRepository(box.Text.Trim(), true, onlyNewFiles).TestAsync(_closing.Token);
                        result = label + ": ready. The repository is private, and this computer can read and write it.";
                    }
                    catch (OperationCanceledException) when (_closing.IsCancellationRequested)
                    { Log.Info("Test of " + label + ": the window closed before the end."); }
                }, (name, error) => result = label + ": " + ErrorText.WithoutFolders(error.Message));
                if (_closing.IsCancellationRequested) { return; }
                _status.Text = result; test.IsEnabled = true;
            });
            System.Windows.Automation.AutomationProperties.SetName(test, "Test " + label);
            var row = new Wpf.DockPanel();
            Wpf.DockPanel.SetDock(test, Wpf.Dock.Right); row.Children.Add(test); row.Children.Add(box);
            body.Children.Add(row);
            return box;
        }
    }
}
