// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Threading.Tasks;
using System.Windows.Forms;
using Thickness = System.Windows.Thickness;
using Wpf = System.Windows.Controls;

namespace NOMAD.MissionPlanner
{
    // The flights of this computer and their state.
    [global::MissionPlanner.Utilities.PreventTheming]
    internal sealed class FlightsForm : NOMADForm
    {
        private readonly FlightLogs _logs;
        private readonly Wpf.DataGrid _list;
        private readonly Wpf.TextBlock _status;
        private readonly Wpf.Button _send, _add, _open;
        private List<FlightItem> _flights = new List<FlightItem>();
        private string _hold = "", _unreadable = "";
        private bool _busy;

        internal FlightsForm(FlightLogs logs)
        {
            _logs = logs;
            Text = "Flights"; ClientSize = new Size(820, 520); MinimumSize = new Size(640, 400);
            StartPosition = FormStartPosition.CenterParent;
            var root = new Wpf.DockPanel { Margin = new Thickness(12) };
            var bottom = new Wpf.StackPanel();
            _status = WpfUi.Text(""); bottom.Children.Add(_status);
            _send = WpfUi.Action("Send now", () => Run("Send of flights", "Sending…", () => Task.Run(() => _logs.SendNow())));
            _add = WpfUi.Action("Add aircraft log…", AddAircraftLog);
            _open = WpfUi.Action("Open folder", () => Process.Start("explorer.exe", "\"" + Selected.Folder + "\""));
            var close = WpfUi.Action("Close", Close); close.IsCancel = true;
            var buttons = new Wpf.WrapPanel();
            foreach (var button in new[] { _send, _add, _open, close }) { buttons.Children.Add(button); }
            bottom.Children.Add(buttons);
            Wpf.DockPanel.SetDock(bottom, Wpf.Dock.Bottom); root.Children.Add(bottom);
            _list = new Wpf.DataGrid
            {
                IsReadOnly = true, AutoGenerateColumns = false, CanUserAddRows = false, CanUserDeleteRows = false,
                CanUserSortColumns = false, SelectionMode = Wpf.DataGridSelectionMode.Single,
                HeadersVisibility = Wpf.DataGridHeadersVisibility.Column,
            };
            System.Windows.Automation.AutomationProperties.SetName(_list, "Flights");
            string[] columns = { "Start", "Aircraft", "Armed", "State" };
            double[] widths = { 1.2, 1.5, 0.7, 3 };
            for (int i = 0; i < columns.Length; i++)
            {
                _list.Columns.Add(new Wpf.DataGridTextColumn { Header = columns[i],
                    Binding = new System.Windows.Data.Binding("[" + i + "]"),
                    Width = new Wpf.DataGridLength(widths[i], Wpf.DataGridLengthUnitType.Star) });
            }
            _list.SelectionChanged += (sender, args) => { ShowSelected(); EnableButtons(); };
            root.Children.Add(_list);
            root.PreviewKeyDown += (sender, args) =>
            { if (args.Key == System.Windows.Input.Key.Escape) { Close(); args.Handled = true; } };
            Controls.Add(WpfUi.Host(root));
            EnableButtons();
            Shown += (sender, args) => { _logs.Changed += OnChanged; OnChanged(); };
            FormClosed += (sender, args) => _logs.Changed -= OnChanged;
        }

        private FlightItem Selected => _list.SelectedIndex < 0 ? null : _flights[_list.SelectedIndex];

        // Flight files are read away from the UI thread.
        private void OnChanged() => Task.Run(() => Guard.Try("Flight list", ReadFlights, Guard.Notify));

        private void ReadFlights()
        {
            var unreadable = new List<string>();
            var flights = FlightLog.List(unreadable);
            string hold = _logs.Hold();
            UiAsync.RunSync(this, () => ShowFlights(flights, hold, string.Join("; ", unreadable)), "Flight list");
        }

        private void ShowFlights(List<FlightItem> flights, string hold, string unreadable)
        {
            _hold = hold; _unreadable = unreadable;
            string selected = Selected?.Record.Id;
            _flights = flights;
            _list.Items.Clear();
            foreach (var flight in flights)
            {
                var record = flight.Record;
                _list.Items.Add(new[] { record.Start.ToString("yyyy-MM-dd HH:mm"), record.AircraftName,
                    TimeSpan.FromSeconds(record.ArmedSeconds).ToString(@"h\:mm\:ss"), Describe(flight) });
            }
            _list.SelectedIndex = Math.Max(flights.FindIndex(flight => flight.Record.Id == selected),
                flights.Count > 0 ? 0 : -1);
            ShowSelected();
            EnableButtons();
        }

        // The list cuts a long state.
        private void ShowSelected()
        {
            if (_busy) { return; }
            _status.Text = _logs.Problem != "" ? "NOMAD cannot write the flight record: " + _logs.Problem
                : _logs.SendProblem != "" ? "NOMAD did not send the flights: " + _logs.SendProblem
                : _flights.Count == 0 && _unreadable == "" ? "No flights yet. NOMAD makes a record when the aircraft arms."
                : Selected == null ? "" : Describe(Selected);
            if (_unreadable != "")
            { _status.Text += "\nNOMAD cannot read these flight records and does not send them: " + _unreadable; }
        }

        private string Describe(FlightItem flight)
        {
            string state = flight.Unsaved ? flight.Message : flight.State == FlightState.Recording ? "In flight" :
                flight.State == FlightState.Sent ? "Sent"
                : flight.Message == "" ? "Waiting. " + _hold : "Waiting. " + flight.Message;
            return flight.Record.Missing.Count == 0 ? state : state + " Missing: " +
                string.Join("; ", flight.Record.Missing);
        }

        private void EnableButtons()
        {
            _send.IsEnabled = !_busy && _flights.Any(flight => flight.State == FlightState.Waiting);
            _add.IsEnabled = !_busy && Selected != null && Selected.State != FlightState.Recording;
            _open.IsEnabled = Selected != null;
        }

        private async Task AddAircraftLog()
        {
            var flight = Selected;
            using (var dialog = new OpenFileDialog
            {
                Title = "Aircraft log of " + flight.Record.Start.ToString("yyyy-MM-dd HH:mm"),
                Filter = "ArduPilot log (*.bin;*.log)|*.bin;*.log", CheckFileExists = true,
            })
            {
                if (dialog.ShowDialog(this) != DialogResult.OK) { return; }
                await AddLog(flight, dialog.FileName);
            }
        }

        private async Task AddLog(FlightItem flight, string path)
        {
            const string name = "Add aircraft log", stopped =
                "NOMAD did not add the aircraft log, because the settings changed. Add it again.";
            bool closed = false;
            await Run(name, "Compressing " + Path.GetFileName(path) + "…", () =>
                Task.Run(async () => closed = !await _logs.AddAircraftLogAsync(flight, path)));
            if (!closed) { return; }
            if (!IsDisposed) { _status.Text = stopped; return; }
            // The operator closed this window, and then saved the settings.
            NotificationService.Shared?.AddNotification(NotificationSeverity.Warning, NotificationCategory.System, name, stopped);
        }

        private async Task Run(string name, string message, Func<Task> work)
        {
            _busy = true; _status.Text = message; EnableButtons();
            string error = "";
            await Guard.TryAsync(name, work, (_, failure) =>
            {
                // A large log takes minutes, so the operator can close the window before the end.
                if (IsDisposed) { Guard.NotifyClick(name, failure); }
                error = ErrorText.WithoutFolders(failure.Message);
            });
            if (IsDisposed) { return; }
            _busy = false; ShowSelected(); EnableButtons();
            if (error != "") { _status.Text = error; }
        }
    }
}
