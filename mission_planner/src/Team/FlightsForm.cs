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
        private bool _busy;
        internal Func<bool> ConfirmLanding;

        internal FlightsForm(FlightLogs logs)
        {
            _logs = logs;
            ConfirmLanding = () => MessageBox.Show(this, "NOMAD did not see the aircraft land. Is every aircraft on the ground and disarmed?",
                "Send flights", MessageBoxButtons.YesNo, MessageBoxIcon.Warning, MessageBoxDefaultButton.Button2) == DialogResult.Yes;
            Text = "Flights"; ClientSize = new Size(820, 520); MinimumSize = new Size(640, 400);
            StartPosition = FormStartPosition.CenterParent;
            var root = new Wpf.DockPanel { Margin = new Thickness(12) };
            var bottom = new Wpf.StackPanel();
            _status = WpfUi.Text(""); bottom.Children.Add(_status);
            _send = WpfUi.Action("Send now", SendNow);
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
        private void OnChanged() => Task.Run(() =>
        {
            var flights = FlightLog.List();
            UiAsync.RunSync(this, () => ShowFlights(flights), "flights");
        });

        internal void ShowFlights(List<FlightItem> flights)
        {
            string selected = Selected?.Record.Id;
            _flights = flights;
            _list.Items.Clear();
            foreach (var flight in flights)
            {
                var record = flight.Record;
                _list.Items.Add(new[] { record.Start.ToString("yyyy-MM-dd HH:mm"), record.AircraftName,
                    TimeSpan.FromSeconds(record.ArmedSeconds).ToString(@"h\:mm\:ss"), Describe(flight) });
            }
            _list.SelectedIndex = Math.Max(flights.FindIndex(flight => flight.Record.Id == selected), flights.Count > 0 ? 0 : -1);
            ShowSelected();
            EnableButtons();
        }

        // The list cuts a long state.
        private void ShowSelected()
        {
            if (_busy) { return; }
            _status.Text = _logs.Problem != "" ? "NOMAD cannot write the flight record: " + _logs.Problem : _flights.Count == 0 ? "No flights yet. NOMAD makes a record when the aircraft arms."
                : Selected == null ? "" : Describe(Selected);
        }

        internal static string Describe(FlightItem flight)
        {
            string state = flight.State == FlightState.Recording ? "In flight" : flight.State == FlightState.Sent ? "Sent"
                : !flight.Landed ? "Waiting. NOMAD did not see the aircraft land. Connect it while it is disarmed, or click Send now."
                : flight.Message == "" ? "Waiting. NOMAD sends it after you disconnect in Mission Planner." : "Waiting. " + flight.Message;
            return flight.Record.Missing.Count == 0 ? state : state + " Missing: " + string.Join("; ", flight.Record.Missing);
        }

        private void EnableButtons()
        {
            _send.IsEnabled = !_busy && _flights.Any(flight => flight.State == FlightState.Waiting);
            _add.IsEnabled = !_busy && Selected != null && Selected.State != FlightState.Recording;
            _open.IsEnabled = Selected != null;
        }

        private void SendNow()
        {
            bool confirm;
            try { confirm = _logs.NeedsLandingConfirmation; }
            catch (Exception error) when (error is IOException || error is UnauthorizedAccessException) { _status.Text = error.Message; return; }
            if (confirm && !ConfirmLanding()) { return; }
            Run("Sending…", () => _logs.SendNow(confirm));
        }

        private void AddAircraftLog()
        {
            var flight = Selected;
            using (var dialog = new OpenFileDialog
            {
                Title = "Aircraft log of " + flight.Record.Start.ToString("yyyy-MM-dd HH:mm"),
                Filter = "ArduPilot log (*.bin;*.log)|*.bin;*.log", CheckFileExists = true,
            })
            {
                if (dialog.ShowDialog(this) != DialogResult.OK) { return; }
                string path = dialog.FileName;
                Run("Compressing " + Path.GetFileName(path) + "…", () => Task.Run(() => _logs.AddAircraftLogAsync(flight, path)));
            }
        }

        private async void Run(string message, Func<Task> work)
        {
            _busy = true; _status.Text = message; EnableButtons();
            string error = "";
            try { await work(); }
            catch (Exception failure) { error = failure.Message; }
            if (IsDisposed) { return; }
            _busy = false; ShowSelected(); EnableButtons();
            if (error != "") { _status.Text = error; }
        }
    }
}
