// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Concurrent;
using System.Text.RegularExpressions;
using System.Windows.Forms;

namespace NOMAD.MissionPlanner
{
    public partial class NOMADPlugin
    {
        // Null while no flight log repository is set. The plugin loop reads it, and the UI thread changes it.
        private volatile FlightLogs _flights;
        // Replaced services. The plugin loop closes them, because the disk can be slow and must not hold the UI thread.
        private readonly ConcurrentQueue<FlightLogs> _oldFlights = new ConcurrentQueue<FlightLogs>();
        private string _flightsProblem;

        // Plugin loop and exit. The new service must not see the record of the old one, so the old one closes first.
        private FlightLogs CurrentFlights()
        {
            var flights = _flights;
            while (_oldFlights.TryDequeue(out var old)) { old.Dispose(); }
            return flights;
        }

        private void ApplyFlightLogSettings()
        {
            // This optional function must not stop the plugin.
            Guard.Try("Flight logs", () =>
            {
                _flightsProblem = null;
                string address = TeamSettings.Load().FlightLogRepository;
                if (address == (_flights?.Address ?? "")) { return; }
                var previous = _flights;
                if (previous != null) { _oldFlights.Enqueue(previous); }
                _flights = null;
                if (address != "") { _flights = new FlightLogs(address); }
            }, (name, error) =>
            {
                // Without the folders, which contain the name of the user. The log has the full error.
                string cause = Regex.Replace(error.Message, @"(?:[A-Za-z]:|\\)\\(?:[^\\'""\r\n]+\\)*", "");
                _flightsProblem = (_flights == null ? "NOMAD does not record flights. " :
                    "NOMAD did not read the team settings. It continues to use the earlier flight log repository. ") + cause;
                NotificationService.Shared?.AddNotification(NotificationSeverity.Warning, NotificationCategory.System,
                    "Flights", _flightsProblem);
            });
        }

        private void ShowFlights()
        {
            var flights = _flights;
            if (flights == null)
            {
                MessageBox.Show(Host.MainForm, _flightsProblem ??
                    "Enter a flight log repository first: Settings, Preferences, Team repositories.", "Flights", MessageBoxButtons.OK, MessageBoxIcon.Information);
                return;
            }
            using (var form = new FlightsForm(flights)) { form.ShowDialog(Host.MainForm); }
        }
    }
}
