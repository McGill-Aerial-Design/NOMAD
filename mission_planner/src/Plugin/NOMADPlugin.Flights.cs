// SPDX-License-Identifier: Apache-2.0
using System;
using System.Windows.Forms;

namespace NOMAD.MissionPlanner
{
    public partial class NOMADPlugin
    {
        // Null while no flight log repository is set. The plugin loop reads it, and the UI thread changes it.
        private volatile FlightLogs _flights;
        private string _flightsProblem;

        private void ApplyFlightLogSettings()
        {
            try
            {
                _flightsProblem = null;
                string address = TeamSettings.Load().FlightLogRepository;
                if (address == (_flights?.Address ?? "")) { return; }
                var previous = _flights;
                _flights = null;
                previous?.Dispose();
                if (address != "") { _flights = new FlightLogs(address); }
            }
            // This optional function must not stop the plugin.
            catch (Exception error)
            {
                _flightsProblem = "NOMAD does not record flights. " + error.Message;
                Log.Error(_flightsProblem);
                NotificationService.Shared?.AddNotification(NotificationSeverity.Warning, NotificationCategory.System, "Flights", _flightsProblem);
            }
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
