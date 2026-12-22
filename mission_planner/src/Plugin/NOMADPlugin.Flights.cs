// SPDX-License-Identifier: Apache-2.0
using System;
using System.Windows.Forms;

namespace NOMAD.MissionPlanner
{
    public partial class NOMADPlugin
    {
        // Null while no flight log repository is set. The plugin loop reads it, and the UI thread changes it.
        private volatile FlightLogs _flights;

        private void ApplyFlightLogSettings()
        {
            try
            {
                string address = TeamSettings.Load().FlightLogRepository;
                if (address == (_flights?.Address ?? "")) { return; }
                var previous = _flights;
                _flights = null;
                previous?.Dispose();
                if (address != "") { _flights = new FlightLogs(address); }
            }
            // This optional function must not stop the plugin.
            catch (Exception error) { Log.Error("Flight logs did not start: " + error.Message); }
        }

        private void ShowFlights()
        {
            var flights = _flights;
            if (flights == null)
            {
                MessageBox.Show(Host.MainForm, "Enter a flight log repository first: Settings, Preferences, Team repositories.",
                    "Flights", MessageBoxButtons.OK, MessageBoxIcon.Information);
                return;
            }
            using (var form = new FlightsForm(flights)) { form.ShowDialog(Host.MainForm); }
        }
    }
}
