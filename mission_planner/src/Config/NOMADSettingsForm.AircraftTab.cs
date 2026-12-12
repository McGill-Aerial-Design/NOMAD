// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System;
using System.Linq;
using System.Windows.Forms;
using ComboBox = System.Windows.Controls.ComboBox;
using TextBox = System.Windows.Controls.TextBox;
using Button = System.Windows.Controls.Button;
using TabPage = System.Windows.Controls.TabItem;
using Newtonsoft.Json;
using Newtonsoft.Json.Linq;

namespace NOMAD.MissionPlanner
{
    public partial class NOMADSettingsForm
    {
        private ComboBox _cmbAircraft, _cmbGimbalMountMode;
        private TextBox _txtAircraftName, _txtFlightController, _txtReceiver, _txtAircraftFirmware, _txtAirframe;
        private TextBox _txtTeamName;
        private Button _btnRemoveAircraft;
        private bool _loadingAircraft;

        private TabPage CreateAircraftTab()
        {
            var tab = CreateTabPage("Aircraft");
            AddSection(tab, "Aircraft profiles");
            _cmbAircraft = Choice(330);
            _cmbAircraft.DisplayMemberPath = nameof(AircraftProfile.Name);
            _cmbAircraft.SelectionChanged += AircraftSelectionChanged;
            _btnRemoveAircraft = WpfUi.Action("Remove", RemoveAircraft);
            AddLine(tab, _cmbAircraft, WpfUi.Action("New", () => AddAircraft(false)),
                WpfUi.Action("Copy", () => AddAircraft(true)), _btnRemoveAircraft);
            _txtAircraftName = new TextBox { Width = 440 };
            _txtAircraftName.TextChanged += (sender, args) => UpdateProfileContext();
            AddRow(tab, "Aircraft name:", _txtAircraftName);
            AddSection(tab, "Optional aircraft notes");
            AddRow(tab, "Flight controller:", _txtFlightController = new TextBox { Width = 440 });
            AddRow(tab, "Receiver / RC link:", _txtReceiver = new TextBox { Width = 440 });
            AddRow(tab, "Firmware:", _txtAircraftFirmware = new TextBox { Width = 440 });
            AddRow(tab, "Airframe:", _txtAirframe = new TextBox { Width = 440 });
            AddSection(tab, "AEAC 2027");
            AddRow(tab, "Team name (Task 1 report):", _txtTeamName = new TextBox { Width = 440 });
            AddSection(tab, "Custom controls");
            _cmbGimbalMountMode = Choice(260, "Retract", "Neutral", "MAVLink targeting", "RC targeting");
            AddRow(tab, "Gimbal mode preset:", _cmbGimbalMountMode);
            return tab;
        }

        private void LoadAircraftSettings()
        {
            _cmbAircraft.Items.Clear();
            foreach (var profile in Profiles.Aircraft) _cmbAircraft.Items.Add(profile);
            _cmbAircraft.SelectedItem = Profiles.Selected;
            _btnRemoveAircraft.IsEnabled = Profiles.Aircraft.Count > 1;
            _txtAircraftName.Text = Config.AircraftName;
            _txtFlightController.Text = Config.FlightControllerModel;
            _txtReceiver.Text = Config.ReceiverType;
            _txtAircraftFirmware.Text = Config.AircraftFirmware;
            _txtAirframe.Text = Config.Airframe;
            _txtTeamName.Text = Config.TeamName;
            _cmbGimbalMountMode.SelectedIndex = Config.GimbalMountMode;
            LoadPayloadList();

        }

        private void SaveAircraftSettings()
        {
            Config.AircraftName = _txtAircraftName.Text.Trim();
            Config.FlightControllerModel = _txtFlightController.Text.Trim();
            Config.ReceiverType = _txtReceiver.Text.Trim();
            Config.AircraftFirmware = _txtAircraftFirmware.Text.Trim();
            Config.Airframe = _txtAirframe.Text.Trim();
            Config.TeamName = _txtTeamName.Text.Trim();
            Config.GimbalMountMode = _cmbGimbalMountMode.SelectedIndex;
        }

        private void AircraftSelectionChanged(object sender, EventArgs args)
        {
            if (_loadingAircraft || !(_cmbAircraft.SelectedItem is AircraftProfile next) ||
                next.Id == Profiles.SelectedId)
            {
                return;
            }
            try
            {
                SaveSettings();
                Profiles.SelectedId = next.Id;
                LoadSettings();
            }
            catch (Exception error)
            {
                _loadingAircraft = true;
                _cmbAircraft.SelectedItem = Profiles.Selected;
                _loadingAircraft = false;
                MessageBox.Show(this, error.Message, "Aircraft profile requires review",
                    MessageBoxButtons.OK, MessageBoxIcon.Warning);
            }
        }

        private void AddAircraft(bool copy)
        {
            try
            {
                SaveSettings();
                var config = copy ? Config.Clone() : new NOMADConfig { ActuatorDefinitions = new JArray() };
                string prefix = copy ? Config.AircraftName + " copy" : "Aircraft";
                config.AircraftName = AvailableAircraftName(prefix);
                Profiles.Add(config);
                LoadSettings();
            }
            catch (Exception error)
            {
                MessageBox.Show(this, error.Message, "Aircraft profile requires review",
                    MessageBoxButtons.OK, MessageBoxIcon.Warning);
            }
        }

        private string AvailableAircraftName(string prefix)
        {
            for (int index = 1; ; index++)
            {
                string name = index == 1 ? prefix : prefix + " " + index;
                if (!Profiles.Aircraft.Any(profile =>
                    string.Equals(profile.Name, name, StringComparison.OrdinalIgnoreCase)))
                {
                    return name;
                }
            }
        }

        private void RemoveAircraft()
        {
            if (Profiles.Aircraft.Count <= 1)
            {
                return;
            }
            Profiles.RemoveSelected();
            LoadSettings();
        }

    }
}
