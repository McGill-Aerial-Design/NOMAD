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
            _txtAircraftName.Text = Config.AircraftName;
            _txtFlightController.Text = Config.FlightControllerModel;
            _txtReceiver.Text = Config.ReceiverType;
            _txtAircraftFirmware.Text = Config.AircraftFirmware;
            _txtAirframe.Text = Config.Airframe;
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
            Config.GimbalMountMode = _cmbGimbalMountMode.SelectedIndex;
        }

        private void AircraftSelectionChanged(object sender, EventArgs args)
        {
            ShowSelection();
            if (_loadingAircraft || !(_cmbAircraft.SelectedItem is AircraftProfile next) ||
                next.Id == Profiles.SelectedId)
            {
                return;
            }
            Review("Aircraft selection", "Aircraft profile requires review", () =>
            {
                SaveSettings();
                Profiles.SelectedId = next.Id;
                LoadSettings();
            }, () =>
            {
                _loadingAircraft = true;
                _cmbAircraft.SelectedItem = Profiles.Selected;
                _loadingAircraft = false;
            });
        }

        // Without an aircraft in the list, only the list, the export of the values in use and Cancel work.
        private void ShowSelection()
        {
            bool selected = _cmbAircraft.SelectedItem != null;
            var line = (System.Windows.Controls.Panel)_cmbAircraft.Parent;
            var tab = (System.Windows.Controls.Panel)line.Parent;
            foreach (System.Windows.UIElement item in line.Children.Cast<object>().Concat(tab.Children.Cast<object>())
                .Concat(_tabControl.Items.Cast<object>().Skip(1)).Concat(_actions.ContextMenu.Items.Cast<object>())
                .Except(new object[] { _cmbAircraft, line, _exportInUse }))
            { item.IsEnabled = selected; }
            _save.IsEnabled = selected && _canSave;
            _btnRemoveAircraft.IsEnabled = selected && Profiles.Aircraft.Count > 1;
        }

        private void AddAircraft(bool copy)
        {
            Review("New aircraft profile", "Aircraft profile requires review", () =>
            {
                SaveSettings();
                var config = copy ? Config.Clone() : new NOMADConfig { ActuatorDefinitions = new JArray() };
                string prefix = copy ? Config.AircraftName + " copy" : "Aircraft";
                config.AircraftName = AvailableAircraftName(prefix);
                Profiles.Add(config);
                LoadSettings();
            });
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
