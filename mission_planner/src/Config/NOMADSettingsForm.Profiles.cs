// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors

using System;
using System.IO;
using System.Windows.Forms;

namespace NOMAD.MissionPlanner
{
    public partial class NOMADSettingsForm
    {
        private void BtnLoadConfig_Click(object sender, EventArgs e)
        {
            using (var dialog = new OpenFileDialog
            {
                Filter = "NOMAD configuration (*.json)|*.json|All files (*.*)|*.*",
                Title = "Load NOMAD Configuration"
            })
            {
                if (dialog.ShowDialog(this) != DialogResult.OK) return;

                Guard.Try("Load of a configuration", () =>
                {
                    LoadAircraftConfiguration(NOMADConfig.LoadFromFile(dialog.FileName));
                    LoadSettings();
                    MessageBox.Show(
                        "Configuration loaded. Review the settings, then click Save to make this profile active.",
                        "NOMAD Configuration",
                        MessageBoxButtons.OK,
                        MessageBoxIcon.Information
                    );
                }, (name, error) => MessageBox.Show($"Could not load the configuration:\n{error.Message}", "Load Configuration",
                    MessageBoxButtons.OK, MessageBoxIcon.Error));
            }
        }

        private void LoadAircraftConfiguration(NOMADConfig imported)
        {
            var candidate = Profiles.Clone();
            if (string.IsNullOrWhiteSpace(imported.AircraftName))
            {
                imported.AircraftName = candidate.Selected.Name;
            }
            candidate.Selected.Config = imported.Clone();
            candidate.Validate();
            Profiles = candidate;
        }

        // Where to export; null after Cancel. A test cannot use the Windows dialog, so it replaces this.
        private readonly Func<string> _askExportPath;

        private string AskExportPath()
        {
            if (MessageBox.Show("Review connection URLs and device details before sharing.", "Export NOMAD Configuration",
                MessageBoxButtons.OKCancel, MessageBoxIcon.Warning) != DialogResult.OK) { return null; }
            using (var dialog = new SaveFileDialog
            {
                AddExtension = true,
                DefaultExt = "json",
                FileName = $"nomad-config-{DateTime.Now:yyyyMMdd-HHmm}.json",
                Filter = "NOMAD configuration (*.json)|*.json|All files (*.*)|*.*",
                InitialDirectory = Environment.GetFolderPath(Environment.SpecialFolder.MyDocuments),
                OverwritePrompt = true,
                Title = "Export NOMAD Configuration"
            })
            { return dialog.ShowDialog(this) == DialogResult.OK ? dialog.FileName : null; }
        }

        private void Export(Func<NOMADConfig> config)
        {
            string path = _askExportPath();
            if (path == null) { return; }
            Guard.Try("Export of the configuration", () =>
            {
                config().ExportToFile(path);
                MessageBox.Show($"Configuration exported to:\n{Path.GetFullPath(path)}", "NOMAD Configuration",
                    MessageBoxButtons.OK, MessageBoxIcon.Information);
            }, (name, error) => MessageBox.Show($"Could not export the configuration:\n{error.Message}", "Export Configuration",
                MessageBoxButtons.OK, MessageBoxIcon.Error));
        }
    }
}
