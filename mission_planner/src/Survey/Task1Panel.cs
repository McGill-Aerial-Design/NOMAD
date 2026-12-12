// SPDX-License-Identifier: Apache-2.0
using System;
using System.Linq;
using System.Windows;
using System.Windows.Controls;

namespace NOMAD.MissionPlanner
{
    // The AEAC 2027 Task 1 card in the Video view: the stage, the deer count, the 10 m clusters, the report preview
    // and Save report. It reads the player on each refresh: the player replaces its snapshot set at each clear.
    internal sealed class Task1Panel
    {
        private readonly NOMADConfig _config;
        private readonly Func<EmbeddedVideoPlayer> _player;
        private readonly CheckBox _stage1;
        private readonly TextBlock _stage, _deer, _clusters, _file, _status;
        private readonly TextBox _preview;
        private readonly Button _save;
        private bool _refreshing;
        internal FrameworkElement View { get; }

        internal Task1Panel(NOMADConfig config, Func<EmbeddedVideoPlayer> player)
        {
            _config = config;
            _player = player;
            var layout = new StackPanel();
            layout.Children.Add(WpfUi.CardTitle("Task 1 survey"));
            _stage1 = new CheckBox { Content = "Stage 1: clicks add sightings", Margin = new Thickness(0, 0, 0, 6) };
            _stage1.ToolTip = "On: a left click on the live video adds a deer sighting. Sightings within 15 m make a " +
                "herd centre on the map. Off: freeze over each herd and mark the deer (Stage 2).";
            System.Windows.Automation.AutomationProperties.SetName(_stage1, "Task 1 stage 1 sightings");
            _stage1.Checked += (sender, args) => SetStage1(true);
            _stage1.Unchecked += (sender, args) => SetStage1(false);
            layout.Children.Add(_stage1);
            layout.Children.Add(_stage = WpfUi.Text(""));
            layout.Children.Add(_deer = WpfUi.Text(""));
            layout.Children.Add(_clusters = WpfUi.Text(""));
            _preview = new TextBox
            {
                IsReadOnly = true, TextWrapping = TextWrapping.Wrap, Margin = new Thickness(0, 0, 0, 6),
                ToolTip = "The report text. Copy it, or save it as the report file.",
            };
            System.Windows.Automation.AutomationProperties.SetName(_preview, "Task 1 report preview");
            layout.Children.Add(_preview);
            layout.Children.Add(_file = WpfUi.Text(""));
            _file.Foreground = WpfTheme.SecondaryText;
            _save = WpfUi.Action("Save report", Save);
            _save.HorizontalAlignment = HorizontalAlignment.Left;
            _save.Margin = new Thickness(0, 0, 0, 6);
            layout.Children.Add(_save);
            layout.Children.Add(_status = WpfUi.Text(""));
            View = WpfUi.Card(layout);
            View.Margin = new Thickness(NOMADTheme.PAD, NOMADTheme.PAD, NOMADTheme.PAD, 0);
            Refresh();
        }

        internal string StatusText => _status.Text;
        internal string PreviewText => _preview.Text;

        // On the Video view timer.
        internal void Refresh()
        {
            var player = _player();
            _refreshing = true;
            _stage1.IsChecked = player?.Task1Stage1 == true;
            _refreshing = false;
            _stage1.IsEnabled = _save.IsEnabled = player != null;
            if (player == null)
            {
                _stage.Text = "No video input. Configure Settings → Video.";
                _deer.Text = _clusters.Text = _preview.Text = _file.Text = "";
                return;
            }
            var herds = player.Task1.Herds();
            _stage.Text = (player.Task1Stage1 ? "Stage 1: left-click each deer on the live video. " :
                "Stage 2: freeze over each herd and mark each deer. ") + player.Task1.Sightings.Count +
                " sightings in " + herds.Count + " herds (" + Task1Survey.HerdLinkMeters + " m link).";
            var report = player.GeoReport;
            _deer.Text = "Deer: " + player.Task1Deer.Count + " in " + player.GeoSnapshots.Snapshots.Count +
                " snapshots.";
            _clusters.Text = report == null ? "Clusters: none." : "Clusters (10 m link): " + string.Join(", ",
                report.Connected.Select(group => group.Members.Count).OrderByDescending(size => size)) + "." +
                string.Concat(report.Warnings.Select(warning => Environment.NewLine + warning));
            _clusters.Foreground = report?.Warnings.Count > 0 ? WpfTheme.Warning : WpfTheme.Text;
            string refusal = player.Task1ReportText(out string text);
            _preview.Text = refusal ?? text;
            refusal = Task1Survey.ReportFileName(_config.TeamName, out string name);
            _file.Text = refusal ?? "File: " + name;
            _file.Foreground = refusal == null ? WpfTheme.SecondaryText : WpfTheme.Warning;
        }

        private void SetStage1(bool on)
        {
            if (_refreshing) { return; }
            _player()?.SetTask1Stage1(on);
            Refresh();
        }

        internal void Save()
        {
            var player = _player();
            if (player == null) { return; }
            string refusal = player.SaveTask1Report(_config.TeamName, out string path);
            _status.Text = refusal ?? "Saved " + path + " at " + DateTime.Now.ToString("HH:mm:ss") + ".";
            _status.Foreground = refusal == null ? WpfTheme.Success : WpfTheme.Error;
            Refresh();
        }
    }
}
