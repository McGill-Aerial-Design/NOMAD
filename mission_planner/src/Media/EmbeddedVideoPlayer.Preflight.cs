// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Windows;
using System.Windows.Automation;
using System.Windows.Controls;

namespace NOMAD.MissionPlanner
{
    // The fly follow preflight: every start check with its current state, before the operator presses Fly follow.
    public partial class EmbeddedVideoPlayer
    {
        private const double PreflightSeconds = .5;
        private List<PreflightItem> _preflight;
        private string _flyFollowTip = FlyFollowHelp;
        private long _preflightTicks;

        private List<PreflightItem> FlyFollowPreflight() => TargetFollowController.Preflight(
            OutputController.CaptureTarget(_aircraft), IsTracking, _input.TrackingCalibrated, _session.DepthEnabled,
            ScanSecondsNow(), camera: _input);

        // The measured depth frame interval; null before two frames or when the last frame is over 2 s old.
        private double? ScanSecondsNow() => double.IsNaN(_scanSeconds) ||
            (Stopwatch.GetTimestamp() - _lastDepthCaptured) / (double)Stopwatch.Frequency > DepthAliveSeconds ?
            (double?)null : _scanSeconds;

        private void InitializePreflight()
        {
            long closedTicks = 0;
            VideoControls.PreflightFlyout.Closed += (sender, args) => closedTicks = Stopwatch.GetTimestamp();
            VideoControls.PreflightButton.Click += (sender, args) =>
            {
                // At most half the video high, so the card that opens at the video top never covers its centre.
                VideoControls.PreflightCard.MaxHeight = PreflightCardHeight(_surface.ActualHeight);
                VideoControls.PreflightFlyout.IsOpen = !VideoControls.PreflightFlyout.IsOpen &&
                    (Stopwatch.GetTimestamp() - closedTicks) / (double)Stopwatch.Frequency > .3;
            };
        }

        internal static double PreflightCardHeight(double videoHeight) => Math.Max(120, videoHeight / 2 - 8);

        // The Fly follow tooltip while fly follow is off. Reads the preflight at most every 0.5 s and rebuilds the
        // card only when an item changed; otherwise it returns the cached text.
        private string FlyFollowTip()
        {
            long now = Stopwatch.GetTimestamp();
            if (_preflight != null && (now - _preflightTicks) / (double)Stopwatch.Frequency < PreflightSeconds)
            { return _flyFollowTip; }
            _preflightTicks = now;
            var items = FlyFollowPreflight();
            if (SamePreflight(_preflight, items)) { return _flyFollowTip; }
            _preflight = items;
            _flyFollowTip = ShowPreflight(VideoControls, items) + "\n\n" + FlyFollowHelp;
            return _flyFollowTip;
        }

        private static bool SamePreflight(List<PreflightItem> old, List<PreflightItem> items)
        {
            if (old == null || old.Count != items.Count) { return false; }
            for (int index = 0; index < items.Count; index++)
            {
                if (old[index].Name != items[index].Name || old[index].State != items[index].State ||
                    old[index].Current != items[index].Current) { return false; }
            }
            return true;
        }

        // Fills the preflight card and the state mark; returns the summary: "Ready", "Check: <the camera delay>"
        // or "Blocked: <first fix>".
        // The mark is a symbol and a colour, so it does not rely on colour alone.
        internal static string ShowPreflight(VideoToolbarView controls, IReadOnlyList<PreflightItem> items)
        {
            var rows = controls.PreflightRows;
            rows.Children.Clear(); rows.RowDefinitions.Clear();
            PreflightItem first = null, delay = null;
            bool unknownOnly = true;
            int header = AddPreflightRow(rows);
            foreach (var (column, title) in new[] { (1, "Check"), (2, "Now"), (3, "Needs") })
            { AddPreflightCell(rows, header, column, title, WpfTheme.SecondaryText).FontWeight = FontWeights.SemiBold; }
            foreach (var item in items)
            {
                bool blocks = item.State == PreflightState.Fail || item.State == PreflightState.Unknown;
                if (blocks && first == null) { first = item; }
                if (item.State == PreflightState.Warn && item.Name == FollowPreflight.CameraDelayName) { delay = item; }
                if (item.State == PreflightState.Fail) { unknownOnly = false; }
                int row = AddPreflightRow(rows);
                AddPreflightCell(rows, row, 0, Mark(item.State), Brush(item.State)).FontWeight = FontWeights.Bold;
                AddPreflightCell(rows, row, 1, item.Name, WpfTheme.Text);
                AddPreflightCell(rows, row, 2, item.Current, Brush(item.State));
                AddPreflightCell(rows, row, 3, item.Required, WpfTheme.SecondaryText);
                if (item.State == PreflightState.Pass) { continue; }
                var fix = AddPreflightCell(rows, AddPreflightRow(rows), 1, item.Fix, WpfTheme.SecondaryText);
                Grid.SetColumnSpan(fix, 3);
                fix.TextWrapping = TextWrapping.Wrap; fix.MaxWidth = 500; fix.Margin = new Thickness(0, 0, 0, 4);
            }
            var state = first != null ? unknownOnly ? PreflightState.Unknown : PreflightState.Fail :
                delay == null ? PreflightState.Pass : PreflightState.Warn;
            string summary = first == null ? delay == null ? "Ready" : "Check: " + delay.Fix : "Blocked: " + first.Fix;
            controls.PreflightMark.Text = Mark(state);
            controls.PreflightMark.Foreground = Brush(state);
            controls.PreflightButton.ToolTip = "Fly follow preflight: " + summary;
            AutomationProperties.SetName(controls.PreflightButton, "Fly follow preflight: " +
                (first != null ? "blocked" : delay != null ? "check the camera delay" : "ready"));
            return summary;
        }

        private static int AddPreflightRow(Grid rows)
        {
            rows.RowDefinitions.Add(new RowDefinition { Height = GridLength.Auto });
            return rows.RowDefinitions.Count - 1;
        }

        private static TextBlock AddPreflightCell(Grid rows, int row, int column, string text,
            System.Windows.Media.Brush brush)
        {
            var cell = new TextBlock { Text = text, Foreground = brush, Margin = new Thickness(0, 1, 10, 1) };
            Grid.SetRow(cell, row); Grid.SetColumn(cell, column);
            rows.Children.Add(cell);
            return cell;
        }

        private static string Mark(PreflightState state) =>
            state == PreflightState.Pass ? "✓" : state == PreflightState.Fail ? "✗" :
            state == PreflightState.Warn ? "!" : "?";

        private static System.Windows.Media.Brush Brush(PreflightState state) =>
            state == PreflightState.Pass ? WpfTheme.Success : state == PreflightState.Fail ? WpfTheme.Error :
            state == PreflightState.Warn ? WpfTheme.Warning : WpfTheme.SecondaryText;
    }
}
