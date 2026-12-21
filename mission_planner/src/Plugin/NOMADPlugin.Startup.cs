// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
// ============================================================
// NOMADPlugin.Startup.cs - Init-time helpers
// ============================================================
// Mission Planner version check and construction of the FlightData
// right-click and main menu-bar entries. Called once from Init().
// ============================================================

using System;
using System.Drawing;
using System.Windows.Forms;
using MissionPlanner;

namespace NOMAD.MissionPlanner
{
    public partial class NOMADPlugin
    {
        private NOMADMenuItem _nomadMenu;
        private ToolStripMenuItem[] _flightDataMenuItems = Array.Empty<ToolStripMenuItem>();

        private void RemoveFlightDataMenuItems()
        {
            if (Host?.FDMenuMap != null) { Host.FDMenuMap.Opening -= UpdateGoToItem; }
            _goToItem = null;
            foreach (var item in _flightDataMenuItems)
            {
                item.Owner?.Items.Remove(item);
                item.Dispose();
            }
            _flightDataMenuItems = Array.Empty<ToolStripMenuItem>();
        }

        private void RemoveMainMenu()
        {
            _nomadMenu?.Owner?.Items.Remove(_nomadMenu);
            _nomadMenu?.Dispose();
            _nomadMenu = null;
        }

        /// <summary>Log a warning when running on an untested Mission Planner version.</summary>
        private static void WarnIfUntestedMissionPlannerVersion()
        {
            try
            {
                string executable = System.Reflection.Assembly.GetEntryAssembly()?.Location;
                string fileVersion = string.IsNullOrEmpty(executable) ? null :
                    System.Diagnostics.FileVersionInfo.GetVersionInfo(executable).FileVersion;
                System.Version.TryParse(fileVersion, out var mpVersion);
                string warning = MissionPlannerVersion.GetWarning(mpVersion, NomadRelease.MissionPlannerTarget);
                if (warning != null)
                {
                    Log.Warn(warning);
                }
            }
            catch (Exception ex)
            {
                Log.Warn($"Could not determine Mission Planner version — {ex.Message}");
            }
        }

        /// <summary>Add NOMAD entries to the FlightData right-click map menu (if available).</summary>
        private void AddFlightDataMenuItems()
        {
            RemoveFlightDataMenuItems();
            try
            {
                if (Host?.FDMenuMap?.Items == null)
                    return;

                var openMainItem = new ToolStripMenuItem("NOMAD Full Control");
                openMainItem.Click += (s, e) => ShowMainScreen();

                var openPopOutItem = new ToolStripMenuItem("NOMAD Pop Out Window");
                openPopOutItem.Click += (s, e) => ShowPopOutWindow();

                var settingsItem = new ToolStripMenuItem("NOMAD Settings");
                settingsItem.Click += (s, e) => ShowSettings();

                var linkStatusItem = new ToolStripMenuItem("NOMAD Link Status");
                linkStatusItem.Click += (s, e) => ShowLinkHealthPanel();
                _goToItem = new ToolStripMenuItem(GoToText);
                _goToItem.Click += (s, e) => ConfirmGoTo();
                _flightDataMenuItems = new[] { openMainItem, openPopOutItem, settingsItem, linkStatusItem, _goToItem };
                Host.FDMenuMap.Items.AddRange(_flightDataMenuItems);
                Host.FDMenuMap.Opening += UpdateGoToItem;
            }
            catch (Exception ex)
            {
                Log.Error($"Could not add FlightData menu — {ex.Message}");
            }
        }

        // NOMAD fly to here: a separate NOMAD command beside Mission Planner's own "Fly To Here", which it does not
        // change. Enabled only when its preflight passes; the item text says why it is blocked.
        private const string GoToText = "NOMAD: fly to here through obstacles";
        private ToolStripMenuItem _goToItem;

        private void UpdateGoToItem(object sender, System.ComponentModel.CancelEventArgs args)
        {
            if (_goToItem == null) { return; }
            var player = EmbeddedVideoPlayer.GoToHost;
            string refusal;
            try
            {
                refusal = player == null ? "open the NOMAD Video page first." :
                    player.Dispatcher.Invoke(() => player.GoToRefusal());
            }
            catch (Exception ex)
            {
                Log.Error("Fly to here preflight failed: " + ex);
                refusal = "preflight failed (" + ex.GetType().Name + "; see the log).";
            }
            _goToItem.Enabled = refusal == null;
            _goToItem.Text = refusal == null ? GoToText : GoToText + " (blocked: " +
                (refusal.Length > 60 ? refusal.Substring(0, 57) + "..." : refusal) + ")";
            string warnings = refusal == null && player != null ? player.Dispatcher.Invoke(() => player.GoToWarnings()) : "";
            _goToItem.ToolTipText = refusal ?? "NOMAD flies the aircraft here around mapped obstacles, after a " +
                "confirmation." + (warnings.Length > 0 ? "\n" + warnings : "");
        }

        // One confirmation with distance and bearing before the aircraft moves.
        private void ConfirmGoTo()
        {
            try { ConfirmAndStartGoTo(); }
            catch (Exception ex)
            {
                Log.Error("Fly to here start failed: " + ex);
                MessageBox.Show(Host.MainForm, "Fly to here did not start: " + ex.GetType().Name + ". See the log.",
                    "NOMAD: fly to here not started");
            }
        }

        private void ConfirmAndStartGoTo()
        {
            var player = EmbeddedVideoPlayer.GoToHost;
            var point = Host.FDMenuMapPosition;
            string summary = player?.Dispatcher.Invoke(() => player.GoToSummary(point.Lat, point.Lng));
            string warnings = player?.Dispatcher.Invoke(() => player.GoToWarnings()) ?? "";
            if (summary == null)
            {
                MessageBox.Show(Host.MainForm, "Fly to here needs the NOMAD Video page and a fresh aircraft position.",
                    "NOMAD: fly to here");
                return;
            }
            var answer = MessageBox.Show(Host.MainForm, "NOMAD flies the aircraft " + summary + " to this point, " +
                "around mapped obstacles in the camera view.\n\nIt yaws in place first when the point is outside the " +
                "camera view. It holds within " + PlannedGoToLaw.ArrivalMeters.ToString("0") + " m of the point. " +
                "Unmapped obstacles are not avoided.\n\nStop it with \"Stop fly to here\" on the Video page, or " +
                "change the flight mode in Mission Planner." + (warnings.Length > 0 ? "\n\nWarning: " + warnings : "") +
                "\n\nStart?", "NOMAD: fly to here", MessageBoxButtons.YesNo,
                MessageBoxIcon.Warning, MessageBoxDefaultButton.Button2);
            if (answer != DialogResult.Yes) { return; }
            string refusal = player.Dispatcher.Invoke(() => player.StartGoTo(point.Lat, point.Lng));
            if (refusal != null) { MessageBox.Show(Host.MainForm, refusal, "NOMAD: fly to here not started"); }
        }

        // Read-only geo snapshot pins on the Flight Data map (FlightDataPins); the map exists once FlightData loads.
        private void AttachFlightDataPins()
        {
            try { FlightDataPins.Attach(Host?.FDGMapControl); }
            catch (Exception ex) { Log.Error($"Could not add the Flight Data map pins — {ex.Message}"); }
        }

        /// <summary>Add the NOMAD top-level menu to the Mission Planner menu bar.</summary>
        private void AddMainMenuItems()
        {
            try
            {
                var menuStrip = Host.MainForm.MainMenuStrip;
                if (menuStrip == null)
                    return;

                RemoveMainMenu();
                var nomadMenu = new NOMADMenuItem(menuStrip, IsMainScreenCurrent, ShowMainScreen);
                _nomadMenu = nomadMenu;
                menuStrip.Items.Insert(Math.Max(0, menuStrip.Items.Count - 1), nomadMenu);

                var openItem = new ToolStripMenuItem("Open NOMAD");
                openItem.Click += (s, e) => ShowMainScreen();
                nomadMenu.DropDownItems.Add(openItem);

                // Pop-out window option (for multi-monitor setups)
                var popOutItem = new ToolStripMenuItem("Pop Out to Window");
                popOutItem.Click += (s, e) => ShowPopOutWindow();
                nomadMenu.DropDownItems.Add(popOutItem);

                nomadMenu.DropDownItems.Add(new ToolStripSeparator());

                var tools = new ToolStripMenuItem("Tools");
                nomadMenu.DropDownItems.Add(tools);
                // Link Status (Multi-Link Failover)
                var linkStatusItem = new ToolStripMenuItem("Link Status (Failover)");
                linkStatusItem.ForeColor = _config.RouterClientEnabled ? Color.LimeGreen : Color.Gray;
                linkStatusItem.Click += (s, e) => ShowLinkHealthPanel();
                tools.DropDownItems.Add(linkStatusItem);

                var flightsItem = new ToolStripMenuItem("Flights…");
                flightsItem.Click += (s, e) => ShowFlights();
                tools.DropDownItems.Add(flightsItem);

                // HUD Video controls
                _hudVideoMenuItem = new ToolStripMenuItem("Start HUD Video");
                _hudVideoMenuItem.Click += OnHudVideoMenuClicked;
                tools.DropDownItems.Add(_hudVideoMenuItem);

                nomadMenu.DropDownItems.Add(new ToolStripSeparator());

                var settingsItem2 = new ToolStripMenuItem("Settings...");
                settingsItem2.Click += (s, e) => ShowSettings();
                nomadMenu.DropDownItems.Add(settingsItem2);

                var aboutItem = new ToolStripMenuItem("About NOMAD");
                aboutItem.Click += (s, e) => MessageBox.Show(Host.MainForm,
                    $"NOMAD Plugin v{Version}\n" +
                    $"McGill Aerial Design\n\n" +
                    $"Video: {_config.SelectedVideoInput?.Name ?? "Unconfigured"}\n" +
                    $"Router: {(_config.RouterClientEnabled ? "Enabled" : "Disabled")}",
                    "About NOMAD"
                );
                nomadMenu.DropDownItems.Add(aboutItem);
            }
            catch (Exception ex)
            {
                Log.Error($"Could not add main menu — {ex.Message}");
            }
        }
    }
}
