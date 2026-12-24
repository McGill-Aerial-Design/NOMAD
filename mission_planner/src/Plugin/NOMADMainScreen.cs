// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
// ============================================================
// NOMAD Main Screen - Full-Page Mission Planner Integration
// ============================================================
// A complete sidebar-based interface for NOMAD operations in Mission Planner.
// Similar to HWConfig/SWConfig pages with BackstageView sidebar navigation.
//
// Features:
// - Sidebar navigation (left panel) with section buttons
// - Main content area on the right
// - Dashboard as the default/home view
// - Clean, modern dark theme design
// ============================================================

using System;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;
using System.Threading.Tasks;
using System.Windows.Forms;
using MissionPlanner;
using MissionPlanner.Controls;
using MissionPlanner.Plugin;
using Button = System.Windows.Controls.Button;
using Label = System.Windows.Controls.TextBlock;

namespace NOMAD.MissionPlanner
{
    /// <summary>
    /// Full-page NOMAD screen with sidebar navigation.
    /// This is the main screen that appears when clicking NOMAD in the top navigation.
    /// Inherits from MyUserControl to integrate with Mission Planner's MainSwitcher system.
    /// </summary>
    [global::MissionPlanner.Utilities.PreventTheming]
    public partial class NOMADMainScreen : MyUserControl, IActivate, IDeactivate
    {
        // ============================================================
        // Fields
        // ============================================================

        private MAVLinkConnectionManager _connectionManager;
        private NOMADConfig _config;
        private NOMADConfig _observedStaticConfig;
        private MAVLinkConnectionManager _observedStaticConnectionManager;

        // Layout panels
        private Panel _sidebarPanel;
        private Panel _contentPanel;
        private Panel _viewContainer;

        // Sidebar buttons
        private Button _btnDashboard;
        private Button _btnControls;
        private Button _btnBoundaries;
        private Button _btnVideo;
        private Button _btnLinks;
        private Button _btnSimulation;
        private Label _aircraftLabel;
        private readonly PageHeader _pageHeader = new PageHeader();
        private Control _pageHeaderHost;

        // Content views
        private UserControl _currentView;
        private string _currentViewName = "Dashboard", _pageTitle = "";
        private NOMADDashboardView _dashboardView;
        private NOMADControlsView _controlsView;
        private NativeFenceSetupView _boundaryView;
        private NOMADVideoView _videoView;
        private NOMADLinksView _linksView;
        private NOMADSimulationView _simulationView;
        private static Func<SimulationSession> _simulation;
        internal static void SetSimulationFactory(Func<SimulationSession> simulation) { _simulation = simulation; }


        // Update timer
        private System.Windows.Forms.Timer _updateTimer;
        // An arm state must be new. The interval of the other timer is a setting, and it can be 5 s.
        private readonly System.Windows.Forms.Timer _headerTimer = new System.Windows.Forms.Timer { Interval = 500 };

        // Static configuration (set by the plugin before this screen is shown)
        private static System.Threading.CancellationToken _videoShutdown;
        private static Action _showSettings;
        private static Func<NOMADConfig, string, bool> _selectVideoInput;
        private static Func<NOMADConfig, string, Action<VideoInputProfile>, Task<bool>> _updateVideoInput;
        internal static Func<NOMADConfig, string, Action<VideoInputProfile>, Task<bool>> UpdateVideoInput =>
            _updateVideoInput == null ? null
                : (Func<NOMADConfig, string, Action<VideoInputProfile>, Task<bool>>)UpdateCurrentVideoInput;
        private static Task<bool> UpdateCurrentVideoInput(NOMADConfig config, string input, Action<VideoInputProfile> change) =>
            _updateVideoInput?.Invoke(config, input, change) ?? Task.FromResult(false);
        internal static void SetVideoInputUpdate(Func<NOMADConfig, string, Action<VideoInputProfile>, Task<bool>> update)
        { _updateVideoInput = update; }
        internal static Func<NOMADConfig, string, bool> SelectVideoInput => _selectVideoInput == null
            ? null : (Func<NOMADConfig, string, bool>)SelectCurrentVideoInput;
        private static bool SelectCurrentVideoInput(NOMADConfig config, string name) =>
            _selectVideoInput?.Invoke(config, name) == true;
        internal static void SetVideoInputSelection(Func<NOMADConfig, string, bool> selectInput)
        { _selectVideoInput = selectInput; }
        internal static TerminationController Termination => _staticTermination;
        internal static void SetVideoShutdown(System.Threading.CancellationToken token, Action showSettings = null)
        {
            _videoShutdown = token;
            _showSettings = showSettings;
        }
        private static NOMADConfig _staticConfig;
        private static MAVLinkConnectionManager _staticConnectionManager;
        private static FenceSetupInput _staticFenceSetupInput;
        private static TerminationController _staticTermination;
        internal static void SetTerminationController(TerminationController controller) { _staticTermination = controller; }
        internal static void SetFenceSetupInput(FenceSetupInput input)
        {
            if (!ReferenceEquals(_staticFenceSetupInput, input)) { _staticFenceSetupInput?.Drafts?.Dispose(); }
            _staticFenceSetupInput = input;
        }

        /// <summary>
        /// Sets the static configuration used by the MainSwitcher-created instance.
        /// Call this from the plugin before showing the NOMAD screen.
        /// Configuration shared with the plugin-owned screen.
        /// </summary>
        public static void SetStaticConfig(
            NOMADConfig config,
            MAVLinkConnectionManager connectionManager = null)
        {
            _staticConfig = config;
            _staticConnectionManager = connectionManager;
            // Also a screen that is not visible: its video would keep the old receiver, and that blocks the new one.
            foreach (var screen in Screens.ToArray())
            { Guard.Try("NOMAD screen update", screen.RefreshConfiguration, Guard.Notify); }
        }

        // The main screen and the pop-out window. UI thread only.
        private static readonly List<NOMADMainScreen> Screens = new List<NOMADMainScreen>();

        // The operator selected another video input: each window changes now, not at its next update.
        internal static void RefreshVideoInputs()
        {
            foreach (var screen in Screens.ToArray())
            { Guard.Try("Video input change", screen.RefreshVideoInput, Guard.Notify); }
        }

        private void RefreshVideoInput()
        {
            _dashboardView?.RefreshVideoInput();
            _videoView?.UpdateData();
        }

        // ============================================================
        // Constructor
        // ============================================================

        /// <summary>
        /// Parameterless constructor required for MainSwitcher.
        /// Uses static configuration set via SetStaticConfig().
        /// </summary>
        public NOMADMainScreen() : this(_staticConfig, _staticConnectionManager)
        {
        }

        /// <summary>
        /// Full constructor with explicit dependencies.
        /// </summary>
        public NOMADMainScreen(NOMADConfig config, MAVLinkConnectionManager connectionManager = null)
        {
            _config = config ?? NOMADProfiles.Load().Selected.Config;
            _connectionManager = connectionManager;
            _observedStaticConfig = _staticConfig;
            _observedStaticConnectionManager = _staticConnectionManager;

            InitializeUI();
            _headerTimer.Tick += (sender, args) => ShowPageHeader();

            Screens.Add(this);
            // Don't start timer yet - wait for Activate()
        }

        // ============================================================
        // IActivate / IDeactivate Implementation
        // ============================================================

        /// <summary>
        /// Called when this screen becomes active.
        /// </summary>
        public void Activate()
        {
            RefreshConfiguration();
            StartUpdateTimer();
            ShowView(_currentViewName);
            ShowPageHeader();
            _dashboardView?.RefreshVideoInput();
            _videoView?.UpdateData();
        }

        /// <summary>
        /// Called when this screen is deactivated.
        /// </summary>
        public void Deactivate()
        {
            _videoView?.StopTracking();
            _simulationView?.PausePreview();
            StopUpdateTimer();
        }

        // UI construction lives in NOMADMainScreen.Layout.cs;



        // ============================================================
        // View Management
        // ============================================================

        private void ShowView(string viewName)
        {
            if (_currentView != null && _currentViewName == viewName) { return; }
            _currentViewName = viewName;
            UpdateSidebarButtonState(viewName);

            // Remove current view
            if (_currentView != null)
            {
                if (ReferenceEquals(_currentView, _videoView)) { _videoView.StopTracking(); }
                if (ReferenceEquals(_currentView, _simulationView)) { _simulationView.PausePreview(); }
                _viewContainer.Controls.Remove(_currentView);
                // Don't dispose - keep cached for quick switching
            }

            // Get or create the requested view
            UserControl newView = null;
            switch (viewName)
            {
                case "Dashboard":
                    if (_dashboardView == null)
                    {
                        _dashboardView = new NOMADDashboardView(_config, _connectionManager, _videoShutdown);
                    }
                    newView = _dashboardView;
                    break;
                case "Controls":
                    if (_controlsView == null) { _controlsView = new NOMADControlsView(_config, _videoShutdown); }
                    newView = _controlsView;
                    break;
                case "Boundaries":
                    if (_boundaryView == null)
                    {
                        _boundaryView = new NativeFenceSetupView(_videoShutdown,
                            _staticFenceSetupInput ?? new FenceSetupInput(), _config);
                        _boundaryView.Termination = _staticTermination;
                    }
                    newView = _boundaryView;
                    break;
                case "Video":
                    if (_videoView == null) _videoView = new NOMADVideoView(_config, _videoShutdown);
                    newView = _videoView;
                    break;
                case "Links":
                    if (_linksView == null) _linksView = new NOMADLinksView(_connectionManager, _config);
                    newView = _linksView;
                    break;
                case "Simulation":
                    if (_simulationView == null) { _simulationView = new NOMADSimulationView(_simulation?.Invoke(), _videoShutdown,
                        videoInput: () => _config?.SelectedVideoInput); }
                    newView = _simulationView;
                    break;
            }

            if (newView != null)
            {
                newView.Dock = DockStyle.Fill;
                // A page with a WpfPage frame has its own header and edge.
                bool framed = newView is NOMADControlsView;
                _pageHeaderHost.Visible = !framed;
                _viewContainer.Controls.Add(newView);
                _currentView = newView;
                PlaceHeader();
                if (framed) { ShowPageHeader(); }
                if (newView is NOMADSimulationView simulation) { simulation.UpdateData(); }
            }
        }

        // Puts the title and the edge of a page at the same place as a page with a WpfPage frame.
        private void PlaceHeader()
        {
            if (_currentView is NOMADControlsView) { _viewContainer.Padding = Padding.Empty; return; }
            double width = _pageHeader.ActualWidth + _pageHeader.Margin.Left + _pageHeader.Margin.Right;
            // Before the first layout, there is no width.
            if (_pageHeader.ActualWidth <= 0) { return; }
            var (edge, top) = WpfPage.TitlePlace(width);
            _pageHeader.Margin = new System.Windows.Thickness(edge, top, edge, 0);
            // WPF and WinForms have different units on a screen with a scale. A card has a margin of 4.
            double unit = _pageHeaderHost.Width / width;
            int Pixels(double size) => (int)Math.Round(size * unit);
            _pageHeaderHost.Height = Pixels(top + NOMADTheme.TARGET + NOMADTheme.GAP);
            _viewContainer.Padding = new Padding(Pixels(edge - 4), Pixels(4), Pixels(edge - 4), Pixels(NOMADTheme.PAD));
        }

        private void UpdateSidebarButtonState(string viewName)
        {
            _pageTitle = "";
            foreach (var (button, view) in new[] { (_btnDashboard, "Dashboard"), (_btnControls, "Controls"), (_btnBoundaries, "Boundaries"),
                (_btnVideo, "Video"), (_btnLinks, "Links"), (_btnSimulation, "Simulation") })
            {
                SelectRow(button, view == viewName);
                if (view == viewName) { _pageTitle = (string)button.Content; }
            }
            ShowPageHeader();
        }

        // Mission Planner can change its list of links during the read. That must not stop a change of the page.
        private void ShowPageHeader() => Guard.Try("Page header", () =>
        {
            if (!(_currentView is NOMADControlsView controls)) { _pageHeader.Show(_pageTitle); return; }
            // This page has its own header. Its state line and its buttons also depend on the arm state.
            controls.ShowHeader();
            if (_updateTimer?.Enabled == true) { controls.UpdateData(); }
        }, Guard.Notify);

        // ============================================================
        // Update Timer
        // ============================================================

        private void StartUpdateTimer()
        {
            if (_updateTimer == null)
            {
                _updateTimer = new System.Windows.Forms.Timer();
                _updateTimer.Interval = Math.Max(100, _config.LinkMonitorInterval);
                _updateTimer.Tick += UpdateTimer_Tick;
            }
            _updateTimer.Start();
            _headerTimer.Start();
        }

        private void StopUpdateTimer()
        {
            _updateTimer?.Stop();
            _headerTimer.Stop();
        }

        private void UpdateTimer_Tick(object sender, EventArgs e)
        {
            RefreshConfiguration();
            _dashboardView?.RefreshVideoInput();
            _videoView?.UpdateData();
            // Update the current view if it supports updates
            if (_currentView is IUpdatableView updatable)
            {
                updatable.UpdateData();
            }
        }

        private void RefreshConfiguration()
        {
            if (_staticConfig == null || (ReferenceEquals(_observedStaticConfig, _staticConfig) &&
                ReferenceEquals(_observedStaticConnectionManager, _staticConnectionManager)))
            {
                return;
            }
            _observedStaticConfig = _staticConfig;
            _observedStaticConnectionManager = _staticConnectionManager;
            _config = _staticConfig;
            ShowAircraftLabel();
            _connectionManager = _staticConnectionManager;
            _viewContainer.Controls.Clear();
            _dashboardView?.Dispose();
            _controlsView?.Dispose();
            _boundaryView?.Dispose();
            _videoView?.Dispose();
            _linksView?.Dispose();
            _simulationView?.Dispose();
            _dashboardView = null;
            _controlsView = null;
            _boundaryView = null;
            _videoView = null;
            _linksView = null;
            _simulationView = null;
            _currentView = null;
            if (_updateTimer != null)
            {
                _updateTimer.Interval = Math.Max(100, _config.LinkMonitorInterval);
            }
            ShowView("Dashboard");
        }

        // ============================================================
        // Cleanup
        // ============================================================

        protected override void Dispose(bool disposing)
        {
            if (disposing)
            {
                Screens.Remove(this);
                _updateTimer?.Stop();
                _updateTimer?.Dispose();
                _headerTimer.Dispose();

                _videoView?.Dispose();  // First: it ends the flight command, also when a different view fails.
                _dashboardView?.Dispose();
                _controlsView?.Dispose();
                _boundaryView?.Dispose();
                _linksView?.Dispose();
                _simulationView?.Dispose();
            }
            base.Dispose(disposing);
        }
    }

    /// <summary>
    /// Interface for views that support periodic updates
    /// </summary>
    public interface IUpdatableView
    {
        void UpdateData();
    }
}
