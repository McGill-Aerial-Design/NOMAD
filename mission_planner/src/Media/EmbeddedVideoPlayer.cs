// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System;
using System.Drawing;
using System.Threading;
using System.Windows;
using System.Windows.Forms;

namespace NOMAD.MissionPlanner
{
    // A WPF element, so the Dashboard can place the video in its card grid. WinForms views host it in an ElementHost
    // and dispose it themselves: WinForms does not dispose WPF children.
    public partial class EmbeddedVideoPlayer : System.Windows.Controls.Border, IDisposable
    {
        private VideoInputProfile _input;
        private readonly VideoSession _session;
        private readonly System.Windows.Forms.Timer _frameTimer;
        private CancellationTokenRegistration _shutdown;
        private Bitmap _displayFrame;
        private VideoFrame _displayedVideoFrame;
        private readonly NOMADConfig _aircraft;
        private VideoSurface _surface;
        private System.Windows.Controls.TextBlock _lblStatus;
        private Form _fullscreenForm;
        private readonly bool _showControls;
        private readonly int _uiThread = Thread.CurrentThread.ManagedThreadId;
        private volatile bool _pluginStopped;
        private bool _isPlaying => _session.IsActive;

        internal EmbeddedVideoPlayer(VideoInputProfile input, bool showControls,
            CancellationToken shutdown, Func<IVideoPipeline> createPipeline, NOMADConfig aircraft = null,
            Func<string, CancellationToken, IVideoDetector> createDetector = null,
            Func<CancellationToken, VisualTrackingMode, IVisualTracker> createTracker = null)
        {
            _input = input.Copy();
            _aircraft = aircraft;
            _showControls = showControls;
            _trackingMode = input.TrackingMode == "Area" ? VisualTrackingMode.Area : VisualTrackingMode.Object;
            _session = new VideoSession(createPipeline, createDetector,
                showControls ? createTracker ?? ((token, mode) =>
                    VisualTrackerFactory.Create(token, mode, _input.ObjectTracker == "GPU")) : null, aircraft, _input);
            _frameTimer = new System.Windows.Forms.Timer { Interval = 33 };
            _frameTimer.Tick += OnFrameTick;
            _session.ResultPublished = QueueResultPass;
            try
            {
                InitializeUI();
                InitializeVision();
                if (shutdown.IsCancellationRequested)
                {
                    Dispose();
                    return;
                }
                _shutdown = shutdown.Register(OnPluginShutdown);
                PresentationSource.AddSourceChangedHandler(this, OnSourceChanged);
            }
            catch (ObjectDisposedException) when (shutdown.IsCancellationRequested)
            {
                Dispose();
            }
            catch
            {
                Dispose();
                throw;
            }
        }

        internal bool IsDisposed { get; private set; }

        // The WinForms control that hosts this element; its visibility is the player's visibility.
        private Control _host;
        // How often this page left the screen. A change shows a page that was hidden and shown between two looks.
        private long _pageLeft;

        // The host created its window: follow its visibility, and play the preview.
        private void OnSourceChanged(object sender, SourceChangedEventArgs args)
        {
            if (_host != null) { _host.VisibleChanged -= OnHostVisibleChanged; }
            _host = args.NewSource is System.Windows.Interop.HwndSource source
                ? Control.FromChildHandle(source.Handle) : null;
            if (_host != null) { _host.VisibleChanged += OnHostVisibleChanged; }
            if (!_showControls && args.NewSource != null)
            {
                StartStream();
            }
        }

        // Hiding the video ends the selection and tracking.
        private void OnHostVisibleChanged(object sender, EventArgs args) => LookAtHost();

        // WinForms gives no VisibleChanged event to a control when a parent hides, so each frame also looks.
        private bool _hostShown;
        private void LookAtHost()
        {
            bool left = _hostShown && _host?.Visible == false;
            _hostShown = _host?.Visible == true;
            if (!left) { return; }
            Interlocked.Increment(ref _pageLeft);
            if (!_showControls) { return; }
            lock (_visionGate) { _trackingVisible = false; }
            RetireTracking("Video hidden; select again");
        }

        // NOMAD takes the page out of its window when it shows another one. That gives no VisibleChanged event.
        internal void LeavePage() { Interlocked.Increment(ref _pageLeft); StopTracking(); }

        // Before each look at a movement of the gimbal: a page that is not on the screen counts as left.
        private void LookAtPage() { if (!WpfUi.OnScreen(this)) { Interlocked.Increment(ref _pageLeft); } }

        private void ShutdownVideo()
        {
            _playbackRequested = false; Interlocked.Increment(ref _playbackRevision);
            RetireTracking("Video closed");
            GimbalController.ManualInput -= OnManualGimbalInput;
            OutputController.ConnectionChanged -= OnAircraftChanged;
            _session.ResultPublished = null;
            FlushFiles();
            try
            {
                _session.Dispose();
            }
            finally
            {
                _frameTimer.Stop();
                _frameTimer.Tick -= OnFrameTick;
                _frameTimer.Dispose();
                ClearVideoDisplayAndDisposeBuffers();
            }
        }

        private void OnPluginShutdown()
        {
            _pluginStopped = true;
            _playbackRequested = false; Interlocked.Increment(ref _playbackRevision);
            RetireTracking("Plugin stopped");
            _session.Dispose();
            if (Thread.CurrentThread.ManagedThreadId == _uiThread)
            {
                Dispose();
                return;
            }
            Dispatcher.BeginInvoke(new Action(Dispose));
        }

        private void ValidateUiThread()
        {
            if (Thread.CurrentThread.ManagedThreadId != _uiThread)
            {
                throw new InvalidOperationException("Video controls must be used on their UI thread");
            }
        }

        public void Dispose()
        {
            if (IsDisposed) { return; }
            ReleaseGoTo();
            IsDisposed = true;
            Interlocked.Increment(ref _pageLeft);
            PresentationSource.RemoveSourceChangedHandler(this, OnSourceChanged);
            if (_host != null) { _host.VisibleChanged -= OnHostVisibleChanged; _host = null; }
            _shutdown.Dispose();
            _fullscreenForm?.Close();
            try
            {
                ShutdownVideo();
            }
            finally
            {
                PositionStream.Release(this);
                _trackingHistoryMenu.IsOpen = false;
                _trackingHistoryMenu.PlacementTarget = null;
                _trackingHistoryMenu.Items.Clear();
                _fullscreenForm?.Dispose();
                _frameBitmap = null;
            }
        }
    }
}
