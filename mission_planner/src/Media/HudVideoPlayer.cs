// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors

using System;
using System.Drawing;
using System.Threading;
using System.Threading.Tasks;

using System.Windows.Forms;

namespace NOMAD.MissionPlanner
{
    internal sealed class HudVideoPlayer : IDisposable
    {
        private const string FailureName = "HUD video";
        private readonly Control _hud;
        private readonly Action<Bitmap> _setFrame;
        private readonly Func<Image> _getFrame;
        private readonly VideoSession _session;
        private readonly System.Windows.Forms.Timer _timer = new System.Windows.Forms.Timer { Interval = 33 };
        private Bitmap _display;
        private VideoFrame _displayedVideoFrame;
        private volatile bool _disposed;
        private volatile bool _startRequested;
        private bool _lost; // The video ended and gave no picture after that.
        private long _playbackRevision;
        private string _pipeline, _shareKey;
        private readonly VideoReconnect _reconnect = new VideoReconnect();

        internal HudVideoPlayer(Control hud, Action<Bitmap> setFrame, Func<Image> getFrame,
            Func<IVideoPipeline> createPipeline)
        {
            _setFrame = setFrame;
            _getFrame = getFrame;
            _session = new VideoSession(createPipeline);
            _hud = hud ?? throw new InvalidOperationException("HUD is not available");
            if (_hud.IsDisposed)
            {
                throw new InvalidOperationException("HUD is disposed");
            }
            _hud.Disposed += OnHudDisposed;
            _timer.Tick += OnFrameTick;
        }

        public bool IsActive => !_disposed && (_startRequested || _session.IsActive);

        public void Start(string pipeline, string shareKey = null)
        {
            if (_disposed) { return; }
            _startRequested = true; _pipeline = pipeline; _shareKey = shareKey; _reconnect.Reset(); _lost = false;
            StartAfter(TimeSpan.Zero, Interlocked.Increment(ref _playbackRevision));
        }

        private void StartAfter(TimeSpan wait, long revision) =>
            _ = Guard.TryAsync(FailureName, () => StartWhenReadyAsync(wait, revision), (name, error) =>
            {
                // A start that a stop or a new input replaced needs no report.
                if (!_disposed && revision == Volatile.Read(ref _playbackRevision)) { Fail(name, error); }
            });

        private async Task StartWhenReadyAsync(TimeSpan wait, long revision)
        {
            if (wait > TimeSpan.Zero) { await Task.Delay(wait); }
            if (_session.State == VideoState.Stopping ||
                (_session.State == VideoState.Stopped && !_session.Completion.IsCompleted))
            { await _session.Completion; }
            if (_disposed || !_startRequested || revision != Volatile.Read(ref _playbackRevision)) { return; }
            if (_session.Start(_pipeline, _shareKey)) { _timer.Start(); }
        }

        // A camera can fail again each few seconds, so this uses the limit for repeated failures.
        private void Fail(string name, Exception error)
        {
            Guard.Try(name + " stop", Dispose, Guard.Notify);
            Guard.Notify(name, error);
        }

        internal void UpdateInput(string pipeline, string shareKey = null)
        {
            if (_disposed) { return; }
            bool wasPlaying = IsActive;
            _startRequested = false; Interlocked.Increment(ref _playbackRevision);
            _session.Stop();
            _timer.Stop();
            ClearDisplay();
            if (wasPlaying) { Start(pipeline, shareKey); }
        }

        private void ClearDisplay()
        {
            if (!_hud.IsDisposed && ReferenceEquals(_getFrame(), _display)) { _setFrame(null); }
            _displayedVideoFrame?.Dispose();
            _displayedVideoFrame = null;
            _display = null;
        }

        private void OnFrameTick(object sender, EventArgs e) => Guard.Try(FailureName, RefreshFrame, Fail);

        private void RefreshFrame()
        {
            if (_disposed)
            {
                return;
            }
            var frame = _session.TakeFrame();
            if (frame != null)
            {
                var old = _displayedVideoFrame;
                _displayedVideoFrame = frame;
                _display = frame.Image;
                _setFrame(frame.Image);
                old?.Dispose();
                _reconnect.OnPicture(); _lost = false;
            }
            if (_displayedVideoFrame?.Fresh == false) { ClearDisplay(); }
            // The timer does not run after a stop by the operator, so the camera ended this video.
            if (_session.State != VideoState.Stopped) { return; }
            var wait = _reconnect.NextWait(_session);
            if (wait == null) { throw new InvalidOperationException(_session.Error ?? "The video stream ended."); }
            _timer.Stop();
            ClearDisplay();
            // The HUD has no status line. One notification for each loss, not for each start that fails.
            if (!_lost) { Guard.Notify(FailureName, new InvalidOperationException(VideoReconnect.Lost + ".")); }
            _lost = true;
            StartAfter(wait.Value, Volatile.Read(ref _playbackRevision));
        }

        private void OnHudDisposed(object sender, EventArgs e) => Dispose();

        internal void Retire()
        {
            _startRequested = false; Interlocked.Increment(ref _playbackRevision);
            _session.Dispose();
        }

        public void Dispose()
        {
            if (_disposed)
            {
                return;
            }
            _disposed = true;
            Retire();
            _timer.Stop();
            _timer.Tick -= OnFrameTick;
            _timer.Dispose();
            _hud.Disposed -= OnHudDisposed;
            ClearDisplay();
        }
    }
}
