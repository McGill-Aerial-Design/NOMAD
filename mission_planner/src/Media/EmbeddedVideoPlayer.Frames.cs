// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Threading;

namespace NOMAD.MissionPlanner
{
    public partial class EmbeddedVideoPlayer
    {
        private long _lastFrameTickTicks, _savedStatusUntil;
        // 1 while a result pass is queued on the UI thread: at most one waits, however fast results come.
        private int _resultPassQueued;

        private void OnFrameTick(object sender, EventArgs e) => Guarded(RefreshFrame);

        // Any thread: a depth or tracking result is ready. The UI applies it now, not at the next timer tick (the
        // 33 ms timer ticks every 47 ms, three 15.6 ms Windows timer periods). The timer still shows the frames.
        private void QueueResultPass()
        {
            if (Interlocked.Exchange(ref _resultPassQueued, 1) == 1) { return; }
            Dispatcher.BeginInvoke(new Action(() => Guarded(ApplyResults)));
        }

        private void ApplyResults()
        {
            Interlocked.Exchange(ref _resultPassQueued, 0);
            if (IsDisposed || !_session.IsActive || !_frameTimer.Enabled) { return; }
            var sample = _session.TakeTrackingSample();
            if (sample != null) { UpdateVisionSample(sample); }
            UpdateDepthAndFollow(sample);
        }

        private void Guarded(Action pass)
        {
            try { pass(); }
            catch (Exception error)
            {
                // The holds go first: nothing of the report of a fault may delay them. A step that throws skips no
                // other step, so a fault in the go-to stop does not keep the fly follow hold back.
                const string retired = "Video view failed; restart video before selecting again";
                string fault = "the video view failed (" + error.GetType().Name + "; see the log)";
                var failed = new List<Exception>();
                foreach (var step in new Action[]
                {
                    () => StopFrameUpdates(fault, true), () => StopFlyFollow(fault, true),
                    () => RetireTracking(retired), () => ClearGeo("Geo snapshots cleared: the video failed."),
                    () => _session.Stop(), ClearVideoDisplayAndDisposeBuffers,
                    () => { _playbackRequested = false; ShowPlaybackButton(); },
                    () =>
                    {
                        _lblStatus.Text = "Video unavailable; restart video";
                        _lblStatus.Foreground = WpfTheme.Error;
                    },
                })
                {
                    try { step(); }
                    catch (Exception cleanup) { failed.Add(cleanup); }
                }
                Log.Error("Video view disabled after a callback failure", error);
                foreach (var cleanup in failed) { Log.Error("Video view cleanup failed", cleanup); }
            }
        }

        // Fly to here is updated once per frame. Without frames it must stop with a hold, not keep its last setpoint.
        private void StopFrameUpdates(string reason, bool fault = false)
        {
            _frameTimer.Stop();
            StopGoTo(reason, fault);
            PositionStream.Release(this);
        }

        private void RefreshFrame()
        {
            if (IsDisposed)
            {
                return;
            }
            LookAtHost();
            if (_session.State == VideoState.Disposed)
            {
                Dispose();
                return;
            }
            long now = Stopwatch.GetTimestamp();
            if (IsTracking && _lastFrameTickTicks != 0 &&
                (now - _lastFrameTickTicks) / (double)Stopwatch.Frequency >= .5)
            { DisarmTracking(ScreenStop); }
            _lastFrameTickTicks = now;
            var frame = _session.TakeFrame();
            if (frame != null)
            {
                var old = _displayedVideoFrame;
                _displayedVideoFrame = frame;
                _displayFrame = frame.Image;
                ShowPixels(frame.Image);
                old?.Dispose();
                _reconnect.OnPicture();
                // A snapshot result stays readable for 3 s before the stream size replaces it.
                if (Stopwatch.GetTimestamp() >= _savedStatusUntil)
                {
                    _lblStatus.Text = $"Streaming {frame.Image.Width}x{frame.Image.Height}";
                    _lblStatus.Foreground = WpfTheme.Success;
                }
            }
            if (_session.IsActive && _displayedVideoFrame?.Fresh == false)
            {
                _lblStatus.Text = "Video stale; waiting for frames";
                _lblStatus.Foreground = WpfTheme.Warning;
            }
            CheckGeoBinding();
            UpdateGeoHover();
            UpdateGeoLive();
            var sample = _session.TakeTrackingSample();
            if (sample != null) { UpdateVisionSample(sample); }
            UpdateDepthAndFollow(sample);
            UpdateVisionStatus();
            UpdateDetectionFollow();
            _surface.InvalidateVisual();
            if (_session.State == VideoState.Stopped)
            {
                var wait = _playbackRequested ? _reconnect.NextWait(_session) : null;
                _playbackRequested = wait != null; ShowPlaybackButton();
                RetireTracking(wait == null ? "Video ended; select again after restarting"
                    : "Video lost; select again when it is back");
                ClearGeo("Geo snapshots cleared: the video stopped.");
                ClearVideoDisplayAndDisposeBuffers();
                StopFrameUpdates("the video ended");
                if (wait != null)
                {
                    _lblStatus.Text = VideoReconnect.Lost;
                    _lblStatus.Foreground = WpfTheme.Warning;
                    _ = ReconnectAsync(wait.Value);
                    return;
                }
                _lblStatus.Text = _session.Error == null ? "Stopped" : $"Error: {_session.Error}";
                _lblStatus.Foreground = _session.Error == null ? WpfTheme.SecondaryText : WpfTheme.Error;
            }
        }

        private void ClearVideoDisplayAndDisposeBuffers()
        {
            _surface?.InvalidateVisual();
            if (_displayedVideoFrame != null) { _displayedVideoFrame.Dispose(); }
            else if (_displayFrame != null) { MediaPixels.Dispose(_displayFrame); }
            _displayedVideoFrame = null;
            _displayFrame = null;
        }
    }
}
