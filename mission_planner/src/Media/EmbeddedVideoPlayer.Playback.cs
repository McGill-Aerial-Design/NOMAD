// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System;
using System.Drawing;
using System.Threading;
using System.Threading.Tasks;

namespace NOMAD.MissionPlanner
{
    public partial class EmbeddedVideoPlayer
    {
        private long _playbackRevision;
        private volatile bool _playbackRequested;
        private readonly VideoReconnect _reconnect = new VideoReconnect();
        private string BuildGStreamerPipeline()
        {
            return VideoPipeline.Build(_input);
        }

        public void StartStream()
        {
            ValidateUiThread();
            if (IsDisposed || _session.State == VideoState.Disposed) { return; }
            _playbackRequested = true; ShowPlaybackButton();
            _reconnect.Reset();
            long revision = Interlocked.Increment(ref _playbackRevision);
            _ = StartWhenReadyAsync(revision);
        }

        // The operator still wants the video that ended. Stop and a change of the input give a new revision, and then this
        // start does nothing.
        private async Task ReconnectAsync(TimeSpan wait)
        {
            long revision = Volatile.Read(ref _playbackRevision);
            await Task.Delay(wait);
            await StartWhenReadyAsync(revision, true);
        }

        private async Task StartWhenReadyAsync(long revision, bool reconnect = false)
        {
            try
            {
                if (_session.State == VideoState.Stopping ||
                    (_session.State == VideoState.Stopped && !_session.Completion.IsCompleted))
                { await _session.Completion; }
                if (IsDisposed || !_playbackRequested || revision != Volatile.Read(ref _playbackRevision) ||
                    _session.State == VideoState.Disposed) { return; }
                if (_session.Start(BuildGStreamerPipeline(), VideoPipeline.ShareKey(_input)))
                {
                    _frameTimer.Start();
                    if (reconnect) { return; } // The text of the lost video stays until the first picture.
                    _lblStatus.Text = "Connecting…";
                    _lblStatus.Foreground = WpfTheme.Warning;
                }
            }
            catch (Exception error)
            {
                Log.Error("Video could not start", error);
                if (!IsDisposed && revision == Volatile.Read(ref _playbackRevision))
                {
                    _playbackRequested = false; ShowPlaybackButton();
                    _lblStatus.Text = error is FormatException || error is Newtonsoft.Json.JsonSerializationException
                        ? error.Message : "Video could not start; review the input and try again";
                    _lblStatus.Foreground = WpfTheme.Error;
                    _surface.InvalidateVisual();
                }
            }
        }

        public void StopStream()
        {
            ValidateUiThread();
            _playbackRequested = false; ShowPlaybackButton();
            long revision = Interlocked.Increment(ref _playbackRevision);
            RetireTracking("Video stopped");
            ClearGeo("Geo snapshots cleared: the video stopped.");
            try
            {
                _session.Stop();
            }
            finally
            {
                StopFrameUpdates("the video stopped");
                ClearVideoDisplayAndDisposeBuffers();
            }
            if (!IsDisposed)
            {
                _lblStatus.Text = "Stopping…";
                _lblStatus.Foreground = _session.Error == null ? WpfTheme.SecondaryText : WpfTheme.Error;
                _ = UpdateStoppedStatusAsync(revision);
            }
        }

        private void ShowPlaybackButton()
        {
            if (VideoControls == null) { return; }
            bool playing = _playbackRequested;
            VideoControls.PlayCaption.Text = playing ? "\uE71A" : "\uE768"; // Segoe MDL2 Stop / Play
            System.Windows.Automation.AutomationProperties.SetName(VideoControls.PlayButton, playing ? "Stop" : "Play");
            VideoControls.PlayButton.ToolTip = playing ? "Stop video and automatic tracking." : "Play the selected video input.";
        }

        private async Task UpdateStoppedStatusAsync(long revision)
        {
            try { await _session.Completion; }
            catch (Exception error) { Log.Error("Video cleanup failed", error); }
            if (!IsDisposed && !_playbackRequested && revision == Volatile.Read(ref _playbackRevision))
            { _lblStatus.Text = _session.Error == null ? "Stopped" : $"Error: {_session.Error}"; }
        }
    }
}
