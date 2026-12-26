// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System;
using System.Drawing;
using System.Diagnostics;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;

namespace NOMAD.MissionPlanner
{
    internal enum VideoState { Stopped, Starting, Streaming, Stopping, Disposed }

    // The worker alone touches the pipeline; consumers own frames returned by TakeFrame.
    internal sealed partial class VideoSession : IDisposable
    {
        private readonly object _gate = new object();
        private readonly bool _isolated;
        private bool _plainRecovery;
        private VideoTrackingSample _pendingTracking;
        private long _trackingSequence;
        private readonly Func<IVideoPipeline> _createPipeline;
        private CancellationTokenSource _cancellation;
        private Task _worker = Task.CompletedTask;
        private VideoFrame _pendingFrame;
        private readonly Func<string, CancellationToken, IVideoDetector> _createDetector;
        private CancellationTokenSource _visionCancellation;
        private bool _detectionEnabled;
        private string _modelProfilePath = "", _visionError;
        private long _detectionRevision, _sequence;
        private long _generation;
        private VideoState _state;
        private string _error, _streamFault;
        private bool _canReconnect;
        private readonly NOMADConfig _trackingAircraft;
        private VideoInputProfile _trackingProfile;

        public VideoSession(Func<IVideoPipeline> createPipeline,
            Func<string, CancellationToken, IVideoDetector> createDetector = null,
            Func<CancellationToken, VisualTrackingMode, IVisualTracker> createTracker = null,
            NOMADConfig trackingAircraft = null, VideoInputProfile trackingProfile = null)
        {
            _createPipeline = createPipeline;
            _isolated = createPipeline == MediaWorkerPipeline.Create;
            if (_isolated) { MediaWorkerHost.Failed += OnMediaWorkerFailed; }
            _createDetector = createDetector ?? VisionDetectorFactory.Create;
            _createTracker = createTracker;
            _trackingAircraft = trackingAircraft; _trackingProfile = trackingProfile?.Copy() ?? new VideoInputProfile();
        }

        internal void ConfigureTracking(VideoInputProfile profile)
        { lock (_gate) { _trackingProfile = profile.Copy(); RetireRegion(); } }

        public VideoState State { get { lock (_gate) { return _state; } } }
        public string Error { get { lock (_gate) { return _error; } } }
        // After the video ended by itself: false if the operator must do something first.
        internal bool CanReconnect { get { lock (_gate) { return _canReconnect; } } }
        // The error that ended the camera, from the error until the next stream. The state stays Streaming while the
        // camera closes, and the last pictures can still be fresh: do not take a new target from them.
        internal string StreamFault { get { lock (_gate) { return _streamFault; } } }
        internal string VisionError { get { lock (_gate) { return _visionError; } } }
        // For the status bar: the newest error comes first, so an old text does not hide a later one. Null: no error.
        internal string AnalysisError
        {
            get
            {
                lock (_gate)
                {
                    string all = string.Join(" ", new[] { (_visionErrorOrder, _visionError), (_trackerErrorOrder, _trackerError),
                        (_depthErrorOrder, _depthError) }.Where(item => item.Item2 != null)
                        .OrderByDescending(item => item.Item1).Select(item => item.Item2));
                    return all == "" ? null : all;
                }
            }
        }
        private long _errorOrder, _visionErrorOrder, _trackerErrorOrder, _depthErrorOrder;
        // The vision error of a media worker that ended, until the video starts again or accepts a new target.
        private string _workerError;
        // Call these with _gate.
        private void SetVisionError(string text) { _visionError = text; _visionErrorOrder = ++_errorOrder; }
        private void SetTrackerError(string text) { _trackerError = text; _trackerErrorOrder = ++_errorOrder; }
        private void SetDepthError(string text) { _depthStatus = _depthError = text; _depthErrorOrder = ++_errorOrder; }
        private void ClearWorkerError()
        {
            if (_visionError == _workerError) { _visionError = null; }
            _workerError = null;
        }
        // The end of an error text: after a stop, the video does not continue.
        private static string VideoContinues(CancellationToken token) => token.IsCancellationRequested ? "" : " Video continues.";
        internal bool DetectionEnabled { get { lock (_gate) { return _detectionEnabled; } } }
        internal void ConfigureDetection(bool enabled, string modelProfilePath)
        {
            lock (_gate)
            {
                CancelLater(_visionCancellation);
                ++_detectionRevision;
                _detectionEnabled = enabled;
                _modelProfilePath = modelProfilePath;
                _visionError = null;
                _lateDetections = 0;
                _detectionLoading = false;
                ClearPendingFrame();
            }
        }
        // Detections in a row whose picture was already on the screen without them. Such boxes are never shown.
        private int _lateDetections;
        private double _detectionSeconds;
        private const int LateDetections = 3;

        // Null: the boxes come in time.
        internal string SlowDetection
        {
            get
            {
                lock (_gate)
                {
                    return !_detectionEnabled || _lateDetections < LateDetections ? null : "Detection takes " +
                        Math.Round(_detectionSeconds * 1000) + " ms: too slow to show boxes. Select a smaller model.";
                }
            }
        }

        private void NoteDetection(DisplayCandidate candidate, bool late)
        {
            lock (_gate)
            {
                if (!candidate.Detect || candidate.Frame.DetectionRevision != _detectionRevision) { return; }
                _lateDetections = late ? _lateDetections + 1 : 0;
                _detectionSeconds = candidate.Frame.AgeSeconds;
            }
        }

        internal Task Completion { get { lock (_gate) { return _worker; } } }
        internal long Generation { get { lock (_gate) { return _generation; } } }
        public bool IsActive => State == VideoState.Starting || State == VideoState.Streaming;

        public bool Start(string pipeline, string shareKey = null)
        {
            lock (_gate)
            {
                if (_state != VideoState.Stopped || !_worker.IsCompleted)
                {
                    return false;
                }
                if (_isolated) { MediaWorkerHost.RequestStart(); }
                _plainRecovery = false;
                _cancellation?.Dispose();
                _cancellation = new CancellationTokenSource();
                var token = _cancellation.Token;
                var generation = ++_generation;
                _error = null; _canReconnect = true; _trackerError = null; _targetFault = null; ClearWorkerError();
                _state = VideoState.Starting;
                _worker = Task.Factory.StartNew(() => Run(pipeline, shareKey, generation, token), CancellationToken.None,
                    TaskCreationOptions.LongRunning, TaskScheduler.Default);
                return true;
            }
        }

        private void Run(string pipeline, string shareKey, long generation, CancellationToken token)
        {
            RunWork("Video stream", () => token.IsCancellationRequested, () =>
            {
                while (!token.IsCancellationRequested)
                {
                    try
                    {
                        using (var resource = shareKey == null ? _createPipeline() :
                            SharedVideoCapture.Create(shareKey, _createPipeline))
                        {
                            resource.Start(pipeline, token);
                            token.ThrowIfCancellationRequested();
                            lock (_gate)
                            {
                                generation = _generation;
                                if (_state == VideoState.Stopping || _state == VideoState.Disposed) { return; }
                                _state = VideoState.Streaming; _streamFault = null;
                            }
                            ReadFrames(resource, generation, token);
                        }
                        return;
                    }
                    catch (Exception error) when (_isolated && IsWorkerFailure(error) &&
                        MediaWorkerHost.CanRecover && !token.IsCancellationRequested)
                    {
                        lock (_gate)
                        {
                            if (_state == VideoState.Stopping || _state == VideoState.Disposed) { return; }
                            _state = VideoState.Starting;
                            generation = _generation;
                        }
                    }
                }
            }, (name, error) =>
            {
                lock (_gate)
                {
                    if (_state != VideoState.Disposed && !(token.IsCancellationRequested && IsWorkerFailure(error)))
                    {
                        _error = !IsWorkerFailure(error) ? error.Message :
                            "Media worker stopped (" + MediaWorkerHost.LastFailure + "). Start the video again.";
                        _canReconnect = !IsWorkerFailure(error) &&
                            MediaWire.OperatorError(error.Message) == MediaWire.OperationUnavailable;
                        EndTarget(_error);
                    }
                }
            });
            lock (_gate)
            {
                if (_state != VideoState.Stopping && _state != VideoState.Disposed)
                {
                    RetireRegion(); ClearPendingFrame(); _state = VideoState.Stopped;
                    _cancellation?.Dispose(); _cancellation = null;
                }
            }
        }

        // The end of the media worker can have ended the target before this, and then its text stays.
        private void EndTarget(string cause)
        {
            lock (_gate)
            { RetireRegion(); _targetFault = _targetFault ?? "Tracking stopped: the video failed: " + cause; }
        }

        private static bool IsWorkerFailure(Exception error) => error is MediaWorkerException ||
            (error.InnerException != null && IsWorkerFailure(error.InnerException));

        private void OnMediaWorkerFailed()
        {
            lock (_gate)
            {
                if (_state == VideoState.Stopped || _state == VideoState.Stopping || _state == VideoState.Disposed) { return; }
                ++_generation; ++_detectionRevision; _plainRecovery = true; CancelLater(_visionCancellation); _detectionEnabled = false; _detectionLoading = false;
                RetireRegion(); ClearPendingFrame(); _pendingTracking = null;
                if (_depthEnabled) { _depthStatus = "Depth off: the media worker stopped (" + MediaWorkerHost.LastFailure + ")."; }
                ++_depthRevision; _depthEnabled = false; _pendingDepth = null; _depthError = null;
                _workerError = "Media worker stopped (" + MediaWorkerHost.LastFailure + "); detection, tracking and " +
                    "depth are off. Select again after video recovers.";
                SetVisionError(_workerError);
                _trackerError = null;
                _targetFault = "Tracking stopped: the media worker stopped (" + MediaWorkerHost.LastFailure + ").";
                _state = VideoState.Starting;
            }
        }

        private void ReadFrames(IVideoPipeline pipeline, long generation, CancellationToken token)
        {
            using (var source = CancellationTokenSource.CreateLinkedTokenSource(token))
            using (var motionHistory = new VideoMotionHistory(_trackingAircraft))
            {
                var detection = new DetectionWorker(this, source.Token);
                var tracking = new RegionWorker(this, source.Token);
                var display = new DisplayWindow(this, generation, source.Token);
                var depthWorker = new DepthWorker(this, source.Token);
                long depthDue = 0;
                var depth = new AnalysisLane((candidate, frame) =>
                    RunWork("Depth", () => source.IsCancellationRequested, () => depthWorker.Process(frame, generation),
                        (name, error) => depthWorker.Fail(error)), source.Token, cleanup: depthWorker.Dispose);
                var detector = new AnalysisLane((candidate, frame) =>
                {
                    RunWork("Detection", () => detection.Token.IsCancellationRequested, () =>
                    {
                        var current = detection.Current(candidate.Frame.DetectionRevision,
                            candidate.Detect, candidate.Model);
                        var values = candidate.Detect && current != null
                            ? current.Detect(frame.Image, detection.Token) : Array.Empty<VideoDetection>();
                        lock (candidate.Gate)
                        { candidate.Detections = values; candidate.Identity = current?.Identity ?? ""; }
                    }, (name, error) => detection.Fail(candidate.Frame.DetectionRevision, error));
                    bool late;
                    lock (candidate.Gate) { late = candidate.Shown; candidate.DetectionDone = true; }
                    NoteDetection(candidate, late);
                }, source.Token, cleanup: detection.Dispose);
                var tracker = new AnalysisLane((candidate, frame) =>
                {
                    void Show(VideoRegionResult region)
                    {
                        lock (candidate.Gate) { candidate.Region = region; }
                        if (region != null)
                        { PublishTrackingSample(generation, new VideoTrackingSample(frame.Image.Size, frame.Sequence,
                            generation, frame.ReceivedTicks, frame.ReceivedUtc, region, frame.Motion)); }
                    }
                    RunWork("Tracking", () => source.IsCancellationRequested,
                        () => Show(tracking.Update(frame.Image, frame.ReceivedTicks, frame.Sequence, frame.Motion)),
                        (name, error) =>
                        {
                            var ended = tracking.End("Tracking stopped: the tracker failed. Select the target again.");
                            Show(ended);
                            // The next target clears the text of the status bar, and Auto follow selects it at once. Null: a
                            // new selection or the end of the media worker ended this target first.
                            if (ended != null) { Guard.Notify(name, error); }
                        });
                    lock (candidate.Gate) { candidate.TrackingDone = true; }
                }, source.Token, tracking.Warm, tracking.Dispose,
                    skipped => { lock (skipped.Gate) { skipped.TrackingDone = true; } });
                try
                {
                    while (!source.IsCancellationRequested)
                    {
                        var image = pipeline.ReadFrame(source.Token, out long received, out DateTime utc);
                        if (image == null) { return; }
                        VideoFrame frame = null;
                        try
                        {
                            // Without the display lane the picture stands still, so its error ends the stream.
                            if (display.Completion.IsFaulted) { display.Completion.GetAwaiter().GetResult(); }
                            image = MediaPixels.Own(image, received);
                            if (_trackingAircraft != null) { motionHistory.Capture(received, _trackingProfile); }
                            var motion = motionHistory.Snapshot(received, _trackingProfile.PictureDelayMs);
                            bool enabled; string path; long revision;
                            lock (_gate) { enabled = _detectionEnabled; path = _modelProfilePath; revision = _detectionRevision; }
                            frame = new VideoFrame(image, Array.Empty<VideoDetection>(), Interlocked.Increment(ref _sequence),
                                generation, received, utc, "", detectionRevision: revision, motion: motion);
                            image = null;
                            var candidate = new DisplayCandidate(frame, enabled, path);
                            detector.Offer(candidate); tracker.Offer(candidate);
                            // At most DepthOfferHz on average: the due time moves one period per offer, so frame jitter does
                            // not skip frames at the camera rate. The lane self-paces to the model: one running frame and
                            // one waiting frame that a newer one replaces.
                            long offerNow = Stopwatch.GetTimestamp();
                            if (DepthEnabled && offerNow >= depthDue)
                            {
                                bool slow = _markAirframe || _trackingProfile.ObjectTracker == "GPU";
                                long period = Stopwatch.Frequency / (slow ? SlowDepthHz : DepthOfferHz);
                                depthDue = Math.Max(depthDue, offerNow - period) + period;
                                depth.Offer(candidate);
                            }
                            display.Offer(candidate);
                            frame = null;
                        }
                        finally { frame?.Dispose(); MediaPixels.Dispose(image); }
                    }
                }
                // Now, because the end of the lanes and of the camera can take seconds. The view would say "Video stale".
                catch (Exception error) when (!token.IsCancellationRequested && !IsWorkerFailure(error))
                {
                    lock (_gate) { _streamFault = error.Message; EndTarget(error.Message); }
                    throw;
                }
                finally
                {
                    source.Cancel(); detector.Stop(); tracker.Stop(); depth.Stop(); display.Stop();
                    Task.WhenAll(detector.Completion, tracker.Completion, depth.Completion, display.Completion)
                        .GetAwaiter().GetResult();
                }
            }
        }

        internal void PublishTrackingSample(long generation, VideoTrackingSample sample)
        {
            lock (_gate)
            {
                if (generation != _generation || sample.Generation != generation || _state != VideoState.Streaming ||
                    sample.Region == null || sample.Region.Revision != _selectionRevision ||
                    sample.Sequence <= _trackingSequence) { return; }
                _trackingSequence = sample.Sequence; _pendingTracking = sample;
            }
            NotifyResult();
        }

        // The view also takes each result on its timer, so a failed handler does not stop tracking or depth.
        private void NotifyResult() => Guard.Try("Video result", () => ResultPublished?.Invoke(), Guard.Notify);

        // Runs on the publishing thread after a tracking or depth result is published, so the UI can take it before
        // its next timer tick. It must not block: PublishVideoFrame calls it under _gate.
        internal Action ResultPublished { get => _resultPublished; set => _resultPublished = value; }
        private volatile Action _resultPublished;

        internal VideoTrackingSample TakeTrackingSample()
        { lock (_gate) { var result = _pendingTracking; _pendingTracking = null; return result; } }

        private static void CancelLater(CancellationTokenSource source)
        {
            if (source == null) { return; }
            // The token is canceled before its callbacks run, so an error of a callback does not keep the work alive.
            Task.Run(() => Guard.Try("Video cancellation", () =>
            {
                try { source.Cancel(); }
                catch (ObjectDisposedException) { Log.Info("Video work ended before its cancellation"); }
            }, Guard.LogOnly));
        }

        internal void PublishFrame(long generation, Bitmap frame) =>
            PublishVideoFrame(generation, new VideoFrame(frame, Array.Empty<VideoDetection>(),
                Interlocked.Increment(ref _sequence), generation, Stopwatch.GetTimestamp(), DateTime.UtcNow, ""));

        internal void PublishVideoFrame(long generation, VideoFrame frame)
        {
            lock (_gate)
            {
                if (generation != _generation || _state != VideoState.Streaming)
                {
                    frame.Dispose();
                    return;
                }
                ClearPendingFrame();
                _pendingFrame = frame;
                if (frame.Region != null) { PublishTrackingSample(generation, new VideoTrackingSample(frame)); }
            }
        }

        public VideoFrame TakeFrame()
        {
            lock (_gate)
            {
                var frame = _pendingFrame;
                _pendingFrame = null;
                return frame;
            }
        }

        public void Stop() => Stop(false);
        public void Dispose() => Stop(true);

        private void Stop(bool disposing)
        {
            lock (_gate)
            {
                long generation = ++_generation;
                RetireRegion(); ClearPendingFrame(); _pendingTracking = null; _pendingDepth = null;
                _state = disposing || _state == VideoState.Disposed ? VideoState.Disposed : VideoState.Stopping;
                if (disposing && _isolated) { MediaWorkerHost.Failed -= OnMediaWorkerFailed; }
                var source = _cancellation;
                CancelLater(source);
                var prior = _worker;
                _worker = Task.Run(() => FinishStop(prior, source, generation));
            }
        }

        private async Task FinishStop(Task worker, CancellationTokenSource source, long generation)
        {
            await Task.Yield();
            try { await worker.ConfigureAwait(false); }
            finally
            {
                lock (_gate)
                {
                    source?.Dispose();
                    if (ReferenceEquals(_cancellation, source)) { _cancellation = null; }
                    if (_generation == generation && _state != VideoState.Disposed) { _state = VideoState.Stopped; }
                }
            }
        }

        private void ClearPendingFrame()
        {
            _pendingFrame?.Dispose();
            _pendingFrame = null;
        }
    }
}
