// SPDX-License-Identifier: Apache-2.0
using System;
using System.Threading;
using System.Threading.Tasks;

namespace NOMAD.MissionPlanner
{
    internal sealed partial class VideoSession
    {
        internal long DetectionRevision { get { lock (_gate) { return _detectionRevision; } } }
        internal bool DetectionLoading { get { lock (_gate) { return _detectionLoading; } } }
        private bool _detectionLoading;

        // Only model construction is asynchronous. Inference and exact frame ownership stay on the decode worker.
        private sealed class DetectionWorker : IDisposable
        {
            private readonly VideoSession _owner;
            private readonly CancellationToken _token;
            private Task<IVideoDetector> _load;
            private CancellationTokenSource _source;
            private IVideoDetector _detector;
            private long _revision = -1;

            internal DetectionWorker(VideoSession owner, CancellationToken token) { _owner = owner; _token = token; }

            internal IVideoDetector Current(long revision, bool enabled, string path)
            {
                if (_revision != revision)
                {
                    _source?.Cancel();
                    ReleaseDetector();
                }
                if (_load != null)
                {
                    if (!_load.IsCompleted) { return null; }
                    _detector = TakeLoaded();
                    if (_revision != revision || !enabled || _source.IsCancellationRequested) { ReleaseDetector(); }
                }
                if (_revision != revision)
                {
                    ClearSource();
                    _revision = revision;
                    if (enabled)
                    {
                        _source = CancellationTokenSource.CreateLinkedTokenSource(_token);
                        var source = _source;
                        lock (_owner._gate)
                        {
                            _owner._visionCancellation = source;
                            if (revision != _owner._detectionRevision) { CancelLater(source); }
                            else { _owner._detectionLoading = true; }
                        }
                        _load = Task.Run(() => Load(path, source.Token));
                    }
                }
                if (_detector != null)
                {
                    lock (_owner._gate)
                    { if (_revision == _owner._detectionRevision) { _owner._detectionLoading = false; } }
                }
                return _detector;
            }

            private IVideoDetector Load(string path, CancellationToken token)
            {
                IVideoDetector detector = null;
                try
                {
                    token.ThrowIfCancellationRequested();
                    // Here, because this reads the disk, and the caller of ConfigureDetection is the UI thread.
                    detector = _owner._createDetector(new VisionModelCatalog().DetectorPath(path), token) ??
                        throw new InvalidOperationException("The detector factory returned no model.");
                    token.ThrowIfCancellationRequested();
                    var result = detector; detector = null; return result;
                }
                finally { detector?.Dispose(); }
            }

            // Waits for the load. Returns null after a load that was canceled or that failed.
            private IVideoDetector TakeLoaded()
            {
                var load = _load; _load = null;
                IVideoDetector loaded = null;
                RunWork("Detection model", () => _source.IsCancellationRequested,
                    () => loaded = load.GetAwaiter().GetResult(), (name, error) => Fail(_revision, error));
                return loaded;
            }

            internal CancellationToken Token => _source?.Token ?? _token;

            internal void Fail(long revision, Exception error)
            {
                lock (_owner._gate)
                {
                    if (revision != _owner._detectionRevision) { return; }
                    _owner._detectionEnabled = false;
                    _owner._detectionLoading = false;
                    ++_owner._detectionRevision;
                    string message = MediaWire.OperatorError(error.GetBaseException().Message);
                    _owner.SetVisionError(message == MediaWire.OperationUnavailable
                        ? "Selected model unavailable." + VideoContinues(_token) + " Review the model or press Detect to retry."
                        : message + VideoContinues(_token));
                }
            }

            private void ClearSource()
            {
                lock (_owner._gate)
                { if (ReferenceEquals(_owner._visionCancellation, _source)) { _owner._visionCancellation = null; } }
                _source?.Dispose(); _source = null;
            }

            private void ReleaseDetector()
            {
                var detector = _detector; _detector = null;
                Guard.Try("Detection model release", () => detector?.Dispose(), (name, error) => Fail(_revision, error));
            }

            public void Dispose()
            {
                _source?.Cancel();
                try
                {
                    if (_load != null) { _detector = TakeLoaded(); }
                    ReleaseDetector();
                }
                finally
                {
                    ClearSource();
                    lock (_owner._gate) { _owner._detectionLoading = false; }
                }
            }
        }
    }
}
