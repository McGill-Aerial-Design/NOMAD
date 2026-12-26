// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using MissionPlanner;
using Media = System.Windows.Media;
using WpfButton = System.Windows.Controls.Button;
using WpfComboBox = System.Windows.Controls.ComboBox;
using WpfTextBlock = System.Windows.Controls.TextBlock;
using System.Windows.Automation;

namespace NOMAD.MissionPlanner
{
    public partial class EmbeddedVideoPlayer
    {
        private readonly object _visionGate = new object();
        private RectangleF? _selectedRegion;
        private PointF? _selectedAimPoint;
        private string _selectedLabel;
        private string _selectionDetectorIdentity;
        private OutputController.NativeTarget _selectionTarget;
        private MAVState _selectionMav;
        private VisualTrackingMode _trackingMode;
        private WpfComboBox _trackingModeSelector;
        private WpfButton _clearAreaButton;
        private readonly System.Windows.Controls.ContextMenu _trackingHistoryMenu = new System.Windows.Controls.ContextMenu
        { Background = WpfTheme.Card, Foreground = WpfTheme.Text };
        private bool _selectionInitialized, _trackingPaused;
        private bool _regionReady, _trackingVisible;
        private long _regionRevision, _trackingClaim, _selectionStartedTicks;
        private readonly Queue<TrackingTransition> _trackingEvents = new Queue<TrackingTransition>();
        private WpfTextBlock _lblVisionStatus;
        private WpfButton _detectButton, _trackButton;
        private bool _tracking;
        // The one selection prompt: tracking status, status bar and the disabled Start tracking tooltip.
        private const string SelectionPrompt = "Click or drag on the video to select a target";
        private string _trackingStatus = SelectionPrompt;
        private string _trackingFeedback;
        private long _trackingRevision, _trackingManualRevision, _latestSequence, _latestReceivedTicks;
        private VideoTrackingSample _latestTrackingSample;
        private long _lastStepTicks, _lastRequestTicks, _nextRequestTicks, _trackingVideoGeneration;
        private long _commandGeneration = -1, _commandVideoGeneration = -1;
        private int _trackingInFlight, _submittedTrackingCommands;
        private float _trackingPitch, _trackingYaw, _commandedPitch, _commandedYaw;
        private float _trackingAircraftHeading;
        private float _trackingUnappliedYawChange;
        private ServoTrackingController _servoTrackingController;
        private OutputController.NativeTarget _trackingTarget;
        private MAVState _trackingMav;
        internal VideoFrame DisplayedVideoFrame => _displayedVideoFrame;
        internal string TrackingStatus { get { lock (_visionGate) { return _trackingStatus; } } }
        internal RectangleF? SelectedRegion { get { lock (_visionGate) { return _selectedRegion; } } }
        internal bool RegionReady { get { lock (_visionGate) { return _regionReady; } } }
        private bool WaitingForRegionInitialization
        {
            get { lock (_visionGate) { return _selectedRegion.HasValue && !_selectionInitialized &&
                (_session.TrackerLoading ||
                    (Stopwatch.GetTimestamp() - _selectionStartedTicks) / (double)Stopwatch.Frequency < 2); } }
        }
        internal bool IsTracking { get { lock (_visionGate) { return _tracking; } } }
        internal VisualTrackingMode TrackingMode => _trackingMode;
        internal int SubmittedTrackingCommands => Volatile.Read(ref _submittedTrackingCommands);
        internal float CommandedPitchDeg { get { lock (_visionGate) { return _commandedPitch; } } }
        internal float CommandedYawDeg { get { lock (_visionGate) { return _commandedYaw; } } }
        internal string ObservationDirectory { get; set; }
        internal string LastObservationPath { get; private set; }

        private void InitializeVision()
        {
            if (!_showControls) { return; }
            GimbalController.ManualInput += OnManualGimbalInput;
            OutputController.ConnectionChanged += OnAircraftChanged;
            _trackingModeSelector = VideoControls.TrackingModeSelector;
            _trackingModeSelector.SelectedIndex = (int)_trackingMode;
            _trackingModeSelector.SelectionChanged += (sender, args) =>
                SetTrackingMode((VisualTrackingMode)_trackingModeSelector.SelectedIndex);
            _clearAreaButton = VideoControls.ClearButton;
            _clearAreaButton.Click += (sender, args) =>
            { RetireTracking("Target cleared; select again"); UpdateVisionStatus(); };
            _detectButton = VideoControls.DetectButton;
            _detectButton.Click += (sender, args) => EnableDetection(!_session.DetectionEnabled);
            VideoControls.AutoFollowButton.Click += (sender, args) => SetAutoFollow(!_autoFollow);
            _trackButton = VideoControls.TrackButton;
            _trackButton.Click += (sender, args) =>
            {
                if (IsTracking) { StopTracking(); }
                else { StartTracking(); }
                UpdateVisionStatus();
            };
            VideoControls.SaveButton.Click += async (sender, args) => await SaveObservationAsync();
            VideoControls.HistoryButton.Click += ShowTrackingHistory;
            // The sheet closes itself on an outside click; that click must not reopen it at once.
            long closedTicks = 0;
            VisionOptions.Closed += (sender, args) => closedTicks = Stopwatch.GetTimestamp();
            VideoControls.MoreButton.Click += (sender, args) => VisionOptions.IsOpen = !VisionOptions.IsOpen &&
                (Stopwatch.GetTimestamp() - closedTicks) / (double)Stopwatch.Frequency > .3;
            foreach (var action in new[] { VideoControls.MeasureDelayButton, VideoControls.MarkAirframeButton,
                VideoControls.SaveButton, VideoControls.SnapshotButton, VideoControls.HistoryButton,
                VideoControls.ManageModelsButton, VideoControls.GeoSnapshotsButton })
            { action.Click += (sender, args) => VisionOptions.IsOpen = false; }
            InitializeDepth();
            InitializeGeo();
            UpdateVisionStatus();
        }

        internal void EnableDetection(bool enabled)
        {
            ValidateUiThread();
            if (!_showControls || IsDisposed) { return; }
            // Detection that starts again shows boxes. It does not start an Auto follow of before.
            if (!enabled || !_session.DetectionEnabled) { CancelFollow(); }
            _session.ConfigureDetection(enabled, _input.DetectorModelProfilePath);
            lock (_visionGate) { RecordTrackingEvent(enabled ? "detection-enabled" : "detection-disabled"); }
            UpdateVisionStatus();
            _surface.InvalidateVisual();
        }

        internal void UpdateDetectionModel(string path)
        {
            ValidateUiThread();
            // Another model finds other objects than those that the operator saw.
            CancelFollow();
            _input.DetectorModelProfilePath = path ?? "";
            _session.ConfigureDetection(_session.DetectionEnabled, _input.DetectorModelProfilePath);
            UpdateVisionStatus();
            _surface.InvalidateVisual();
        }

        private bool CurrentDetections(VideoFrame frame) => frame != null && _session.DetectionEnabled &&
            frame.DetectionRevision == _session.DetectionRevision;

        internal bool SelectTargetAt(Point point, Size viewport, bool follow = true)
        {
            ValidateUiThread();
            var frame = _displayedVideoFrame;
            if (frame == null || !frame.Fresh ||
                frame.Generation != _session.Generation ||
                !VideoGeometry.TryImagePoint(point, frame.Image.Size, viewport, out var pixel)) { return false; }
            // Clicking a detection box follows that detection; elsewhere a click selects a default region.
            var detection = CurrentDetections(frame) && _trackingMode == VisualTrackingMode.Object
                ? DetectionTargeting.At(frame.Detections, pixel, DetectionTargeting.MinimumSize(frame.Image.Size)) : null;
            if (detection == null)
            { return RequestRegion(frame, VideoGeometry.DefaultRegion(pixel, frame.Image.Size), null); }
            return follow ? FollowClicked(frame, detection) : RequestRegion(frame, detection.Bounds, detection.Label);
        }

        internal bool SelectRegion(RectangleF imageRegion)
        {
            ValidateUiThread();
            var frame = _displayedVideoFrame;
            return frame != null && RequestRegion(frame, imageRegion, null);
        }

        private bool RequestRegion(VideoFrame frame, RectangleF bounds, string label)
        {
            int cancels = Volatile.Read(ref _followCancels);
            RetireTarget("Initializing selected region");
            long revision = _session.RequestRegion(frame, bounds, _trackingMode);
            if (revision == 0)
            { SetTrackingStatus("Select a fresh, larger region after visual tracking is ready"); return false; }
            var selectionTarget = _aircraft == null ? null : OutputController.CaptureTarget(_aircraft);
            var selectionMav = selectionTarget?.Connection.MAV;
            _targetCancels = cancels;
            lock (_visionGate)
            {
                _selectedRegion = bounds; _selectedLabel = label; _regionRevision = revision; _regionReady = false;
                _latestTrackingSample = null;
                _selectedAimPoint = null; _selectionInitialized = false;
                _selectionDetectorIdentity = label == null ? null : frame.DetectorIdentity;
                _selectionTarget = selectionTarget; _selectionMav = selectionMav;
                _selectionStartedTicks = Stopwatch.GetTimestamp();
                _latestSequence = frame.Sequence; _latestReceivedTicks = frame.ReceivedTicks;
                _trackingStatus = "Initializing selected region";
                RecordTrackingEvent("target-selected");
            }
            UpdateVisionStatus();
            _surface.InvalidateVisual();
            return true;
        }

        internal bool StartTracking()
        {
            ValidateUiThread();
            _trackingFeedback = null;
            int cancels = Volatile.Read(ref _followCancels);
            if (!WpfUi.OnScreen(this)) { return false; }
            if (!_input.TrackingCalibrated)
            { SetTrackingStatus("Calibrate this input in Settings → Video before tracking"); return false; }
            if (_input.ServoGimbalAxes.Count > 0 && !_input.ServoGimbalAxes.Any(axis => axis.Axis == "Pitch" || axis.Axis == "Yaw"))
            { SetTrackingStatus("Automatic tracking needs a pitch or yaw gimbal axis"); return false; }
            // Before the angles: an input after this line stops the tracking that starts here.
            long manual = GimbalController.ManualRevision;
            if (!GimbalController.TryWrittenTarget(out float currentPitch, out float currentRoll, out float currentYaw,
                out string refusal))
            { SetTrackingStatus(refusal); return false; }
            if (_input.ServoGimbalAxes.Any(axis => axis.Axis == "Roll") && Math.Abs(currentRoll) > .1)
            { SetTrackingStatus("Level the gimbal roll before automatic tracking"); return false; }
            if (!_input.DropOldFrames || _input.QueueMaxBuffers != 1)
            { SetTrackingStatus("Tracking needs Drop old frames and a one-frame queue in Settings → Video"); return false; }
            if (currentPitch < _input.PitchMinDeg || currentPitch > _input.PitchMaxDeg ||
                currentYaw < _input.YawMinDeg || currentYaw > _input.YawMaxDeg)
            { SetTrackingStatus("Move the manual target inside the calibrated limits before tracking"); return false; }
            VideoTrackingSample sample;
            lock (_visionGate) { sample = _latestTrackingSample; }
            if (sample?.Fresh != true || !RegionReady || !SelectedRegion.HasValue ||
                sample.Region?.Revision != _regionRevision || !sample.Region.Found ||
                !_session.IsRegionCurrent(_regionRevision)) { return false; }
            var target = _aircraft == null ? null : OutputController.CaptureTarget(_aircraft);
            var mav = target?.Connection.MAV;
            if (!TryAircraftHeading(target, mav, out float heading))
            { SetTrackingStatus("Tracking requires fresh aircraft attitude and heartbeat"); return false; }
            lock (_visionGate)
            {
                if (!_selectedRegion.HasValue || !_regionReady) { return false; }
                ++_trackingRevision;
                _tracking = true; _trackingEnd = null;
                _trackingPaused = false;
                _trackingVisible = true;
                _trackingClaim = _followClaim = GimbalController.ClaimTracking();
                _trackingTarget = target; _trackingMav = mav;
                _trackingManualRevision = manual;
                _trackingVideoGeneration = sample.Generation;
                _trackingPitch = currentPitch; _trackingYaw = currentYaw;
                _trackingAircraftHeading = heading;
                _trackingUnappliedYawChange = 0;
                _servoTrackingController = default;
                _lastStepTicks = sample.ReceivedTicks; _lastRequestTicks = _nextRequestTicks = 0;
                _trackingStatus = "Tracking selected region";
                RecordTrackingEvent("tracking-started");
            }
            _targetCancels = cancels;
            // A cancel from a different thread, during the checks before.
            if (cancels != Volatile.Read(ref _followCancels)) { DisarmTracking(ManualInput); return false; }
            UpdateVisionStatus();
            return true;
        }

        internal void StopTracking() { CancelFollow(); DisarmTracking(OperatorStop); }
        private void OnManualGimbalInput() { CancelFollow(); DisarmTracking(ManualInput); }
        private void OnAircraftChanged()
        {
            // Mission Planner reports one change more than once. The later reports find no selection, so they do not take
            // the place of a newer status, for example why the camera delay check stopped.
            RetireTracking("Aircraft or connection changed; select again", keepStatus: true);
        }

        // Ends the target and each request to follow, so that the gimbal moves again only after a new request.
        // ended: the cause when NOMAD, and not the operator, gives up the target. The operator gets it when the gimbal tracking ran.
        // keepStatus: without a selection, the present status stays.
        private void RetireTracking(string reason, string ended = null, bool keepStatus = false)
        {
            CancelFollow();
            RetireTarget(reason, ended, keepStatus);
        }

        // Ends the target only. Auto follow and the memory of a lost target go on: use it only for a new selection and
        // for a target that the tracker lost in the usual way.
        private void RetireTarget(string reason, string ended = null, bool keepStatus = false)
        {
            StopFlyFollow(reason);
            lock (_visionGate)
            {
                bool changed = _tracking || _selectedRegion.HasValue, told = ended != null && _tracking;
                ++_trackingRevision;
                _tracking = false;
                // The reason from before stays, but there is no target now.
                _trackingEnd = ended == null ? null : _trackingEnd?.Replace(StartAgain, SelectAgain);
                _selectedRegion = null; _selectedLabel = null; _regionReady = false;
                _latestTrackingSample = null;
                _selectionDetectorIdentity = null; _selectedAimPoint = null;
                _selectionTarget = null; _selectionMav = null;
                _selectionInitialized = false; _trackingPaused = false; _trackingUnappliedYawChange = 0;
                _servoTrackingController = default;
                _trackingTarget = null; _trackingMav = null;
                if (changed || !keepStatus) { _trackingStatus = reason; _trackingFeedback = null; }
                if (told) { KeepTrackingEnd(ended, _autoFollow ? AutoAgain : SelectAgain); }
                if (changed) { RecordTrackingEvent("tracking-retired"); }
            }
            _session?.RetireRegion();
        }

        internal void SetTrackingStatus(string status)
        { lock (_visionGate) { _trackingStatus = _trackingFeedback = status; } UpdateVisionStatus(); }

        private void RetireTrackingRequest(long revision, string reason, string ended)
        {
            lock (_visionGate)
            {
                // A failed tracker is the first cause, also when its request ends later.
                if (_tracking && revision == _trackingRevision && !RetireFailedTarget()) { RetireTracking(reason, ended); }
            }
        }

        private void RecordTrackingEvent(string transition)
        {
            while (_trackingEvents.Count >= 32) { _trackingEvents.Dequeue(); }
            _trackingEvents.Enqueue(new TrackingTransition
            { Transition = transition, Reason = _trackingStatus, Utc = DateTime.UtcNow, Sequence = _latestSequence });
        }

        private void ShowTrackingHistory(object sender, EventArgs args)
        {
            TrackingTransition[] events;
            lock (_visionGate) { events = _trackingEvents.Reverse().ToArray(); }
            var menu = _trackingHistoryMenu;
            menu.IsOpen = false;
            menu.Items.Clear();
            foreach (var item in events)
            { menu.Items.Add(new System.Windows.Controls.MenuItem
                { Header = item.Utc.ToString("HH:mm:ss") + " UTC  " + item.Reason }); }
            if (events.Length == 0) { menu.Items.Add(new System.Windows.Controls.MenuItem { Header = "No tracking events" }); }
            // The History button sits in the More sheet, which closes on the click: anchor to More instead.
            menu.PlacementTarget = VideoControls.MoreButton;
            menu.Placement = System.Windows.Controls.Primitives.PlacementMode.Bottom;
            menu.IsOpen = true;
        }

        private static bool FreshAircraft(OutputController.NativeTarget target, MAVState mav)
        {
            if (target == null || mav == null || !target.IsCurrent || !ReferenceEquals(target.Connection.MAV, mav))
            { return false; }
            var packet = mav.getPacketLast((uint)MAVLink.MAVLINK_MSG_ID.HEARTBEAT);
            if (packet == null || packet.sysid != target.System || packet.compid != target.Component ||
                packet.rxtime.Kind != DateTimeKind.Utc) { return false; }
            double age = (DateTime.UtcNow - packet.rxtime).TotalSeconds;
            return age >= 0 && age <= 3.5 && packet.ToStructure<MAVLink.mavlink_heartbeat_t>().autopilot ==
                (byte)MAVLink.MAV_AUTOPILOT.ARDUPILOTMEGA;
        }

        private bool TrackingInputCurrent(long revision, long sequence, long? receivedSnapshot = null)
        {
            OutputController.NativeTarget target;
            MAVState mav;
            long received, videoGeneration, regionRevision, claim;
            lock (_visionGate)
            {
                if (!_tracking || _trackingPaused || !_regionReady || !_trackingVisible ||
                    revision != _trackingRevision || (receivedSnapshot.HasValue ? sequence > _latestSequence : sequence != _latestSequence))
                { return false; }
                target = _trackingTarget; mav = _trackingMav;
                received = receivedSnapshot ?? _latestReceivedTicks; videoGeneration = _trackingVideoGeneration;
                regionRevision = _regionRevision; claim = _trackingClaim;
            }
            double age = (Stopwatch.GetTimestamp() - received) / (double)Stopwatch.Frequency;
            return age >= 0 && age < .5 && _session.State == VideoState.Streaming &&
                claim == GimbalController.CurrentTrackingClaim && _session.IsRegionCurrent(regionRevision) &&
                _session.Generation == videoGeneration &&
                TryAircraftHeading(target, mav, out _);
        }

        private static bool TryAircraftHeading(OutputController.NativeTarget target, MAVState mav, out float heading)
        {
            heading = 0;
            if (!FreshAircraft(target, mav)) { return false; }
            var packet = mav.getPacketLast((uint)MAVLink.MAVLINK_MSG_ID.ATTITUDE);
            if (packet == null || packet.sysid != target.System || packet.compid != target.Component ||
                packet.rxtime.Kind != DateTimeKind.Utc) { return false; }
            double age = (DateTime.UtcNow - packet.rxtime).TotalSeconds;
            var attitude = packet.ToStructure<MAVLink.mavlink_attitude_t>();
            return VideoTrackingAngles.TryPredictHeading(attitude.yaw, attitude.roll, attitude.pitch,
                attitude.pitchspeed, attitude.yawspeed, age, out heading);
        }

        private bool FreshTrackingVideo() => _displayedVideoFrame?.Fresh == true &&
            _displayedVideoFrame.Generation == _session.Generation && _session.State == VideoState.Streaming &&
            _session.HasRegion(_regionRevision);

        // The tracker or the media worker ended the target with an error. Its text is the reason for fly follow and for the operator, not one
        // of the results of the error: "Video stale" or "Target lost". It can run in the tracking lock, as RetireTracking
        // can: it takes only the locks of the session and of the flight command, never the output lock.
        private bool RetireFailedTarget()
        {
            string error = _session.TargetFault;
            if (error == null || !SelectedRegion.HasValue || _session.HasRegion(_regionRevision)) { return false; }
            StopFlyFollow(error.Replace("Tracking stopped: ", "").TrimEnd('.'));
            // Auto follow goes on with another target. The end of the media worker ends it, because that ends the detection.
            ForgetFollowTarget();
            RetireTarget(error);
            return true;
        }

        private void UpdateVisionSample(VideoTrackingSample sample)
        {
            lock (_visionGate)
            {
                if (!_selectedRegion.HasValue || RetireFailedTarget()) { return; }
                if (sample.Generation != _session.Generation || sample.Region?.Revision != _regionRevision ||
                    sample.Sequence <= _latestSequence) { return; }
                // Initialization may outlive the displayed frame; only a fresh later update can establish readiness.
                if (!sample.Fresh && sample.Region.Found && WaitingForRegionInitialization) { return; }
                if (!sample.Fresh)
                {
                    if (_tracking && FreshTrackingVideo()) { PauseTracking("Tracking delayed; waiting for verified image"); }
                    else { EndWithoutResult(); }
                    return;
                }
                if (_tracking && (sample.ReceivedTicks - _latestReceivedTicks) /
                    (double)Stopwatch.Frequency >= .5)
                {
                    if (FreshTrackingVideo()) { PauseTracking("Tracking delayed; waiting for verified image"); }
                    else { EndWithoutResult(); }
                    // The end of the tracker or of the media worker can retire the target here.
                    if (!_selectedRegion.HasValue) { return; }
                }
                _selectionInitialized = true;
                _latestTrackingSample = sample;
                if (sample.Region.State == VisualTrackingState.Searching || sample.Region.State == VisualTrackingState.Outside)
                {
                    PauseTracking(sample.Region.Status);
                    _latestSequence = sample.Sequence; _latestReceivedTicks = sample.ReceivedTicks;
                    return;
                }
                if (!sample.Region.Found || !sample.Region.Bounds.HasValue || !sample.Region.AimPoint.HasValue)
                {
                    LoseTarget(sample.Region.Status ?? "Target lost; select again",
                        (sample.Region.Status ?? "target lost").Replace("; select again", ""));
                    return;
                }
                _selectedRegion = sample.Region.Bounds; _regionReady = true;
                _selectedAimPoint = sample.Region.AimPoint;
                if (!_tracking) { _trackingStatus = _trackingEnd ?? "Region locked; click Start tracking to move the gimbal"; }
                _latestSequence = sample.Sequence; _latestReceivedTicks = sample.ReceivedTicks;
            }
            if (ResumeTracking(sample)) { return; }
            _ = DriveTrackingAsync(sample);
        }

        private async Task DriveTrackingAsync(VideoTrackingSample sample)
        {
            long revision, manual, generation, stepTicks;
            float pitch, yaw, headingChange, compensation;
            ServoTrackingController servoController;
            OutputController.NativeTarget target;
            MAVState mav;
            lock (_visionGate) { target = _trackingTarget; mav = _trackingMav; }
            if (!TryAircraftHeading(target, mav, out float heading)) { return; }
            lock (_visionGate)
            {
                double dt = (sample.ReceivedTicks - _lastStepTicks) / (double)Stopwatch.Frequency;
                headingChange = VideoTrackingAngles.HeadingChangeDegrees(_trackingAircraftHeading, heading) +
                    _trackingUnappliedYawChange;
                float step = _input.TrackingMaxRateDegSec * (float)Math.Min(dt, .2);
                compensation = GimbalCommand.Clamp(headingChange, -step, step);
                if (!_tracking || _trackingPaused || !_selectedAimPoint.HasValue || !_regionReady ||
                    sample.ReceivedTicks + Stopwatch.Frequency / 100 < _nextRequestTicks) { return; }
                // Propose a value copy: busy/retired requests must not advance PID state.
                servoController = _servoTrackingController;
                stepTicks = _lastStepTicks;
                bool stepped = _input.ServoGimbalAxes.Count > 0
                    ? servoController.TryStep(_input, sample.ImageSize, _selectedAimPoint.Value,
                        _trackingPitch, _trackingYaw, dt, out pitch, out yaw,
                        compensation, _trackingMode == VisualTrackingMode.Object)
                    : VideoTrackingAngles.TryStep(_input, sample.ImageSize, _selectedAimPoint.Value,
                        _trackingPitch, _trackingYaw, dt, out pitch, out yaw,
                        compensation, _trackingMode == VisualTrackingMode.Object);
                if (!stepped)
                {
                    if (_trackingMode == VisualTrackingMode.Object)
                    { _trackingAircraftHeading = heading; _trackingUnappliedYawChange = 0; }
                    return;
                }
                revision = _trackingRevision; manual = _trackingManualRevision; generation = _trackingTarget.Generation;
            }
            if (!TrackingInputCurrent(revision, sample.Sequence) || Interlocked.Exchange(ref _trackingInFlight, 1) != 0)
            { return; }
            try
            {
                lock (_visionGate)
                {
                    if (stepTicks != _lastStepTicks) { return; }
                    _lastRequestTicks = Stopwatch.GetTimestamp();
                    // A 30 Hz schedule on frame receipt, not on UI pickup, which lands on 15.6 ms timer steps. A frame
                    // 10 ms early or late keeps the schedule, so jitter does not drop fresh 30 FPS frames; a longer gap
                    // restarts it, so overdue sends never accumulate.
                    _nextRequestTicks = Math.Max(_nextRequestTicks, sample.ReceivedTicks - Stopwatch.Frequency / 100) +
                        Stopwatch.Frequency / 30;
                }
                var result = await GimbalController.RequestTrackingTargetAsync(pitch, yaw, generation, manual,
                    () => TrackingInputCurrent(revision, sample.Sequence,
                        _input.ServoGimbalAxes.Count > 0 ? sample.ReceivedTicks : (long?)null), _input.Name).ConfigureAwait(false);
                if (result.Submitted)
                {
                    Interlocked.Increment(ref _submittedTrackingCommands);
                    lock (_visionGate)
                    {
                        _commandedPitch = pitch; _commandedYaw = yaw;
                        _commandGeneration = generation; _commandVideoGeneration = sample.Generation;
                        if (_tracking && revision == _trackingRevision)
                        {
                            _trackingPitch = pitch; _trackingYaw = yaw; _trackingAircraftHeading = heading;
                            _servoTrackingController = servoController;
                            _lastStepTicks = sample.ReceivedTicks;
                            // Carry rate clipping; TryStep's deliberate Object attenuation is already excluded.
                            _trackingUnappliedYawChange = (_input.ServoGimbalAxes.Count > 0 &&
                                !_input.ServoGimbalAxes.Any(axis => axis.Axis == "Yaw")) ||
                                yaw == _input.YawMinDeg || yaw == _input.YawMaxDeg
                                ? 0 : headingChange - compensation;
                            _trackingStatus = yaw == _input.YawMinDeg || yaw == _input.YawMaxDeg
                                ? "Tracking · pan target limit"
                                : pitch == _input.PitchMinDeg || pitch == _input.PitchMaxDeg
                                    ? "Tracking · tilt target limit" : "Tracking selected region";
                        }
                    }
                }
                // A known pre-dispatch busy result drops this sample; only a new fresh frame may try again.
                else if (result.Outcome != GimbalRequestOutcome.Busy)
                {
                    RetireTrackingRequest(revision, "Gimbal request not confirmed; select again before retrying",
                        "the aircraft did not confirm the gimbal command");
                }
            }
            catch (Exception error)
            {
                RetireTrackingRequest(revision, "Gimbal request failed; check before selecting again", "the gimbal command failed");
                Log.Error("Gimbal tracking request failed", error);
            }
            finally { Interlocked.Exchange(ref _trackingInFlight, 0); }
        }

        private void UpdateVisionStatus()
        {
            if (!_showControls || _lblVisionStatus == null) { return; }
            RetireFailedTarget();
            if (SelectedRegion.HasValue && _selectionTarget != null && (!_selectionTarget.IsCurrent ||
                !ReferenceEquals(_selectionTarget.Connection.MAV, _selectionMav)))
            { RetireTracking("Aircraft or connection changed; select again"); }
            if (IsTracking && TrackingEndCause() is string cause) { DisarmTracking(cause); }
            if (IsTracking && _latestTrackingSample?.Fresh != true)
            {
                if (FreshTrackingVideo()) { PauseTracking("Tracking delayed; waiting for verified image"); }
                else { EndWithoutResult(); }
            }
            if (RegionReady && !_session.IsRegionCurrent(_regionRevision))
            {
                lock (_visionGate)
                {
                    if (_session.HasRegion(_regionRevision))
                    { PauseTracking("Target unverified; searching original reference"); }
                    else if (!RetireFailedTarget()) { LoseTarget("Target lost; select again", "target lost"); }
                }
            }
            if (_selectionInitialized && SelectedRegion.HasValue && !_session.HasRegion(_regionRevision) && !RetireFailedTarget())
            { LoseTarget("Selected reference retired; select again", "target lost"); }
            if (SelectedRegion.HasValue && !IsTracking && !WaitingForRegionInitialization &&
                !_selectionInitialized && !RetireFailedTarget())
            { RetireTarget("Selection expired; select the current image again"); }
            if (SelectedRegion.HasValue && RegionReady && _latestTrackingSample?.Fresh != true)
            { EndWithoutResult(); }
            string error = _session.AnalysisError, slow = _session.SlowDetection ?? SlowDepthOverlay;
            // The fly follow selection hint shows for 3 s at most, and never after fly follow stops.
            if (_trackingFeedback == FlyFollowSelectionHint && (_flightFollow?.Active != true ||
                Stopwatch.GetTimestamp() > _flyFollowHintUntil)) { _trackingFeedback = null; }
            _lblVisionStatus.Text = _trackingFeedback ?? (IsTracking ? TrackingStatus.Replace(" selected region", "") :
                _session.TrackerLoading ? "Loading tracker" : error != null ? error : WaitingForRegionInitialization ? "Selecting target" :
                _trackingEnd != null ? TrackingEndLine() :
                SelectedRegion.HasValue && !RegionReady ? _trackingMode + " searching" :
                slow != null && !RegionReady ? slow :
                !_input.TrackingCalibrated ? "Gimbal tracking needs calibration: Settings → Video" :
                RegionReady ? "Target selected · Start tracking to move the gimbal" : SelectionPrompt);
            string detail = TrackingStatus + (error == null ? "" : " | " + error) + (slow == null ? "" : " | " + slow) +
                MotionEstimateDetail() +
                (!_input.TrackingCalibrated ? " | Calibration: Settings → Video" : "");
            // A flight warning outranks tracking guidance; the bar shows one short line and the tooltip has it all.
            string flight = DepthFollowStatus();
            if (flight != null && _trackingFeedback == null) { _lblVisionStatus.Text = flight; }
            if (_trackingFeedback != null || flight != null || error != null || _trackingEnd != null)
            { _lblVisionStatus.Foreground = WpfTheme.Warning; }
            else { _lblVisionStatus.ClearValue(System.Windows.Controls.TextBlock.ForegroundProperty); }
            _lblStatus.ToolTip = _lblStatus.Text + "\n" + detail;
            // The bar can show a line of the detail, so each line comes one time.
            _lblVisionStatus.ToolTip = string.Join("\n",
                (_lblVisionStatus.Text + "\n" + detail.Replace(" | ", "\n")).Split('\n').Distinct());
            _detectButton.Content = _session.DetectionLoading ? "Loading…" : _session.DetectionEnabled ? "Detect on" : "Detect";
            VideoControls.AutoFollowCaption.Text = _autoFollow ? "Auto follow on" : "Auto follow";
            AutomationProperties.SetName(VideoControls.AutoFollowButton, VideoControls.AutoFollowCaption.Text);
            VideoControls.TrackCaption.Text = IsTracking ? "Stop tracking" : "Start tracking";
            AutomationProperties.SetName(_trackButton, VideoControls.TrackCaption.Text);
            _trackButton.IsEnabled = IsTracking || (_input.TrackingCalibrated && RegionReady &&
                _latestTrackingSample?.Fresh == true &&
                _session.IsRegionCurrent(_regionRevision));
            // A disabled button says what blocks it.
            _trackButton.ToolTip = IsTracking ? "Stop automatic gimbal tracking." :
                _trackButton.IsEnabled ? "Follow the verified selection with the gimbal." :
                !_input.TrackingCalibrated ? "Calibrate this input in Settings → Video before tracking." :
                !SelectedRegion.HasValue ? SelectionPrompt + " first." :
                "Wait until the selected target is verified.";
            System.Windows.Controls.ToolTipService.SetShowOnDisabled(_trackButton, true);
            _clearAreaButton.IsEnabled = SelectedRegion.HasValue;
        }

        private static readonly Media.Pen DetectionPen = Pen(WpfTheme.Brush(NOMADTheme.OVERLAY_DETECTION, 255), 2);

        private void PaintDetections(VideoSurface surface, Media.DrawingContext graphics)
        {
            var frame = _displayedVideoFrame;
            if (frame == null || !frame.Fresh) { return; }
            var area = VideoGeometry.ImageRectangle(frame.Image.Size, surface.Viewport);
            float scale = area.Width / frame.Image.Width;
            var detections = CurrentDetections(frame) ? frame.Detections : Array.Empty<VideoDetection>();
            var tracked = VerifiedRegion(frame, out var aim);
            string label;
            lock (_visionGate) { label = _selectedLabel; }
            var confirmed = tracked.HasValue ? DetectionTargeting.Confirming(detections, tracked.Value, label) : null;
            foreach (var detection in detections)
            {
                if (ReferenceEquals(detection, confirmed)) { continue; }
                var bounds = detection.Bounds;
                var display = new RectangleF(area.X + bounds.X * scale, area.Y + bounds.Y * scale,
                    bounds.Width * scale, bounds.Height * scale);
                graphics.DrawRectangle(null, DetectionPen, ToRect(display));
                DrawLabel(surface, graphics, detection.Label + " " + detection.Confidence.ToString("0.00"),
                    DetectionPen.Brush, display.X, display.Y, 0, 1, area);
            }
            PaintSelectedRegion(surface, graphics, area, scale, tracked, aim, confirmed);
        }
    }

    internal sealed class TrackingTransition
    {
        public string Transition { get; set; }
        public string Reason { get; set; }
        public DateTime Utc { get; set; }
        public long Sequence { get; set; }
    }
}
