// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System;
using System.Collections.Generic;
using System.Drawing;
using System.IO;
using System.Reflection;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;
using NOMAD.MissionPlanner;

internal static partial class VideoLifetimeTests
{
    // The second process of the stall witness runs the same program. It must not load the plugin.
    [STAThread]
    private static int Main(string[] args) => args.Length == 2 && args[0] == StallWitness.MachineArgument
        ? StallWitness.WatchMachine(args[1]) : RunCases(args);

    private static StallWitness _stalls;

    private static int RunCases(string[] args)
    {
        var previousContext = SynchronizationContext.Current;
        bool autoInstall = WindowsFormsSynchronizationContext.AutoInstall;
        WindowsFormsSynchronizationContext uiContext = null;
        var output = new QueuedOutput(Console.Out);
        Console.SetOut(output);
        AppDomain.CurrentDomain.UnhandledException += (sender, fault) => output.Flush();
        try
        {
            WindowsFormsSynchronizationContext.AutoInstall = false;
            uiContext = new WindowsFormsSynchronizationContext();
            SynchronizationContext.SetSynchronizationContext(uiContext);
            string references = args[0];
            AppDomain.CurrentDomain.AssemblyResolve += (sender, request) =>
            {
                string name = new AssemblyName(request.Name).Name;
                string path = Path.Combine(references, name == "MissionPlanner" ? name + ".exe" : name + ".dll");
                return File.Exists(path) ? Assembly.LoadFrom(path) : null;
            };
            ConfigureVideoTestStorage();
            string probe = null;
            bool firstUse = false;
            for (int index = 1; index < args.Length; index++)
            {
                if (args[index] == "--keep-going") { _keepGoing = true; }
                else if (args[index] == "--list") { _list = true; }
                else if (args[index] == "--filter" && index + 1 < args.Length) { _filter = args[++index]; }
                else if (args[index] == "--exact" && index + 1 < args.Length) { _exact.Add(args[++index]); }
                else if (args[index] == "--except" && index + 1 < args.Length) { _except = args[++index]; }
                else if (args[index] == "--capture-probe" && index + 1 < args.Length) { probe = args[++index]; }
                else if (args[index] == FirstUseArgument) { firstUse = true; }
                else { throw new ArgumentException("Unknown video test argument: " + args[index]); }
            }
            if (!_list) { _stalls = new StallWitness(uiContext); }
            if (probe != null)
            {
                Run("native capture pipeline stays NULL and preserves exact UTF-8 device identity", () => CaptureNativeNull(probe));
                return Summarize();
            }
            if (firstUse) { Run("first use of a flight command", FirstUseOfFlightCommand); return Summarize(); }
            Run("shared video leaves a bounded thread pool available", VideoThreadPoolAvailability);
            Run("native worker first start in a new folder needs no pool thread", MediaWorkerColdStartWithoutPool);
            Run("native worker startup and heartbeat survive an exhausted parent pool", MediaWorkerPoolStarvation);
            Run("native worker outlives a 3 s parent suspension", MediaWorkerSuspendedParent);
            Run("native worker shutdown retires process handles without a subsequent open", MediaWorkerShutdownHandles);
            Run("fixture directory delete fails on a live worker and waits for a held file", FixtureDirectoryCleanup);
            Run("old media worker folders go; current, used, foreign and linked folders stay", OldWorkerFolders);
            Run("old media worker folder removal beside a second Mission Planner", OldWorkerFoldersRace);
            Run("old vision folders of the media worker go; current, used and foreign folders stay", OldVisionFolders);
            Run("media worker folder cleanup does not go through a link", LinkedWorkerFolders);
            Run("media worker start removes old folders and holds its own", OldWorkerFoldersAtStart);
            Run("media worker holds the vision folders that it uses", HeldVisionFolders);
            Run("media worker replaces a damaged vision file and names one that is in use", DamagedVisionFile);
            Run("native worker start that fails after launch stops the launched child", MediaWorkerFailedStart);
            Run("media worker failures reach the operator and the logs", MediaWorkerErrors);
            Run("a tracker loads its code before its first timed call", TrackerLoadsItsCode);
            Run("owned media worker faults preserve parent UI and bounded plain recovery", MediaWorkerIsolation);
            Run("owned media worker held operations and high-rate display alignment", MediaWorkerHeldOperations);
            Run("media worker cancels an operation that waits for the GPU", CanceledWaitForTheGpu);
            Run("media shared view survives resize and releases mapping handles on close", MediaSharedViewResizeAndClose);
            Run("fisheye lens change fences frames of the old map", LensChangeFencesOldFrames);
            Run("a flight command finds its fonts and drawings loaded", () => FirstUseInNewProgram(references));
            // Uses the fixture worker; later cases start the production worker again.
            Run("obstacle pipeline latency", () => ObstaclePipelineLatency(false));
            Run("fly follow fault stops fly follow only; video, depth and obstacle output go on",
                () => ObstaclePipelineLatency(true));
            Run("flight commands hold when the aircraft's clock is lost, and go on when it comes back",
                () => ObstaclePipelineLatency(false, clockLoss: true));
            Run("slow depth: CPU-rate scans reach the map and ArduPilot; fly follow refuses",
                () => ObstaclePipelineLatency(false, 650));
            Run("native RTSP discovery preserves normal OPTIONS", () => NativeRtspDiscovery(false));
            Run("native RTSP discovery tolerates receivers that reset OPTIONS", () => NativeRtspDiscovery(true));
            Run("native media transport and opt-in isolated GPU pipeline", NativeMediaTransport);
            Run("native CPU tracking latency includes the media worker handoff", NativeCpuTrackingLatency);
            Run("native Area tracking keeps a target at the image edge", NativeAreaAtTheEdge);
            Run("native Object tracking reports two equal objects as a lost identity", NativeEqualObjects);
            Run("native tracking latency under depth load (report)", TrackingUnderDepthLoad);
            Run("local capture inputs share playback and exact device ownership", LocalCaptureInputs);
            Run("local capture profile validation and configuration round trip", LocalCaptureProfiles);
            Run("passive capture picker, missing device and draft isolation", LocalCaptureSettings);
            Run("History menu click/close/reopen retains ownership until player disposal", TrackingHistoryMenuLifetime);
            Run("one exclusive camera feeds Dashboard, Video and HUD until its last viewer closes", SharedCameraViews);
            Run("one UDP network input feeds Dashboard and Video; distinct sources stay separate", SharedNetworkViews);
            Run("shared camera clones preserve receipt clocks and bound slow viewers", SharedCameraClocksAndLatestFrame);
            Run("camera EOF, unplug and failed startup reach every viewer and permit explicit restart", SharedCameraEndAndFailure);
            Run("camera close joins before reopen, source generations fence late pixels and networks stay separate",
                SharedCameraClosingAndSourceChange);
            Run("shared camera error reaches fly follow before the camera is closed", SharedCameraErrorBeforeClose);
            Run("playback controls attached", PlaybackControlsAttached);
            Run("video options open in an overlay sheet", VideoOptionsSheet);
            Run("WPF video actions preserve native playback, host DPI and fullscreen keyboard input", WpfVideoActions);
            Run("video status footer keeps playback and tracking readable at every size", VideoStatusFooterLayout);
            Run("tracking refusal stays visible after fresh video", TrackingFailureFeedback);
            Run("silent video shows stale status and releases HUD pixels until fresh recovery", StaleVideoDisplay);
            Run("snapshot files preserve captures and handle write failure", SnapshotFilesAndFailure);
            Run("a failed snapshot or observation gives its cause and leaves no file", FailedPictureFiles);
            Run("a slow disk does not stop the UI thread, and the file or its error comes later", SlowDisk);
            Run("the detector finds its saved model in the load, not in the click", DetectionReadsItsModelLater);
            Run("video toggles fit enabled labels at enlarged fonts", VideoToggleButtonSizing);
            Run("disabled buttons remain readable and inactive in the dark theme", DisabledButtonsKeepContrast);
            Run("tracking ray geometry and calibrated image directions", TrackingRayGeometry);
            Run("fisheye rectification puts known rays at their pinhole pixels", LensRectificationGeometry);
            Run("fisheye lens limits, aspect, wire text and Gyroflow import", LensProfileLimits);
            Run("fisheye lens settings: presets, import, warning and calibration reset", LensSettings);
            Run("servo visual feedback centers a delayed PWM plant through motion and turns", ServoTrackingResponse);
            Run("servo position feedback settles faster than the previous angular-rate integrator", ServoTrackingStepResponse);
            Run("servo feedback bounds acceleration, travel, windup and reset", ServoTrackingLimitsAndReset);
            Run("ground anchor geometry, dateline, mirrored rays and invalidation", GroundProjectionGeometry);
            Run("ground projection to a target height round-trips and removes raised-surface error",
                GroundProjectionTargetHeight);
            Run("geo groups: 10 m link chains and near-link warnings", GeoClusterRules);
            Run("geo groups of random fields: linked inside, apart between, smallest circles", GeoClusterRandomFields);
            Run("geo snapshot marks, linked ghosts, frame distances, map pins and hover", GeoSnapshotMarksAndGhosts);
            Run("geo ghosts at their own height, inside the image, linked on the ground", GeoGhostsOnGround);
            Run("geo marks on live video: oblique round trip, ring pick, labels and done", GeoLiveMarkersAndPick);
            Run("geo snapshots in a live player: freeze, marks, Space, save and clear on change", GeoSnapshotsInPlayer);
            Run("geo snapshots: Save names a picture that was not written", GeoSnapshotLostPicture);
            Run("depth obstacle scale fit, sectors, vertical band and invalid scenes", DepthObstacleGeometry);
            Run("depth far trunks at low and high altitude", DepthFarTrunks);
            Run("target follow law, standoff, feed-forward and velocity estimate", TargetFollowGeometry);
            Run("target velocity estimate of a noisy walker and a still target", TargetVelocityWalker);
            Run("fly follow holds while the obstacle memory has no frame for the aircraft", FollowHoldsWithoutMapFrame);
            Run("fly follow refuses a target position jump and stops when it persists", FollowRejectsTargetJump);
            Run("fly follow first yaw turns from the aircraft heading at the limited rate", FollowFirstYawFromHeading);
            Run("fly follow inside the standoff holds position and yaws, and says so", FollowInsideStandoff);
            Run("fly follow stop reports a hold only when it sent one", FollowStopStatesWhatWasSent);
            Run("fly follow send queue stays bounded and newest-first on a slow link", FollowSendQueueBounded);
            Run("fly follow preflight items, GUID_TIMEOUT bounds and first-failure refusal", FollowPreflightItems);
            Run("fly follow preflight card rows, marks, fixes and summary", FollowPreflightCard);
            Run("fly follow preflight shows in a live player and opens from its mark", FollowPreflightInPlayer);
            Run("airframe mask body frame, propellers in nose-down flight and scan", AirframeMaskGeometry);
            Run("airframe mask pointing sectors", AirframeSectors);
            Run("obstacle memory confirmation, expiry, points, PLY and integration time", ObstacleMemoryConfirmation);
            Run("obstacle memory keeps a near trunk that is beside the view", ObstacleMemoryKeepsNearTrunk);
            Run("full obstacle memory drops the farthest cells, not a new near obstacle", ObstacleMemoryFull);
            Run("obstacle points: nearest first, heading, range and level in the body frame", MapPoints);
            Run("ground grid stays flat and bounded; map directions and columns", GroundGridAndView);
            Run("stop rule sees the trunk that the setpoints on their way lead to", StopRuleSeesSentSetpoints);
            Run("path planner around mapped obstacles and depth range", MapSteering);
            Run("path planner never throws or returns a non-finite command on random inputs", PathPlannerRobustness);
            Run("path planner reuses its grid buffers", PathPlannerAllocation);
            Run("fly to here law: goal, refusals, yaw first, speed, arrival and course", PlannedGoToLawCases);
            Run("fly to here law never throws or commands a non-finite velocity", PlannedGoToLawRobustness);
            Run("fly to here start, yaw first, motion, pole, arrival and one command at a time", PlannedGoToFlight);
            Run("fly to here stop, pilot mode change, fault and missing map frame", PlannedGoToEnds);
            Run("report rate: a request with no answer does not hold the link", ReportRateLeavesTheLinkFree);
            Run("position reports: a fast rate stays, and NOMAD asks again after an outage", FastReportsStay);
            Run("report rate: after an aircraft change the old aircraft gets its own rate", OldAircraftGetsItsRate);
            Run("position age: it has the delay of the link, and no start without it", PositionAgeHasTheLinkDelay);
            Run("obstacle memory has a trunk at its place with late reports", LateReportsMapTheTrunkRight);
            Run("position age: slow reports warn before the start and name the cause of a hold", SlowPositionsWarn);
            Run("position age: an old report holds a flight, and a new one lets it go on", OldPositionHoldsTheFlight);
            Run("fly follow and fly to here plan from the position report, not from the frame", PlansFromThePositionReport);
            Run("a video view fault sends each hold before it logs, also after a failed stop", ViewFaultHolds);
            Run("command end: plugin exit writes one hold before the link closes", () => CommandEndsAtExit(false));
            Run("command end: plugin exit drops a queued velocity and writes one hold", () => CommandEndsAtExit(true));
            Run("command end: the exit keeps the link open after the hold", () => CommandEndKeepsTheLinkOpen(false));
            Run("command end: an exit right after a stop keeps the link open", () => CommandEndKeepsTheLinkOpen(true));
            Run("command end: a blocked link does not block the exit, and the status waits", CommandEndOnBlockedLink);
            Run("command end: a restart does not replace the hold", CommandRestartKeepsTheHold);
            Run("command end: a failed thread start refuses the command and loses no hold", CommandWithoutThreadStart);
            Run("command end: a full thread pool does not delay the hold", CommandEndWithFullThreadPool);
            Run("command end: Settings Save writes one hold", CommandEndsAtSettingsSave);
            Run("settings: a save uses the present file, not the old values of this window", SettingsUseThePresentFile);
            Run("camera, arrow keys and Settings on a disk that does not answer", ProfileSavesOnSlowDisk);
            Run("a flight command during the payload wait of Settings gives the inputs back", FlightCommandDuringPayloadWait);
            Run("a gimbal rate that changes while Settings opens stays after Save", GimbalRateWhileSettingsOpens);
            Run("command end: another aircraft on the link; the hold goes to the old one", CommandEndsAtAircraftChange);
            Run("command end: another link; the hold goes to the old aircraft", CommandEndsAtLinkChange);
            Run("command end: LOITER or disarmed gets nothing", CommandEndLeavesThePilotAlone);
            Run("command end: a disconnect or a failed write says that no hold went out", CommandEndWithoutHold);
            Run("command end: the hold is checked again when it is written", CommandEndChecksAtTheWrite);
            Run("command end: an old heartbeat keeps the hold", OldHeartbeatKeepsTheHold);
            Run("command end: a lost heartbeat ends with a hold and an alert", LostHeartbeatEndsWithAHold);
            Run("command end: a guided target of Mission Planner gets no hold", MissionPlannerTargetGetsNoHold);
            Run("command end: a target that stalls after the stop gets no hold", () => AStalledTargetGetsNoHold(false));
            Run("command end: a target to the same point that stalls gets no hold", () => AStalledTargetGetsNoHold(true));
            Run("command end: a target on another link cancels the hold that waits", ATargetOnAnotherLinkCancelsTheHold);
            Run("command end: a target during the write of the hold alerts", ATargetDuringTheWriteOfTheHoldAlerts);
            Run("command end: a target on a closed link cancels nothing", ATargetOnAClosedLinkCancelsNothing);
            Run("command end: one other write gives no long wait", ABusyLinkGivesNoLongWait);
            Run("command end: many small writes delay the hold shortly", () => ManySmallWritesDelayTheHoldShortly(false));
            Run("command end: many small writes delay the exit shortly", () => ManySmallWritesDelayTheHoldShortly(true));
            Run("command end: a late report of a target alerts", ALateReportAlerts);
            Run("command end: the limit of the waits leaves time for one report", TheLimitLeavesTimeForOneReport);
            Run("command end: a refused velocity gives no alert", ARefusedVelocityGivesNoAlert);
            Run("command end: the exit has time for the hold", TheExitHasTimeForTheHold);
            Run("command end: each aircraft has its own alert", EachAircraftHasItsOwnAlert);
            Run("command end: no alert before the first velocity", NoAlertBeforeTheFirstVelocity);
            Run("command end: a guided target of another station gets no hold", AnotherStationGetsTheAircraft);
            Run("command end: a command on another link ends nothing", ACommandOnAnotherLinkEndsNothing);
            Run("command end: a reposition command of this computer gets no hold", MissionPlannerRepositionGetsNoHold);
            Run("command end: commands leave the packet events of Mission Planner alone", CommandsLeaveThePacketEventsAlone);
            Run("command end: a new Fly To Here altitude ends nothing", MissionPlannerAltitudeEndsNothing);
            Run("command end: a target that Mission Planner could not send gives an alert",
                FailedMissionPlannerTargetAlerts);
            Run("command end: a target of Mission Planner after the hold comes last", ALateMissionPlannerTargetComesLast);
            Run("command end: a hold that waits 1 s gives an alert until the end is known", AWaitingHoldAlerts);
            Run("command end: alerts show and speak only when the aircraft can fly on", AlertsOnlyWhenTheAircraftCanFlyOn);
            Run("command end: the pilot comes before a closed link", ThePilotComesBeforeAClosedLink);
            Run("obstacle points give way to a confirmed termination", PointsGiveWayToTermination);
            Run("command end: another window sends no obstacle points during fly follow",
                () => CommandWithholdsPointsOfAnotherPlayer(true));
            Run("command end: another window sends no obstacle points during fly to here",
                () => CommandWithholdsPointsOfAnotherPlayer(false));
            Run("command end: exit with no command sends nothing", ExitWithoutCommandSendsNothing);
            Run("command end: Settings opens only after the stop", SettingsWaitForTheCommandEnd);
            Run("fly to here preflight: shared items, go-to items, avoidance division", PlannedGoToPreflight);
            Run("fly to here in a live player: map menu host, refusal, button and badge", PlannedGoToInPlayer);
            Run("fly to here is blocked in the map menu when its warnings fail", FailedGoToWarnings);
            Run("fly to here after an error at its start: the text follows the state", GoToStartErrors);
            Run("an error in the update of a command gives a notification with its end", CommandUpdateErrors);
            Run("planned path overlay: ground ribbon, obstacle columns and epoch", PlannedPathOverlay);
            Run("obstacle columns fade with the age of their cell", ObstacleColumnsFadeByAge);
            Run("a close obstacle column stays when the camera looks down", CloseColumnStaysWhenTheCameraLooksDown);
            Run("an obstacle column behind the camera is cut at the view", ColumnEndsAreCutAtTheView);
            Run("route ribbon splits where the path leaves the view", RouteRibbonSplitsAtGaps);
            Run("path planner forest benchmark", PathPlannerBenchmark);
            Run("path planner on ArduCopter SITL", PathPlannerSitl);
            Run("path planner at slow depth scan rates (report)", PathPlannerAtSlowDepth);
            Run("path planner with late reports flies slower and hits no trunk", LateReportsFlySlower);
            Run("path planner with old poses (report)", PathPlannerAtOldPoses);
            Run("heading ring cardinal directions and native yaw frames", HeadingReportedFrames);
            Run("servo mount pose stays continuous through nadir", ServoPoseThroughNadir);
            Run("gimbal demand holds only after the gimbal can reach it", DemandFollowerTiming);
            Run("native motion history, actual delayed samples and submitted pose steps", NativeMotionHistory);
            Run("native motion history: a step without an answer needs the time of the link", UnansweredGimbalStepWaitsForTheLink);
            Run("native primary mount, held target, cached HOME and reboot references", NativeMotionReferences);
            Run("the report of an autopilot mount gives the gimbal angles", MountReportGivesTheGimbalAngles);
            Run("the report of a servo mount on a leaning aircraft gives its command", ServoMountGivesItsCommand);
            Run("delayed tracking stays centered through aircraft yaw and reversal", DelayedTrackingResponse);
            Run("lock order: a lost target during a gimbal request ends fly follow", LostTargetDuringGimbalRequest);
            Run("lock order: a failed tracker during a gimbal request ends fly follow", FailedTrackerDuringGimbalRequest);
            Run("a gimbal request that ends after its target keeps the first cause", GimbalRequestEndsAfterItsTarget);
            Run("the end of the media worker during a status update keeps the first cause", FaultDuringStatusUpdate);
            Run("lock order: the end of a flight command does not wait for the output lock", CommandEndNeedsNoOutputLock);
            Run("busy native requests retain elapsed visual steering time", TrackingBusyVisualTime);
            Run("fresh 30 Hz tracking samples reach bounded native requests", TrackingRequestCadence);
            Run("Object orbit bounds sustained centering and delayed transients", ObjectOrbitResponse);
            Run("tracking heading wrap, busy recovery and stale/wrong/invalid attitude", TrackingHeadingFences);
            Run("processing delay pauses steering while fresh inputs preserve tracking intent", TrackingProcessingDelay);
            Run("Area memory, canonical point, paused yaw and explicit recovery fencing", AreaRuntimeRecovery);
            Run("Object memory, paused steering, Stop/manual/stale disarm and guarded return", ObjectRuntimeRecovery);
            Run("persistent wrong coarse prior preserves native Area verification and new commands", PersistentWrongPriorStillCommands);
            Run("frame-consistent estimated ground hint and heading in both viewports", GroundHintAndHeadingFrame);
            Run("Object camera turn shifts only the tracker search", ObjectCameraTurnShift);
            Run("start-stop and repeated stop", StartStop);
            Run("duplicate start", DuplicateStart);
            Run("partial startup failure", PartialStartupFailure);
            Run("stop during startup", () => StopDuringStartup(false));
            Run("dispose during startup", () => StopDuringStartup(true));
            Run("dispose while streaming", DisposeStreaming);
            Run("restart and stale callback", RestartAndStaleFrame);
            Run("concurrent repeated stop", ConcurrentStop);
            Run("startup factory failure", FactoryFailure);
            Run("pending frame replacement and cleanup", PendingFrameCleanup);
            Run("late read result during stop", LateReadDuringStop);
            Run("view reopen and shutdown", ViewReopenAndShutdown);
            Run("handle recreation", HandleRecreation);
            Run("frame display cost 1920x1080", FrameDisplayCost);
            Run("frame pixels reach the surface, reuse one bitmap and clear on stop", FramePixelsReachSurface);
            Run("HUD disposal and plugin exit", HudAndPluginShutdown);
            Run("disposed view and HUD subscriptions", DisposedSubscriptions);
            Run("background plugin cancellation", BackgroundShutdown);
            Run("already cancelled plugin token", AlreadyCancelledShutdown);
            Run("borrowed native frame lifetime", BorrowedFrameLifetime);
            Run("retained video envelopes release pixels after the last owner", RetainedFrameLifetime);
            Run("fresh receipts of frozen pixels expose capture-time observability limit", FreshReceiptsDoNotEstablishFreshCapture);
            Run("dashboard preview reopen and shutdown", DashboardShutdown);
            Run("UDP input pipeline", VideoUdpInput);
            Run("video URL port and property regressions", VideoAddressRegressions);
            Run("UDP URL short forms, hosts and boundaries", UdpVideoAddresses);
            Run("RTSP property containment and full HUD frame", RtspVideoAddresses);
            Run("invalid video URL refuses native startup", InvalidVideoDoesNotStart);
            Run("named receiver profile options reach both owners", VideoProfileOptions);
            Run("empty video profiles start no source", EmptyVideoDoesNotStart);
            Run("video drafts, rename, selection and aircraft isolation", VideoSettingsDrafts);
            Run("active input replacement, cached views and stopped state", ActiveVideoInput);
            Run("pending video restart uses the latest input and Stop retires it", PendingPlaybackRestart);
            Run("active input save ownership, rollback and HUD replacement", ActiveVideoInputSave);
            Run("definition editing preserves active selection", VideoDefinitionSelection);
            Run("video restart: a selection plays after an error on the Dashboard", DashboardSelectionAfterError);
            Run("video restart: the Dashboard shows an error, and a click plays again", DashboardShowsErrorAndClickPlays);
            Run("video restart: a click plays again after a failure of the view", ClickPlaysAfterAViewFailure);
            Run("video restart: the Dashboard shows that the picture stands still", DashboardShowsAFrozenCamera);
            Run("video restart: new receiver settings wait for the old window", NewSettingsWaitForTheOldWindow);
            Run("video restart: new receiver settings wait for a slow close", NewSettingsWaitForASlowClose);
            Run("video restart: new receiver settings are refused while a window stays", NewSettingsAreRefusedWhileAWindowStays);
            Run("video restart: a hidden NOMAD screen follows a selection and a Save", HiddenScreenFollowsVideoInput);
            Run("video restart: a closed pop-out window releases its video", ClosedPopOutReleasesVideo);
            Run("video restart: a closed window shows how its command ended", ClosedWindowShowsTheCommandEnd);
            Run("video restart: the close of a window does not wait for the disk", ClosedWindowDoesNotWaitForTheDisk);
            Run("video restart: a Save in Settings keeps the HUD video on", SettingsSaveKeepsHudVideo);
            Run("vision envelope, detector toggles and inference cancellation", VisionWorkerLifetime);
            Run("detector failure preserves plain video", VisionFailureKeepsVideo);
            Run("model construction hot swap, plain playback and explicit recovery", DetectionModelSwap);
            Run("shared model catalog, editor cancellation and stable files", ModelCatalogAndEditor);
            Run("native built-in model duplication reuses verified worker assets", NativeBuiltinModelDuplication);
            Run("oversized optional model catalog preserves plain video and exact selection", OversizedCatalogKeepsPlainVideo);
            Run("observation retains selection-time model provenance after a swap", ObservationSelectionModelProvenance);
            Run("model-only selection preserves source and generic region ownership", ModelSwitchKeepsRegionAndSource);
            Run("model catalog publication follows a shared path across cameras", ModelCatalogSharedPath);
            Run("a model selection that was not saved shows its cause", ModelSelectionFailure);
            Run("model construction cancellation joins and disposes during shutdown", ModelLoadShutdown);
            Run("detection targeting picks, confirms, re-acquires and auto-chooses boxes", DetectionTargetingRules);
            Run("built-in model classes persist for the built-in choice", BuiltinClassSelection);
            Run("camera delay probe: samples and step targets", CameraDelayProbeRules);
            Run("camera delay probe: known delays", CameraDelayProbeResults);
            Run("camera delay probe: refusals", CameraDelayProbeRefusals);
            Run("camera delay check: another aircraft gets no gimbal command",
                () => CameraDelayCheckStopsFor("aircraft", "the aircraft, its connection or the saved settings changed"));
            Run("camera delay check: another aircraft gets no servo command",
                () => CameraDelayCheckStopsFor("aircraft", "the aircraft, its connection or the saved settings changed", servo: true));
            Run("camera delay check: another gimbal profile stops it",
                () => CameraDelayCheckStopsFor("gimbal profile", "the gimbal profile changed"));
            Run("camera delay check: the joystick wins", () => CameraDelayCheckStopsFor("stick", "manual gimbal input"));
            Run("camera delay check: a mouse command wins", () => CameraDelayCheckStopsFor("mouse", "manual gimbal input"));
            Run("camera delay check: Look Down wins", () => CameraDelayCheckStopsFor("look down", "manual gimbal input"));
            Run("camera delay check: Neutral wins, and the next check is refused",
                () => CameraDelayCheckStopsFor("Neutral", "manual gimbal input"));
            Run("camera delay check: Retract wins, and the next check is refused",
                () => CameraDelayCheckStopsFor("Retract", "manual gimbal input"));
            Run("camera delay check: a mouse command wins on a servo gimbal",
                () => CameraDelayCheckStopsFor("mouse", "manual gimbal input", servo: true));
            Run("camera delay check: gimbal tracking elsewhere stops it",
                () => CameraDelayCheckStopsFor("tracking", "gimbal tracking started"));
            Run("camera delay check: a flight command stops it",
                () => CameraDelayCheckStopsFor("flight", "a NOMAD flight command is active"));
            Run("camera delay check: another page of the NOMAD screen stops it",
                () => CameraDelayCheckStopsFor("page", "the Video page is hidden"));
            Run("camera delay check: a hidden window stops it",
                () => CameraDelayCheckStopsFor("window", "the Video page is hidden"));
            Run("camera delay check: a flight command that ended during the acknowledgement counts",
                () => CameraDelayCheckRemembers("flight", "a NOMAD flight command is active"));
            Run("camera delay check: a page switch and back during the acknowledgement counts",
                () => CameraDelayCheckRemembers("page", "the Video page is hidden"));
            Run("camera delay check: a complete check", () => CompleteCameraDelayCheck(300, 100));
            Run("camera delay check: the picture of an earlier movement does not count", EarlierMovementDoesNotCount);
            Run("camera delay check: a slow movement is not a still picture", SlowMovementIsNotStill);
            Run("camera delay check: a slow gimbal ends each movement before the next one", SlowGimbalEndsEachMovement);
            Run("camera delay check: a start during tracking is complete", CameraDelayCheckStartsDuringTracking);
            Run("camera delay check: telemetry later than the picture", () => CompleteCameraDelayCheck(40, 200));
            Run("camera delay check of a servo gimbal", CameraDelayCheckOfAServoGimbal);
            Run("camera delay in the video profile", CameraDelayInTheProfile);
            Run("camera delay: each open window gets a new value", MeasuredDelayReachesEachWindow);
            Run("camera delay: the operator confirms a value that can be too long", UncertainDelayNeedsTheOperator);
            Run("camera delay: a pose after the picture", PoseAfterThePicture);
            Run("camera delay check needs a gimbal report", CameraDelayCheckNeedsAReport);
            Run("camera delay check: the operator stops it", OperatorStopsTheCameraDelayCheck);
            Run("camera delay check: each stop gives a notice", EachStoppedCheckGivesANotice);
            Run("camera delay check: a short busy link delays the return", ShortBusyLinkDelaysTheReturn);
            Run("camera delay check: Look Down during the return wins", OperatorWinsDuringTheReturn);
            Run("camera delay check: a lost acknowledgement and a stop, nobody knows the angle",
                CameraDelayCheckDoesNotGuessThePose);
            Run("camera delay check: the newest of two windows wins", NewestCameraDelayCheckWins);
            Run("camera delay check: a payload on the gimbal servo wins",
                () => CameraDelayCheckStopsFor("payload", "manual gimbal input", servo: true));
            Run("camera delay check: tracking in another window stops it", TrackingInAnotherWindowStopsTheCheck);
            Run("camera delay check: full screen does not stop it", FullscreenKeepsTheCheck);
            Run("camera delay check and airframe sweep, one after the other", GimbalChecksFollowEachOther);
            Run("airframe sweep: a fault ends learning", SweepFaultEndsLearning);
            Run("airframe sweep: a start during tracking goes on", AirframeSweepStartsDuringTracking);
            Run("airframe sweep: the page closes in a pause", () => SweepStopsInItsPause("page closes"));
            Run("airframe sweep: no new start before the end, and no step after a stop",
                () => SweepStopsInItsPause("Stop learning"));
            Run("airframe sweep: no step after Depth goes off", () => SweepStopsInItsPause("Depth off"));
            Run("airframe sweep: a hidden page is told before the first step", SweepStopsBeforeItsFirstStep);
            Run("airframe sweep: a lost acknowledgement sends the gimbal back", () => SweepStepWithoutAnAnswer(false));
            Run("airframe sweep: a lost acknowledgement and a stop, nobody knows the angle",
                () => SweepStepWithoutAnAnswer(true));
            Run("airframe sweep: a refused step is told", SweepTellsOfARefusedStep);
            Run("airframe sweep: a busy link delays the first step", () => SweepWaitsForTheLink(false));
            Run("airframe sweep: a stop during a busy link sends nothing", () => SweepWaitsForTheLink(true));
            Run("airframe sweep: the gimbal goes back after a busy link", () => SweepStopsOnABusyLink(true));
            Run("airframe sweep: a link that stays busy is told", () => SweepStopsOnABusyLink(false));
            Run("airframe sweep: another aircraft during the start", SweepStartsForOneAircraftOnly);
            Run("camera delay check: only a complete check changes the saved delay", OnlyACompleteCheckChangesTheDelay);
            Run("camera delay check: the page closes during a trial", CameraDelayCheckEndsWithItsPage);
            Run("camera delay check does not start during a flight command", CameraDelayCheckWaitsForTheFlight);
            Run("camera delay check sends the gimbal back after a lost acknowledgement",
                CameraDelayCheckReturnsAfterALostAcknowledgement);
            Run("camera delay check tells of a return that was not sent", CameraDelayCheckTellsOfAnUnsentReturn);
            Run("camera delay check: a fault in the return is told and the check can start again",
                CameraDelayCheckTellsOfAFailedReturn);
            Run("camera delay check: a fault in the check puts the gimbal back", CameraDelayCheckEndsAfterAFault);
            Run("camera delay check: the page closes during the return", CameraDelayCheckSurvivesAClosedPage);
            Run("camera delay check names lost video", CameraDelayCheckNamesLostVideo);
            Run("airframe sweep: a mouse command wins", () => AirframeSweepStopsFor("mouse", "manual gimbal input"));
            Run("airframe sweep: another aircraft gets no gimbal command",
                () => AirframeSweepStopsFor("aircraft", "the aircraft, its connection or the saved settings changed"));
            Run("airframe sweep: Retract wins in a movement", () => AirframeSweepStopsFor("Retract", "manual gimbal input"));
            Run("airframe sweep: arming stops it in a movement", () => AirframeSweepStopsFor("arm", "the aircraft is armed"));
            Run("airframe sweep: an old heartbeat stops it in a movement", () => AirframeSweepStopsFor("silence",
                "NOMAD does not know if the aircraft is disarmed"));
            Run("airframe sweep: arming during a step without an answer ends learning at once", ArmingDuringAStepEndsLearning);
            Run("airframe sweep: a flight command stops it",
                () => AirframeSweepStopsFor("flight", "a NOMAD flight command is active"));
            Run("airframe sweep: another page stops it", () => AirframeSweepStopsFor("page", "the Video page is hidden"));
            Run("airframe sweep: refused when armed, hidden or during a flight command", AirframeSweepIsRefused);
            Run("airframe sweep: another aircraft during the turn ends learning", LearningEndsForAnotherAircraft);
            Run("airframe sweep: arming during the turn ends learning", ArmingDuringTheTurnEndsLearning);
            Run("ground height comes from rangefinder, terrain or HOME", GroundHeightFromTelemetry);
            Run("clicked and automatic detections follow with the gimbal until Stop", DetectionFollowsGimbal);
            Run("follow requests: each end stays an end until the operator asks again", FollowRequestsEnd);
            Run("follow requests: a target that the tracker does not find again", TargetNotFoundAgain);
            Run("detection boxes with a slow detector or a slow tracker", SlowAnalysis);
            Run("follow requests: after a lost identity the operator selects", LostIdentityNeedsTheOperator);
            Run("bounded gimbal tracking angles", BoundedTrackingAngles);
            Run("generic visual worker selection, replacement, loss and retirement", GenericVisualWorker);
            Run("tracker and result failures reach the operator", TrackerFailures);
            Run("the status bar and fly follow name a tracker failure", TrackerFailureInPlayer);
            Run("a depth or detection failure turns off only itself", AnalysisFailures);
            Run("a failed picture ends the stream with its cause", DisplayFailure);
            Run("depth without a media worker gives the reason", DepthWithoutWorker);
            Run("a media worker that dies ends fly follow with its cause", WorkerDeathDuringFlyFollow);
            Run("pending tracker initialization waits for a fresh result without control admission", PendingRegionInitialization);
            Run("tracking samples stay independent of newer plain display frames", TrackingSampleDisplayIndependence);
            Run("selection keeps the target until a valid release", SelectionKeepsTargetUntilRelease);
            Run("tracking box comes from the displayed frame's own region", TrackingBoxMatchesDisplayedFrame);
            Run("overlay labels stay inside the image on a plate", OverlayLabelsStayInsideImage);
            Run("overlay set on sky and forest frames in 16:9 and 4:3 controls", OverlaySetRender);
            Run("overlay paint cost with a full obstacle memory", OverlayPaintCost);
            Run("depth tint only for a depth frame of the shown image; snapshot result stays", DepthTintMatchesShownFrame);
            Run("payload Safe on a busy Mission Planner link", SafeOnBusyMissionPlannerLink);
            Run("gimbal report request waits for the request slot", GimbalReportsWaitForSlot);
            Run("continuous payload sliders send calibrated PWM and preserve Safe", ContinuousPayloadSlider);
            Run("a packet reader gets each ACK while Mission Planner holds the link", AckReachesReaderOnHeldLink);
            Run("payload results stay until a confirmed Safe", OwnPayloadResults);
            Run("payload clicks show no target that was not sent", PayloadClicksShowNoTarget);
            Run("continuous payload sliders move during the servo gimbal stream", SliderDuringServoStream);
            Run("one held input is one payload confirmation", HeldPayloadInputs);
            Run("servo gimbal calibration and video profiles stay isolated", ServoGimbalConfiguration);
            Run("video servo gimbal tracking yields to a shared payload slider", ServoGimbalTracking);
            Run("servo tracking streams fresh native positions without ACK stalls and resets after loss", ServoGimbalStreaming);
            Run("zoom selection, manual override and observation ownership", VisionSelectionAndObservation);
            Run("natural EOF retires selection and calibration validates", VisionEndAndCalibration);
            // Last: it writes 243 MB to the system drive, and no real-time case may follow.
            Run("native worker runs from a short 8.3 path", MediaWorkerShortPath);
            return Summarize();
        }
        catch (Exception ex)
        {
            Console.Error.WriteLine(ex);
            return 1;
        }
        finally
        {
            MediaWorkerHost.Shutdown();
            Wait(MediaWorkerHost.ShutdownCompletion, "final media fixture exit");
            CleanupVideoTestStorage();
            _stalls?.Stop();
            SynchronizationContext.SetSynchronizationContext(previousContext);
            uiContext?.Dispose();
            WindowsFormsSynchronizationContext.AutoInstall = autoInstall;
            output.Flush();
        }
    }

    private static string _videoUserData;
    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
    private static void ConfigureVideoTestStorage()
    {
        // Not on the speakers of this computer. Without a sound device, the failure of a phrase is a notification, and it can
        // come in a later case. The case for the spoken alert turns the voice on without a device.
        AudioAlerts.Enabled = false;
        var directory = Path.Combine(Path.GetTempPath(), "NOMAD-Video-" + Guid.NewGuid().ToString("N"));
        _videoUserData = directory;
        Directory.CreateDirectory(directory);
        MissionPlanner.Utilities.Settings.CustomUserDataDirectory = directory;
        MissionPlanner.Utilities.Settings.AppConfigName = "NOMAD-VideoTests-" + Guid.NewGuid().ToString("N");
        MissionPlanner.Utilities.Settings.FileName = Path.Combine(directory, "host.xml");
    }

    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
    private static void CleanupVideoTestStorage()
    {
        if (_videoUserData != null && Directory.Exists(_videoUserData) &&
            Directory.GetParent(_videoUserData).FullName.TrimEnd(Path.DirectorySeparatorChar) ==
                Path.GetTempPath().TrimEnd(Path.DirectorySeparatorChar) &&
            Path.GetFileName(_videoUserData).StartsWith("NOMAD-Video-") &&
            Guid.TryParseExact(Path.GetFileName(_videoUserData).Substring("NOMAD-Video-".Length), "N", out _))
        { Directory.Delete(_videoUserData, true); }
        string metadata = MissionPlanner.Utilities.Settings.GetDataDirectory().TrimEnd(Path.DirectorySeparatorChar);
        if (Path.GetFileName(metadata).StartsWith("NOMAD-VideoTests-") && Directory.Exists(metadata) &&
            Directory.GetParent(metadata).FullName == Environment.GetFolderPath(Environment.SpecialFolder.CommonApplicationData))
        { Directory.Delete(metadata, true); }
    }

    private static string _filter, _except;
    private static readonly List<string> _exact = new List<string>();
    private static bool _keepGoing, _list, _excepted;
    private static int _passed, _skipped;
    private static readonly List<string> _failed = new List<string>();

    // Default: the first failure skips every later case. --keep-going runs them all; a later failure can be a
    // cascade from state that the first failed case left, so the first one is marked as the primary failure.
    private static void Run(string name, Action test)
    {
        if (name == _except) { _excepted = true; return; }
        if ((_filter != null && name.IndexOf(_filter, StringComparison.OrdinalIgnoreCase) < 0) ||
            (_exact.Count > 0 && !_exact.Contains(name))) { return; }
        if (_list) { Console.WriteLine(name); return; }
        if (_failed.Count > 0 && !_keepGoing) { _skipped++; return; }
        string role = _failed.Count == 0 ? "primary" : "after primary failure";
        _stalls.Begin(name, role);
        var clock = System.Diagnostics.Stopwatch.StartNew();
        try
        {
            test();
            string open = DelayScene.OpenReceiver();
            Check(open == null, "The case ended, but its video receiver is open: " + open);
        }
        catch (Exception error)
        {
            long failedAfter = clock.ElapsedMilliseconds;
            _failed.Add(name);
            Console.Out.Flush();
            Console.Error.WriteLine("FAIL: " + name + " (" + role + ", after " + failedAfter + " ms)");
            Console.Error.WriteLine(error);
            string open = DelayScene.OpenReceiver();
            if (open != null) { Console.Error.WriteLine("  This case left its video receiver open: " + open); }
            Console.Error.Flush();
            // Last: a fault of the witness must not hide the failure.
            Console.Error.WriteLine(_stalls.Report());
            Console.Error.Flush();
            return;
        }
        _passed++;
        Console.WriteLine("PASS: " + name + " (" + clock.ElapsedMilliseconds + " ms)");
    }

    private static int Summarize()
    {
        // A case with a new name must not run in two jobs, or in none.
        if (_except != null && !_excepted)
        { Console.Error.WriteLine("FAIL: no video case has the name of --except: " + _except); return 1; }
        if (_list) { return 0; }
        // The cleanup after the cases can wait for ever too.
        _stalls.Begin("the cleanup after the last case", _failed.Count == 0 ? "primary" : "after primary failure");
        Console.WriteLine(_stalls.Summary());
        if (_except != null) { Console.WriteLine("Not in this run: " + _except); }
        Console.WriteLine("Video cases: passed " + _passed + ", failed " + _failed.Count + ", skipped " + _skipped +
            (_failed.Count == 0 ? "" : "; primary failure: " + _failed[0]));
        for (int index = 1; index < _failed.Count; index++) { Console.WriteLine("  also failed: " + _failed[index]); }
        if (_passed + _failed.Count == 0)
        { Console.Error.WriteLine("FAIL: no video case matched the filter"); return 1; }
        return _failed.Count == 0 ? 0 : 1;
    }

    internal static void Check(bool condition, string message)
    {
        if (!condition)
        {
            throw new InvalidOperationException(message);
        }
    }

    internal static void Wait(ManualResetEventSlim signal, string name)
    {
        Check(signal.Wait(TimeSpan.FromSeconds(10)), "Timed out waiting for " + name);
    }

    private static void Wait(Task task, string name)
    {
        Check(task.Wait(TimeSpan.FromSeconds(10)), "Timed out waiting for " + name);
    }

    private static T WaitUi<T>(Task<T> task, string name)
    {
        WaitUi((Task)task, name);
        return task.GetAwaiter().GetResult();
    }

    private static void WaitUi(Task task, string name)
    {
        WaitUi(() => task.IsCompleted, name);
        task.GetAwaiter().GetResult();
    }

    private static void WaitUi(Func<bool> ready, string name)
    {
        var clock = System.Diagnostics.Stopwatch.StartNew();
        while (!ready() && clock.Elapsed < TimeSpan.FromSeconds(10))
        { Application.DoEvents(); Thread.Sleep(1); }
        Check(ready(), "Timed out waiting for " + name);
    }

    private static int _lastPort = 20000;

    // Each player that plays gets its own address. The stop of a player ends on a worker. A player with the same address
    // that starts before that end joins the open receiver, as Dashboard, Video and HUD do, and its own pipeline stays closed.
    private static string OwnAddress() => "udp://@:" + Interlocked.Increment(ref _lastPort);

    private static void CheckClean(FakeVideoPipeline fake)
    {
        Check(SpinWait.SpinUntil(() => fake.Resources == 0 && fake.Disposals == 1, TimeSpan.FromSeconds(10)),
            "Timed out waiting for asynchronous pipeline cleanup");
        Check(fake.Resources == 0, "Pipeline resources remain: " + fake.Resources);
        Check(fake.Disposals == 1, "Pipeline disposal count: " + fake.Disposals);
    }

    private static void StartStop()
    {
        var fake = new FakeVideoPipeline();
        using (var session = new VideoSession(() => fake))
        {
            Check(session.Start("fake"), "Initial start was rejected");
            Wait(fake.ReadEntered, "streaming");
            session.Stop();
            session.Stop();
            Wait(session.Completion, "repeated stop completion");
            Check(session.State == VideoState.Stopped, "Repeated stop did not remain stopped");
            Check(session.Completion.IsCompleted, "Stop returned with work running");
            CheckClean(fake);
        }
    }

    private static void DuplicateStart()
    {
        var fake = new FakeVideoPipeline();
        fake.ReleaseStart.Reset();
        using (var session = new VideoSession(() => fake))
        {
            session.Start("fake");
            Wait(fake.StartEntered, "startup");
            Check(!session.Start("duplicate"), "Duplicate startup was accepted");
            fake.ReleaseStart.Set();
            Wait(fake.ReadEntered, "streaming");
            Check(!session.Start("duplicate"), "Duplicate streaming start was accepted");
            session.Stop();
            Wait(session.Completion, "duplicate start cleanup");
            Check(fake.Starts == 1, "Duplicate pipelines started: " + fake.Starts);
            CheckClean(fake);
        }
    }

    private static void PartialStartupFailure()
    {
        var fake = new FakeVideoPipeline { FailStartup = true };
        fake.ReleaseStart.Reset();
        using (var session = new VideoSession(() => fake))
        {
            session.Start("fake");
            Wait(fake.StartEntered, "partial startup");
            var source = GetField<CancellationTokenSource>(session, "_cancellation");
            var handle = source.Token.WaitHandle.SafeWaitHandle;
            fake.ReleaseStart.Set();
            Wait(session.Completion, "failed startup cleanup");
            Check(session.State == VideoState.Stopped, "Failed startup retained active state");
            Check(session.Error == "injected partial startup failure", "Startup failure was not reported");
            CheckClean(fake);
            Check(handle.IsClosed, "Failed startup retained its cancellation wait handle");
            Check(GetField<CancellationTokenSource>(session, "_cancellation") == null,
                "Failed startup retained its cancellation source");
            session.Stop();
            CheckClean(fake);
        }
    }

    private static void StopDuringStartup(bool dispose)
    {
        var fake = new FakeVideoPipeline();
        fake.ReleaseStart.Reset();
        using (var session = new VideoSession(() => fake))
        {
            session.Start("fake");
            Wait(fake.StartEntered, "held startup");
            var clock = System.Diagnostics.Stopwatch.StartNew();
            if (dispose) { session.Dispose(); } else { session.Stop(); }
            Check(clock.ElapsedMilliseconds < 100, "Retirement waited for held native startup");
            Wait(fake.Cancelled, "startup cancellation");
            Check(!session.Completion.IsCompleted && fake.Disposals == 0,
                "Held startup was reported complete or disposed before its native owner returned");
            Check(!session.Start("duplicate"), "Start was accepted during shutdown");
            fake.ReleaseStart.Set();
            Wait(session.Completion, "shutdown completion");
            Check(!fake.ReadEntered.IsSet, "Cancelled startup resurrected streaming");
            CheckClean(fake);
            Check(session.State == (dispose ? VideoState.Disposed : VideoState.Stopped), "Incorrect shutdown state");
            if (dispose)
            {
                Check(!session.Start("after dispose"), "Disposed session restarted");
            }
        }
    }

    private static void DisposeStreaming()
    {
        var fake = new FakeVideoPipeline();
        var session = new VideoSession(() => fake);
        session.Start("fake");
        Wait(fake.ReadEntered, "streaming");
        session.Dispose();
        session.Dispose();
        Check(session.State == VideoState.Disposed, "Dispose was not terminal");
        Wait(session.Completion, "streaming disposal completion");
        Check(session.Completion.IsCompleted, "Dispose retained work");
        CheckClean(fake);
    }

    private static void RestartAndStaleFrame()
    {
        var first = new FakeVideoPipeline();
        var second = new FakeVideoPipeline();
        int created = 0;
        using (var session = new VideoSession(() => ++created == 1 ? first : second))
        {
            session.Start("first");
            Wait(first.ReadEntered, "first stream");
            long oldGeneration = session.Generation;
            session.Stop();
            Wait(session.Completion, "first stream retirement");
            Check(session.Start("second"), "Restart was rejected");
            Wait(second.ReadEntered, "second stream");
            var current = new Bitmap(2, 2);
            session.PublishFrame(session.Generation, current);
            var stale = new Bitmap(1, 1);
            session.PublishFrame(oldGeneration, stale);
            using (var displayed = session.TakeFrame())
            {
                Check(ReferenceEquals(displayed.Image, current), "Stale callback replaced the new frame");
            }
            CheckDisposed(stale);
            session.Stop();
            CheckClean(first);
            CheckClean(second);
        }
    }

    private static void CheckDisposed(Bitmap bitmap)
    {
        try
        {
            int width = bitmap.Width;
            throw new InvalidOperationException("Frame was not disposed; width: " + width);
        }
        catch (ArgumentException) { }
    }

    private static void ConcurrentStop()
    {
        var fake = new FakeVideoPipeline();
        using (var session = new VideoSession(() => fake))
        {
            session.Start("fake");
            Wait(fake.ReadEntered, "streaming");
            Wait(Task.WhenAll(Task.Run(() => session.Stop()), Task.Run(() => session.Stop())), "concurrent stops");
            Wait(session.Completion, "concurrent stop completion");
            CheckClean(fake);
            Check(session.State == VideoState.Stopped, "Concurrent stop left stopping state");
        }
    }

    private static void FactoryFailure()
    {
        using (var session = new VideoSession(() => { throw new InvalidOperationException("factory failure"); }))
        {
            session.Start("fake");
            Wait(session.Completion, "factory failure");
            Check(session.State == VideoState.Stopped, "Factory failure left active state");
            Check(session.Error == "factory failure", "Factory failure was not reported");
            session.Stop();
        }
    }

    private static void PendingFrameCleanup()
    {
        var fake = new FakeVideoPipeline();
        using (var session = new VideoSession(() => fake))
        {
            session.Start("fake");
            Wait(fake.ReadEntered, "streaming");
            var first = new Bitmap(1, 1);
            var second = new Bitmap(2, 2);
            session.PublishFrame(session.Generation, first);
            session.PublishFrame(session.Generation, second);
            CheckDisposed(first);
            session.Stop();
            CheckDisposed(second);
            Check(session.TakeFrame() == null, "Stop retained pending frame");
            CheckClean(fake);
        }
    }

    private static void LateReadDuringStop()
    {
        var fake = new FakeVideoPipeline { HoldRead = true, LateFrame = new Bitmap(1, 1) };
        using (var session = new VideoSession(() => fake))
        {
            session.Start("fake");
            Wait(fake.ReadEntered, "held read");
            var clock = System.Diagnostics.Stopwatch.StartNew();
            session.Stop();
            Check(clock.ElapsedMilliseconds < 100, "Stop blocked on a held native read");
            Wait(fake.Cancelled, "read cancellation");
            Check(!session.Completion.IsCompleted && fake.Disposals == 0,
                "Held read was reported complete or disposed before its native owner returned");
            var stale = new Bitmap(1, 1);
            session.PublishFrame(session.Generation - 1, stale);
            CheckDisposed(stale);
            fake.ReleaseRead.Set();
            Wait(session.Completion, "late read drainage");
            CheckDisposed(fake.LateFrame);
            Check(session.TakeFrame() == null, "Late result was retained after stop");
            CheckClean(fake);
        }
    }
}
