# Architecture and contributor guide

NOMAD installs as one C#/.NET Framework 4.8 DLL inside Mission Planner. Its embedded
private x64 media executable runs capture and native vision outside the host process. The reviewed
host is pinned in [target metadata](https://github.com/McGill-Aerial-Design/NOMAD/blob/main/scripts/release/mission-planner-target.json).
Use its actual APIs and the existing owners below when extending the plugin.

```mermaid
flowchart LR
  UI[NOMAD views and HID] --> Controllers[Profile-bound controllers]
  Controllers --> MP[Mission Planner native APIs and selected connection]
  Flight[MP flight UI and missions] --> MP
  MP <-->|direct link| AP[ArduPilot flight and failsafes]
  MP <-->|UDPCl| Router[Optional in-process router]
  Router <-->|configured telemetry links| AP
  RC[Physical RC] --> AP
  Camera[Video input] --> Video[Owned media child: decoder and native vision]
  Video -->|private pixels and results| Session[Parent media coordinator]
  Session --> Controllers
```

Mission Planner owns the connection and MAVLink reader. ArduPilot executes flight
and native failsafes. The router's C# sources compile into the same DLL; the
optional firmware under `firmware/ardupilot/` builds separately and runs onboard.

## Find and reuse the owner

Paths below are under [mission_planner/src](https://github.com/McGill-Aerial-Design/NOMAD/tree/main/mission_planner/src)
unless shown otherwise.

| Area | Existing owner and responsibility |
|---|---|
| Plugin lifecycle | `Plugin/NOMADPlugin.cs` and partials: Init, Loaded, Loop, Exit, menus and shared owners |
| Aircraft configuration | `Config/NOMADProfiles.cs`, `NOMADConfig`, `NOMADStorage`: validated drafts, selected profile, atomic persistence and host data paths |
| Native dispatch | `Control/OutputController.cs` and `.Payload.cs`: connection identity, generations, write eligibility and native host helpers |
| Flight commands | `Control/FlightCommand.cs`: the one active fly follow or fly to here, its setpoints and its stop hold; `TargetFollow` and `PlannedGoToController` compute the velocities |
| Custom controls | `GimbalController`, `PayloadController`, `TerminationController`; `Input/` owns HID sampling and bindings |
| Controls | `Control/ControlMapping*`: team mapping, comparison, confirmed correction and readback; `TransmitterTest` and `Input/GroundInputTest`: preflight test |
| Fence setup | `Geofence/`: polygon validation, native editor drafts and `FenceParameters` read/write/readback |
| Telemetry and alerts | `Telemetry/BatteryHealth.cs`, `AltitudeUnits`, `Notifications/NotificationService` and `AudioAlerts` |
| Video | `Media/VideoSession` owns bounded analysis/display lanes; `MediaWorkerHost` owns the child; `SharedVideoCapture` shares each source; views own presentation |
| Vision | `Vision/IVideoDetector`, `IVisualTracker`, `VisualTrackerFactory`: model and tracker boundaries |
| Links | `Connectivity/MAVLinkConnectionManager` projects the router in `infra/transport/ground_router/` through `IRouterStatusProvider` |
| Views | `Views/`, `Panels/`, `UI/WpfUi`, `WpfTheme`, `NOMADTheme`, `NOMADViewBase`, `UiAsync`, `Guard`; `IUpdatableView` is declared in `Plugin/NOMADMainScreen.cs` |
| Simulation | `Simulation/` owns the optional page/session; `scripts/simulation/` supplies development launchers |

Read the owning symbol, callers and closest tests before changing behavior.
Partial files divide one owner; they are not separate services or new extension points.

## Core boundary

The core set is the plugin logic that has no host, UI or platform dependency.
The core set has 17 files and 2,013 lines, about 7% of the plugin C# source.
These files are in the core set:

- `Control/FollowPreflight.cs`
- `Control/GimbalCommand.cs`
- `Control/PathPlanner.cs`: the path planner and the stop rule.
- `Control/PlannedGoTo.cs`: the NOMAD fly to here law.
- `Control/TargetFollowLaw.cs`: the follow law and the target velocity estimate.
- `Control/TerminationGesture.cs`
- `Input/GimbalInputState.cs`
- `Mapping/DepthObstacleScan.cs`: the depth scan result as plain arrays.
- `Mapping/FramePose.cs`: `GroundCameraEstimate` and `BodyAttitude`.
- `Mapping/GeoCluster.cs`: point groups linked within a distance and near-link warnings.
- `Mapping/GeoMath.cs`: `Wrap`, `Offset` and `Finite`.
- `Mapping/GroundGrid.cs`
- `Mapping/ObstacleMemory.cs`
- `Media/VideoStreamAddress.cs`
- `Notifications/AltitudeCallout.cs`
- `Plugin/MissionPlannerVersion.cs`
- `Telemetry/AltitudeUnits.cs`

A core file must not use Mission Planner, WinForms, WPF, GMap, MAVLink or Newtonsoft types.
A core file must not use `System.Drawing`, OpenCvSharp, ONNX or `DllImport`.
`pixi run test-plugin-core` compiles the core set alone with `System`, `System.Core` and `System.Numerics`.
The gate fails and names each file that breaks the rule.
Add a file to the core set only when this gate passes with the file in its list.

These files are next. Each item names the blocker.

| File | Blocker |
|---|---|
| `Vision/GroundProjection.cs` | Its signatures use `Size`, `PointF` and `VideoInputProfile`. |
| `Vision/DepthObstacles.cs` | `Scan` takes `Size` and `VideoInputProfile`. It uses only the image size, field of view and signs. |
| `Mapping/AirframeMask.cs` | `Cells` and `DepthCells` take `AirframeView`, which uses `Size` and `VideoInputProfile`. |
| `Config/VideoInputProfile.cs`, `Config/ServoGimbalAxis.cs` | Validation throws Newtonsoft `JsonSerializationException`. |
| `Geofence/FenceCoordinates.cs` | Its signatures use GMap `PointLatLng`. |
| `Geofence/FenceParameters.cs`, `Control/TargetFollow.cs` | Use MAVLink types. |
| `Control/PayloadController.cs` | The release confirmation is in `Confirmed`. The class uses `NOMADConfig` and `OutputController`, which use MAVLink. |

The target is a separate library that the plugin and other hosts reference.
Move the core set into that library when the list is stable.

debt: the core set is 17 files and the plugin compiles it; revisit when GroundProjection and DepthObstacles pass
the gate; then move the core set into a .NET Standard 2.0 library that the plugin references.

## Read aircraft telemetry

For display-only state, follow the cards of `NOMADDashboardView`:

```csharp
var mav = MainV2.comPort?.MAV;
var cs = mav?.cs;
if (cs?.connected == true)
{
    // Display cs.mode, cs.armed, cs.gpsstatus, etc.
}
```

Read the selected aircraft each update. A cached `MAVState` can belong to a prior
aircraft, and `cs.connected` does not establish packet freshness. Reuse
`BatteryHealth.Read(mav, index)` for native battery thresholds. `CurrentState.alt`
and `sonarrange` follow MP display units; use `AltitudeUnits.ToMeters` with the
host multiplier. Check the owning field's units before doing calculations.

Commands and motion estimates need stronger evidence. Follow
[VideoMotionHistory](https://github.com/McGill-Aerial-Design/NOMAD/blob/main/mission_planner/src/Media/VideoMotionHistory.cs):

1. Capture the selected target through `OutputController.CaptureTarget(config)`.
2. Read its `Connection.MAV.getPacketLast((uint)messageId)` packet cache.
3. Verify system/component, UTC receipt time, age, finite values and valid ranges.
4. Recheck `target.IsCurrent` before admitting a result or dispatching work.

A cache read returns the last packet, including old data. Define a freshness bound
appropriate to the action; do not turn missing telemetry into a healthy default.
Existing packet subscriptions must be removed by the subscribing owner. Never add
another `BaseStream` reader or a parallel MAVLink connection to obtain telemetry.

## Send commands through Mission Planner

UI and HID call the existing Gimbal/Payload/Fence/Termination controllers.
`OutputController` binds work to the connection, stream, selected system/component
and profile generation. Disconnects, selection/profile changes and read-only or
playback contexts retire unsent work.

When extending a controller, use the captured target and explicit-target host APIs
such as `doCommandAsync`, `setMountControl` and `setParamAsync`, following the
adjacent implementation. Mission Planner owns ACK waits and retries. Preserve
input neutral/confirmation rules, finite/range checks and Safe/Stop behavior.
An already-dispatched helper may finish after Stop or unload; report submitted,
accepted, unknown and independently observed outcomes truthfully.
Each NOMAD request through a helper with ACK uses the shared slot of `OutputController`. Two kinds of command are the
exception: NOMAD writes them directly, also on a busy link, so they hold no slot.

- [Payload commands](safety.md#payload-commands): a report of the servo output or relay confirms them, not an ACK.
- A confirmed [termination](native-termination.md#repeats-and-end): only a heartbeat confirms it. Its first write goes out
  before each other NOMAD command.

The optional router gives MP one loopback UDPCl connection and sends each command
through one selected physical route. It owns deduplication, failover and parameter
transaction pinning. Reuse that owner instead of adding a transport. Normal
arming, modes, missions, setup and landing remain in Mission Planner.

## Profiles, UI and lifetime

`NOMADProfiles` owns draft/copy/import/export and explicit Save activation.
Loading validates the current schema without rewriting files; saving atomically
replaces the collection with a backup. Use `NOMADStorage` for host-resolved paths.
Aircraft labels describe configuration and do not establish live aircraft identity.

NOMAD-owned controls use WPF. `NOMADTheme` has all colors, sizes and spaces, `WpfTheme.xaml` has the control styles, and
`WpfPage`, `StateLine` and `WpfUi` have the shared parts. The Controls page is the example for a new page. `PageHeader`
shows on each page the system that is selected in Mission Planner, and its arm
state. `ArmReader` hears each heartbeat of each link, not only the last one. A heartbeat does not tell which
aircraft sent it, so these rules prefer an old warning to a wrong DISARMED:

- ARMED: an armed heartbeat came in the last 3.5 seconds, or no disarmed one came more than 3 seconds after it.
  After a disarm, ARMED can stay for 5 seconds.
- DISARMED: the autopilot (component 1) on the selected connection is disarmed, and NOMAD saw the disarm, or never heard
  this system armed. NOMAD saw the disarm when armed and disarmed heartbeats came on the same connection without a
  silence of more than 3.5 seconds, and the last one is disarmed for more than 3 seconds after the last armed one. A different connection with the same number of the board counts too, also when the
  selected connection is silent.
- DISARMED and "was armed N s ago, its signal was lost": NOMAD did not see the disarm, for example because the aircraft
  landed without a link. This ends after 30 minutes, or when a different connection shows the same autopilot (the same
  number of its board) disarmed. A connection that was already disarmed while the other one was armed does not count,
  because it has a different aircraft. NOMAD forgets the number of a connection that was silent, because a different
  aircraft can come there. Mission Planner asks for the number one time after it connects.
- "Two aircraft use id 1": armed, disarmed and armed heartbeats came in 1.5 seconds, two times in 3 seconds. One aircraft sends one heartbeat each
  second. The header shows ARMED until 10 seconds pass without this. After this, a disarm on the same connection does not
  prove that both are disarmed, so "was armed" stays for 30 minutes. If two connections give the same number of the board,
  only the first one counts here, because the second one can be late. When one is armed and the other one is disarmed
  for more than 3 seconds, they are two aircraft. After two aircraft with one id, NOMAD uses no number for this id for
  30 minutes, because Mission Planner can keep an old one.

Give each aircraft its own id. With one id for two aircraft, the header can show only DISARMED in these cases:

- Both aircraft are armed on one connection. One of them disarms, and the other one is silent.
- The armed aircraft loses many heartbeats, so its heartbeats do not come between those of the disarmed one.
- The NOMAD router changes from the link of the armed aircraft to the link of the disarmed one.

The header can also show DISARMED for some seconds if the selected connection is more than 3.5 seconds late.

If the autopilot is silent, the header shows that its state is not known, or when it was armed. A simulated aircraft changes
nothing about a real one, and it is gone when it disconnects. The header also names each other system that is armed.
Thin WinForms shells retain Mission Planner's screen, modal owner, foreground and lifecycle APIs.
WPF `ElementHost` controls sit beside the native video viewport; do not nest a WinForms
viewport inside WPF inside Mission Planner. The plugin creates no WPF `Application`
or second message loop, and does not change Mission Planner's DPI mode. Mission Planner's
own menu, HUD and fence map remain native host controls. This UI targets Windows.

Views refreshed by the main screen implement
`IUpdatableView`. Use `UiAsync` to observe event-handler errors and marshal synchronous
updates to an existing UI handle. For a file that the UI thread writes in flight, use `FileQueue`: it writes on the pool,
in order, and a slow disk does not stop the setpoints. `UiAsync` and the `WpfUi.Action` buttons use `Guard`. For a
failure, `Guard` runs the report that the caller gives and then writes the full error to the log. A cause is the exception type, its `HResult`,
its text without digits, and the place in the deepest NOMAD method of the stack. All come from the base exception. If that
has no NOMAD method, the nearest wrapper that has one gives the place.
The log and the notifications show a new cause at once. The log shows the same cause again after 30 s, with a count.
Use `Guard.NotifyClick` for a click: the same cause shows again after 1 s. Use `Guard.Notify` for a timer or an update: the
same cause shows again after 30 s. If a failure stops, the log and the notifications do not show the number of its last
hidden repeats. One failed action has one toast and one row, with the newest text. The notification list
shows alerts before failed actions. The cooldown of the flight alerts is separate.
The cooldown is for a state that stays, for example a low battery. Use `atOnce` for a change that the operator must see
each time. `cs.connected` only says that the port is open, and Mission Planner keeps the last values. So a flight check runs
only while `AircraftMessages` has a new message. `AircraftRecords` feeds these messages, the arm state and the last
batteries with the packets of each aircraft, selected or not. Do not put a value of Mission Planner into them. The table in
[Operations](operations.md#flight-alerts) is the rule for each alert.
Each flight check of `NotificationService` and each card of the Dashboard has its own `Guard`, so one failure does not stop
the others. Code that shows a notification uses `Guard.LogOnly`.
Read packets through `LinkPackets`, not through an event of `MAVLinkInterface`. These events have no lock, so two
subscriptions at the same moment can lose one handler. `LinkPackets.Watch` adds the handler of NOMAD in one atomic step and
adds it again if Mission Planner lost it. The check of the aircraft calls it each second for each link.
Never use `SubscribeToPacketType` of Mission Planner. On .NET Framework, it gives the same id to each subscriber of one
message of one aircraft. When one of them ends its subscription, Mission Planner removes the oldest one. The heartbeats
then do not come to a different part of NOMAD, and there is no error.
`LinkNotices` tells the operator if a link loses the aircraft. After each router tick, it uses the links that
[have the aircraft](https://github.com/McGill-Aerial-Design/NOMAD/blob/main/infra/transport/ground_router/README.md#when-a-link-has-the-aircraft).
A frame of a ground station, a companion computer or a gimbal is not proof of an
aircraft, and the link that the router selects is not proof. Each new loss opens the toast. The row of a link has the rank
of a flight alert. `LinkNotices` compares the IDs of the links, because two links can have the same name. Its texts use
`MAVLinkConnectionManager.LinkName`.
A toast grows with its text, up to 11 lines, with 5 at most for the title. Put the most important words first.
A path can have the name of the user. The notifications of `Guard` and the log show `%USERPROFILE%` for the user folder,
and `~` for a home folder of Linux. In a notification, a path in quotation marks keeps only its last name.
A cancellation that arrives at `Guard` is a failure, because a timeout can arrive as a cancellation. If the owner cancels
its own work, the owner catches the cancellation with a `when` on its own token.
Unsubscribe events and dispose timers, frames,
capture leases and cancellation sources with their owner. Fence cached callbacks
by the plugin session; hiding a view does not retire a shared owner.

Video capture, ONNX/OpenCV/DirectML and model validation execute in one private media
child. It has no Mission Planner/MAVLink assembly reference or aircraft connection.
The parent keeps telemetry history, ground-hint policy and validated native commands.
Private current-user pipes carry bounded messages; fixed-capacity memory mappings
carry pixels. The parent copies into owned, bounded reusable pixel storage before UI
publication. Frame IDs/request epochs and parent source/model/selection revisions
fence late results. Selected frames and exports retain immutable pixel leases.

Capture, detection and tracking have independent lanes, each with latest-only pending
work. Blocking capture/display loops and the media-process exit wait use dedicated
workers, leaving the thread pool available for supervision and cancellation.
A four-frame/100 ms alignment window emits matching detection overlays or plain video;
late overlays never rewind displayed frames. Tracking consumes its own timestamped
samples and retains the 500 ms source-age limit independently of display cadence.
The selected outline uses the latest fresh verified tracking sample from the same
source and image size. Unverified, stale or retired selections clear the outline; exported
frame results remain matched to their source frame.
Each source has one native receiver across its camera, UDP or RTSP viewers.
Native custom output helpers execute off UI, outside the short controller state lock,
with one shared reservation held until actual native completion.
Lock order: the output lock comes before the tracking lock of a player, so code in the tracking lock, and the end of a
flight command, never takes the output lock.

Stop invalidates presentation and steering immediately. `VideoSession.Completion`
observes asynchronous native cleanup; no UI caller joins a worker. The owned media
job is terminated after hung work/cleanup, and a failed shared worker retries once
into plain video. No target, model enable or tracking authority returns automatically.
A second failure requires explicit Start/Retry. Ordinary invalid models disable only
that feature. Already-admitted MP helpers may finish after retirement; no new neutral,
hold or termination command is invented. Native MP transport and OS/driver failures
remain outside the media fault boundary.

Default Object tracking uses CPU sparse optical flow for motion proposals, followed by
foreground geometry and retained-appearance verification; explicit GPU Object tracking uses EfficientTAM
through DirectML. A small fixed-template ViTTrack CPU model handles tight or poorly separated
selections after three-frame confirmation and proposes boxes for separated ones, which the same
appearance verification must accept; it shares the existing ONNX Runtime CPU provider.
Area retains its fixed-point tracker. GPU runs sharing model sessions
are serialized in the child. Calibrations and acceptance obligations remain
unchanged; process isolation does not qualify real-scene or physical tracking.

Fence staging modifies a native editor draft; native Write/Read transfers it.
Parameter changes separately require fresh disarmed state and readback. The optional
simulator starts only on request and owns its processes and private native handshake.
Plugin Exit retires inputs/callbacks and disposes shared resources. See
[safety](safety.md) and [development checks](development.md) before changing these contracts.
