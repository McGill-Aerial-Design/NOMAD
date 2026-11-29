# Video and tracking

Video, detection and tracking run locally in a private child owned by the Mission Planner plugin. Tracking moves
the gimbal. Only explicit [fly follow](#fly-follow) moves the aircraft; payload operation stays a separate action.

## Video inputs

In **Settings -> Video**, add a named **Network stream** or **Camera / capture card**
input and Save. Editing a definition does not switch playback. Choose the active
input in Dashboard or Video; that selection is saved for the aircraft and updates
HUD and both views. A stopped player stays stopped. Removing the final input leaves
video unconfigured. Profiles use `VideoInputs` and `SelectedVideoInputName`.

For local capture, click **Refresh** and choose the Windows device. Refresh reads
metadata without opening cameras. The saved device path is exact; a missing device
is not replaced by another. Refresh after reconnecting or changing USB ports.
Mission Planner's `ksvideosrc` negotiates raw/MJPEG modes up to 1920x1080 at 30 FPS;
DirectShow-only virtual cameras are unsupported. Startup may briefly probe other
capture drivers. Busy/missing/unsupported devices report an error.

HUD, Dashboard and Video share one stream per local device, with independent
playback/selection state. The camera stays active while any player uses it.
Local capture always uses a one-frame latest-image queue.
After 500 ms without a fresh received frame, the video view labels the retained image
as stale and the HUD clears its owned image. Fresh frames restore playback without
a restart. This receipt check cannot detect a camera that keeps sending frozen pixels.

![Video controls and active input selector](images/video-page.png)

The preview fills the page. Payload controls are a resizable right sidebar that **Hide** collapses.
Without payloads, the sidebar starts collapsed; the **Payloads** tab opens it.

The toolbar is one row of in-flight actions. It wraps only in a narrow window:

| Control | Action |
|---|---|
| Play / Stop icon, input list | Start or stop the selected video input |
| **Detect**, **Auto follow**, **Start tracking**, ✕ | Find, follow, track or clear a target |
| **Depth**, **Fly follow** | Obstacle depth and aircraft follow (see below) |
| Globe icon | Open the 3D map |
| Full screen icon | Full screen; Escape returns |
| **⋯** (More) | Tracking mode, detection model, **Models & classes**, depth overlay, standoff, **Measure delay**, **Snapshot**, **Save observation**, **History** |

**More** opens a sheet over the video. The video does not move. Click outside the sheet to close it.
Choose an input, press Play, and click or drag on the video to select a target. **Start tracking**
moves the gimbal after calibration and fresh aircraft telemetry are available.

The status bar has one line for playback and one line for tracking. It shows short states, errors and
follow warnings only. Hover over a line to see the full text and the estimate details.
Live depth and follow values are on the buttons: hover over **Depth** or **Fly follow** to read them.
**Depth** shows in the warning colour while it has no obstacle scan.
The playback, tracking and status controls remain available in full screen.

Network inputs accept RTSP codecs supported by the installed GStreamer decoder,
or RTP/H.264 UDP such as `udp://@:5600`. RTSP offers TCP/UDP and a 0-5000 ms
jitter buffer. Its settings do not affect UDP/local capture. The decoded queue
holds 1-120 frames; **Drop old frames** bounds old queue/jitter data. Display and
appsink still retain the latest frame, so playback is not lossless recording.
Configure bitrate, resolution and encoding at the source. NOMAD accepts the endpoint;
camera-server administration and network setup remain external.
For EDGE T3 receivers that reset the connection during RTSP negotiation, select UDP
and enable **Skip RTSP OPTIONS and keep-alives**. Leave it off for servers that
require RTSP keep-alives. Existing inputs default to off.
URLs may contain credentials: review exports before sharing.

## Vision and gimbal tracking

### Per-input gimbal outputs

In **Settings → Video → Gimbal outputs → Configure**, leave servo outputs off to
use Mission Planner's native mount, or enable one to three of **Pitch**, **Yaw** and
**Roll**. Each enabled axis has a distinct flight-controller output (1–16), minimum
and maximum PWM, minimum and maximum angle in degrees, and reversal. PWM must stay
within 500–2500 µs; increasing angle limits must fit ±180° and contain the calibrated
zero target. Existing inputs keep native mount control.

Configure the flight-controller outputs to accept servo commands in Mission Planner
before use; NOMAD does not reassign servo functions. ArduPilot's
[servo-command requirements](https://ardupilot.org/copter/docs/common-mavlink-mission-command-messages-mav_cmd.html#mav-cmd-do-set-servo)
still apply. Targets use the selected MP connection. Manual commands and the first
tracking pose use native ACK/retry handling. Once those axes are acknowledged,
active tracking streams fresh absolute PWM positions through MP without waiting
for each update's ACK. A new tracking owner, connection, camera or calibration
requires acknowledgement again. Streamed updates do not confirm acceptance;
acknowledgements do not establish physical position.

These calibrations support normal position servos: PWM selects an angle.
Continuous-rotation servos need a neutral/speed calibration and are not supported
by this position mapping. Servo tracking uses image-error PID feedback, a filtered
derivative, limited acceleration and anti-windup to move the requested position.
The servo's own controller still drives its motor. The camera delay estimate and
receiver buffering reduce feedback gain for delayed imagery. Measure the camera delay
on the Video page; wrong delay or angle calibration can still cause poor tracking.
The tracking rate setting limits requested angle change, not measured shaft speed.
Stop, loss of verified imagery and manual input clear the controller state;
busy requests do not advance it. No old position sequence is queued for later replay.

The existing joystick screen-axis mapping selects which axes the pad moves.
Automatic region tracking steers the configured pitch/yaw axes and requires level
roll. Tracking travel limits must fit the servo calibration. After changing a mapping,
confirm the calibration again before automatic tracking. Changing inputs retires
gimbal requests and requires a centered physical-stick sample before motion resumes.

A direct payload output may share a gimbal channel when its PWM calibration fits
the gimbal's limits. Manual slider/actions on that channel disarm automatic tracking;
tracking requires explicit Start again. Native timed-repeat payloads cannot share a
gimbal output. Commands already dispatched through MP may still finish after input
retirement; no remaining axes are sent from a retired gimbal request.

Choose **Object** or **Area**, then click or drag a selection. **Detect** can propose
recognized objects but is optional. Once visually verified, select **Start tracking**
to center the target with the gimbal. Detection/selection alone sends no commands.

With **Detect** on in Object mode, clicking a green detection box follows it: the box seeds the
visual tracker, and tracking starts once that tracker verifies the region and the usual
calibration and telemetry checks pass. When the detector agrees with the tracked region, the
yellow tracker box gains green corners and the class caption. If a followed target is lost,
the same class within one and a half box sizes of its last position is re-selected for up to
3 s. **Auto follow** picks the most confident detection near the image center, re-finds it
after brief loss and moves to the next one when it is gone. Stop, Clear, manual gimbal input,
a mode change, Stop video or an aircraft change turns Auto follow off.
The same controls work full screen. **Stop tracking** revokes future requests;
an already-dispatched host helper may finish.

| Mode | Target and limits |
|---|---|
| Standard Object (CPU, default) | Separates foreground inside a tight selection and aims at the current whole-object bounds centre. Rotation, small targets, occlusion and lookalikes can require reselection. |
| GPU Object | Explicit per-input EfficientTAM tracker on an NVIDIA DirectX 12 adapter through DirectML. A model/adapter/runtime failure is reported without switching tracker. |
| Area | Follows the original fixed point on an approximately planar surface, retaining its original reference and one verified working view. Use distinctive texture. |

### Object tracking

Select tightly around the whole object with visible edges. Drag padding is not
part of the measured object. The aim can lie between legs or inside a hole;
foreground evidence establishes identity separately from the aiming pixel.
The CPU tracker retains original appearance and one verified working view.
For a separated, non-thin object the embedded ViTTrack model proposes each box near
the motion prediction; optical flow seeded with that displacement aligns the retained
outline, which must pass the continuity and masked identity checks before steering.
A confident, uncontested proposal skips segmentation; every fourth frame, or after a
rejected proposal, segmentation refreshes the outline and the views it learns from.
Otherwise sparse forward/backward optical flow proposes local motion. A bounded foreground
pass runs first; a failed appearance/continuity check retries full segmentation.
Both paths must pass the same identity checks before steering. Continuity is measured
from the motion prediction, so an object faster than its own size per frame stays local.
Unchanged appearances do not rebuild the working reference.
Small targets with a tight outline, weak foreground separation or an escaping foreground
component can use the embedded ViTTrack model on the CPU. Its original template stays
fixed; rejected frames cannot train it or move accepted search bounds. Three matched
updates are required before it takes over. If it rejects the initial frames,
a usable foreground tracker is retained. Two plausible competing model peaks retire
an established selection when recent appearance independently confirms the original
object is present; a later quorum cannot resolve that identity ambiguity. Competing
peaks without that appearance witness pause tracking.
Recovery also requires agreement with the last verified appearance and three
consistent matches. Five seconds without a verified match retires this template
selection. Its search follows accepted bounds plus the last measured velocity, coasting
for up to ten missed frames; provisional matches never move the accepted bounds.
Predicted masks are not learned. Small selections can use a larger processing
image, which costs CPU but cannot recover detail absent from the camera.

Recovery needs three consistent matches. The CPU tracker can search globally
using retained appearance/features, but uniform colour alone is insufficient.
Its short local recovery window can still accept an indistinguishable nearby decoy;
this case is unqualified. Overlapping lookalikes can also produce merged model bounds.
A completely unseen side or full occlusion may need reselection.

**Settings -> Video -> Object tracker** selects GPU Object tracking for that input;
restart the video view for the setting to take effect. The tested model/runtime and
licenses are embedded, hash-verified and extracted to the plugin's vision cache.
A model load is shared by later selections in the same MP session. Only admitted
frames update model memory. Rejected frames and stale gaps send no gimbal requests;
recovery requires three admitted frames. After 15 consecutive unadmitted frames,
reselection is required. The bounds reflect visible segmentation; compressed-away
details are absent. Model memory cannot reliably distinguish identical objects.

### Area tracking and memory

Use Area for a fixed point on grass, pavement or a wall. Include distinctive
local texture and surrounding features. The original point remains fixed as
perspective changes; verified working-view updates cannot relocate it.
Checked local flow uses a smaller feature budget, with competing-placement checks
on every frame. Failed local flow and recovery retain the full feature budget.
Checked flow from the original operator reference also supports the initial
three-match confirmation when stronger corners elsewhere dominate the global budget.
Receipt gaps and loss retire that local continuity; three distinctive feature matches
are required before flow can authorize tracking again.
Working views reuse descriptors from the current frame near measured plane inliers.
If that sparse set cannot support a new view, the tracker detects reference features
near the measured inliers before learning it.

| State | Behavior |
|---|---|
| Verified | An explicitly active session may steer within calibration limits |
| Searching / Outside | Retains the reference; sends no new steering requests |
| Ambiguous | Rejects competing/repetitive matches; retains the reference |

After visual uncertainty, three unique matches are required to resume an active
intent. **Stop tracking**, manual input or stale imagery requires explicit
**Start tracking** again after verification; visual recovery alone never rearms it.
**Clear**, source/aircraft/profile changes discard the reference. Another view taking
tracking ownership disarms the previous owner. These activation interlocks apply to Object too.
Repetitive tiles, featureless surfaces, moving vegetation, parallax and large view
changes can remain Searching. A retained reference does not establish current position.

### Camera and mount calibration

Configure each camera before enabling tracking:

- Use fixed zoom, rectilinear projection and square pixels; enter horizontal FOV.
- Enter actual pitch/yaw travel, correction directions and requested-angle rate
  (1-60 degrees/s). Yaw supports -180/+180 degrees; new inputs start at -90/+90.
- Enable **Drop old frames** with a one-frame decode queue. Start from a manual
  target within the travel range. Confirm calibration only after hardware checks.

Changing source type/device clears calibration confirmation. Mount control uses
the selected MP connection and configured ArduPilot mount backend. Tracking requests
pitch/yaw with roll zero; fresh aircraft attitude/rates compensate body yaw inside
the same travel/rate bounds. Requested/reported target angles may be estimates,
not measured orientation. Check axes and actual motion on the installed mount.
Decoder receipt age does not measure exposure delay or detect every upstream freeze.
Fresh tracking samples can drive roughly 30 Hz gimbal requests when processing and
native command completion keep up. Busy requests drop that sample; no command backlog
is replayed. Recovery and difficult segmentation can take longer than one video frame.
Delayed analysis pauses steering while fresh video, aircraft telemetry and control
ownership preserve the tracking intent. A fresh verified result can resume it.
Video/UI input gaps and telemetry or ownership loss still require an explicit restart.

### GPS and altitude search prediction

**Ground prediction** is optional and off by default. The ground height below the
aircraft comes from flight controller telemetry: a downward rangefinder when the
aircraft is within 30° of level, otherwise terrain data, otherwise HOME elevation.
Leave it off for walls or steep terrain.
Fresh GPS/altitude, consistent HOME and a mount-target estimate reproject a verified
point into a coarse search region. The amber diamond is a hint and never authorizes
unseen-target steering. A contradictory unique visual match disables the prior.

**Camera delay** is measured, not typed. Point the camera at a still scene, play live
video and choose **⋯ → Measure delay**. NOMAD tilts the gimbal 10° four times, times
the first changed frame after each command, saves the median less receiver buffering
(0-2000 ms) to this camera and restores the gimbal angle. Settings shows the saved
value. The hint requires bracketing telemetry history. Stale/missing data, changed
HOME/binding, shallow rays and unsupported ranges disable the hint. Visual tracking
remains independent. No measured target coordinate is produced.

### Aircraft heading marker

The blue line around the crosshair shows aircraft heading relative to the camera:
top aligned, sides left/right, bottom behind. It uses attitude, not GPS course.
Hover over status for the source and estimate classification. Stale/unknown
aircraft or camera data removes it.

![Aircraft heading marker](images/video-heading.png)

### Save observations

**⋯ → Save observation** writes PNG + JSON to `NOMAD/observations` under the host plugin
data directory. It pairs pixels with detections, input/model/frame provenance,
tracking state/aim and separately labeled aircraft GPS and submitted mount requests.
Detector-assisted selection retains the original model label through model changes.
URLs are omitted. Aircraft position, search hints and submitted targets are not
measured object position or physical mount feedback.

### Replace the detection model

The bundled YOLOX Nano detector uses CPU inference and its 80 COCO classes, with
vehicles selected by default. Open **⋯ → Models & classes** on Video or **Manage**
beside Detection model in Settings. Select the built-in model and **Choose classes**
to search and tick the classes and minimum confidence it reports; **Defaults** restores
vehicles. Its weights, labels and input size stay fixed, and the choice is shared by every
camera using the built-in model. For custom models:

1. Add trusted ONNX weights or Duplicate a definition, then name it.
2. Keep labels in model-output order; Import labels reads an ordered text file.
   Select classes to detect.
3. Set the minimum confidence; input size and NMS overlap are under Advanced. **Test model** validates loading/tensors.
4. Save, then select the model on Video. Cancel leaves the draft unsaved.

Definitions live in `NOMAD/models`, shared across aircraft/cameras. They reference
weights in place; removing a definition does not delete weights. See the
[JSON example](https://github.com/McGill-Aerial-Design/NOMAD/blob/main/mission_planner/examples/vision-yolox.json).
Imported relative weight paths resolve beside the JSON. A damaged/missing model
leaves plain video available without silently substituting another model.

Model changes clear old boxes immediately; only the latest load may publish.
Loading and inference use independent latest-frame lanes. Live video continues while
analysis is pending; overlays appear only on their matching pixels. Overlay alignment
adds at most 100 ms of deliberate preview delay, and slow work falls back to plain
frames. Plain HUD video bypasses alignment. Tracking uses independently delivered
results with the original receipt age; receiving an old result never makes it fresh.
After failure, select a valid model and press Detect to retry.
Supported exports are raw YOLOX grid ONNX, static float NCHW BGR 0-255,
top-left letterboxing/padding 114 and strides 8/16/32. Hash/tensor checks remain
required. Other architectures need an `IVideoDetector` adapter.

## Obstacle depth and fly follow

Fly follow moves the aircraft. It keeps a horizontal standoff from the gimbal-tracked ground target.
Obstacle depth estimates obstacle distances from the same camera. It uses a built-in model.
**Depth** and **Fly follow** are on the Video toolbar. Neither starts automatically.

### Depth model

The plugin includes Depth Anything V2 Small (fp16 ONNX, Apache-2.0, 50 MB). No download is necessary.
The media child extracts the model to the plugin data folder and loads it only if its SHA-256 matches.
With an NVIDIA GPU, the model runs through DirectML. Other computers use the CPU.
On an RTX 3060 Laptop GPU, fp16 takes 13 ms per frame (24 ms with preprocessing) at 1280x720.
The same laptop's CPU takes about 0.4 s per frame. NOMAD estimates depth at most 5 times per second.

### How depth becomes obstacle distance

Depth Anything V2 gives relative depth only, with no unit. NOMAD converts it to metres with the ground plane.
It uses the camera pose, the aircraft altitude and the flat-ground height from ground prediction.
It fits the relative depth to that plane, then reports cells that are clearly nearer than the ground.
Only points from 3 m below to 10 m above the aircraft, and 1 m to 40 m away horizontally, count.
Ground-level objects, such as the tracked target, are below the aircraft and do not count.

NOMAD sends the result as `OBSTACLE_DISTANCE` in 5° body-frame sectors through the selected MP connection.
The **Depth** tooltip shows the nearest obstacle and its bearing from the nose.
The scale fit needs fresh aircraft position, HOME, attitude, a gimbal pose and visible level ground.
Without these, NOMAD sends only remembered obstacles and marks the other sectors unknown.

Limits:

- The camera sees only its field of view. Sectors it does not see report no obstacle.
- When the gimbal points down at a target, few obstacles at flight altitude are visible.
- Video delay makes every distance late. ArduPilot discards proximity data after 0.5 s.
- Sloped ground, water, glass, thin wires and sky reflections give wrong distances.
- Tests check the scale fit on synthetic depth only. The distance error on real camera frames is not measured.
- This is advisory sensing. It does not make obstacle avoidance safe.

### Airframe mask

The camera can see the propellers and legs of its own aircraft. Depth then reports them as near obstacles.
This occurs most in forward flight, because the nose goes down and the horizon-locked gimbal stays level.
Mark the airframe once for each camera profile:

1. Connect the aircraft and play live video. The gimbal must report its angle, or NOMAD must command it.
2. Click **More** → **Mark airframe**.
3. Left-drag over the propellers and legs to add them. Right-drag to erase.
4. Tilt the gimbal up until the propellers show, then paint again. A level camera can show none of the airframe.
   Repeat at each angle that shows the airframe.
5. Click **Save mask**. Click **Clear all** to remove the mask, or **Cancel** to keep the old mask.

NOMAD keeps the mask as directions fixed to the aircraft body, so it holds at every aircraft attitude.
The lens is not on the gimbal's yaw axis, so the same propeller is in a different direction at each gimbal yaw.
NOMAD therefore keeps one mask for each 45° sector of gimbal yaw, from the front to the back.
A stroke goes into the current sector, and also into the next sector when the gimbal is within 5° of the edge.
A sector that you did not paint has no mask. Each stroke covers 5° around the pointer, which also covers pose delays.

#### Learn the airframe in flight

NOMAD can find the airframe itself. The camera sees the airframe near and in the same body direction at all times.
A real obstacle changes direction when the aircraft turns, and changes range when the aircraft flies.

1. Turn on **Depth**. Fly to 5 m or more above open ground, 15 m or more from obstacles.
2. In the 3D map, click **Clear**. This removes old airframe hits that ArduPilot would still avoid.
3. Click **More** → **Mark airframe** → **Learn in flight**.
   NOMAD stops tracking, sets the gimbal tilt to level and sweeps its yaw across its travel, one sector at a time.
   A level camera sees the ground, which depth needs. In forward flight, the nose goes down and the airframe shows.
4. Arm, climb to 5 m or more and select GUIDED in Mission Planner. Click **Fly 5 m square**, then **OK**.
   NOMAD flies a 5 m square around the current position at 1 m/s, with the nose along each leg.
   At each corner, the aircraft stops and turns at 20°/s. You can also fly 5 m legs in 3 or more headings yourself.
   Each direction needs 20 views from 3 or more headings, over 4 m or more of flight.
   The marking bar shows, for each gimbal sector, the airframe directions found and the directions decided.
   Plan on a few minutes of flight. The time depends on the depth frame rate.
5. Click **Stop learning** (or **Save mask**, which also only stops learning). The result shows in magenta.
6. Look at the result at several gimbal angles. Right-drag to erase wrong cells, or paint missing cells.
7. Click **Save mask**. NOMAD never saves a learned mask without this step.

While NOMAD learns, depth avoidance and the 3D map pause, because the airframe is not masked yet.
NOMAD sends ArduPilot only remembered obstacles, and the other sectors as unknown. Fly with care.
Manual gimbal input stops the sweep, and learning continues. Otherwise the gimbal goes back to its angle at the end.
The sweep also stops when the video or **Depth** stops, and after 10 minutes.
The square stops when you click **Stop square** or **Stop learning**, and after 10 minutes. Then NOMAD sends one hold.
The square also stops if the mode changes, the aircraft disarms, its position is 3 s old or it goes 5 m from the start.
If NOMAD stops sending, the ArduPilot guided timeout stops the aircraft. The square has no depth avoidance.
Only level tilt is learned. To cover other tilts, paint them by hand; painted and learned cells add up.
Depth must scale each frame from level ground, so learning needs ground in view. Learning on the bench gives no data.
The learning limits come from synthetic tests only. They are not set from real propeller video yet.

Depth ignores masked cells: they are not ground, not obstacles and not 3D map points. NOMAD is blind there.
The **Depth** overlay shows masked cells in magenta, and the **Depth** tooltip shows how many cells it ignores.
Each real airframe and camera mount needs its own mask. A mask from the simulator does not apply.
After you add a mask, click **Clear** in the 3D map to remove obstacles that the airframe caused before.

### ArduPilot setup for obstacle data

Set these parameters in Mission Planner. Reboot after `PRX1_TYPE`.

| Parameter | Value | Purpose |
|---|---|---|
| `PRX1_TYPE` | 2 | Proximity from MAVLink |
| `AVOID_ENABLE` | 7 | Includes bit 1, proximity |
| `AVOID_BEHAVE` | 1 | Stop, not slide |
| `AVOID_MARGIN` | 5 m or more | Room for video delay |
| `AVOID_ACCEL_MAX` | 1.5 m/s² | Earlier, gentler braking |

With `PRX1_TYPE` = 2, ArduCopter does not arm until it gets proximity data (`PreArm: PRX1: No Data`).
Turn on **Depth** before you arm. On the ground, depth cannot scale, so NOMAD sends remembered obstacles
and marks the other sectors unknown. Unknown is not clear: ArduPilot does not use those sectors.

NOMAD sends the obstacle data in every flight mode while **Depth** is on. NOMAD does not write the parameters.
While NOMAD scans, the **Depth** tooltip shows a missing parameter, or that ArduPilot avoidance uses the data.
NOMAD sends the data only while the video runs with **Depth** on.

ArduCopter applies this simple avoidance in LOITER (pilot sticks) and to GUIDED velocity setpoints.
It does not apply it in FOLLOW mode. GUIDED position targets ("Fly to here") need `OA_TYPE` = 1 and
`GUID_OPTIONS` bit 6 (64) to go around obstacles (see the table below).
In Mission Planner's bundled ArduCopter 4.8.0 SITL with these values:

- GUIDED: a 3 m/s setpoint stopped 2.8 m short of a 25 m obstacle.
- LOITER: with the pitch stick held forward, the copter stopped 3.7 m short of the same obstacle.
- With clear sectors, both flights went past it.
- GUIDED position target 50 m north ("Fly to here"), with a pole at 25 m: with `OA_TYPE` = 1 and
  `GUID_OPTIONS` = 64, the copter passed the pole 7.2 m away and reached the target. With `OA_TYPE` = 0,
  it flew 0.3 m from the pole.
- Other firmware versions are not checked.

Avoidance acts only on obstacles that the camera saw, live or in the 3D map. The space behind and beside the
aircraft is unknown, so a sideways or backward stick has no protection. A camera that points down sees few
obstacles ahead.

The same SITL compared other ArduPilot-owned ways to follow a target moving at 5 m/s with a pole in the path:

| ArduPilot path | Motion | Pole |
|---|---|---|
| GUIDED velocity setpoints (NOMAD fly follow) | Smooth | Stops before it |
| FOLLOW mode (`FOLL_*`), target sent as `GLOBAL_POSITION_INT` | Smooth, 5 m/s | Flies through it |
| GUIDED position targets | Smooth, 5 m/s | Flies through it |
| GUIDED position targets with `GUID_OPTIONS` 64 and `OA_TYPE` 1 (BendyRuler) | 0.06 m/s; each new target restarts the path | Goes around it |

### 3D map

While **Depth** is on, NOMAD adds each obstacle scan to a 3D map of 1 m cells.
The map uses east, north and up metres from HOME. Poses come from the autopilot and the gimbal; there is no visual SLAM.

- A depth point within 30 m marks its cell as an obstacle. One hit is sufficient.
- The ray to each point marks cells as free for 70% of its length. A depth that reads too long cannot erase an obstacle.
- Obstacles that are not seen again for 2 minutes expire. This removes false hits and animals that moved away.
- Scans taken while the view turns faster than 30°/s are not used. A pose error moves far points.
- A new HOME, autopilot reboot or connection starts a new map. The map holds 400,000 cells at most.

NOMAD sends remembered obstacles to ArduPilot with the live scan, in all 72 sectors.
ArduPilot marks proximity unhealthy when no data comes for 0.5 s, and one depth frame can take longer.
Between depth frames, NOMAD sends the remembered obstacles again every 0.2 s at the current pose.
It stops when the depth model gives no frame for 2 s, so ArduPilot then sees the data stop.
ArduPilot then brakes for an obstacle that the camera saw before, also when it is out of view.

Click the globe icon to open the 3D map. The aircraft, its trail (a faint line) and its camera view move live.

| View | Shows |
|---|---|
| **Orbit** | The scene around the aircraft. Drag to turn and use the wheel to zoom. |
| **Camera view** | The map from the gimbal camera pose, with the camera field of view |

- **Obstacles**: the cells that ArduPilot gets. Colours show height above HOME.
- **Ground**: the video laid on the ground at 0.1 m per texel, on ground heights that NOMAD measures in flight.
  - NOMAD compares the current frame with an earlier frame taken about 15 m away. For each 4 m patch, the
    height where the two frames agree best is the ground height. This parallax needs no outside elevation data.
  - Patches with too little texture, or seen at less than 4° of parallax, give no height.
  - A ground point without a measured height takes the nearest measured heights, or the ground height that the
    aircraft reports.
  - Each texel keeps the sharpest view. A newer view replaces an older one after about 30 s.
  - The tracked target moves, so its box is not painted.
- **Objects**: coloured points of what stands above the measured ground, from a 96 x 72 depth grid.
  - A point is an object when it is more than 0.5 m plus 2% of its range above the ground.
  - The points merge in 0.3 m cells. A nearer view counts for more than a far view.
  - NOMAD drops cells on depth edges, because their depth mixes near and far surfaces.
  - The tracked target's box does not make objects.
  - When the camera sees through a point three times in a row, NOMAD removes the point.
  - With objects on, obstacle cells below 1.5 m are hidden and the rest are drawn small.
- **Save obstacles** and **Save objects** write PLY point clouds. **Clear** forgets the map, the ground, the
  objects and the trail.

The ground and the objects scale depth on the measured ground heights, not on level ground. The obstacle scan
for ArduPilot still uses level ground. NOMAD builds the ground and the objects on one background thread, at
most 4 frames per second, and not while the aircraft hovers or turns faster than 30°/s. Frames that arrive
while the thread is busy are dropped. The ground keeps 36 tiles of 51.2 m at most; the farthest tiles go first.

The objects are projected depth points, not trained 3D Gaussian splatting. Trained splatting needs minutes of
offline fitting for each minute of video. The ground and the objects are for viewing only. Fly follow and
ArduPilot do not use them.

At 25 m range, the parts of an animal or a car that are less than 1 m above the ground do not stand as
objects. They show as colour on the ground.

In the wildlife scenario, `python scripts/simulation/score_map.py <map.ply> <run>/session.json` compares
the saved obstacle map with the true tree and boulder positions.

The map does not unlock backward or sideways flight. Its accuracy on real camera frames is not measured.

### Fly follow

1. Select and verify a ground target. Click **Start tracking** so that the gimbal follows it.
2. In Mission Planner, arm the aircraft and select GUIDED at a safe altitude.
3. Choose a standoff (15, 30, 60 or 100 m) and click **Fly follow**.

NOMAD projects the bottom centre of the tracked box onto the ground with the camera pose and altitude.
This point is where the target touches the ground. The box centre is higher, so its ray lands behind the target.
It sends GUIDED velocity setpoints at up to 10 Hz, at 5 m/s at most.
The **Fly follow** tooltip shows the target range, the standoff and the commanded speed.
NOMAD moves the aircraft only forward, inside the camera view less 5° on each side.
The camera has not seen the space behind or beside the aircraft. A backward command becomes a hold.
When the target is closer than the standoff, the aircraft holds and keeps facing it.
If a mapped obstacle is in the next 15 m of the path, NOMAD turns the command 10° to 60° to pass it with 3.5 m clearance.
It uses only directions inside the camera view. If no direction is clear, the aircraft holds.
The range is the nearer of the ground-ray range and the depth range at the centre of the tracked box.
The **Fly follow** tooltip shows both. A hold or a stop also shows its reason in the status bar.
The aircraft holds its altitude and turns to face the target. Bearing changes under 5° are ignored.
The turn rate is 70% of **Settings → Video → Tracking rate**, and 30°/s at most.
The gimbal counters the aircraft turn from the same rate, so it keeps up and keeps the rest to center the target.
At the default tracking rate of 10°/s, the aircraft turns at 7°/s.

The velocity closes the standoff error at 0.5 m/s per metre and adds the measured target speed.

Fly follow supports ArduCopter only. It needs active gimbal tracking, a calibrated camera and fresh telemetry.
It also needs **Depth** on, `PRX1_TYPE` = 2 and `AVOID_ENABLE` with bit 1 (proximity) set.
NOMAD sends motion only while the last obstacle scan is less than 1 s old.
The gimbal pose is the reported attitude (`GIMBAL_DEVICE_ATTITUDE_STATUS`) if the gimbal sends one.
If not, NOMAD uses the requested angles, which lag a servo gimbal.

| Event | Response |
|---|---|
| Moving target (1 m/s or more) unverified or hidden, for up to 4 s and 25 m, with a current sample | Follows the predicted position: last position plus last velocity. All other checks stay. The status bar shows "Following prediction" |
| Slow target unverified, sample older than 0.5 s or projection invalid, for up to 1 s | No new setpoint; ArduPilot keeps the last velocity |
| Same, for more than 1 s, or a prediction stopped by its 25 m limit | One zero-velocity hold, then no setpoints |
| No obstacle scan for 1 s (Depth off, no level ground or no pose) | Zero-velocity hold; stops after 3 s without a target measurement |
| No measured target for 3 s (4 s when following a prediction) | Fly follow stops after one zero-velocity hold |
| **Stop fly follow**, gimbal tracking stopped or retired, new selection, video stopped | One zero-velocity hold if the aircraft is still armed in GUIDED |
| Gimbal tracking paused (target searching) | The gimbal holds. Fly follow predicts or holds as above, and resumes on the same verified target |
| Pilot changes mode or disarms (seen at the next heartbeat), or the connection or aircraft changes | Fly follow stops and sends nothing |
| No setpoint for 3 s (link loss) | ArduPilot's guided timeout stops the aircraft (SITL: under 0.3 m/s when checked 5 s after the last setpoint) |

The pilot can take control at any time with an RC mode change. The ground position is an estimate.
It assumes flat ground at the ground-prediction height and the camera delay in the profile.
The physical standoff, avoidance and timeout response need flight tests on the actual aircraft.

## Media failure and recovery

A decoder or native vision crash/hang retires automatic tracking and affects all
NOMAD media views together. Mission Planner retains aircraft connectivity and ordinary
controls. One automatic restart restores plain video with detection/tracking off;
select a fresh target and press Track explicitly to resume. A second worker failure
requires Start/Retry. Saved profiles/model choices are not rewritten during recovery.
Cold GPU loading stays visible as Loading tracker; if the selected image expires
during loading, select a current image after the model is ready.
Model validation errors keep plain video available without choosing another model.

Stop and view closure invalidate steering immediately and clean up asynchronously.
An already-submitted MP mount request may still finish, and the last mount setpoint
may remain active. Worker loss does not send a neutral/hold/termination command.
A stalled MP-native request can keep custom outputs busy until it actually completes.
GPU driver faults and system resource exhaustion can still affect the wider machine.
