# Video and tracking

Video, detection and tracking run locally in a private child owned by the Mission Planner plugin. Tracking moves
the gimbal. Only explicit [fly follow](#fly-follow) moves the aircraft; payload operation stays a separate action.

## Video inputs

In **Settings -> Video**, add a named **Network stream** or **Camera / capture card**
input and Save. A Save starts the Dashboard video again, and the HUD video if it played. It stops the
video on the Video page. Click **Play** there. Choose the active
input in Dashboard or Video; that selection is saved for the aircraft and updates
HUD and both views. A stopped HUD or Video page stays stopped. The Dashboard always plays the selected input.
If a video that played ends by itself, for example after a loss of the link, it says "Video lost, trying again" and
starts again after 1, 2, 5 and then each 10 seconds, until you click **Stop**. Tracking and fly follow stay off:
select the target again. If the first start fails, or the worker or the lens setting causes the end, it shows the
error; click the picture to play again. When the camera sends no frames, the Dashboard
shows "Video stale; waiting for frames" on the last picture. Removing the final input leaves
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

### Fisheye lenses

NOMAD uses a pinhole (rectilinear) camera model for display, depth, airframe, detection, tracking and the delay check.
FPV cameras such as the Walksnail Avatar have fisheye lenses. The "160°" on the box is the diagonal FOV of the fisheye.
With the correct horizontal FOV (123° for the Avatar Pro), a pinhole model puts a point at a quarter of the image
width approximately 13° off.

To use a fisheye camera:

1. In **Settings -> Video**, select the input.
2. In **Lens**, select the camera, or click **Import** and choose a Gyroflow lens profile (.json).
3. Look at **Horizontal FOV**. A lens selection or import sets it to the widest rectified view that stays inside
   the fisheye image. You can enter a lower FOV.
4. Save, then confirm **Camera and mount calibrated** again. A lens change clears it.
5. If the airframe mask was made with an earlier lens, mark the airframe again.

Profiles store the lens in `LensModel` (`Pinhole` or `Fisheye`), the calibration size `LensWidth` and `LensHeight`,
and `LensFx`, `LensFy`, `LensCx`, `LensCy` and `LensK1` to `LensK4`. Pinhole profiles ignore the other lens fields.

The media worker rectifies each frame one time, before all other video steps. Each step then gets a pinhole image
with the entered FOV and the frame size of the camera. A lower FOV keeps more detail at the centre. A higher FOV
keeps more of the edge. Settings refuses a FOV that puts a part of the rectified border outside the fisheye image,
because depth reads a black area as an obstacle. The message gives the widest FOV that fits. A 16:9 Walksnail lens
fits approximately 95° to 101°, because the lens centre is not at the image centre. Above 120°, a pinhole image
stretches the edge too much, so Settings refuses a fisheye lens with a larger FOV. A pinhole lens above 120° gives a
warning only, because stored profiles must still load.

Depth obstacles are not qualified on a fisheye lens. In the simulator at the widest fitting FOV, the obstacle cells
are in the correct position, but ArduPilot gets more false obstacle items than with a pinhole camera (516 of 929
against 144 of 1025 in one run). Do not use a fisheye camera for obstacle avoidance until a flight test shows the
false-item rate.

The built-in lenses are 1920x1080 16:9 calibrations from [Gyroflow lens profiles](https://github.com/gyroflow/lens_profiles)
(CC0): Walksnail Avatar Pro / HD Pro kit (Avatar Pro Wide calibration by Tom McCullough), Avatar V2 (Hermes) and
Avatar Moonlight (Walksnail). NOMAD reads only Gyroflow profiles with the OpenCV fisheye model. It refuses a profile
that folds back (is not monotonic) inside the output view.

The calibration scales with the frame width. The aspect ratio of the frame must be in 1% of the calibration aspect
ratio. If not, video stops with an error, for example a 4:3 HDMI mode with a 16:9 calibration. A lens change starts
the video again with the new lens. No frame from the earlier lens gets to a view or a tracker after the change.
Two inputs with one source and different settings cannot play at the same time. After a change, a window waits until
the old receiver closed. If another window still uses the old settings after 5 s, the window stops with an error.

For Walksnail goggles with HDMI out:

- Set the goggle icons off and the canvas OSD off. HDMI out mirrors the OSD, so depth, airframe and tracking see it.
- Goggles L have no HDMI out. Goggles X have no HDMI out in the 1080p high-frame-rate mode.
- Do not use the goggle "zoom out" mode. It changes the image geometry, so the calibration does not apply.
- Do a one-frame check after setup: straight edges, for example a door frame, must look straight in NOMAD's video.

The NOMAD lens tests use synthetic frames only. They do not qualify the real HDMI chain.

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
The servo's own controller still drives its motor. A longer time from the command to the
picture gives a lower feedback gain. The camera delay check measures this time. Do the check
on the Video page; wrong delay or angle calibration can still cause poor tracking.
The tracking rate setting limits requested angle change, not measured shaft speed.
NOMAD also uses the tracking rate as the slowest speed of the gimbal. Set it at or below the real gimbal speed.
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

A press on the video does not stop tracking. A new selection replaces the target when you release
the mouse button. A click selects after the double-click time. A double-click only toggles fullscreen.
While **Fly follow** is on, a click or drag does not change the target. Stop fly follow to select a
new target.

With **Detect** on in Object mode, clicking a green detection box follows it: the box seeds the
visual tracker, and tracking starts once that tracker verifies the region and the usual
calibration and telemetry checks pass. When the detector agrees with the tracked region, the
yellow tracker box gains green corners and the class caption. If a followed target is lost,
the same class within one and a half box sizes of its last position is re-selected for up to
3 s after the tracker ended its search. The GPU tracker searches for 15 frames. The standard tracker searches for up
to 5 s, or without a limit when it has a clear outline of the object. **Auto follow** picks the most confident
detection near the image center, re-finds it after brief loss, and moves to the next one when the tracker does not
find the target for 5 s.

The gimbal moves only for a request that is still valid. These events end Auto follow, a clicked detection that
waits, and the 3 s memory. The gimbal follows again only after a new click, **Auto follow** or **Start tracking**:

- **Stop tracking**, **Clear**, manual gimbal input, a change of the tracking mode, or a tracking request that failed.
- The video stopped, ended or failed, or the page is hidden.
- The media worker or the detector failed, **Detect** is off, or you select another detection model. **Detect** alone
  then shows boxes only.
- The aircraft, connection or camera input changed, or you saved Settings.
- Gimbal tracking stopped because the video or the aircraft telemetry was too old, or the screen of NOMAD stood still.
- The camera delay check or the airframe learning started.
- Gimbal tracking started in another NOMAD window. This also stops the gimbal tracking of this window.
- The tracker reports "identity lost": it sees two similar objects and cannot tell which one is the target.

If the tracker cannot use a detection, Auto follow goes on with the next one.
A clicked detection can start the gimbal only in the first 5 s after the click. After that, use **Start tracking**.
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
this case is unqualified. For a small object, this window moves with the last measured
image velocity and the camera turn. It stays open for 15 frames after the last verified view. Overlapping lookalikes can also produce merged model bounds.
A completely unseen side or full occlusion may need reselection.

**Camera turn.** A calibrated input with a reported camera pose gives the camera turn between two frames.
The CPU Object tracker also measures the background motion between the same two frames, without the target.
It uses the image shift of the turn only when the two agree. Then it moves its search by that shift.
The shift moves only the search. The gates and the appearance checks do not change.
A turn larger than the gate needs three new matches.
Without a pose, with a wrong pose, or without background texture, the search does not change.
There is no pose while the gimbal can still move to a commanded angle.
The GPU Object tracker does not use the camera turn.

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
When NOMAD ends the gimbal tracking, the status bar keeps the reason until you start tracking again, select a target, click
**Stop tracking** or move the gimbal. NOMAD also shows one alert and writes one log line.
**Clear**, source/aircraft/profile changes discard the reference. Another view taking
tracking ownership disarms the previous owner. These activation interlocks apply to Object too.
Repetitive tiles, featureless surfaces, moving vegetation, parallax and large view
changes can remain Searching. A retained reference does not establish current position.

### Camera and mount calibration

Configure each camera before enabling tracking:

- Use fixed zoom and square pixels. For a rectilinear lens, enter its horizontal FOV.
  For a fisheye lens, select the lens and the output FOV (see [Fisheye lenses](#fisheye-lenses)).
  The Gazebo simulation camera is 115° (2.0 rad). If a running simulation and the active video profile differ
  by more than 2°, the Simulation page and the Video page show a warning with the two values.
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

**Ground prediction** is optional and off by default. Leave it off for walls or steep terrain.
The ground height below the aircraft comes from flight controller telemetry (Depth uses the same value):

1. A downward rangefinder (`DISTANCE_SENSOR`, orientation down), when the link has sent one.
2. Else terrain data (`TERRAIN_REPORT`), when the link has sent it.
3. Else HOME elevation: the aircraft altitude above HOME that ArduPilot reports.

Above the rangefinder range, NOMAD uses terrain data, else HOME elevation.
The status names the source, for example "HOME level (above the 40 m downward rangefinder range)".
These give no ground height, and NOMAD refuses the estimate and shows the reason:

- A rangefinder reading older than 0.5 s, or a terrain report older than 3 s, after the link sent one.
- A rangefinder at its minimum distance, or an aircraft tilt of more than 30°.
- A terrain report for another position.
Fresh GPS/altitude, consistent HOME and a mount-target estimate reproject a verified
point into a coarse search region. The amber diamond is a hint and never authorizes
unseen-target steering. A contradictory unique visual match disables the prior.

**Camera delay** is measured, not typed. It is the time from the moment that a picture shows to its receipt.
NOMAD uses it to find the aircraft and gimbal pose of each picture. The check and the poses use the clock of the
autopilot (`TIMESYNC`), so the delay of the telemetry is not in the value.

1. Point the camera at a still, bright scene with much detail.
2. Click **Center** or **Look Down** in the gimbal window. The check starts from the angle that NOMAD sent last.
3. Play live video and choose **⋯ → Measure delay**.
4. Wait for 8 steps. To stop the check, choose **⋯ → Stop delay check**. The gimbal then goes back.

Before each step, NOMAD waits until the picture is still for 3 s. Thus the late picture of an earlier movement does not
count. In each step, the gimbal tilts 10°. NOMAD finds the time half way of the movement in the pictures and in the
attitude reports of the gimbal. The difference is the camera delay. The time of the command and the start of the gimbal are not
in it. NOMAD saves a value from -300 ms to 2000 ms in the camera profile. Settings shows the value.
The status shows the new value and the value before it. If they are far apart, do the check again in another scene.

The check gives a reason and saves no value in these cases:

- The scene moves or has too little contrast. Choose a brighter scene with more detail.
- The picture does not show clearly when the gimbal is half way. Choose a scene with more detail, or set a higher
  gimbal speed for the check.
- The autopilot sends no gimbal attitude report, or the reports are more than 150 ms apart.
- The autopilot does not answer `TIMESYNC`.
- The steps do not agree.

In a simulation with 300 scenes for each link and gimbal speed, the largest error of a saved value was 27 ms on USB
and LTE, and 56 ms on a serial telemetry link with 5% loss. No error was above 60 ms. This means fewer than about 1 of
100 checks, not never. It is not confirmed with a real camera.

A gimbal on NOMAD servo outputs does not report its angle. An autopilot mount of `MNT1_TYPE` 1 (servo), 2 (Solo),
4 (SToRM32 with MAVLink), 7 (brushless PWM) or 13 (CADDX) reports its target, not its angle. NOMAD then uses
the time when the aircraft received the command. Thus the time that the gimbal needs to move is in the value. In the
simulation the value was up to 0.1 s too long for a fast gimbal and up to 0.2 s for a gimbal with 20°/s. The status,
Settings and the preflight show "probably less". On a serial link with a very fast gimbal it was also up to 60 ms too
short. NOMAD asks before it saves such a value:

- **Yes** saves it. With a value that is too long, NOMAD puts targets, obstacles and marks at a wrong position. For 0.1 s
  too long, the error is 1 m at 10 m/s, and 3° in a turn of 30°/s.
- **No** keeps the saved value.

**Measure again** when Settings or the preflight says so:

- An older NOMAD version measured the value. NOMAD keeps it and does not correct it.
- You changed the video source or the jitter buffer after the check.

An older NOMAD version cannot read a profile with a new measurement. Before you go back to an older version, restore
the copy of the profile file from before the update.

The check does not start during a NOMAD flight command. It stops when one of these occurs:

- The aircraft, its connection or the gimbal profile changes, or you save the settings.
- You use a gimbal control, for example the joystick, **Center** or **Retract**, or gimbal tracking starts.
- A NOMAD flight command starts, or you leave the Video page.

A notification gives the reason. The check then sends nothing more, so the gimbal does not go back to its start
angle. If the video stops, the gimbal goes back. If the link is busy at a test movement, the check stops. If it is busy
at the return, NOMAD tries again for 2 s. A notification tells you if NOMAD could not send the gimbal back. A check that stops does not change the saved delay.

The ground hint requires bracketing telemetry history. Stale/missing data, changed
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

### Geo snapshots

Geo snapshots freeze a frame with its camera pose. Mark objects on the frozen frame to count and group them.
NOMAD sends no command to the aircraft from this tool. To fly to a pin, use **Fly To Here** in the Mission Planner
map menu.

Before you start, calibrate the camera and measure the camera delay (see
[Camera and mount calibration](#camera-and-mount-calibration)).

1. Choose **⋯ → Geo snapshots**. A bar with the status and the controls opens.
2. Hover above the objects. Read the hover label at the bottom of the video.
3. In **Target height (m)**, enter the height of the clicked surface above the ground. Use 0 for the ground.
4. Push Space or click **Freeze (Space)**. The live video continues behind the frozen frame.
5. Left-click each object. Right-click a mark to remove it.
6. Click **Live**. Fly to the next objects and freeze again.
7. Click **Save** to write the JSON files.
8. Click **Close** to save and remove all snapshots.

The hover label shows the ground speed, the turn rate, the ground height source and the gimbal pose source.
A steady hover is less than 0.8 m/s and 5°/s, with a measured ground height. You can freeze in a poor hover.
NOMAD then marks the snapshot "not a steady hover" and records the problems.
The speed and the turn rate come from the telemetry at the freeze, not at the frame time.
NOMAD refuses a freeze without a calibrated camera or a current camera pose. It also refuses a freeze when the
camera is less than 1 m above the target height.

The frozen frame shows these items:

- Marks: your clicks, with their object numbers.
- Ghosts: objects that you marked in other frames, in amber, with a 2 m ring for the GNSS error between frames.
  NOMAD shows only the ghosts inside the image. A click within 2 m of a ghost on the ground gives the new mark the
  number of that object. A click elsewhere adds a new object.
- Group circles: the smallest circle around each group. Green has no warning. Amber has a near-link warning.

Objects 10 m apart or closer are in the same group, and the link chains through other objects.
An object with no other object within 10 m is a group of one.

The bar shows the group sizes. It shows a warning for each pair of objects 9–11 m apart, because a small position
error can make or break that link. The warning says when the two objects come from different frames: their distance
then includes the GNSS error of both frames.

Each object takes its position from the frame where its mark is nearest the image centre.
Distances between objects from the same frame have no GNSS position or heading error.
Distances between objects from different frames include these errors.
The ground height comes from the same sources as [ground prediction](#gps-and-altitude-search-prediction).
HOME level is not a measurement, so the hover label shows it as a problem.
A click on a raised surface with a target height of 0 reads too far from the point below the camera.
For a 1 m surface at 25 m, the error is about 4%. A camera tilt adds error away from the image centre.

At each freeze, NOMAD writes `snapshot_<n>.png` to a new folder in `NOMAD/geo-snapshots` under the host plugin
data directory. **Save** writes `snapshot_<n>.json` beside it. The bar says "Saved" only after NOMAD writes the
files. If the write fails, the bar shows the error and the snapshots stay unsaved. If a picture was not written at its
freeze, **Save** writes the JSON and the bar says "Picture missing for snapshot" with its number. NOMAD does not keep
the pixels, so freeze the frame again. The JSON has the camera pose, the camera delay, the target height, the hover
quality, the marks and the groups. These are camera estimates, not a measured survey.

The snapshots belong to one video stream, aircraft, connection and profile. When one of them changes, NOMAD saves
the unsaved snapshots and then removes them. Video stop, video failure, camera input changes and a HOME or
autopilot restart do the same. When Mission Planner closes, NOMAD saves unsaved snapshots and waits up to 3 s for
the files. When you close only the pop-out window, NOMAD saves them after the close. A notification tells you if that
write fails.

The Mission Planner Flight Data map shows each object as a pin and each group as a circle. The pins are read
only. NOMAD removes them when you close the snapshots or Mission Planner.

#### Marks on live video

When **Marks on video** is on, the live video shows each marked object as a 2 m ground ring with its number and
label. NOMAD projects each object with the camera pose of the displayed frame, less the camera delay. This works at
all gimbal pitch angles. Use it to find marked objects again on a later pass, so that you count each object one time.

1. Click a marker ring or its centre on the live video. The bar shows the object number, a label box and **Done**.
2. Enter a label of one line and 16 characters or fewer.
3. Select **Done** when the object is complete. Done objects show green on the video and the map. Other objects
   show amber.

A click outside all marker rings selects a tracking target, as usual. You add new objects only on a frozen frame.
NOMAD shows no markers when the frame is stale or has no camera pose, and the video says why.
The labels and **Done** go into the snapshot JSON.

The markers include the GNSS position, heading and camera delay errors, about 1–3 m. Near other objects, confirm
each object by eye.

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
adds at most 100 ms of deliberate preview delay. A picture then shows each result that is ready. When the detector
always needs longer than that, no boxes can show, and the status line says "too slow to show boxes" with the time.
Plain HUD video bypasses alignment. Tracking uses independently delivered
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
On an RTX 3060 Laptop GPU, fp16 takes 13 ms per frame (26 ms with preprocessing) at 1280x720.
At 1920x1080, a frame takes 26 ms with the transfer to the media child.
NOMAD estimates depth at most 30 times per second. With this GPU, depth then runs on each frame of a 30 FPS camera.
With the GPU Object tracker, the limit is 5 times per second. Both models use the GPU, and more depth slowed the tracker.
While NOMAD learns the airframe, the limit is also 5 times per second.
The same laptop's CPU takes about 0.6 s per frame. A depth frame up to 2 s old still gives a scan.
The scan uses the aircraft and gimbal pose of its own capture time, so its points go to the correct place.
The **Depth** tooltip shows the model, CPU or DirectML, and the measured time between depth frames.
With frames more than 1 s apart, no obstacle can get 3 scans within 2 s. The tooltip then says so.
CPU depth gives the map and the ArduPilot obstacle data, but later. In the video gate with a fixture model that takes
0.65 s a frame, the first obstacle point reached the MAVLink connection 2.7 s to 2.9 s after the obstacle showed
(4 runs).
A smaller model input or more threads makes CPU depth faster, but costs accuracy or CPU tracker time (measured
2026-12-11, 1280x720, 9 runs each, one pass, other programs loaded the CPU 56–67%):

| Input width, threads | Depth p50 / max | Grid agreement with 518 wide (r) | CPU tracker update p95 |
|---|---|---|---|
| 518, 2 (used) | 574 / 631 ms | 1.000 | 32.9 ms |
| 392, 2 | 310 / 333 ms | 0.953 | 32.0 ms |
| 336, 2 | 225 / 240 ms | 0.923 | 30.5 ms |
| 518, 4 | 398 / 450 ms | 1.000 | 46.1 ms |
| 392, 4 | 194 / 218 ms | 0.953 | 30.8 ms |
| 518, 8 | 273 / 354 ms | 1.000 | 41.2 ms |
| 336, 8 | 111 / 124 ms | 0.923 | 40.9 ms |

The CPU tracker alone had a p95 of 26.2 ms. Its budget is 33 ms (30 updates a second).
Two more passes (CPU load 31–52%) gave the same order. The median depth p50 of the 3 passes was 601 ms at 518 wide
with 2 threads, and the tracker p95 was 34.6 ms.
After a scale fit, 5% of the depth cells of a 392-wide input differ from the 518-wide cells by 20% of the depth
range or more (one test image). No real-scene test shows that this error is safe.
Thus CPU depth stays at 518 wide with 2 threads.
`pixi run test-plugin-vision -BenchmarkCpuDepth` repeats this measurement.
Fly follow does not start on CPU depth (see [Fly follow preflight](#fly-follow-preflight)).

**More** → **Depth overlay** shows relative depth as a tint. Red is nearest in view and blue is farthest.
The colours are scaled again for each depth frame, so they do not show a distance in metres.
The tint shows only when its depth frame is within 150 ms of the shown image.

### How depth becomes obstacle distance

Depth Anything V2 gives relative depth only, with no unit. NOMAD converts it to metres with the ground plane.
It uses the camera pose, the aircraft altitude and the flat-ground height from ground prediction.
It fits the relative depth to that plane on a 32 x 24 grid, then examines each cell:

- A cell that reads within 25% of the ground depth is ground.
- A cell that reads at 60% of the ground depth or nearer is an obstacle candidate.
- Near or above the horizon there is no ground to compare with. There, a cell must read nearer than the far
  ground of the same frame. Sky is unknown: it is not an obstacle and not a map point.
  The far ground is the farthest 10% of the ground cells, or the ground 32 m to 50 m away if that is farther.
  The ground 32 m to 50 m away counts only if it reads as ground and nearer than most cells near or above the horizon.
  At low height, the camera sees little far ground. Thus an obstacle farther than all ground in view is unknown.
  For example, at 4 m height with the camera 20° down, the farthest ground in view is about 30 m away.
- Above the horizon, a row with 8 or more sky cells uses its own limit. A cell must stand out from the sky of
  its row by half of the way to the far ground. Thus a thin trunk past the far ground can count.
  The row limit is never farther than 40 m.
- The grid keeps the near part of each cell, but the ground depth is at the cell centre.
  NOMAD moves each obstacle point nearer by that difference. Ground and obstacle decisions do not change.
- A candidate is an obstacle only when a neighbour cell is a candidate too. One cell alone is depth noise.
- Only points from 3 m below to 10 m above the aircraft, and 1 m to 40 m away horizontally, count.
  Ground-level objects, such as the tracked target, are below the aircraft and do not count.

One scan does not go to ArduPilot. NOMAD keeps the obstacles in an obstacle memory (see [3D map](#3d-map)).
An obstacle is confirmed when 3 of the last 10 scans see it in the same 1 m cell or the cell next to it.
The 3 scans must be within 2 s, and the first and the last must be 0.1 s or more apart.
Frames that are 33 ms apart show the same depth error, so 3 adjacent frames are not enough.
NOMAD sends only confirmed obstacles through the selected MP connection, as one batch of `OBSTACLE_DISTANCE_3D`
points in the body frame. A batch holds the nearest obstacle cell in each 5° bearing, at its own bearing.
ArduPilot turns each point with the full aircraft attitude, and BendyRuler measures its margin in 3D.
NOMAD therefore gives each point the height that puts it level with the aircraft at the frame time.
In Gazebo with SITL ArduPilot and the aircraft held 15° nose down, every object that ArduPilot stored was within
0.01 m of the aircraft height. Points without this height would be 1.5–5 m low at the 6–20 m trunk ranges.
NOMAD sends a batch every 0.2 s. A scan can confirm a new obstacle that is nearer than the last point sent at its
bearing. Then a batch goes at once, but not sooner than 0.1 s after the last such batch.
While fly follow or fly to here runs, NOMAD sends no batch. See
[Obstacle avoidance during NOMAD commands](#obstacle-avoidance-during-nomad-commands).
A batch can be 72 messages of 40 bytes, up to 10 times each second (up to 29 kB/s).
Use a network link to the aircraft, not a 57600 baud telemetry radio.
The **Depth** tooltip shows the nearest confirmed obstacle and its bearing from the nose.
The scale fit needs fresh aircraft position, HOME, attitude, a gimbal pose and visible level ground.
The gimbal pose of an autopilot mount (`MNT1_TYPE` or `MNT2_TYPE` set) is its reported attitude
(`GIMBAL_DEVICE_ATTITUDE_STATUS`), also in NEUTRAL mode. NOMAD asks the autopilot for this report at 20 Hz.
Without a report in the last 0.5 s, NOMAD makes no scan. It never uses its own command as the pose of a mount.
The gimbal pose of a NOMAD servo gimbal (servo outputs in the video profile) is the last NOMAD command.
Depth does not need tracking. A retracted gimbal gives no pose.
A servo gimbal (`MNT1_TYPE` 1) has no angle sensor. ArduPilot reports its servo angles, which are relative to the
aircraft. NOMAD adds the aircraft attitude to them, so a neutral servo camera tilts with the aircraft.
The servo joints turn in this order: yaw on the aircraft, then roll, then pitch.
A servo angle or a NOMAD gimbal command is a demand, not a measured angle.
NOMAD uses a demand only when a gimbal that moves at the tracking rate can be at that angle.
Until then, NOMAD makes no scan and the status shows "the gimbal is still moving to its target".
After video starts, or after a gap of more than 1 s in the gimbal reports, the gimbal angle is unknown.
NOMAD then waits until the demand stays the same for one full travel between the gimbal limits.
Without these, NOMAD sends only the confirmed obstacles that it keeps.

The pose of each scan comes from Mission Planner telemetry. At low stream rates (the SITL logs showed
attitude at 4 Hz and position at 2 Hz), a fast turn moves far points by metres.
While **Depth** is on, NOMAD asks for 10 Hz. If the link does not give it, the preflight shows a warning.

Limits:

- The camera sees only its field of view. Sectors it does not see report no obstacle.
- When the gimbal points down at a target, few obstacles at flight altitude are visible.
- Video delay makes every distance late. ArduPilot marks proximity unhealthy 0.4 s to 0.5 s after the last data.
- Sloped ground, water, glass, thin wires and sky reflections give wrong distances.
- Confirmation delays a new obstacle by 0.1 s or more. At 30 frames per second, the fourth or fifth frame confirms it.
  In the video gate (fixture depth model, 30 FPS), the first point reached the MAVLink connection 110–145 ms after the
  first frame that showed the obstacle. The real depth model adds about 22 ms.
  Camera, link and video decoding delay come before this.
- In the rendered simulation, the scale fit puts level ground within -3% to +8% of its true distance.
  Upright objects read from 20% too near (a trunk at 6 m) to 15% too far (trunks at 18 m to 28 m).
  The depth model causes this error, so a better fit cannot remove it. Real camera frames are not measured.
- This is advisory sensing. It does not make obstacle avoidance safe.

### Airframe mask

The camera can see the propellers and legs of its own aircraft. Depth then reports them as near obstacles.
This occurs most in forward flight, because the nose goes down and the horizon-locked gimbal stays level.
Mark the airframe once for each camera profile:

1. Connect the aircraft and play live video. The gimbal pose must be known (see [How depth becomes obstacle distance](#how-depth-becomes-obstacle-distance)).
2. Click **More** → **Mark airframe**.
3. Left-drag over the propellers and legs to add them. Right-drag to erase.
4. Tilt the gimbal up until the propellers show, then paint again. A level camera can show none of the airframe.
   Repeat at each angle that shows the airframe, with 15° or less between two angles.
5. Click **Save mask**. Click **Clear all** to remove the mask, or **Cancel** to keep the old mask.

NOMAD keeps the mask as directions fixed to the aircraft body, so it holds at every aircraft attitude.
The lens is not on the gimbal's yaw axis, so the same propeller is in a different direction at each gimbal yaw.
NOMAD therefore keeps one mask for each 22.5° sector of gimbal yaw, from the front to the back.
A stroke goes into all sectors within 27.5° of the current gimbal yaw. A sector that you did not paint has no mask.
Each stroke covers 5° around the pointer, which also covers pose delays.
A mask from an earlier version with 45° sectors is not valid. Mark the airframe again.

The lens is also not on the gimbal's pitch axis. A near part, such as the fuselage a few centimetres above the
camera, moves in the image when the gimbal tilts. One mask holds for all tilts of a sector, so it must include each
tilt between the painted or learned angles. In flight, the nose goes down and the horizon-locked camera tilts up
relative to the aircraft, to a tilt between them.

The mask uses the gimbal and aircraft pose at the capture time of the frame.
Measure the camera delay before you fly with a mask (**More** → **Measure delay**).
Without it, NOMAD uses the receipt time, and the mask moves before the image when the aircraft tilts.
A mount of type 1, 2, 4, 7 or 13 reports its target, not its angle. While the demand moves faster than **Tracking rate**, NOMAD has no
gimbal pose: Depth makes no scan and is blind until the gimbal can be at the demand.

In Gazebo, the aircraft body tilted 15° to 30° at 10°/s to 120°/s with a servo gimbal. The camera was level,
20° up, and 30° up to the right. With tilt steps 15° apart (not 43°), the airframe depth cells that the mask did not
hide went from 12 to 1 in a median frame, and from 25 to 7 at the 90th percentile.
The mask then hid 2.5% of the clear image in a median frame, not 1.1%. Learning took 835 s, not 392 s.
Without a measured camera delay, the pose was 0.2 s to 0.3 s early: at 10°/s the camera direction was 2.5° wrong.
With the measured delay, it was 0.5° wrong or less.
While the body turned at 15°/s or more, NOMAD made no scan in 46% to 96% of the frames.

#### Learn the airframe automatically

NOMAD has an embedded airframe model. It marks the aircraft's own pixels in each depth frame, below and above the
horizon. A thin pole or trunk near the aircraft can look like a landing leg in one frame. Thus NOMAD learns at two
aircraft headings. A pole is fixed in the world: after the turn, it shows at another body direction. The airframe
stays at the same body direction. Learning needs the aircraft attitude and the gimbal angle. It does not need GPS,
HOME or metric depth.

1. Set **Horizontal FOV** in the video settings to the real camera value. Turn on **Depth**.
   Put the aircraft on open ground: indoors, in a parking lot or on grass. Disarm it.
   Keep 2 m or more from walls, poles and other objects. NOMAD refuses to learn while the aircraft is armed.
2. Click **Center** or **Look Down** in the gimbal window. The sweep starts from the angle that NOMAD sent last.
   Click **More** → **Mark airframe** → **Learn automatically**.
   NOMAD stops tracking and sweeps the gimbal across its **Pitch limits** and yaw limits.
   It calculates the sweep steps from the camera field of view. A narrow lens needs more steps.
   Tilt steps are 15° or less, for the near parts of the aircraft (see [Airframe mask](#airframe-mask)).
   The sweep starts at the tilt nearest level and goes out to one pitch limit, then to the other.
   It stays 85° or less from level: straight down or up, a yaw step only turns the image.
   It holds at each step until 6 depth frames vote. The hint shows the view number, the tilt and the yaw.
   A servo mount has no angle feedback: its pose is the commanded angle, and NOMAD cannot see a stuck gimbal.
   Watch the gimbal move.
   The gimbal moves at **Tracking rate** in the video settings. Set that rate at or below the real gimbal speed:
   a higher rate gives a faster sweep.
3. After the first sweep, the gimbal goes back to its start angle. Turn the aircraft about 90° by hand.
   The turn must be 60° or more. Keep the aircraft still again.
4. Click **Continue**. NOMAD does the second sweep.
5. A body direction is airframe when the model marks it in 70% or more of the frames of a hold, at each heading.
   The marking bar shows the progress and the airframe directions found at this heading.
6. At the end of the second sweep, the result shows in magenta. Click **Stop learning** to stop early.
7. Look at the result at several gimbal angles. Right-drag to erase wrong cells, or paint missing cells.
8. Click **Save mask**. NOMAD never saves a learned mask without this step.

While NOMAD learns, the scans are not masked, so the obstacle memory takes no new scans.
ArduPilot gets only the obstacles that were confirmed before. During a sweep, keep the heading within 20°.
A sweep stops for the same reasons as the [camera delay check](#gps-and-altitude-search-prediction): another gimbal
control, gimbal tracking, another aircraft, connection or gimbal profile, saved settings, a NOMAD flight command, or
another page. Arming also stops it. Without a heartbeat of the aircraft in the last 3.5 s, the sweep does not start, or it stops.
NOMAD then sends no more gimbal commands, so the gimbal stays where it is. A notification gives the reason.
A sweep also stops when a gimbal command is refused or gets no answer, when the link is busy for 2 s, or when
**Depth** or the video goes off. After a refused command, the gimbal stays where it is, and a notification tells you.
In the other cases, the gimbal goes back. A notification tells you if NOMAD could not send it back.
The two sweeps must be for the same aircraft. If you change the aircraft, connect again or save the settings before
**Continue**, learning ends. Start it again. It also ends when the aircraft arms, because the obstacle memory takes no
scans while NOMAD learns.
Between the two sweeps, you can go to another page.

The model was trained on procedural multirotors in Gazebo and on real photos with no aircraft. On 57 unseen random
multirotors that stand indoors, in a parking lot or on grass, the learned mask gets 97% of the depth cells correct
(91% of the airframe cells hidden). Look for wrong cells before you save: a cell marked in error hides a real
obstacle. The model has no real camera test yet.

Depth ignores masked cells: they are not ground, not obstacles and not 3D map points. NOMAD is blind there.
The **Depth** overlay shows masked cells in magenta, and the **Depth** tooltip shows how many cells it ignores.
Each real airframe and camera mount needs its own mask. A mask from the simulator does not apply.

### ArduPilot setup for obstacle data

These parameters let ArduPilot brake for NOMAD's obstacle points when NOMAD does not command the aircraft:
in LOITER, in other pilot modes and for Mission Planner commands. Fly follow and fly to here do not need them.
Set these parameters in Mission Planner. Reboot after `PRX1_TYPE`.

| Parameter | Value | Purpose |
|---|---|---|
| `PRX1_TYPE` | 2 | Proximity from MAVLink |
| `AVOID_ENABLE` | 7 | Includes bit 1, proximity |
| `AVOID_BEHAVE` | 1 | Stop, not slide |
| `AVOID_MARGIN` | 5 m or more | Room for video delay |
| `AVOID_ACCEL_MAX` | 1.5 m/s² | Earlier, gentler braking |

With `PRX1_TYPE` = 2, ArduCopter does not arm until it gets proximity data (`PreArm: PRX1: No Data`).
Turn on **Depth** before you arm. On the ground, depth cannot scale, so NOMAD sends only the confirmed obstacles
that it keeps. Without a confirmed obstacle, or without the aircraft position, heading or attitude, the batch is one
zero point. ArduPilot discards the point but counts it as data, so proximity stays healthy.

NOMAD sends the obstacle data in every flight mode while **Depth** is on, except while fly follow or fly to here
runs. NOMAD does not write the parameters.
While NOMAD scans, the **Depth** tooltip shows a missing or wrong parameter and points to the fly follow preflight.
Otherwise it shows that ArduPilot avoidance uses the data.
NOMAD sends the data only while the video runs with **Depth** on.

ArduCopter applies this simple avoidance in LOITER (pilot sticks) and to GUIDED velocity setpoints.
It does not apply it in FOLLOW mode. GUIDED position targets ("Fly to here") need `OA_TYPE` = 1 and
`GUID_OPTIONS` bit 6 (64) to go around obstacles (see the table below).
In Mission Planner's bundled ArduCopter 4.8.0 SITL with these values:

- GUIDED: a 3 m/s setpoint stopped 2.8 m short of a 25 m obstacle.
- LOITER: with the pitch stick held forward, the copter stopped 3.7 m short of the same obstacle.
- With clear sectors, both flights went past it.
- GUIDED position target 50 m north ("Fly to here"), with a pole at 25 m: with `OA_TYPE` = 1 and
  `GUID_OPTIONS` = 64, the copter passed the pole and reached the target. With `OA_TYPE` = 0, it flew 0.2 m
  from the pole. On ArduCopter 4.7.3 at `WP_SPD` = 3 m/s, it passed the pole 6.6 m away.
- Other firmware versions are not checked.

Avoidance acts only on confirmed obstacles that the camera saw in the last 10 s. The space behind and beside the
aircraft is unknown, so a sideways or backward stick has no protection. A camera that points down sees few
obstacles ahead.

"Fly to here" near trees needs a speed limit. GUIDED position targets get BendyRuler steering, but no braking.
BendyRuler checks only about 20 m ahead (`OA_BR_LOOKAHEAD` + `OA_MARGIN_MAX`). When it finds no bearing with
`OA_MARGIN_MAX` clear, it takes its best bearing anyway. The aircraft then flies away from the target and turns
back, or passes too near a trunk.

The SITL `forest` case (ArduCopter 4.7.3) sends a target 80 m north past a 30 m wide band of about 90 trunks.
A run fails when the aircraft passes nearer than 0.35 m to a trunk. In the passed runs, the aircraft flew around
the band, 21–34 m from the straight line. It did not fly between the trunks. Each setting flew 5 corridors 3 times:

| Setting | Passed | Path length / straight line |
|---|---|---|
| `WP_SPD` 5 m/s | 5 of 15 | Up to 3.6 |
| `WP_SPD` 5 m/s, `OA_DB_BEAM_WIDTH` 2.5 | 9 of 15 | Up to 2.1 |
| `WP_SPD` 5 m/s, `OA_MARGIN_MAX` 2, 3 or 4 | 3–6 of 15 | Up to 2.5 |
| `WP_SPD` 5 m/s, `OA_BR_LOOKAHEAD` 8 | 10 of 15 | Up to 3.1 |
| `WP_SPD` 3 m/s, true sectors | 29 of 30, with 5 new corridors | Up to 1.8 |
| `WP_SPD` 3 m/s, camera model | 75 of 75, also with 300–500 ms delay, 2 Hz scans and 5 new corridors | Up to 1.6 |

At 3 m/s, `OA_DB_BEAM_WIDTH` 2.5 gave the same result as the default. With the camera model, the nearest trunk
was 3.9 m or more.

`forest-open` puts 60 m of open ground before the band and the target 200 m north. `forest-walled` puts walls
beside the band and behind the start, so the aircraft must fly between the trunks.

| Case and setting | Passed | Time |
|---|---|---|
| `forest`, `WP_SPD` 10 m/s | 4 of 10 (true sectors and camera model) | — |
| `forest-open`, `WP_SPD` 3 m/s | 5 of 5 | 73–75 s |
| `forest-open`, `WP_SPD` 10 m/s, `OA_SPD_NEAR` 3 m/s | 25 of 25: true sectors, camera model with 300 ms and 500 ms delay, 2 Hz scans | 55–65 s |
| `forest-open`, same, default `OA_*` values, levelled 3D points (`--points`) | 10 of 10 (true positions) | 55–58 s |
| `forest-walled`, every setting tried | 0 of 72 | — |

The SITL build applies `ardupilot-oa-speed-limit.patch`. It adds `OA_SPD_NEAR` and `OA_SPD_VIEW`. The aircraft
slows to `OA_SPD_NEAR` before it is closer than the BendyRuler planning distance to a proximity return ahead.
With no return ahead, the limit uses a return at the sensor range (40 m for NOMAD Depth). The limit is
`OA_SPD_NEAR` when proximity data stops, or when the course is more than `OA_SPD_VIEW` from the nose.
With `OA_SPD_NEAR` 3 m/s and the 40 m range, the aircraft flew about 7 m/s in the open. When `OBSTACLE_DISTANCE`
stopped, it slowed from 6.3 to 2.5 m/s, and it flew 6.3 m/s again when the data came back.
With `OA_SPD_NEAR` 0 (the default), the default cases and the `forest` case gave the same results as before.
The simulation scenarios set `WP_SPD` 10, `OA_SPD_NEAR` 3 and `OA_SPD_VIEW` 35 for the 90-degree camera.

In `forest-walled`, BendyRuler did not fly between the trunks. ArduPilot stores each depth sector as a circle with
a radius of distance × tan(`OA_DB_BEAM_WIDTH`): 1.7 m at 20 m with the default 5 degrees. The trunks then look
like one wall, and the aircraft stays in the open. With `OA_DB_BEAM_WIDTH` 1 and `OA_MARGIN_MAX` 1, it flew
between the trunks but hit 1–11 trunks in each run. With larger margins or 2 m/s, it did not enter.
ArduPilot also stops adding obstacles when its database holds `OA_DB_SIZE` items (default 100).
Points without height (body down 0) also hit trunks: ArduPilot put them below the path when the copter pitched.
Levelled 3D points with `OA_DB_BEAM_WIDTH` 1, `OA_DB_RADIUS_MIN` 0.5 and `OA_DB_SIZE` 1000 stopped most hits.
The copter then stayed at the edge of the trunks for 150 s with each `OA_BR_LOOKAHEAD` (5, 8, 15 m) and
`OA_MARGIN_MAX` (1–2 m): 0 of 16. BendyRuler tests only straight segments and plans once each second.

Without these patches, set `WP_SPD` to 3 m/s near trees (`WPNAV_SPEED` 300 cm/s before ArduCopter 4.7). It also
limits AUTO and RTL speed. Keep the other `OA_*` values at their defaults.
In the patched SITL, `MAV_CMD_DO_CHANGE_SPEED` in GUIDED replaces `WP_SPD` until the aircraft leaves GUIDED.
These results use a model of the camera, not the rendered depth pipeline, and the SITL quadcopter.
Check a larger or heavier aircraft in SITL with its own parameters first.

Unpatched ArduCopter 4.7.3 keeps the speed that a GUIDED position target had when the leg started.
A `WP_SPD` change or `MAV_CMD_DO_CHANGE_SPEED` during "Fly to here" does not change the speed.
The SITL build applies `ardupilot-guided-wpnav-speed.patch`. With this patch, `MAV_CMD_DO_CHANGE_SPEED` changes
the GUIDED speed when `GUID_OPTIONS` includes 64. The speed stays until the aircraft leaves GUIDED, as in AUTO.
In SITL, the copter slowed from 6 to 3 m/s in about 4 s (18 m) and kept 3 m/s for a new target.
At 3 m/s, a new GUIDED target slowed the copter for about 2 s without a speed change.
Flight controllers with stock firmware do not have these patches. In AUTO, `MAV_CMD_DO_CHANGE_SPEED` slowed
the copter from 10 to 3 m/s in about 5 s (35 m) without a patch. ArduPilot stores a sector that the camera saw
clear and a sector that it did not see in the same way, so an onboard script cannot know that the path ahead is
clear.

The `blind-turn` case puts a trunk 28 m along a direction that the camera has not seen. Depth scans continue
while the aircraft turns, so the aircraft passed the trunk 6.8–7.7 m away at 3, 5, 7 and 10 m/s.

The same SITL compared other ArduPilot-owned ways to follow a target moving at 5 m/s with a pole in the path:

| ArduPilot path | Motion | Pole |
|---|---|---|
| GUIDED velocity setpoints (NOMAD fly follow) | Smooth | Stops before it |
| FOLLOW mode (`FOLL_*`), target sent as `GLOBAL_POSITION_INT` | Smooth, 5 m/s | Flies through it |
| GUIDED position targets | Smooth, 5 m/s | Flies through it |
| GUIDED position targets with `GUID_OPTIONS` 64 and `OA_TYPE` 1 (BendyRuler) | 0.06 m/s; each new target restarts the path | Goes around it |

### Obstacle avoidance during NOMAD commands

During fly follow and fly to here, NOMAD's planner is the only obstacle avoidance on NOMAD's setpoints.
NOMAD sends ArduPilot no `OBSTACLE_DISTANCE_3D` then. A hold inside these commands counts too.
This applies to all video windows. A close of the pop-out window ends its video, **Depth**, fly follow and fly to here.
The NOMAD notifications then show how the command ended. If no hold went out, a red alert tells you to take over by
radio if the aircraft flies on.
NOMAD sends a zero-velocity setpoint for the hold. ArduCopter keeps it, and after `GUID_TIMEOUT` it stops and holds.
Some holds end the command after 3 s (no target, no fresh obstacle scan). Others last until the cause clears or the
operator stops: inside the standoff, no path in the camera view, or no clear turn. When there is no path in the camera
view, NOMAD does not fly where the camera does not look. Stop the command and fly around the obstacle by hand.
At the start, NOMAD stops the points and then waits 2.5 s after the last point before the first setpoint.
It sends nothing in this time: no zero-velocity setpoint either. The status and the badge show
"waiting N s for ArduPilot to clear NOMAD's points". This occurs at each start, also right after a stop.
A stop in this time ends the command with its one zero-velocity setpoint, as any stop does.
When the command ends, NOMAD first writes the [stop hold](#end-of-a-nomad-command), if one is due.
Then it sends the remembered points on the next video frame.
ArduPilot avoidance then brakes for whatever follows: LOITER, a pilot mode or a Mission Planner command.
NOMAD does not send "clear" data. ArduPilot gets true points or no points.

The reason: in ArduCopter 4.7.3 SITL, the two avoidance systems together were worse than NOMAD's planner alone.
With `AVOID_MARGIN` 5, ArduPilot held the aircraft at forest gaps (2 of 10 and 0 of 10 reached).
With 2, its move back from obstacles pushed the aircraft into other trunks (6 and 7 runs with a collision).
See [NOMAD fly to here](#nomad-fly-to-here) for the tables.

The trade-off:

- During NOMAD commands, ArduPilot does not brake for NOMAD's mapped obstacles.
- The protections are the stop rule and the `GUID_TIMEOUT` hold. If NOMAD or the link stops, ArduCopter flies the
  last setpoint for `GUID_TIMEOUT` and then stops.
- Space that the camera has not seen and objects that Depth has not mapped are not covered.
- A proximity sensor that NOMAD does not control (`PRX*_TYPE` not 0 or 2) still acts. ArduPilot then brakes at
  `AVOID_MARGIN` during NOMAD commands, and narrow gaps hold. The preflight shows a warning.
- Another MAVLink source of proximity data, for example a companion computer, also acts. The parameters do not
  show it, so the preflight cannot warn. Do not use one with fly follow or fly to here.
- There is no flight test on the actual aircraft. The results below are SITL results.

The status shows the division. While NOMAD commands, a second badge line on the video and the **Fly follow**
tooltip show "NOMAD planner avoids; no points to ArduPilot".

ArduCopter 4.7.3 SITL (2026-12-11, `PRX1_TYPE` 2, `AVOID_ENABLE` 7, `AVOID_MARGIN` 5, `GUID_TIMEOUT` 0.5 s,
`scripts/simulation/planner_authority_sitl.py`). A 1 m pole is 25 m north of the hover point:

| Case | Result |
|---|---|
| Points stop in flight | Proximity health (`SYS_STATUS`) false after 0.41 s to 0.48 s. No `STATUSTEXT`, no mode change, no failsafe |
| Points stop while avoidance holds a 3 m/s setpoint, no move back (`AVOID_BACKUP_SPD` 0) | The aircraft started to move 1.5 s after the last point and passed 0.3 m/s at 1.8 s |
| The same, with the default move back from the pole (`AVOID_BACKUP_SPD` 0.75) | The move back at 0.8 m/s went on for 1.8 s after the last point. The aircraft moved forward 2.4 s after it |
| Start 2.5 m from the pole with its points in ArduPilot, 3 m/s north-east, no wait | The aircraft moved after 0.70 s and reached 2.7 m/s after 3.1 s (1.8 s without the move back). Nearest pole surface 1.73 m |
| The same with the 2.5 s wait (5 runs) | No move back. The aircraft moved 0.70 s after the first setpoint and reached 2.7 m/s after 1.71 s. Nearest pole surface 1.59 m |
| Start right after NOMAD's stop hold (a zero-velocity setpoint), no wait (5 runs) | The aircraft moved back 1.41 m before the start and 1.67 m after the first setpoint |
| The same with the 2.5 s wait (5 runs) | The move back of 1.66 m occurred in the wait. 0.03 m more after the first setpoint |
| The 2.5 s wait with zero-velocity setpoints in it (3 runs) | The setpoints caused a move back of 1.03 m in the wait |
| Land and disarm without points | `PreArm: PRX1: No Data`. Arming failed with `Arm: PRX1: No Data` until a batch came; the empty batch then armed |
| Stop at 12 m from the pole, points again at once, LOITER with the stick forward | Proximity healthy 0.16 s after the first batch. The aircraft stopped 3.5 m before the pole surface |
| The same with points all the time (reference) | Stopped 3.1 m before the pole surface |
| The pilot selects LOITER, points again 1 s later (next heartbeat) | Stopped 2.6 m before the pole surface |

Thus ArduPilot acts on the last points for about 1.5 s after they stop.
Inside `AVOID_MARGIN`, it also moves the aircraft back from an obstacle at `AVOID_BACKUP_SPD` for up to 1.8 s.
It does this only against a velocity setpoint, also a zero one. It does not do it in a GUIDED position hold.
The stop rule does not model this move back, and the camera has not seen the space behind the aircraft.
The 2.5 s wait at the start keeps this move back out of NOMAD's command. It covers the 1.8 s with 0.7 s of margin.
After a NOMAD stop hold, ArduPilot can still move the aircraft back in the wait. That is ArduPilot avoidance on
NOMAD's stop hold, before NOMAD commands motion.
NOMAD sends again after a pilot mode change only when Mission Planner gets the next heartbeat, often 1 s later.
With `PRX1_TYPE` 2, the aircraft cannot arm without NOMAD's data. NOMAD sends it while it does not command, so
arming is as before: turn on **Depth** before you arm.

#### End of a NOMAD command

When fly follow or fly to here ends, NOMAD sends no more velocities and writes one zero-velocity setpoint (the hold).
It does this only when the newest heartbeat says that the aircraft is an armed ArduCopter in GUIDED.
The operator stop, a lost target, a video end, a fault, **Save** in Settings and the exit of Mission Planner all do this.

- **Exit:** Mission Planner closes the link after NOMAD exits. NOMAD waits up to 500 ms for the hold.
  In this time, it keeps the link open for 100 ms after the write, because a link that closes at once can lose the hold.
- **Another aircraft or link:** the hold goes to the aircraft that NOMAD commanded, if its own link is still open.
- **Pilot mode change or disarm:** NOMAD sends nothing.
- **Error in NOMAD:** if fly to here did not start, a notification tells "did not start". NOMAD sends no velocity for it.
  The notification also tells if an earlier fly to here was stopped with its hold, or continues. An error in the update of a
  running command, or in the video view, ends the command. A notification gives the error and what the aircraft got.
- **Lost heartbeat:** after 3.5 s without a heartbeat, NOMAD ends the command, sends the hold and shows a red alert.
  Mission Planner reads no heartbeat while a write to a link is stalled. Thus an old heartbeat does not show that the
  pilot has the aircraft.
- **Stalled link:** the hold waits. NOMAD checks the newest heartbeat again when the link is free.
  After 1 s of waiting, it shows a red alert.
- **Fly To Here of Mission Planner, or a guided target of another station that Mission Planner hears:** it takes the
  aircraft from NOMAD. NOMAD ends its command and sends no velocity and no hold after it. This includes **Go to
  location** of QGroundControl. NOMAD does not know if ArduPilot refused the target.
  If NOMAD does not see the target of Mission Planner go out in 0.2 s, it sends the hold. A later target still wins.
  The time that a write holds the link does not count.
- **Fly To Here on another link of the same aircraft:** if the hold still waits, for example on a link that hangs, it does
  not go out. NOMAD shows a red alert, because the target can be for a different aircraft with the same system number.
  Before the end of the command, such a target changes nothing.
- **Disconnect or lost link:** a hold is not possible. The aircraft stops after `GUID_TIMEOUT`.

A red alert "Take over by radio if it flies on" shows when the aircraft can fly on: the heartbeat is old, the hold waits
for more than 1 s, no hold went out, or NOMAD did not see a new target of Mission Planner go out.
If a guided target came at about the same time as the hold, the alert is a warning: "Check the new target".
It is a toast, a row in the Dashboard and, with audio alerts on, speech.
There is no alert when the pilot, Mission Planner or another station has the aircraft, or before the first velocity.
If the hold goes out after the alert, or one of them takes the aircraft, the toast closes and the row shows the final
status.
After an error of NOMAD, there is always a notification. It is a warning when the aircraft has the hold or when it did not
move.
When Mission Planner exits, you normally do not see or hear this alert, because NOMAD closes at the same time.
The NOMAD log has the status.

Limits of the hold:

- ArduCopter also accepts the hold in AUTO while a mission item lets a computer guide the aircraft (`NAV_GUIDED_ENABLE`
  or `NAV_SCRIPT_TIME`), and in FOLLOW, GUIDED_NOGPS and AVOID_ADSB. With an old heartbeat, NOMAD does not know that the
  pilot selected one of these modes. The hold can then disturb that flight. In LOITER, ALT_HOLD, RTL, LAND and the other
  modes, ArduCopter ignores the hold.
- NOMAD does not see each command of another ground station, and it ignores `SET_POSITION_TARGET_LOCAL_NED` of another
  station. The hold then stops that flight. Each `SET_POSITION_TARGET_GLOBAL_INT` counts, also with only a velocity.
- A station that repeats its guided target, for example each second, ends each NOMAD command at its next target.
- NOMAD watches the links that were open at the start of the command.
- If a different write holds the link at the end of the command, NOMAD waits 20 ms for the report of a target. It waits
  again while it finds the link held. All these waits together are at most 0.25 s, plus the time that the link is held.
  For example, during a parameter download the hold can go out that much later.
- At the exit, the time that the link is held counts in the 0.25 s. The exit still waits 500 ms at most. If the link is
  held for longer than that, the hold can be lost.
- On UDP, Mission Planner hides send errors. NOMAD then says that Mission Planner has the aircraft, also when its target
  was lost.
- The check and the write are two steps. If Mission Planner sends a target between them, a NOMAD setpoint can follow it.
  The aircraft then holds, or flies the last velocity for `GUID_TIMEOUT` and holds. Send the target again.

The status shows the result:

| Status | Meaning |
|---|---|
| "sending a zero-velocity setpoint" | The hold waits for the link |
| "zero-velocity setpoint written to the link" | The write ended without an error. The aircraft does not acknowledge it. On UDP, Mission Planner hides send errors, so the hold can be lost |
| "zero-velocity setpoint written to the link; the last heartbeat is N s old" | As above, but NOMAD does not know the present mode. Take over by radio if the aircraft does not stop |
| "no command sent" and the reason | The aircraft was disarmed, in a different mode or not an ArduCopter, or Mission Planner (**Fly To Here**) or another station has it |
| "no hold sent", the cause and the `GUID_TIMEOUT` value | The link was closed, or the write or its preparation failed |
| "no hold sent: Mission Planner sent a guided target to the same system number on another link" | See above. Take over by radio if the aircraft flies on |
| "A guided target came at about the same time as this hold" | The target came from Mission Planner or another station. The hold possibly stopped that flight. Send the target again if the aircraft does not fly to it |
| "NOMAD did not see the new target of Mission Planner go out" | Mission Planner possibly could not send its target. NOMAD sent the hold. Send the target again if the aircraft does not fly to it |

Distance that the aircraft flew after NOMAD stopped sending setpoints, straight and level (SITL, measured):

| Speed | `GUID_TIMEOUT` 0.5 s | `GUID_TIMEOUT` 3 s |
|---|---|---|
| 3 m/s | 4.6 m in 2.4 s | 12.1 m in 4.9 s |
| 5 m/s | 9.7 m in 3.4 s | 22.2 m in 5.9 s |

With the stop hold, the aircraft flew 7.1 m in 4.1 s from 5 m/s (`GUID_TIMEOUT` 3 s, 3 SITL runs of
`planner_authority_sitl.py end`, 2026-12-22). Without the hold, it flew 22.1 m in 5.9 s in the same test.

The stop rule's slowest response bounds each value in the table.
Calculated (speed × `GUID_TIMEOUT` plus the Slowest stop), it gives 5.9 m, 11.9 m, 13.4 m and 24.4 m.

### 3D map

While **Depth** is on, NOMAD keeps two maps in east, north and up metres from HOME.
Poses come from the autopilot and the gimbal; there is no visual SLAM. With RTK, the pose error is centimetres.

The obstacle memory holds what ArduPilot gets:

- Cells are 1 m wide. A cell holds the mean position of its hits and the highest obstacle point.
- A cell is confirmed when 3 of the last 10 scans hit it or a cell next to it. The 3 scans must be within 2 s, and
  the first and the last must be 0.1 s or more apart.
- The map follows what the camera sees now. When 3 scans in a row, 0.4 s or more apart, see through a cell to
  something farther,
  and do not hit it, NOMAD removes the cell. A person or deer that moves away leaves no old obstacle.
  The camera must look at the place of the hits, to 4°. A trunk beside the view stays in the map.
  Confirmation needs only 0.1 s, but removal needs 0.4 s, as at 5 Hz. With 0.1 s at 30 Hz, the planner
  benchmark lost real trunks near the aircraft much more often (see [Path planner benchmark](#path-planner-benchmark)).
- ArduPilot gets a confirmed cell for 10 s after its last confirmation.
  ArduPilot then still brakes for an obstacle just after it leaves the camera view, and a false one goes soon.
- The map keeps every other confirmed cell until **Clear**. Cells older than 10 s show in grey.
- The memory holds 100,000 cells at most. When it is full, NOMAD first forgets hits that did not confirm.
  Then it removes the tenth of the cells farthest from the aircraft, so a new near obstacle always gets a cell.
- Scans taken while the view turns faster than 15°/s add hits, so the camera is not blind in a turn.
  They do not remove cells: a small pose error moves far points, and a misplaced ray must not erase an obstacle.
- A new HOME, autopilot reboot or connection starts a new memory.

ArduPilot marks proximity unhealthy when no data comes for 0.5 s, and one depth frame can take longer.
NOMAD sends the confirmed obstacles every 0.2 s at the current pose, also between depth frames.
It stops when the depth model gives no frame for 2 s, so ArduPilot then sees the data stop.

The ground grid is for viewing only:

- Ground cells within 60 m mark 2 m tiles as open ground.
- Each tile is drawn at the ground height that the autopilot reports. Depth from one camera cannot measure
  hills, so the map shows where the camera saw open ground, not the shape of the ground.

Click the globe icon to open the 3D map. The aircraft, its trail (a faint line) and its camera view move live.

| View | Shows |
|---|---|
| **Orbit** | The scene around the aircraft. Drag to turn and use the wheel to zoom. |
| **Camera view** | The map from the gimbal camera pose, with the camera field of view |

- **Obstacles**: the confirmed cells, as columns from the ground. Colours show height above HOME for the
  cells that ArduPilot gets now. Grey cells are older; ArduPilot no longer gets them.
- **Ground**: the open-ground tiles.
- **Save obstacles** writes every confirmed cell as a PLY point cloud. **Clear** forgets the obstacles, the ground and the trail.

In the wildlife and forest scenarios, `python scripts/simulation/score_map.py <map.ply> <run>/session.json` compares
the saved obstacle map with the true tree and boulder positions.

The map does not unlock backward or sideways flight. Its accuracy on real camera frames is not measured.

### Fly follow

1. Select and verify a ground target. Click **Start tracking** so that the gimbal follows it.
2. In Mission Planner, arm the aircraft and select GUIDED at a safe altitude.
3. Choose a standoff (15, 30, 60 or 100 m) and click **Fly follow**.

#### Fly follow preflight

The mark to the right of **Fly follow** shows the preflight state before you start:

| Mark | Meaning |
|---|---|
| ✓ (green) | All checks pass. |
| ✗ (red) | One or more checks fail. |
| ? (grey) | No check fails, but NOMAD has not received a value. |

Click the mark to open the **Fly follow preflight** card. It shows each check in this order:
gimbal tracking, camera calibration, **Depth**, depth scan rate (one depth frame every 0.25 s or less),
aircraft link, vehicle (ArduCopter), armed, flight mode (GUIDED) and `GUID_TIMEOUT` (0.1 s to 30 s; set 0.5 s).
`GUID_TIMEOUT` is the backstop when NOMAD or the link stops.
Then come warnings, marked ! (amber). A warning never blocks the start:

- Obstacle avoidance: "During fly follow and fly to here, NOMAD's planner is the only obstacle avoidance.
  ArduPilot avoidance acts when NOMAD does not command." This warning is always there.
- Camera delay, when it is not measured, or when you must measure it again. The button then shows "Check" and not
  "Ready". A camera delay of 500 ms or more blocks the start, because fly follow and fly to here do not use pictures
  that are older than 0.5 s.
- `PRX1_TYPE` (2) and `AVOID_ENABLE` (bit 1, value 2), when not set: ArduPilot brakes for NOMAD's obstacle points
  when you fly manually only with these values.
- Other proximity sensor, when a `PRX*_TYPE` is not 0 or 2: ArduPilot also brakes at its own margin during NOMAD
  commands, and narrow gaps will hold.
- Position reports, when they come too seldom or too late: "Positions come 2 times each second, 0.3 s late: NOMAD will
  stop often. Increase the Position rate in Mission Planner." NOMAD measures them while **Depth** is on. It shows this
  warning when a command would hold for more than 10% of the time. The warning comes about 7 s after you turn on
  **Depth**, because NOMAD first asks for faster reports. During a command, a hold shows the same text.

Each row shows the current value (**Now**) and the required value (**Needs**). A row that does not pass shows its fix.
The flight mode shows the ArduCopter mode name, for example LOITER.
The card is never taller than half the video. If the rows do not fit, scroll the card.
"Not received" means that Mission Planner does not have the parameter yet. Refresh the parameters.
The **Fly follow** tooltip shows "Ready" or "Blocked:" and the first fix.
When you click **Fly follow** and a check fails, NOMAD shows this first fix and does not start.
NOMAD does not write ArduPilot parameters. Set them in the Mission Planner parameter page.
The card updates every 0.5 s. It does not check the altitude, the obstacle scan or the measured target.
Fly follow holds or stops for these conditions after it starts (see below).

NOMAD projects the bottom centre of the tracked box onto the ground with the camera pose and altitude.
This point is where the target touches the ground. The box centre is higher, so its ray lands behind the target.
It sends GUIDED velocity setpoints at up to 10 Hz, at 5 m/s at most.
The **Fly follow** tooltip shows the target range, the standoff and the commanded speed.
NOMAD moves the aircraft only forward, inside the camera view less 5° on each side.
This view has the heading of the video frame and starts at the present place of the aircraft. After a sideways drift,
the camera has not seen a strip at one edge of it. With a drift of 2.5 m, this strip is up to 20 m long.
The one exception is the move away from a point seen late, described below.
The camera has not seen the space behind or beside the aircraft. A backward command becomes a hold.
When the target is closer than the standoff, the aircraft holds and keeps facing it.
The status bar then shows "Holding position, yaw only" with the target range and the standoff.
With each setpoint, NOMAD plans a path to the standoff point around the confirmed obstacles within 30 m.
The path, the range and the height start where the aircraft is now. This is the newest position report plus its
velocity for its age. The pose of the video frame can be 0.5 s old, or 2.5 m behind at 5 m/s. Thus NOMAD takes only the
heading of the camera view from it.

The age of a position report includes the delay of the telemetry link:

- NOMAD asks the autopilot for its clock with `TIMESYNC`, one time each second while a video plays.
- One slow answer makes the age of the position too large for some seconds. NOMAD compares it with the fastest answer of
  the last 10 s. The aircraft must be able to stop clear for each age between the largest and the smallest one.
- The age is an upper limit. It is the true age plus the time that a message needs from NOMAD to the aircraft. If this
  time becomes longer, the age shows it after 1 s to 2 s. Until then, the stop rule expects a brake too early. If it
  becomes shorter after more than 10 s, the next answer shows it, also after about 1 s.
- Fly to here and fly follow do not start when the newest position is more than 0.65 s old. The text shows the cause.
- With an older position the aircraft flies slower: at most 5 m/s at 0.35 s, 3.5 m/s at 0.5 s and 2 m/s at 0.65 s.
  Below 0.35 s, it flies at most 1.75 m in the age of the position (17.5 m/s at 0.1 s).
- During a command, a position more than 0.65 s old gives a hold. The aircraft goes on with the next report that is new enough.
  Fly to here stops after 3 s of holds.
- Without an answer from the clock for 10 s, NOMAD cannot measure the delay. Then the commands hold or do not start.

The aircraft and gimbal pose of a video frame uses the same clock. Each report counts from the
time at which the autopilot made it, not from its arrival. With the arrival time, a delay of 0.25 s puts a trunk on the
map 1.25 m from its place at 5 m/s. NOMAD takes the two ways of the link as equally long. If they are not, the error is
half of the difference. Without the clock there is no pose: the **Depth** tooltip shows the cause, the map gets no new
obstacles, and the commands hold with this cause. If the clock comes back within 3 s, the command goes on. After 3 s it
stops, and it does not start again by itself.

While **Depth** is on, NOMAD asks the autopilot for position and attitude reports at 10 Hz. It does not ask if they
already come that fast. It asks 3 times at most for each connection, aircraft and autopilot start, and again after a
break of 2 s in the reports. Turn on **Depth** before you arm, about 10 s before you start a command.
The faster reports use about 0.7 kB/s of the link. When you turn off **Depth**, change the aircraft or close Mission
Planner, the rates of Mission Planner come back. If this one message is lost, the aircraft keeps 10 Hz until
it restarts. With fewer reports, the aircraft makes short holds. This table shows how much of the time a command holds.
The delay is the way down plus the way up, and each report needs 0 s to 0.2 s more (calculated, 2026-12-23):

| Position rate | 0.1 s delay | 0.2 s delay | 0.3 s delay | 0.4 s delay | 0.5 s delay |
|---|---|---|---|---|---|
| 2 Hz | 7% | 24% | 44% | 64% | 84% |
| 4 Hz | 0% | 0% | 9% | 38% | 76% |
| 5 Hz | 0% | 0% | 0% | 18% | 60% |
| 10 Hz | 0% | 0% | 0% | 0% | 30% |

The path keeps 1 m from each obstacle point and prefers the middle of a gap.
The aircraft itself can pass nearer (0.38 m from a trunk surface in the benchmark below).
The path stays inside the camera view. If no such path exists, the aircraft holds.
If the straight line is clear, NOMAD does not change the command.
Otherwise the aircraft flies toward the path point 1 s ahead and slows before turns.
Then NOMAD applies the stop rule. It sends a command only if the aircraft can still stop after it without
coming nearer than 1 m to a mapped obstacle point. The rollout starts from the reported position, velocity and
acceleration, at the time of the position report. It replays the setpoints that NOMAD wrote to the link and that
ArduCopter has not yet applied. Then it flies this command for `GUID_TIMEOUT`, because ArduCopter keeps a setpoint
that long if NOMAD or the link stops. Then it stops. It uses four responses and the segments between them:

| Response | Delay | Time constant | Acceleration | Jerk | Stop from 3 m/s | Stop from 5 m/s |
|---|---|---|---|---|---|---|
| Fastest (margin) | 0 s | 0.2 s | 6 m/s² | 9 m/s³ | 1.6 m | 3.6 m |
| Fast (SITL bound) | 0.04 s | 0.28 s | 4.6 m/s² | 6.6 m/s³ | 2.1 m | 4.6 m |
| ArduCopter 4.6 SITL, measured | — | — | — | — | 3.1 m | 7.1 m |
| Slow (SITL bound) | 0.28 s | 0.48 s | 2.7 m/s² | 5.6 m/s³ | 3.5 m | 7.5 m |
| Slowest (margin) | 0.4 s | 0.6 s | 2.2 m/s² | 4 m/s³ | 4.4 m | 9.4 m |

Fast and Slow come from 140 SITL stops after random setpoints at 10 Hz (turns of up to 120°, brakes, full speed).
Each logged stop stayed within 0.36 m of the segments between the responses. In the run held out of the fit,
it was 0.34 m. Fastest and Slowest are margins for a real aircraft that differs from SITL.
Fly follow needs the `GUID_TIMEOUT` parameter. A short timeout lets the aircraft fly faster near trunks:

1. Set `GUID_TIMEOUT` to 0.5 (the ArduCopter default is 3).
2. Refresh the parameters in Mission Planner before you click **Fly follow**.

If no command of 1, 3/4, 1/2 or 1/4 of the speed passes, the aircraft stops.
Inside 1 m of a point seen late, the aircraft first moves straight away from it at 1 m/s.
The video shows the plan. The blue band on the ground is the path, 2 m wide.
A solid red column is a mapped obstacle within 3 m of the path. A dashed amber column is another mapped obstacle.
A column fades as its cell gets older: full colour when the camera saw it now, about 35 % after 10 s.
The range is the nearer of the ground-ray range and the depth range at the centre of the tracked box.
The **Fly follow** tooltip shows both. A hold or a stop also shows its reason in the status bar.
While fly follow is on, a badge at the top centre of the video shows its state.
It is not in a corner, because propellers often show there. The badge shows:
**STARTING:** and the wait, **FOLLOWING**, **PREDICTING** or **HOLDING:** and the reason.
The **Stop fly follow** button is blue.
A second line under the badge shows "NOMAD planner avoids; no points to ArduPilot".
The aircraft holds its altitude and turns to face the target. Bearing changes under 5° are ignored.
The turn rate is 70% of **Settings → Video → Tracking rate**, and 30°/s at most.
The first turn also starts from the aircraft heading at this rate.
The gimbal counters the aircraft turn from the same rate, so it keeps up and keeps the rest to center the target.
At the default tracking rate of 10°/s, the aircraft turns at 7°/s.

The velocity closes the standoff error at 0.5 m/s per metre and adds the measured target speed.
NOMAD measures the target speed as the slope of its ground positions over the last 2 s.
It uses no target speed for the first 1.8 s after it finds the target.

Fly follow supports ArduCopter only. It needs active gimbal tracking, a calibrated camera and fresh telemetry.
It also needs **Depth** on with one depth frame every 0.25 s or less (an NVIDIA GPU; CPU depth is too slow),
and `GUID_TIMEOUT`. While it runs, NOMAD sends ArduPilot no obstacle points.
NOMAD sends motion only while the frame of the last obstacle scan is less than 1 s old. NOMAD counts the age from
the capture time: the receipt time less the **Camera delay** of the video profile. The same applies to the 2 s age
limit of a depth frame and the 0.5 s age limit of a tracking sample for fly follow.
On a slow link, NOMAD sends only the newest setpoint and the newest obstacle batch.
A newer one replaces one that waits. A setpoint waits for one message at most.
The gimbal pose is the reported attitude (`GIMBAL_DEVICE_ATTITUDE_STATUS`) if the gimbal sends one.
If not, NOMAD uses the requested angles.
It uses a demand only after the gimbal can be there.
See [How depth becomes obstacle distance](#how-depth-becomes-obstacle-distance).

| Event | Response |
|---|---|
| Moving target (0.6 m/s or more) unverified or hidden, for up to 4 s and 25 m, with a current sample | Follows the predicted position: last position plus last velocity. All other checks stay. The status bar shows "Following prediction" |
| Slow target unverified, sample older than 0.5 s, projection invalid, or a prediction stopped by its 25 m limit | One zero-velocity hold at once, then no setpoints. ArduCopter acts on a setpoint about 0.5 s later, so the next fresh command replaces a short hold |
| The tracked position jumps farther than a 15 m/s target can move, plus 3 m or 20% of the range | NOMAD ignores that sample: the target is not measured. The status bar shows "target position jumped". The rows above and the 3 s stop apply. The first position after **Fly follow** starts is always used |
| No obstacle scan for 1 s (Depth off, no level ground or no pose) | Zero-velocity hold; stops after 3 s without a target measurement |
| The obstacle memory has no scan for this HOME and link (new HOME, reboot, new link or **Clear**) | Zero-velocity hold until the next scan. The planner and the stop rule need that scan |
| No measured target for 3 s (4 s when following a prediction) | Fly follow stops. It sends one zero-velocity hold if the aircraft is still armed in GUIDED |
| **Stop fly follow**, gimbal tracking stopped or retired, new selection, video stopped | One zero-velocity hold if the aircraft is still armed in GUIDED. The status shows the [result](#end-of-a-nomad-command) |
| A software fault in the fly follow update | Fly follow stops, with one zero-velocity hold under the same condition. A notification and the log show the fault. Video, gimbal tracking and depth continue, and NOMAD sends the obstacle points to ArduPilot again |
| Gimbal tracking paused (target searching) | The gimbal holds. Fly follow predicts or holds as above, and resumes on the same verified target |
| Pilot changes mode or disarms (seen at the next heartbeat) | Fly follow stops and sends nothing |
| The operator selects another aircraft or link | Fly follow stops. The old aircraft gets one zero-velocity hold if its link is open and it is still armed in GUIDED |
| Mission Planner closes, or **Save** in Settings | Fly follow stops with one zero-velocity hold under the same condition. Settings does not open during fly follow |
| Disconnect | Fly follow stops. No hold is possible; `GUID_TIMEOUT` stops the aircraft |
| No setpoint (NOMAD stalls or the link drops) | ArduPilot's guided timeout stops the aircraft. ArduPilot gets no obstacle points then, so it does not brake for obstacles. In SITL at 5 m/s it flew 9.7 m before it stopped (`GUID_TIMEOUT` 0.5 s; 22.2 m with 3 s) |

The pilot can take control at any time with an RC mode change. The ground position is an estimate.
It assumes flat ground at the ground-prediction height and the camera delay in the profile.
The physical standoff, avoidance and timeout response need flight tests on the actual aircraft.

#### Path planner benchmark

`pixi run test-plugin-video -Filter "path planner"` runs the planner cases and a closed-loop benchmark.
The benchmark flies fly follow through seeded trunk corridors, 30 m wide, to a target 90 m north.
A trunk always blocks the straight line. Trunks are at least 3 m apart.
In the walled case, walls close both sides and the start.
A synthetic camera (90° view, 4 Hz, 40 m) feeds the obstacle memory 0.3 s or 0.5 s late.
The camera heading comes from a frame that is 0.5 s old. This is the oldest frame that NOMAD accepts.
In the "10 Hz" rows, a position report comes each 0.1 s. The number is the delay down plus up. These rows must arrive.
In the "old report" rows, a position report comes each 0.5 s and is 0.5 s late, thus 0.5 s to 0.95 s old.
In the "late link" rows, the link is good for 6 s, then each report is 0.6 s late.
In the "old report" and "late link" rows, NOMAD must hold. The aircraft does not have to reach the target, but the
clearance limit is the same.
Depth is exact, or it has the error that Gazebo tier 2 measured on trunks:
−20% at 6 m to +15% at 28 m, plus 5% noise.
The real obstacle memory, follow law, planner and stop rule command the aircraft.
A collision is a pass nearer than 0.35 m to a trunk.
The oracle is the shortest path on the true trunks with 1 m clearance. No planner can fly a shorter path.

The benchmark first checks the stop rule alone. Obstacle points are fixed and the aircraft is one of the
planner's own responses. After each setpoint, a stop must still be possible. The deepest break is 0.017 m.

The model aircraft use the responses of the stop rule, a middle one, and two outside the envelope:
"faster" (no delay, 0.15 s, 7.5 m/s², 12 m/s³) and "slower" (0.5 s, 0.7 s, 1.8 m/s², 3.2 m/s³).
`GUID_TIMEOUT` is 0.5 s unless the table says 3 s. Results for 10 seeds, open and walled corridors together
(20 runs for each aircraft, 2026-12-22):

| Aircraft | Depth, delay | Reached | Collisions | Nearest trunk | Mean time |
|---|---|---|---|---|---|
| Middle | Exact, 0.3 s | 20 | 0 | 0.82 m | 21.5 s |
| Middle | Exact, 0.5 s | 20 | 0 | 0.86 m | 21.8 s |
| Middle | Error, 0.3 s | 20 | 0 | 0.91 m | 26.6 s |
| Fast, Slow | Exact, 0.3 s | 39 | 0 | 0.78 m | 22.1 s |
| Fastest, Slowest | Exact, 0.3 s | 40 | 0 | 0.69 m | 24.1 s |
| Middle, `GUID_TIMEOUT` 3 s | Exact, 0.3 s | 20 | 0 | 0.77 m | 30.0 s |
| Faster, slower (outside) | Exact, 0.3 s | 39 | 0 | 0.38 m | 26.8 s |
| Stall: NOMAD sends nothing after 4 s to 16 s | Exact, 0.3 s | — | 0 of 60 | 0.86 m | — |

Two runs did not reach the target in 120 s.
The path is 1.04 to 1.11 times the straight line. The oracle path is 1.012 times.
A plan took 8 ms on average and 14 ms at most, with other programs on the CPU. A setpoint lasts 100 ms.

The case "path planner with old poses" (set `NOMAD_PLANNER_AGE=1`) changes the age of the frame and of the position
report. Each row has the middle, fast and slow aircraft, 10 seeds, open and walled (60 runs, 2026-12-22).
"Before" is the version that measured the obstacles from the pose of the frame:

| Frame age | Report age | Reached | Collisions | Nearest trunk | Before: reached | Collisions | Nearest trunk |
|---|---|---|---|---|---|---|---|
| 0 s | 0 s | 59 | 0 | 0.80 m | 59 | 0 | 0.80 m |
| 0.2 s | 0 s | 58 | 0 | 0.80 m | 58 | 0 | 0.73 m |
| 0.3 s | 0 s | 59 | 0 | 0.71 m | 59 | 0 | 0.59 m |
| 0.4 s | 0 s | 59 | 0 | 0.70 m | 60 | 0 | 0.44 m |
| 0.5 s | 0 s | 59 | 0 | 0.78 m | 60 | 7 | −0.15 m |
| 0.5 s | 0.1 s to 0.15 s | 59 | 0 | 0.71 m | 59 | 0 | 0.52 m |
| 0.5 s | 0 s to 0.45 s | 60 | 0 | 0.53 m | 59 | 0 | 0.68 m |
| 0.5 s | 0.2 s to 0.65 s | 58 | 0 | 0.59 m | 54 | 0 | 0.77 m |
| 0.5 s | 0.5 s to 0.95 s | 59 | 0 | 0.35 m | 59 | 0 | 0.46 m |

`NOMAD_PLANNER_AGE=late` gives the reason for the speed limit with late reports. Each row has 40 seeds (240 runs,
2026-12-23). "Up" is the delay to the aircraft, "down" is the delay of its reports:

| Reports | Up, down | Reached | Collisions | Nearest trunk | Mean time | No limit: reached | Collisions | Nearest trunk | Mean time |
|---|---|---|---|---|---|---|---|---|---|
| 10 Hz | 0.2 s, 0.2 s | 232 | 0 | 0.69 m | 24.7 s | 235 | 0 | 0.45 m | 26.0 s |
| 10 Hz | 0.4 s, 0.1 s | 225 | 0 | 0.54 m | 29.7 s | 233 | 1 | −0.16 m | 27.7 s |
| 10 Hz | 0.2 s, 0.3 s | 235 | 0 | 0.53 m | 29.0 s | 235 | 3 | 0.28 m | 26.6 s |
| 10 Hz | 0.25 s, 0.25 s | 235 | 0 | 0.70 m | 30.5 s | 229 | 5 | 0.12 m | 29.5 s |
| 10 Hz | 0.3 s, 0.3 s | 230 | 0 | 0.64 m | 37.5 s | 229 | 0 | 0.44 m | 29.9 s |
| 5 Hz | 0.2 s, 0.3 s | 234 | 0 | 0.53 m | 32.1 s | 229 | 3 | 0.21 m | 29.9 s |

The columns without a limit are from an earlier version of the bench of the same day.

`NOMAD_PLANNER_AGE=change` has links that change in the flight. Each way needs 0.1 s, with reports at 10 Hz (240 runs for
each row, 2026-12-23):

| Change | Reached | Collisions | Nearest trunk | Mean time |
|---|---|---|---|---|
| The way up needs 0.3 s from 6 s on | 237 | 1 | 0.09 m | 24.1 s |
| The way up needs 0.5 s from 6 s on | 225 | 0 | 0.67 m | 31.5 s |
| One clock answer each 5 s is 0.1 s slower | 236 | 0 | 0.60 m | 22.9 s |
| One clock answer each 5 s is 0.2 s slower | 237 | 0 | 0.50 m | 23.5 s |
| One clock answer each 5 s is 0.4 s slower | 240 | 0 | 0.43 m | 27.9 s |

With only the largest age, the last row had 3 collisions. The collision in the first row has a different cause. The trunk
was behind a nearer trunk. The camera saw it again only 6 m ahead, at 4.5 m/s. The stop rule includes only obstacles that
the camera has seen, so an obstacle behind a different one is a danger at each speed that needs more than this range to stop.

In the last three rows of the table before it, the version before had more clearance. An old report still costs clearance now. Reports 0.5 s to 0.95 s old leave no margin to the 0.35 m vehicle radius.

The 10-seed result for the slower aircraft is not a safe result. With 40 seeds, it hits trunks at all
depth scan rates. The stop rule does not include this aircraft. Results for exact depth, open and walled
corridors together (2026-12-22). Each rate uses the same seeds. The bench time step is 0.05 s:

| Depth scan, delay | In envelope: reached of 180 | Collisions | Nearest trunk | Slower: reached of 80 | Collisions | Nearest trunk |
|---|---|---|---|---|---|---|
| 4 Hz, 0.3 s | 177 | 0 | 0.74 m | 73 | 2 | −0.23 m |
| 10 Hz, 0.27 s | 175 | 0 | 0.74 m | 73 | 8 | 0.03 m |
| 15 Hz, 0.27 s | 174 | 0 | 0.66 m | 69 | 5 | 0.32 m |
| 30 Hz, 0.27 s | 174 | 0 | 0.41 m | 73 | 6 | 0.19 m |

At 30 Hz, one run in the envelope came nearer than 0.45 m.

"In envelope" is the middle, fast and slow aircraft, 30 seeds each. The slower aircraft uses 40 seeds.
The mean time to the target is 21.8 s to 22.2 s in the envelope and 33.9 s to 35.5 s for the slower aircraft.
The earlier bench (2026-12-11, no age of the frame) also gave these results:
the bench lost a trunk within 5 m 497 times at 30 Hz with cell removal after 0.1 s, and 35 times with the present 0.4 s.
Every trunk that the slower aircraft hit was first in the obstacle memory 3.8 s or more before the contact.
Thus, the cause is the response of the aircraft, not a late obstacle.

CPU depth gives one depth frame every 0.6 s to 0.7 s, about 0.7 s late. The case
"path planner at slow depth scan rates" (set `NOMAD_PLANNER_CPU=1`) flies the in-envelope aircraft at slower rates.
It uses 30 seeds, open and walled corridors (180 runs a row, exact depth, 2026-12-22).
The bench has no 1 s obstacle age hold, so it shows the effect of the scan rate alone:

| Depth scan, delay | Speed | Reached of 180 | Collisions | Nearest trunk | Runs nearer than 1 m | Mean time |
|---|---|---|---|---|---|---|
| 2.5 Hz (0.4 s), 0.5 s | 5 m/s | 173 | 12 | −0.30 m | 90 | 22.8 s |
| 1.5 Hz (0.65 s), 0.7 s | 5 m/s | 172 | 30 | −0.27 m | 123 | 23.4 s |
| 1.5 Hz (0.65 s), 0.9 s | 5 m/s | 175 | 60 | −0.29 m | 131 | 23.0 s |
| 1.5 Hz (0.65 s), 0.7 s | 3 m/s | 180 | 2 | −0.06 m | 73 | 30.3 s |
| 1.5 Hz (0.65 s), 0.7 s | 2 m/s | 180 | 0 | 0.50 m | 55 | 42.7 s |

At the default 5 m/s, 0.25 s (4 Hz, the tables above) is the slowest rate with 0 collisions. At 0.4 s, there are 12.
Thus fly follow needs one depth frame every 0.25 s or less. The preflight refuses a slower rate.
At CPU rate, 2 m/s gave 0 collisions with 0.50 m clearance (0.74 m at 4 Hz). NOMAD does not use it:
- No tested speed keeps 1 m from the trunks at CPU rate.
- At CPU rate the obstacle scan becomes about 1.35 s old before the next one. The 1 s age limit then holds the
  aircraft between scans, and the bench does not model this hold.

Progress on the same model aircraft (in-envelope runs, 2026-12-10, bench without an age of the frame):

| Version | Collisions | Reached |
|---|---|---|
| Earlier rollout (velocity change at 1.5 m/s² for 2 s) | 28 of 100 | 94 of 100 |
| Stop rule, two responses from step tests, setpoint for 0.1 s | 0 of 100 | 92 of 100 |
| Stop rule, four SITL-fitted responses, setpoint for `GUID_TIMEOUT` | 0 of 160 | 157 of 160 |

Before the path planner, the earlier steering reached 0 of 60 targets (it held after 2 m), and 12 of 60 at 1 m
clearance with 16 collisions (aircraft that changed velocity at 2.5 m/s²).

#### Path planner on ArduCopter SITL

`scripts/simulation/follow_planner_sitl.py` flies the same corridors with ArduCopter 4.6 SITL as the aircraft.
The C# benchmark runs the obstacle memory, follow law, planner and stop rule. The script sends each setpoint to
SITL as a GUIDED velocity, keeps real time and returns the newest position. ArduPilot gets clear proximity data,
so only NOMAD avoids the trunks.

1. Build the test harness: `pixi run test-plugin-video -Filter "path planner on ArduCopter SITL"`.
2. Run `python scripts/simulation/follow_planner_sitl.py --sitl "%USERPROFILE%/Documents/Mission Planner/sitl"`.
3. Add `--walled`, `--hold 3` (`GUID_TIMEOUT`) or `--stall 3` (NOMAD stops sending) for the other cases.

Results for seeds 1 to 10 (2026-12-10, before the bench had an age of the frame).
A stall run stops NOMAD at 3 s + 1.3 s × seed:

| Case | Runs | Reached | Collisions | Nearest trunk | Mean time |
|---|---|---|---|---|---|
| Open corridor, `GUID_TIMEOUT` 0.5 s | 10 | 10 | 0 | 1.04 m | 21.3 s |
| Walled corridor, `GUID_TIMEOUT` 0.5 s | 10 | 10 | 0 | 0.95 m | 22.0 s |
| Open corridor, `GUID_TIMEOUT` 3 s | 10 | 10 | 0 | 0.73 m | 29.8 s |
| Stall, `GUID_TIMEOUT` 0.5 s | 10 | — | 0 | 0.94 m | — |
| Stall, `GUID_TIMEOUT` 3 s | 10 | — | 0 | 0.88 m | — |

The SITL envelope fit (`Fast`, `Slow` alone) gave 20 of 20, 0 collisions and 0.94 m in the same corridors.
The earlier two-response envelope gave 20 of 20, 0 collisions and 0.89 m.

A run-time check of the response was tested and is not used. Over 0.5 s, the velocity of ArduCopter SITL left the
envelope by up to 0.9 m/s. Aircraft far outside the envelope left it by less. Thus the check could not tell them
apart. The margins (Fastest, Slowest) protect against a different aircraft in its place.

Limits: the benchmark and SITL do not model wind, pose error, sloped ground, thin wires, moving obstacles or
space outside the camera view. The stop rule checks only mapped obstacle points. Flight tests on the actual
aircraft must qualify the result.
ArduPilot simple avoidance (`AVOID_MARGIN`, 5 m in `scenarios/follow-avoidance.parm`) acts on a GUIDED velocity
when it has obstacle points. NOMAD therefore sends none during fly follow and fly to here (see
[Obstacle avoidance during NOMAD commands](#obstacle-avoidance-during-nomad-commands)).
ArduCopter SITL (2026-12-10, `AVOID_BEHAVE` 1, `AVOID_ACCEL_MAX` 1.5) measured its effect with a straight GUIDED
velocity setpoint north for 25 s. Trunks (0.3 m radius) are 25 m north: two with a 3 m or 4 m gap on the line,
or one on the line. NOMAD-shaped `OBSTACLE_DISTANCE_3D` points give the same result as 5° sectors.
Each cell shows whether the aircraft went through the gap or stopped, and the nearest trunk surface:

| `AVOID_MARGIN` | 3 m gap, 3 m/s | 4 m gap, 3 m/s | 3 m gap, 5 m/s | 4 m gap, 5 m/s | Trunk ahead, 3 m/s | Trunk ahead, 5 m/s |
|---|---|---|---|---|---|---|
| 1 m | Through, 1.45 m | Through, 1.96 m | Through, 1.37 m | Through, 1.88 m | Hit | Hit |
| 1.5 m | Through, 1.45 m | Through, 1.95 m | Through, 1.36 m | Through, 1.87 m | Hit | Hit |
| 2 m | Stopped | Stopped | Through, 1.35 m | Through, 1.88 m | Hit | Hit |
| 3 m | Stopped | Stopped | Stopped | Stopped | Stopped, 0.70 m | Hit |
| 4 m | Stopped | Stopped | Stopped | Stopped | Stopped, 1.80 m | Stopped, 0.74 m |
| 5 m | Stopped (3.4 m gap) | Not run | Not run | Not run | Stopped, 2.88 m | Not run |

ArduPilot stops about 2.3 m (3 m/s) to 3.3 m (5 m/s) past its margin. Thus no margin both lets the aircraft
through a 3 m to 4 m gap and stops it before a trunk on its line. `AVOID_ACCEL_MAX` 0.5 or 0.75 and
`AVOID_BEHAVE` 0 (slide) did not change this at `AVOID_MARGIN` 1 or 1.5: the trunk ahead was hit each time.
With `AVOID_MARGIN` 4 or more, ArduPilot stopped the aircraft before forest gaps. With 2 or less, it did not stop
it before a trunk ahead. Flight tests on the actual aircraft must qualify the result.

### NOMAD fly to here

NOMAD fly to here flies the aircraft to a point on the Mission Planner map.
It uses the fly follow planner and stop rule, so the path goes around mapped obstacles.
It is a NOMAD command. It does not replace Mission Planner's own **Fly To Here**.
For the operator steps, see [Operations](operations.md#nomad-fly-to-here).

Start checks (the fly follow checks, with these changes):

| Check | Requirement |
|---|---|
| Gimbal tracking (fly to here) | Off. Tracking steers the camera away from the course. |
| **Depth** | On. |
| Depth scan rate | One depth frame every 0.25 s or less, as for fly follow. |
| Obstacle scan (fly to here) | A scan in the last 1 s. Fly where Depth sees the ground ahead. |
| Aircraft link, vehicle, armed, flight mode | ArduCopter, armed, GUIDED. |
| `GUID_TIMEOUT` | As for fly follow. |
| Warnings | As for fly follow: the avoidance division, camera delay, `PRX1_TYPE`, `AVOID_ENABLE` and another proximity sensor. |
| Goal | 2 m to 300 m from the aircraft, and not within 1 m of a mapped obstacle point. |

Fly follow and fly to here do not run at the same time. NOMAD refuses the second command.
NOMAD sends GUIDED velocity setpoints at up to 10 Hz, at the fly follow speed limit (5 m/s).
The speed is 0.5 times the distance to the goal, up to that limit.
When the goal is outside the camera view, the aircraft first turns in place at the limited yaw rate.
It moves only when the goal is inside the camera view less 5° on each side.
In flight, the aircraft heading follows the planned course, so the camera looks where the aircraft goes.
The planner, the stop rule, the holds and the `GUID_TIMEOUT` rollout are the same as for fly follow.
Within 2 m of the goal, NOMAD sends one zero-velocity setpoint, and fly to here ends.
These events also end it: **Stop fly to here**, the joystick action "Stop all following", a mode change, disarm, a link
change, gimbal tracking, a closed **Video** page, video that stops, ends or fails, and a fault in its update.
See [End of a NOMAD command](#end-of-a-nomad-command) for the stop hold and the status text.
The badge at the top centre shows the state, for example "GO TO: starting, waiting 2.1 s for ArduPilot to clear
NOMAD's points", "GO TO: 43 m" or "GO TO HOLDING:" and the reason.
A second line shows "NOMAD planner avoids; no points to ArduPilot".
The video shows the planned path and a "GO TO goal" label at the goal.

While fly to here runs, NOMAD sends ArduPilot no obstacle points. Thus `AVOID_MARGIN` does not act on NOMAD's
points then. The map item tooltip and the confirmation show the preflight warnings.

ArduCopter 4.7.3 SITL (2026-12-11) flew fly to here on the forest corridors of
`follow_avoidance_sitl.py` (seeds 1 to 10, 0.35 m vehicle radius, `GUID_TIMEOUT` 0.5 s).
`follow_planner_sitl.py --driver` ran `GotoDriver`: the fly to here law, `PathPlanner` and the stop rule, with a
synthetic camera (90°, 4 Hz, exact depth, 0.3 s late). It did not run the controller, the preflight or the
MAVLink sender. The view limit and the yaw rate limit are copies of the fly follow ones.
"Path" is the path length over the shortest path with 1 m clearance. Values are median / worst.
In the "clear" rows, ArduPilot received clear sectors, so its avoidance did not act.
In the "plugin feed" rows, ArduPilot received what NOMAD sends now (`--withhold`), with `AVOID_MARGIN` 5 and
`AVOID_ENABLE` 7. It got the empty batch on the ground and in the climb and 2 s of camera-view points in the hover.
It got no points while the go-to flew.

| Corridor | Case | Reached | Runs with a collision | Nearest trunk | Time | Path | Stops |
|---|---|---|---|---|---|---|---|
| forest | plugin feed, 3 m/s | 10/10 | 0 | 1.14 / 0.69 m | 30 / 41 s | 1.04 / 1.17 | 0 / 4 |
| forest | plugin feed, 5 m/s | 10/10 | 0 | 1.02 / 0.63 m | 25 / 31 s | 1.11 / 1.18 | 0 / 3 |
| forest-walled | plugin feed, 3 m/s | 10/10 | 0 | 1.17 / 0.78 m | 30 / 35 s | 1.04 / 1.11 | 0 / 2 |
| forest-walled | plugin feed, 5 m/s | 10/10 | 0 | 1.07 / 0.84 m | 23 / 26 s | 1.05 / 1.08 | 0 / 1 |
| forest-open | plugin feed, 3 m/s | 10/10 | 0 | 1.16 / 0.89 m | 73 / 76 s | 1.04 / 1.05 | 0 / 1 |
| forest-open | plugin feed, 5 m/s | 10/10 | 0 | 1.22 / 0.93 m | 45 / 48 s | 1.02 / 1.04 | 0 / 0 |
| forest | plugin feed and the 2.5 s start wait, 3 m/s | 10/10 | 0 | 1.15 / 0.75 m | 33 / 40 s | 1.07 / 1.16 | 0 / 3 |
| forest-walled | plugin feed and the 2.5 s start wait, 3 m/s | 9/10 | 0 | 1.14 / 0.97 m | 30 / 33 s | 1.04 / 1.08 | 0 / 1 |
| forest | clear, same VM and day, 3 m/s | 10/10 | 0 | 1.17 / 0.79 m | 30 / 37 s | 1.05 / 1.13 | 0 / 1 |
| forest | clear, same VM and day, 5 m/s | 10/10 | 0 | 1.09 / 0.65 m | 24 / 32 s | 1.14 / 1.21 | 0.5 / 3 |
| forest | plugin feed, `AVOID_BACKUP_SPD` 0, 3 m/s | 10/10 | 0 | 1.20 / 0.78 m | 30 / 39 s | 1.04 / 1.15 | 0 / 2 |
| forest | plugin feed, `AVOID_BACKUP_SPD` 0, 5 m/s | 10/10 | 0 | 0.99 / 0.79 m | 23 / 32 s | 1.05 / 1.19 | 0 / 3 |
| forest | clear, 3 m/s | 10/10 | 0 | 1.15 / 0.91 m | 30 / 39 s | 1.05 / 1.15 | 0 / 1 |
| forest | clear, 5 m/s | 10/10 | 0 | 1.12 / 0.83 m | 24 / 32 s | 1.06 / 1.18 | 0 / 2 |
| forest | clear, goal behind, 3 m/s | 10/10 | 0 | 1.10 / 0.98 m | 50 / 62 s | 1.05 / 1.21 | 0 / 3 |
| forest-walled | clear, 3 m/s | 10/10 | 0 | 1.20 / 0.94 m | 30 / 33 s | 1.04 / 1.11 | 0 / 1 |
| forest-walled | clear, 5 m/s | 10/10 | 0 | 1.12 / 0.87 m | 24 / 25 s | 1.06 / 1.10 | 0 / 1 |
| forest-walled | clear, goal behind, 3 m/s | 10/10 | 0 | 1.15 / 0.79 m | 50 / 53 s | 1.04 / 1.11 | 0 / 0 |
| forest-open | clear, 3 m/s | 10/10 | 0 | 1.07 / 0.79 m | 73 / 77 s | 1.03 / 1.04 | 0 / 1 |
| forest-open | clear, 5 m/s | 10/10 | 0 | 1.13 / 0.97 m | 46 / 49 s | 1.02 / 1.04 | 0 / 0 |

"Goal behind": the copter first faced south. The time includes the turn in place (about 20 s at 7°/s).
On the same corridors, BendyRuler "Fly to here" (`OA_TYPE` 1) collided in all 20 forest-walled runs
(path 2.00 / 3.95) and took a path of 1.43 in the forest. Those runs sent ArduPilot the obstacle points with
`AVOID_MARGIN` 5, as the plugin did before. The plugin feed rows are the present behaviour.
In the start wait rows, the time includes the 2.5 s wait. Forest-walled seed 1 did not reach the goal:
the planner found no path after 54 m and held until the 150 s limit, 1.26 m from the nearest trunk.
Seed 1 then reached the goal in 3 more runs with the wait and in 2 runs without it, so this is run-to-run spread.
The plugin feed rows match the clear rows within run-to-run spread. On the same VM and day, clear sectors gave a
worst nearest trunk of 0.65 m at 5 m/s and up to 3 stops. Thus the lower worst values are not from the feed.

Stall: in the forest-walled corridor, NOMAD stopped sending setpoints 3 s + 1.3 s × seed after the start, with the
plugin feed. No run collided:

| Speed | `GUID_TIMEOUT` 0.5 s: nearest trunk | `GUID_TIMEOUT` 3 s: nearest trunk |
|---|---|---|
| 3 m/s | 1.34 / 1.05 m | 1.30 / 0.96 m |
| 5 m/s | 1.05 / 0.92 m | 1.24 / 1.11 m |

Before this change, NOMAD sent ArduPilot the points during the go-to too. `--plugin-points` sent ArduPilot the
camera-view points 0.3 s late, at 3 m/s:

| `AVOID_MARGIN` | forest: reached, runs with a collision | forest-walled: reached, runs with a collision |
|---|---|---|
| 1 m | 10/10, 0 (stops 3 / 12) | 10/10, 2 (stops 4.5 / 6) |
| 2 m | 6/10, 6 | 0/10, 7 |
| 2 m, `AVOID_BACKUP_SPD` 0 | Not run | 0/10, 0 |
| 5 m | 2/10, 0 | 0/10, 0 |

At 2 m and 5 m, ArduPilot held the aircraft at gaps. At 2 m, the aircraft also hit trunks.
With `AVOID_BACKUP_SPD` 0 (no move back from obstacles), no run collided. Thus the move back is the probable cause.
NOMAD does not read `AVOID_BACKUP_SPD`.

Limits: there is no flight test on the actual aircraft. NOMAD avoids mapped obstacle points only.
It plans only inside the camera view. Space that the camera has not seen is unknown, not clear.
A goal behind an unseen obstacle can make the aircraft hold.

## Media failure and recovery

A decoder or native vision crash/hang retires automatic tracking and affects all
NOMAD media views together. Mission Planner retains aircraft connectivity and ordinary
controls. One automatic restart restores plain video with detection/tracking off;
select a fresh target and click **Start tracking** to resume. A second worker failure
requires Start/Retry. Saved profiles/model choices are not rewritten during recovery.
Cold GPU loading stays visible as Loading tracker; if the selected image expires
during loading, select a current image after the model is ready.
Model validation errors keep plain video available without choosing another model.

Stop and view closure invalidate steering immediately and clean up asynchronously.
An already-submitted MP mount request may still finish, and the last mount setpoint
may remain active. Worker loss does not send a neutral/hold/termination command.
A stalled MP-native request can keep custom outputs busy until it actually completes.
GPU driver faults and system resource exhaustion can still affect the wider machine.
