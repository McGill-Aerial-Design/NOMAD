# Operations

Use the reviewed Mission Planner version in
[`mission-planner-target.json`](https://github.com/McGill-Aerial-Design/NOMAD/blob/main/scripts/release/mission-planner-target.json).
Builds/tests do not install software, change operator settings or control aircraft.

## Plugin installation

Download the matching **NOMAD-version-Setup.exe** from the published plugin release.
It is a single offline Windows/.NET Framework 4.8 executable. Mission Planner must already be
installed at the reviewed version; setup does not install the host or its dependencies.

1. Close Mission Planner from the installation you want to update.
2. Run setup and approve the Windows administrator prompt.
3. Confirm the detected Mission Planner folder, or use **Browse** to select a portable installation.
4. Select **Install**, then open Mission Planner normally and review the selected aircraft profile.

Setup validates the bundled DLL and target host, backs up an existing DLL under
`Mission Planner/NOMAD-backups/`, replaces only `plugins/NOMADPlugin.dll` and clears its download marker.
It does not launch Mission Planner, change profiles or configure aircraft. A failure displays its backup
location and whether replacement may have occurred. For rollback, close Mission Planner and restore
the saved DLL; unblock it if it carries an Internet download marker. An older version refuses profiles that a
newer version saved, and then NOMAD does not load. So before the first save of a new version, NOMAD keeps the old
profile file as `nomad_aircraft_profiles.before-<version>-<date>-<time>.json` in
[the same folder](#saved-aircraft-profiles). `<version>` is the new version. For the rollback, copy the newest one over
`nomad_aircraft_profiles.json`. Changes that you made after the update are not in it. If there is no such file, the
new version did not save the profiles yet. If NOMAD cannot make the copy, it shows a notification.

The setup executable is currently unsigned; Windows can display an unknown-publisher or SmartScreen
warning. Verify its published checksum and source before running it.

### Manual plugin installation

1. Build and review `mission_planner/src/bin/Release/NOMADPlugin.dll` using
   [development checks](development.md). Record the checked source and test results.
2. Close Mission Planner. Preserve the existing plugin DLL and real operator profiles
   outside the replacement destination before any manual change.
3. Explicitly copy only the reviewed `NOMADPlugin.dll` into the `plugins` directory
   of the intended Mission Planner installation. For a trusted downloaded DLL, use
   **Properties → Unblock → Apply**, or `Unblock-File -LiteralPath <DLL-path>`, before starting the host.
4. Verify the host version, plugin version/source identity and selected aircraft
   profile. Review mappings and calibration before enabling custom controls.

Host reference assemblies, binaries and installed dependencies are not copied into
NOMAD artifacts. Video requires the host's installed GStreamer support. Keep the
previous reviewed DLL available for manual restoration with Mission Planner closed.

## Saved aircraft profiles

By default, NOMAD stores profiles in
`%LOCALAPPDATA%/Mission Planner/plugins/nomad_aircraft_profiles.json` and its rolling
diagnostic log in `plugins/NOMAD/nomad.log` under that same Mission Planner root.
If a different program locks the log, NOMAD keeps the last 2000 lines and tries the file again each second.
If more lines wait, NOMAD writes the number of lost lines in the log.
If NOMAD cannot write the log for 5 s, for example because the folder is read-only, it shows the notification
**NOMAD cannot write its log** with the path and the cause. NOMAD makes a deleted folder again.
To correct the problem, make sure that you can write in the folder. NOMAD then writes the lines that wait.
The media worker writes its own errors to `media-worker.log` in the same folder.
When the host explicitly sets an absolute custom user-data directory before
loading NOMAD, both profiles and logging use `plugins/` under Mission Planner's
resolved user-data directory, including its application-name subdirectory.
An invalid explicit root is rejected; it never falls back to operator storage.
Only the current profile collection schema is accepted. Unknown or invalid fields
are rejected, and the error names the file, the aircraft and the field. Loading never
rewrites the file. One exception: NOMAD ignores the field `GroundPlaneHeightMeters` of
version 0.5.0, because no later version uses it. If the primary file is
absent, its current-format `.bak` can be loaded. With neither file present, NOMAD
starts with a fresh profile.
To start fresh after a validation error, close Mission Planner and move both the
named file and its `.bak` to a private backup folder, then reopen the host. Setup
preserves these files; it does not convert or repair invalid profiles.
Explicit Save replaces atomically with a `.bak`; cancelled/failed saves preserve the
previous saved collection.

Rules for two Mission Planner windows and for a missing profile file:
- A save changes only the aircraft that you changed in that window.
- If both windows changed the same aircraft, NOMAD refuses the second save.
- NOMAD refuses a new aircraft from a window with old values, because it can be a copy of them.
- The selected aircraft, the selected camera and the arrow keys never refuse a save.
- Camera, detection model, camera delay, airframe mask and arrow keys change in flight also without a save.
- At the start, at a connect and after **Cancel** in Settings, NOMAD compares the aircraft in use with the file.
- A different value gives a notice: on the ground, open Settings and click **Save** to use the file.
- The selected camera and the arrow keys belong to the window, so they give no notice.
- If NOMAD cannot read the file at a connect, it tells you and tries again until it can.
- Settings shows the file, with the selected camera and the arrow keys of this window.
- A warning at the top of Settings names the parts that are different from the values in use.
- **Save** changes the outputs of a connected aircraft at once, so check its PWM limits and Safe positions first.
- **Cancel** changes nothing.
- To keep the values in use, click **Profile actions**, **Export the values in use…** before you click **Save**.
- If NOMAD refused a change in flight, make it again after **Save** in Settings.
- A change in flight works at once. If the disk does not have it after 5 s, NOMAD shows a notification until the save ends.
- Settings waits up to 3 s for the last save. If the disk is slower, Settings does not open; try again.
- At its stop, NOMAD waits up to 3 s for the last save. A later save is lost, and the log tells it.
- If the file changes or is gone while Settings is open, a save can be refused; open Settings again and repeat your
  entries.
- If the file does not have the aircraft in use, you can only select an aircraft or export the values in use.
- If NOMAD cannot read the file, you can only export from Settings.
- If the file is missing, NOMAD uses the values of the window, or at the start the `.bak` without the last save.
- Only **Save** in Settings makes a missing file again, so check each aircraft first.

Keep profiles private: connection URLs can contain sensitive details and credentials. Review exports before
sharing them.

Each profile owns optional aircraft notes, gimbal mode/rate, calibrated payload
outputs, HID mappings, links and video. Aircraft notes are operator labels, not live
readbacks. Configure ordinary RC arming and flight modes through Mission Planner and
ArduPilot. New profiles start without inherited payload mappings. Copy/import/export
use the current schema and remain drafts until Save.
Open settings from the NOMAD menu or sidebar. The persistent Editing label identifies
the draft aircraft; Save activates it. Profile actions contains reset, load, export and
the optional [team repositories](#team-repositories-optional).
Links, Video, Payloads and Inputs belong to that draft; Preferences contains alerts
and startup diagnostics.
Muting alerts or unloading NOMAD discards pending speech and tones. Speech or a tone
already dispatched to Windows may finish. Disabling altitude callouts preserves queued
battery warnings.
Payloads, Links and Inputs provide a list with Add, Edit and Remove. Their dialogs validate
the complete draft before accepting changes; Cancel leaves it untouched. Friendly
name changes preserve stable IDs and saved input bindings. Payload dialogs show
calibration, bounded timings and confirmation/neutral interlocks for the selected
behavior. Link dialogs distinguish UDP local listening ports from TCP remote server
ports; COM devices are entered explicitly and are never scanned or opened by setup.
Inputs adds named controls bound to an explicit input device. Choose a button,
paired buttons, a continuous axis, or a two/three-position axis switch, then select
payload actions. Continuous axes also support gimbal pitch/roll movement; digital
gimbal controls are not offered. Buttons and switches can also use the NOMAD
actions in the table below. Actions show payload names and retain stable IDs.
Unavailable saved bindings remain visible for correction. Continuous position only
lists nonhazardous position payloads without confirmation requirements.

On the Payloads panel, those nonhazardous proportional outputs send slider changes
directly, without an Activate button. Rows use the available width and show the
requested PWM in microseconds. Fast changes keep only the latest input at up to
20 updates per second; stale or retired input is dropped. The readout is a target,
not measured servo feedback. Other payloads retain their configured confirmations
and action buttons. **Safe** remains available and retires pending slider input.

Disconnect the aircraft before Listen, select one device, then move a button,
toggle or axis. Listen detects both button edges and axis movement. For an axis,
choose continuous or two/three-position interpretation; for paired buttons, listen
for each endpoint. Listen stops on timeout, device loss, cancellation or connection
opening. It sends no commands and does not change Mission Planner's native joystick
settings. Opening Settings pauses NOMAD HID and arrow inputs and waits for admitted
Safe work, 3 s at most. A Safe can continue during Settings. If you save then, the Safe ends without a
[confirmation](safety.md#payload-safe) and its payload stays locked.
Cancel restores the same live profile with fresh neutral/center required.

![Named control editor with a three-position switch and payload actions](images/input-editor.png)


A two-position axis switch uses one endpoint as inactive neutral and the other as
its action; Invert swaps them. Returning inactive does not turn a latched payload
off. Bind Safe explicitly where needed. Three-position switches require a sampled
center between opposite endpoints, but not for Safe: each
[move to Safe](safety.md#payload-safe) sends Safe. Simultaneous opposing buttons request Safe for
both mapped payloads. Button labels start at 1; saved/host indices start at 0.
`Inputs` is the current configuration schema; there is no legacy input conversion.

NOMAD actions for a button or a switch:

| Action | Result |
|---|---|
| Stop all following | Stops gimbal tracking, auto follow, fly follow and fly to here |
| Gimbal: center, look down | Moves the gimbal to the center, or down to its limit |
| Video: gimbal tracking, detection, auto follow, obstacle depth, depth overlay, play | Turns the function on or off |
| Video: clear the target, freeze a geo snapshot, save a snapshot, full screen | Does the action one time |

- Joystick controls do nothing while NOMAD Settings is open. This includes "Stop all following". Thus Settings does not
  open during fly follow or fly to here. A message tells you to stop the command first.
- A button changes an on/off function. A two-position switch sets it to the switch position when you move the switch.
  If you open the Video page after that, move the switch again.
- A video action does the same as the button on the Video page, with the same conditions. If it is blocked, a warning
  gives the reason. NOMAD shows the same warning one time in 30 seconds. Open the Video page first. Gimbal tracking and auto follow start only while that page is on screen.
- "Stop all following" works from each position of the control, also while a different button is down. A control that
  is on when Mission Planner starts or connects does nothing until you move it.
- No NOMAD action moves the aircraft. Start fly follow on the Video page and fly to here on the map.

Use Mission Planner for connection, arm/disarm, flight modes, takeoff, LAND, setup
and missions. Disconnect Mission Planner before applying a different aircraft profile
or changed physical routes. Saving unrelated settings does not restart those routes.
Reconnect explicitly and verify the live aircraft before using custom controls.

### Team repositories (optional)

A team can keep its aircraft profiles in one private GitHub repository, and its flight logs in a second one. Each
function is off until you enter its address. The addresses are for this computer only.

Set up a computer once:

1. Install Git for Windows 2.34 or newer. Set `user.name` and `user.email` in Git.
2. Open NOMAD Settings, **Preferences**, **Team repositories…**.
3. Enter the address of one or both repositories, for example `https://github.com/team/repository`. Do not enter a token.
4. Click **Test** for each address. Git opens the browser for the sign-in if necessary. Then click **Save**.

#### Aircraft profiles

Load or save an aircraft with **Profile actions**, **Team aircraft…**. The window shows the differences first.

- **Load from team** opens the profile as a draft. It becomes active only after **Save** in the settings window.
- **Save to team** sends the profile with a short reason. You can also send the parameters of the connected aircraft.
- If the team has a version that this computer did not load, NOMAD stops the save. Read the differences, then select
  the box to replace the team version. The old version stays in the Git history.

Limits:

- NOMAD uses the installed Git. Git keeps the sign-in, and NOMAD does not store it.
- NOMAD does not send to a repository that opens without a sign-in.
- NOMAD does not send camera passwords, COM ports, local bind addresses, local camera devices or detector model paths.
  If a password can be in another part of a camera address, NOMAD stops the save. Do not put secrets in names or notes.
- Each computer keeps its own values for these items. After a load, NOMAD tells you which of them to enter.
- NOMAD sends the joystick names. If your joystick has a different name, NOMAD tells you after a load.
- If a file in the repository is damaged, NOMAD shows the problem for that aircraft. Save the aircraft again to replace it.
- NOMAD does not write the saved parameters to an aircraft. Use Mission Planner to compare and write them.
- NOMAD does not open the team windows while a connected aircraft is armed.
- If you close the window during a save, the save stops and a notification tells you. Open the window again to see the
  team version.

The files are `aircraft/<name>/nomad-profile.json` and `aircraft/<name>/aircraft.param`.

#### Flight logs

NOMAD makes one record for each flight. It sends the record after you disconnect in Mission Planner. You do not click
anything.

- A record starts when the aircraft arms. It ends 10 seconds after the aircraft disarms, or when the connection closes.
- NOMAD records the selected aircraft. If you select a different aircraft in flight, the record of the first one continues.
  NOMAD does not record the second aircraft at the same time.
- The aircraft name and the profile come from the active NOMAD profile. Select the correct profile before the flight.
  `flight.json` also has the MAVLink system ID of the aircraft.
- NOMAD does not keep a record of a simulated aircraft. It also does not keep an arm of less than 30 seconds that stays
  below 2 m.
- NOMAD sends nothing while its Mission Planner window is connected, or while a different window records a flight.
  Mission Planner also locks its telemetry log until then. A new connection stops a send.
- Keep Mission Planner open until **Flights…** shows "Sent". If you close it before that, NOMAD sends the flight after the
  next start.
- If an aircraft is armed when the connection or Mission Planner closes, NOMAD waits 10 minutes, because you can need the
  internet to connect again. The wait is for all Mission Planner windows, and it continues after a restart. Click
  **Send now** to send earlier.
- If NOMAD cannot write a record, a notification gives the reason.
- NOMAD keeps each flight on this computer after it sends it. To make space, click **Open folder** and delete old flights.
- Without internet, the flight stays on this computer. NOMAD tries again each 10 minutes.
- If NOMAD cannot send a flight, a notification gives the reason one time. **Flights…** and the notification list show
  the reason until it ends.
- If the team has a flight but NOMAD cannot save its state, a notification and **Flights…** tell this. NOMAD tries only
  the save again.
- If a flight has a lock file that NOMAD cannot open, a Mission Planner window with other rights possibly records it.
  NOMAD does not close this flight. It sends the other flights when the files of this flight are 2 minutes old.
- If NOMAD cannot read a flight record, it cannot send that flight. A notification and **Flights…** name the record. NOMAD
  sends the other flights.

**NOMAD** menu, **Tools**, **Flights…** shows each flight and its state. **Send now** also opens the Git sign-in if it is
necessary. **Add aircraft log…** adds the `.bin` file from the SD card or USB to the selected flight. NOMAD does not get
this file by radio, because a normal log takes 20 minutes or more.

Each flight has a folder `flights/<year>/<date>/<time>-<aircraft>-<id>`:

| File | Contents |
|---|---|
| `flight.json` | Times, aircraft, firmware, modes, highest altitude, battery voltage and missing items |
| `nomad-profile.json` | The profile of the flight, without passwords |
| `telemetry.tlog.zip` | This flight from the Mission Planner telemetry log |
| `aircraft-log-<name>.zip` | The log that you added |

NOMAD removes messages that can hold a signing key, a passkey, a Wi-Fi password, a SIM card PIN or a camera address from the telemetry
log. The logs contain the position of the aircraft. GitHub refuses large files, so NOMAD does not send a log above 95 MB after compression.
Start a new repository each season, because Git keeps each log permanently.

## Flight alerts

NOMAD reads the packets of all aircraft on all links. One time each second, it checks the aircraft that is selected in
Mission Planner. Each check uses only its own message from the aircraft. It starts when this message comes after the start
or the return of the aircraft, and it stops when the message is older than 15 s. So the last value of a silent aircraft or
of a stopped message starts no new alarm. An alarm that cannot run is an alert of its own.

During a transfer of the parameter list, files or a mission, ArduPilot sends each message 4 times slower. The limit is then
30 s, until 15 s after the transfer. A message that is already old stays old until the next one. If the radio is already full
when a parameter download starts, one false **No Data** alert is possible.

| Alert | Message | Starts | Repeats | Ends |
|---|---|---|---|---|
| **Aircraft 1 Not Heard** (critical with voice if armed, otherwise warning) | All | 5 to 7 s after the last data, or when the connection closes while the aircraft is armed. On the ground, only after a first packet. Again 5 s after each selection of this aircraft | No | **Aircraft 1 Heard Again** |
| **Flight Alerts Off** (critical with voice if armed, otherwise warning) | All | Data for 15 s without a heartbeat after a start or a return, or packets that only Mission Planner gets. No check runs | No. A new arming tells it again | **Flight Alerts On**. After a loss: **Aircraft 1 Heard Again** |
| **GPS No Data**, **EKF No Data**, **Heartbeat No Data** (warning with voice) | `GPS_RAW_INT`, `EKF_STATUS_REPORT`, `HEARTBEAT` | Armed, and no message for 15 s, if the message came before | No. A new arming tells it again | **GPS Data Again**, the same for the others. A loss of the aircraft replaces **Heartbeat No Data** |
| **BATT1 No Data** (critical if the last value was critical, otherwise warning), the same for BATT2 | `BATTERY_STATUS` | Armed, and no voltage of this battery for 15 s, with tones and voice. 3 s after a return, if the last value was critical | No. A new arming tells it again | **BATT1 Data Again**, or **BATT1 Not Monitored** if the battery monitor is off now |
| **BATT1 Limits Not Loaded** (critical if the voltage is not above the last known critical voltage, otherwise warning), the same for BATT2 | `BATTERY_STATUS` | Mission Planner does not have the battery parameters 15 s after the start, the return or the selection, and no download runs. At once if it is critical. Voice if armed | No. A new arming tells it again | **BATT1 Limits Loaded** |
| **EKF Position Unavailable** (critical) | `EKF_STATUS_REPORT` | At once, for each loss. Also at the first report, if the aircraft is armed | No | **EKF Position Validity Changed** says what is valid |
| **EKF Position Validity Changed** (warning) | `EKF_STATUS_REPORT` | At once, when a part of the position is lost | No | The same title without a warning |
| **GPS Fix Degraded** (warning) | `GPS_RAW_INT` | At once when the 3D fix is lost. Also at the first report without a 3D fix, if the aircraft is armed. Other changes: at most one each 30 s | No | **GPS Fix Improved** |
| **GPS Critical** (0 to 4 satellites) | `GPS_RAW_INT` | At the first check. For 0 satellites, 30 s after the start | Each 30 s. For 0 satellites on the ground: no | It does not repeat |
| **GPS 1 No Satellites** (warning, GPS 2 has a fix) | `GPS_RAW_INT`, `GPS2_RAW` | 30 s after the start | Each 30 s in flight | It does not repeat |
| **GPS Low Sats** (5 to 7), **GPS HDOP High**, **GPS HDOP Critical** | `GPS_RAW_INT` | At the first check | Each 30 s | It does not repeat |
| **BATT1 Critical**, **BATT2 Critical** | `BATTERY_STATUS` | At once, with beeps and voice | Notice: 30 s. Beeps and voice: 10 s | It does not repeat |
| **BATT1 Low**, **BATT1 Below Arm Voltage** (warning), the same for BATT2 | `BATTERY_STATUS` | At once, with two tones and voice | Notice: 30 s | It does not repeat |
| **Rangefinder Issue** (warning) | `RANGEFINDER` | At the first check above 100 m | Each 30 s | It does not repeat |
| Altitude callout (voice only) | `GLOBAL_POSITION_INT` | At each altitude step in flight | No | |

- If an aircraft comes back on the ground, its first values are the new start. If it comes back in flight, NOMAD compares
  them with the values before the silence. This is also true after you connect again on the same link.
- If it comes back on a new link in Mission Planner, you see **Aircraft 1 Heard Again**, but NOMAD does not have the values
  before the silence, except the arm state and the last battery values. In flight, a position or a 3D fix that is lost at the first report still gives its alert. A smaller
  change, for example from RTK to 3D, gives no alert.
- If the first link is still open, for example with two radios, NOMAD does not know that it is the same aircraft. You see
  **Aircraft 1 Heard Again** only when the aircraft comes back on the first link and you select it there.
- If the last value of a battery was critical and the aircraft is armed, its alarm must not go quiet. Then **Aircraft 1 Not
  Heard**, **Flight Alerts Off**, **BATT1 No Data** and **BATT1 Limits Not Loaded** say "Land now". The notice and the voice
  come again each 30 s until the alarm runs again, the aircraft disarms, or you select a different aircraft or a log
  playback. **Acknowledge** on the row stops the notice and the voice of this one event. The row stays and shows the time of
  the click. A new arming, the return of the aircraft, a different alert or a second critical battery starts them again.
  **Clear** does not stop them.
- NOMAD keeps the last arm state and the last battery values for each system id, also if the aircraft is not selected. A
  different selection, a different link or a new connection does not change them. The battery values end when the aircraft
  disarms. A disconnect on the ground also ends **Aircraft 1 Not Heard**.
- If two links bring the same system id, the selected link gives the battery value. If it has no new value, the link with the
  newest value gives it. Only one link gives the arm state: the selected link, or the last one until it is silent for 5 s. So a
  late second radio does not arm an aircraft on the ground.
- Give each aircraft its own system id. If two aircraft have the same one, NOMAD uses them as one aircraft. Then a battery
  alarm of the selected aircraft can be missing, or it can be false because the battery is in the other aircraft.
- NOMAD compares the last battery value with the limits that are loaded now. If they are not loaded, the last limits count.
- If the connection of the selected aircraft closes, Mission Planner selects another open link. The loss is then told one
  time.
- If the data stopped on all links, the last value is the lower one of the last message and the filtered value. While the data
  comes, for example from a second radio, the filtered value counts. A message without a voltage is not data.
- If a voltage moves around its critical limit, a critical row of these alerts stays for 30 s.
- If the same alert starts again in 60 s, the row and the notice follow it, but the voice does not speak. A critical last
  value has the voice again after 10 s.
- The voice says the phrases of critical alerts first. If the audio device refuses a phrase, NOMAD tries it one more time.
- The row of a state that did not end stays first in the list: **Aircraft 1 Not Heard**, **Flight Alerts Off**, **No Data**
  and **Limits Not Loaded**. It loses this place when the state ends, a disarmed aircraft comes back, or you select a different
  aircraft. **Clear** also removes it.
- If the battery parameters are not loaded, **BATT1 No Data** starts only for a battery that sent data before.
- **BATT1 No Data** does not start for a monitor type that has no battery voltage: 11, 12, 18, 24, 27 and 31 of
  `BATT_MONITOR`.
- If **Flight Alerts Off** says that NOMAD does not get the data, restart Mission Planner after the flight.
- If bit 8 of `BATT_OPTIONS` or `BATT2_OPTIONS` is set, ArduPilot does not send this battery. NOMAD then has no alarm for this
  battery, and it does not tell you.
- The simulator of NOMAD gives no alert when it closes. A log playback gives no flight alerts.
- The text of **Aircraft 1 Not Heard** names the connection. The link router has its own notices for each link. If all links
  lose the aircraft, you see the two notices.
- A warning or a critical alert opens a notice for 7 s or 12 s. A maximum of four notices is normal. A new notice closes a
  failed NOMAD action first, then the oldest warning. A warning never closes a critical alert.
- If the aircraft is silent for 5 s, or its connection is closed, the **Flight Mode**, **GPS** and **Battery** cards on the
  Dashboard are grey and show the last values. **Flight Mode** also shows the time of the last data. A card is also grey if only its own message
  is old. The limit is the same as for the **No Data** alert.
- The **Notifications** card on the Dashboard shows the newest 50 rows. NOMAD keeps 100 rows until you close Mission Planner
  or click **Clear**. If the same change comes again in 30 s, its row moves to the top and has the new time.

## Controls check and preflight test

The **Controls** page compares the connected aircraft with the [team control mapping](control-mapping.md) and corrects a
disarmed aircraft after a confirmation. The preflight test on the same page shows each transmitter and ground station
control with its function while you move it. Ground station controls do nothing until the test stops or the
aircraft arms.

## Native fence setup

In NOMAD → Fence Setup, paste one coordinate pair per line and choose the coordinate
order. Open Plan and Stage select native Fence automatically; unsaved Mission, Fence
and Rally editor rows are preserved across mode changes while the connection stays the same.
Rows for one aircraft must not go to a different one. So a connect, a reconnect, a different aircraft, or Save in
Settings with a changed aircraft or link discards the rows of the Plan types that are not on screen. The rows on screen
stay until you change the Plan type. A notification names the rows. Rows that you draw after the change stay. If you
change only a part of the old rows, all of them stay, and a notification tells you to review them before any Write.
Connect before you draw a fence, or save the rows to a file.
If Mission Planner refuses a change of the Plan type, a notification tells you why.
Stage asks before replacing the Fence draft. Review it in native Plan, use native Write,
then native Read to verify the aircraft fence. Save needed drafts before plugin unload.

Under Aircraft fence response, Read aircraft settings shows the selected aircraft's
supported `FENCE_*` parameters with native firmware metadata. Missing metadata is
read-only. Apply lists changes and the captured aircraft/system/component, defaults to
Cancel, requires a fresh disarmed heartbeat and verifies each write by a separate read.
Writes are sequential: a failure stops remaining changes, earlier writes remain and
the page requires a new Read before retrying. If you open a different page during Apply, the confirmed
writes continue and a notification shows the result. An armed or different aircraft, or Save in
Settings, stops them. The warning then tells you if the fence can be off. Review actual fence responses before flight;
parameter readback does not qualify containment or touchdown. Controlled termination
shows supported extension settings only after native capability discovery: separate
descent speed, controlled response 44 and AFS RC/fence triggers. See the
[commissioning requirements](native-termination.md#aircraft-setup); channel assignment
and other aircraft failsafes remain in Mission Planner's setup pages.

NOMAD does not modify normal LAND or QLAND settings. The optional
[native termination](native-termination.md) extension provides a separate onboard
mode and a guarded Dashboard action. It requires the matching custom firmware
and actual aircraft commissioning; fence draft staging provides neither.

Click the top NOMAD item to open its page. While already there, left-click opens
the dropdown without resetting the current view; right-click opens that dropdown
from any page. The dropdown contains settings/tools, not the termination action.

## Video and tracking

Add named camera inputs in **Settings → Video**, then choose the active input on
Dashboard or Video. The [video guide](video.md) covers receiver buffering, selection,
gimbal calibration, local detection, observations and replacement model profiles.

### NOMAD fly to here

NOMAD flies the aircraft to a map point around mapped obstacles. Use it only in GUIDED.

1. Open the NOMAD **Video** page.
2. Click **Depth** to turn on obstacle depth.
3. Make sure that gimbal tracking is off.
4. In Mission Planner, arm the aircraft and select GUIDED at a safe altitude.
5. Right-click the point on the Mission Planner map.
6. Click **NOMAD: fly to here through obstacles**.
7. Read the distance and bearing in the confirmation. Click **Yes** to start.

If the menu item shows "blocked", it also shows the first failed check. Correct it and try again.
To stop, click **Stop fly to here** on the **Video** page, use the joystick action "Stop all following", or change
the flight mode in Mission Planner. If the video stops, NOMAD also stops the aircraft.

Limits:

- There is no flight test on the actual aircraft. SITL results are in the [video guide](video.md#nomad-fly-to-here).
- NOMAD avoids only obstacles that Depth has mapped. It does not avoid wires or moving obstacles.
- NOMAD plans only inside the camera view. The aircraft turns first when the point is outside the view.
- During NOMAD fly to here and fly follow, NOMAD's planner is the only obstacle avoidance.
  NOMAD sends ArduPilot no obstacle points then, so ArduPilot does not brake for them.
  The badge on the video shows "NOMAD planner avoids; no points to ArduPilot".
- At each start, the aircraft waits 2.5 s before it moves. In this time, ArduPilot stops acting on the points.
  The badge shows the wait.
- When NOMAD stops, it sends the points again at once. ArduPilot avoidance then brakes in LOITER and for
  Mission Planner commands. This needs `PRX1_TYPE` = 2 and `AVOID_ENABLE` bit 1. The preflight shows a warning
  when they are not set.
- When Mission Planner closes, NOMAD first sends the aircraft one zero-velocity hold. If you disconnect during a
  command, NOMAD cannot send it.
- If NOMAD or the link stops, `GUID_TIMEOUT` stops the aircraft. Set it to 0.5 s. In SITL at 5 m/s, the aircraft
  flew 9.7 m before it stopped (22.2 m with the default of 3 s).
- ArduPilot failsafes stay active. NOMAD does not change ArduPilot parameters.

## ELRS and LTE links

Enable the profile's plugin router only when needed. Configure its physical links
and preferred link ID in the Links settings, using the reviewed ELRS primary
and LTE secondary topology. An empty link list opens no physical connection.
Connect Mission Planner with UDPCl to `127.0.0.1` and the profile's local router port.
The plugin owns sockets/serial handles and closes them on profile replacement/unload.
When you turn the router off in Settings, an open **Link Status** window closes. Open it again for the new router.
Aircraft-side telemetry endpoints and video/network services are commissioned separately.

Give each link a different name in **Settings**, **Links**. If the active link loses the aircraft and a
different link takes over, NOMAD shows **Link lost** with the names of both links. If no link takes over, it shows
**Aircraft not heard on** with the name of the link. NOMAD does not always tell the loss of a standby link: look at the **Links** card.
If two links have the same name, the notice also shows the port or
the device. The **Links** card on the Dashboard uses the same names.

## Gimbal, payload and input

The floating gimbal screen uses horizontal **Yaw** and vertical **Pitch** by default.
In Settings → Inputs, choose **None**, **Pitch**, **Roll** or **Yaw** for each screen axis
and reverse either direction as needed. Choose distinct active axes; None disables a direction.
The screen's pad labels and arrow keys follow that aircraft's mapping. A two-dimensional pad
controls the selected pair, while the third target angle is retained. **Look Down** preserves
roll and yaw; **Center** requests zero on all three axes. Payload, gimbal and input settings can be
saved while connected. Opening Settings pauses custom HID and keyboard inputs; Save retires old
control requests and activates the reviewed mappings. Finish pending payload activations/repeats or
send Safe before saving. Changing aircraft or physical links still requires disconnecting.
Failed saves keep the draft open for correction. A decimal number in Settings, a
reconnect interval, an NMS overlap or a gimbal angle with the wrong decimal separator is refused, and the message
names the correct one. Physical HID controls retain their explicit bindings
and existing pitch/roll convention.

The gimbal window shows the target of NOMAD. This is not a measured angle or mode, except as described below. The line below the angles shows the result
of the last click or movement, or why NOMAD did not send it. A command without an answer counts as sent. A command that
the aircraft refuses does not count. NOMAD also shows a notification for each click or key without a good result, and one
notification for each held stick.

- Each click on a mode button sends the mode, also if it is already selected.
- The pad and the stick move the gimbal only in the mode **MAVLink Tgt**. After a different mode, the angles show a dash:
  the autopilot or the RC transmitter moves the gimbal in that mode, so NOMAD does not know the angles.
- After each connection, or a change of aircraft, camera or settings, the window shows the mode of the profile. NOMAD
  has not sent it. The angles show a dash, because NOMAD does not know them.
- While an angle shows a dash, NOMAD refuses each movement and **Start tracking**. Click **Center** or **Look Down**
  first. **Look Down** sends 0° for a roll or yaw that is not known.
- For an autopilot mount, the video page reads the attitude report of the mount. If the mount stands still for 2 s and is
  more than 5° from the last command, NOMAD uses the reported pitch and yaw as its angles. The window then shows **Gimbal
  angles from the report of the mount**. This occurs at the earliest 3 s after a command.
  If the mount did not move after the command, it occurs after 5 s. Thus you do not need **Center**
  after a connection, and a movement starts from the angle that the pilot set with the transmitter.
  - While the report is more than 5° from the last command and NOMAD does not use it, **Start tracking** is refused. An
    arrow key or the pad still starts from the last command. After the transmitter moved the mount, wait 2 s.
  - If two commands follow each other fast on a link with more than 1 s of delay, or if the delay is more than 5 s, the
    window can show an earlier angle for a moment.
  - More than 80° up or down, NOMAD does not use the reported yaw. It keeps the last one.
  - A mount that turns slower than 0.5°/s counts as a mount that stands still.
  - A mount of `MNT1_TYPE` 1 (servo), 2 (Solo), 4 (SToRM32 with MAVLink), 7 (brushless PWM) or 13 (CADDX) reports its
    target, not a measured angle. For a servo mount, NOMAD takes the lean of the aircraft out of the report, as
    ArduPilot 4.6 and later put it in. With an earlier version, the angle is wrong by the lean.
  - Without video, or without a report, NOMAD keeps the last command. A NOMAD servo gimbal has no report.
- A click or movement during a gimbal command waits for the end of that command. Only the newest one waits.
- A movement does not replace a click that has not ended. The pad and the stick also do not replace an arrow key. They
  move the gimbal again after the click or key.
- An arrow key moves the gimbal 2° each time you press it. A held key moves it one time, and no other control gets the key.
- NOMAD keeps **Max Rate** when you change the camera or save the settings. It saves the new rate after 0.5 s.
- While Mission Planner is busy, a click or an arrow key waits. The pad and the stick do not wait.
- When a command takes more than 0.2 s, a held pad or stick does not move the target. The movement goes on after the
  command. The gimbal is thus slower on a slow link.
- When you release the pad or the stick, a movement that still waits is not sent. A lost input device or a closed window
  has the same effect.
- NOMAD does not send a click or movement that waited more than 3 s. The angles then go back to the last command that
  NOMAD sent.
- **Start tracking** is refused while a click or movement is in progress.
- A payload control on a gimbal output stops each gimbal command and tracking at once. The angle changes when the payload
  command is sent. A pad or stick that you hold moves the gimbal again only after you release it.
- A payload can move a shared output outside the calibration of the gimbal axis, for example with Safe. The angle then
  shows a dash.

Select explicit HID devices; missing or ambiguously named devices are never substituted.
After reconnect/input loss or a Safe of their payload, center analog controls and release buttons before fresh
activation. Payload hazardous actions require their configured distinct confirmations
and neutral edges. Safe/Stop remains explicit. Review the chosen channel, PWM bounds,
neutral/safe values and actual aircraft wiring before use.

A confirmation on the screen is one press of the payload button: a click, a tap, **Enter** or **Space**. A key that
stays down does not confirm again. Release it, then press it again. No other key operates a payload button. An
underscore in a label is only text.

A double-click is one confirmation. After you release a button, wait for the double-click time of Windows (usually 0.5 s)
before the next confirmation, on the screen and on a joystick. If a press is too fast, NOMAD tells you that it did not count. The confirmation window
must be at least the double-click time multiplied by the number of confirmations. **Safe** has no such wait.

Timed servo actions read live captured-target `SERVOx_TRIM` and require it to match
the configured return value. Native repeats share one controller slot; the UI reports
busy/uncertain state. NOMAD sends a timed action one time. If no report comes, it sends each other activation 4 times at most.
A Safe stops these retries.
A [Safe goes out at once](safety.md#payload-safe), also on a busy link.
If a Safe or a different action holds a button press for more than 2 s, that press moves no payload.
A confirmed Safe is software evidence, not measured motion.
Unknown outcomes block activation replay until explicit confirmed Safe. Do not assume
external MP/mission commands preserve NOMAD's repeat reservation or commanded state.

Use Safe/Stop and wait for the native result before disconnecting or closing MP.
At exit, NOMAD sends Safe only for a payload that a joystick control holds. It cannot guarantee
delivery, cancel a native helper already executing, or prove physical de-energization.
Onboard repeats retain
native controller return behavior. Keep physical emergency procedures and ArduPilot
failsafes independently qualified. Stock LAND/disarm is not a substitute for the
separate [native termination](native-termination.md) mechanism or aircraft acceptance.
