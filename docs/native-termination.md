# Native termination

The optional ArduPilot extension provides a separate `TERMINATE` mode. Ordinary
`LAND` and `QLAND` rates remain unchanged. This is custom firmware, not a feature
of unmodified 4.7.2. The plugin remains usable with stock firmware; its termination
action stays unavailable without the advertised native capability.

Source is pinned to ArduPilot 4.7.2 commit
`fb773567896014da007bca58358704d4a0d8516f`. Both builds target **CubeOrangePlus**,
APJ board ID **1063**. CubeOrange is a different target; do not interchange images.
The patch, source identity and GPL notice are in
[`firmware/ardupilot`](https://github.com/McGill-Aerial-Design/NOMAD/tree/main/firmware/ardupilot).

## Setup sequence

1. Review the board, pinned source and [onboard behavior](#onboard-behavior) before
   selecting firmware. Physical installation and flight qualification are separate operations.
2. With props removed and the aircraft disarmed, complete the
   [aircraft setup](#aircraft-setup): dedicated radio input, native receiver/fence
   settings, descent capability and supported AFS configuration/readback.
3. Reconnect the selected Mission Planner aircraft and inspect the Dashboard's
   discovered support. Follow [ground operation](#ground-operation) for the deliberate
   gesture and aircraft confirmation; support discovery alone sends no termination.
4. Complete the aircraft-specific acceptance work in [evidence limits](#evidence-limits).
   A software ACK or observed mode is not measured descent or touchdown.

## Onboard behavior

The private extension assigns mode **29**, AFS action **44**, and RC auxiliary
option **187**. These are not upstream reservations; review them on any upstream update.

- Copter uses native attitude/vertical controllers with a separately captured
  descent rate. It holds position when navigation is valid and falls back to level
  attitude after horizontal position loss.
- The front-two-motor tricopter tiltrotor uses native QuadPlane recovery, tilt
  slew, position control and landing detection. VTOL, assistance, partial tilt and
  transitions take the vertical path. Established fixed-wing flight with fully
  forward tilts uses native AFS motor-off/full-surface aerodynamic termination.
- RC loss in any flight mode, missing/invalid dedicated termination input and
  enabled native fence breach trigger the onboard response. GCS loss alone does
  not divert or terminate the aircraft while physical RC stays healthy.
- Accepted entry latches until flight-controller reboot. LOW/MIDDLE, another mode,
  reconnect, parameter edits and abort requests cannot release it. Vertical flight
  retains native contact/disarm; fixed-wing termination shuts propulsion down immediately.
- In Copter, zero throttle in STABILIZE or ACRO is not a landing. TERMINATE starts the motors
  again and does the controlled descent. On the ground the motors stay at idle.
  The motors need about 0.5 seconds for this. An aircraft that already falls with zero throttle below 10 m can thus hit
  the ground before the descent is under control. In SITL, from 7 m at 7 m/s down, the contact speed was 2 to 12 m/s.
- In Copter, a second limit stops the motors if the land detector does not. It acts when the throttle demand is
  at its lower limit and the vertical speed is below 1 m/s for 4 seconds. It needs a vertical speed estimate.
- Motor emergency stop and motor interlock have priority over TERMINATE. The motors then stay off.

### Request, fault time and refusal

- The termination switch asks 10 times each second while it is HIGH. LOW withdraws a request that
  the aircraft refused. LOW does not release the latch.
- An RC fault must be present at four consecutive checks, which is 0.3 to 0.4 seconds. This applies to
  the receiver failsafe flag, low throttle on Plane, and a missing or invalid termination input.
- On Copter, low throttle acts faster. Three radio frames below `FS_THR_VALUE` are the native radio failsafe,
  and TERMINATE starts at once. At 50 frames each second this is 0.06 seconds.
- The shortest RC loss time acts: `RC_FS_TIMEOUT` (default 1 second) or `AFS_RC_FAIL_TIME`.
  To permit a radio loss of 4.5 seconds, set both to 4.5. The receiver must then stop its frames.
  If it sends a failsafe flag or a low throttle, TERMINATE starts in less than 0.5 seconds.
- A vertical termination needs a height estimate. Without it the aircraft refuses the request and
  sends `Termination refused: <reason>`, at most one time each second.
- If the radio is lost while the aircraft refuses termination, the native RC failsafe acts
  (`FS_THR_ENABLE` on Copter, `FS_SHORT_ACTN` and `FS_LONG_ACTN` on Plane). The request stays.
  TERMINATE starts when the estimate is good.
  In Copter STABILIZE or ACRO without a height estimate, the failsafe uses LAND, because it is better than the last
  throttle without a pilot.
- A request of a battery failsafe also stays after a refusal. The LOW position of the switch does not withdraw a request of
  a battery failsafe, a radio loss or a fence breach. To withdraw it, first end the cause. Then set `AFS_TERMINATE` to 0 or
  send `DO_FLIGHTTERMINATION` with parameter 1 = 0. A restart also withdraws it. Until then the aircraft refuses to arm. While
  the radio is lost or the fence is breached, the autopilot sets the request again at once.
- A QuadPlane does not need the height estimate in established fixed-wing flight. A request that was refused in hover can thus
  start there, and it stops the motor. Withdraw the request before a transition to forward flight.
- Keep the RTL failsafe bit of `Q_OPTIONS` (bit 20) at 0 with action 44. With this bit, a radio loss in hover starts a
  transition, and a refused request can then stop the motor in forward flight.
- The pins for an external board (`AFS_TERM_PIN`, `AFS_HB_PIN`) show an accepted termination, not a refused request.
- The aircraft holds valid termination settings from arming to disarm. A parameter write in flight
  does not change or disable termination. This applies to the `AFS_*` settings and the descent limits. It does not apply to
  the RC channel function and the fence. If you remove the termination function in flight, TERMINATE starts.
- Fixed-wing termination does not move servos with function 0. A payload servo keeps its last command.
- After a watchdog reset in the air, Plane can arm without the height estimate and the fence position.
  The settings, the RC input and the LOW switch position are still necessary.

`AFS_TERM_RATE` defaults to **2.2 m/s**, providing margin above 2 m/s. It must be
finite, at least 2 m/s and within native descent capability; its value is captured
once on entry. Actual descent and airframe tuning still require measurement.

## Aircraft setup

NOMAD → Fence Setup → Controlled termination can read/configure the supported
`AFS_*` settings below when the matching firmware advertises a valid `TERMINATE`
and freshly exposes the private `AFS_TERM_RATE` parameter. Stock firmware keeps
ordinary fence setup available and leaves this subgroup unavailable. A disabled
extension can be configured while disarmed; activation still requires a fresh,
selectable advertisement and valid AFS settings. NOMAD does not
choose or write an RC channel; remaining commissioning settings use native Mission
Planner parameters and fence tools. Configure/read back the actual aircraft with
props removed before separately authorized physical qualification.

The subgroup permits only controlled action **44**. Descent speed must be finite,
at least 2 m/s and no greater than a freshly read `WP_SPD_DN` for Copter or
`Q_WP_SPD_DN` for QuadPlane. It never changes either capability or normal LAND/QLAND
speed. RC loss timeout must be greater than zero and no more than 4.5 seconds;
the page offers 0.1–4.5 seconds. The page does not show `RC_FS_TIMEOUT`, which acts first if it is shorter.
Applying requires the captured current aircraft/profile and fresh disarmed heartbeats;
the confirmation names the aircraft and defaults to Cancel. Action/configuration is
written before enabling AFS, and each value is independently read back. Enabling
requires controlled action/rate, both RC/fence trigger parameters present and enabled,
and a present valid RC timeout. A failed or uncertain write stops subsequent changes
and requires another Read, preserving
earlier writes. Applying settings starts a new support check. A confirmation from before the change is not valid after it.

| Native setting | Action-44 commissioning requirement |
|---|---|
| `AFS_ENABLE`, `AFS_TERM_ACTION` | `1`, `44` |
| `AFS_TERM_RATE` | Finite, at least 2 m/s, within native vertical controller capability |
| `AFS_RC`, `AFS_RC_FAIL_TIME` | Enabled; timeout greater than zero and no more than 4.5 seconds. `RC_FS_TIMEOUT` acts first if it is shorter |
| `AFS_GEOFENCE`, native fence | Enabled, with a valid aircraft fence and reviewed altitude/datum |
| `RCx_OPTION` | Exactly one unused, transmitted channel assigned private option `187` |
| Termination input | Valid logical LOW before normal or forced arming; separate from roll, pitch, throttle, yaw and native mode channel |
| `FLTMODE1` through `FLTMODE6` | Ordinary modes; none assigned `29` |
| `RC_OPTIONS` | Ignore MAVLink RC overrides; do not ignore the receiver or receiver failsafe flags; preserve unrelated bits |
| Native RC failsafe | Enabled; receiver timeout no more than 4.5 seconds; fresh healthy physical receiver required |
| `SERVOx_TRIM` of each payload servo | Equal to the Safe PWM of that payload |
| Copter descent capability | `WP_SPD_DN` at least `AFS_TERM_RATE` |
| QuadPlane descent capability | `Q_WP_SPD_DN` at least `AFS_TERM_RATE` |
| QuadPlane estimator | Native `AHRS_OPTIONS` VTOL DCM-fallback inhibition, bit 1/value 2; preserve other bits |

The transmitter implements the deliberate two-control mix on that dedicated input.
Logical HIGH activates termination. Firmware sees the mixed channel; it cannot
prove two controls were used or detect a broken switch still transmitting valid
LOW. Verify the mix, channel independence and receiver failsafe on the actual radio.
Tests use RC7; this is not an aircraft wiring recommendation. Stock MP metadata may
show private values numerically; use Full Parameter List and explicit write/readback.

## Ground operation

NOMAD reads the termination support when the selected aircraft connects. It reads the mode list, record by record, and the
settings that the firmware tests before the entry: `AFS_ENABLE`, `AFS_TERM_ACTION`, `AFS_TERM_RATE`, `AFS_RC`,
`AFS_GEOFENCE`, `AFS_RC_FAIL_TIME` and `WP_SPD_DN`. For a QuadPlane, it reads `Q_WP_SPD_DN` and `AHRS_OPTIONS` instead of
`WP_SPD_DN`. Only an answer of the aircraft on this connection counts, not a value that Mission Planner already has.

These rules apply:

- Termination is available as soon as the aircraft gave a selectable `TERMINATE` mode.
- Only something that the aircraft said can refuse it: a wrong setting, a mode that is not selectable, or two different
  `TERMINATE` modes. NOMAD follows each later change, so a corrected setting makes termination available again.
- While something refuses, NOMAD asks for that item again. The pause before that is 10 s at most, also while the aircraft is armed.
- A setting that did not come is a warning with its name. It does not refuse the termination.
- An aircraft has no termination if two complete mode lists say so. If the aircraft only refuses to give its list, NOMAD
  tests it again each 60 s.

NOMAD cannot see the state of the aircraft estimates, so an aircraft that is ready can still refuse.

The requests of this check do not take the link from other requests of Mission Planner or NOMAD. If Mission Planner uses the
link at the connection, the check waits for it, 5 s at most. The check asks only for the answers that are missing, also while
the aircraft is armed. After three rounds without a new answer it makes a pause of 5 s. The pause becomes longer, up to 60 s,
or up to 10 s while termination is not available.
A new connection, a different aircraft, a reboot of the aircraft or a save in Settings starts a new check.

The Dashboard shows the state on the **Terminate** card:

| Card | Meaning |
|---|---|
| Checking support… | The check runs. |
| Not ready · NOMAD tries again | The aircraft did not give its mode list. The tooltip gives the reason. |
| Hover · press/release both Shifts to review | Termination is available. |
| AFS_RC not read · press/release both Shifts to review | Termination is available. The aircraft did not give this setting, so it can refuse. |
| Refused in vertical flight · Q_WP_SPD_DN is 1.5, below AFS_TERM_RATE 2.2 | The QuadPlane accepts `TERMINATE` in forward flight only. |
| Refused in vertical flight by Q_WP_SPD_DN · 1 not read | The same, and one setting did not come. The tooltip gives the value and the name. |
| Heartbeat 6 s old · Refused in vertical flight by Q_WP_SPD_DN | The same, with an old heartbeat. |
| Unavailable · AFS_RC is 0 | The aircraft refuses `TERMINATE` with this setting. |
| Heartbeat 6 s old · press/release both Shifts to review | Termination is available. NOMAD uses the last known state of the aircraft: armed. |
| Unavailable · no heartbeat | There was no heartbeat for 3.5 s, and the last known state does not permit a termination. |
| Not connected | The aircraft had termination, and its connection closed. |
| Supported · only while armed | Termination is available after arming. |

If the aircraft has no termination, the card disappears after the check. If the aircraft has it, the card stays until you
select a different aircraft, also without a connection.
The **Check** button continues a check that is not complete, or reads everything again.
You can use the gesture while a check runs.
Settings reads in Fence Setup require a fresh heartbeat of the selected aircraft and wait at most 30 seconds for the check.
Fence Setup names each termination setting that it could not read, and writes no termination setting before it has all of them.
A valid disabled extension can be configured while disarmed in Fence Setup;
activation requires a selectable mode, and no setting with which the aircraft refuses. Hover over the
widget with the NOMAD window in the foreground, release both Shift keys, then
press left and right Shift within 750 ms of one another. Both must be down together.
The gesture uses the verified connection result without starting discovery. Keep the pointer over it and the window focused, then
release both Shift keys to open the aircraft confirmation. Leaving the widget or
losing focus before that dialog cancels the review. Held keys cannot repeat it.

Confirmation names the captured aircraft and defaults to Cancel. Only explicit OK
requests the mode. The aircraft must be armed in its last heartbeat. The same connection, stream,
aircraft IDs and profile generation are required. Aircraft entry checks remain onboard.

NOMAD writes `DO_SET_MODE` with the advertised numeric ID directly to the link of Mission Planner.
There is no command-185/disarm fallback. See [Repeats and end](#repeats-and-end).

An ACK is not a proof: it does not tell to which mode command it belongs. NOMAD names TERMINATE only after
a fresh matching heartbeat; the Dashboard widget then shows the latch/reboot requirement.
Neither proves descent, touchdown, stopped motors or physical safe state. The
radio path works without MP/NOMAD. USB ground-controller button integration,
transmitter mixing and wiring remain separate aircraft integration work.

### Repeats and end

This command is an exception to the rule that NOMAD uses the ACK and the retries of Mission Planner. The reasons are:

- The helper of Mission Planner with ACK is not possible while a different request uses the link.
- Its retries have no checks. They can terminate an aircraft that the pilot took back.
- It accepts the ACK of a different mode command as the answer.

The first write starts immediately after **OK**, also when Mission Planner or NOMAD waits for an answer on the link. The other request goes on.
From **OK** to the end of this first write, NOMAD starts no payload command and no gimbal command, also no payload Safe.
Tracking with a servo gimbal can finish the write of its current angles.
If the aircraft does not show `TERMINATE`, NOMAD writes the command again, for 10 s at most.

Mission Planner reads all links with one thread. If a write to one link stalls, Mission Planner reads no link. The packets wait in
the buffer, so NOMAD does not see a change of mode or a disarm. NOMAD knows the state of the aircraft only if the buffer was empty in
the last 300 ms. A heartbeat that waited longer in the buffer is an old heartbeat.

- **First command:** If the state is old, NOMAD waits one time for a new heartbeat and an empty buffer, 1.5 s at most. Then it writes
  the command, also if no heartbeat came. If a different request holds the link and nothing reads it, data waits and this rule applies.
- **Repeats:** A repeat is the answer to a new heartbeat that still shows the old mode and an armed aircraft. The heartbeat is not
  older than 300 ms, the buffer is empty, and the last write was 0.9 s ago or more. Without such a heartbeat, no repeat goes out.

An aircraft usually sends one heartbeat each second. Thus, the time between two commands is usually 1 s to 2 s.

NOMAD does these checks directly before each write, and at each heartbeat. If one of them fails, the request ends and no more commands go out:

- The aircraft, link, stream and profile are the same as at the confirmation.
- The aircraft gave no reason to refuse `TERMINATE`: the mode is selectable, and no setting is wrong. A setting that did not come does not end the request.
- The aircraft is armed.
- The flight mode is the same as at **OK**. A pilot, a failsafe or a mission can change it. NOMAD cannot know which.
  A change during the review does not stop the command. Look at the mode before you click **OK**.

The first command does not need a fresh heartbeat. A busy link or a lost downlink makes the heartbeat old, although the aircraft
is there. NOMAD then uses the last known state. The review shows how old the last heartbeat was at the gesture. The card shows the
present age, also while the review is open.
After a write that failed, the next command waits for a new heartbeat, because the aircraft possibly got the first one. If no
heartbeat comes and no write was complete, NOMAD tries again 1.5 s after the fault, also if data waits in the buffer. A pilot who
changed the mode in that time can thus still get `TERMINATE`.
Until the first complete write of a confirmed termination, NOMAD sends no obstacle points.
NOMAD accepts no second gesture while a request runs. After the end, a new gesture is possible.
If you change the page during a request, the request goes on. The card shows it when you come back, and the result comes as a notification.

| Text | Meaning |
|---|---|
| TERMINATE not sent yet. The link does not take data. | A different write holds the link. Use the radio path. |
| TERMINATE possibly sent, not confirmed. | The first write did not end yet, or it failed. |
| TERMINATE sent (2 times), not confirmed. | NOMAD wrote the commands to the link. The link can still lose them, and UDP shows no error. The aircraft does not show `TERMINATE`. |
| The link does not take data. | The next command waits for a write that stalls. |
| NOMAD reads the state again. | Data waited in the buffer. NOMAD waits for a new heartbeat, 1.5 s at most. |
| A command was refused. | A refusal came. It can belong to a mode command from a different source. |
| Heartbeat 5 s old, NOMAD waits. | No more commands go out until a heartbeat comes. |
| Heartbeat 5 s old. NOMAD tries again. | No write was complete. The next one comes 1.5 s after the last fault. |
| TERMINATE observed. Reboot required. | A heartbeat of the aircraft shows `TERMINATE`. |
| No TERMINATE sent: ... | The request ended, and no write started. The text gives the reason. |
| TERMINATE sent (2 times), not confirmed. Stopped: ... | The request ended. The aircraft possibly did not terminate. Look at the aircraft. |
| TERMINATE possibly sent, not confirmed. Stopped: ... | The request ended while its write waited, or the write failed. |

If the driver of the link does not answer, the request ends after 11 s, and the text tells this. A new request on a different link is possible.
After each text without "observed", the radio is the direct way.
A command that is already on its way to the aircraft can still act after the request ends. This includes a command that waits in a stalled link.
NOMAD knows only the state that Mission Planner read. Old packets that waited in a router or a radio look new to NOMAD.
If the pilot changes the mode in that time, a command can still go out until the packet with the new mode arrives.
The first command waits only one time for a new state. If the link stalls again after that, the command can go out after a change of mode
that NOMAD did not read.
If the pilot flies with the sticks and does not change the mode, the repeats go on until the 10 s end.

## Build and reproduce

Use a Linux ArduPilot development environment, its normal prerequisites/Python test
dependencies and an ARM embedded toolchain. Hardware builds use GNU Arm Embedded
10.2.1. The plugin build neither installs that toolchain nor builds aircraft firmware.

At the pinned revision with its pinned recursive submodules, run `git apply --check`
and `git apply` on `firmware/ardupilot/controlled-termination.patch`. Alternatively,
extract the matching complete source archive, which includes revision metadata.

```sh
./waf configure --board sitl --out build \
  --enable-ADVANCED_FAILSAFE --enable-COPTER_ADVANCED_FAILSAFE --enable-QUADPLANE
./waf --out build copter plane -j4
python Tools/autotest/autotest.py --speedup 10 --timeout 600 test.Copter.Terminate
python Tools/autotest/autotest.py --speedup 10 --timeout 600 test.QuadPlane.Terminate

./waf configure --board CubeOrangePlus --out build-plus --toolchain arm-none-eabi \
  --no-submodule-update --enable-ADVANCED_FAILSAFE --enable-COPTER_ADVANCED_FAILSAFE \
  --enable-QUADPLANE --disable-scripting
./waf --out build-plus copter plane -j4
```

Name the output directory on every configure/build: Waf remembers its previous
configuration. Preserve qualified SITL binaries when building other variants.
These commands neither flash hardware nor build a bootloader.

## Build and release automation

The [firmware workflow](https://github.com/McGill-Aerial-Design/NOMAD/blob/main/.github/workflows/firmware.yml) runs the same Linux
[build script](https://github.com/McGill-Aerial-Design/NOMAD/blob/main/scripts/release/build_firmware.py) used for local qualification.
Relevant firmware pull requests build packages with read-only repository access.
Manual runs also accept an optional `release_tag`.

The environment is Ubuntu 24.04, Python 3.12 and GNU Arm Embedded 10.2.1. The
workflow verifies the toolchain archive checksum and installs the reviewed direct
Python dependencies from [firmware-requirements.txt](https://github.com/McGill-Aerial-Design/NOMAD/blob/main/scripts/release/firmware-requirements.txt).
These direct pins are not a complete transitive or bit-for-bit reproducibility
guarantee; the manifest records the actual installed versions and compiler identity.

With those prerequisites available, run from a Linux-readable NOMAD Git checkout:

```sh
python3 scripts/release/build_firmware.py --work /new/empty/firmware-work --jobs 4
```

The work path must not already exist. The script verifies the pinned upstream
revision, recursive submodules and patch hash, then freezes complete corresponding
source before building. It verifies an extraction and uses that source for builds.
All mandatory gates must pass: both focused termination suites, the five retained
stock regressions, three optional-feature compile configurations, both hardware
builds, required features, APJ board/image identity and source/binary stability.
Failure retains diagnostics and leaves the result unqualified. Only a fully
assembled package is exposed in `release/`; raw runtime logs stay in `diagnostics/`.

To prepare a GitHub release after the workflow is on the default branch:

1. Select **Actions → Firmware qualification → Run workflow** and the intended ref.
   Leave `release_tag` empty for a build-only run.
2. For a draft, first create a reviewed tag at exactly that NOMAD commit. Enter
   that existing tag as `release_tag`; a missing, moved or mismatched tag fails.
   The workflow refuses an existing release instead of replacing its assets.
3. Inspect the `firmware-release` artifact and results. A successful tagged manual
   run creates a **draft prerelease** with verified assets. Review the board,
   aircraft type, qualification scope and source before explicitly publishing it.

The package contains Copter/Plane APJs, BINs and ELFs, complete corresponding source,
source/patch/build identities, license notices, setup instructions, a manifest and
`SHA256SUMS`. GitHub's automatically generated NOMAD source ZIP is not the complete
ArduPilot corresponding-source archive; retain the separately supplied source asset.
No workflow stage installs a plugin, flashes a controller or configures an aircraft.

## Evidence limits

The focused suites cover commissioning/forced-arm rejection, independent RC
activation, RC/termination-input loss, fences, GCS-only loss, mode/latch behavior,
position loss, recovery, transitions, aerodynamic outputs, separate descent bands,
native contact/disarm and ordinary landing. Descent checks use signed velocity and
independent altitude/time samples. Recovery checks fresh native thrust-direction
tracking; native heading correction can settle later. The ground gate uses actual
MP assemblies and an owned synthetic loopback peer.

These are software checks. Physical mixing, surface direction, motor/tilt calibration,
actuator power loss, actual descent through touchdown and organizer acceptance remain
open. Total attitude/vertical estimate loss or stopped flight-controller execution
cannot be called guaranteed controlled descent. Transition policy requires aircraft
and organizer acceptance under [PRD Q02](prd.md#unresolved-organizer-questions).
