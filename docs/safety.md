# Safety and qualification

Mission Planner owns ordinary flight/mission commands and native ACK/retry behavior.
ArduPilot owns stabilization, navigation and native failsafes. NOMAD's interlocks
apply to its own custom controls; MP, RC and mission commands can act outside them.
Software checks do not establish aircraft safety or physical completion.

## Custom-control contracts

Custom commands capture connection, stream, system/component and profile generation.
Closed, read-only, playback and retired targets refuse unsent input. Reconnect,
profile changes and input loss require fresh neutral/center and release edges.
Validate finite values, channel ranges and actual calibration for every aircraft.

Payloads support servo toggle/position/bidirectional and relay toggle/pulse.
Hazardous actions require configured distinct confirmations and neutral-separated
input edges. Conflicting inputs/loss request Safe for their original targets.
Timed servo actions require live `SERVOx_TRIM` to match the configured return value.
Native repeat period is twice the active interval; repeats share one controller
slot. NOMAD retains the reservation across retirement and uncertain outcomes.
External MP/mission actions can change that slot or output state.

Mission Planner owns the retries of its helpers. An already-dispatched helper may finish after Stop,
profile change or unload. NOMAD writes [payload commands](#payload-commands) itself.
Unknown outcomes block activation replay until
explicit confirmed Safe. Before disconnect/close, Safe/Stop and observe the result.
Onboard repeats retain native return behavior. An ACK is software acceptance.

### Payload Safe

NOMAD writes a payload Safe at once, also on a busy link, and again each second until the aircraft reports the output at Safe.
A Safe does not hold the link: a parameter read or a request of Mission Planner does not wait for it.
Only a [termination](native-termination.md#repeats-and-end) goes first. From **OK** to the end of its first write, no Safe goes out.

1. The Safe first stops the activation of its payload. After that, NOMAD does not send the activation again.
2. NOMAD writes the Safe directly. Each payload gets its Safe at once, without a wait for a different payload.
3. If the gimbal or Mission Planner writes to the same output after the Safe, NOMAD writes the Safe again at once.
4. When a new report shows the output at Safe, the status is "Safe confirmed" and the payload is unlocked.

A Safe without a confirmation ends in these cases. The time without a link does not count. The payload stays locked:

- For 8 s, the aircraft reports a different value, or it reports that the safety switch is on.
- For 8 s, the aircraft answers but does not report the relay. This ends the lock of a nonhazardous relay.
- The aircraft, the link or the settings change, or Mission Planner closes. Settings can save during a Safe.

If the aircraft reports nothing, the Safe goes on. It also goes on when the NOMAD router selects a different link. If the link takes no data, the Safe goes on when the link takes data again.

### Payload commands

NOMAD writes each payload command directly. It reads the reports from the packets that Mission Planner receives.
This is an exception to the rule that Mission Planner sends the commands and owns the ACK and the retries. The reasons are:

- The helper of Mission Planner holds the link until the answer, or for 8 s without an answer.
  In that time, no Safe can use the helper.
- Nobody can stop its retries. It can send an activation again after the Safe.

NOMAD refuses an activation on a busy link. If the link takes no data for 2 s, NOMAD does not send the activation later.
A Safe of the payload, a change of the aircraft or link, and the exit stop the writes of an activation.
If the gimbal or Mission Planner writes to the same output, NOMAD also does not send the activation again. The payload is then locked.
A servo position without confirmations gets no lock then: NOMAD only ends its confirmation.

| Command | Writes | Confirmation |
|---|---|---|
| Servo or relay on (`DO_SET_SERVO`, `DO_SET_RELAY`) | 4 at most, 1 s apart. A second frame changes nothing. | Report of the output |
| Servo position without confirmations | One for each position, at the ACK of the one before or after 0.5 s. The last one again, 4 in all. | Report for the last position |
| Bidirectional servo (`DO_REPEAT_SERVO`), relay pulse (`DO_REPEAT_RELAY`) | **One.** A second frame could move the payload again. | ACK, and a report of the output at Safe after the pulse |

A pulse changes its relay to the opposite value, and back. RC, a mission or a different station can turn the relay on before.
So NOMAD writes OFF and the pulse in one piece. This OFF also ends a pulse from a different source.
If only the OFF is lost, the relay can stay on after the pulse. The report then shows this: NOMAD locks the payload,
and the status tells "The payload possibly stays on. Check payload and use Safe."

A **hazardous** payload needs a confirmed Safe before its first activation, one time for each connection and aircraft.
Thus the operator sees on the ground that the aircraft reports this output.

1. Click **Safe** after the connection. **Safe turns the output off, also if the payload is on now.**
   For a payload that is latched on, for example after a reconnection in flight, first check that you can release it.
2. When the status is "Safe confirmed", activate the payload.

A new connection or the selection of an aircraft makes this Safe necessary again. A different link in the NOMAD router
to the same aircraft does not, and settings that keep the payload outputs do not.

### Report of an output

An ACK names only the type of the command, not its output. Thus an ACK cannot show which of two commands arrived.
NOMAD uses the reports of the aircraft: `SERVO_OUTPUT_RAW` for the servo outputs 1 to 16, and `RELAY_STATUS` for the relays.

A report counts only if the aircraft made it after it received the command. NOMAD shows this with the clock of the aircraft:

1. NOMAD writes the command and a `TIMESYNC` request in one piece.
2. The answer has the time at which the aircraft received the request. The command came before it.
3. NOMAD asks for a report. It counts if its time is 0.2 s or more after the time in the answer.
   After a pulse or repeat, it counts only after the time of that pulse too.

- **MAVLink 2 is necessary** for the servo outputs 9 to 16 and for the relays. MAVLink 1 does not carry these reports.
- **Relays:** `RELAY_STATUS` is in ArduPilot 4.5 and later, but not in the builds for boards with a small flash memory.
  Without it, a Safe of a hazardous relay gets no confirmation, so NOMAD does not activate this relay.
  A nonhazardous relay works. The status tells that there is no report.
- **Safety switch:** while it is on, the servo outputs have no pulses. Some boards then report 0.
  Boards with an IO processor report the value that they would send. So NOMAD also reads the switch from `SYS_STATUS`.
  While the switch is on, NOMAD writes each Safe as usual, but it does not confirm a servo command.
  This is also true for an output in `BRD_SAFETY_MASK`, which can have pulses. Release the switch, then send Safe again.
- **`RCINx` mapped outputs:** the aircraft reports a value from the RC input, not that of the command. Thus NOMAD does not confirm it.

A confirmation has these limits:

- The report shows the output of the autopilot. It does not show that the payload moved. Look at the payload.
- A link that changes the order of its frames can make a report from before the command look new.
- The aircraft can change the output after the report, for example from a mission or from RC.

### Lock of a payload

After a Safe request or a command without a confirmation, the output of that payload is locked.
Only a confirmed Safe for the same output (servo or relay, and channel) of the same aircraft (system and component) unlocks it.
A different aircraft, a new connection or new settings do not unlock it.
The Payloads panel shows the lock again when the operator selects that aircraft.

### Safe from an input control

If NOMAD loses the device of a control, it sends Safe to each payload of that control.
It does the same when Settings opens and when the input software has an error. The rule has these conditions:

- NOMAD saw the control at its center, or the control moved the payload.
- After that, the control did not send Safe to the payload.

The rule also applies to a payload that only the panel activated.

Each move of a switch or a button to a Safe position sends Safe. This is also true if the control skips its center,
if other controls are in conflict, or if the device was lost during the move.
NOMAD cannot know if a control moved before the start, a reconnection, a preflight test or a change in Settings.
A control that is already at Safe then sends nothing. The Payloads panel shows this until a Safe is requested
or the control leaves that position. It also shows this if there is no aircraft to send the Safe to.

Controls of one payload that are in conflict at the start also send nothing until one of them moves. Then NOMAD sends Safe.
An axis must move by 5 % of its range for that.

If a different command holds the movement of an axis for more than 2 s, NOMAD does not send it later.
Move the axis to its center before you use it again. The Safe of a different payload does not hold an axis.
If you release the axis to its center in that time, NOMAD sends the center later. The movement to the center also
sends the center after a dropped movement, if the axis moved the payload before.

A Safe also retires the joystick axis of its payload. Move the axis to its center before you use it again.
The status tells this while the axis is not at its center.
A centered axis moves its payload only if the operator moved the axis off its center before.
After a start, a reconnection, a fault or a change in Settings, a centered axis thus sends nothing.
A Safe on the servo of a gimbal axis also stops the gimbal stick. Move the stick to its center before you use it again.
A Safe also stops the slider of its payload, until you release the slider and move it again.

Each payload in the Payloads panel shows its own result until its Safe is confirmed. The line below the payloads
shows only the last action. The panel shows a target only after NOMAD sent it. Before that, a slider shows "Selected".
Until the report, the panel shows for example "Target 1500 µs, sent, not confirmed".

| Status | Meaning |
|---|---|
| Safe requested. Nothing sent yet. | The link did not take a Safe, or a termination goes first. |
| Safe sent, not confirmed. NOMAD sends it again until the aircraft reports servo output 9. | No new report came. The payload stays locked. |
| Safe sent, not confirmed. Servo output 9 reports 2000 µs, not 1000 µs. NOMAD sends it again. | The aircraft did not do the Safe until now. |
| Safe not confirmed: the last write failed. | NOMAD tries again. |
| Safe confirmed: servo output 9 reports 1000 µs. | The payload is unlocked. This does not show physical motion. |
| Safe sent. The safety switch is on, so servo output 9 possibly has no pulses. | The Safe ended, and the payload stays locked. Release the switch, then send Safe again. |
| Safe sent. (A different cause) | The Safe ended, and the payload stays locked. Check it, then send Safe again. |
| Aircraft, link or settings changed. | The Safe ended with no confirmation. The text says if it was not sent. The payload of that aircraft stays locked. |

At exit, a payload that a joystick control holds goes to Safe. A latched payload does not move.
The exit waits 500 ms at most, so it cannot guarantee delivery or de-energization.

Video tracking requires explicit activation, verified imagery, calibrated limits,
fresh selected-aircraft telemetry and one active gimbal owner. Searching/Outside
never authorize steering. Stop, manual input and stale imagery require explicit
rearming. Receipt time is not exposure time; upstream frozen pixels can look fresh.

Fly follow sends GUIDED velocity setpoints only to an armed ArduCopter that the operator put in GUIDED.
It also needs active verified gimbal tracking and a fresh, projected target.
Mode change and disarm (at the next heartbeat) end it with no further message.
Exit of Mission Planner, Settings Save and selection of another aircraft end it with one zero-velocity hold to the
aircraft that NOMAD commanded, while its link is open. After a disconnect no hold is possible.
Settings does not open while fly follow or fly to here is active.
Any retire or disarm of gimbal tracking, or a new selection, ends it with one zero-velocity hold.
Loss of the target sends one zero-velocity hold; 3 s without a target ends it.
ArduPilot's guided timeout stops the aircraft if setpoints stop. Speed is limited to 5 m/s.
Depth obstacle data is late, partial and relative-scale: it is not an avoidance guarantee.
Standoff accuracy, avoidance and timeout behaviour need aircraft flight tests.

## Native fence setup and termination

Fence staging validates one inclusion polygon and selects the native Fence editor.
Mission/Fence/Rally drafts remain separate while the connection stays the same. A
new connection discards the drafts that are not on screen, and a notification names
them. Staging
neither uploads nor enables a fence; native Write/Read remains explicit.
Save needed drafts before unload. Aircraft containment requires actual configuration.

Parameter Apply requires captured target identity, fresh disarmed state, confirmation
and independent readback. Writes are sequential: failure/uncertainty stops the
remainder, retains earlier writes and requires another Read. Closing the page
cannot cancel an already-dispatched native helper. Readback is configuration evidence.

The optional [native termination](native-termination.md) extension owns its separate
descent/aerodynamic policy and latch onboard. The plugin discovers advertised
support before enabling its guarded request/configuration. The supported subgroup
writes controlled action 44, bounded descent rate and supported AFS RC/fence settings;
it does not select an RC channel or alter normal LAND/QLAND rates. Aircraft
commissioning, transmitter independence, loss response and Q02 acceptance remain
required. Total estimator/controller failure cannot guarantee controlled descent.

## Competition safety obligations

The source obligations remain binding acceptance work, not implementation claims.

| Source IDs | Required safety argument | Falsification evidence / release blocker |
|---|---|---|
| AE27-OPS-015 through AE27-OPS-020/035 | Aircraft termination is available in every mode independently of ground computer; failure of the termination/C2 path causes self-termination | Remove path/power/ground computer under load in Copter, fixed-wing and transition states; observe actual state/output, five-second activation entry and approved rapid self-termination; G7 |
| AE27-OPS-016/017 | Fixed-wing motor-off/full surfaces differs from rotary vertical descent of at least 2 m/s to touchdown | Independently observe surface outputs and measured descent/touchdown; LAND dispatch or configured speed is not proof; Q02/G7 |
| AE27-OPS-005/006/020/037/038 | All-mode containment includes non-convex boundary and 100 m AGL | Approved aircraft boundary and altitude enforcement, validated datum/terrain inputs, actual breach and loss-of-navigation tests; a staged native Fence draft does not establish an uploaded/enabled aircraft fence or satisfy this gate; G7 |
| AE27-NET-007/008 | Stay outside supplied traffic cylinders; stale traffic is unknown | Inject delayed/malformed tracks and prove operator response avoids intrusion; use the published keep-away fields (Q04) and an official test site; G4/G7 |
| AE27-T2-005/006 | Exactly one tracker attachment and at least 100 m horizontal offset after withdrawal through rest of window | Wrong/duplicate tracker and target moving toward sampling/return path; prove detection and approved intervention before encroachment; G6/G7 |
| AE27-OPS-024/031 | Under-15-kg project margin and physical ground propeller inhibit | Independent weighing and props-safe inhibit fault tests; G7 |


## Software evidence

[Development checks](development.md) cover native command arguments, target/input
retirement, profile validation/persistence, failure handling, UI lifetime, routing,
video ownership and vision. Host doubles test NOMAD logic; loopback peers test
native MP API interactions. Optional owned SITL/rendered checks exercise a controlled
native-API cohort; installed-host checks exercise a separate application lifecycle.
Firmware gates separately test onboard termination policy and package identity.

These are available checks, not an evergreen record of passing releases. Each
report must bind exact source/local changes, binary hashes, reviewed host and actual
fixtures/configuration. State passed, failed, skipped and unavailable separately.
Keep raw/private artifacts and run histories outside published docs, under ignored
local evidence. Do not infer an aircraft output, touchdown or safe mechanism from
a command ACK, simulator PWM, synthetic image or UI screenshot.

## Aircraft acceptance remains open

- Qualify actual Copter/Plane/QuadPlane firmware, controllers, frames and flight phases.
- Measure gimbal/output direction, mechanical travel, trim, payload feedback and
  physical Safe under power/link faults; software target angles are not measurements.
- Set and release the safety switch with a payload on an output of the main processor and on one of the IO processor.
  Compare the pulses, `SERVO_OUTPUT_RAW` and `SYS_STATUS`. SITL does not show this difference.
- Measure camera latency, capture freezes and real-scene detection/tracking accuracy.
  Synthetic centering and model confidence do not qualify selected-deer tracking.
- Demonstrate RC/LTE takeover and handback, independent termination, all-mode
  containment, loss responses and failsafe interactions on the chosen aircraft.
- Verify mass/endurance, official server/traffic/task exports, full Task 1/2
  rehearsals, installation/operator acceptance and organizer approval.

Source obligations remain in [CONOPS traceability](conops-requirements.md), with
unresolved decisions in [product scope](prd.md). Required PR checks and reviews
must be verified before merge. Release, installation and physical tests are
separate authorized operations.
