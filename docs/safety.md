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
explicit accepted Safe. Before disconnect/close, Safe/Stop and observe the result.
Onboard repeats retain native return behavior. An ACK is software acceptance.

### Payload Safe

NOMAD writes a payload Safe at once, also on a busy link, and again until the aircraft answers.
A Safe does not hold the link: a [termination](native-termination.md#request-during-a-different-request),
a parameter read or a request of Mission Planner does not wait for it.

1. The Safe first stops the activation of its payload. After that, NOMAD does not send the activation again.
2. NOMAD writes the Safe directly. Each payload gets its first Safe at once, without a wait for a different payload.
3. If no answer comes, NOMAD writes the Safe again each second. Several Safes take turns, with 4 frames each second at most.
   The oldest Safe gets two of three turns. Two Safes both go out again in 2 s at most, more Safes take longer.
4. An ACK counts for a Safe only if it cannot be the answer to a different command (see [ACK](#ack-of-a-payload-command)).
   Then the status is "Safe accepted" and the payload is unlocked.

A Safe ends only when the aircraft accepts or rejects it, when the aircraft or link changes, or at exit.
Until then, these actions wait:

- NOMAD refuses an activation of the same payload.
- The servo gimbal sends nothing while a servo payload command has no answer. The gimbal window shows "Waits for a payload command".
  The gimbal target does not move during the wait. Then tracking continues by itself from the last position that it sent.
  If the aircraft does not answer a Safe, this wait lasts as long as the Safe. A mount gimbal does not wait.
- The slider and the joystick axes of the other payloads wait. NOMAD sends their single activations.
- Settings cannot save. To end a Safe that gets no answer, disconnect Mission Planner. The payload stays locked.

If the link takes no data, a write does not return. The Safe goes on when the link takes data again.

### Payload commands

NOMAD writes each payload command directly and reads its ACK from the packets that Mission Planner receives.
This is an exception to the rule that Mission Planner sends the commands and owns the ACK and the retries. The reasons are:

- The helper of Mission Planner holds the link until the answer, or for 8 s without an answer.
  In that time, no Safe and no termination can use the helper.
- Nobody can stop its retries. It can send an activation again after the Safe.

An activation has the retries of Mission Planner: 4 writes at most, 2 s apart. NOMAD refuses an activation on a busy link.
A Safe of the payload, a change of the aircraft or link, and the exit stop these retries.

If only the ACK was lost, the aircraft gets the same command again:

| Command | Effect of the second frame |
|---|---|
| `DO_SET_SERVO`, `DO_SET_RELAY`, each Safe | None. The output is already at this value. |
| `DO_REPEAT_SERVO` (bidirectional servo) | The servo can move a second time. |
| `DO_REPEAT_RELAY` (relay pulse) | The pulse can occur a second time. |

A servo gimbal command with ACK still uses the helper of Mission Planner. Without an answer, it can hold the link for 8 s,
and a termination waits for it. This wait stays until the termination has its own write.
A Safe that goes out during such a gimbal command can get its confirmation some seconds later.

### ACK of a payload command

An ACK names only the type of the command, not its output. Thus NOMAD keeps a list of all servo and relay commands
of this computer, also those of Mission Planner itself. A command stays in the list until its ACK comes, or for 5 s.
While a payload command waits, NOMAD also keeps the commands to which an ACK can belong.

An ACK is certain for a command in two cases:

- Only frames of this command still wait for an ACK.
- More equal ACKs came than all other commands have frames in the list.

Until then, the Safe continues to go out. A confirmation can thus come later than the Safe itself.
After lost frames, one Safe needs up to 5 s more. Two or more Safes can need 10 s to 20 s. The status stays "not confirmed" until then.

If an ACK can be the answer to an activation or to a different command, the status is "Command sent, not confirmed".
This can occur when a Safe goes to a different payload at the same time, or in the 5 s after a lost ACK.
Most commands then go out again. A pulse, a repeat command and a servo position without confirmations do not:
an ACK also ends the retries of Mission Planner, and a second pulse could move the payload again.

- A hazardous payload, or a payload that is not a servo position, then needs a Safe before its next action.
- A nonhazardous servo position without confirmations continues. Each new position replaces the one before it.
  If no ACK comes, this payload also needs a Safe.
- The Payloads panel then shows the PWM that NOMAD sent, for example "Target 1500 µs, sent, not confirmed".
  A newer command, a gimbal command on the same channel, a Safe or a change of the aircraft or link ends this text.
  A command of Mission Planner, RC or a mission can move the payload while the text stays.

NOMAD ignores an ACK to a different ground station, if the aircraft names the station.
In two cases, an ACK can still end the wrong Safe or activation as "accepted" or "rejected". Look at the payload.

- The ACK comes more than 5 s after its command.
- The ACK of a gimbal command or of a Mission Planner command comes before NOMAD adds that command to the list.
  NOMAD adds it immediately after the write.

### Lock of a payload

After a Safe request or a command in doubt, the output of that payload is locked.
Only an accepted Safe for the same output (servo or relay, and channel) of the same aircraft (system and component) unlocks it.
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

A Safe also retires the joystick axis of its payload. Move the axis to its center before you use it again.
The status tells this while the axis is not at its center.
A centered axis moves its payload only if the operator moved the axis off its center before.
After a start, a reconnection, a fault or a change in Settings, a centered axis thus sends nothing.
A Safe on the servo of a gimbal axis also stops the gimbal stick. Move the stick to its center before you use it again.
A Safe also stops the slider of its payload, until you release the slider and move it again.

Each payload in the Payloads panel shows its own result until its Safe is accepted. The line below the payloads
shows only the last action. The panel shows a target only after NOMAD sent it. Before that, a slider shows "Selected".

| Status | Meaning |
|---|---|
| Safe requested. Nothing sent yet. | The link did not take a Safe. |
| Safe sent, not confirmed. NOMAD sends it again until the aircraft answers. | No certain ACK came. The payload stays locked. |
| Safe not confirmed: the last write failed. | NOMAD tries again. |
| Safe accepted. | The payload is unlocked. This does not show physical motion. |
| The aircraft rejected Safe. | The payload stays locked. Check it, then send Safe again. |
| Aircraft or link changed. | The Safe ended with no ACK. The text says if it was not sent. The payload of that aircraft stays locked. |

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
Mission/Fence/Rally drafts remain separate during the plugin session. Staging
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
