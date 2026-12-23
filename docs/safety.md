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

Mission Planner owns retries. An already-dispatched helper may finish after Stop,
profile change or unload. Unknown outcomes block activation replay until
explicit accepted Safe. Before disconnect/close, Safe/Stop and observe the result.
Onboard repeats retain native return behavior. An ACK is software acceptance.

### Payload Safe

A payload Safe goes first. Until it ends, NOMAD refuses its own gimbal, activation, parameter
and report requests as busy. Mission Planner's own requests continue.
Only a [termination](native-termination.md#request-during-a-different-request) request goes before a Safe.

1. If the link is busy, NOMAD writes the Safe directly at once. It writes it again each second until the link is free.
   After its first normal Safe, a payload does not write directly while the Safe of a different payload uses the link.
2. When the link is free, NOMAD sends the normal Safe with ACK and native retries.
   This last Safe is always necessary, because Mission Planner can send a pending activation again.
3. Only the ACK of the normal Safe gives "Safe accepted" and unlocks the payload.
4. If that ACK can be the answer to a different command, NOMAD does not count it. NOMAD waits until
   2 s pass with no such command, then it sends the Safe again. The payload stays locked until then.
5. If no ACK comes, NOMAD does not stop. It writes the Safe directly each second.
   It sends the normal Safe again after the next heartbeat of the aircraft, or after 10 s if no heartbeat comes.

A Safe ends only when the aircraft accepts or rejects it, when the aircraft or link changes, or at exit.
Until then, NOMAD refuses its other requests as busy, and Settings cannot save.
If the link takes no data, a direct write does not return. The Safe goes on when the link takes data again.

An ACK is in doubt if NOMAD wrote a different command of the same type in the 2 s before the Safe, or during it.
Examples are the Safe of a different payload, the servo gimbal stream, and a command that got no ACK in its first 2 s.
The ACK of the same Safe counts, if NOMAD wrote that Safe after the end of the last activation.
Mission Planner also waits 2 s for an ACK before it sends a command again.
On a quiet link or a new connection, the first ACK counts.

The same rule applies to an activation. If its ACK is in doubt, the status is "Command sent, not confirmed".
This occurs each time that servo gimbal tracking is active. It also occurs in the 2 s after a Safe on a busy link.

- A hazardous payload, or a payload that is not a servo position, then needs a Safe before its next action.
- A nonhazardous servo position without confirmations continues. Each new position replaces the one before it.
  If no ACK comes, this payload also needs a Safe.
- The Payloads panel then shows the PWM that NOMAD sent, for example "Target 1500 µs, sent, not confirmed".
  A newer command, a gimbal command on the same channel, a Safe or a change of the aircraft or link ends this text.
  NOMAD does not see the commands of Mission Planner, RC or a mission, so these can move the payload while the text stays.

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
shows only the last action. A payload with no accepted Safe also stays locked after a change in Settings.

| Status | Meaning |
|---|---|
| Safe requested. Nothing sent yet. | The link did not take a Safe. |
| Safe sent, not confirmed: the link is busy. | NOMAD wrote the Safe directly. It has no ACK. The payload can move again until Safe is accepted. |
| Safe sent, not confirmed: the ACK can be that of a different command. | NOMAD sends the Safe again after 2 s. |
| Safe not confirmed: the last write failed. | NOMAD tries again each second. |
| Sending Safe. Not confirmed yet. | The normal Safe waits for its ACK. |
| Safe accepted. | The payload is unlocked. This does not show physical motion. |
| The aircraft rejected Safe. | The payload stays locked. Check it, then send Safe again. |
| Safe not confirmed. NOMAD sends it again until the aircraft answers. | No ACK came. The payload stays locked. The Safe goes on. |
| No accepted Safe before the settings changed. | The payload stays locked. Check it, then send Safe. |
| Aircraft or link changed. | The Safe ended with no ACK. The text says if it was not sent. |

Mission Planner matches an ACK by command only, not by output. NOMAD knows only its own commands.
An ACK for a servo or relay command from Mission Planner, or an ACK that is more than 2 s late,
can thus still end a Safe or an activation as "accepted". Look at the payload.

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
