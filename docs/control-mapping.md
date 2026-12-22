# Standard control mapping

The same stick, switch and flight mode position does the same thing on each team
aircraft. A pilot can then change aircraft and keep the same habits.

**Status: proposal.** The pilots must approve this page before an aircraft uses it.
The values are in `scripts/config/control_mapping.json`.

## Sticks

| Channel | Function | Parameter |
|---|---|---|
| 1 | Roll | `RCMAP_ROLL` |
| 2 | Pitch | `RCMAP_PITCH` |
| 3 | Throttle | `RCMAP_THROTTLE` |
| 4 | Yaw | `RCMAP_YAW` |

`RC1_REVERSED` to `RC4_REVERSED` are 0. Set the stick direction in the transmitter model.

## Flight modes

The six mode buttons of the TX15 transmitter use channel 8 (`FLTMODE_CH`). The number in parentheses is the
ArduPilot value.

| Button | Function | Copter | QuadPlane | Plane |
|---|---|---|---|---|
| 1 | Return and land | RTL (6) | RTL (11) | RTL (11) |
| 2 | Loiter | Loiter (5) | QLOITER (19) | Loiter (12) |
| 3 | Stabilize | Stabilize (0) | QSTABILIZE (17) | Stabilize (2) |
| 4 | Fly by wire (Copter: AltHold) | AltHold (2) | FBWA (5) | FBWA (5) |
| 5 | Fly by wire, hold altitude (Plane: Manual, Copter: Loiter) | Loiter (5) | FBWB (6) | Manual (0) |
| 6 | Guided | Guided (4) | Guided (15) | Guided (15) |

- Buttons 1 to 3 and 6 do the same thing on each aircraft. Buttons 4 and 5 are for forward flight.
- A Copter has no forward flight. Its button 4 is AltHold, which does not need GPS. Its button 5 is Loiter.
- A QuadPlane has no Manual button. In Manual, the lift motors stop and the aircraft falls if it is in a hover.
- On a QuadPlane, FBWA and FBWB start forward flight. They are not hover modes.
- In Stabilize, the throttle stick controls the motors directly. Put the stick at the hover position before you press
  button 3.
- A fixed-wing Loiter flies a circle. It does not stop. A fixed-wing RTL flies a circle above home and does not land.

### Guided and missions

Button 6 gives the aircraft to the ground station:

1. Press button 6. A Copter or a QuadPlane stops and hovers. A Plane flies a circle.
2. In the ground station, start the mission, or use fly to here or fly follow. NOMAD fly follow needs a Copter in Guided.
3. To take control again, press a different button, for example Loiter.

In Guided, a Copter ignores the roll and pitch sticks. There is no mission button.

ArduPilot reads the mode buttons only when the channel changes. To take control from a mission, press a button that is
**different** from the last one. If you pressed button 6 before the mission, each of the other buttons takes control
immediately. If button 2 was the last one, button 2 alone does nothing. Press 3 and then 2.

### QuadPlane settings

| Parameter | Value | Result |
|---|---|---|
| `Q_RTL_MODE` | 1 | RTL flies home, changes to hover near home and lands vertically |
| `RTL_AUTOLAND` | 0 | ArduPilot does not arm if this and `Q_RTL_MODE` are both set |
| `Q_GUIDED_MODE` | 1 | Guided holds a hover, and hovers when it arrives at a point |
| `Q_OPTIONS` | Bit 2 off | A LAND item in a mission is also a vertical landing |

- With `Q_RTL_MODE` 0, RTL flies a circle above home and does not land. A radio failsafe in forward flight also uses RTL.
- RTL flies at `RTL_ALTITUDE` and then lands from `Q_RTL_ALT`. Set the two above the obstacles on the field.
- With `Q_GUIDED_MODE` 0, Guided in a hover starts forward flight. In simulation, it flew a circle at 25 m/s.
- Guided in forward flight goes back to a hover. In simulation, it stopped 106 m farther.
- With `Q_GUIDED_MODE` 1, a loiter item in a mission also becomes a hover. A loiter with a number of turns does not.
- Do not use QRTL on the button. It lands in the same way, but it goes down to about `Q_RTL_ALT` far from home. In
  simulation with 15 m, it was 15 m to 20 m high at 80 m from home.
- RTL from a hover that is far from home changes to forward flight. In simulation, it did this at 160 m and reached
  23 m/s. Test the change to forward flight before you hover far from home.

### Button values

Each button must give a different range on channel 8:

| Button | 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|
| PWM range | 1000 to 1230 | 1231 to 1360 | 1361 to 1490 | 1491 to 1620 | 1621 to 1749 | 1750 to 2000 |
| TX15 value | 1158 | 1293 | 1428 | 1563 | 1698 | 1833 |

The values of buttons 1 and 2 are from flight logs. The others are calculated, because the steps between the buttons are
equal. Compare them with channel 8 in Mission Planner before the first flight.

## Switches

An aircraft can leave out an optional function, but it cannot put the function on a different channel.

| Channel | Function | `RCx_OPTION` | Necessary |
|---|---|---|---|
| 5 | Arm and disarm | 153 | Each aircraft |
| 9 | EKF position source | 90 | Optional |
| 10 | Gimbal pitch | 213 | Optional |
| 11 | Gimbal yaw | 214 | Optional |
| 12 | Gimbal yaw lock | 163 | Optional |

These channels come from one Copter parameter file. The aircraft is not confirmed, and it is not a MegaQuad V1 file.
Compare them with MegaQuad V1 before you approve this page.

Channels 6, 7 and 13 to 16 are free. Do not use one function on two channels.

## Check an aircraft

1. In Mission Planner, open **Config > Full Parameter List** and click **Save to file**.
2. Run the check. You can give more than one file.

    ```powershell
    pixi run check-params aircraft.param
    ```

3. Read each difference. `decide` means that a person must select the correct value.
4. To get a small file with only the corrected values, add `--changes`:

    ```powershell
    pixi run check-params aircraft.param --changes fix.param
    ```

The check reads and writes files only. It does not connect to an aircraft.

## Change an aircraft

A mapping change can put a different function under a switch that the pilot knows.

1. Remove the propellers.
2. Save the current parameters as a backup.
3. Change the transmitter model and the aircraft together.
4. Move each stick and switch, and press each mode button. Compare the result with this page in Mission Planner.
5. Get approval from the pilot before the next flight.
