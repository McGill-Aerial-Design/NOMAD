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
| 1 | Return home | RTL (6) | QRTL (21) | RTL (11) |
| 2 | Mission | Auto (3) | Auto (10) | Auto (10) |
| 3 | Forward flight | Loiter (5) | FBWA (5) | FBWA (5) |
| 4 | Hold position | Loiter (5) | QLOITER (19) | Loiter (12) |
| 5 | Hold altitude | AltHold (2) | QHOVER (18) | FBWB (6) |
| 6 | Stabilize | Stabilize (0) | QSTABILIZE (17) | Stabilize (2) |

- The pilot can find the two end buttons by touch: Return home and Stabilize.
- In Stabilize, the throttle stick controls the motors directly. Thus Stabilize is not beside Mission or Forward
  flight, where the throttle stick can be low.
- A Copter has no forward flight mode. Button 3 is then the same as button 4.
- A fixed-wing Loiter flies a circle. It does not stop.
- QRTL always ends in a landing. An RTL that a failsafe starts must also end in a landing. On a QuadPlane, set
  `Q_RTL_MODE` to 1, 2 or 3. With 0, RTL flies a circle above home and does not land.
- If the QuadPlane uses a landing mission (`RTL_AUTOLAND` 1 or 2 with a `DO_LAND_START` item), `Q_RTL_MODE` must be
  0. New ArduPilot versions do not arm when the two parameters are set. The check cannot see the mission.

Each button must give a different range on channel 8:

| Button | 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|
| PWM | 1000 to 1230 | 1231 to 1360 | 1361 to 1490 | 1491 to 1620 | 1621 to 1749 | 1750 to 2000 |

## Switches

An aircraft can leave out an optional function, but it cannot put the function on a different channel.

| Channel | Function | `RCx_OPTION` | Necessary |
|---|---|---|---|
| 5 | Arm and disarm | 153 | Each aircraft |
| 9 | EKF position source | 90 | Optional |
| 10 | Gimbal pitch | 213 | Optional |
| 11 | Gimbal yaw | 214 | Optional |
| 12 | Gimbal yaw lock | 163 | Optional |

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
