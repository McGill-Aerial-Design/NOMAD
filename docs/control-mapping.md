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

The flight mode channel is 6 (`FLTMODE_CH`). The number in parentheses is the ArduPilot value.

| Position | Function | Copter | QuadPlane | Plane |
|---|---|---|---|---|
| 1 | Return home | RTL (6) | QRTL (21) | RTL (11) |
| 2 | Hold position | Loiter (5) | QLOITER (19) | Loiter (12) |
| 3 | Hold altitude | AltHold (2) | QHOVER (18) | FBWB (6) |
| 4 | Stabilize | Stabilize (0) | QSTABILIZE (17) | Stabilize (2) |
| 5 | Free for this aircraft | | | |
| 6 | Free for this aircraft | | | |

A fixed-wing Loiter flies a circle. It does not stop.

## Switches

An aircraft can leave out a function, but it cannot put the function on a different channel.
Arm and disarm is necessary on each aircraft.

| Channel | Function | `RCx_OPTION` |
|---|---|---|
| 5 | Arm and disarm | 153 |
| 9 | EKF position source | 90 |
| 10 | Gimbal pitch | 213 |
| 11 | Gimbal yaw | 214 |
| 12 | Gimbal yaw lock | 163 |

Channels 7, 8 and 13 to 16 are free. Do not use one function on two channels.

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
4. Move each stick and switch. Compare the result with this page in Mission Planner.
5. Get approval from the pilot before the next flight.
