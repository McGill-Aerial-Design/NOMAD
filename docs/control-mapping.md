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

The flight mode channel is 6 (`FLTMODE_CH`). Use a three-position switch. The number in parentheses is the
ArduPilot value.

| Position | Function | Copter | QuadPlane | Plane |
|---|---|---|---|---|
| 1 and 2 | Stabilize | Stabilize (0) | QSTABILIZE (17) | Stabilize (2) |
| 3 and 4 | Hold altitude | AltHold (2) | QHOVER (18) | FBWB (6) |
| 5 and 6 | Hold position | Loiter (5) | QLOITER (19) | Loiter (12) |

- A three-position switch gives ArduPilot positions 1, 4 and 6 only. Each function has two positions, so a
  three-position and a six-position switch both work.
- Each step from Stabilize gives more help to the pilot. The pilot finds Stabilize and Hold position at the two
  ends of the switch without a look at the transmitter.
- A fixed-wing Loiter flies a circle. It does not stop.

## Switches

Return home has its own switch. It is then one movement from each flight mode, and in the same place on each aircraft.
An aircraft can leave out an optional function, but it cannot put the function on a different channel.

| Channel | Function | `RCx_OPTION` | Necessary |
|---|---|---|---|
| 5 | Arm and disarm | 153 | Each aircraft |
| 7 | Return home | 4 | Each aircraft |
| 8 | Forward flight | 92 | QuadPlane |
| 9 | EKF position source | 90 | Optional |
| 10 | Gimbal pitch | 213 | Optional |
| 11 | Gimbal yaw | 214 | Optional |
| 12 | Gimbal yaw lock | 163 | Optional |

- When you set the return home or forward flight switch to off, the aircraft goes to the mode of the flight mode switch.
- A movement of the flight mode switch also stops return home. The return home switch then has no effect until you
  set it to off and to on again.
- On a QuadPlane, `Q_RTL_MODE` must not be 0. With 0, return home flies a circle above home and does not land.
- On a QuadPlane, return home can change from hover to forward flight, because this uses less energy.
  Set `Q_RTL_MODE` to 3 to always return in hover.
- Channels 13 to 16 are free. Do not use one function on two channels.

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
