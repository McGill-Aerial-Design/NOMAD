# Standard control mapping

The same stick, switch and flight mode position does the same thing on each team
aircraft. A pilot can then change aircraft and keep the same habits.

**Status: approved on 2026-12-21.** Do the preflight test on this page before an aircraft flies with it.
The **Controls** page in NOMAD compares an aircraft with this mapping and corrects it.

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
| 4 | Forward flight 1 | AltHold (2) | FBWA (5) | FBWA (5) |
| 5 | Forward flight 2 | Loiter (5) | FBWB (6) | Manual (0) |
| 6 | Guided | Guided (4) | Guided (15) | Guided (15) |

- Buttons 1 to 3 and 6 select the same modes on each aircraft. Buttons 4 and 5 are for forward flight.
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
equal. The preflight test shows the mode of each button.

## Switches

An aircraft can leave out an optional function, but it cannot put the function on a different channel.

| Channel | Function | `RCx_OPTION` | Necessary |
|---|---|---|---|
| 5 | Arm and disarm | 153 | Each aircraft |
| 9 | EKF position source | 90 | Optional |
| 10 | Gimbal pitch | 213 | Optional |
| 11 | Gimbal yaw | 214 | Optional |
| 12 | Gimbal yaw lock | 163 | Optional |

Keep these channels the same on new aircraft. Change an old aircraft to agree with this page, not the opposite.

Channels 6, 7 and 13 to 16 are free. Do not use one function on two channels.

## Check and correct an aircraft

![Controls page with the differences from the team standard](images/controls.png)

A correction can put a different function under a switch that the pilot knows. Change the transmitter model at the same time.

1. Remove the propellers.
2. Connect the aircraft in Mission Planner.
3. In NOMAD, click **Controls**. The check starts automatically and shows each difference.
4. Click **Fix settings…**, read the list and confirm. The aircraft must be on the ground and disarmed.
5. Restart the aircraft. NOMAD sees the new start and then offers the preflight test. If the aircraft sends no clock
   (`ATTITUDE`), connect it again. The test stays off until then, also if you leave the page.
6. Do the preflight test.

On this page, a control is a stick, a button or a switch. A setting is a value on the aircraft.

NOMAD reads each corrected setting back from the aircraft. **Undo…** writes the original values again. It is available
until the connection or the selected aircraft changes. If you go to a different NOMAD page during a correction, the correction
continues and a notification gives the result. If you leave NOMAD, the remaining changes are not sent.

If a correction stops before its end, NOMAD reads the last setting again. The table then gives one result for each setting:

- **Changed**: the aircraft has the new value.
- **Not changed**: the aircraft has the previous value.
- **Not known**: the aircraft did not answer. Do not fly. Fix the settings again, or undo. You cannot start the test before
  the aircraft answers.

NOMAD does not correct the settings below **You must change these in Mission Planner**. A person must choose the function of
that channel, or the aircraft does not have that parameter. The table gives the reason.

## Preflight test

![Preflight test with the controls that are left](images/controls-test.png)

The test shows each control and its function on the connected aircraft. The functions come from the aircraft parameters
and from the active NOMAD profile.

1. Remove the propellers and turn on the transmitter.
2. In NOMAD, click **Controls**, and then click **Start test**.
3. Move each stick to its two ends. Look at the direction on the screen.
4. Press each mode button, and wait for its check mark. For the button that is already on, press a different button first.
5. Move each switch to its two ends. Hold each position for one second.
6. Move each ground station control.
7. Move the arm switch last. It arms the aircraft.
8. Click **All correct** if each function and direction was correct. If not, click **Report wrong control** at any
   time.
   Click it before you move a different control: the page then names the control that moved last.
9. After the test, move each on/off switch of the ground station one time. Then its function agrees with its position.

- The controls that have no signal are first, then the controls that wait for a movement. A control goes to **Moved** at the
  end of the list after its full travel.
- If a ground station control has the group **Function not available**, the active profile has no payload or action for it.
  Set the function in NOMAD Settings, **Inputs**.
- NOMAD knows only that a control moved. You decide if its function and direction are correct. The test is complete only
  after your answer.
- A mode button gets a check mark when the aircraft reports the mode of that button after you press it. If the aircraft
  keeps a different mode for 3 seconds, the page shows this mode and removes the check mark.
- The result of a test goes away when the aircraft starts again or a control setting changes. A radio can keep its
  connection while you change the aircraft. In that case, connect again, so that NOMAD reads the settings of the new one.
- When the aircraft arms, the page shows **AIRCRAFT ARMED. Keep clear.** and the control to disarm it.
- Without an aircraft, the button is **Test ground station**. That test does not include the transmitter.
- A stick gets a check mark only when it gets near its two calibrated ends (within 10%). If it does not, calibrate the
  radio in Mission Planner.
- The transmitter still controls the aircraft during the test. A mode button changes the mode.
- Ground station controls do nothing until the test stops or the aircraft arms. If a control holds a payload when the
  test starts, that payload goes to Safe. If the joystick is lost during the test, each payload that it moved goes to
  Safe.
- This is only for the controls in NOMAD Settings, **Inputs**. The gimbal arrow keys and the Mission Planner joystick
  continue to work.
- When the aircraft arms, the ground station controls work again. Put each one in its center position first. When it
  disarms, the test takes them again, and a payload that a control holds goes to Safe.
- The test stops when you go to a different page, when an aircraft connects, or when the aircraft does not respond.
