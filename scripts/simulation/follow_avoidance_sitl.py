# SPDX-License-Identifier: Apache-2.0
"""ArduCopter SITL check for NOMAD fly follow and depth obstacles. Runs the real firmware; never touches hardware.

It sends the exact message shapes TargetFollowController sends (GUIDED velocity + yaw, OBSTACLE_DISTANCE in
5-degree body sectors) and observes ArduPilot's own response:
  avoid    a fixed obstacle 25 m north stops a 3 m/s northward setpoint before it (simple avoidance)
  control  the same flight with clear sectors passes 25 m (so avoidance, not the setpoint, stopped it)
  timeout  setpoints stop; ArduPilot's guided timeout brings the copter to rest without any hold message
  loiter   LOITER with the pilot's pitch stick held forward stops before the same obstacle (no NOMAD setpoints)
  loiter-control  the same stick input with clear sectors passes 25 m
  goto     a GUIDED position target 50 m north ("Fly to here") with OA_TYPE 1 goes around a pole 25 m north
  goto-control  the same target with OA_TYPE 0 flies through the pole

Usage: python scripts/simulation/follow_avoidance_sitl.py --sitl "%USERPROFILE%/Documents/Mission Planner/sitl"
"""

import argparse
import math
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

from pymavlink import mavutil

INSTANCE = 7
PORT = 5760 + 10 * INSTANCE
SETPOINT_MASK = 1 | 2 | 4 | 64 | 128 | 256 | 2048  # TargetFollowController: velocity + yaw
# Video depth arrives late: a wide margin and gentle avoidance braking leave room for that delay.
PARAMS = {"PRX1_TYPE": 2, "AVOID_ENABLE": 7, "AVOID_MARGIN": 5, "AVOID_BEHAVE": 1, "AVOID_ACCEL_MAX": 1.5}
OBSTACLE_NORTH = 25.0


# BendyRuler path planning for GUIDED position targets, as in scenarios/follow-avoidance.parm.
PATH_PARAMS = {"OA_TYPE": 1, "GUID_OPTIONS": 64}


def start(sitl: Path, work: Path, extra: dict) -> subprocess.Popen:
    defaults = work / "defaults.parm"
    text = (sitl / "default_params" / "copter.parm").read_text()
    params = {**PARAMS, **extra}
    defaults.write_text(text + "".join(f"\n{name} {value}" for name, value in params.items()) + "\n")
    return subprocess.Popen(
        [
            str(sitl / "ArduCopter.exe"),
            "--model",
            "+",
            "--speedup",
            "1",
            "--wipe",
            "--instance",
            str(INSTANCE),
            "--home",
            "45.5,-73.6,50,0",
            "--defaults",
            str(defaults),
        ],
        cwd=work,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )


def connect() -> mavutil.mavfile:
    deadline = time.monotonic() + 60
    while time.monotonic() < deadline:
        try:
            link = mavutil.mavlink_connection(f"tcp:127.0.0.1:{PORT}", source_system=255)
            if link.wait_heartbeat(timeout=10):
                for message in (
                    mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED,
                    mavutil.mavlink.MAVLINK_MSG_ID_HEARTBEAT,
                    mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE,
                ):
                    link.mav.command_long_send(
                        link.target_system,
                        link.target_component,
                        mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                        0,
                        message,
                        100000,
                        0,
                        0,
                        0,
                        0,
                        0,
                    )
                return link
        except OSError:
            time.sleep(1)
    raise RuntimeError("SITL did not answer within 60 s")


def obstacles(link, north_now: float, obstacle: bool) -> None:
    distances = [65535] * 72
    ahead = OBSTACLE_NORTH - north_now
    if obstacle and ahead <= 40:
        distances[0] = int(max(ahead, 1) * 100)  # at or past the obstacle it stays at minimum range
    link.mav.obstacle_distance_send(
        int(time.time() * 1e6), 4, distances, 5, 100, 4000, 0, 0, mavutil.mavlink.MAV_FRAME_BODY_FRD
    )


def velocity(link, north: float, east: float) -> None:
    link.mav.set_position_target_local_ned_send(
        0,
        link.target_system,
        link.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED,
        SETPOINT_MASK,
        0,
        0,
        0,
        north,
        east,
        0,
        0,
        0,
        0,
        0,
        0,
    )


def position(link, timeout: float = 2):
    message = link.recv_match(type="LOCAL_POSITION_NED", blocking=True, timeout=timeout)
    if message is None:
        raise RuntimeError("no LOCAL_POSITION_NED")
    return message


def takeoff(link) -> None:
    deadline = time.monotonic() + 120
    position(link, 90)  # the EKF origin exists once local position streams
    link.set_mode("GUIDED")
    while time.monotonic() < deadline:
        obstacles(link, 0, False)
        link.arducopter_arm()
        if link.recv_match(type="HEARTBEAT", blocking=True, timeout=1) and link.motors_armed():
            break
    else:
        raise RuntimeError("copter did not arm")
    link.mav.command_long_send(
        link.target_system, link.target_component, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, 10
    )
    while time.monotonic() < deadline:
        obstacles(link, 0, False)
        if -position(link).z > 9.5:
            return
    raise RuntimeError("takeoff did not reach 9.5 m")


def fly(link, seconds: float, obstacle: bool) -> float:
    """Stream the northward setpoint and obstacle sectors at 10 Hz; return the furthest north reached."""
    furthest, end = 0.0, time.monotonic() + seconds
    north = position(link).x
    while time.monotonic() < end:
        obstacles(link, north, obstacle)
        velocity(link, 3, 0)
        north = position(link).x
        furthest = max(furthest, north)
        time.sleep(0.1)
    return furthest


def loiter(link, seconds: float, obstacle: bool) -> float:
    """Hold the pitch stick forward in LOITER (RC override as a pilot); return the furthest north reached."""
    link.set_mode("LOITER")
    furthest, end = 0.0, time.monotonic() + seconds
    north = position(link).x
    while time.monotonic() < end:
        obstacles(link, north, obstacle)
        # Roll and yaw centred, pitch forward (below 1500), throttle centred to hold altitude.
        link.mav.rc_channels_override_send(
            link.target_system, link.target_component, 1500, 1300, 1500, 1500, 0, 0, 0, 0
        )
        north = position(link).x
        furthest = max(furthest, north)
        time.sleep(0.1)
    return furthest


def pole_sectors(north: float, east: float, yaw: float) -> list:
    """Body-frame sectors for a 1 m pole at (OBSTACLE_NORTH, 0), as NOMAD Depth would report it."""
    distances = [65535] * 72
    dn, de = OBSTACLE_NORTH - north, -east
    distance = math.hypot(dn, de)
    if distance <= 40:
        bearing = (math.degrees(math.atan2(de, dn) - yaw) + 360) % 360
        half = math.degrees(math.atan2(0.5, max(distance, 0.5)))
        for offset in range(-int(half) - 2, int(half) + 3):
            distances[int(((bearing + offset) % 360) // 5)] = int(max(distance - 0.5, 1) * 100)
    return distances


def goto(link, seconds: float) -> tuple:
    """Send one GUIDED position target 50 m north and the pole sectors at 10 Hz; return (closest, furthest)."""
    link.mav.set_position_target_local_ned_send(
        0,
        link.target_system,
        link.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED,
        0b110111111000,  # position only
        50,
        0,
        -10,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
    )
    closest, furthest, end, yaw = 99.0, 0.0, time.monotonic() + seconds, 0.0
    while time.monotonic() < end:
        attitude = link.recv_match(type="ATTITUDE", blocking=False)
        yaw = attitude.yaw if attitude else yaw
        p = position(link)
        link.mav.obstacle_distance_send(
            int(time.time() * 1e6),
            4,
            pole_sectors(p.x, p.y, yaw),
            5,
            100,
            4000,
            0,
            0,
            mavutil.mavlink.MAV_FRAME_BODY_FRD,
        )
        closest = min(closest, math.hypot(OBSTACLE_NORTH - p.x, p.y))
        furthest = max(furthest, p.x)
        if p.x > 48:
            break
        time.sleep(0.1)
    return closest, furthest


def run(sitl: Path, scenario: str) -> str:
    work = Path(tempfile.mkdtemp(prefix="nomad-follow-sitl-"))
    process = start(sitl, work, PATH_PARAMS if scenario == "goto" else {})
    try:
        link = connect()
        takeoff(link)
        if scenario == "timeout":
            fly(link, 4, False)
            stopped = time.monotonic()
            speed = 9.9
            while time.monotonic() - stopped < 8:
                obstacles(link, 0, False)
                p = position(link)
                speed = math.hypot(p.vx, p.vy)
                if time.monotonic() - stopped > 5 and speed < 0.3:
                    waited = time.monotonic() - stopped
                    return f"PASS timeout: under 0.3 m/s ({speed:.2f}) {waited:.1f} s after setpoints stopped"
            raise AssertionError(f"FAIL timeout: still {speed:.2f} m/s 8 s after setpoints stopped")
        if scenario.startswith("goto"):
            closest, furthest = goto(link, 120)
            result = f"closest to the pole {closest:.1f} m, furthest north {furthest:.1f} m"
            if scenario == "goto" and (closest < 2 or furthest < 45):
                raise AssertionError(f"FAIL goto: {result}; it must pass the pole and reach the target")
            if scenario == "goto-control" and closest > 1.5:
                raise AssertionError(f"FAIL goto-control: {result}; without OA_TYPE it should fly through")
            return f"PASS {scenario}: {result}"
        if scenario.startswith("loiter"):
            furthest = loiter(link, 20, scenario == "loiter")
        else:
            furthest = fly(link, 20, scenario == "avoid")
        if scenario in ("avoid", "loiter") and not 5 < furthest < OBSTACLE_NORTH - 1:
            raise AssertionError(f"FAIL {scenario}: furthest north {furthest:.1f} m (obstacle {OBSTACLE_NORTH} m)")
        if scenario in ("control", "loiter-control") and furthest <= OBSTACLE_NORTH + 5:
            raise AssertionError(f"FAIL control: furthest north {furthest:.1f} m; clear sectors should not stop it")
        return f"PASS {scenario}: furthest north {furthest:.1f} m (obstacle at {OBSTACLE_NORTH} m)"
    finally:
        process.kill()
        process.wait(10)
        shutil.rmtree(work, ignore_errors=True)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--sitl", type=Path, required=True, help="folder with ArduCopter.exe and default_params")
    parser.add_argument(
        "scenarios",
        nargs="*",
        default=["avoid", "control", "timeout", "loiter", "loiter-control", "goto", "goto-control"],
    )
    args = parser.parse_args()
    failed = 0
    for scenario in args.scenarios:
        try:
            print(run(args.sitl, scenario), flush=True)
        except Exception as error:  # report each scenario separately
            failed += 1
            print(f"FAIL {scenario}: {error}", flush=True)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
