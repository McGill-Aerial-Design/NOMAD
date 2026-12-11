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
  forest   a GUIDED position target 80 m north through a seeded dense trunk corridor, true sectors (planner bound)
  forest-control  the same corridor with OA_TYPE 0 must hit a trunk (so the corridor really blocks the line)
  forest-open  60 m of open ground, the same corridor, then open ground to a target 200 m north, with WP_SPD 10 and
           the OA_SPD_NEAR limit (patches/ardupilot-oa-speed-limit.patch; Mission Planner's SITL refuses the parameter)
  forest-walled  the forest corridor between two walls and with a wall behind the start: it must fly through the trees
  blind-turn  hover facing east with a trunk 28 m north, then a GUIDED position target 80 m north with OA_TYPE 1;
           sectors come from the camera view (CameraView), so the trunk is unknown until the nose turns to it
  blind-turn-control  the same flight with true sectors in every direction (so the view, not the turn, decides)

--sitl takes Mission Planner's sitl folder (ArduCopter.exe) or an arducopter binary from an ArduPilot build tree.
forest reports reach, time, closest trunk clearance, collisions and path length; --seeds, --latency-ms set the case.
--camera makes forest send only what the camera view confirmed (CameraView), not true sectors in every direction.
--points makes forest send OBSTACLE_DISTANCE_3D points (the nearest surface point of each trunk), not 5-degree sectors.
blind-turn reports the same; --hfov and --scan-hz set the camera view, --trunk-m the trunk distance.
--param NAME=VALUE adds a parameter to every case; the case fails when ArduPilot does not report that value back.

Usage: python scripts/simulation/follow_avoidance_sitl.py --sitl "%USERPROFILE%/Documents/Mission Planner/sitl"
"""

import argparse
import collections
import math
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

from pymavlink import mavutil
from wildlife import forest  # the same corridor as the Gazebo forest scene

INSTANCE = 7  # --instance; each instance listens on 5760 + 10 * INSTANCE, so runs can go side by side
SETPOINT_MASK = 1 | 2 | 4 | 64 | 128 | 256 | 2048  # TargetFollowController: velocity + yaw
# Video depth arrives late: a wide margin and gentle avoidance braking leave room for that delay.
PARAMS = {"PRX1_TYPE": 2, "AVOID_ENABLE": 7, "AVOID_MARGIN": 5, "AVOID_BEHAVE": 1, "AVOID_ACCEL_MAX": 1.5}
OBSTACLE_NORTH = 25.0


# BendyRuler path planning for GUIDED position targets, and the 3 m/s cap, as in scenarios/follow-avoidance.parm.
PATH_PARAMS = {"OA_TYPE": 1, "GUID_OPTIONS": 64, "WP_SPD": 3}
# forest-open: a 10 m/s ceiling that the patched BendyRuler speed limit lowers near returns ahead of a 90-degree view.
SPEED_PARAMS = {"WP_SPD": 10, "OA_SPD_NEAR": 3, "OA_SPD_VIEW": 35}
OPEN_SHIFT_M, OPEN_GOAL_NORTH = 60.0, 200.0


def start(sitl: Path, work: Path, extra: dict) -> subprocess.Popen:
    defaults = work / "defaults.parm"
    # Mission Planner's sitl folder, or an arducopter binary in an ArduPilot build tree (build/sitl/bin).
    executable = sitl if sitl.is_file() else sitl / "ArduCopter.exe"
    parm = sitl.parents[3] / "Tools/autotest/default_params" if sitl.is_file() else sitl / "default_params"
    text = (parm / "copter.parm").read_text()
    params = {**PARAMS, **extra}
    defaults.write_text(text + "".join(f"\n{name} {value}" for name, value in params.items()) + "\n")
    return subprocess.Popen(
        [
            str(executable),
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
            link = mavutil.mavlink_connection(f"tcp:127.0.0.1:{5760 + 10 * INSTANCE}", source_system=255)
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


def check_params(link, params: dict) -> None:
    """Fail when ArduPilot does not hold a requested parameter: an unknown name in defaults is silently ignored."""
    for name, value in params.items():
        link.param_fetch_one(name)
        reply = link.recv_match(
            type="PARAM_VALUE", blocking=True, timeout=5, condition=f"PARAM_VALUE.param_id == '{name}'"
        )
        if reply is None or abs(reply.param_value - float(value)) > 1e-3:
            raise RuntimeError(f"parameter {name} is {reply.param_value if reply else 'unknown'}, not {value}")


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


FOREST_GOAL_NORTH, VEHICLE_RADIUS = 80.0, 0.35
WALL_EAST_M = 16.5  # trunks reach 15.5 m east or west; a wall here leaves no way around the corridor


def walls() -> list:
    """Posts 1 m apart: a wall each side of the corridor and one behind the start, as (north, east, radius)."""
    sides = [(float(north), side * WALL_EAST_M, 0.5) for north in range(-15, 91) for side in (-1, 1)]
    return sides + [(-15.0, float(east), 0.5) for east in range(-16, 17)]


POINT_LIMIT = 60  # nearest trunks per OBSTACLE_DISTANCE_3D batch; ArduPilot queues at most OA_DB_QUEUE_SIZE points


def points(trees: list, north: float, east: float, yaw: float, roll: float = 0.0, pitch: float = 0.0) -> list:
    """Body FRD metres to the nearest surface point of each trunk within 40 m at the vehicle's height, nearest first.

    ArduPilot rotates each point by the full attitude and BendyRuler measures margins in 3D, so a point sent with
    z = 0 lands below the path while the vehicle pitches forward; the level vector is rotated into the body here.
    """
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    found = []
    for tree_north, tree_east, radius in trees:
        dn, de = tree_north - north, tree_east - east
        distance = math.hypot(dn, de)
        if distance > 40:
            continue
        bearing, surface = math.atan2(de, dn) - yaw, max(distance - radius, 1)
        ahead, side = surface * math.cos(bearing), surface * math.sin(bearing)
        found.append((surface, cp * ahead, cr * side + sr * sp * ahead, -sr * side + cr * sp * ahead))
    return [point[1:] for point in sorted(found)[:POINT_LIMIT]]


def sectors(trees: list, north: float, east: float, yaw: float) -> list:
    """Body-frame 5-degree sectors (cm) to each trunk surface within 40 m, as perfect Depth would report it."""
    distances = [65535] * 72
    for tree_north, tree_east, radius in trees:
        dn, de = tree_north - north, tree_east - east
        distance = math.hypot(dn, de)
        if distance > 40:
            continue
        bearing = math.degrees(math.atan2(de, dn) - yaw) % 360
        half = math.degrees(math.asin(min(1.0, radius / max(distance, radius))))
        for offset in range(-int(half) - 2, int(half) + 3):
            index = int(((bearing + offset) % 360) // 5)
            distances[index] = min(distances[index], int(max(distance - radius, 1) * 100))
    return distances


class CameraView:
    """What NOMAD Depth can report: only trunks its forward camera confirmed, by the ObstacleMemory rules.

    A scan sees trunks within 40 m inside the horizontal field of view, also while the view turns. A trunk is
    confirmed by 3 of the last 10 scans, within 2 s and 0.1 s or more apart, and is reported for 10 s after its last
    confirmation.
    Depth itself is taken as exact: the 2026-12-02 crash log showed 20.5 m reported for a 21.4 m trunk.
    """

    def __init__(self, trees: list, hfov_degrees: float, scan_hz: float):
        self.trees, self.half_view, self.period = trees, hfov_degrees / 2, 1 / scan_hz
        self.hits = [[] for _ in trees]  # (scan number, seconds) of each hit
        self.confirmed = [None] * len(trees)
        self.last = None  # seconds of the previous scan
        self.scans = 0

    def seen(self, now: float, north: float, east: float, yaw: float) -> list:
        """Trunks confirmed in the last 10 s, after this scan."""
        heading = math.degrees(yaw)
        if self.last is None or now - self.last >= self.period:
            self.last = now
            self.scans += 1
            for index, (tree_north, tree_east, _) in enumerate(self.trees):
                dn, de = tree_north - north, tree_east - east
                bearing = (math.degrees(math.atan2(de, dn)) - heading + 180) % 360 - 180
                if math.hypot(dn, de) > 40 or abs(bearing) > self.half_view:
                    continue
                hits = [(n, t) for n, t in self.hits[index] if now - t <= 2 and self.scans - n < 10]
                self.hits[index] = hits = hits + [(self.scans, now)]
                if len(hits) >= 3 and now - hits[0][1] >= 0.1:
                    self.confirmed[index] = now
        return [tree for tree, at in zip(self.trees, self.confirmed) if at is not None and now - at <= 10]

    def sectors(self, now: float, north: float, east: float, yaw: float) -> list:
        return sectors(self.seen(now, north, east, yaw), north, east, yaw)


def face(link, heading_degrees: float, view) -> None:
    """Yaw in place to an absolute heading and hold 3 s, sending what the camera sees (or no sectors)."""
    link.mav.command_long_send(
        link.target_system,
        link.target_component,
        mavutil.mavlink.MAV_CMD_CONDITION_YAW,
        0,
        heading_degrees,
        30,
        0,
        0,
        0,
        0,
        0,
    )
    deadline, steady = time.monotonic() + 30, None
    while time.monotonic() < deadline:
        p = position(link)
        attitude = link.messages.get("ATTITUDE")
        yaw = attitude.yaw if attitude else 0.0
        distances = view.sectors(time.monotonic(), p.x, p.y, yaw) if view else [65535] * 72
        link.mav.obstacle_distance_send(
            int(time.time() * 1e6), 4, distances, 5, 100, 4000, 0, 0, mavutil.mavlink.MAV_FRAME_BODY_FRD
        )
        if abs((math.degrees(yaw) - heading_degrees + 180) % 360 - 180) < 3:
            steady = steady or time.monotonic()
            if time.monotonic() - steady > 3:
                return
        else:
            steady = None
        time.sleep(0.1)
    raise RuntimeError(f"copter did not hold heading {heading_degrees} deg")


def forest_goto(
    link, trees: list, latency: float, seconds: float, view=None, goal=FOREST_GOAL_NORTH, as_points=False
) -> dict:
    """One GUIDED position target past the corridor; sectors or points at 10 Hz (true, or the camera view), late."""
    link.mav.set_position_target_local_ned_send(
        0,
        link.target_system,
        link.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED,
        0b110111111000,
        goal,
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
    started, pending = time.monotonic(), collections.deque()
    clearance, collisions, length, last, inside, furthest = 99.0, 0, 0.0, None, False, 0.0
    while time.monotonic() - started < seconds:
        p = position(link)
        # The latest attitude: position() drops queued ATTITUDE messages, link.messages keeps the newest.
        attitude = link.messages.get("ATTITUDE")
        yaw = attitude.yaw if attitude else 0.0
        visible = view.seen(time.monotonic(), p.x, p.y, yaw) if view else trees
        if as_points:
            report = points(visible, p.x, p.y, yaw, attitude.roll, attitude.pitch) if attitude else []
        else:
            report = sectors(visible, p.x, p.y, yaw)
        pending.append((time.monotonic(), report))
        while len(pending) > 1 and time.monotonic() - pending[1][0] >= latency:
            pending.popleft()
        if as_points:
            # One batch shares time_boot_ms; ArduPilot rebuilds its boundary when a new time arrives. No points is one
            # zero point, which ArduPilot discards but still counts as data (as NOMAD sends it).
            batch = int((time.monotonic() - started) * 1000) + 1
            for forward, right, down in pending[0][1] or [(0, 0, 0)]:
                link.mav.obstacle_distance_3d_send(
                    batch, 4, mavutil.mavlink.MAV_FRAME_BODY_FRD, 65535, forward, right, down, 1.0, 40.0
                )
        else:
            link.mav.obstacle_distance_send(
                int(time.time() * 1e6), 4, pending[0][1], 5, 100, 4000, 0, 0, mavutil.mavlink.MAV_FRAME_BODY_FRD
            )
        nearest = min(math.hypot(p.x - n, p.y - e) - r for n, e, r in trees)
        clearance = min(clearance, nearest)
        collisions += nearest < VEHICLE_RADIUS and not inside  # count entries, not samples
        inside = nearest < VEHICLE_RADIUS
        length += math.hypot(p.x - last[0], p.y - last[1]) if last else 0.0
        last, furthest = (p.x, p.y), max(furthest, p.x)
        if math.hypot(goal - p.x, p.y) < 3:
            break
        time.sleep(0.1)
    return {
        "reached": math.hypot(goal - last[0], last[1]) < 3,
        "seconds": time.monotonic() - started,
        "clearance_m": clearance,
        "collisions": collisions,
        "path_ratio": length / goal,
        "furthest_north_m": furthest,
    }


def run(
    sitl: Path,
    scenario: str,
    seed: int = 0,
    latency: float = 0.0,
    hfov: float = 90,
    scan_hz: float = 4,
    params: dict = None,
    trunk: float = 28,
    camera: bool = False,
    as_points: bool = False,
) -> str:
    work = Path(tempfile.mkdtemp(prefix="nomad-follow-sitl-"))
    path_planning = scenario in ("goto", "forest", "forest-open", "forest-walled") or scenario.startswith("blind-turn")
    speed = SPEED_PARAMS if scenario == "forest-open" else {}
    extra = {**(PATH_PARAMS if path_planning else {}), **speed, **(params or {})}
    process = start(sitl, work, extra)
    try:
        link = connect()
        check_params(link, extra)
        takeoff(link)
        if scenario.startswith("blind-turn"):
            trees = [(trunk, 0.0, 0.5)]
            view = CameraView(trees, hfov, scan_hz) if scenario == "blind-turn" else None
            face(link, 90, view)
            result = forest_goto(link, trees, latency, 90, view)
            text = (
                f"{scenario} trunk {trunk:.0f} m hfov {hfov:.0f} deg scan {scan_hz:.1f} Hz "
                + f"latency {latency * 1000:.0f} ms: "
                + ", ".join(
                    f"{key} {value:.2f}" if isinstance(value, float) else f"{key} {value}"
                    for key, value in result.items()
                )
            )
            if not result["reached"] or result["collisions"]:
                raise AssertionError(text)
            return "PASS " + text
        if scenario.startswith("forest"):
            trees, goal = forest(seed), FOREST_GOAL_NORTH
            if scenario == "forest-open":
                trees, goal = [(north + OPEN_SHIFT_M, east, radius) for north, east, radius in trees], OPEN_GOAL_NORTH
            if scenario == "forest-walled":
                trees = trees + walls()
            view = CameraView(trees, hfov, scan_hz) if camera else None
            result = forest_goto(link, trees, latency, 150, view, goal, as_points)
            text = (
                f"{scenario} {'camera' if camera else 'true'} {'points' if as_points else 'sectors'} seed {seed} "
                + f"latency {latency * 1000:.0f} ms trees {len(trees)}: "
                + ", ".join(
                    f"{key} {value:.2f}" if isinstance(value, float) else f"{key} {value}"
                    for key, value in result.items()
                )
            )
            if scenario != "forest-control" and (not result["reached"] or result["collisions"]):
                raise AssertionError(text)
            if scenario == "forest-control" and not result["collisions"]:
                raise AssertionError(text + "; without OA_TYPE the corridor should be hit")
            return "PASS " + text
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
    global INSTANCE
    parser = argparse.ArgumentParser()
    parser.add_argument("--sitl", type=Path, required=True, help="folder with ArduCopter.exe and default_params")
    parser.add_argument(
        "scenarios",
        nargs="*",
        default=[
            "avoid",
            "control",
            "timeout",
            "loiter",
            "loiter-control",
            "goto",
            "goto-control",
            "blind-turn",
            "blind-turn-control",
        ],
    )
    parser.add_argument("--seeds", type=int, nargs="+", default=[1, 2, 3, 4, 5], help="forest corridors")
    parser.add_argument("--latency-ms", type=float, default=0, help="forest and blind-turn sector delivery delay")
    parser.add_argument("--hfov", type=float, default=90, help="blind-turn camera horizontal field of view, degrees")
    # The 2026-12-02 crash: a trunk 29 m off the nose, on the line to the target.
    parser.add_argument("--trunk-m", type=float, default=28, help="blind-turn trunk distance north, metres")
    parser.add_argument("--camera", action="store_true", help="forest sends the camera view, not true sectors")
    parser.add_argument("--points", action="store_true", help="forest sends OBSTACLE_DISTANCE_3D points, not sectors")
    # NOMAD Depth has no fixed rate; the crash log confirmed 3 scans about 0.8 s after the turn ended.
    parser.add_argument("--scan-hz", type=float, default=4, help="blind-turn depth scans per second")
    parser.add_argument("--param", action="append", default=[], metavar="NAME=VALUE", help="extra ArduPilot parameter")
    parser.add_argument("--instance", type=int, default=INSTANCE, help="SITL instance, for side-by-side runs")
    args = parser.parse_args()
    INSTANCE = args.instance
    params = dict(item.split("=", 1) for item in args.param)
    failed = 0
    for scenario in args.scenarios:
        for seed in args.seeds if scenario.startswith("forest") else [0]:
            try:
                print(
                    run(
                        args.sitl,
                        scenario,
                        seed,
                        args.latency_ms / 1000,
                        args.hfov,
                        args.scan_hz,
                        params,
                        args.trunk_m,
                        args.camera,
                        args.points,
                    ),
                    flush=True,
                )
            except Exception as error:  # report each scenario separately
                failed += 1
                print(f"FAIL {scenario}: {error}", flush=True)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
