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
--plugin-points sends points by the plugin's rule (PluginFeed); with --camera only what the camera view confirmed.
forest also reports path over the oracle (the shortest path with the same clearance), stops and reversals.
--corridor-dir reads each case and seed's corridor from JSON there, or writes it, so other tools fly the same one.
--results appends each run's result as one JSON line.
blind-turn reports the same; --hfov and --scan-hz set the camera view, --trunk-m the trunk distance.
--param NAME=VALUE adds a parameter to every case; the case fails when ArduPilot does not report that value back.

Usage: python scripts/simulation/follow_avoidance_sitl.py --sitl "%USERPROFILE%/Documents/Mission Planner/sitl"
"""

import argparse
import collections
import heapq
import json
import math
import re
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np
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
    process = subprocess.Popen(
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
    try:
        only_mine(process)
    except BaseException:
        process.kill()
        process.wait(30)
        raise
    return process


def listeners(ports: set[int]) -> dict[int, set[str]]:
    """Process ids that listen on each of these TCP ports of this system; "unknown" for a process of another user."""
    windows = sys.platform == "win32"
    command = ["netstat", "-ano", "-p", "TCP"] if windows else ["ss", "-Hltnp"]
    found = {}
    for line in subprocess.run(command, capture_output=True, text=True, check=True).stdout.splitlines():
        row = line.split()
        if windows and not (len(row) == 5 and row[0] == "TCP" and row[2].endswith(":0")):
            continue
        port = int(row[1 if windows else 3].rsplit(":", 1)[1])
        if port in ports:
            pids = {row[4]} if windows else set(re.findall(r"pid=(\d+)", line)) or {"unknown"}
            found[port] = found.get(port, set()) | pids
    return found


def only_mine(process: subprocess.Popen) -> None:
    """Before the first packet: only this SITL may listen on the ports of its instance. Else a run flies another one."""
    first = 5760 + 10 * INSTANCE
    deadline = time.monotonic() + 30
    while time.monotonic() < deadline:
        found = listeners({first, first + 2, first + 3})
        others = {port: sorted(pids - {str(process.pid)}) for port, pids in found.items() if pids - {str(process.pid)}}
        if others:
            raise RuntimeError(
                f"SITL instance {INSTANCE} is in use: {others} (port: process ids). Use another --instance."
            )
        if process.poll() is not None:
            raise RuntimeError(f"SITL instance {INSTANCE} ended at its start with code {process.returncode}")
        if first in found:
            return
        time.sleep(0.5)
    raise RuntimeError(f"SITL instance {INSTANCE} did not listen on port {first} within 30 s")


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


def velocity(link, north: float, east: float, yaw_degrees: float = 0.0) -> None:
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
        math.radians(yaw_degrees),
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


def takeoff(link, feed=None) -> None:
    """Arm in GUIDED and climb to 10 m; feed(link) sends the proximity data, else clear sectors."""
    feed = feed or (lambda link: obstacles(link, 0, False))
    deadline = time.monotonic() + 120
    position(link, 90)  # the EKF origin exists once local position streams
    link.set_mode("GUIDED")
    while time.monotonic() < deadline:
        feed(link)
        link.arducopter_arm()
        if link.recv_match(type="HEARTBEAT", blocking=True, timeout=1) and link.motors_armed():
            break
    else:
        raise RuntimeError("copter did not arm")
    link.mav.command_long_send(
        link.target_system, link.target_component, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, 10
    )
    while time.monotonic() < deadline:
        feed(link)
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


def oracle_length(trees: list, start: tuple, goal: tuple, clearance: float, reach: float = 3.0) -> float:
    """Shortest path from start to within reach of goal that keeps clearance from every trunk surface: 8-connected
    A* on a 0.25 m grid over the true trunks, then string-pulled (VideoLifetimeTests.OracleLength). No planner can
    be shorter. None when no such path exists inside 40 m east or west."""
    cell, min_north, min_east = 0.25, min(start[0], goal[0]) - 15, -40.0
    rows, columns = int((max(start[0], goal[0]) + 5 - min_north) / cell) + 1, int(80 / cell) + 1
    free = bytearray(b"\x01") * (rows * columns)
    for north, east, radius in trees:
        limit = radius + clearance
        for row in range(
            max(0, int((north - limit - min_north) / cell)), min(rows, int((north + limit - min_north) / cell) + 2)
        ):
            for column in range(
                max(0, int((east - limit - min_east) / cell)), min(columns, int((east + limit - min_east) / cell) + 2)
            ):
                if (min_north + row * cell - north) ** 2 + (min_east + column * cell - east) ** 2 < limit**2:
                    free[row * columns + column] = 0

    def at(index: int) -> tuple:
        return min_north + index // columns * cell, min_east + index % columns * cell

    def remaining(index: int) -> float:
        north, east = at(index)
        return max(0.0, math.hypot(goal[0] - north, goal[1] - east) - reach)

    first = round((start[0] - min_north) / cell) * columns + round((start[1] - min_east) / cell)
    if not free[first]:
        return None
    cost, parent, queue, last = {first: 0.0}, {first: first}, [(remaining(first), 0.0, first)], None
    while queue:
        _, spent, index = heapq.heappop(queue)
        if spent > cost[index]:
            continue
        if remaining(index) == 0:
            last = index
            break
        row, column = divmod(index, columns)
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                r, c = row + dr, column + dc
                if (dr or dc) and 0 <= r < rows and 0 <= c < columns and free[r * columns + c]:
                    step, following = spent + cell * math.hypot(dr, dc), r * columns + c
                    if step < cost.get(following, math.inf):
                        cost[following], parent[following] = step, index
                        heapq.heappush(queue, (step + remaining(following), step, following))
    if last is None:
        return None
    path = [last]
    while path[-1] != first:
        path.append(parent[path[-1]])
    path.reverse()

    def sight(a: int, b: int) -> bool:
        (ra, ca), (rb, cb) = divmod(a, columns), divmod(b, columns)
        steps = int(math.hypot(rb - ra, cb - ca) * 2) + 1
        return all(
            free[round(ra + (rb - ra) * s / steps) * columns + round(ca + (cb - ca) * s / steps)]
            for s in range(steps + 1)
        )

    length, anchor = 0.0, 0
    for index in range(1, len(path)):
        if index == len(path) - 1 or not sight(path[anchor], path[index + 1]):
            length += math.dist(at(path[anchor]), at(path[index]))
            anchor = index
    return length


POINT_LIMIT = 60  # nearest trunks per OBSTACLE_DISTANCE_3D batch; ArduPilot queues at most OA_DB_QUEUE_SIZE points


def points(trees: list, north: float, east: float, yaw: float, roll: float = 0.0, pitch: float = 0.0) -> list:
    """Body FRD metres to the nearest surface point of each trunk within 40 m at the vehicle's height, nearest first.

    ArduPilot rotates each point by the full attitude and BendyRuler measures margins in 3D, so a point sent with
    z = 0 lands below the path while the vehicle pitches forward; the level vector is rotated into the body here.
    """
    found = []
    for tree_north, tree_east, radius in trees:
        dn, de = tree_north - north, tree_east - east
        distance = math.hypot(dn, de)
        if distance > 40:
            continue
        bearing, surface = math.atan2(de, dn) - yaw, max(distance - radius, 1)
        found.append((surface, surface * math.cos(bearing), surface * math.sin(bearing)))
    return [body(ahead, side, roll, pitch) for _, ahead, side in sorted(found)[:POINT_LIMIT]]


def body(ahead: float, side: float, roll: float, pitch: float) -> tuple:
    """A level (forward, right) point as body FRD at the vehicle's height (ObstacleMemory.Body)."""
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    return cp * ahead, cr * side + sr * sp * ahead, -sr * side + cr * sp * ahead


class PluginFeed:
    """The points the plugin sends: ObstacleMemory confirmation and ObstacleMemory.Points, on exact depth.

    Each scan casts 1-degree rays (inside the camera view, or all around without one) to the nearest trunk surface
    within 40 m. A 1 m cell is confirmed when 3 scans within 2 s hit it or a cell next to it, and is sent for 10 s
    after its last confirmation at the mean of its hits. Points: the nearest confirmed cell per 5-degree bin (at
    least 1 m), so at most 72, nearest first, levelled to the vehicle.
    ponytail: trunks never move, so seen-through clearing and the turn rule are left out.
    """

    def __init__(self, trees: list, hfov_degrees: float = None, scan_hz: float = 4):
        self.trees = np.array(trees, dtype=float).reshape(-1, 3)
        half = (hfov_degrees or 360) / 2
        self.offsets = np.radians(np.arange(-half, half + (1e-9 if hfov_degrees else 0), 1.0))
        self.period, self.last, self.scans, self.cells = 1 / scan_hz, None, 0, {}

    def scan(self, now: float, north: float, east: float, yaw: float) -> None:
        if self.last is not None and now - self.last < self.period:
            return
        self.last, self.scans = now, self.scans + 1
        relative = self.trees[:, :2] - (north, east)
        near = np.hypot(relative[:, 0], relative[:, 1]) < 41
        relative, radius = relative[near], self.trees[near, 2]
        angles = yaw + self.offsets
        rays = np.stack([np.cos(angles), np.sin(angles)], axis=1)
        along = rays @ relative.T
        off2 = (relative**2).sum(axis=1) - along**2
        inside = (along > 0) & (off2 <= radius**2)
        ranges = np.where(inside, along - np.sqrt(np.maximum(radius**2 - off2, 0)), np.inf).min(axis=1, initial=np.inf)
        touched = set()
        for (ray_north, ray_east), distance in zip(rays, ranges):
            if distance > 40:
                continue
            hit_north, hit_east = north + distance * ray_north, east + distance * ray_east
            key = (math.floor(hit_east), math.floor(hit_north))
            cell = self.cells.setdefault(key, {"hits": [], "north": 0.0, "east": 0.0, "points": 0, "confirmed": None})
            cell["north"], cell["east"], cell["points"] = (
                cell["north"] + hit_north,
                cell["east"] + hit_east,
                cell["points"] + 1,
            )
            if key not in touched:
                touched.add(key)
                cell["hits"] = (cell["hits"] + [(self.scans, now)])[-6:]
        for x, y in touched:
            scans = {
                scan
                for dx in (-1, 0, 1)
                for dy in (-1, 0, 1)
                for scan, at in self.cells.get((x + dx, y + dy), {"hits": []})["hits"]
                if now - at <= 2
            }
            if len(scans) >= 3:
                self.cells[(x, y)]["confirmed"] = now

    def points(self, now: float, north: float, east: float, yaw: float) -> list:
        """Level (forward, right) metres, nearest confirmed cell per 5-degree bin, nearest first."""
        nearest = {}
        for cell in self.cells.values():
            if cell["confirmed"] is None or now - cell["confirmed"] > 10:
                continue
            dn, de = cell["north"] / cell["points"] - north, cell["east"] / cell["points"] - east
            horizontal = math.hypot(dn, de)
            if horizontal > 40:
                continue
            bearing, distance = math.atan2(de, dn) - yaw, max(1.0, horizontal)
            index = round(math.degrees(bearing) % 360 / 5) % 72
            if index not in nearest or nearest[index][0] > distance:
                nearest[index] = (distance, distance * math.cos(bearing), distance * math.sin(bearing))
        return [point[1:] for point in sorted(nearest.values())]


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
    link, trees: list, latency: float, seconds: float, view=None, goal=FOREST_GOAL_NORTH, as_points=False, feed=None
) -> dict:
    """One GUIDED position target past the corridor; sectors or points at 10 Hz (true, the camera view or the plugin
    feed), late. A stop is a fall under 0.3 m/s after leaving the start; a reversal is a course change over 90 degrees
    within 2 s while over 0.5 m/s."""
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
    stops, reversals, moving, courses, start = 0, 0, False, [], None
    while time.monotonic() - started < seconds:
        p = position(link)
        # The latest attitude: position() drops queued ATTITUDE messages, link.messages keeps the newest.
        attitude = link.messages.get("ATTITUDE")
        yaw = attitude.yaw if attitude else 0.0
        visible = view.seen(time.monotonic(), p.x, p.y, yaw) if view and not feed else trees
        if feed:
            feed.scan(time.monotonic(), p.x, p.y, yaw)
            level = feed.points(time.monotonic(), p.x, p.y, yaw)
            report = [body(ahead, side, attitude.roll, attitude.pitch) for ahead, side in level] if attitude else []
        elif as_points:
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
        now, speed, start = time.monotonic(), math.hypot(p.vx, p.vy), start or (p.x, p.y)
        if math.dist(start, (p.x, p.y)) > 2:
            stops += moving and speed < 0.3
            moving = speed >= 0.3
        if speed > 0.5:
            course = math.atan2(p.vy, p.vx)
            courses = [(at, c) for at, c in courses if now - at <= 2]
            if any(abs((course - c + math.pi) % (2 * math.pi) - math.pi) > math.pi / 2 for _, c in courses):
                reversals, courses = reversals + 1, []
            courses.append((now, course))
        nearest = min(math.hypot(p.x - n, p.y - e) - r for n, e, r in trees)
        clearance = min(clearance, nearest)
        collisions += nearest < VEHICLE_RADIUS and not inside  # count entries, not samples
        inside = nearest < VEHICLE_RADIUS
        length += math.hypot(p.x - last[0], p.y - last[1]) if last else 0.0
        last, furthest = (p.x, p.y), max(furthest, p.x)
        if math.hypot(goal - p.x, p.y) < 3:
            break
        time.sleep(0.1)
    reached = math.hypot(goal - last[0], last[1]) < 3
    oracle = oracle_length(trees, start, (goal, 0.0), max(clearance, VEHICLE_RADIUS)) if reached else None
    return {
        "reached": reached,
        "seconds": time.monotonic() - started,
        "clearance_m": clearance,
        "collisions": collisions,
        "path_ratio": length / goal,
        "furthest_north_m": furthest,
        "path_m": length,
        "oracle_m": oracle,
        "path_over_oracle": length / oracle if oracle else None,
        "stops": stops,
        "reversals": reversals,
    }


def corridor(scenario: str, seed: int, folder: Path = None) -> tuple:
    """(trunks, goal north, walls) for a forest case. With a folder, the corridor is read from
    <folder>/<scenario>-seed<seed>.json when it exists, else written there: north, east, radius in metres from the
    takeoff point; the start is (0, 0) and the goal is (goal_north, 0)."""
    path = folder / f"{scenario}-seed{seed}.json" if folder else None
    if path and path.exists():
        data = json.loads(path.read_text())
        return [tuple(t) for t in data["trees"]], data["goal"][0], [tuple(w) for w in data["walls"]]
    trees, goal = forest(seed), FOREST_GOAL_NORTH
    if scenario == "forest-open":
        trees, goal = [(north + OPEN_SHIFT_M, east, radius) for north, east, radius in trees], OPEN_GOAL_NORTH
    fence = walls() if scenario == "forest-walled" else []
    if path:
        data = {"scenario": scenario, "seed": seed, "start": [0.0, 0.0], "goal": [goal, 0.0], "reach_m": 3.0}
        data |= {"vehicle_radius_m": VEHICLE_RADIUS, "trees": trees, "walls": fence}
        path.write_text(json.dumps(data, indent=1) + "\n")
    return trees, goal, fence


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
    plugin_points: bool = False,
    corridor_dir: Path = None,
    results: Path = None,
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
            trees, goal, fence = corridor(scenario, seed, corridor_dir)
            trees = trees + fence
            view = CameraView(trees, hfov, scan_hz) if camera else None
            feed = PluginFeed(trees, hfov if camera else None, scan_hz) if plugin_points else None
            result = forest_goto(link, trees, latency, 150, view, goal, as_points or plugin_points, feed)
            feed_name = "plugin-points" if plugin_points else "points" if as_points else "sectors"
            if results:
                with results.open("a") as out:
                    record = {"scenario": scenario, "seed": seed, "camera": camera, "feed": feed_name}
                    out.write(json.dumps({**record, "latency_s": latency, "params": extra, **result}) + "\n")
            text = (
                f"{scenario} {'camera' if camera else 'true'} {feed_name} seed {seed} "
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
    parser.add_argument("--plugin-points", action="store_true", help="forest sends points by the plugin's rule")
    parser.add_argument("--corridor-dir", type=Path, help="read forest corridors as JSON here, or write them")
    parser.add_argument("--results", type=Path, help="append each forest result as a JSON line")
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
                        args.plugin_points,
                        args.corridor_dir,
                        args.results,
                    ),
                    flush=True,
                )
            except Exception as error:  # report each scenario separately
                failed += 1
                print(f"FAIL {scenario}: {error}", flush=True)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
