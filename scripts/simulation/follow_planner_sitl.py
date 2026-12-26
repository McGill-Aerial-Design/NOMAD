# SPDX-License-Identifier: Apache-2.0
"""ArduCopter SITL check for the C# fly-follow path planner. Runs the real firmware; never touches hardware.

The video test harness (mission_planner/tests/video/bin/VideoLifetimeTests.exe, case "path planner on ArduCopter
SITL") runs the real ObstacleMemory, follow law, PathPlanner and stop rule against a seeded trunk corridor. This
script gives it ArduCopter SITL as the aircraft: it sends each setpoint as a GUIDED velocity, keeps real time
(0.05 s a step) and answers each step with the newest LOCAL_POSITION_NED from the start point. ArduPilot gets clear
proximity data, so only NOMAD avoids the trunks. GUID_TIMEOUT is set to --hold, and the planner assumes it.

Each run prints reach, collisions (a pass nearer than 0.35 m to a trunk), nearest trunk surface and time.
The exit code is 1 when a run collides, fails or, without --stall, does not reach its goal.
Usage: python scripts/simulation/follow_planner_sitl.py --sitl "%USERPROFILE%/Documents/Mission Planner/sitl"
       [--seeds 1-10] [--walled] [--hold 0.5] [--stall 3] [--parallel 4]
--stall S stops NOMAD's setpoints at S + 1.3 * seed seconds; ArduCopter then flies the last one for --hold.
Build the harness first: pixi run test-plugin-video -Filter "path planner on ArduCopter SITL".
--driver "dotnet GotoDriver.dll" flies a go-to on Linux or Windows instead (mission_planner/tests/goto): it reads the
--case corridor that follow_avoidance_sitl.py --corridor-dir wrote and flies to its goal at --speed. Each go-to run
reports the forest metrics of follow_avoidance_sitl.py and appends them to --results as one JSON line.
The driver flies PlannedGoToLaw (NOMAD fly to here): CMD carries a yaw and STATE the SITL heading, which the
driver's camera follows. --face DEG yaws the copter in place first (180: the goal starts behind it).
--plugin-points sends ArduPilot the plugin-rule points of the camera view, 0.3 s late (PluginFeed), so its simple
avoidance acts; --param NAME=VALUE (for example AVOID_MARGIN=2) sets ArduPilot parameters. --variant names the rows.
--withhold is the plugin's feed: the empty batch (one zero point) on the ground and in the climb, 2 s of plugin-rule
points in the hover before the go-to, then no proximity message while the go-to flies. --quiet S waits S s with
no message before the first setpoint (the plugin's quiet start). With --driver, --stall stops
forwarding the driver's setpoints at that time; the run ends GUID_TIMEOUT + 6 s later.
--report-every and --report-late give the driver a position report each so many seconds, so many seconds late.
"""

import argparse
import json
import math
import os
import shlex
import shutil
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import follow_avoidance_sitl as h

ROOT = Path(__file__).resolve().parents[2]
EXE = ROOT / "mission_planner/tests/video/bin/VideoLifetimeTests.exe"
MISSION_PLANNER = Path(r"C:\Program Files (x86)\Mission Planner")
STEP = 0.05


def newest(link):
    sample = h.position(link)
    while True:
        later = link.recv_match(type="LOCAL_POSITION_NED", blocking=False)
        if later is None:
            return sample
        sample = later


class Track:
    """The forest_goto metrics of follow_avoidance_sitl.py from each STATE sent: a stop is a fall under 0.3 m/s after
    leaving the start, a reversal a course change over 90 degrees within 2 s while over 0.5 m/s."""

    def __init__(self, trees: list):
        self.trees, self.clearance, self.collisions, self.inside, self.length = trees, 99.0, 0, False, 0.0
        self.last, self.stops, self.moving, self.reversals, self.courses = None, 0, False, 0, []

    def add(self, now: float, north: float, east: float, vn: float, ve: float) -> None:
        speed = math.hypot(vn, ve)
        if math.hypot(north, east) > 2:
            self.stops += self.moving and speed < 0.3
            self.moving = speed >= 0.3
        if speed > 0.5:
            course = math.atan2(ve, vn)
            self.courses = [(at, c) for at, c in self.courses if now - at <= 2]
            if any(abs((course - c + math.pi) % (2 * math.pi) - math.pi) > math.pi / 2 for _, c in self.courses):
                self.reversals, self.courses = self.reversals + 1, []
            self.courses.append((now, course))
        nearest = min(math.hypot(north - n, east - e) - r for n, e, r in self.trees)
        self.clearance = min(self.clearance, nearest)
        self.collisions += nearest < h.VEHICLE_RADIUS and not self.inside
        self.inside = nearest < h.VEHICLE_RADIUS
        self.length += math.dist(self.last, (north, east)) if self.last else 0.0
        self.last = (north, east)


def fly(
    sitl: Path,
    instance: int,
    seed: int,
    walled: bool,
    hold: float,
    stall: float,
    driver: str = None,
    case: str = "forest",
    corridor_dir: Path = None,
    speed: float = 3.0,
    results: Path = None,
    params: dict = None,
    face: float = None,
    plugin_points: bool = False,
    variant: str = "nomad",
    withhold: bool = False,
    quiet: float = 0.0,
    report_every: float = STEP,
    report_late: float = 0.0,
) -> str:
    h.INSTANCE = instance  # each run is its own process, so the module global is its own
    work = Path(tempfile.mkdtemp(prefix="nomad-planner-"))
    params = {"GUID_TIMEOUT": hold, **(params or {})}
    process = h.start(sitl, work, params)
    harness = None
    try:
        link = h.connect()
        h.check_params(link, params)
        h.takeoff(link, empty if withhold else None)
        link.mav.command_long_send(link.target_system, link.target_component, 511, 0, 32, 20000, 0, 0, 0, 0, 0)
        if face is not None:
            turn(link, face)
        origin = newest(link)
        environment = dict(
            os.environ,
            NOMAD_SITL_SEED=str(seed),
            NOMAD_SITL_WALLED="1" if walled else "0",
            NOMAD_SITL_HOLD=repr(hold),
            NOMAD_SITL_STALL="" if stall is None else repr(stall),
        )
        track, command = None, [str(EXE), str(MISSION_PLANNER), "--filter", "path planner on ArduCopter SITL"]
        feed, pending = None, []
        if driver:
            trees, goal, fence = h.corridor(case, seed, corridor_dir)
            track = Track(trees + fence)
            feed = h.PluginFeed(trees + fence, 90, 4) if plugin_points or withhold else None
            if withhold:
                prefeed(link, feed, origin)
                time.sleep(quiet)  # the plugin's quiet start: no message until ArduPilot drops the points
            command = shlex.split(driver) + [str(corridor_dir / f"{case}-seed{seed}.json"), repr(hold), repr(speed)]
            command += [repr(report_every), repr(report_late)]
        started = time.monotonic()
        harness = subprocess.Popen(
            command,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
            bufsize=1,
            env=environment,
        )
        tick, result = time.monotonic(), None
        for line in harness.stdout:
            words = line.split()
            if line.startswith("SITL> CMD") and not stalled(stall, started, driver):
                h.velocity(link, float(words[2]), float(words[3]), float(words[4]) if len(words) > 4 else 0.0)
            elif line.startswith("SITL> STEP"):
                tick += STEP
                time.sleep(max(0.0, tick - time.monotonic()))
                p = newest(link)
                attitude = link.messages.get("ATTITUDE")
                yaw = attitude.yaw if attitude else 0.0
                if driver and stall is not None and time.monotonic() - started > stall + hold + 6:
                    break
                if withhold:
                    pass  # NOMAD's planner commands: no proximity message (EmbeddedVideoPlayer.Depth.cs)
                elif feed and attitude:
                    send_points(link, feed, pending, p.x - origin.x, p.y - origin.y, attitude)
                else:
                    h.obstacles(link, 0, False)
                if track:
                    track.add(time.monotonic(), p.x - origin.x, p.y - origin.y, p.vx, p.vy)
                heading = f" {math.degrees(yaw)!r}" if driver else ""
                harness.stdin.write(f"STATE {p.x - origin.x!r} {p.y - origin.y!r} {p.vx!r} {p.vy!r}{heading}\n")
                harness.stdin.flush()
            elif line.startswith("SITL> RESULT"):
                result = line[len("SITL> RESULT ") :].strip()
            elif "FAIL" in line or "Exception" in line:
                result = result or "harness failed: " + line.strip()
        h.velocity(link, 0, 0)
        if track:
            if track.last is None:
                raise RuntimeError("The go-to driver stopped before its first step")
            reached = math.dist(track.last, (goal, 0.0)) < 3
            clearance = max(track.clearance, h.VEHICLE_RADIUS)
            oracle = h.oracle_length(track.trees, (0.0, 0.0), (goal, 0.0), clearance) if reached else None
            record = {"scenario": case, "seed": seed, "feed": "nomad-planner", "variant": variant, "speed": speed}
            record |= {"params": params, "face": face, "plugin_points": plugin_points, "withhold": withhold}
            record |= {"stall_s": stall, "quiet_s": quiet}
            record |= {"report_every_s": report_every, "report_late_s": report_late}
            record |= {"hold_s": hold, "reached": reached, "seconds": time.monotonic() - started}
            record |= {"clearance_m": track.clearance, "collisions": track.collisions, "path_m": track.length}
            record |= {"oracle_m": oracle, "path_over_oracle": track.length / oracle if oracle else None}
            record |= {"stops": track.stops, "reversals": track.reversals, "driver": result}
            if results:
                with results.open("a") as out:
                    out.write(json.dumps(record) + "\n")
            return f"seed {seed} {case}: {json.dumps(record)}"
        return f"seed {seed} {'walled' if walled else 'forest'}: {result or 'no result'}"
    except Exception as error:  # report and continue with the next seed
        return f"seed {seed} {'walled' if walled else 'forest'}: ERROR {error}"
    finally:
        if harness is not None:
            harness.kill()
        process.kill()
        process.wait(10)
        shutil.rmtree(work, ignore_errors=True)


def turn(link, degrees: float) -> None:
    """Yaw in place to a heading with zero-velocity GUIDED setpoints, and hold it 2 s."""
    deadline, steady = time.monotonic() + 60, None
    while time.monotonic() < deadline:
        h.velocity(link, 0, 0, degrees)
        h.obstacles(link, 0, False)
        newest(link)
        attitude = link.messages.get("ATTITUDE")
        if attitude and abs((math.degrees(attitude.yaw) - degrees + 180) % 360 - 180) < 3:
            steady = steady or time.monotonic()
            if time.monotonic() - steady > 2:
                return
        else:
            steady = None
        time.sleep(0.1)
    raise RuntimeError(f"copter did not hold heading {degrees} deg")


def stalled(stall: float, started: float, driver: str) -> bool:
    """True once a driver run passed its --stall time: NOMAD or its link stopped."""
    return bool(driver) and stall is not None and time.monotonic() - started > stall


def empty(link) -> None:
    """The plugin's batch without a confirmed obstacle: one zero OBSTACLE_DISTANCE_3D point (TargetFollow.cs)."""
    batch = int(time.monotonic() * 1000) % 2**32 + 1
    link.mav.obstacle_distance_3d_send(batch, 4, h.mavutil.mavlink.MAV_FRAME_BODY_FRD, 65535, 0, 0, 0, 1.0, 40.0)


def prefeed(link, feed, origin) -> None:
    """2 s of plugin-rule points every 0.2 s in the hover before the go-to: NOMAD does not command yet."""
    pending, end = [], time.monotonic() + 2
    while time.monotonic() < end:
        p = newest(link)
        attitude = link.messages.get("ATTITUDE")
        if attitude:
            send_points(link, feed, pending, p.x - origin.x, p.y - origin.y, attitude)
        time.sleep(0.2)


def send_points(link, feed, pending: list, north: float, east: float, attitude) -> None:
    """The plugin-rule points of the camera view as one OBSTACLE_DISTANCE_3D batch, 0.3 s late (forest_goto)."""
    now = time.monotonic()
    feed.scan(now, north, east, attitude.yaw)
    level = feed.points(now, north, east, attitude.yaw)
    pending.append((now, [h.body(ahead, side, attitude.roll, attitude.pitch) for ahead, side in level]))
    while len(pending) > 1 and now - pending[1][0] >= 0.3:
        pending.pop(0)
    batch = int(now * 1000) % 2**32 + 1
    for forward, right, down in pending[0][1] or [(0, 0, 0)]:
        link.mav.obstacle_distance_3d_send(
            batch, 4, h.mavutil.mavlink.MAV_FRAME_BODY_FRD, 65535, forward, right, down, 1.0, 40.0
        )


def passed(line: str, stall: float = None) -> bool:
    """True when this result line of fly() has no error, no collision and, without --stall, an arrival."""
    if "ERROR" in line or ("collisions 0" not in line and '"collisions": 0' not in line):
        return False
    return stall is not None or "reached 1" in line or '"reached": true' in line


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--sitl", type=Path, required=True, help="folder with ArduCopter.exe and default_params")
    parser.add_argument("--seeds", default="1-10", help="first-last seed")
    parser.add_argument("--walled", action="store_true", help="close the corridor sides and start with walls")
    parser.add_argument("--hold", type=float, default=0.5, help="GUID_TIMEOUT in seconds")
    parser.add_argument("--stall", type=float, help="NOMAD sends nothing from this many seconds on (link loss)")
    parser.add_argument("--parallel", type=int, default=4, help="SITL instances side by side")
    parser.add_argument("--instance", type=int, default=30, help="first SITL instance (ports 5760 + 10 * n)")
    parser.add_argument("--driver", help="go-to driver command, e.g. 'dotnet GotoDriver.dll' (not the Windows bench)")
    parser.add_argument("--case", default="forest", help="go-to corridor: forest, forest-walled or forest-open")
    parser.add_argument("--corridor-dir", type=Path, help="corridor JSON files (follow_avoidance_sitl.py)")
    parser.add_argument("--speed", type=float, default=3.0, help="go-to speed cap, m/s (BendyRuler runs use WP_SPD 3)")
    parser.add_argument("--results", type=Path, help="append each go-to result as a JSON line")
    parser.add_argument("--param", action="append", default=[], metavar="NAME=VALUE", help="ArduPilot parameter")
    parser.add_argument("--face", type=float, help="yaw in place to this heading before the go-to (degrees)")
    parser.add_argument("--plugin-points", action="store_true", help="send ArduPilot the plugin-rule points")
    parser.add_argument("--variant", default="nomad", help="variant name in --results")
    parser.add_argument("--withhold", action="store_true", help="the plugin's feed: no points while the go-to flies")
    parser.add_argument("--quiet", type=float, default=0.0, help="with --withhold: seconds before the first setpoint")
    parser.add_argument("--report-every", type=float, default=STEP, help="with --driver: seconds between positions")
    parser.add_argument("--report-late", type=float, default=0.0, help="with --driver: delay of each position, s")
    args = parser.parse_args()
    params = {name: float(value) for name, value in (item.split("=", 1) for item in args.param)}
    first, last = (int(value) for value in args.seeds.split("-"))
    seeds = list(range(first, last + 1))

    failed = False
    with ProcessPoolExecutor(args.parallel) as pool:
        runs = [
            pool.submit(
                fly,
                args.sitl,
                args.instance + index,
                seed,
                args.walled,
                args.hold,
                None if args.stall is None else args.stall + 1.3 * seed,
                args.driver,
                args.case,
                args.corridor_dir,
                args.speed,
                args.results,
                params,
                args.face,
                args.plugin_points,
                args.variant,
                args.withhold,
                args.quiet,
                args.report_every,
                args.report_late,
            )
            for index, seed in enumerate(seeds)
        ]
        for run in runs:
            line = run.result()
            print(line, flush=True)
            failed |= not passed(line, args.stall)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
