# SPDX-License-Identifier: Apache-2.0
"""ArduCopter SITL check for the C# fly-follow path planner. Runs the real firmware; never touches hardware.

The video test harness (mission_planner/tests/video/bin/VideoLifetimeTests.exe, case "path planner on ArduCopter
SITL") runs the real ObstacleMemory, follow law, PathPlanner and stop rule against a seeded trunk corridor. This
script gives it ArduCopter SITL as the aircraft: it sends each setpoint as a GUIDED velocity, keeps real time
(0.05 s a step) and answers each step with the newest LOCAL_POSITION_NED from the start point. ArduPilot gets clear
proximity data, so only NOMAD avoids the trunks. GUID_TIMEOUT is set to --hold, and the planner assumes it.

Each run prints reach, collisions (a pass nearer than 0.35 m to a trunk), nearest trunk surface and time.
The exit code is 1 when a run collides or fails.
Usage: python scripts/simulation/follow_planner_sitl.py --sitl "%USERPROFILE%/Documents/Mission Planner/sitl"
       [--seeds 1-10] [--walled] [--hold 0.5] [--stall 3] [--parallel 4]
--stall S stops NOMAD's setpoints at S + 1.3 * seed seconds; ArduCopter then flies the last one for --hold.
Build the harness first: pixi run test-plugin-video -Filter "path planner on ArduCopter SITL".
"""

import argparse
import os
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


def fly(sitl: Path, instance: int, seed: int, walled: bool, hold: float, stall: float) -> str:
    h.INSTANCE = instance  # each run is its own process, so the module global is its own
    work = Path(tempfile.mkdtemp(prefix="nomad-planner-"))
    process = h.start(sitl, work, {"GUID_TIMEOUT": hold})
    harness = None
    try:
        link = h.connect()
        h.check_params(link, {"GUID_TIMEOUT": hold})
        h.takeoff(link)
        link.mav.command_long_send(link.target_system, link.target_component, 511, 0, 32, 20000, 0, 0, 0, 0, 0)
        origin = newest(link)
        environment = dict(
            os.environ,
            NOMAD_SITL_SEED=str(seed),
            NOMAD_SITL_WALLED="1" if walled else "0",
            NOMAD_SITL_HOLD=repr(hold),
            NOMAD_SITL_STALL="" if stall is None else repr(stall),
        )
        harness = subprocess.Popen(
            [str(EXE), str(MISSION_PLANNER), "--filter", "path planner on ArduCopter SITL"],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
            bufsize=1,
            env=environment,
        )
        tick, result = time.monotonic(), None
        for line in harness.stdout:
            words = line.split()
            if line.startswith("SITL> CMD"):
                h.velocity(link, float(words[2]), float(words[3]))
            elif line.startswith("SITL> STEP"):
                tick += STEP
                time.sleep(max(0.0, tick - time.monotonic()))
                h.obstacles(link, 0, False)
                p = newest(link)
                harness.stdin.write(f"STATE {p.x - origin.x!r} {p.y - origin.y!r} {p.vx!r} {p.vy!r}\n")
                harness.stdin.flush()
            elif line.startswith("SITL> RESULT"):
                result = line[len("SITL> RESULT ") :].strip()
            elif "FAIL" in line or "Exception" in line:
                result = result or "harness failed: " + line.strip()
        h.velocity(link, 0, 0)
        return f"seed {seed} {'walled' if walled else 'forest'}: {result or 'no result'}"
    except Exception as error:  # report and continue with the next seed
        return f"seed {seed} {'walled' if walled else 'forest'}: ERROR {error}"
    finally:
        if harness is not None:
            harness.kill()
        process.kill()
        process.wait(10)
        shutil.rmtree(work, ignore_errors=True)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--sitl", type=Path, required=True, help="folder with ArduCopter.exe and default_params")
    parser.add_argument("--seeds", default="1-10", help="first-last seed")
    parser.add_argument("--walled", action="store_true", help="close the corridor sides and start with walls")
    parser.add_argument("--hold", type=float, default=0.5, help="GUID_TIMEOUT in seconds")
    parser.add_argument("--stall", type=float, help="NOMAD sends nothing from this many seconds on (link loss)")
    parser.add_argument("--parallel", type=int, default=4, help="SITL instances side by side")
    parser.add_argument("--instance", type=int, default=30, help="first SITL instance (ports 5760 + 10 * n)")
    args = parser.parse_args()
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
            )
            for index, seed in enumerate(seeds)
        ]
        for run in runs:
            line = run.result()
            print(line, flush=True)
            failed |= "collisions 0" not in line or "ERROR" in line
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
