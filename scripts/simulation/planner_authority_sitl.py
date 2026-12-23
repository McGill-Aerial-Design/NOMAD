# SPDX-License-Identifier: Apache-2.0
"""ArduCopter SITL checks for the planner-authority rule: NOMAD sends no OBSTACLE_DISTANCE_3D while its planner
commands, and sends again at once when it stops. Runs the real firmware; never touches hardware.

Parameters are an operator's normal setup (follow_avoidance_sitl.PARAMS: PRX1_TYPE 2, AVOID_ENABLE 7,
AVOID_MARGIN 5) with GUID_TIMEOUT --hold. A 1 m pole stands POLE metres north of the hover point. Points are the
plugin's: the nearest pole surface point in body FRD, levelled, every 0.2 s; the empty batch is one zero point.
Every case records each STATUSTEXT, flight mode change and SYS_STATUS proximity health change with its time.
  silence    fly north at 3 m/s with points until avoidance holds the aircraft, then stop the points and keep the
             setpoint: time from the last point to the first forward motion; then land silent and try to arm
             without points, then with the empty batch
  start      hover 3 m south of the pole with points, then stop the points and command 3 m/s north-east past it:
             the delay before the aircraft moves and the nearest pole surface
  resume     fly north silent at 3 m/s; 12 m before the pole send a hold, resume the points at once and select
             LOITER with the pitch stick forward: furthest north and the time to proximity health
  pilot      as resume, but the pilot selects LOITER with no hold and NOMAD resumes the points 1 s later (heartbeat)
  loiter     the LOITER stick case with points all the way (the reference)
  windows    as loiter, but a second source sends a pole 8 m behind the first one in turn with it, as two video
             windows would: ArduPilot keeps only the last batch of a sector, so the nearer pole is hidden
  stall      fly north silent at --speed, then stop all setpoints: distance flown from the last setpoint to rest
  end        as stall, but send NOMAD's stop hold first: one zero-velocity setpoint without a yaw (FlightCommand.cs)
Usage: python scripts/simulation/planner_authority_sitl.py --sitl <arducopter> silence [--hold 0.5] [--speed 3]
Prints one JSON line.
"""

import argparse
import json
import math
import shutil
import sys
import tempfile
import time
from pathlib import Path

import follow_avoidance_sitl as h
from pymavlink import mavutil

POLE = 25.0
PROXIMITY = mavutil.mavlink.MAV_SYS_STATUS_SENSOR_PROXIMITY


class Recorder:
    """Drains the link; keeps the newest position and every STATUSTEXT, mode change and proximity health change."""

    def __init__(self, link):
        self.link, self.started, self.events, self.mode, self.healthy, self.p = (
            link,
            time.monotonic(),
            [],
            None,
            None,
            None,
        )
        for message, hz in (
            (mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 20),
            (mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS, 10),
        ):
            link.mav.command_long_send(
                link.target_system,
                link.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0,
                message,
                1e6 / hz,
                0,
                0,
                0,
                0,
                0,
            )

    def now(self) -> float:
        return time.monotonic() - self.started

    def note(self, kind: str, value) -> None:
        self.events.append((round(self.now(), 2), kind, value))

    def pump(self, wait: float = 0.0):
        end = time.monotonic() + wait
        while True:
            message = self.link.recv_match(blocking=wait > 0, timeout=max(0.01, end - time.monotonic()))
            if message is None:
                if time.monotonic() >= end:
                    return self.p
                continue
            kind = message.get_type()
            if kind == "LOCAL_POSITION_NED":
                self.p = message
            elif kind == "STATUSTEXT":
                self.note("text", message.text)
            elif kind == "HEARTBEAT" and message.get_srcComponent() == 1:
                mode = mavutil.mode_string_v10(message)
                if mode != self.mode:
                    self.mode = mode
                    self.note("mode", mode)
            elif kind == "SYS_STATUS" and message.onboard_control_sensors_present & PROXIMITY:
                healthy = bool(message.onboard_control_sensors_health & PROXIMITY)
                if healthy != self.healthy:
                    self.healthy = healthy
                    self.note("proximity healthy", healthy)

    def health_after(self, at: float, value: bool):
        return next(
            (t - at for t, kind, v in self.events if kind == "proximity healthy" and v == value and t >= at), None
        )


def pole_points(link, north: float, east: float, pole: tuple = (POLE, 0.0)) -> None:
    attitude = link.messages.get("ATTITUDE")
    roll, pitch, yaw = (attitude.roll, attitude.pitch, attitude.yaw) if attitude else (0, 0, 0)
    found = h.points([(pole[0], pole[1], 0.5)], north, east, yaw, roll, pitch)
    batch = int(time.monotonic() * 1000) % 2**32 + 1
    for forward, right, down in found or [(0, 0, 0)]:
        link.mav.obstacle_distance_3d_send(
            batch, 4, mavutil.mavlink.MAV_FRAME_BODY_FRD, 65535, forward, right, down, 1.0, 40.0
        )


def empty(link) -> None:
    link.mav.obstacle_distance_3d_send(
        int(time.monotonic() * 1000) % 2**32 + 1, 4, mavutil.mavlink.MAV_FRAME_BODY_FRD, 65535, 0, 0, 0, 1.0, 40.0
    )


def stream(
    rec,
    seconds,
    setpoint=None,
    points=False,
    pole=(POLE, 0.0),
    until=None,
    origin=(0.0, 0.0),
    stick=None,
    second=None,
):
    """10 Hz: optional setpoint (north, east), points every 0.2 s, optional LOITER pitch stick. Returns samples.
    second: a pole whose points go out between the batches of the first one."""
    link, samples, end, tick, last_points = rec.link, [], time.monotonic() + seconds, 0, -1.0
    while time.monotonic() < end:
        p = rec.pump(0.1)
        north, east = p.x - origin[0], p.y - origin[1]
        samples.append((rec.now(), north, east, p.vx, p.vy))
        if setpoint:
            h.velocity(
                link,
                setpoint[0],
                setpoint[1],
                math.degrees(math.atan2(setpoint[1], setpoint[0])) if any(setpoint) else 0,
            )
        if stick:
            link.mav.rc_channels_override_send(
                link.target_system, link.target_component, 1500, stick, 1500, 1500, 0, 0, 0, 0
            )
        if points and rec.now() - last_points >= 0.19:
            pole_points(link, north, east, pole)
            last_points = rec.now()
        elif second:
            pole_points(link, north, east, second)
        tick += 1
        if until and until(north, east, p.vx, p.vy):
            break
    return samples


def surface(samples, pole=(POLE, 0.0)) -> float:
    return min(math.hypot(n - pole[0], e - pole[1]) - 0.5 for _, n, e, _, _ in samples)


def case_silence(rec, args) -> dict:
    blocked = stream(rec, 25, (3, 0), points=True, until=lambda n, e, vn, ve: n > 12 and abs(vn) < 0.05)
    held_at = blocked[-1][1]
    held = stream(rec, 3, (3, 0), points=True)  # held by avoidance with points
    last_point = rec.now()
    start = held[-1][1]
    moving = stream(rec, 8, (3, 0), until=lambda n, e, vn, ve: vn > 0.3 or n > start + 1.5)
    first_motion = next((t - last_point for t, n, e, vn, ve in moving if vn > 0.3), None)
    trace = [(round(t - last_point, 2), round(n, 2), round(vn, 2)) for t, n, _, vn, _ in held[-5:] + moving]
    stream(rec, 2, (0, 0))
    silent_hold = stream(rec, 10, (0, 0))
    rec.link.set_mode("LAND")
    rec.pump(0)
    landed = time.monotonic() + 60
    while time.monotonic() < landed and rec.link.motors_armed():
        rec.pump(0.5)
    rec.pump(3)
    rec.link.set_mode("GUIDED")
    arm_silent = arm(rec, None)
    arm_empty = arm(rec, empty)
    return {
        "held_north": held_at,
        "first_motion_after_last_point_s": first_motion,
        "trace_s_north_vn": trace,
        "proximity_unhealthy_after_s": rec.health_after(last_point, False),
        "silent_hold_drift_m": max(
            math.hypot(n - silent_hold[0][1], e - silent_hold[0][2]) for _, n, e, _, _ in silent_hold
        ),
        "arm_without_points": arm_silent,
        "arm_with_empty_batch": arm_empty,
    }


def arm(rec, feed) -> bool:
    end = time.monotonic() + 8
    while time.monotonic() < end:
        if feed:
            feed(rec.link)
        rec.link.arducopter_arm()
        rec.pump(0.5)
        if rec.link.motors_armed():
            rec.link.arducopter_disarm()
            rec.pump(1)
            return True
    return False


def case_start(rec, args) -> dict:
    """--prior zero: a zero-velocity setpoint first (a re-start after NOMAD's stop hold). --quiet S: S seconds with
    nothing (or zero setpoints with --quiet-zero) after the points stop and before the first motion setpoint."""
    p = rec.pump(0.5)
    origin = (p.x, p.y)
    pole = (3.0, 0.0)
    if args.prior == "zero":
        h.velocity(rec.link, 0, 0)
    before = stream(rec, 3, points=True, pole=pole, origin=origin)
    start = rec.now()
    quiet = stream(rec, args.quiet, (0, 0) if args.quiet_zero else None, origin=origin) if args.quiet else []
    moved = rec.now()
    flight = stream(rec, 6, (3 / math.sqrt(2), 3 / math.sqrt(2)), pole=pole, origin=origin)
    along = [(t - moved, (vn + ve) / math.sqrt(2)) for t, n, e, vn, ve in flight]
    stream(rec, 3, (0, 0), origin=origin)
    at_start = before[-1][1]
    return {
        "prior": args.prior,
        "quiet_s": args.quiet,
        "quiet_zero": args.quiet_zero,
        "drift_before_start_m": math.hypot(before[-1][1], before[-1][2]),
        "back_before_start_m": max(0.0, -min(n for _, n, _, _, _ in before)),
        "back_in_quiet_m": max([0.0] + [at_start - n for _, n, _, _, _ in quiet]),
        "back_after_motion_m": max([0.0] + [at_start - n for _, n, _, _, _ in flight]),
        "nearest_before_m": surface(before, pole),
        "first_move_after_motion_s": next((t for t, v in along if v > 0.3), None),
        "full_speed_after_motion_s": next((t for t, v in along if v > 2.7), None),
        "nearest_in_flight_m": surface(quiet + flight, pole),
        "proximity_unhealthy_after_s": rec.health_after(start, False),
    }


def case_resume(rec, args, hold: bool, delay: float, silent: bool = True, second=None) -> dict:
    approach = stream(rec, 30, (3, 0), points=not silent, until=lambda n, e, vn, ve: n >= POLE - 12, second=second)
    stop, rec_stop = approach[-1], rec.now()
    if hold:
        h.velocity(rec.link, 0, 0)
    rec.link.set_mode("LOITER")
    late = stream(rec, delay, stick=1300) if delay else []
    resumed = rec.now()
    after = stream(rec, 20, points=True, stick=1300, second=second)
    samples = late + after
    return {
        "speed_at_stop": stop[3],
        "north_at_stop": stop[1],
        "points_resumed_after_stop_s": resumed - rec_stop,
        "proximity_healthy_after_resume_s": rec.health_after(resumed, True),
        "furthest_north": max(n for _, n, _, _, _ in samples),
        "nearest_pole_m": surface(samples),
        "stop_short_of_pole_m": POLE - 0.5 - max(n for _, n, _, _, _ in samples),
    }


def case_stall(rec, args, hold: bool = False) -> dict:
    run = stream(rec, 12, (args.speed, 0), until=lambda n, e, vn, ve: n > 4 * args.speed + 10 and vn > args.speed - 0.1)
    last, stop_at = run[-1], rec.now()
    if hold:
        rec.link.mav.set_position_target_local_ned_send(
            0,
            rec.link.target_system,
            rec.link.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            h.SETPOINT_MASK | mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE,
            *[0] * 11,
        )
    rest = stream(
        rec, args.hold + 12, until=lambda n, e, vn, ve: rec.now() - stop_at > args.hold + 1 and math.hypot(vn, ve) < 0.1
    )
    return {
        "speed": last[3],
        "stop_hold_sent": hold,
        "hold_s": args.hold,
        "distance_to_rest_m": rest[-1][1] - last[1],
        "time_to_rest_s": rest[-1][0] - stop_at,
        "still_at_speed_after_hold_s": next((t - stop_at for t, n, e, vn, ve in rest if vn < last[3] - 0.3), None),
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--sitl", type=Path, required=True)
    parser.add_argument("case", choices=["silence", "start", "resume", "pilot", "loiter", "windows", "stall", "end"])
    parser.add_argument("--hold", type=float, default=0.5, help="GUID_TIMEOUT in seconds")
    parser.add_argument("--speed", type=float, default=3.0)
    parser.add_argument("--instance", type=int, default=40)
    parser.add_argument("--param", action="append", default=[], metavar="NAME=VALUE")
    parser.add_argument("--prior", choices=["hold", "zero"], default="hold", help="start: state before the points")
    parser.add_argument("--quiet", type=float, default=0.0, help="start: seconds without motion after the points")
    parser.add_argument("--quiet-zero", action="store_true", help="start: zero setpoints during --quiet")
    args = parser.parse_args()
    h.INSTANCE = args.instance
    params = {"GUID_TIMEOUT": args.hold, **{k: float(v) for k, v in (item.split("=", 1) for item in args.param)}}
    work = Path(tempfile.mkdtemp(prefix="nomad-authority-"))
    process = h.start(args.sitl, work, params)
    try:
        link = h.connect()
        h.check_params(link, params)
        h.takeoff(link, empty)
        rec = Recorder(link)
        rec.p = h.position(link)
        rec.note("hover", "empty batch until here")
        result = {
            "silence": lambda: case_silence(rec, args),
            "start": lambda: case_start(rec, args),
            "resume": lambda: case_resume(rec, args, True, 0.0),
            "pilot": lambda: case_resume(rec, args, False, 1.0),
            "loiter": lambda: case_resume(rec, args, False, 0.0, silent=False),
            "windows": lambda: case_resume(rec, args, False, 0.0, silent=False, second=(POLE + 8.0, 0.0)),
            "stall": lambda: case_stall(rec, args),
            "end": lambda: case_stall(rec, args, hold=True),
        }[args.case]()
        result |= {"case": args.case, "params": params, "events": rec.events}
        print(json.dumps(result), flush=True)
        return 0
    finally:
        process.kill()
        process.wait(10)
        shutil.rmtree(work, ignore_errors=True)


if __name__ == "__main__":
    sys.exit(main())
