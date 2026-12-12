# SPDX-License-Identifier: Apache-2.0
"""Scores an airframe evaluation run against the Gazebo oracle. Its results never enter NOMAD.

Pose: angle between NOMAD's camera axes and the true camera axes of the frame's capture. Frames where the true
camera turns faster than MOVING_DEG_S are reported apart: held error is drift, moving error adds latency.
Frames without a NOMAD pose count as no_pose_moving (a correct refusal) or no_pose (the camera was still).
Mask: NOMAD's 64x36 hidden cells against the semantic airframe pixels of the same capture.
Slow simulation: NOMAD times a slew at the profile's tracking rate in real time, and the simulated gimbal moves at
its own rate in simulated time. While the simulation runs slower than SLOW_RTF, the gimbal is slower than the profile
says, which no real gimbal does. Frames within one longest slew after such a second count as sim_slow, not as error.
"""

import argparse
import base64
import json
import math
import zlib
from pathlib import Path

import numpy as np
from analyze_rendered import rotate

try:
    import cv2
except (ImportError, OSError):
    cv2 = None

MOVING_DEG_S = 2.0
# Profile tracking rate over the simulated gimbal rate (NativeFixture 20 deg/s, NomadTestSystem 30 deg/s), and the
# longest slew at the profile rate (320 degrees of yaw at 20 deg/s).
SLOW_RTF, SLOW_LOOKBACK_S = 20 / 30, 16


def slow_seconds(captures):
    """Whole simulated seconds whose real-time factor is below SLOW_RTF, from (simulated, received) seconds."""
    first = {}
    for simulated, received in sorted(captures):
        first.setdefault(int(simulated), (simulated, received))
    slow = set()
    for second, (simulated, received) in first.items():
        after = first.get(second + 1)
        if after and after[1] > received and (after[0] - simulated) / (after[1] - received) < SLOW_RTF:
            slow.add(second)
    return slow


def truth_axes(quaternion):
    """True camera forward and right in NED. Gazebo world is ENU; the camera looks along +X with +Y left."""
    axes = []
    for local in ((1, 0, 0), (0, -1, 0)):
        east, north, up = rotate(quaternion, local)
        axes.append(np.array((north, east, -up)))
    return axes


def nomad_axes(pitch, roll, heading):
    """NOMAD camera forward and right in NED from Z-Y-X heading, pitch, roll (degrees)."""
    h, p, r = (math.radians(v) for v in (heading, pitch, roll))
    forward = np.array((math.cos(p) * math.cos(h), math.cos(p) * math.sin(h), -math.sin(p)))
    right = np.array(
        (
            math.sin(r) * math.sin(p) * math.cos(h) - math.cos(r) * math.sin(h),
            math.sin(r) * math.sin(p) * math.sin(h) + math.cos(r) * math.cos(h),
            math.sin(r) * math.cos(p),
        )
    )
    return forward, right


def angle(a, b):
    return math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(a, b) / np.linalg.norm(a) / np.linalg.norm(b))))))


def cell_rays(quaternion, width, height, hfov, columns, rows, lens=None):
    """Unit-free ENU ray per cell centre; Gazebo camera looks along +X with +Y left and +Z up."""
    if lens is not None:
        from fisheye import pixel_ray

        rays = []
        for index in range(columns * rows):
            u = (index % columns + 0.5) * width / columns
            v = (index // columns + 0.5) * height / rows
            local = pixel_ray(u, v, lens, width, height)
            rays.append(rotate(quaternion, local) if local is not None else None)
        return rays
    focal = width / (2 * math.tan(hfov / 2))
    rays = []
    for index in range(columns * rows):
        u = (index % columns + 0.5) * width / columns
        v = (index // columns + 0.5) * height / rows
        rays.append(rotate(quaternion, (1, -(u - width / 2) / focal, -(v - height / 2) / focal)))
    return rays


def cell_fractions(mask, columns, rows):
    """Airframe pixel fraction per cell, row-major."""
    if cv2 is not None:
        return cv2.resize(mask.astype(np.float32), (columns, rows), interpolation=cv2.INTER_AREA).reshape(-1)
    height, width = mask.shape
    if height % rows == 0 and width % columns == 0:
        return (
            mask.astype(np.float32)
            .reshape(rows, height // rows, columns, width // columns)
            .mean(axis=(1, 3))
            .reshape(-1)
        )
    raise ImportError("OpenCV (cv2) is required when image dimensions are not integer multiples of the grid")


def mask_scores(hidden, fractions):
    """Pixel IoU of the hidden cells, airframe pixels left visible, and image area hidden in error."""
    intersection = float(fractions[hidden].sum())
    airframe = float(fractions.sum())
    false = float((1 - fractions[hidden]).sum())
    return {
        "iou": intersection / (airframe + false) if airframe + false > 0 else None,
        "missed": 1 - intersection / airframe if airframe > 0 else None,
        "false_area": false / len(fractions),
        "airframe_area": airframe / len(fractions),
    }


def moving_near(captures, sequence, truth, forward, ahead=5):
    """True when the true camera turns faster than MOVING_DEG_S from the previous capture to `ahead` captures later.
    Looking ahead counts the frames before a commanded slew starts (the plant delay) as moving, not as held.
    captures: oracle captures by sequence."""
    for other in (sequence - 1, sequence + ahead):
        capture = captures.get(other)
        if capture is None:
            continue
        seconds = abs(truth["capture_sim_ns"] - capture["capture_sim_ns"]) / 1e9
        if seconds > 0 and angle(forward, truth_axes(capture["quaternion"])[0]) / seconds > MOVING_DEG_S:
            return True
    return False


def percentiles(values):
    values = sorted(v for v in values if v is not None)
    if not values:
        return None

    def pick(fraction):
        return round(values[math.ceil((len(values) - 1) * fraction)], 4)

    return {"n": len(values), "p50": pick(0.5), "p90": pick(0.9), "max": round(values[-1], 4)}


# Tilt evaluation (NativeFixture TiltSteps): frames are binned by the true body rate and tilt and by the camera pitch
# in the body. A depth cell with at least DEPTH_SHARE airframe pixels can read as an obstacle when the mask leaves it
# visible (Depth keeps its near part): "visible airframe depth cells" is that proxy for false obstacles.
RATE_BINS, TILT_BINS, DEPTH_SHARE = (0, 2, 15, 45, 90, 1e9), (0, 5, 15, 25, 1e9), 0.1
PITCH_BINS = tuple(range(-90, 91, 10))
# Time shifts (ms) of the true pose against NOMAD's pose, for frames while the body turns.
SHIFTS_MS = range(-100, 401, 20)
FLU = np.diag((1.0, -1.0, -1.0))  # Gazebo x forward, y left, z up <-> forward, right, down (an involution)


def matrix(q):
    """Rotation matrix of a (w, x, y, z) quaternion."""
    w, x, y, z = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


def ned_body(roll, pitch, yaw):
    """Body (forward, right, down) to NED rotation of ArduPilot Z-Y-X angles in degrees."""
    r, p, y = (math.radians(v) for v in (roll, pitch, yaw))
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def true_view(truth):
    """Camera (forward, right, down) axes as columns, in body (forward, right, down) and in NED, from the oracle."""
    enu_ned = np.array(((0.0, 1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, -1.0)))
    earth = enu_ned @ matrix(truth["quaternion"]) @ FLU
    return (
        FLU @ matrix(truth["body_quaternion"]).T @ matrix(truth["quaternion"]) @ FLU,
        earth,
        (enu_ned @ matrix(truth["body_quaternion"]) @ FLU),
    )


def nomad_view(row):
    """The same from NOMAD's recorded camera orientation and body attitude."""
    forward, right = nomad_axes(*row["orientation"])
    earth = np.column_stack((forward, right, np.cross(forward, right)))
    body = ned_body(*row["body"])
    return body.T @ earth, earth, body


def decode_mask(text):
    """AirframeMask.Decode: 16 sectors x 90 x 180 bits, deflated, least significant bit first."""
    if not text.startswith("v3:"):
        raise ValueError("Unknown airframe mask")
    bits = np.unpackbits(np.frombuffer(zlib.decompress(base64.b64decode(text[3:]), -15), np.uint8), bitorder="little")
    return bits[: 16 * 90 * 180].astype(bool).reshape(16, 90 * 180)


def mask_cells(mask, camera, earth, body, hfov, width, height, columns, rows, split=1):
    """AirframeMask.Cells (split 1) or DepthCells (split 3) for camera axes in body; earth and body give the sector."""
    up = max(-1.0, min(1.0, -earth[2, 0]))
    level = earth[:, 0] * math.sqrt(1 - up * up) + earth[:, 2] * up
    level[2] = 0
    pointing = body.T @ level
    sector = round((math.degrees(math.atan2(pointing[1], pointing[0])) % 360) / 22.5) % 16
    half_w = math.tan(hfov / 2)
    half_h = half_w * height / width
    x = ((np.arange(columns * split) + 0.5) / (columns * split) * 2 - 1) * half_w
    y = ((np.arange(rows * split) + 0.5) / (rows * split) * 2 - 1) * half_h
    right, down = np.meshgrid(x, y)
    rays = np.stack((np.ones_like(right), right, down), -1) @ camera.T
    azimuth = np.degrees(np.arctan2(rays[..., 1], rays[..., 0]))
    elevation = np.degrees(np.arctan2(-rays[..., 2], np.hypot(rays[..., 0], rays[..., 1])))
    column = np.floor(((azimuth + 180) % 360) / 2).astype(int) % 180
    row = np.clip(np.floor((elevation + 90) / 2).astype(int), 0, 89)
    hidden = mask[sector][row * 180 + column]
    return hidden.reshape(rows, split, columns, split).any((1, 3)).reshape(-1)


def rotation_angle(a, b):
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(a.T @ b) - 1) / 2))))


def body_rate(captures, sequence, truth, step=2):
    """True body rotation rate (deg/s) over the captures around this one."""
    rates = []
    for other in (sequence - step, sequence + step):
        capture = captures.get(other)
        if capture is not None:
            seconds = abs(truth["capture_sim_ns"] - capture["capture_sim_ns"]) / 1e9
            if seconds > 0 and "body_quaternion" in capture:
                angle = rotation_angle(matrix(truth["body_quaternion"]), matrix(capture["body_quaternion"]))
                rates.append(angle / seconds)
    return max(rates) if rates else None


def bin_label(value, edges):
    for low, high in zip(edges, edges[1:]):
        if low <= value < high:
            return f"{low:g}-{high:g}" if high < 1e9 else f"{low:g}+"
    return None


def tilt_report(run, rows, label, stage, captures):
    """Per body-rate, tilt and camera-pitch bin: refusals (blind frames), NOMAD's camera-in-body error, mask misses and
    airframe depth cells left visible, also for the same mask under the true pose. The shift compares NOMAD's
    camera-in-body pose with the true pose that many ms later, for accepted frames while the body turns faster than
    RATE_BINS[1]: its best value is how far NOMAD's pose leads the image."""
    learned = run / "airframe-learned.json"
    given = run / "airframe-given.json"
    source = given if given.exists() else learned
    if not source.exists():
        return None
    mask = decode_mask(json.loads(source.read_text())["mask"])
    captures = {sequence: capture for sequence, capture in captures.items() if "body_quaternion" in capture}
    order = sorted(captures)
    times = np.array([captures[sequence]["capture_sim_ns"] / 1e9 for sequence in order])
    bins, ports, shifts = {}, [], {}
    for row in rows:
        if row["stage"] != stage or row.get("step", -1) < 0 or row.get("capture_sequence") not in captures:
            continue
        truth = captures[row["capture_sequence"]]
        camera, earth, body = true_view(truth)
        rate = body_rate(captures, row["capture_sequence"], truth)
        if rate is None:
            continue
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, body[2, 2]))))
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, -camera[2, 0]))))
        keys = [
            ("rate", bin_label(rate, RATE_BINS)),
            ("tilt", bin_label(tilt, TILT_BINS)),
            ("camera_pitch", bin_label(pitch, PITCH_BINS)),
        ]
        labels = cv2.imread(str(run / "frames" / truth["mask"]), cv2.IMREAD_GRAYSCALE) == label
        width, height, hfov = truth["width"], truth["height"], truth["hfov_radians"]
        depth = cell_fractions(labels, row["depth_columns"], row["depth_rows"]) >= DEPTH_SHARE
        fractions = cell_fractions(labels, row["mask_columns"], row["mask_rows"])
        true_depth = mask_cells(
            mask, camera, earth, body, hfov, width, height, row["depth_columns"], row["depth_rows"], 3
        )
        sample = {"true_visible": int((depth & ~true_depth).sum()), "airframe_cells": int(depth.sum())}
        if row["orientation"] is None or row.get("depth_mask") is None:
            sample["refused"] = 1
        else:
            nomad_camera, nomad_earth, nomad_body = nomad_view(row)
            hidden = np.array([bit == "1" for bit in row["mask"]])
            nomad_depth = np.array([bit == "1" for bit in row["depth_mask"]])
            port = mask_cells(
                mask, nomad_camera, nomad_earth, nomad_body, hfov, width, height, row["mask_columns"], row["mask_rows"]
            )
            ports.append(float((port != hidden).mean()))
            scores = mask_scores(hidden, fractions)
            sample.update(
                refused=0,
                pose_error=rotation_angle(camera, nomad_camera),
                missed=scores["missed"],
                false_area=scores["false_area"],
                visible=int((depth & ~nomad_depth).sum()),
            )
            if rate >= RATE_BINS[1]:
                for shift in SHIFTS_MS:
                    at = truth["capture_sim_ns"] / 1e9 + shift / 1000
                    index = int(np.argmin(abs(times - at)))
                    if abs(times[index] - at) < 0.02:
                        other = true_view(captures[order[index]])[0]
                        shifts.setdefault(shift, []).append(rotation_angle(other, nomad_camera))
        for key in keys:
            bins.setdefault(key, []).append(sample)

    def summary(samples):
        kept = [s for s in samples if not s["refused"]]
        return {
            "frames": len(samples),
            "refused": round(sum(s["refused"] for s in samples) / len(samples), 3),
            "pose_error_deg": percentiles([s["pose_error"] for s in kept]),
            "missed": percentiles([s["missed"] for s in kept]),
            "false_area": percentiles([s["false_area"] for s in kept]),
            "visible_airframe_depth_cells": percentiles([s["visible"] for s in kept]),
            "frames_with_visible_airframe": round(sum(s["visible"] > 0 for s in kept) / len(kept), 3) if kept else None,
            "true_pose_visible_cells": percentiles([s["true_visible"] for s in samples]),
            "airframe_depth_cells": percentiles([s["airframe_cells"] for s in samples]),
        }

    report = {f"{kind}:{value}": summary(samples) for (kind, value), samples in sorted(bins.items())}
    report["all"] = summary([sample for (kind, _), samples in bins.items() if kind == "rate" for sample in samples])
    report["port_mismatch"] = percentiles(ports)
    report["shift_pose_error_deg_p50"] = {
        str(shift): round(float(np.median(values)), 3) for shift, values in sorted(shifts.items())
    }
    delays = {row.get("camera_delay_ms") for row in rows if row["stage"] == stage}
    report["camera_delay_ms"] = sorted(value for value in delays if value is not None)
    return report


def score(run):
    run = Path(run)
    manifest = json.loads((run / "world-manifest.json").read_text())
    label = manifest["airframe"]["label"]
    lens = manifest.get("camera", {}).get("lens")
    rows = [json.loads(line) for line in (run / "airframe-frames.jsonl").read_text().splitlines() if line]
    stages = {}
    unmatched = 0
    # Each capture file is read once: on the Windows drive through WSL, file reads were 90% of the scoring time.
    captures = {}
    for path in (run / "frames").glob("capture_*.json"):
        capture = json.loads(path.read_text())
        captures[capture["sequence"]] = capture
    slow = slow_seconds([(c["capture_sim_ns"] / 1e9, c["raw_received_linux_ns"] / 1e9) for c in captures.values()])
    for row in rows:
        stage = stages.setdefault(
            row["stage"],
            {
                "frames": 0,
                "no_pose": 0,
                "no_pose_moving": 0,
                "pointing": [],
                "roll": [],
                "pointing_moving": [],
                "iou": [],
                "iou_grid_bound": [],
                "missed": [],
                "false_area": [],
                "sim_slow": 0,
            },
        )
        stage["frames"] += 1
        truth = captures.get(row.get("capture_sequence"))
        if truth is None:
            unmatched += 1
            continue
        second = int(truth["capture_sim_ns"] / 1e9)
        if any(second - back in slow for back in range(SLOW_LOOKBACK_S + 1)):
            stage["sim_slow"] += 1
            continue
        forward, right = truth_axes(truth["quaternion"])
        if row["orientation"] is None:
            # Refusing while the camera turns is correct; refusing while it is still loses mask coverage.
            stage[
                "no_pose_moving" if moving_near(captures, row["capture_sequence"], truth, forward) else "no_pose"
            ] += 1
            continue
        nomad_forward, nomad_right = nomad_axes(*row["orientation"])
        if moving_near(captures, row["capture_sequence"], truth, forward):
            stage["pointing_moving"].append(angle(forward, nomad_forward))
            continue
        stage["pointing"].append(angle(forward, nomad_forward))
        stage["roll"].append(angle(right, nomad_right))
        if row.get("mask") is not None and truth.get("mask"):
            labels = cv2.imread(str(run / "frames" / truth["mask"]), cv2.IMREAD_GRAYSCALE)
            if row.get("rectified_hfov_deg"):
                # NOMAD's mask cells are in its rectified pinhole view, not in the fisheye frame.
                from fisheye import rectify_labels

                labels, _ = rectify_labels(labels, truth.get("lens", lens), math.radians(row["rectified_hfov_deg"]))
            fractions = cell_fractions(labels == label, row["mask_columns"], row["mask_rows"])
            hidden = np.array([bit == "1" for bit in row["mask"]])
            for key, value in mask_scores(hidden, fractions).items():
                if key in stage:
                    stage[key].append(value)
            # The best any mask of this grid can do: hide the cells that are at least half airframe.
            stage["iou_grid_bound"].append(mask_scores(fractions >= 0.5, fractions)["iou"])
    report = {
        "run": run.name,
        "frames": len(rows),
        "unmatched_frames": unmatched,
        "slow_simulated_seconds": sorted(slow),
        "stages": {},
    }
    if lens is not None:
        report["lens"] = lens
    for name, stage in stages.items():
        report["stages"][name] = {
            "frames": stage["frames"],
            "no_pose": stage["no_pose"],
            "no_pose_moving": stage["no_pose_moving"],
            "sim_slow": stage["sim_slow"],
            **{
                key: percentiles(stage[key])
                for key in ("pointing", "roll", "pointing_moving", "iou", "iou_grid_bound", "missed", "false_area")
            },
        }
    for stage in ("tilt", "tilt-measured"):
        tilt = tilt_report(run, rows, label, stage, captures) if stage in stages else None
        if tilt is not None:
            report[stage] = tilt
    learned = run / "airframe-learned.json"
    if learned.exists():
        summary = json.loads(learned.read_text())
        report["learned"] = {key: summary.get(key) for key in ("Count", "learn_seconds", "hint")}
    return report


def self_check():
    # Level camera facing north in NOMAD terms is Gazebo +Y: yaw 90 degrees about Z.
    q = (math.cos(math.pi / 4), 0, 0, math.sin(math.pi / 4))
    forward, right = truth_axes(q)
    nomad_forward, nomad_right = nomad_axes(0, 0, 0)
    assert angle(forward, nomad_forward) < 1e-6 and angle(right, nomad_right) < 1e-6, (forward, right)
    # Pitched down 30 degrees, heading east (Gazebo yaw 0, pitch +30 about Y tilts +X down).
    q = (math.cos(math.radians(15)), 0, math.sin(math.radians(15)), 0)
    forward, right = truth_axes(q)
    nomad_forward, nomad_right = nomad_axes(-30, 0, 90)
    assert angle(forward, nomad_forward) < 1e-6 and angle(right, nomad_right) < 1e-6, (forward, right)
    # Roll 20 degrees right about the forward axis: Gazebo rolls about +X by +20 (right side down).
    q = (math.cos(math.radians(10)), math.sin(math.radians(10)), 0, 0)
    forward, right = truth_axes(q)
    nomad_forward, nomad_right = nomad_axes(0, 20, 90)
    assert angle(right, nomad_right) < 1e-6, (right, nomad_right)
    fractions = np.array([1.0, 0.5, 0.0, 0.0])
    scores = mask_scores(np.array([True, False, True, False]), fractions)
    assert abs(scores["iou"] - 1 / 2.5) < 1e-9 and abs(scores["missed"] - 0.5 / 1.5) < 1e-9
    assert abs(scores["false_area"] - 0.25) < 1e-9
    # Real time for seconds 0 and 2; second 1 takes 3 s of real time (factor 1/3).
    assert slow_seconds([(0.0, 10.0), (1.0, 11.0), (2.0, 14.0), (3.0, 15.0)]) == {1}
    # Pinhole and fisheye cell rays: pinhole matches tan(hfov/2), fisheye matches Kannala-Brandt projection.
    pinhole = cell_rays((1, 0, 0, 0), 640, 480, math.pi / 2, 16, 12)
    assert math.dist(pinhole[0], (1.0, 300.0 / 320.0, 220.0 / 320.0)) < 1e-12
    from fisheye import load_lens, project_ray

    lens = load_lens("walksnail", 640)
    fisheye_rays = cell_rays((1, 0, 0, 0), 640, 360, lens["hfov_radians"], 16, 9, lens=lens)
    u, v = project_ray(fisheye_rays[4 * 16 + 12], lens)
    assert abs(u - 12.5 * 40) < 1e-6 and abs(v - 4.5 * 40) < 1e-6, (u, v)
    print("score_airframe self-check passed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("run", nargs="?")
    parser.add_argument("--self-check", action="store_true")
    args = parser.parse_args()
    if args.self_check or not args.run:
        self_check()
    else:
        print(json.dumps(score(args.run), indent=2))
