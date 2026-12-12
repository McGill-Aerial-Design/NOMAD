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
import json
import math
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


def moving_near(run, sequence, truth, forward, ahead=5):
    """True when the true camera turns faster than MOVING_DEG_S from the previous capture to `ahead` captures later.
    Looking ahead counts the frames before a commanded slew starts (the plant delay) as moving, not as held."""
    for other in (sequence - 1, sequence + ahead):
        path = run / "frames" / f"capture_{other:08d}.json"
        if not path.exists():
            continue
        capture = json.loads(path.read_text())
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


def score(run):
    run = Path(run)
    manifest = json.loads((run / "world-manifest.json").read_text())
    label = manifest["airframe"]["label"]
    lens = manifest.get("camera", {}).get("lens")
    rows = [json.loads(line) for line in (run / "airframe-frames.jsonl").read_text().splitlines() if line]
    stages = {}
    unmatched = 0
    captures = [json.loads(path.read_text()) for path in (run / "frames").glob("capture_*.json")]
    slow = slow_seconds([(c["capture_sim_ns"] / 1e9, c["raw_received_linux_ns"] / 1e9) for c in captures])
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
        truth_path = (
            run / "frames" / f"capture_{row['capture_sequence']:08d}.json"
            if row.get("capture_sequence") is not None
            else None
        )
        if truth_path is None or not truth_path.exists():
            unmatched += 1
            continue
        truth = json.loads(truth_path.read_text())
        second = int(truth["capture_sim_ns"] / 1e9)
        if any(second - back in slow for back in range(SLOW_LOOKBACK_S + 1)):
            stage["sim_slow"] += 1
            continue
        forward, right = truth_axes(truth["quaternion"])
        if row["orientation"] is None:
            # Refusing while the camera turns is correct; refusing while it is still loses mask coverage.
            stage["no_pose_moving" if moving_near(run, row["capture_sequence"], truth, forward) else "no_pose"] += 1
            continue
        nomad_forward, nomad_right = nomad_axes(*row["orientation"])
        if moving_near(run, row["capture_sequence"], truth, forward):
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
