# SPDX-License-Identifier: Apache-2.0
"""Scores an obstacle evaluation run (tier 2) against the Gazebo oracle. Its results never enter NOMAD.

Per depth cell of each held scan, truth is one of three classes:
  must-hit      at least half labelled trunk, and that trunk lies inside NOMAD's reporting band
                (within 40 m, from 3 m below to 10 m above the camera, with a margin at each edge);
  must-not-hit  no trunk, airframe, ignored object (car, barrels) or capture stamp in the cell;
  ignore        everything else (cell edges, trunk parts outside the band, airframe, ignored objects).
Cell recall/precision say what one scan sees; sector scores say what one scan reports per 5-degree bearing;
sent scores say what ArduPilot receives after NOMAD's obstacle memory. pose_error_deg is the angle between NOMAD's
camera axis and the true one on every placed scan; moving_accepted counts placed scans near true camera motion,
including the last degree of a settle and still frames just before the next slew.
"""

import argparse
import json
import math
from pathlib import Path

import numpy as np
from score_airframe import angle, cell_fractions, cell_rays, moving_near, nomad_axes, percentiles, truth_axes

try:
    import cv2
except (ImportError, OSError):
    cv2 = None

RANGE_M, BELOW_M, ABOVE_M = 40, 3, 10
MARGIN_M, RANGE_MARGIN_M = 0.5, 2
STAMP_PX = 64
SECTOR_DEG, SECTORS, NO_READING = 5, 72, 65535


def rate(part, whole):
    return round(part / whole, 3) if whole else None


def classify(labels, record, capture, items, airframe_label, ignore_label, lens=None):
    """Per cell: ('hit', label, horizontal metres), ('clear',) or ('ignore',); plus the airframe cells."""
    columns, rows = record["columns"], record["rows"]
    height, width = labels.shape

    def fraction(mask):
        return cell_fractions(mask, columns, rows)

    airframe = fraction(labels == airframe_label)
    other = fraction((labels == airframe_label) | (labels == ignore_label))
    trunks = {item["label"]: fraction(labels == item["label"]) for item in items}
    active_lens = capture.get("lens") if lens is None else lens
    rays = cell_rays(capture["quaternion"], width, height, capture["hfov_radians"], columns, rows, lens=active_lens)
    east, north = capture["position"][0], capture["position"][1]
    classes = []
    for index, ray in enumerate(rays):
        if ray is None:
            classes.append(("ignore",))
            continue
        stamp = index % columns * width / columns < STAMP_PX and index // columns * height / rows < STAMP_PX
        best = max(items, key=lambda item: trunks[item["label"]][index])
        covered = sum(trunks[item["label"]][index] for item in items)
        if trunks[best["label"]][index] >= 0.5 and not stamp:
            horizontal = math.hypot(best["x"] - east, best["y"] - north) - best["radius"]
            below = -ray[2] / max(math.hypot(ray[0], ray[1]), 1e-9) * horizontal
            inside = -ABOVE_M + MARGIN_M <= below <= BELOW_M - MARGIN_M and horizontal <= RANGE_M - RANGE_MARGIN_M
            classes.append(("hit", best["label"], horizontal) if inside else ("ignore",))
        elif covered == 0 and other[index] == 0 and not stamp:
            classes.append(("clear",))
        else:
            classes.append(("ignore",))
    return classes, airframe >= 0.5


def sector(east, north, x, y, heading):
    """Body sector of world point (x east, y north) seen from (east, north) with NED heading in degrees."""
    bearing = math.degrees(math.atan2(x - east, y - north)) - heading
    return int(round((bearing % 360) / SECTOR_DEG)) % SECTORS


def near_sector(readings, wanted, spread=1):
    return [
        readings[(wanted + step) % SECTORS]
        for step in range(-spread, spread + 1)
        if readings[(wanted + step) % SECTORS] != NO_READING
    ]


def sector_scores(readings, east, north, heading, wanted, known, out):
    """wanted: {label: horizontal} trunks the scan should report; known: every item that may be reported."""
    for label, horizontal in wanted.items():
        item = next(item for item in known if item.get("label") == label)
        found = near_sector(readings, sector(east, north, item["x"], item["y"], heading))
        out["wanted"] += 1
        if found:
            out["found"] += 1
            out["range_error"].append(min(found) / 100 - horizontal)
    allowed = {sector(east, north, item["x"], item["y"], heading) for item in known}
    for index, reading in enumerate(readings):
        if reading != NO_READING and not any((index - a + 1) % SECTORS <= 2 for a in allowed):
            out["false"] += 1


def point_sectors(points):
    """Level (forward, right) points sent to ArduPilot as 5-degree body sectors (cm), the nearest per sector."""
    readings = [NO_READING] * SECTORS
    for forward, right in points:
        index = round(math.degrees(math.atan2(right, forward)) % 360 / SECTOR_DEG) % SECTORS
        readings[index] = min(readings[index], round(math.hypot(forward, right) * 100))
    return readings


def score(run):
    run = Path(run)
    manifest = json.loads((run / "world-manifest.json").read_text())
    plan, airframe = manifest["obstacles"], manifest["airframe"]
    lens = manifest.get("camera", {}).get("lens")
    items, known = plan["items"], plan["items"] + plan["ignored"]
    # Gazebo yaw turns +X (east) toward +Y (north): NED heading = 90 - yaw.
    heading = 90 - math.degrees(airframe["pose"][5])
    rows = [json.loads(line) for line in (run / "obstacle-frames.jsonl").read_text().splitlines() if line]
    captures = {}
    for path in (run / "frames").glob("capture_*.json"):
        capture = json.loads(path.read_text())
        captures[capture["sequence"]] = capture
    poses = {}
    unmatched = 0
    for row in rows:
        if row["stage"] != "validate":
            continue
        pose = poses.setdefault(
            row["pose"],
            {
                "scans": 0,
                "moving": 0,
                "moving_accepted": 0,
                "pose_error": [],
                "refusals": {},
                "must_hit": 0,
                "tp": 0,
                "fp": 0,
                "clear": 0,
                "scans_with_fp": 0,
                "airframe_hits": 0,
                "range_error": [],
                "age_seconds": [],
                "sectors": {"wanted": 0, "found": 0, "false": 0, "range_error": []},
                "sent": {"wanted": 0, "found": 0, "false": 0, "range_error": []},
            },
        )
        capture_path = (
            run / "frames" / f"capture_{row['capture_sequence']:08d}.json"
            if row.get("capture_sequence") is not None
            else None
        )
        if capture_path is None or not capture_path.exists():
            unmatched += 1
            continue
        capture = json.loads(capture_path.read_text())
        if row["hits"] is not None:
            # Angle between NOMAD's camera axis and the true one: what a placed scan inherits.
            pose["pose_error"].append(angle(truth_axes(capture["quaternion"])[0], nomad_axes(*row["orientation"])[0]))
        if moving_near(captures, row["capture_sequence"], capture, truth_axes(capture["quaternion"])[0]):
            pose["moving"] += 1
            # NOMAD must refuse to place a scan while the camera turns: its pose is not known then.
            pose["moving_accepted"] += row["hits"] is not None
            continue
        pose["scans"] += 1
        pose["age_seconds"].append(row["age_seconds"])
        labels = cv2.imread(str(run / "frames" / capture["mask"]), cv2.IMREAD_GRAYSCALE)
        view = {**capture, "lens": capture.get("lens", lens)}
        if row.get("rectified_hfov_deg"):
            # NOMAD rectified the fisheye stream, so its cells are in that pinhole view: move the labels there.
            # Pixels outside the fisheye image, and the stamp the probe covered in the fisheye frame, are ignored.
            from fisheye import rectify_labels

            hfov = math.radians(row["rectified_hfov_deg"])
            labels = labels.copy()
            labels[:STAMP_PX, :STAMP_PX] = plan["ignore_label"]
            labels, inside = rectify_labels(labels, view["lens"], hfov)
            labels[~inside] = plan["ignore_label"]
            view = {**capture, "hfov_radians": hfov, "lens": None}
        classes, airframe_cells = classify(
            labels, row, view, items, airframe["label"], plan["ignore_label"], lens=view["lens"]
        )
        wanted = {}
        for cell in classes:
            if cell[0] == "hit":
                wanted[cell[1]] = min(wanted.get(cell[1], math.inf), cell[2])
        pose["must_hit"] += sum(cell[0] == "hit" for cell in classes)
        pose["clear"] += sum(cell[0] == "clear" for cell in classes)
        east, north = capture["position"][0], capture["position"][1]
        if row["sent_points"] is not None:
            sector_scores(point_sectors(row["sent_points"]), east, north, heading, wanted, known, pose["sent"])
        if row["hits"] is None:
            reason = row["refusal"] or "none"
            pose["refusals"][reason] = pose["refusals"].get(reason, 0) + 1
            continue
        ranges = iter(row["ranges"])
        false_here = 0
        for index, bit in enumerate(row["hits"]):
            if bit != "1":
                continue
            measured = next(ranges)
            if classes[index][0] == "hit":
                pose["tp"] += 1
                pose["range_error"].append(measured - classes[index][2])
            elif classes[index][0] == "clear":
                false_here += 1
            if airframe_cells[index]:
                pose["airframe_hits"] += 1
        pose["fp"] += false_here
        pose["scans_with_fp"] += false_here > 0
        sector_scores(row["distances_cm"], east, north, heading, wanted, known, pose["sectors"])
    report = {"run": run.name, "scans": len(rows), "unmatched": unmatched, "poses": {}}
    if lens is not None:
        report["lens"] = lens
    total = {
        "must_hit": 0,
        "tp": 0,
        "fp": 0,
        "clear": 0,
        "scans": 0,
        "scans_with_fp": 0,
        "moving_accepted": 0,
        "pose_error": [],
    }
    for index, pose in sorted(poses.items()):
        for key in total:
            total[key] += pose[key]
        report["poses"][index] = {
            "scans": pose["scans"],
            "moving": pose["moving"],
            "moving_accepted": pose["moving_accepted"],
            "pose_error_deg": percentiles(pose["pose_error"]),
            "refusals": pose["refusals"],
            "must_hit_cells": pose["must_hit"],
            "recall": rate(pose["tp"], pose["must_hit"]),
            "precision": rate(pose["tp"], pose["tp"] + pose["fp"]),
            "fp_cells_per_scan": rate(pose["fp"], pose["scans"]),
            "scans_with_fp": pose["scans_with_fp"],
            "airframe_hits": pose["airframe_hits"],
            "range_error_m": percentiles(pose["range_error"]),
            "age_seconds": percentiles(pose["age_seconds"]),
            **{
                name: {
                    "found": rate(pose[name]["found"], pose[name]["wanted"]),
                    "wanted": pose[name]["wanted"],
                    "false": pose[name]["false"],
                    "range_error_m": percentiles(pose[name]["range_error"]),
                }
                for name in ("sectors", "sent")
            },
        }
    report["total"] = {
        "recall": rate(total["tp"], total["must_hit"]),
        "precision": rate(total["tp"], total["tp"] + total["fp"]),
        "fp_cell_rate": rate(total["fp"], total["clear"]),
        "scans_with_fp": rate(total["scans_with_fp"], total["scans"]),
        "scans": total["scans"],
        "moving_accepted": total["moving_accepted"],
        "pose_error_deg": percentiles(total["pose_error"]),
    }
    autopilot = run / "autopilot-obstacles.jsonl"
    if autopilot.exists():
        lines = [json.loads(line) for line in autopilot.read_text().splitlines() if line]
        report["autopilot"] = autopilot_scores(lines, items, known, manifest["airframe"]["pose"])
    return report


def autopilot_scores(lines, items, known, pose):
    """Where ArduPilot put NOMAD's points: each OA_DB item during validation against the true trunk surfaces.

    surface_error_m is the horizontal distance from an item to the nearest known object's surface; an item more than
    2 m from every surface is false. height_m is the item height above or below the vehicle (both above the EKF
    origin), so a point sent without levelling shows its drop below the path.
    """
    out = {"items": 0, "false": 0, "surface_error_m": [], "height_m": [], "trunks_found": set(), "proximity": 0}
    for line in lines:
        message = line["message"]
        if line["stage"] != "validate":
            continue
        if message["kind"] == "proximity":
            out["proximity"] += 1
            continue
        latitude, longitude = message["vehicle"][0], message["vehicle"][1]
        north = math.radians(message["latitude"] - latitude) * 6378137
        east = math.radians(message["longitude"] - longitude) * 6378137 * math.cos(math.radians(latitude))
        x, y = pose[0] + east, pose[1] + north
        distance, nearest = min((math.hypot(x - item["x"], y - item["y"]) - item["radius"], item) for item in known)
        out["items"] += 1
        out["height_m"].append(abs(message["above_origin_m"] - message["vehicle_above_origin_m"]))
        out["surface_error_m"].append(abs(distance))
        if abs(distance) > 2:
            out["false"] += 1
        elif nearest in items:
            out["trunks_found"].add(nearest["label"])
    return {
        "items": out["items"],
        "false": out["false"],
        "proximity_reports": out["proximity"],
        "trunks_found": sorted(out["trunks_found"]),
        "trunks": len(items),
        "surface_error_m": percentiles(out["surface_error_m"]),
        "height_m": percentiles(out["height_m"]),
    }


def self_check():
    # Level camera at 4 m facing east (+X); a 0.5 m trunk 10 m east fills the centre cell.
    capture = {"quaternion": (1, 0, 0, 0), "position": (0, 0, 4), "hfov_radians": math.pi / 2}
    labels = np.zeros((90, 160), np.uint8)
    labels[:, 75:85] = 51
    items = [{"label": 51, "x": 10, "y": 0, "radius": 0.5}]
    classes, _ = classify(labels, {"columns": 16, "rows": 9}, capture, items, 50, 40)
    centre = classes[4 * 16 + 7]
    assert centre[0] == "hit" and abs(centre[2] - 9.5) < 1e-9, centre
    assert classes[0] == ("ignore",) and classes[7 * 16] == ("clear",), (classes[0], classes[7 * 16])
    # Bottom rows look 4 m below at under 9.5 m: more than 3 m below the camera, so outside the band.
    labels[:, :] = 51
    classes, _ = classify(labels, {"columns": 16, "rows": 9}, capture, items, 50, 40)
    assert classes[8 * 16 + 7] == ("ignore",), classes[8 * 16 + 7]
    # Gazebo yaw 0 faces east (NED heading 90): east is the nose, north is 90 degrees left (sector 54).
    assert sector(0, 0, 10, 0, 90) == 0 and sector(0, 0, 0, 10, 90) == 54 and sector(0, 0, 0, -10, 90) == 18
    out = {"wanted": 0, "found": 0, "false": 0, "range_error": []}
    readings = [NO_READING] * SECTORS
    readings[1], readings[30] = 950, 500
    sector_scores(readings, 0, 0, 90, {51: 9.5}, items, out)
    assert out == {"wanted": 1, "found": 1, "false": 1, "range_error": [0.0]}, out

    # An OA_DB item 9.5 m east of a body at the origin sits on the trunk surface; one 30 m north is false.
    def line(lat, lon):
        message = {
            "kind": "oa_db",
            "latitude": lat,
            "longitude": lon,
            "above_origin_m": 4.2,
            "vehicle": [0.0, 0.0, 0],
            "vehicle_above_origin_m": 4.0,
        }
        return {"stage": "validate", "message": message}

    east = math.degrees(9.5 / 6378137)
    scores = autopilot_scores([line(0, east), line(math.degrees(30 / 6378137), 0)], items, items, [0, 0, 4])
    assert scores["items"] == 2 and scores["false"] == 1 and scores["trunks_found"] == [51], scores
    assert scores["height_m"]["max"] == 0.2, scores
    on_surface = autopilot_scores([line(0, east)], items, items, [0, 0, 4])["surface_error_m"]["max"]
    assert on_surface < 1e-6, on_surface
    # Fisheye lens classification uses Kannala-Brandt rays when lens metadata is present.
    from fisheye import load_lens

    lens = load_lens("walksnail", 160, 90)
    fe_capture = {"quaternion": (1, 0, 0, 0), "position": (0, 0, 4), "hfov_radians": lens["hfov_radians"], "lens": lens}
    fe_labels = np.full((90, 160), 51, np.uint8)
    fe_classes, _ = classify(fe_labels, {"columns": 16, "rows": 9}, fe_capture, items, 50, 40)
    assert fe_classes[4 * 16 + 7][0] == "hit" and abs(fe_classes[4 * 16 + 7][2] - 9.5) < 1e-9, fe_classes[4 * 16 + 7]
    assert fe_classes[8 * 16 + 7] == ("ignore",), fe_classes[8 * 16 + 7]
    print("score_obstacles self-check passed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("run", nargs="?")
    parser.add_argument("--self-check", action="store_true")
    args = parser.parse_args()
    if args.self_check or not args.run:
        self_check()
    else:
        print(json.dumps(score(args.run), indent=2))
