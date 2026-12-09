# SPDX-License-Identifier: Apache-2.0
"""Score a NOMAD 3D map (PLY from the map viewer) against the wildlife or forest scene plan in a session.json.

The map and the plan share a frame: ENU metres from HOME, and the Gazebo spawn is HOME. Reports, per tree and
boulder, the distance from its centre line to the nearest mapped cell above the ground, and the share of mapped
cells above the ground that lie near no obstacle. Deer move, so cells near them count as unmatched.

Usage: python scripts/simulation/score_map.py nomad-map.ply <run>/session.json
"""

import argparse
import json
import math
from pathlib import Path

ABOVE_GROUND_M = 0.5
MATCH_M = 3.0


def read_ply(path: Path) -> list[tuple[float, float, float]]:
    lines = path.read_text().splitlines()
    count = next(int(line.split()[2]) for line in lines if line.startswith("element vertex"))
    start = lines.index("end_header") + 1
    return [tuple(map(float, line.split()[:3])) for line in lines[start : start + count]]


def score(cells, obstacles):
    above = [cell for cell in cells if cell[2] > ABOVE_GROUND_M]
    rows = []
    for index, (x, y, radius) in enumerate(obstacles):
        nearest = min((math.hypot(cx - x, cy - y) - radius for cx, cy, _ in above), default=math.inf)
        rows.append({"obstacle": index, "east": x, "north": y, "nearest_cell_m": max(0.0, nearest)})
    unmatched = sum(
        all(math.hypot(cx - x, cy - y) - radius > MATCH_M for x, y, radius in obstacles) for cx, cy, _ in above
    )
    return rows, unmatched, len(above)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("ply", type=Path)
    parser.add_argument("session", type=Path)
    args = parser.parse_args()
    plan = json.loads(args.session.read_text())["world"]["wildlife"]
    rows, unmatched, above = score(read_ply(args.ply), plan["obstacles"])
    for row in rows:
        print(
            f"obstacle {row['obstacle']:2d} at ({row['east']:6.1f}, {row['north']:6.1f}): "
            f"nearest mapped cell {row['nearest_cell_m']:.1f} m"
        )
    seen = [row for row in rows if row["nearest_cell_m"] <= MATCH_M]
    print(f"{len(seen)} of {len(rows)} obstacles mapped within {MATCH_M} m")
    print(f"{unmatched} of {above} cells above ground match no obstacle ({unmatched / max(1, above):.0%})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
