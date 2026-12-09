# SPDX-License-Identifier: Apache-2.0
"""Score an airframe model on random aircraft that stand on the ground (Windows, `pixi run -e train`).

    pixi run -e train python scripts/simulation/airframe_benchmark.py local/airframe-model/airframe.pt

Data: `airframe_dataset.py --ground --sweep` worlds, one unseen random aircraft each. Per world, it learns the mask as
AirframeLearner does (two gimbal sweeps, HOLD noisy frames per hold, POSE_ERROR degrees of pose error), then applies it
to the world's random test views as AirframeMask.DepthCells does. A depth cell is correct when the mask hides it and
at least SHARE of its pixels is airframe, or neither. Reports accuracy (all cells), recall (airframe cells hidden) and
precision (hidden cells that are airframe) per world. With --panorama, a real photo replaces the rendered background.
"""

import argparse
import json
import math
from collections import defaultdict
from pathlib import Path

import cv2
import numpy as np
import torch
import torch.nn.functional as F
import train_airframe as t

HOLD, HITS, SHARE = 6, 0.7, t.SHARE  # AirframeLearner.HoldFrames, HitFraction, AirframeShare
SECTORS = 16
GRID, DEPTH = (48, 64), t.CELLS  # airframe and depth cells (rows, columns)
POSE_ERROR = 0.5
_azimuth = np.radians((np.arange(180) + 0.5) * 2 - 180)
_elevation = np.radians((np.arange(90) + 0.5) * 2 - 90)[:, None]
BINS = np.stack(
    np.broadcast_arrays(
        np.cos(_elevation) * np.cos(_azimuth), np.cos(_elevation) * np.sin(_azimuth), np.sin(_elevation)
    ),
    -1,
).reshape(-1, 3)


def matrix(q):
    w, x, y, z = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


class View:
    """AirframeView: the camera in body axes (x forward, y left, z up), and the lens."""

    def __init__(self, pose, hfov, rng=None):
        error = np.radians(rng.normal(0, POSE_ERROR / math.sqrt(2), 3)) if rng is not None else np.zeros(3)
        small = np.array([[1, -error[2], error[1]], [error[2], 1, -error[0]], [-error[1], error[0], 1]])
        self.camera = (
            matrix(pose["body"]).T
            @ matrix(pose["orientation"])
            @ np.linalg.qr(small)[0]
            @ np.diag(np.sign(np.diag(np.linalg.qr(small)[1])))
        )
        self.half = (math.tan(hfov / 2), math.tan(hfov / 2) * 0.75)
        self.pointing = pose["gimbal"][1] + (math.degrees(error[2]))

    def sector(self):
        return round(self.pointing % 360 / 22.5) % SECTORS

    def sectors(self):
        return [s for s in range(SECTORS) if abs((self.pointing - 22.5 * s + 180) % 360 - 180) < 16.25]

    def cells(self):
        """The GRID cell (flat index) that shows each direction bin; -1 out of view."""
        local = BINS @ self.camera
        ahead = np.maximum(local[:, 0], 1e-9)
        x, y = ((1 - local[:, axis] / ahead / half) / 2 for axis, half in ((1, self.half[0]), (2, self.half[1])))
        shown = (local[:, 0] > 0) & (x >= 0) & (x < 1) & (y >= 0) & (y < 1)
        cell = np.clip(y * GRID[0], 0, GRID[0] - 1).astype(int) * GRID[1] + np.clip(x * GRID[1], 0, GRID[1] - 1).astype(
            int
        )
        return np.where(shown, cell, -1)

    def hidden(self, mask):
        """AirframeMask.DepthCells: a depth cell is hidden when one of its ninths is masked."""
        rows, columns = DEPTH[0] * 3, DEPTH[1] * 3
        x = (1 - (np.arange(columns) + 0.5) / columns * 2) * self.half[0]
        y = (1 - (np.arange(rows) + 0.5) / rows * 2) * self.half[1]
        left, up = np.meshgrid(x, y)
        rays = np.stack((np.ones_like(left), left, up), -1) @ self.camera.T
        azimuth = np.degrees(np.arctan2(rays[..., 1], rays[..., 0]))
        elevation = np.degrees(np.arctan2(rays[..., 2], np.hypot(rays[..., 0], rays[..., 1])))
        row = np.clip((elevation + 90) // 2, 0, 89).astype(int)
        ninths = mask[self.sector()][row * 180 + ((azimuth + 180) // 2).astype(int) % 180]
        return ninths.reshape(DEPTH[0], 3, DEPTH[1], 3).any((1, 3))


def panorama_view(source, pose, hfov, shape):
    h, w = shape
    left = (1 - (np.arange(w) + 0.5) / w * 2) * math.tan(hfov / 2)
    up = (1 - (np.arange(h) + 0.5) / h * 2) * math.tan(hfov / 2) * h / w
    rays = np.stack((np.ones((h, w)), *np.meshgrid(left, up)), -1) @ matrix(pose["orientation"]).T
    u = (0.5 - np.arctan2(rays[..., 1], rays[..., 0]) / (2 * math.pi)) * source.shape[1]
    v = (0.5 - np.arctan2(rays[..., 2], np.hypot(rays[..., 0], rays[..., 1])) / math.pi) * source.shape[0]
    return cv2.remap(source, u.astype(np.float32), v.astype(np.float32), cv2.INTER_LINEAR, borderMode=cv2.BORDER_WRAP)


def noisy(image, rng):
    image = np.clip(image + rng.normal(0, 3, image.shape), 0, 255).astype(np.uint8)
    return cv2.imdecode(cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 70])[1], cv2.IMREAD_COLOR)


@torch.no_grad()
def shares(model, images, grid):
    """Airframe share per cell of each image, as the media worker pools it."""
    size = (t.WIDTH, t.HEIGHT)
    batch = torch.stack([t.tensor(cv2.resize(i, size, interpolation=cv2.INTER_AREA)) for i in images]).cuda()
    return F.adaptive_avg_pool2d((model(batch) > 0.5).float(), grid)[:, 0].cpu().numpy()


def score(counts):
    tp, fp, fn, tn = counts
    total = tp + fp + fn + tn
    return {
        "accuracy": (tp + tn) / total,
        "recall": tp / max(tp + fn, 1),
        "precision": tp / max(tp + fp, 1),
        "airframe": (tp + fn) / total,
    }


def counts_of(hidden, truth):
    pairs = ((hidden & truth), (hidden & ~truth), (~hidden & truth), (~hidden & ~truth))
    return np.array([int(p.sum()) for p in pairs])


def run_world(model, folder, source, rng):
    shape = json.loads((folder / "shape.json").read_text())
    hfov = math.radians(shape["hfov_deg"])
    seen, found = np.zeros((SECTORS, len(BINS)), bool), [np.zeros((SECTORS, len(BINS)), bool) for _ in range(2)]
    learned, single = np.zeros(4, int), np.zeros(4, int)
    mask = None
    for line in (folder / "poses.jsonl").read_text().splitlines():
        pose = json.loads(line)
        path = folder / f"{pose['image']:05d}.jpg"
        image, truth = t.read(str(path), str(path.with_suffix(".png")))
        if source is not None:
            view = panorama_view(source, pose, hfov, truth.shape)
            image = np.where(truth[..., None] > 0, image, view)
        view = View(pose, hfov, rng)
        if pose["stage"].startswith("learn"):
            if model is None:
                marked = [
                    cv2.resize((truth > 127).astype(np.float32), GRID[::-1], interpolation=cv2.INTER_AREA) >= SHARE
                ] * HOLD
            else:
                marked = shares(model, [noisy(image, rng) for _ in range(HOLD)], GRID) >= SHARE
            at = view.cells()
            hits = sum(np.append(cells.reshape(-1), False)[at].astype(int) for cells in marked)
            for sector in view.sectors():
                seen[sector] |= at >= 0
                found[int(pose["stage"][-1])][sector] |= hits >= HITS * HOLD
            continue
        if mask is None:
            mask = found[0] & found[1]
            mask |= ~seen & (np.roll(mask, 1, 0) | np.roll(mask, -1, 0))
        actual = cv2.resize((truth > 127).astype(np.float32), DEPTH[::-1], interpolation=cv2.INTER_AREA) >= SHARE
        learned += counts_of(view.hidden(mask), actual)
        single += counts_of(actual if model is None else shares(model, [noisy(image, rng)], DEPTH)[0] >= SHARE, actual)
    return shape, score(learned), score(single)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("model", type=Path)
    parser.add_argument("--data", type=Path, default=Path("local/airframe-data/ground-test"))
    parser.add_argument("--panorama", help="real background: a pinned panorama name, for example mall_parking_lot")
    parser.add_argument("--threshold", type=float, default=0.5)
    parser.add_argument("--worlds", type=int, default=1000)
    args = parser.parse_args()
    model = None  # "truth": perfect labels, to measure the mask geometry alone
    if str(args.model) != "truth":
        model = t.build().cuda().eval()
        model.load_state_dict(torch.load(args.model))
        model = t.Probability(model, args.threshold).cuda().eval()
    source = None
    if args.panorama:
        path = Path(__file__).resolve().parents[2] / f"local/simulation/assets/backgrounds/{args.panorama}.jpg"
        source = cv2.cvtColor(cv2.imread(str(path)), cv2.COLOR_BGR2RGB)
    rng, rows = np.random.default_rng(7), defaultdict(list)
    for folder in sorted(path.parent for path in args.data.glob("world-*/poses.jsonl"))[: args.worlds]:
        shape, learned, single = run_world(model, folder, source, rng)
        kind = args.panorama or shape["ground"]
        for name in (kind, "all"):
            rows[name].append((learned, single))
        print(
            folder.name,
            kind,
            shape["gear"],
            f"fov {shape['hfov_deg']:.0f}",
            "mask",
            {k: round(v, 3) for k, v in learned.items()},
            "one frame",
            {k: round(v, 3) for k, v in single.items()},
            flush=True,
        )
    for name, items in rows.items():
        for index, label in enumerate(("learned mask", "one frame")):
            mean = {k: round(float(np.mean([i[index][k] for i in items])), 4) for k in items[0][index]}
            worst = min(i[index]["accuracy"] for i in items)
            passed = sum(i[index]["accuracy"] >= 0.95 for i in items)
            print(f"{name}: {label} {mean}, worst accuracy {worst:.3f}, {passed}/{len(items)} aircraft at 95%")


if __name__ == "__main__":
    main()
