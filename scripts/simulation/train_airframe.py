# SPDX-License-Identifier: Apache-2.0
"""Train the airframe segmentation model and export it to ONNX (Windows, `pixi run -e train`).

    pixi run -e train python scripts/simulation/train_airframe.py --data local/airframe-data --out local/airframe-model

Data: airframe_dataset.py worlds under <data>/train and <data>/val (flight), and under <data>/ground-train and
<data>/ground-val (--ground: standing indoors, in a parking lot or on grass), and camera views of the pinned CC0
panoramas (`python scripts/simulation/prepare_assets.py backgrounds`) as real backgrounds and real empty views. Tests:
the ArduPilot Iris frames of earlier rendered runs (build/tests/simulation/run-*/frames, semantic label 50), a shape
the model never sees in training; views of three held-out panoramas with no aircraft; and validation airframes over
them.
Training draws thin airframes (mostly legs) THIN_WEIGHT times as often and paints a smooth sky behind SKY of the flying
ones. The evaluated model is an exponential moving average of the weights.
Epoch choice: the model proposes airframe cells and the two-heading learner removes look-alikes (near trunks and
poles). Per epoch, the threshold is the one of THRESHOLDS with the highest cell IoU on the standing validation
aircraft, from those with at most MAX_FALSE_CELLS false cells per empty view of the two validation panoramas (sky and
ground look the same at both headings, so the learner cannot remove those). The kept epoch has the highest such IoU.
The export moves the threshold to 0.5, so the plugin's cut stays the same. No epoch meets the false-cell limit: the
script fails, with no model.
Model: LR-ASPP on MobileNetV3-Large (torchvision, ImageNet backbone), one output: airframe probability per pixel.
ONNX: input "image" 1x3x240x320 RGB, ImageNet-normalised; output "airframe" 1x1x240x320 in 0..1.
"""

import argparse
import json
import math
import random
import time
from pathlib import Path

import cv2
import numpy as np
import torch
import torch.nn.functional as F
import torchvision
from torch.optim.swa_utils import AveragedModel, get_ema_multi_avg_fn

WIDTH, HEIGHT = 320, 240
MEAN = np.array([0.485, 0.456, 0.406], np.float32)
STD = np.array([0.229, 0.224, 0.225], np.float32)
IRIS_LABEL = 50
CELLS = (24, 32)  # MonocularDepth grid (rows, columns); a cell is airframe at AirframeLearner.AirframeShare
SHARE = 0.1
LEARNED_RECALL = 0.7  # AirframeLearner.HitFraction: a leg direction needs this share of airframe votes
MAX_FALSE_CELLS = 1.0
THIN = 0.04  # airframe share of a frame below which it is mostly bare legs or a prop tip
THIN_WEIGHT = 3.0
SKY = 0.3  # share of training images given a smooth sky (sky())
PASTE = 0.4  # share of flying training airframes put over another background
THRESHOLDS = (0.3, 0.5, 0.7, 0.9)


def pairs(folder):
    return [(str(jpg), str(jpg.with_suffix(".png"))) for jpg in sorted(Path(folder).glob("world-*/*.jpg"))]


def iris_pairs(runs, limit):
    """Every Nth labelled capture of each earlier rendered run, at most limit in all. A run with no airframe label in
    any sampled capture lost its labels (the airframe is always in some views), so it is skipped: its empty masks
    would score the real airframe as false cells."""
    found = []
    for run in sorted(Path(runs).glob("run-*")):
        masks = sorted((run / "frames").glob("capture_*.mask.png"))
        masks = masks[:: max(1, len(masks) // 150)]
        if masks and not any((cv2.imread(str(m), cv2.IMREAD_GRAYSCALE) == 50).any() for m in masks):
            print(f"skip {run.name}: no airframe label in {len(masks)} captures")
            continue
        found += [(str(m).replace(".mask.png", ".png"), str(m)) for m in masks]
    random.Random(5).shuffle(found)
    return found[:limit]


def photo_views(folder):
    """Random camera views (640x480, 90 degrees) of each pinned panorama: (training, validation, held-out views)."""
    from panorama import camera_view
    from prepare_assets import acquire, assets_for

    root = Path(__file__).resolve().parents[2] / "local/simulation/assets/backgrounds"
    views = {"train": [], "val": [], "test": []}
    for asset in assets_for("backgrounds"):
        part = "test" if "held out" in asset["use"] else "val" if "validation" in asset["use"] else "train"
        target = folder / part / Path(asset["name"]).stem
        count = 300 if part == "train" else 200
        if not target.is_dir() or len(list(target.glob("*.jpg"))) != count:
            target.mkdir(parents=True, exist_ok=True)
            source = cv2.imread(str(acquire(root, asset)))
            rng = random.Random(asset["sha256"])
            for index in range(count):  # pitch -60 (ground) to +30 (sky)
                pose = (rng.uniform(-180, 180), rng.uniform(-60, 30), rng.uniform(-10, 10))
                cv2.imwrite(str(target / f"{index:04d}.jpg"), camera_view(source, pose), [cv2.IMWRITE_JPEG_QUALITY, 95])
        views[part] += [(str(path), None) for path in sorted(target.glob("*.jpg"))]
    return views["train"], views["val"], views["test"]


def share(item):
    return 0.0 if item[1] is None else float((cv2.imread(item[1], cv2.IMREAD_GRAYSCALE) > 127).mean())


def thin(items):
    """Frames whose airframe share is above 0 and below THIN."""
    return [item for item in items if 0 < (read(*item)[1] > 127).mean() < THIN]


def read(image_path, mask_path):
    image = cv2.cvtColor(cv2.imread(image_path), cv2.COLOR_BGR2RGB)
    if mask_path is None:  # a real view with no aircraft
        return image, np.zeros(image.shape[:2], np.uint8)
    mask = cv2.imread(mask_path, cv2.IMREAD_UNCHANGED)
    if mask_path.endswith(".mask.png"):  # an Iris semantic label image, not a 0/255 mask
        mask = np.where((mask[..., 0] if mask.ndim == 3 else mask) == IRIS_LABEL, 255, 0).astype(np.uint8)
    return image, mask


def tensor(image):
    return torch.from_numpy(((image.astype(np.float32) / 255 - MEAN) / STD).transpose(2, 0, 1).copy())


class Train(torch.utils.data.Dataset):
    """Synthetic worlds with heavy augmentation: other backgrounds, camera effects and video compression."""

    def __init__(self, items, backgrounds, photos):
        self.items, self.backgrounds, self.photos = items, backgrounds, photos

    def __len__(self):
        return len(self.items)

    def __getitem__(self, index):
        rng = np.random.default_rng()
        image, mask = read(*self.items[index])
        # A standing aircraft keeps its scene: pasted over photos alone, the model marks any smooth rendered wall.
        standing = "ground-train" in self.items[index][0]
        if not standing and mask.any() and rng.random() < PASTE:
            # The rendered airframe over a real view or another world's empty view: the model must not learn the scene.
            pool = self.photos if rng.random() < 0.7 else self.backgrounds
            other = read(*pool[rng.integers(len(pool))])[0]
            if rng.random() < 0.5:
                other = other[:, ::-1]
            image = np.where(mask[..., None] > 0, image, other)
        if not standing and rng.random() < SKY:
            image = np.where(mask[..., None] > 0, image, sky(image, rng))
        # Crop and scale (zoom 1-1.6x), small roll, mirror.
        scale = rng.uniform(1, 1.6)
        angle = rng.uniform(-12, 12)
        h, w = mask.shape
        centre = (w / 2 + rng.uniform(-0.15, 0.15) * w, h / 2 + rng.uniform(-0.15, 0.15) * h)
        matrix = cv2.getRotationMatrix2D(centre, angle, scale)
        matrix[:, 2] += (w / 2 - centre[0], h / 2 - centre[1])
        image = cv2.warpAffine(image, matrix, (w, h), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
        mask = cv2.warpAffine(mask, matrix, (w, h), flags=cv2.INTER_NEAREST, borderMode=cv2.BORDER_REFLECT)
        if rng.random() < 0.5:
            image, mask = image[:, ::-1], mask[:, ::-1]
        image = cv2.resize(image, (WIDTH, HEIGHT), interpolation=cv2.INTER_AREA)
        mask = cv2.resize(mask, (WIDTH, HEIGHT), interpolation=cv2.INTER_NEAREST)
        image = camera_effects(image, rng)
        return tensor(image), torch.from_numpy((mask > 127).astype(np.float32))[None]


def sky(image, rng):
    """The image with a smooth sky above a random, tilted horizon: blue, grey or white, brighter at the horizon. Few
    training panoramas have a clear sky, and a model that never saw one marks it all as airframe."""
    h, w = image.shape[:2]
    if rng.random() < 0.6:
        hsv = (rng.uniform(95, 125), rng.uniform(60, 255), rng.uniform(110, 255))
    else:
        hsv = (rng.uniform(0, 180), rng.uniform(0, 25), rng.uniform(120, 255))
    top = cv2.cvtColor(np.uint8([[hsv]]), cv2.COLOR_HSV2RGB)[0, 0].astype(np.float32)
    bottom = top + (255 - top) * rng.uniform(0, 0.6)
    horizon = rng.uniform(0.1, 0.9) * h
    slope = rng.uniform(-0.3, 0.3)
    yy, xx = np.indices((h, w), dtype=np.float32)
    line = horizon + slope * (xx - w / 2)
    blend = np.clip(yy / np.maximum(line, 1), 0, 1)[..., None]
    fill = top * (1 - blend) + bottom * blend + rng.normal(0, rng.uniform(0, 3), (h, w, 1))
    return np.where((yy < line)[..., None], np.clip(fill, 0, 255), image).astype(np.uint8)


def camera_effects(image, rng):
    """Exposure, white balance, noise, blur and JPEG/H.264-like block loss."""
    image = image.astype(np.float32)
    image = image * rng.uniform(0.5, 1.4) + rng.uniform(-30, 30)  # gain and offset
    image = image * rng.uniform(0.85, 1.15, 3)  # white balance
    grey = image.mean(2, keepdims=True)
    image = grey + (image - grey) * rng.uniform(0.4, 1.4)  # saturation
    image = 255 * (np.clip(image, 0, 255) / 255) ** rng.uniform(0.7, 1.4)
    if rng.random() < 0.5:
        image += rng.normal(0, rng.uniform(1, 10), image.shape)
    image = np.clip(image, 0, 255).astype(np.uint8)
    if rng.random() < 0.3:
        image = cv2.GaussianBlur(image, (0, 0), rng.uniform(0.5, 1.8))
    if rng.random() < 0.3:  # motion blur along a random direction
        size = int(rng.integers(3, 10))
        kernel = np.zeros((size, size), np.float32)
        kernel[size // 2] = 1 / size
        kernel = cv2.warpAffine(
            kernel, cv2.getRotationMatrix2D((size / 2, size / 2), rng.uniform(0, 180), 1), (size, size)
        )
        image = cv2.filter2D(image, -1, kernel / max(kernel.sum(), 1e-6))
    if rng.random() < 0.7:
        ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, int(rng.integers(20, 90))])
        image = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
    return image


class Plain(torch.utils.data.Dataset):
    """Test frames as they are; with backgrounds, frame i's airframe over background i (a fixed pairing)."""

    def __init__(self, items, backgrounds=None):
        self.items, self.backgrounds = items, backgrounds

    def __len__(self):
        return len(self.items)

    def __getitem__(self, index):
        image, mask = read(*self.items[index])
        if self.backgrounds:
            other = read(*self.backgrounds[index % len(self.backgrounds)])[0]
            image = np.where(mask[..., None] > 0, image, other)
        image = cv2.resize(image, (WIDTH, HEIGHT), interpolation=cv2.INTER_AREA)
        mask = cv2.resize(mask, (WIDTH, HEIGHT), interpolation=cv2.INTER_NEAREST)
        return tensor(image), torch.from_numpy((mask > 127).astype(np.float32))[None]


class Probability(torch.nn.Module):
    """Airframe probability, shifted so that the chosen threshold reads 0.5."""

    def __init__(self, model, threshold):
        super().__init__()
        self.model, self.cutoff = model, math.log(threshold / (1 - threshold))

    def forward(self, image):
        return torch.sigmoid(self.model(image)["out"] - self.cutoff)


def build():
    return torchvision.models.segmentation.lraspp_mobilenet_v3_large(
        weights=None, weights_backbone=torchvision.models.MobileNet_V3_Large_Weights.IMAGENET1K_V1, num_classes=1
    )


def loss_of(logits, target):
    probability = torch.sigmoid(logits)
    dice = 1 - (2 * (probability * target).sum((1, 2, 3)) + 1) / (
        probability.sum((1, 2, 3)) + target.sum((1, 2, 3)) + 1
    )
    return F.binary_cross_entropy_with_logits(logits, target) + dice.mean()


@torch.no_grad()
def evaluate(model, loader, device, threshold=0.5):
    """Pixel IoU; cell IoU on the depth grid; and, over frames with no aircraft, the share with any false cell and
    the mean false cells per frame (each false cell would hide a real obstacle direction once learned). Cell recall,
    and the share of frames with airframe whose own cell recall reaches LEARNED_RECALL."""
    model.eval()
    counts = dict(inter=0, union=0, cell_inter=0, cell_union=0, empty=0, empty_hit=0, false_cells=0)
    counts.update(cells=0, truth_cells=0, framed=0, framed_learned=0)
    for image, target in loader:
        predicted = (model(image.to(device))["out"] > math.log(threshold / (1 - threshold))).float()
        target = target.to(device)
        counts["inter"] += (predicted * target).sum().item()
        counts["union"] += ((predicted + target) > 0).sum().item()
        cells = F.adaptive_avg_pool2d(predicted, CELLS) >= SHARE
        truth = F.adaptive_avg_pool2d(target, CELLS) >= SHARE
        counts["cell_inter"] += (cells & truth).sum().item()
        counts["cell_union"] += (cells | truth).sum().item()
        counts["cells"] += cells.sum().item()
        none = target.sum((1, 2, 3)) == 0
        false = (cells & ~truth).sum((1, 2, 3))
        counts["empty"] += none.sum().item()
        counts["empty_hit"] += (none & (false > 0)).sum().item()
        counts["false_cells"] += false[none].sum().item()
        truth_cells, found = truth.sum((1, 2, 3)), (cells & truth).sum((1, 2, 3))
        counts["truth_cells"] += truth_cells.sum().item()
        counts["framed"] += (truth_cells > 0).sum().item()
        counts["framed_learned"] += ((truth_cells > 0) & (found >= LEARNED_RECALL * truth_cells)).sum().item()
    model.train()
    empty = max(counts["empty"], 1)
    return {
        "iou": round(counts["inter"] / max(counts["union"], 1), 4),
        "cell_iou": round(counts["cell_inter"] / max(counts["cell_union"], 1), 4),
        "cell_precision": round(counts["cell_inter"] / max(counts["cells"], 1), 4),
        "cell_recall": round(counts["cell_inter"] / max(counts["truth_cells"], 1), 4),
        "frames_learned": round(counts["framed_learned"] / max(counts["framed"], 1), 4),
        "empty_frames": counts["empty"],
        "empty_with_false_cells": round(counts["empty_hit"] / empty, 4),
        "false_cells_per_empty": round(counts["false_cells"] / empty, 3),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--data", type=Path, default=Path("local/airframe-data"))
    parser.add_argument("--runs", type=Path, default=Path("build/tests/simulation"))
    parser.add_argument("--out", type=Path, default=Path("local/airframe-model"))
    parser.add_argument("--epochs", type=int, default=10)
    parser.add_argument("--batch", type=int, default=32)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--start", type=Path, help="weights of an earlier epoch to continue from")
    parser.add_argument("--samples", type=int, default=32000, help="training images drawn per epoch")
    parser.add_argument("--train-on-iris", action="store_true", help="pipeline check only: train on the Iris runs")
    args = parser.parse_args()
    torch.manual_seed(1)
    device = "cuda"
    iris = iris_pairs(args.runs, 3000)
    if args.train_on_iris:
        # Split by run: frames within one run are near-duplicates.
        runs = sorted({Path(p).parents[1].name for p, _ in iris})
        held = set(runs[::4])
        train = [p for p in iris if Path(p[0]).parents[1].name not in held]
        val = test = [p for p in iris if Path(p[0]).parents[1].name in held]
        backgrounds = []
    else:
        train, val, test = pairs(args.data / "train"), pairs(args.data / "val"), iris
        train += pairs(args.data / "ground-train")
        backgrounds = [p for p in train if not cv2.imread(p[1], cv2.IMREAD_GRAYSCALE).any()]
    photos, val_photos, held_photos = photo_views(args.data / "photos")
    near = pairs(args.data / "near")
    if not near:
        raise SystemExit(f"No near-trunk test worlds in {args.data / 'near'}: generate them with --near first")
    ground = pairs(args.data / "ground-val")
    if not ground:
        raise SystemExit(f"No standing validation aircraft in {args.data / 'ground-val'}: generate them with --ground")
    print(
        f"train {len(train)} + {len(photos)} real views (empty rendered {len(backgrounds)}), val {len(val)}, "
        f"validation real views {len(val_photos)}, iris test {len(test)}, held-out real views {len(held_photos)}",
        flush=True,
    )
    items = train + photos
    weights = [THIN_WEIGHT if 0 < share(item) < THIN else 1.0 for item in items]
    sampler = torch.utils.data.WeightedRandomSampler(weights, args.samples, replacement=True)
    loader = torch.utils.data.DataLoader(
        Train(items, backgrounds or photos, photos),
        args.batch,
        sampler=sampler,
        drop_last=True,
        num_workers=args.workers,
        persistent_workers=True,
        pin_memory=True,
    )
    tests = {
        "val": Plain(val),
        # Epoch choice: cell IoU on the standing validation aircraft, and false cells over the validation panoramas.
        "ground": Plain(ground),
        "val_thin": Plain(thin(val)),
        "real_val": Plain(val_photos),
        "iris": Plain(test),
        # Small airframe share: mostly bare legs at a level gimbal, the case a pole-shy model misses.
        "iris_legs": Plain(thin(test)),
        "real_empty": Plain(held_photos),
        "val_on_real": Plain(val, held_photos),
        # Hovers among near trunks and poles: a test only. Training on them teaches the model to miss legs.
        "near": Plain(near),
    }
    tests = {name: torch.utils.data.DataLoader(data, 64, num_workers=4) for name, data in tests.items()}
    model = build().to(device)
    if args.start:
        model.load_state_dict(torch.load(args.start))
    average = AveragedModel(model, multi_avg_fn=get_ema_multi_avg_fn(0.999), use_buffers=True)
    optimiser = torch.optim.AdamW(model.parameters(), 1e-3, weight_decay=1e-4)
    schedule = torch.optim.lr_scheduler.OneCycleLR(optimiser, 1e-3, total_steps=args.epochs * len(loader))
    args.out.mkdir(parents=True, exist_ok=True)
    history, best = [], None
    for epoch in range(args.epochs):
        started, total = time.monotonic(), 0.0
        for image, target in loader:
            with torch.autocast("cuda", dtype=torch.bfloat16):
                logits = model(image.to(device, non_blocking=True))["out"]
            loss = loss_of(logits.float(), target.to(device, non_blocking=True))
            optimiser.zero_grad(set_to_none=True)
            loss.backward()
            optimiser.step()
            schedule.step()
            average.update_parameters(model)
            total += loss.item()
        evaluated = average.module
        torch.save(evaluated.state_dict(), args.out / f"epoch-{epoch:02d}.pt")
        # Epoch choice on validation data only (module docstring); the Iris and the held-out real views stay tests.
        threshold = max(
            (
                cut
                for cut in THRESHOLDS
                if evaluate(evaluated, tests["real_val"], device, cut)["false_cells_per_empty"] <= MAX_FALSE_CELLS
            ),
            key=lambda cut: evaluate(evaluated, tests["ground"], device, cut)["cell_iou"],
            default=None,
        )
        row = {
            "epoch": epoch,
            "loss": round(total / len(loader), 4),
            "seconds": round(time.monotonic() - started),
            "threshold": threshold,
            **{name: evaluate(evaluated, data, device, threshold or 0.5) for name, data in tests.items()},
        }
        history.append(row)
        score = row["ground"]["cell_iou"]
        if threshold is not None and (best is None or score > best[0]):
            best = (score, epoch, threshold)
            torch.save(evaluated.state_dict(), args.out / "airframe.pt")
        print(json.dumps(row), flush=True)
    if best is None:
        (args.out / "metrics.json").write_text(json.dumps({"history": history, "kept_epoch": None}, indent=1))
        raise SystemExit(f"No epoch had at most {MAX_FALSE_CELLS} false cells per validation real view: no model")
    model.load_state_dict(torch.load(args.out / "airframe.pt"))
    print(f"kept epoch {best[1]} at threshold {best[2]}", flush=True)
    model.eval().cpu()
    torch.onnx.export(
        Probability(model, best[2]),
        torch.zeros(1, 3, HEIGHT, WIDTH),
        args.out / "airframe_segmenter.onnx",
        input_names=["image"],
        output_names=["airframe"],
        opset_version=17,
        dynamo=False,
    )
    (args.out / "metrics.json").write_text(
        json.dumps(
            {
                "history": history,
                "kept_epoch": best[1],
                "threshold": best[2],
                "train": len(train),
                "real_views": len(photos),
                "val": len(val),
                "iris_test": len(test),
                "validation_real_views": len(val_photos),
                "held_out_real_views": len(held_photos),
            },
            indent=1,
        )
    )


if __name__ == "__main__":
    main()
