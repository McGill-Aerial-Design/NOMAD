# SPDX-License-Identifier: Apache-2.0
"""Scenes for an aircraft that stands on the ground: a room, a parking lot or a grass field (airframe_dataset.py
--ground). Floors are procedural textures, so each world has its own. Lengths are metres."""

import cv2
import numpy as np

TILE, TILES = 3.0, 7  # the floor: TILES x TILES squares of TILE metres with one texture
KINDS = ("indoor", "parking", "grass")


def noise(rng, size, scale):
    """Smooth random field of about zero mean and unit spread; scale is the feature size in pixels."""
    small = rng.standard_normal((max(2, size // scale),) * 2).astype(np.float32)
    return cv2.resize(small, (size, size), interpolation=cv2.INTER_CUBIC)


def floor(rng, kind, size=1024):
    """One floor square as a BGR image."""
    fields = [noise(rng, size, scale) for scale in (1, 4, 16, 128)]
    if kind == "grass":
        hsv = np.empty((size, size, 3), np.float32)
        blades = cv2.resize(noise(rng, size, 2)[: size // 4], (size, size))
        hsv[..., 0] = rng.uniform(22, 50) + 4 * fields[3] + 3 * fields[2]
        hsv[..., 1] = rng.uniform(70, 170) + 20 * fields[2] + 10 * fields[1]
        hsv[..., 2] = rng.uniform(70, 150) + 22 * blades + 14 * fields[1] + 12 * fields[3]
        return cv2.cvtColor(np.clip(hsv, 0, (179, 255, 255)).astype(np.uint8), cv2.COLOR_HSV2BGR)
    if kind == "parking":
        shade = rng.uniform(80, 165) + rng.uniform(5, 18) * fields[0] + 5 * fields[1] + 8 * fields[3]
        image = np.repeat(shade[..., None], 3, 2) * rng.uniform(0.95, 1.05, 3)
        if rng.random() < 0.7:  # one painted line per square: parking bays 3 m apart
            paint = np.array([255, 255, 255] if rng.random() < 0.7 else [40, 190, 230], np.float32)
            at, width = int(rng.integers(0, size)), int(rng.integers(25, 45))
            worn = np.clip(0.8 + 0.2 * fields[1], 0, 1)[:, at : at + width, None]
            image[:, at : at + width] = worn * paint * rng.uniform(0.6, 0.95) + (1 - worn) * image[:, at : at + width]
        return np.clip(image, 0, 255).astype(np.uint8)
    colour = np.array([rng.uniform(40, 235)] * 3) * rng.uniform(0.8, 1.2, 3)
    style = rng.choice(("concrete", "tiles", "wood", "carpet"))
    image = colour + (rng.uniform(1, 4) * fields[0] + 4 * fields[3])[..., None] * np.ones(3)
    if style == "tiles":
        step, joint = size // int(rng.integers(5, 12)), int(rng.integers(2, 7))
        yy, xx = np.indices((size, size))
        shade = rng.uniform(0.92, 1.08, (size // step + 1,) * 2)
        image *= shade[yy // step, xx // step][..., None]
        image[(yy % step < joint) | (xx % step < joint)] *= rng.uniform(0.5, 0.9)
    elif style == "wood":
        plank = size // int(rng.integers(16, 30))
        image = np.array([60, 105, 160]) * rng.uniform(0.6, 1.4) + 6 * fields[1][..., None]
        grain = cv2.resize(fields[0][:, : size // 32], (size, size))
        image = (image + 9 * grain[..., None]) * rng.uniform(0.85, 1.15, size // plank + 1)[np.arange(size) // plank][
            :, None, None
        ]
        image[np.arange(size) % plank < 2] *= 0.6
    elif style == "carpet":
        image = image + (14 * fields[0])[..., None]
    return np.clip(image, 0, 255).astype(np.uint8)


def scene(rng, kind, span, draw):
    """Visuals around an aircraft of this reach at the origin. rng: random.Random; draw: the dataset's shape helpers."""
    items = []

    def add(pose, geometry, rgb):
        items.append(draw.visual(f"item{len(items)}", pose, geometry, rgb))

    def around(low, high):
        distance, bearing = rng.uniform(span + low, span + high), rng.uniform(-np.pi, np.pi)
        return distance * np.cos(bearing), distance * np.sin(bearing)

    if kind == "indoor":
        wall, half, height = draw.colour(rng), (rng.uniform(2.5, 10), rng.uniform(2.5, 10)), rng.uniform(2.4, 7)
        if rng.random() < 0.6:
            wall = (
                tuple(rng.uniform(0.6, 0.95) for _ in range(3)) if rng.random() < 0.3 else (rng.uniform(0.6, 0.95),) * 3
            )
        half = tuple(max(h, span + 1.5) for h in half)
        for axis in (0, 1):
            for side in (-1, 1):
                at = [0, 0, height / 2, 0, 0, 0]
                at[axis] = side * half[axis]
                size = [2 * half[0], 2 * half[1], height]
                size[axis] = 0.1
                add(at, draw.box(*size), wall)
                for _ in range(rng.randint(0, 4)):  # doors, windows and posters on this wall
                    panel = [rng.uniform(0.4, 2)] * 2 + [rng.uniform(0.4, 2.2)]
                    panel[axis] = 0.04
                    at = [0, 0, rng.uniform(panel[2] / 2, max(panel[2] / 2 + 0.1, height - panel[2] / 2)), 0, 0, 0]
                    at[axis] = side * (half[axis] - 0.07)
                    at[1 - axis] = rng.uniform(-0.8, 0.8) * half[1 - axis]
                    add(at, draw.box(*panel), draw.colour(rng))
        add((0, 0, height, 0, 0, 0), draw.box(2 * half[0], 2 * half[1], 0.1), (rng.uniform(0.6, 0.95),) * 3)
        for _ in range(rng.randint(1, 6)):  # ceiling lamps
            lamp = (rng.uniform(-0.7, 0.7) * half[0], rng.uniform(-0.7, 0.7) * half[1], height - 0.1, 0, 0, 0)
            add(lamp, draw.box(rng.uniform(0.2, 1.5), 0.3, 0.05), (1, 1, 1))
        for _ in range(rng.randint(2, 10)):  # tables, cupboards and boxes
            x, y = around(0.8, max(half))
            if abs(x) > half[0] - 0.3 or abs(y) > half[1] - 0.3:
                continue
            w, d, h, rgb = rng.uniform(0.3, 1.6), rng.uniform(0.3, 1), rng.uniform(0.3, 1.8), draw.colour(rng)
            if rng.random() < 0.4:
                add((x, y, 0.75, 0, 0, 0), draw.box(w, d, 0.04), rgb)
                for sx in (-0.45, 0.45):
                    for sy in (-0.45, 0.45):
                        add((x + sx * w, y + sy * d, 0.37, 0, 0, 0), draw.cylinder(0.02, 0.74), draw.colour(rng))
            else:
                add((x, y, h / 2, 0, 0, rng.uniform(0, 3)), draw.box(w, d, h), rgb)
    elif kind == "parking":
        for _ in range(rng.randint(2, 12)):  # cars
            (x, y), yaw, rgb = around(3.5, 25), rng.choice((0, np.pi / 2)) + rng.uniform(-0.1, 0.1), draw.colour(rng)
            add((x, y, 0.65, 0, 0, yaw), draw.box(4.4, 1.8, 0.7), rgb)
            add((x, y, 1.2, 0, 0, yaw), draw.box(2.4, 1.6, 0.55), (0.1, 0.1, 0.12))
            for sx in (-1.4, 1.4):
                for sy in (-0.85, 0.85):
                    wx, wy = sx * np.cos(yaw) - sy * np.sin(yaw), sx * np.sin(yaw) + sy * np.cos(yaw)
                    add((x + wx, y + wy, 0.32, np.pi / 2, 0, yaw), draw.cylinder(0.32, 0.2), (0.05, 0.05, 0.05))
    if kind != "indoor":
        for _ in range(rng.randint(0, 5)):  # buildings or walls far away
            x, y = around(25, 70)
            w, d, h = rng.uniform(5, 30), rng.uniform(5, 30), rng.uniform(2, 12)
            add((x, y, h / 2, 0, 0, rng.uniform(0, 3)), draw.box(w, d, h), draw.colour(rng))
        for _ in range(rng.randint(0, 3)):  # lamp posts or signs
            x, y = around(8, 30)
            add((x, y, 3, 0, 0, 0), draw.cylinder(rng.uniform(0.04, 0.1), 6), draw.colour(rng))
    half = (TILES - 1) / 2
    for row in range(TILES):
        for column in range(TILES):
            pose = f"{(column - half) * TILE} {(row - half) * TILE} 0.002 0 0 0"
            items.append(
                f"<visual name='floor{row}_{column}'><pose>{pose}</pose><geometry><plane><normal>0 0 1</normal>"
                f"<size>{TILE} {TILE}</size></plane></geometry><material><diffuse>1 1 1 1</diffuse><pbr><metal>"
                f"<albedo_map>FLOOR</albedo_map><metalness>0</metalness><roughness>1</roughness></metal></pbr>"
                f"</material></visual>"
            )
    return items
