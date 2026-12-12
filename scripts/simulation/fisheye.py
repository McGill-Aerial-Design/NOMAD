# SPDX-License-Identifier: Apache-2.0
"""Optional Kannala-Brandt (OpenCV fisheye) camera model, cube-face remapper and Gazebo transport bridge.

Built-in profile: Walksnail HD Pro kit 1080p 16:9 (1920x1080), Gyroflow CC0 lens profile by Hermes (2023-04-28).
"""

import argparse
import json
import math
import signal
import threading
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

try:
    import cv2
except (ImportError, OSError):
    cv2 = None

WALKSNAIL_PROFILE = {
    "name": "Walksnail_HD Pro kit___1080p_16by9_1920x1080-60.02fps",
    "calib_width": 1920,
    "calib_height": 1080,
    "fx": 935.3939323333592,
    "fy": 934.2672087818634,
    "cx": 955.5143236972532,
    "cy": 513.9245517321203,
    "k": (
        -0.03817311058820049,
        0.02516179054103001,
        -0.036065386971740554,
        0.014329048010418037,
    ),
}

FACE_ORDER = ("front", "left", "right", "top", "bottom")
# 92-degree square cube faces overlap by 1 degree past each 45-degree seam so bilinear filtering never hits borders.
FACE_HFOV_RAD = math.radians(92.0)

# Columns are each face's (+X forward, +Y left, +Z up) axes in the main camera's Gazebo frame.
FACE_ROTATIONS = {
    "front": np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]),
    "left": np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]),
    "right": np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]),
    "top": np.array([[0.0, 0.0, -1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]]),
    "bottom": np.array([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]]),
}


def parse_spec(value):
    """Normalize an opt-in fisheye switch/env value; returns None when disabled."""
    if value is None or isinstance(value, bool):
        return "walksnail" if value is True else None
    text = str(value).strip()
    lower = text.lower()
    if lower in ("", "0", "false", "off", "no", "pinhole"):
        return None
    if lower in ("1", "true", "on", "yes", "walksnail"):
        return "walksnail"
    return text


def _theta_d(theta, k):
    t2 = theta * theta
    return theta * (1.0 + t2 * (k[0] + t2 * (k[1] + t2 * (k[2] + t2 * k[3]))))


def _dtheta_d(theta, k):
    t2 = theta * theta
    return 1.0 + t2 * (3.0 * k[0] + t2 * (5.0 * k[1] + t2 * (7.0 * k[2] + t2 * 9.0 * k[3])))


def _theta_limit(k):
    """Largest ray angle in (0, pi) where theta_d(theta) stays strictly increasing."""
    samples = np.linspace(0.0, math.pi - 1e-4, 4096)
    deriv = _dtheta_d(samples, k)
    bad = np.flatnonzero(deriv <= 1e-4)
    return float(samples[bad[0] - 1]) if len(bad) and bad[0] > 0 else float(samples[-1])


def invert_theta_d(td, k):
    """Invert theta_d = theta(1 + k1 t^2 + k2 t^4 + k3 t^6 + k4 t^8) via Newton-Raphson."""
    td_arr = np.asarray(td, dtype=np.float64)
    limit = _theta_limit(k)
    td_max = float(_theta_d(limit, k))
    theta = np.clip(td_arr, 0.0, limit)
    for _ in range(16):
        residual = _theta_d(theta, k) - td_arr
        slope = np.maximum(_dtheta_d(theta, k), 1e-6)
        theta = np.clip(theta - residual / slope, 0.0, limit)
    valid = np.isfinite(td_arr) & (td_arr >= 0.0) & (td_arr <= td_max) & (np.abs(_theta_d(theta, k) - td_arr) < 1e-7)
    return theta, valid


def _raw_profile(spec):
    if isinstance(spec, dict):
        if "fisheye_params" in spec:
            matrix = spec["fisheye_params"]["camera_matrix"]
            coeffs = spec["fisheye_params"]["distortion_coeffs"]
            dim = spec["calib_dimension"]
            return {
                "name": spec.get("name", "custom"),
                "calib_width": int(dim["w"]),
                "calib_height": int(dim["h"]),
                "fx": float(matrix[0][0]),
                "fy": float(matrix[1][1]),
                "cx": float(matrix[0][2]),
                "cy": float(matrix[1][2]),
                "k": tuple(float(c) for c in coeffs[:4]),
            }
        return {
            "name": spec.get("profile", spec.get("name", "custom")),
            "calib_width": int(spec.get("width", spec["calib_width"])),
            "calib_height": int(spec.get("height", spec["calib_height"])),
            "fx": float(spec["fx"]),
            "fy": float(spec["fy"]),
            "cx": float(spec["cx"]),
            "cy": float(spec["cy"]),
            "k": tuple(float(c) for c in spec["k"]),
        }
    normalized = parse_spec(spec)
    if normalized == "walksnail":
        return dict(WALKSNAIL_PROFILE)
    if normalized is None:
        raise ValueError("Fisheye profile is disabled")
    path = Path(normalized).expanduser().resolve(strict=True)
    return _raw_profile(json.loads(path.read_text(encoding="utf-8")))


def load_lens(spec, width, height=None):
    """Build a width-scaled Kannala-Brandt lens dictionary for stream size (width, height)."""
    raw = _raw_profile(spec)
    calib_w, calib_h = raw["calib_width"], raw["calib_height"]
    if calib_w <= 0 or calib_h <= 0 or width <= 0:
        raise ValueError("Lens dimensions must be positive")
    if height is None:
        height = max(16, int(round(width * calib_h / calib_w / 2.0)) * 2)
    if height <= 0:
        raise ValueError("Lens height must be positive")
    scale = width / calib_w
    fx, fy = raw["fx"] * scale, raw["fy"] * scale
    cx = raw["cx"] * scale
    # Matches cy0 * scale identically when width/height == calib_w/calib_h, and stays centered otherwise.
    cy = (raw["cy"] - calib_h / 2.0) * scale + height / 2.0
    k = tuple(float(c) for c in raw["k"])
    if len(k) != 4 or not all(math.isfinite(v) for v in (fx, fy, cx, cy, *k)) or fx <= 0 or fy <= 0:
        raise ValueError("Invalid Kannala-Brandt lens parameters")
    th_l, ok_l = invert_theta_d(cx / fx, k)
    th_r, ok_r = invert_theta_d((width - cx) / fx, k)
    th_t, ok_t = invert_theta_d(cy / fy, k)
    th_b, ok_b = invert_theta_d((height - cy) / fy, k)
    if not (bool(ok_l) and bool(ok_r) and bool(ok_t) and bool(ok_b)):
        raise ValueError("Lens FOV edges fall outside valid Kannala-Brandt domain")
    return {
        "model": "kannala_brandt",
        "profile": raw["name"],
        "calib_width": calib_w,
        "calib_height": calib_h,
        "width": int(width),
        "height": int(height),
        "fx": float(fx),
        "fy": float(fy),
        "cx": float(cx),
        "cy": float(cy),
        "k": list(k),
        "hfov_radians": float(th_l + th_r),
        "vfov_radians": float(th_t + th_b),
    }


def _scaled_for_size(lens, width, height):
    if width is None or height is None or (lens.get("width") == width and lens.get("height") == height):
        return lens
    return load_lens(lens, width, height)


def project_ray(ray, lens):
    """Project a Gazebo camera-frame ray (+X forward, +Y left, +Z up) to pixel (u, v), or None if invalid."""
    x, y, z = float(ray[0]), float(ray[1]), float(ray[2])
    norm = math.sqrt(x * x + y * y + z * z)
    if norm < 1e-12:
        return None
    x_c, y_c, z_c = -y / norm, -z / norm, x / norm
    r_xy = math.hypot(x_c, y_c)
    theta = math.atan2(r_xy, z_c)
    k = lens["k"]
    if theta > _theta_limit(k):
        return None
    if r_xy < 1e-12:
        return (lens["cx"], lens["cy"])
    scale = _theta_d(theta, k) / r_xy
    return (lens["fx"] * scale * x_c + lens["cx"], lens["fy"] * scale * y_c + lens["cy"])


def unproject_pixels(u, v, lens):
    """Unproject pixel coordinates (u, v) to unit Gazebo camera-frame rays (+X forward, +Y left, +Z up)."""
    u_arr = np.asarray(u, dtype=np.float64)
    v_arr = np.asarray(v, dtype=np.float64)
    xd = (u_arr - lens["cx"]) / lens["fx"]
    yd = (v_arr - lens["cy"]) / lens["fy"]
    rd = np.hypot(xd, yd)
    theta, valid = invert_theta_d(rd, lens["k"])
    safe_rd = np.where(rd > 1e-12, rd, 1.0)
    sin_over_r = np.where(rd > 1e-12, np.sin(theta) / safe_rd, 1.0)
    rays = np.stack((np.cos(theta), -xd * sin_over_r, -yd * sin_over_r), axis=-1)
    return rays, valid


def pixel_ray(u, v, lens, width=None, height=None):
    """Unproject one pixel coordinate (u, v) to a unit Gazebo camera-frame ray tuple, or None if invalid."""
    active = _scaled_for_size(lens, width, height)
    rays, valid = unproject_pixels(u, v, active)
    if not bool(valid):
        return None
    return (float(rays[0]), float(rays[1]), float(rays[2]))


def rectify_labels(labels, lens, hfov_radians):
    """Labels of the pinhole view that NOMAD rectifies a fisheye stream to (same size, hfov_radians, centre in the
    middle), by nearest neighbour, and the mask of its pixels inside the fisheye image."""
    height, width = labels.shape
    active = _scaled_for_size(lens, width, height)
    focal = width / (2.0 * math.tan(hfov_radians / 2.0))
    u, v = np.meshgrid(np.arange(width, dtype=np.float64) + 0.5, np.arange(height, dtype=np.float64) + 0.5)
    right, down = (u - width / 2.0) / focal, (v - height / 2.0) / focal
    r = np.hypot(right, down)
    safe = np.where(r > 1e-12, r, 1.0)
    scale = np.where(r > 1e-12, _theta_d(np.arctan(r), active["k"]) / safe, 1.0)
    col = np.floor(active["fx"] * scale * right + active["cx"]).astype(np.int64)
    row = np.floor(active["fy"] * scale * down + active["cy"]).astype(np.int64)
    inside = (col >= 0) & (row >= 0) & (col < width) & (row < height)
    out = np.zeros_like(labels)
    out[inside] = labels[row[inside], col[inside]]
    return out, inside


def rpy_to_matrix(roll, pitch, yaw):
    """SDF rotation matrix R = Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def matrix_to_rpy(matrix):
    """Extract SDF (roll, pitch, yaw) such that rpy_to_matrix(*rpy) == matrix."""
    sin_p = max(-1.0, min(1.0, -float(matrix[2, 0])))
    pitch = math.asin(sin_p)
    if abs(sin_p) < 1.0 - 1e-12:
        roll = math.atan2(float(matrix[2, 1]), float(matrix[2, 2]))
        yaw = math.atan2(float(matrix[1, 0]), float(matrix[0, 0]))
    else:
        roll = 0.0
        yaw = math.atan2(-float(matrix[0, 1]), float(matrix[1, 1]))
    return (roll, pitch, yaw)


def compose_sdf_pose(base_pose_text, face_name):
    """Compose a base SDF pose 'x y z roll pitch yaw' with a cube-face rotation."""
    values = [float(part) for part in (base_pose_text or "0 0 0 0 0 0").split()]
    if len(values) != 6:
        raise ValueError("SDF pose must have 6 values")
    x, y, z, roll, pitch, yaw = values
    total = rpy_to_matrix(roll, pitch, yaw) @ FACE_ROTATIONS[face_name]
    r_out, p_out, y_out = matrix_to_rpy(total)
    return f"{x:.12g} {y:.12g} {z:.12g} {r_out:.12g} {p_out:.12g} {y_out:.12g}"


def source_face_size(width):
    """Square resolution for each rendered cube face: 1:1 center density at 640p, capped at 1024 for 1080p."""
    return min(max(int(width), 640), 1024)


def _remap_numpy(image, map_x, map_y, mask, nearest):
    h, w = image.shape[:2]
    ys, xs = np.nonzero(mask)
    if len(xs) == 0:
        return np.zeros((*mask.shape, *image.shape[2:]), dtype=image.dtype)
    fx, fy = map_x[ys, xs], map_y[ys, xs]
    in_bounds = (fx >= 0.0) & (fx <= w - 1) & (fy >= 0.0) & (fy <= h - 1)
    ys, xs, fx, fy = ys[in_bounds], xs[in_bounds], fx[in_bounds], fy[in_bounds]
    out = np.zeros((*mask.shape, *image.shape[2:]), dtype=image.dtype)
    if nearest:
        ix = np.clip(np.rint(fx).astype(np.int32), 0, w - 1)
        iy = np.clip(np.rint(fy).astype(np.int32), 0, h - 1)
        out[ys, xs] = image[iy, ix]
        return out
    x0 = np.floor(fx).astype(np.int32)
    y0 = np.floor(fy).astype(np.int32)
    x1 = np.minimum(x0 + 1, w - 1)
    y1 = np.minimum(y0 + 1, h - 1)
    wx = (fx - x0)[..., None] if image.ndim == 3 else (fx - x0)
    wy = (fy - y0)[..., None] if image.ndim == 3 else (fy - y0)
    top = image[y0, x0] * (1.0 - wx) + image[y0, x1] * wx
    bot = image[y1, x0] * (1.0 - wx) + image[y1, x1] * wx
    out[ys, xs] = np.clip(np.rint(top * (1.0 - wy) + bot * wy), 0, 255).astype(image.dtype)
    return out


class FisheyeRemapper:
    """Precomputed cube-face pinhole to exact Kannala-Brandt fisheye remapper."""

    def __init__(self, lens, source_size, source_hfov_radians=FACE_HFOV_RAD, faces=None):
        self.lens = lens
        self.width = int(lens["width"])
        self.height = int(lens["height"])
        self.source_size = int(source_size)
        self.source_hfov_radians = float(source_hfov_radians)
        candidates = tuple(FACE_ORDER if faces is None else faces)
        half_tan = math.tan(self.source_hfov_radians / 2.0)
        f_face = (self.source_size / 2.0) / half_tan
        u, v = np.meshgrid(
            np.arange(self.width, dtype=np.float64) + 0.5, np.arange(self.height, dtype=np.float64) + 0.5
        )
        rays, valid = unproject_pixels(u, v, lens)

        best_score = np.full((self.height, self.width), -1.0, dtype=np.float64)
        best_face = np.full((self.height, self.width), -1, dtype=np.int32)
        face_coords = {}
        for index, name in enumerate(candidates):
            local = rays @ FACE_ROTATIONS[name]
            lx, ly, lz = local[..., 0], local[..., 1], local[..., 2]
            safe_lx = np.where(lx > 1e-9, lx, 1.0)
            col = self.source_size / 2.0 - 0.5 - f_face * (ly / safe_lx)
            row = self.source_size / 2.0 - 0.5 - f_face * (lz / safe_lx)
            inside = (
                valid
                & (lx > 1e-9)
                & (col >= 0.0)
                & (col <= self.source_size - 1.0)
                & (row >= 0.0)
                & (row <= self.source_size - 1.0)
            )
            better = inside & (lx > best_score)
            best_score = np.where(better, lx, best_score)
            best_face = np.where(better, index, best_face)
            face_coords[name] = (col, row)

        self.faces = []
        self.masks = {}
        self.maps = {}
        for index, name in enumerate(candidates):
            mask = best_face == index
            if not np.any(mask):
                continue
            self.faces.append(name)
            self.masks[name] = mask
            col, row = face_coords[name]
            map_x = np.where(mask, col, -1.0).astype(np.float32)
            map_y = np.where(mask, row, -1.0).astype(np.float32)
            self.maps[name] = (map_x, map_y)
        self.faces = tuple(self.faces)
        self.covered = best_face >= 0

    def warp_rgb(self, face_images):
        """Warp RGB face images (H, W, 3) uint8 via bilinear interpolation; out-of-view stays black (0)."""
        out = np.zeros((self.height, self.width, 3), dtype=np.uint8)
        for name in self.faces:
            image = face_images[name]
            if image.shape != (self.source_size, self.source_size, 3) or image.dtype != np.uint8:
                raise ValueError(f"Unexpected RGB face shape/dtype for {name}: {image.shape} {image.dtype}")
            map_x, map_y = self.maps[name]
            mask = self.masks[name]
            if cv2 is not None:
                warped = cv2.remap(
                    image, map_x, map_y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=(0, 0, 0)
                )
            else:
                warped = _remap_numpy(image, map_x, map_y, mask, nearest=False)
            out[mask] = warped[mask]
        return out

    def warp_mask(self, face_masks):
        """Warp semantic label face images (H, W) uint8 via nearest-neighbour; out-of-view stays 0."""
        out = np.zeros((self.height, self.width), dtype=np.uint8)
        for name in self.faces:
            image = face_masks[name]
            if image.ndim == 3:
                image = image[..., 0]
            if image.shape != (self.source_size, self.source_size) or image.dtype != np.uint8:
                raise ValueError(f"Unexpected mask face shape/dtype for {name}: {image.shape} {image.dtype}")
            map_x, map_y = self.maps[name]
            mask = self.masks[name]
            if cv2 is not None:
                warped = cv2.remap(
                    image, map_x, map_y, cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT, borderValue=0
                )
            else:
                warped = _remap_numpy(image, map_x, map_y, mask, nearest=True)
            out[mask] = warped[mask]
        return out


def configure_camera_sdf(camera_root, spec):
    """Add active cube-face RGB (and optional semantic) sensors to gimbal_small_3d SDF; return lens manifest."""
    pitch_link = camera_root.find(".//link[@name='pitch_link']")
    sensor = camera_root.find(".//sensor[@name='camera']")
    if pitch_link is None or sensor is None:
        raise ValueError("Gimbal camera SDF missing pitch_link or camera sensor")
    width = int(sensor.findtext("camera/image/width"))
    lens = load_lens(spec, width)
    height = lens["height"]
    face_size = source_face_size(width)
    remapper = FisheyeRemapper(lens, face_size, FACE_HFOV_RAD)
    if not np.all(remapper.covered):
        raise ValueError("Active cube faces did not cover the configured fisheye lens")

    # Keep <sensor name="camera"> for NomadTestSystem's pose/intrinsics and GstCameraPlugin, without rendering it.
    sensor.find("camera/image/width").text = str(width)
    sensor.find("camera/image/height").text = str(height)
    sensor.find("camera/horizontal_fov").text = str(lens["hfov_radians"])
    topic = sensor.find("topic")
    if topic is None:
        topic = ET.SubElement(sensor, "topic")
    topic.text = "/nomad/fisheye/unused"
    always_on = sensor.find("always_on")
    if always_on is None:
        always_on = ET.SubElement(sensor, "always_on")
    always_on.text = "0"

    semantic_sensor = pitch_link.find("sensor[@name='oracle_semantic']")
    has_semantic = semantic_sensor is not None
    if has_semantic:
        pitch_link.remove(semantic_sensor)

    base_pose = sensor.findtext("pose", "0 0 0 0 0 0")
    update_rate = sensor.findtext("update_rate", "10")
    clip_near = sensor.findtext("camera/clip/near", "0.05")
    clip_far = sensor.findtext("camera/clip/far", "100")

    for face in remapper.faces:
        face_pose = compose_sdf_pose(base_pose, face)
        rgb = ET.SubElement(pitch_link, "sensor", name=f"fisheye_rgb_{face}", type="camera")
        ET.SubElement(rgb, "pose").text = face_pose
        ET.SubElement(rgb, "always_on").text = "1"
        ET.SubElement(rgb, "update_rate").text = update_rate
        ET.SubElement(rgb, "topic").text = f"/nomad/fisheye/rgb/{face}"
        cam = ET.SubElement(rgb, "camera")
        ET.SubElement(cam, "horizontal_fov").text = str(FACE_HFOV_RAD)
        img = ET.SubElement(cam, "image")
        ET.SubElement(img, "width").text = str(face_size)
        ET.SubElement(img, "height").text = str(face_size)
        ET.SubElement(img, "format").text = "R8G8B8"
        clip = ET.SubElement(cam, "clip")
        ET.SubElement(clip, "near").text = clip_near
        ET.SubElement(clip, "far").text = clip_far
        if has_semantic:
            seg = ET.fromstring(ET.tostring(rgb))
            seg.set("name", f"fisheye_seg_{face}")
            seg.set("type", "segmentation")
            seg.find("topic").text = f"/nomad/fisheye/seg/{face}"
            ET.SubElement(seg.find("camera"), "segmentation_type").text = "semantic"
            pitch_link.append(seg)

    return {
        **lens,
        "source_faces": list(remapper.faces),
        "source_size": face_size,
        "source_hfov_radians": FACE_HFOV_RAD,
    }


def _stamp_ns(message):
    return int(message.header.stamp.sec) * 1_000_000_000 + int(message.header.stamp.nsec)


def _decode_rgb(message):
    return np.frombuffer(message.data, dtype=np.uint8).reshape(message.height, message.width, 3)


def run_bridge(run_dir):
    """Subscribe to cube-face Gazebo camera topics, warp to Kannala-Brandt fisheye, and publish on /nomad/*."""
    from gz.msgs10 import image_pb2
    from gz.transport13 import Node

    Image = image_pb2.Image
    rgb_int8 = getattr(image_pb2, "RGB_INT8", 3)

    run_dir = Path(run_dir).resolve(strict=True)
    manifest = json.loads((run_dir / "world-manifest.json").read_text(encoding="utf-8"))
    lens = manifest["camera"]["lens"]
    faces = tuple(lens["source_faces"])
    remapper = FisheyeRemapper(lens, lens["source_size"], lens["source_hfov_radians"], faces=faces)
    has_semantic = bool(manifest.get("airframe") or manifest.get("object_motion"))
    reference_face = "front" if "front" in faces else faces[0]

    lock = threading.Lock()
    changed = threading.Condition(lock)
    stopping = False
    rgb_pending, seg_pending = {}, {}
    ready_rgb, ready_seg = [], []

    def stop(_signum, _frame):
        nonlocal stopping
        with lock:
            stopping = True
            changed.notify_all()

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)

    def on_message(store, ready, face, message):
        stamp = _stamp_ns(message)
        with lock:
            bucket = store.setdefault(stamp, {})
            bucket[face] = message
            if len(bucket) == len(faces):
                ready.append((stamp, store.pop(stamp)))
                for stale in [ts for ts in store if ts <= stamp]:
                    del store[stale]
                if len(ready) > 4:
                    del ready[:-4]
                changed.notify()
            elif len(store) > 8:
                del store[min(store)]

    node = Node()
    rgb_pub = node.advertise("/nomad/rgb", Image)
    seg_pub = node.advertise("/nomad/oracle/semantic/labels_map", Image) if has_semantic else None

    for face in faces:
        node.subscribe(Image, f"/nomad/fisheye/rgb/{face}", lambda m, f=face: on_message(rgb_pending, ready_rgb, f, m))
        if has_semantic:
            node.subscribe(
                Image,
                f"/nomad/fisheye/seg/{face}/labels_map",
                lambda m, f=face: on_message(seg_pending, ready_seg, f, m),
            )

    def publish_image(pub, ref_msg, data_bytes):
        out = Image()
        out.header.CopyFrom(ref_msg.header)
        out.width = remapper.width
        out.height = remapper.height
        out.step = remapper.width * 3
        out.pixel_format_type = rgb_int8
        out.data = data_bytes
        pub.publish(out)

    while True:
        with lock:
            if not ready_rgb and not ready_seg and not stopping:
                changed.wait(timeout=0.1)
            if stopping:
                break
            rgb_batch = ready_rgb.pop(0) if ready_rgb else None
            seg_batch = ready_seg.pop(0) if ready_seg else None
        if rgb_batch is not None:
            _, msgs = rgb_batch
            warped = remapper.warp_rgb({face: _decode_rgb(msgs[face]) for face in faces})
            publish_image(rgb_pub, msgs[reference_face], warped.tobytes())
        if seg_batch is not None:
            _, msgs = seg_batch
            warped_mask = remapper.warp_mask({face: _decode_rgb(msgs[face])[..., 0] for face in faces})
            warped_rgb = np.repeat(warped_mask[..., None], 3, axis=2)
            publish_image(seg_pub, msgs[reference_face], warped_rgb.tobytes())


def _render_synthetic_faces(points, faces, size, hfov):
    """Render synthetic cube-face RGB dots and semantic label discs at known 3D rays."""
    half_tan = math.tan(hfov / 2.0)
    f_face = (size / 2.0) / half_tan
    rgb = {name: np.zeros((size, size, 3), dtype=np.uint8) for name in faces}
    seg = {name: np.zeros((size, size), dtype=np.uint8) for name in faces}
    yy, xx = np.ogrid[:size, :size]
    for ray, label_id in points:
        vec = np.asarray(ray, dtype=np.float64)
        vec /= np.linalg.norm(vec)
        for name in faces:
            lx, ly, lz = FACE_ROTATIONS[name].T @ vec
            if lx <= 1e-9:
                continue
            col = size / 2.0 - 0.5 - f_face * (ly / lx)
            row = size / 2.0 - 0.5 - f_face * (lz / lx)
            if not (0.0 <= col <= size - 1.0 and 0.0 <= row <= size - 1.0):
                continue
            d2 = (xx - col) ** 2 + (yy - row) ** 2
            # Tight 3-px Gaussian dot for sub-pixel RGB centroid, 5-px solid disc for semantic label.
            spot = np.clip(np.rint(255.0 * np.exp(-d2 / (2.0 * 1.2**2))), 0, 255).astype(np.uint8)
            rgb[name][..., 0] = np.maximum(rgb[name][..., 0], spot)
            rgb[name][..., 1] = np.maximum(rgb[name][..., 1], spot)
            rgb[name][..., 2] = np.maximum(rgb[name][..., 2], spot)
            seg[name][d2 <= 3.5**2] = label_id
    return rgb, seg


def self_check():
    """Verify Kannala-Brandt projection/unprojection, sub-0.5px warp accuracy, black borders and pinhole invariance."""
    lens_hd = load_lens("walksnail", 1920, 1080)
    assert 122.0 < math.degrees(lens_hd["hfov_radians"]) < 123.5, lens_hd["hfov_radians"]
    assert 66.5 < math.degrees(lens_hd["vfov_radians"]) < 67.5, lens_hd["vfov_radians"]

    lens = load_lens("walksnail", 640)
    assert (lens["width"], lens["height"]) == (640, 360), lens
    assert abs(lens["hfov_radians"] - lens_hd["hfov_radians"]) < 1e-12
    assert abs(lens["vfov_radians"] - lens_hd["vfov_radians"]) < 1e-12

    # 1. Exact forward/inverse projection round-trip across the FOV (center, horizontal, vertical, diagonal).
    test_rays = [
        ((1.0, 0.0, 0.0), 51),
        ((math.cos(math.radians(25)), -math.sin(math.radians(25)), 0.0), 52),
        ((math.cos(math.radians(45)), math.sin(math.radians(45)), 0.0), 53),
        ((math.cos(math.radians(55)), -math.sin(math.radians(55)), 0.0), 54),
        ((math.cos(math.radians(55)), math.sin(math.radians(55)), 0.0), 55),
        ((math.cos(math.radians(22)), 0.0, math.sin(math.radians(22))), 56),
        ((math.cos(math.radians(25)), 0.0, -math.sin(math.radians(25))), 57),
        ((0.6, -0.7, 0.25), 58),
        ((0.6, 0.7, -0.25), 59),
    ]
    for ray, _ in test_rays:
        uv = project_ray(ray, lens)
        assert uv is not None, ray
        back = pixel_ray(uv[0], uv[1], lens)
        unit = np.asarray(ray, dtype=np.float64) / np.linalg.norm(ray)
        assert back is not None and np.linalg.norm(np.asarray(back) - unit) < 1e-9, (ray, uv, back)

    # 2. Warp synthetic cube-face renders and assert every known ray lands within 0.5 px and preserves exact labels.
    remapper = FisheyeRemapper(lens, source_face_size(lens["width"]), FACE_HFOV_RAD)
    assert remapper.faces == ("front", "left", "right"), remapper.faces
    assert bool(np.all(remapper.covered))
    rgb_faces, seg_faces = _render_synthetic_faces(test_rays, remapper.faces, remapper.source_size, FACE_HFOV_RAD)
    warped_rgb = remapper.warp_rgb(rgb_faces)
    warped_seg = remapper.warp_mask(seg_faces)
    allowed_labels = {0, *(label_id for _, label_id in test_rays)}
    assert set(np.unique(warped_seg)).issubset(allowed_labels), np.unique(warped_seg)

    for ray, label_id in test_rays:
        u_exp, v_exp = project_ray(ray, lens)
        col_exp, row_exp = u_exp - 0.5, v_exp - 0.5
        c0, c1 = max(0, int(col_exp) - 6), min(lens["width"], int(col_exp) + 7)
        r0, r1 = max(0, int(row_exp) - 6), min(lens["height"], int(row_exp) + 7)
        patch = warped_rgb[r0:r1, c0:c1, 0].astype(np.float64)
        total = float(patch.sum())
        assert total > 0, (ray, u_exp, v_exp)
        yy, xx = np.mgrid[r0:r1, c0:c1]
        col_obs = float((patch * xx).sum() / total)
        row_obs = float((patch * yy).sum() / total)
        error_px = math.hypot(col_obs - col_exp, row_obs - row_exp)
        assert error_px < 0.5, f"Warp pixel error {error_px:.3f} px >= 0.5 px for ray {ray}"
        assert int(warped_seg[int(round(row_exp)), int(round(col_exp))]) == label_id, (ray, label_id)

    # 2b. NOMAD's rectified view: each pinhole pixel reads the fisheye pixel where project_ray puts its ray.
    index = np.arange(lens["width"] * lens["height"], dtype=np.int64).reshape(lens["height"], lens["width"])
    rectified, inside = rectify_labels(index, lens, math.radians(100))
    focal = lens["width"] / (2 * math.tan(math.radians(50)))
    for col, row in ((320, 180), (10, 20), (630, 350), (100, 300)):
        ray = (1.0, -(col + 0.5 - lens["width"] / 2) / focal, -(row + 0.5 - lens["height"] / 2) / focal)
        u_exp, v_exp = project_ray(ray, lens)
        assert inside[row, col] and rectified[row, col] == int(v_exp) * lens["width"] + int(u_exp), (col, row)

    # 3. Pixels outside the rendered view must stay strictly black (0), never stretched.
    front_only = FisheyeRemapper(lens, 640, math.radians(90.0), faces=("front",))
    assert not bool(np.all(front_only.covered))
    white = {"front": np.full((640, 640, 3), 255, dtype=np.uint8)}
    solid_label = {"front": np.full((640, 640), 51, dtype=np.uint8)}
    partial_rgb = front_only.warp_rgb(white)
    partial_seg = front_only.warp_mask(solid_label)
    assert np.all(partial_rgb[~front_only.covered] == 0), "Uncovered RGB pixels were not black"
    assert np.all(partial_seg[~front_only.covered] == 0), "Uncovered mask pixels were not zero"
    assert np.all(partial_rgb[front_only.covered] == 255)
    assert np.all(partial_seg[front_only.covered] == 51)

    # 4. SDF pose composition (including gimbal_small_3d's -1.57 -1.57 0 base pose).
    for base in ("0 0 0 0 0 0", "0.01 -0.02 0.03 -1.570796326795 -1.570796326795 0", "0 0 0 0.3 -0.4 1.1"):
        bx, by, bz, br, bp, byaw = map(float, base.split())
        r_base = rpy_to_matrix(br, bp, byaw)
        for face in FACE_ORDER:
            composed = list(map(float, compose_sdf_pose(base, face).split()))
            assert composed[:3] == [bx, by, bz]
            assert np.allclose(rpy_to_matrix(*composed[3:]), r_base @ FACE_ROTATIONS[face], atol=1e-10)

    # 5. Pinhole geometry remains unchanged when lens is None.
    from analyze_rendered import rotate

    q = (math.cos(0.2), 0.0, math.sin(0.2), 0.0)
    w, h, hfov, cols, rows = 640, 480, math.pi / 2, 16, 12
    focal = w / (2 * math.tan(hfov / 2))
    expected_pinhole = [
        rotate(q, (1, -((i % cols + 0.5) * w / cols - w / 2) / focal, -((i // cols + 0.5) * h / rows - h / 2) / focal))
        for i in range(cols * rows)
    ]
    from score_obstacles import cell_rays as obstacle_cell_rays

    actual_pinhole = obstacle_cell_rays(q, w, h, hfov, cols, rows)
    assert all(math.dist(a, b) < 1e-12 for a, b in zip(actual_pinhole, expected_pinhole))
    print("fisheye self-check passed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--bridge", type=Path, help="Run the Gazebo transport fisheye warp bridge for an owned run")
    parser.add_argument("--self-check", action="store_true")
    args = parser.parse_args()
    if args.bridge:
        run_bridge(args.bridge)
    else:
        self_check()
