# SPDX-License-Identifier: Apache-2.0
"""Labelled airframe images for the airframe segmentation model, rendered in Gazebo (run inside WSL).

Each world holds one procedural multirotor (3-8 arms, blades or spinning discs, legs, skids or no gear, random
colours and sizes), a camera on a random mount under it, and trees, poles, boxes and rocks as look-alikes. Per image
the aircraft moves to a random place, height and attitude, and the camera to a random gimbal pose. A semantic camera
with the same pose and intrinsics gives the airframe pixels (label 50), so no label is drawn by hand.

    python3 scripts/simulation/airframe_dataset.py --out local/airframe-data/train --worlds 60 --images 300 --seed 1

Output: <out>/world-NNNN/NNNNN.jpg (640x480 colour), NNNNN.png (airframe 255, else 0), shape.json, poses.jsonl.
The ArduPilot Iris is never used here: its runs are the unseen-shape test set.
"""

import argparse
import json
import math
import os
import random
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import airframe_ground
import numpy as np

LABEL = 50
WIDTH, HEIGHT = 640, 480
ROOT = Path(__file__).resolve().parents[2]
GROUNDS = sorted((ROOT / "local/simulation/assets").glob("**/*_diff_1k.jpg"))


def colour(rng, dark=False):
    if dark or rng.random() < 0.5:  # most airframes are black, grey or white
        v = rng.uniform(0.02, 0.25) if dark or rng.random() < 0.6 else rng.uniform(0.6, 0.95)
        return (v, v, v)
    return tuple(rng.uniform(0.05, 0.95) for _ in range(3))


def material(rgb, transparency=0.0):
    r, g, b = rgb
    return (
        f"<material><ambient>{r:.3f} {g:.3f} {b:.3f} 1</ambient><diffuse>{r:.3f} {g:.3f} {b:.3f} 1</diffuse>"
        f"<specular>.2 .2 .2 1</specular></material><transparency>{transparency:.2f}</transparency>"
    )


def visual(name, pose, geometry, rgb, transparency=0.0):
    pose = " ".join(f"{v:.4f}" for v in pose)
    look = material(rgb, transparency)
    return f"<visual name='{name}'><pose>{pose}</pose><geometry>{geometry}</geometry>{look}</visual>"


def box(x, y, z):
    return f"<box><size>{x:.4f} {y:.4f} {z:.4f}</size></box>"


def cylinder(radius, length):
    return f"<cylinder><radius>{radius:.4f}</radius><length>{length:.4f}</length></cylinder>"


def drone(rng):
    """Procedural multirotor: visuals in the body frame (x forward, z up) and its bounding radius and gear depth."""
    arms = rng.choice((3, 4, 4, 4, 6, 6, 8))
    arm_length = rng.uniform(0.12, 0.7)
    body = rng.uniform(0.08, 0.35)
    frame, accent = colour(rng), colour(rng)
    parts = []
    if rng.random() < 0.5:
        parts.append(visual("body", (0, 0, 0, 0, 0, 0), box(body, body * rng.uniform(0.6, 1), body * 0.4), frame))
    else:
        parts.append(visual("body", (0, 0, 0, 0, 0, 0), cylinder(body / 2, body * 0.35), frame))
    if rng.random() < 0.4:  # payload or battery under the body
        size = body * rng.uniform(0.4, 0.9)
        parts.append(visual("payload", (0, 0, -body * 0.3, 0, 0, 0), box(size, size * 0.7, size * 0.5), colour(rng)))
    offset = rng.choice((0, math.pi / arms))  # X or + layout
    thick, round_arms = rng.uniform(0.012, 0.035), rng.random() < 0.5
    prop = min(arm_length * rng.uniform(0.6, 1.0), 0.45)
    spinning = rng.random() < 0.35
    blades = rng.choice((2, 2, 3))
    prop_rgb = colour(rng)
    motor = rng.uniform(0.012, 0.04)
    for index in range(arms):
        angle = offset + 2 * math.pi * index / arms
        cx, cy = math.cos(angle), math.sin(angle)
        tip = (arm_length * cx, arm_length * cy)
        if round_arms:  # a cylinder's axis is z: pitch it onto x, then yaw along the arm
            parts.append(
                visual(
                    f"arm{index}",
                    (tip[0] / 2, tip[1] / 2, 0, 0, math.pi / 2, angle),
                    cylinder(thick / 2, arm_length),
                    frame,
                )
            )
        else:
            parts.append(
                visual(f"arm{index}", (tip[0] / 2, tip[1] / 2, 0, 0, 0, angle), box(arm_length, thick, thick), frame)
            )
        parts.append(visual(f"motor{index}", (tip[0], tip[1], thick, 0, 0, 0), cylinder(motor, motor * 1.4), accent))
        height = thick + motor * 1.4
        if spinning:
            parts.append(
                visual(
                    f"disc{index}",
                    (tip[0], tip[1], height, 0, 0, 0),
                    cylinder(prop, 0.003),
                    prop_rgb,
                    rng.uniform(0.5, 0.85),
                )
            )
        else:
            spin = rng.uniform(0, math.pi)
            for blade in range(blades):
                yaw = spin + 2 * math.pi * blade / blades
                parts.append(
                    visual(
                        f"blade{index}_{blade}",
                        (
                            tip[0] + prop / 2 * math.cos(yaw),
                            tip[1] + prop / 2 * math.sin(yaw),
                            height,
                            rng.uniform(-0.2, 0.2),
                            0,
                            yaw,
                        ),
                        box(prop, prop * rng.uniform(0.08, 0.16), 0.004),
                        prop_rgb,
                    )
                )
    gear = rng.choice(("none", "legs", "legs", "legs", "skids"))
    depth = body * 0.3
    leg = rng.uniform(0.08, 0.45)
    leg_rgb = colour(rng, dark=rng.random() < 0.5)  # gear is often bare carbon or black plastic
    radius = rng.uniform(0.004, 0.02)
    if gear == "legs":
        count = rng.choice((3, 4))
        spread = rng.uniform(0.3, 1.0) * max(body, arm_length * 0.6)
        splay = rng.uniform(0, 0.4)
        for index in range(count):
            angle = offset + math.pi / count + 2 * math.pi * index / count
            x, y = spread * math.cos(angle), spread * math.sin(angle)
            # Tilted outwards by splay: roll and pitch about the leg's own radial line.
            parts.append(
                visual(
                    f"leg{index}",
                    (x, y, -leg / 2, -splay * math.sin(angle), splay * math.cos(angle), 0),
                    cylinder(radius, leg),
                    leg_rgb,
                )
            )
        depth = leg
    elif gear == "skids":
        width, length = rng.uniform(0.6, 1.2) * body + 0.1, rng.uniform(1.0, 2.0) * body + 0.1
        for side in (-1, 1):
            for end in (-1, 1):
                parts.append(
                    visual(
                        f"strut{side}{end}",
                        (end * length / 3, side * width / 2, -leg / 2, 0, 0, 0),
                        cylinder(radius, leg),
                        leg_rgb,
                    )
                )
            parts.append(
                visual(
                    f"skid{side}",
                    (0, side * width / 2, -leg, 0, math.pi / 2, 0),
                    cylinder(radius * 1.3, length),
                    leg_rgb,
                )
            )
        depth = leg
    shape = {
        "arms": arms,
        "arm_length_m": round(arm_length, 3),
        "prop_m": round(prop, 3),
        "spinning": spinning,
        "blades": blades,
        "gear": gear,
        "gear_m": round(leg, 3) if gear != "none" else 0,
    }
    return parts, arm_length + prop, depth, shape


def scenery(rng, near=0.0):
    """Look-alikes and background: trunks, poles, boxes and rocks around the area; (x, y, radius) for spacing.
    With near (the aircraft's reach), dense trunks and poles 2-20 m around a clearing where the aircraft hovers:
    thin vertical cylinders from the top of the view to the ground look most like legs."""
    items, keep = [], []
    for index in range(rng.randint(50, 110) if near else rng.randint(20, 70)):
        kind = rng.choice(
            ("trunk", "trunk", "trunk", "pole", "pole", "box", "rock")
            if near
            else ("trunk", "trunk", "pole", "box", "rock")
        )
        x, y = rng.uniform(-40, 40), rng.uniform(-40, 40)
        if near:
            # Clear of the aircraft (up to 1.5 m off the centre) by its reach, the largest radius here (a 3 m box,
            # 2.2 m) and 0.3 m: sample_pose needs that margin.
            distance, bearing = rng.uniform(near + 4.5, 20), rng.uniform(-math.pi, math.pi)
            x, y = distance * math.cos(bearing), distance * math.sin(bearing)
        if kind == "trunk":
            r, h = rng.uniform(0.08, 0.5), rng.uniform(3, 14)
            geometry, z, rgb = cylinder(r, h), h / 2, colour(rng, dark=rng.random() < 0.6)
            if rng.random() < 0.7:  # crown
                crown = rng.uniform(1, 4)
                items.append(
                    visual(
                        f"crown{index}",
                        (x, y, h, 0, 0, 0),
                        f"<sphere><radius>{crown:.3f}</radius></sphere>",
                        (rng.uniform(0.05, 0.3), rng.uniform(0.2, 0.5), rng.uniform(0.05, 0.25)),
                    )
                )
        elif kind == "pole":
            r, h = rng.uniform(0.01, 0.08), rng.uniform(1, 10)
            geometry, z, rgb = cylinder(r, h), h / 2, colour(rng)
        elif kind == "box":
            side = 3 if near else 8
            sx, sy, h = rng.uniform(0.5, side), rng.uniform(0.5, side), rng.uniform(0.5, 8)
            r, geometry, z, rgb = math.hypot(sx, sy) / 2, box(sx, sy, h), h / 2, colour(rng)
        else:
            r = rng.uniform(0.2, 1.5)
            geometry, z, rgb = f"<sphere><radius>{r:.3f}</radius></sphere>", r * 0.4, colour(rng)
        items.append(visual(f"{kind}{index}", (x, y, z, 0, 0, rng.uniform(0, math.pi)), geometry, rgb))
        keep.append((x, y, r))
    return items, keep


def world_sdf(rng, ground, hfov, rate, far=(0.3, 0.3, 0.25), near=False, standing=None):
    """standing: the airframe_ground scene kind for an aircraft that stands on the ground; ground is then its floor."""
    parts, span, depth, shape = drone(rng)
    while standing and shape["gear_m"] < 0.15:  # a camera under the body needs gear to clear the ground
        parts, span, depth, shape = drone(rng)
    if standing:
        items = [
            item.replace("FLOOR", ground) for item in airframe_ground.scene(rng, standing, span, sys.modules[__name__])
        ]
        items.append(ceiling_light(rng) if standing == "indoor" else "")
        keep = []
    else:
        items, keep = scenery(rng, span if near else 0.0)
    textured = (
        ""
        if standing
        else (
            "<visual name='texture'><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>"
            f"<material><diffuse>1 1 1 1</diffuse><pbr><metal><albedo_map>{ground}</albedo_map><metalness>0</metalness>"
            "<roughness>1</roughness></metal></pbr></material></visual>"
        )
    )
    sun = np.array([rng.uniform(-1, 1), rng.uniform(-1, 1), -rng.uniform(0.2, 1)])
    sun /= np.linalg.norm(sun)
    light = rng.uniform(0.5, 1.0)
    ambient = rng.uniform(0.25, 0.7)
    sky = rng.choice(((0.5, 0.65, 0.85), (0.75, 0.78, 0.8), (0.9, 0.9, 0.92), (0.55, 0.6, 0.65)))
    camera = (
        f"<camera><horizontal_fov>{hfov:.4f}</horizontal_fov><image><width>{WIDTH}</width>"
        f"<height>{HEIGHT}</height><format>R8G8B8</format></image><clip><near>0.01</near><far>400</far></clip>"
    )
    sdf = f"""<?xml version="1.0"?><sdf version="1.9"><world name="airframe">
  <physics name="step" type="ignore"><max_step_size>0.005</max_step_size>
    <real_time_factor>0</real_time_factor></physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
    <render_engine>ogre2</render_engine></plugin>
  <scene><ambient>{ambient:.2f} {ambient:.2f} {ambient:.2f} 1</ambient>
    <background>{sky[0]} {sky[1]} {sky[2]} 1</background>
    <shadows>true</shadows></scene>
  <light name="sun" type="directional"><diffuse>{light:.2f} {light:.2f} {light:.2f} 1</diffuse>
    <specular>.2 .2 .2 1</specular><direction>{sun[0]:.3f} {sun[1]:.3f} {sun[2]:.3f}</direction>
    <cast_shadows>true</cast_shadows></light>
  <model name="ground"><static>true</static><link name="plane">{textured}{"".join(items)}
    <visual name="far"><pose>0 0 -0.05 0 0 0</pose><geometry><plane><normal>0 0 1</normal><size>8000 8000</size></plane>
      </geometry>{material(far)}</visual></link></model>
  <model name="drone"><pose>0 0 5 0 0 0</pose><link name="frame"><gravity>false</gravity>{"".join(parts)}</link>
    <plugin filename="gz-sim-label-system" name="gz::sim::systems::Label"><label>{LABEL}</label></plugin></model>
  <model name="rig"><pose>0 0 4.9 0 0 0</pose><link name="camera"><gravity>false</gravity>
    <sensor name="rgb" type="camera"><topic>/ds/rgb</topic><update_rate>{rate}</update_rate><always_on>1</always_on>
      {camera}</camera></sensor>
    <sensor name="seg" type="segmentation"><topic>/ds/seg</topic><update_rate>{rate}</update_rate>
      <always_on>1</always_on>{camera}<segmentation_type>semantic</segmentation_type></camera></sensor>
  </link></model>
</world></sdf>"""
    return sdf, span, depth, keep, shape


def ceiling_light(rng):
    v = rng.uniform(0.4, 0.9)
    return (
        f"<light name='lamp' type='point'><pose>{rng.uniform(-1, 1):.2f} {rng.uniform(-1, 1):.2f} 2.2 0 0 0</pose>"
        f"<diffuse>{v:.2f} {v:.2f} {v:.2f} 1</diffuse><specular>.1 .1 .1 1</specular><cast_shadows>true</cast_shadows>"
        "<attenuation><range>30</range><constant>.5</constant><linear>.05</linear><quadratic>.01</quadratic>"
        "</attenuation></light>"
    )


def quaternion(roll, pitch, yaw):
    """(w, x, y, z) of R = Rz(yaw) Ry(pitch) Rx(roll), the SDF convention."""
    cr, sr, cp, sp, cy, sy = (f(a / 2) for a in (roll, pitch, yaw) for f in (math.cos, math.sin))
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


def multiply(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def rotate(q, v):
    w, x, y, z = q
    p = multiply(multiply(q, (0, *v)), (w, -x, -y, -z))
    return p[1:]


def sample_pose(rng, span, depth, keep, mount, near=False):
    """Aircraft (position, quaternion) clear of every look-alike, and the camera pose from mount and gimbal."""
    while True:
        reach = 1.0 if near else 25
        x, y = rng.uniform(-reach, reach), rng.uniform(-reach, reach)
        if all(math.hypot(x - ox, y - oy) > span + r + 0.3 for ox, oy, r in keep):
            break
    low = depth + span * 0.3 + 0.1
    z = rng.uniform(low, low + 2.5) if rng.random() < 0.35 else rng.uniform(3, 12 if near else 40)
    body = quaternion(
        math.radians(rng.uniform(-15, 15)), math.radians(rng.uniform(-15, 15)), rng.uniform(-math.pi, math.pi)
    )
    # Gimbal: pitch down positive about y in this frame, so -40 up to 90 down.
    gimbal = quaternion(
        math.radians(rng.uniform(-5, 5)),
        # A third of views near level: in flight the gimbal looks ahead, with legs hanging into the frame top.
        math.radians(rng.uniform(-15, 30) if rng.random() < 0.33 else rng.uniform(-40, 90)),
        math.radians(rng.uniform(*mount["yaw_deg"])),
    )
    offset = rotate(body, mount["offset_m"])
    camera = (x + offset[0], y + offset[1], z + offset[2])
    return (x, y, z), body, camera, multiply(body, gimbal)


def standing_pose(rng, depth, mount, heading, pitch, yaw):
    """Aircraft on its gear at the origin, and the camera from the mount, its lens lever arm and the gimbal angles.
    heading and yaw in degrees (counterclockwise), pitch up positive."""
    body = quaternion(mount["lean"][0], mount["lean"][1], math.radians(heading))
    gimbal = quaternion(0, math.radians(-pitch), math.radians(yaw))
    lens = rotate(quaternion(0, 0, math.radians(yaw)), (mount["lever_m"], 0, 0))
    offset = rotate(body, [a + b for a, b in zip(mount["offset_m"], lens)])
    position = (0, 0, depth + 0.01)
    return position, body, tuple(a + b for a, b in zip(position, offset)), multiply(body, gimbal)


def standing_mount(rng, depth):
    """A gimbal under the body: clear of the ground, within reach of the gear."""
    yaw = rng.choice((160, 160, 90, 30))
    return {
        "offset_m": (rng.uniform(-0.05, 0.25), 0, -rng.uniform(0.03, min(0.25, depth - 0.06))),
        "lever_m": rng.uniform(0, 0.04),
        "lean": (math.radians(rng.uniform(-2, 2)), math.radians(rng.uniform(-2, 2))),
        "yaw_deg": (-yaw, yaw),
        "pitch_deg": (-85, rng.choice((20, 30, 45))),
    }


def standing_views(rng, args, mount, hfov):
    """(stage, heading, pitch, yaw) per image. Sweep: the learner's two sweeps, then args.images random test views."""
    views = []
    heading = rng.uniform(-180, 180)
    if args.sweep:
        for stage, turn in (("learn-0", 0), ("learn-1", 90)):
            views += [(stage, heading + turn, *t) for t in sweep_targets(hfov, mount["pitch_deg"], mount["yaw_deg"])]
    for _ in range(args.images):
        at = heading if args.sweep else rng.uniform(-180, 180)
        views.append(("test", at, rng.uniform(*mount["pitch_deg"]), rng.uniform(*mount["yaw_deg"])))
    return views


def sweep_targets(hfov, pitches, yaws):
    """AirframeLearner.SweepTargets (pitch up, yaw) for a lens of hfov radians and this image shape."""
    vertical = 2 * math.atan(math.tan(hfov / 2) * HEIGHT / WIDTH)
    count = math.ceil((pitches[1] - pitches[0]) / min(math.degrees(vertical) / 1.5, 15))
    tilts = [pitches[0] + (pitches[1] - pitches[0]) * index / count for index in range(count + 1)]
    even = 22.5 / math.ceil(22.5 / math.degrees(hfov) * 1.5)
    first = math.ceil((yaws[0] + 5) / even)
    stops = [yaws[0]] + [i * even for i in range(first, math.floor((yaws[1] - 5) / even) + 1)] + [yaws[1]]
    return [(tilt, yaw) for tilt in tilts for yaw in stops]


class Frames:
    """Latest colour and label images by sim time; a pair is one capture."""

    def __init__(self, node):
        from gz.msgs10.image_pb2 import Image

        self.lock, self.rgb, self.seg = threading.Lock(), {}, {}
        node.subscribe(Image, "/ds/rgb", lambda m: self.add(self.rgb, m))
        node.subscribe(Image, "/ds/seg/labels_map", lambda m: self.add(self.seg, m))

    def add(self, store, message):
        # Keep callbacks light (no decode): a busy GIL makes gz-transport drop service replies.
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nsec
        with self.lock:
            store[stamp] = message
            if len(store) > 8:
                del store[min(store)]

    def latest(self):
        with self.lock:
            return max(self.rgb, default=-1)

    def pair_after(self, stamp, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                both = sorted(s for s in self.rgb if s > stamp and s in self.seg)
                if both:
                    return [
                        np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
                        for m in (self.rgb[both[0]], self.seg[both[0]])
                    ]
            time.sleep(0.005)
        raise TimeoutError("No rendered frame pair after the pose change")


def pose_helper():
    """Serve pose changes, one JSON line each on stdin, until stdin closes. This process has no subscriptions: in the
    generator, the request holds the GIL while it waits, and the frame callbacks then stall the transport thread that
    carries the reply (a deadlock after a few hundred poses). One helper per world also avoids the gz CLI start-up."""
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node

    node = Node()
    for line in sys.stdin:
        request = Pose_V()
        for name, position, rotation in json.loads(line):
            pose = request.pose.add()
            pose.name = name
            pose.position.x, pose.position.y, pose.position.z = position
            pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z = rotation
        ok, reply = node.request("/world/airframe/set_pose_vector", request, Pose_V, Boolean, 5000)
        print("ok" if ok and reply.data else "refused", flush=True)


def place(helper, aircraft, body, camera, orientation):
    line = json.dumps([("drone", aircraft, body), ("rig", camera, orientation)]) + "\n"
    # About one call in a thousand loses its reply ("Host unreachable" in WSL); setting a pose again is harmless.
    for _ in range(3):
        helper.stdin.write(line)
        helper.stdin.flush()
        reply = helper.stdout.readline().strip()
        if reply == "ok":
            return
    raise RuntimeError("Gazebo did not accept the pose change: " + (reply or "the pose helper exited"))


def render_world(index, args, rng, out):
    import cv2
    from gz.transport13 import Node

    hfov = math.radians(rng.uniform(60, 120))
    standing = airframe_ground.KINDS[index % len(airframe_ground.KINDS)] if args.ground else None
    if standing:
        ground = Path(tempfile.gettempdir()) / f"airframe-floor-{os.getpid()}-{index}.jpg"
        cv2.imwrite(str(ground), airframe_ground.floor(np.random.default_rng(rng.getrandbits(32)), standing))
    else:
        ground = rng.choice(GROUNDS)
    # Beyond the 200 m textured ground, a plain plane of its mean colour runs to the horizon.
    far = tuple(float(c) / 255 for c in cv2.imread(str(ground)).reshape(-1, 3).mean(0)[::-1])
    sdf, span, depth, keep, shape = world_sdf(rng, ground.as_posix(), hfov, args.rate, far, args.near, standing)
    mount = (
        standing_mount(rng, depth)
        if standing
        else {
            "offset_m": (rng.uniform(-0.05, 0.25), 0, -rng.uniform(0.03, 0.2)),
            "yaw_deg": rng.choice(((-180, 180), (-180, 180), (-90, 90), (-30, 30))),
        }
    )
    folder = out / f"world-{index:04d}"
    folder.mkdir(parents=True, exist_ok=False)
    with tempfile.TemporaryDirectory() as scratch:
        scratch = Path(scratch)
        (scratch / "world.sdf").write_text(sdf)
        # Loopback transport: a WSL network change otherwise breaks replies ("Host unreachable").
        os.environ["GZ_IP"] = "127.0.0.1"
        environment = dict(
            os.environ,
            GALLIUM_DRIVER="d3d12",
            MESA_D3D12_DEFAULT_ADAPTER_NAME="NVIDIA",
            GZ_PARTITION=f"airframe-{os.getpid()}-{index}",
            HOME=str(scratch),
            GZ_LOG_PATH=str(scratch / "logs"),
            XDG_CACHE_HOME=str(scratch / "cache"),
            MESA_SHADER_CACHE_DIR=str(scratch / "mesa"),
        )
        os.environ["GZ_PARTITION"] = environment["GZ_PARTITION"]
        with (scratch / "gz.log").open("w") as log:
            gazebo = subprocess.Popen(
                ["gz", "sim", "-s", "-r", "-v3", str(scratch / "world.sdf")],
                env=environment,
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        # Started after GZ_PARTITION is set, so it inherits the world's partition.
        helper = subprocess.Popen(
            [sys.executable, __file__, "--pose-helper"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True
        )
        try:
            node = Node()
            frames = Frames(node)
            start = time.monotonic()
            while frames.latest() < 0:
                if gazebo.poll() is not None or time.monotonic() - start > 90:
                    raise RuntimeError("Gazebo did not render: " + (scratch / "gz.log").read_text()[-2000:])
                time.sleep(0.1)

            def capture(pose):
                place(helper, *pose)
                # Two frame periods after the reply: the pose is in the scene by then.
                return frames.pair_after(frames.latest() + 2_000_000_000 // args.rate, 30)

            if standing:
                mount = clear_mount(rng, depth, mount, capture)
                views = standing_views(rng, args, mount, hfov)
            (folder / "shape.json").write_text(
                json.dumps(
                    {
                        **shape,
                        "ground": standing or ground.name,
                        "hfov_deg": round(math.degrees(hfov), 1),
                        "mount": mount,
                        "standing": bool(standing),
                    },
                    indent=1,
                )
            )
            with (folder / "poses.jsonl").open("w") as poses:
                for image in range(len(views) if standing else args.images):
                    if standing:
                        pose = standing_pose(rng, depth, mount, *views[image][1:])
                    else:
                        pose = sample_pose(rng, span, depth, keep, mount, args.near)
                    aircraft, body, camera, orientation = pose
                    rgb, seg = capture(pose)
                    mask = np.where(seg[..., 0] == LABEL, 255, 0).astype(np.uint8)
                    cv2.imwrite(
                        str(folder / f"{image:05d}.jpg"),
                        cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR),
                        [cv2.IMWRITE_JPEG_QUALITY, 95],
                    )
                    cv2.imwrite(str(folder / f"{image:05d}.png"), mask)
                    poses.write(
                        json.dumps(
                            {
                                "image": image,
                                "aircraft": aircraft,
                                "body": body,
                                "camera": camera,
                                "orientation": orientation,
                                "airframe_fraction": float((mask > 0).mean()),
                                **({"stage": views[image][0], "gimbal": views[image][2:]} if standing else {}),
                            }
                        )
                        + "\n"
                    )
        except Exception:
            before = frames.latest()
            time.sleep(2)
            print(
                "gazebo running:",
                gazebo.poll() is None,
                "frames advancing:",
                frames.latest() > before,
                before,
                (scratch / "gz.log").read_text()[-3000:],
            )
            raise
        finally:
            helper.stdin.close()
            helper.wait(10)
            gazebo.terminate()
            try:
                gazebo.wait(10)
            except subprocess.TimeoutExpired:
                gazebo.kill()


def clear_mount(rng, depth, mount, capture):
    """The mount, or another: level views ahead must not be mostly airframe, as with a camera inside the body."""
    for _ in range(40):
        if (
            np.mean(
                [
                    (capture(standing_pose(rng, depth, mount, 0, 0, yaw))[1][..., 0] == LABEL).mean()
                    for yaw in (0, mount["yaw_deg"][0] / 2, mount["yaw_deg"][1] / 2)
                ]
            )
            < 0.3
        ):
            return mount
        mount = standing_mount(rng, depth)
    raise RuntimeError("No camera mount with a clear view")


def self_check():
    q = quaternion(0, math.radians(90), 0)  # pitched 90 degrees down: forward becomes down
    assert np.allclose(rotate(q, (1, 0, 0)), (0, 0, -1), atol=1e-9)
    q = multiply(quaternion(0, 0, math.pi / 2), quaternion(0, math.radians(90), 0))
    assert np.allclose(rotate(q, (1, 0, 0)), (0, 0, -1), atol=1e-9)
    rng = random.Random(3)
    for index in range(200):
        sdf, span, depth, keep, shape = world_sdf(rng, "ground.jpg", 1.5, 20, near=index % 2 == 0)
        if index % 2 == 0:
            mount = {"offset_m": (0.1, 0, -0.1), "yaw_deg": (-180, 180)}
            assert all(math.hypot(*sample_pose(rng, span, depth, keep, mount, True)[0][:2]) < 1.5 for _ in range(5))
        assert 0.15 < span < 1.2 and 0 <= depth < 0.5 and shape["arms"] in (3, 4, 6, 8)
        import xml.etree.ElementTree as ET

        ET.fromstring(sdf.split("?>", 1)[1])
    print("self-check passed")


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--out", type=Path)
    parser.add_argument("--worlds", type=int, default=1)
    parser.add_argument("--images", type=int, default=200)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--first", type=int, default=0, help="first world index (to extend a set)")
    parser.add_argument("--rate", type=int, default=20, help="sensor rate (Hz of sim time)")
    parser.add_argument("--near", action="store_true", help="hover among dense trunks and poles (hard negatives)")
    parser.add_argument("--ground", action="store_true", help="stand on the ground: indoors, parking lot, grass")
    parser.add_argument("--sweep", action="store_true", help="with --ground: first the learner's two gimbal sweeps")
    parser.add_argument("--self-check", action="store_true")
    parser.add_argument("--pose-helper", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.pose_helper:
        return pose_helper()
    if args.self_check:
        return self_check()
    if not GROUNDS:
        raise SystemExit("No ground textures: run python3 scripts/simulation/prepare_assets.py first")
    for index in range(args.first, args.first + args.worlds):
        started = time.monotonic()
        render_world(index, args, random.Random(args.seed * 100_003 + index), args.out)
        print(f"world {index}: {args.images} images in {time.monotonic() - started:.0f} s", flush=True)


if __name__ == "__main__":
    main()
