# SPDX-License-Identifier: Apache-2.0
"""Small wildlife scene: seeded trees and boulders as obstacles, and deer that wander at walking pace.
The forest scene is the dense trunk corridor that follow_avoidance_sitl.py flies with true sectors.

Gazebo Harmonic animates only skinned actors, so the session moves the deer models itself through the
world's set_pose_vector service. The herd is plain seeded Python, so tests check it without Gazebo.
"""

import math
import random
import xml.etree.ElementTree as ET

AREA_RADIUS_M = 60
EDGE_TURN_M = 5  # a deer turns back this far inside the edge
SPAWN_CLEAR_M = 15
TREES, BOULDERS, DEER = 12, 10, 6
WALK_SPEED_M_S = (1.1, 1.6)
TURN_RATE_RAD_S = math.radians(45)
OBSTACLE_CLEARANCE_M = 3
DEER_Z_M = 0.015
FOREST_TRUNK_HEIGHT_M = (14, 18)  # canopies start above 11.5 m: fly the corridor at 10 m or lower


def _place(rng, count, radius_range, placed, area=AREA_RADIUS_M):
    """Seeded positions inside the area, clear of the spawn point and of each other."""
    result = []
    while len(result) < count:
        radius = rng.uniform(*radius_range)
        distance, angle = rng.uniform(SPAWN_CLEAR_M, area), rng.uniform(-math.pi, math.pi)
        x, y = distance * math.cos(angle), distance * math.sin(angle)
        if all(math.hypot(x - ox, y - oy) > radius + other + 6 for ox, oy, other in placed + result):
            result.append((x, y, radius))
    return result


def _material(visual, rgb):
    material = ET.SubElement(visual, "material")
    for key in ("ambient", "diffuse"):
        ET.SubElement(material, key).text = f"{rgb} 1"


def _static(world, name, pose):
    model = ET.SubElement(world, "model", name=name)
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = pose
    return ET.SubElement(model, "link", name="body")


def _shape(link, name, pose, geometry, rgb):
    for kind in ("collision", "visual"):
        element = ET.SubElement(link, kind, name=f"{name}_{kind}")
        ET.SubElement(element, "pose").text = pose
        shape = ET.SubElement(ET.SubElement(element, "geometry"), geometry[0])
        for key, value in geometry[1].items():
            ET.SubElement(shape, key).text = value
        if kind == "visual":
            _material(element, rgb)


def add(world, seed, deer_uri, deer_scale):
    """Add obstacles and deer to the world; return the JSON plan the session uses to move the deer."""
    rng = random.Random(seed)
    trees = _place(rng, TREES, (2.0, 3.5), [])
    boulders = _place(rng, BOULDERS, (0.8, 2.0), trees)
    for index, (x, y, canopy) in enumerate(trees):
        height = rng.uniform(4, 7)
        link = _static(world, f"tree_{index:02d}", f"{x:.3f} {y:.3f} 0 0 0 0")
        trunk = {"radius": f"{canopy / 8:.3f}", "length": f"{height:.3f}"}
        _shape(link, "trunk", f"0 0 {height / 2:.3f} 0 0 0", ("cylinder", trunk), "0.35 0.24 0.14")
        _shape(link, "canopy", f"0 0 {height:.3f} 0 0 0", ("sphere", {"radius": f"{canopy:.3f}"}), "0.16 0.38 0.14")
    for index, (x, y, radius) in enumerate(boulders):
        size = f"{radius:.3f} {radius * rng.uniform(0.6, 0.9):.3f} {radius * rng.uniform(0.4, 0.7):.3f}"
        link = _static(world, f"boulder_{index:02d}", f"{x:.3f} {y:.3f} 0 0 0 {rng.uniform(0, math.pi):.3f}")
        _shape(link, "rock", "0 0 0 0 0 0", ("ellipsoid", {"radii": size}), "0.45 0.44 0.42")
    obstacles = [[x, y, canopy / 8] for x, y, canopy in trees] + [[x, y, radius] for x, y, radius in boulders]
    deer = []
    for index, (x, y, _) in enumerate(_place(rng, DEER, (1, 1), trees + boulders, AREA_RADIUS_M - EDGE_TURN_M)):
        name, heading = f"deer_{index:02d}", rng.uniform(-math.pi, math.pi)
        model = ET.SubElement(world, "model", name=name)
        ET.SubElement(model, "pose").text = f"{x:.3f} {y:.3f} {DEER_Z_M} 0 0 {heading:.4f}"
        link = ET.SubElement(model, "link", name="body")
        # Moved by pose commands only: no gravity and no collision, so physics never fights the walk.
        ET.SubElement(link, "gravity").text = "false"
        visual = ET.SubElement(link, "visual", name="deer")
        ET.SubElement(visual, "pose").text = f"0 0 0 {math.pi / 2} 0 0"
        mesh = ET.SubElement(ET.SubElement(visual, "geometry"), "mesh")
        ET.SubElement(mesh, "uri").text = deer_uri
        ET.SubElement(mesh, "scale").text = f"{deer_scale} {deer_scale} {deer_scale}"
        deer.append({"name": name, "x": x, "y": y, "heading": heading})
    return {"seed": seed, "area_radius_m": AREA_RADIUS_M, "obstacles": obstacles, "deer": deer}


def forest(seed):
    """Seeded trunks (north, east, radius) at least 3 m apart in a 30 m wide corridor from 12 to 68 m north."""
    rng, trees = random.Random(seed), [(40.0, 0.0, 0.5)]  # one trunk always blocks the straight line
    for _ in range(4000):  # bounded: a full corridor stops placing, it never hangs
        north, east, radius = rng.uniform(12, 68), rng.uniform(-15, 15), rng.uniform(0.2, 0.5)
        if all(math.hypot(north - n, east - e) > radius + r + 3 for n, e, r in trees):
            trees.append((north, east, radius))
    return trees


def add_forest(world, seed):
    """Add the forest corridor as trunks with canopies; return a plan without deer (score_map reads its obstacles)."""
    rng = random.Random(seed + 1)  # heights and canopies only: the layout stays the SITL corridor for this seed
    trees = forest(seed)
    for index, (north, east, radius) in enumerate(trees):
        height, canopy = rng.uniform(*FOREST_TRUNK_HEIGHT_M), rng.uniform(1.5, 2.5)
        link = _static(world, f"tree_{index:03d}", f"{east:.3f} {north:.3f} 0 0 0 0")
        trunk = {"radius": f"{radius:.3f}", "length": f"{height:.3f}"}
        _shape(link, "trunk", f"0 0 {height / 2:.3f} 0 0 0", ("cylinder", trunk), "0.35 0.24 0.14")
        _shape(link, "canopy", f"0 0 {height:.3f} 0 0 0", ("sphere", {"radius": f"{canopy:.3f}"}), "0.16 0.38 0.14")
    return {"seed": seed, "obstacles": [[east, north, radius] for north, east, radius in trees], "deer": []}


class Herd:
    """Each deer walks for 4-12 s at 1.1-1.6 m/s, sometimes pauses, and turns away from the edge and obstacles."""

    def __init__(self, plan):
        self._rng = random.Random(plan["seed"] + 1)
        self._radius, self._obstacles = plan["area_radius_m"], plan["obstacles"]
        self.deer = [dict(d, speed=0.0, goal=d["heading"], target_speed=0.0, timer=0.0) for d in plan["deer"]]

    def step(self, seconds):
        seconds = max(0.0, min(0.2, seconds))
        for deer in self.deer:
            deer["timer"] -= seconds
            if deer["timer"] <= 0:
                if deer["target_speed"] > 0 and self._rng.random() < 0.35:
                    deer["target_speed"], deer["timer"] = 0.0, self._rng.uniform(2, 6)
                else:
                    deer["goal"] = deer["heading"] + self._rng.uniform(-math.pi / 2, math.pi / 2)
                    deer["target_speed"], deer["timer"] = self._rng.uniform(*WALK_SPEED_M_S), self._rng.uniform(4, 12)
            goal = deer["goal"]
            outward = math.atan2(deer["y"], deer["x"])
            near_edge = math.hypot(deer["x"], deer["y"]) > self._radius - EDGE_TURN_M
            if near_edge:
                goal = outward + math.pi
            for ox, oy, radius in self._obstacles:
                if math.hypot(deer["x"] - ox, deer["y"] - oy) < radius + OBSTACLE_CLEARANCE_M + 2:
                    goal = math.atan2(deer["y"] - oy, deer["x"] - ox)
                    if near_edge and math.cos(goal - outward) > 0:
                        # The way from the obstacle leaves the area: walk around it along the edge.
                        goal = outward + math.copysign(math.pi / 2, math.sin(goal - outward))
            error = math.atan2(math.sin(goal - deer["heading"]), math.cos(goal - deer["heading"]))
            turn = TURN_RATE_RAD_S * seconds
            deer["heading"] += max(-turn, min(turn, error))
            change = 1.0 * seconds  # 1 m/s^2: start and stop over about 1.5 s
            deer["speed"] += max(-change, min(change, deer["target_speed"] - deer["speed"]))
            deer["x"] += deer["speed"] * math.cos(deer["heading"]) * seconds
            deer["y"] += deer["speed"] * math.sin(deer["heading"]) * seconds
            # A turn needs up to 2 m. The deer walks along the edge until it faces inward.
            inside = min(1.0, self._radius / max(math.hypot(deer["x"], deer["y"]), 1e-6))
            deer["x"], deer["y"] = deer["x"] * inside, deer["y"] * inside
        return [(d["name"], d["x"], d["y"], DEER_Z_M, d["heading"]) for d in self.deer]


def publish(node, world_name, poses, timeout_ms=100):
    """Send every deer pose in one set_pose_vector request; return whether Gazebo accepted it."""
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.pose_v_pb2 import Pose_V

    request = Pose_V()
    for name, x, y, z, heading in poses:
        pose = request.pose.add()
        pose.name = name
        pose.position.x, pose.position.y, pose.position.z = x, y, z
        pose.orientation.z, pose.orientation.w = math.sin(heading / 2), math.cos(heading / 2)
    accepted, reply = node.request(f"/world/{world_name}/set_pose_vector", request, Pose_V, Boolean, timeout_ms)
    return bool(accepted and reply.data)
