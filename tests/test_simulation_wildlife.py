# SPDX-License-Identifier: Apache-2.0
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

SCENARIOS = Path(__file__).resolve().parents[1] / "scripts/simulation/scenarios"


@pytest.fixture
def wildlife(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "scripts/simulation"))
    import wildlife

    return wildlife


def scene(wildlife, seed=311):
    world = ET.fromstring('<world name="nomad_sim"/>')
    return world, wildlife.add(world, seed, "/assets/deer.glb", 0.7)


def test_scene_places_obstacles_and_free_moving_deer(wildlife):
    world, plan = scene(wildlife)
    names = [model.get("name") for model in world.findall("model")]
    assert sum(n.startswith("tree_") for n in names) == wildlife.TREES
    assert sum(n.startswith("boulder_") for n in names) == wildlife.BOULDERS
    deer = [model for model in world.findall("model") if model.get("name").startswith("deer_")]
    assert len(deer) == wildlife.DEER == len(plan["deer"])
    for model in deer:
        assert model.findtext("static") is None and model.find(".//collision") is None
        assert model.findtext("link/gravity") == "false"
    for model in world.findall("model"):
        x, y = map(float, model.findtext("pose").split()[:2])
        assert wildlife.SPAWN_CLEAR_M <= math.hypot(x, y) <= wildlife.AREA_RADIUS_M
    assert json.loads(json.dumps(plan)) == plan
    assert ET.tostring(scene(wildlife)[0]) == ET.tostring(world), "the same seed must give the same scene"


@pytest.mark.parametrize("seed", [311, 162])  # 162: a deer meets an obstacle at the edge
def test_deer_wander_at_walking_pace_inside_the_area_and_around_obstacles(wildlife, seed):
    _, plan = scene(wildlife, seed)
    herd = wildlife.Herd(plan)
    start = {d["name"]: (d["x"], d["y"]) for d in plan["deer"]}
    previous, paused, top, farthest = herd.step(0), 0, 0.0, dict.fromkeys(start, 0.0)
    for _ in range(30 * 300):  # 5 simulated minutes at the session's 30 Hz
        poses = herd.step(1 / 30)
        for (name, x, y, z, _), (_, px, py, _, _) in zip(poses, previous):
            speed = math.hypot(x - px, y - py) * 30
            top = max(top, speed)
            paused += speed < 0.01
            farthest[name] = max(farthest[name], math.dist((x, y), start[name]))
            assert math.hypot(x, y) <= plan["area_radius_m"] + 1e-6, name + " left the area"
            for ox, oy, radius in plan["obstacles"]:
                assert math.hypot(x - ox, y - oy) > radius + 1, name + " walked into an obstacle"
            assert z == wildlife.DEER_Z_M
        previous = poses
    assert top <= wildlife.WALK_SPEED_M_S[1] + 1e-6, f"faster than walking: {top:.2f} m/s"
    assert paused > 0, "deer never paused"
    assert min(farthest.values()) > 5, f"a deer barely moved: {farthest}"


def test_wildlife_scenario_uses_the_scene_and_nvidia(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "scripts/simulation"))
    import interactive

    loaded = interactive.recipe(SCENARIOS / "wildlife.json")
    assert loaded["scene"] == "wildlife" and loaded["backend"] == "gazebo"
    assert loaded["wsl_graphics_adapter"] == "NVIDIA"


def test_map_score_matches_cells_to_obstacles(monkeypatch, tmp_path):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "scripts/simulation"))
    import score_map

    ply = tmp_path / "map.ply"
    ply.write_text(
        "ply\nformat ascii 1.0\nelement vertex 4\nproperty float x\nproperty float y\nproperty float z\n"
        "end_header\n10.5 0.5 3.5\n10.5 0.5 0.5\n-30.5 40.5 2.5\n0.5 0.5 0.2\n"
    )
    rows, unmatched, above = score_map.score(score_map.read_ply(ply), [[10, 0, 0.5], [50, 50, 1]])
    assert rows[0]["nearest_cell_m"] < 1 and rows[1]["nearest_cell_m"] > 30
    assert (unmatched, above) == (1, 2), "the ground cell is ignored; the stray cell matches nothing"


def test_forest_scene_renders_the_sitl_corridor(wildlife, monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "scripts/simulation"))
    import interactive

    loaded = interactive.recipe(SCENARIOS / "forest.json")
    assert loaded["scene"] == "forest" and loaded["backend"] == "gazebo"
    world = ET.fromstring('<world name="nomad_sim"/>')
    plan = wildlife.add_forest(world, loaded["seed"])
    trees = wildlife.forest(loaded["seed"])
    models = world.findall("model")
    assert len(models) == len(trees) > 50 and plan["deer"] == []
    assert plan["obstacles"] == [[east, north, radius] for north, east, radius in trees]
    assert [0.0, 40.0, 0.5] in plan["obstacles"], "a trunk must block the straight line to 80 m north"
    for model, (north, east, radius) in zip(models, trees):
        x, y = map(float, model.findtext("pose").split()[:2])
        assert (round(x, 3), round(y, 3)) == (round(east, 3), round(north, 3)), "ENU east, north"
        assert model.find(".//collision") is not None
        height = float(model.findtext(".//collision/geometry/cylinder/length"))
        canopy = float(model.findtext(".//visual[@name='canopy_visual']/geometry/sphere/radius"))
        assert height - canopy >= 11.5, "the canopy must stay above a 10 m flight"
    for index, (n1, e1, r1) in enumerate(trees):
        for n2, e2, r2 in trees[index + 1 :]:
            assert math.hypot(n1 - n2, e1 - e2) > r1 + r2 + 3
    again = ET.fromstring('<world name="nomad_sim"/>')
    wildlife.add_forest(again, loaded["seed"])
    assert ET.tostring(again) == ET.tostring(world), "the same seed must give the same scene"
