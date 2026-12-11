# SPDX-License-Identifier: Apache-2.0
import hashlib
import importlib
import io
import json
import sys
import types
import uuid
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

# The lens tools need numpy, as the other rendered-frame tests do.
pytest.importorskip("numpy")


@pytest.fixture
def tooling(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "scripts/simulation"))
    return importlib.import_module


def _make_fake_world_workspace(tmp_path):
    workspace = tmp_path / "workspace"
    upstream = workspace / "sources/ardupilot_gazebo/models"
    for name in ("iris_with_gimbal", "iris_with_standoffs", "gimbal_small_3d"):
        (upstream / name).mkdir(parents=True)
    (workspace / "sources/ardupilot_gazebo/LICENSE.md").write_text("license\n")
    (upstream / "iris_with_gimbal/model.sdf").write_text(
        """<?xml version="1.0"?><sdf version="1.9"><model name="iris_with_gimbal">
        <include><uri>model://iris_with_standoffs</uri></include>
        <include><uri>model://gimbal_small_3d</uri></include>
        <plugin name="ArduPilotPlugin" filename="libArduPilotPlugin.so"><fdm_port_in>9002</fdm_port_in></plugin>
        </model></sdf>"""
    )
    (upstream / "iris_with_standoffs/model.sdf").write_text(
        '<?xml version="1.0"?><sdf version="1.9"><model name="iris"><link name="base_link"/></model></sdf>'
    )
    (upstream / "gimbal_small_3d/model.sdf").write_text(
        """<?xml version="1.0"?><sdf version="1.9"><model name="gimbal_small_3d">
        <link name="pitch_link"><sensor name="camera" type="camera">
          <pose>0 0 0 -1.570796326795 -1.570796326795 0</pose>
          <update_rate>10</update_rate>
          <camera>
            <horizontal_fov>1.570796326795</horizontal_fov>
            <image><width>640</width><height>480</height></image>
            <clip><near>0.05</near><far>100</far></clip>
          </camera>
          <plugin name="GstCameraPlugin" filename="libGstCameraPlugin.so">
            <udp_host>127.0.0.1</udp_host><udp_port>5600</udp_port>
          </plugin>
        </sensor></link></model></sdf>"""
    )
    (workspace / "build/nomad-test-system").mkdir(parents=True)
    binary = workspace / "build/nomad-test-system/libNomadTestSystem.so"
    binary.write_bytes(b"fixture")
    fixture_source = Path(__file__).resolve().parents[1] / "mission_planner/tests/simulation/gazebo"
    files = {
        name: hashlib.sha256((fixture_source / name).read_bytes()).hexdigest()
        for name in ("CMakeLists.txt", "NomadTestSystem.cc")
    }
    files["build/nomad-test-system/libNomadTestSystem.so"] = hashlib.sha256(binary.read_bytes()).hexdigest()
    (workspace / "logs").mkdir(parents=True)
    (workspace / "logs/nomad-test-system-build.json").write_text(json.dumps({"schema": 1, "files": files}))
    return workspace


def test_fisheye_and_scorer_self_checks(tooling):
    tooling("fisheye").self_check()
    tooling("score_airframe").self_check()
    tooling("score_obstacles").self_check()


def test_gyroflow_json_loading_and_width_scaling(tooling, tmp_path):
    fisheye = tooling("fisheye")
    profile_path = tmp_path / "walksnail.json"
    p = fisheye.WALKSNAIL_PROFILE
    profile_path.write_text(
        json.dumps(
            {
                "name": p["name"],
                "calib_dimension": {"w": p["calib_width"], "h": p["calib_height"]},
                "fisheye_params": {
                    "camera_matrix": [[p["fx"], 0.0, p["cx"]], [0.0, p["fy"], p["cy"]], [0.0, 0.0, 1.0]],
                    "distortion_coeffs": list(p["k"]),
                },
            }
        )
    )
    for width, height in ((640, 360), (1280, 720), (1920, 1080)):
        builtin = fisheye.load_lens("walksnail", width)
        loaded = fisheye.load_lens(str(profile_path), width)
        assert (builtin["width"], builtin["height"]) == (width, height)
        assert builtin == loaded
        scale = width / 1920.0
        assert builtin["fx"] == pytest.approx(p["fx"] * scale)
        assert builtin["fy"] == pytest.approx(p["fy"] * scale)
        assert builtin["cx"] == pytest.approx(p["cx"] * scale)
        assert builtin["cy"] == pytest.approx(p["cy"] * scale)


@pytest.mark.parametrize(
    "raw,expected",
    [
        (None, None),
        (False, None),
        ("", None),
        ("0", None),
        ("false", None),
        ("pinhole", None),
        (True, "walksnail"),
        ("1", "walksnail"),
        ("walksnail", "walksnail"),
        ("custom/lens.json", "custom/lens.json"),
    ],
)
def test_fisheye_parse_spec(tooling, raw, expected):
    assert tooling("fisheye").parse_spec(raw) == expected


def test_world_create_pinhole_unchanged_and_fisheye_opt_in(tooling, monkeypatch, tmp_path):
    world = tooling("world")
    monkeypatch.setattr(world, "verify", lambda *_: {"sha256": "fixture"})
    workspace = _make_fake_world_workspace(tmp_path)

    pinhole_run = tmp_path / "run-pinhole"
    pinhole_run.mkdir()
    world.create(workspace, pinhole_run, "127.0.0.1", airframe_pose=(0, 0, 12, 0, 0, 0))
    pinhole_manifest = json.loads((pinhole_run / "world-manifest.json").read_text())
    assert "lens" not in pinhole_manifest["camera"]
    assert (pinhole_manifest["camera"]["width"], pinhole_manifest["camera"]["height"]) == (640, 480)
    pinhole_cam = ET.parse(pinhole_run / "models/gimbal_small_3d/model.sdf")
    assert [s.get("name") for s in pinhole_cam.findall(".//sensor")] == ["camera", "oracle_semantic"]
    assert pinhole_cam.findtext(".//sensor[@name='camera']/topic") == "/nomad/rgb"

    fisheye_run = tmp_path / "run-fisheye"
    fisheye_run.mkdir()
    world.create(workspace, fisheye_run, "127.0.0.1", airframe_pose=(0, 0, 12, 0, 0, 0), fisheye="walksnail")
    fe_manifest = json.loads((fisheye_run / "world-manifest.json").read_text())
    lens = fe_manifest["camera"]["lens"]
    assert lens["model"] == "kannala_brandt"
    assert (fe_manifest["camera"]["width"], fe_manifest["camera"]["height"]) == (640, 360)
    assert fe_manifest["camera"]["hfov_radians"] == pytest.approx(lens["hfov_radians"])
    assert lens["source_faces"] == ["front", "left", "right"]

    fe_cam = ET.parse(fisheye_run / "models/gimbal_small_3d/model.sdf")
    sensors = {s.get("name"): s for s in fe_cam.findall(".//sensor")}
    assert "oracle_semantic" not in sensors
    assert sensors["camera"].get("type") == "camera"
    assert sensors["camera"].findtext("always_on") == "0"
    assert sensors["camera"].findtext("topic") == "/nomad/fisheye/unused"
    for face in ("front", "left", "right"):
        rgb = sensors[f"fisheye_rgb_{face}"]
        seg = sensors[f"fisheye_seg_{face}"]
        assert rgb.get("type") == "camera" and rgb.findtext("topic") == f"/nomad/fisheye/rgb/{face}"
        assert seg.get("type") == "segmentation" and seg.findtext("topic") == f"/nomad/fisheye/seg/{face}"
        assert rgb.findtext("pose") == seg.findtext("pose")
        assert rgb.findtext("camera/image/width") == str(lens["source_size"])
        assert seg.findtext("camera/segmentation_type") == "semantic"


def test_supervisor_starts_and_stops_fisheye_bridge_only_when_opted_in(tooling, monkeypatch, tmp_path):
    supervisor = tooling("supervise")
    workspace = tmp_path / "workspace"
    workspace.mkdir()
    (workspace / ".nomad-simulation-owned").write_text("NOMAD simulation sources v1")
    run_id = uuid.uuid4().hex
    run = tmp_path / ("run-" + run_id)
    run.mkdir()
    (run / "run.id").write_text(run_id)
    (run / "frames").mkdir()
    (run / "frames/1.json").write_text("{}")

    monkeypatch.setattr(supervisor, "verify", lambda *_: {"sha256": "fixture"})
    monkeypatch.setattr(supervisor, "available", lambda *_: None)
    monkeypatch.setattr(supervisor, "record_resources", lambda *_: None)
    monkeypatch.setattr(supervisor.signal, "signal", lambda *_: None)
    monkeypatch.setattr(supervisor.signal, "SIGHUP", 1, raising=False)
    monkeypatch.setattr(
        supervisor, "RtpRelay", lambda: types.SimpleNamespace(stats={"error": None}, close=lambda: None)
    )
    monkeypatch.setattr(supervisor.select, "select", lambda *_: ([sys.stdin], [], []))
    monkeypatch.setattr(sys, "stdin", io.StringIO("STOP\n"))

    # Reject --fisheye without --rendered.
    monkeypatch.setattr(sys, "argv", ["supervise", "--workspace", str(workspace), "--run", str(run), "--fisheye", "1"])
    with pytest.raises(ValueError, match="Fisheye requires rendered Gazebo"):
        supervisor.main()

    captured_world_args = []
    monkeypatch.setattr(
        supervisor, "create_world", lambda *args: (captured_world_args.append(args), run / "world.sdf")[1]
    )
    commands, processes, stopped = [], [], []

    def start(cmd, *_, **__):
        commands.append(cmd)
        process = types.SimpleNamespace(pid=200 + len(processes), returncode=None)
        process.poll = lambda: process.returncode
        processes.append(process)
        return process

    def stop(process, owner):
        assert owner == run.name
        stopped.append(process.pid)
        process.returncode = -15

    monkeypatch.setattr(supervisor.subprocess, "Popen", start)
    monkeypatch.setattr(
        supervisor.subprocess,
        "check_output",
        lambda args, **_: supervisor.AP_REVISION + "\n" if args[0] == "git" else "pid=202,",
    )
    monkeypatch.setattr(supervisor, "stop_owned", stop)
    monkeypatch.setattr(
        sys,
        "argv",
        ["supervise", "--workspace", str(workspace), "--run", str(run), "--rendered", "--fisheye", "walksnail"],
    )
    supervisor.main()
    result = json.loads((run / "linux.json").read_text())
    assert captured_world_args[0][-1] == "walksnail"
    assert any("--bridge" in cmd for cmd in commands)
    assert result["passed"] and result["fisheye"] == "walksnail" and result["fisheye_bridge_exited"]
    assert stopped == [202, 200, 201]
