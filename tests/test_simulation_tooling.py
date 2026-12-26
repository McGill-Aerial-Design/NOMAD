# SPDX-License-Identifier: Apache-2.0
import hashlib
import importlib
import io
import json
import math
import os
import socket
import struct
import subprocess
import sys
import time
import types
import uuid
import zipfile
from pathlib import Path

import pytest


@pytest.mark.skipif(sys.platform != "linux", reason="Linux source path containment")
@pytest.mark.parametrize(
    "relative",
    [
        "sources",
        "sources/ardupilot",
        "sources/ardupilot_gazebo",
        "sources/last_letter",
        "sources/yaml_cpp",
        "sources/data_tamer",
        "sources/nlopt",
        "sources/ardupilot/.git",
        "sources/ardupilot_gazebo/.git",
        "sources/last_letter/.git",
        "sources/yaml_cpp/.git",
        "sources/data_tamer/.git",
        "sources/nlopt/.git",
    ],
)
def test_linux_prepare_rejects_escaping_sources_before_git(tmp_path, relative):
    workspace, external, commands = (tmp_path / name for name in ("owned workspace", "external", "commands"))
    for directory in (workspace, external, commands):
        directory.mkdir()
    (workspace / ".nomad-simulation-owned").write_text("NOMAD simulation sources v1\n")
    sentinel = external / "keep.txt"
    sentinel.write_text("Preserve unrelated checkout\n")
    link = workspace / relative
    link.parent.mkdir(parents=True, exist_ok=True)
    link.symlink_to(external, target_is_directory=True)
    git_log = tmp_path / "git-calls.txt"
    git = commands / "git"
    git.write_text('#!/usr/bin/env bash\nprintf "Unexpected git call\\n" >> "$GIT_LOG"\nexit 93\n')
    git.chmod(0o755)
    environment = dict(os.environ, PATH=str(commands) + os.pathsep + os.defpath, GIT_LOG=str(git_log))
    script = Path(__file__).resolve().parents[1] / "scripts/simulation/prepare_linux.sh"
    result = subprocess.run(
        ["bash", str(script), str(workspace), "--prepare"],
        env=environment,
        capture_output=True,
        text=True,
        timeout=10,
    )
    assert result.returncode != 0, result.stdout + result.stderr
    assert "Source path escapes the owned workspace" in result.stderr, result.stdout + result.stderr
    assert not git_log.exists(), "Preparation invoked git before rejecting the escaping source"
    assert link.is_symlink() and sentinel.read_text() == "Preserve unrelated checkout\n"
    assert list(external.iterdir()) == [sentinel], "Preparation changed unrelated source contents"


@pytest.mark.skipif(sys.platform != "linux", reason="Linux source path containment")
def test_linux_prepare_accepts_contained_source_link(tmp_path):
    workspace, commands = tmp_path / "owned workspace", tmp_path / "commands"
    workspace.mkdir()
    commands.mkdir()
    (workspace / ".nomad-simulation-owned").write_text("NOMAD simulation sources v1\n")
    (workspace / "contained sources").mkdir()
    (workspace / "sources").symlink_to(workspace / "contained sources", target_is_directory=True)
    git = commands / "git"
    git.write_text('#!/usr/bin/env bash\necho "Contained sources reached git"\nexit 93\n')
    git.chmod(0o755)
    script = Path(__file__).resolve().parents[1] / "scripts/simulation/prepare_linux.sh"
    result = subprocess.run(
        ["bash", str(script), str(workspace), "--prepare"],
        env=dict(os.environ, PATH=str(commands) + os.pathsep + os.defpath),
        capture_output=True,
        text=True,
        timeout=10,
    )
    assert result.returncode == 93 and "Contained sources reached git" in result.stdout, result.stdout + result.stderr
    assert "Source path escapes" not in result.stderr


@pytest.mark.skipif(sys.platform != "linux", reason="Linux sources")
@pytest.mark.parametrize(
    "revision, changes, expected",
    [
        ("d9c5097c3d8333435712ffed86bca8ce00c4bb46", " M libraries/changed.cpp", "changed.cpp"),
        ("0" * 40, "", "not at its pinned revision: ardupilot"),
    ],
)
def test_linux_check_says_what_is_wrong_and_how_to_restore_it(tmp_path, revision, changes, expected):
    workspace, commands = tmp_path / "owned workspace", tmp_path / "commands"
    workspace.mkdir()
    commands.mkdir()
    (workspace / ".nomad-simulation-owned").write_text("NOMAD simulation sources v1\n")
    git = commands / "git"
    git.write_text(
        f'#!/usr/bin/env bash\ncase "$*" in *rev-parse*) echo {revision};; *status*) echo "{changes}";; esac\n'
    )
    git.chmod(0o755)
    script = Path(__file__).resolve().parents[1] / "scripts/simulation/prepare_linux.sh"
    result = subprocess.run(
        ["bash", str(script), str(workspace), "--check"],
        env=dict(os.environ, PATH=str(commands) + os.pathsep + os.defpath),
        capture_output=True,
        text=True,
        timeout=10,
    )
    assert result.returncode == 1 and expected in result.stderr, result.stdout + result.stderr
    command = f"git -C '{workspace}/sources/ardupilot' checkout -- ." if changes else f"'{workspace}' --prepare"
    assert command in result.stderr


@pytest.fixture
def linux_build(tmp_path):
    scripts, commands, workspace = (tmp_path / name for name in ("scripts", "commands", "owned workspace"))
    for directory in (scripts, commands, workspace):
        directory.mkdir()
    source = Path(__file__).resolve().parents[1] / "scripts/simulation/build_linux.sh"
    (scripts / source.name).write_bytes(source.read_bytes())
    (workspace / ".nomad-simulation-owned").write_text("NOMAD simulation sources v1\n")
    (scripts / "prepare_linux.sh").write_text(
        "#!/usr/bin/env bash\nset -euo pipefail\n"
        '[[ "$1" = /* && ! -L "$1" && $(cat "$1/.nomad-simulation-owned") = "NOMAD simulation sources v1" ]]\n'
    )
    (scripts / "patches").mkdir()
    (scripts / "patches/ardupilot_gazebo-fixture.patch").write_text("fixture\n")
    for name, command in {
        "git": "tar -cf - --files-from /dev/null",
        "patch": "exit 0",
        "cmake": "echo 'Fixture reached cmake'; exit 91",
        "python3": "echo 'Unexpected Python invocation' >&2; exit 92",
    }.items():
        path = commands / name
        path.write_text("#!/usr/bin/env bash\nset -euo pipefail\n" + command + "\n")
        path.chmod(0o755)
    environment = dict(os.environ, PATH=str(commands) + os.pathsep + os.defpath)
    return scripts / source.name, workspace, environment


@pytest.mark.skipif(sys.platform != "linux", reason="Linux build path containment")
@pytest.mark.parametrize(
    "relative",
    [
        "build",
        "logs",
        "python",
        "cache/pip",
        "build/ardupilot_gazebo-patched",
        "build/gazebo-plugin",
        "build/nomad-test-system",
        "build/last-letter",
        "build/gazebo-plugin/CMakeCache.txt",
        "build/gazebo-plugin/CMakeFiles",
        "sources/ardupilot/build",
        "logs/python-packages.txt",
        "logs/ap-configure.log",
        "logs/ap-build.log",
        "logs/ap-plane-build.log",
        "logs/ardupilot.sha256",
        "logs/ardupilot-build.json",
        "logs/gazebo-configure.log",
        "logs/gazebo-build.log",
        "logs/ardupilot_gazebo-build.json",
        "logs/nomad-test-system-build.json",
        "logs/last-letter-configure.log",
        "logs/last-letter-build.log",
        "logs/last_letter-build.json",
    ],
)
def test_linux_build_rejects_escaping_outputs_before_mutation(linux_build, tmp_path, relative):
    script, workspace, environment = linux_build
    external = tmp_path / "external output"
    external.mkdir()
    for name in ("keep.txt", "ardupilot_gazebo-patched/keep.txt", "CMakeFiles/keep.txt"):
        path = external / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("preserve external content\n")
    link = workspace / relative
    link.parent.mkdir(parents=True, exist_ok=True)
    link.symlink_to(external / "keep.txt" if link.suffix else external)
    before = {p.relative_to(external): p.read_bytes() for p in external.rglob("*") if p.is_file()}
    result = subprocess.run(
        ["bash", str(script), str(workspace), "gazebo"], env=environment, capture_output=True, text=True, timeout=10
    )
    assert result.returncode != 0, result.stdout + result.stderr
    assert link.is_symlink(), "Build removed an external output link before rejecting it"
    assert before == {p.relative_to(external): p.read_bytes() for p in external.rglob("*") if p.is_file()}, (
        "Build changed external output before rejecting it"
    )
    assert "Build output escapes the owned workspace" in result.stderr, result.stdout + result.stderr
    assert "Fixture reached cmake" not in result.stdout


@pytest.mark.skipif(sys.platform != "linux", reason="Linux build path containment")
def test_linux_build_accepts_contained_output_links_and_canonical_workspace(linux_build):
    script, workspace, environment = linux_build
    generated = workspace / "generated"
    generated.mkdir()
    (workspace / "build").symlink_to(generated)
    interpreter = workspace / "python/bin/python"
    interpreter.parent.mkdir(parents=True)
    interpreter.symlink_to(sys.executable)
    result = subprocess.run(
        ["bash", str(script), str(workspace / ".." / workspace.name), "gazebo"],
        env=environment,
        capture_output=True,
        text=True,
        timeout=10,
    )
    assert result.returncode == 91, result.stdout + result.stderr
    assert "Fixture reached cmake" in result.stdout
    assert "Build output escapes" not in result.stderr


@pytest.mark.skipif(sys.platform != "linux", reason="Linux build")
@pytest.mark.parametrize("pip_works", [False, True])
def test_linux_build_makes_a_new_venv_when_pip_is_missing(linux_build, pip_works):
    script, workspace, environment = linux_build
    interpreter = workspace / "python/bin/python"
    interpreter.parent.mkdir(parents=True)
    interpreter.write_text(
        f'#!/usr/bin/env bash\n[[ "$*" = "-m pip --version" ]] && exit {int(not pip_works)}; exit 94\n'
    )
    python = script.parent.parent / "commands/python3"
    python.write_text('#!/usr/bin/env bash\necho "Fixture: $*"; exit 95\n')
    for path in (interpreter, python):
        path.chmod(0o755)
    result = subprocess.run(
        ["bash", str(script), str(workspace), "ardupilot"], env=environment, capture_output=True, text=True, timeout=10
    )
    assert result.returncode == (94 if pip_works else 95), result.stdout + result.stderr
    assert (f"Fixture: -m venv --clear {workspace}/python" in result.stdout) != pip_works


@pytest.mark.parametrize("rate", [True, 0, 500, 400.0])
def test_rendered_fixture_rejects_unsupported_physics_rate(tooling, tmp_path, rate):
    with pytest.raises(ValueError, match="physics_hz"):
        tooling("world").create(tmp_path, tmp_path, "127.0.0.1", physics_hz=rate)


@pytest.fixture
def tooling(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "scripts/simulation"))
    return importlib.import_module


def test_independent_camera_oracle(tooling):
    oracle = tooling("analyze_rendered")
    oracle.self_check()
    with pytest.raises(ValueError, match="horizon"):
        oracle.anchor({"position": [0, 0, 1], "quaternion": [1, 0, 0, 0]}, (320, 240))


def test_panorama_cardinals_projection_and_wrap(tooling):
    panorama = tooling("panorama")
    assert math.dist(panorama.world_ray((320, 240), (90, 0, 0)), (0, 1, 0)) < 1e-12
    assert math.dist(panorama.world_ray((320, 240), (0, 90, 0)), (0, 0, 1)) < 1e-12
    assert panorama.project((1, 0, 0), (180, 0, 0)) is None
    for pose in ((0, 0, 0), (179, -20, 15), (-181, -20, 15), (360, 10, -10)):
        ray = panorama.world_ray((432, 252), pose)
        assert math.dist(panorama.project(ray, pose), (432, 252)) < 1e-9
    ray = panorama.world_ray((432, 252), (179, -20, 15))
    assert math.dist(panorama.project(ray, (-181, -20, 15)), (432, 252)) < 1e-9
    outlined = panorama.object_projection((75, -12, 0))
    assert all(math.dist(a, b) < 1e-9 for a, b in zip(outlined, panorama.OBJECT_OUTLINE))
    assert all(math.dist(a, b) < 1e-9 for a, b in zip(outlined, panorama.object_projection((435, -12, 0))))
    assert all(point is None for point in panorama.object_projection((255, -12, 0)))


def test_recovery_grace_never_exempts_accepted_point(tooling, monkeypatch, tmp_path):
    oracle = tooling("analyze_rendered")
    (tmp_path / "frames").mkdir()
    (tmp_path / "world-manifest.json").write_text(json.dumps({"occlusion": True}))
    capture = {
        "position": [0, 0, 1],
        "quaternion": [math.sqrt(0.5), 0, math.sqrt(0.5), 0],
        "pose_delta_ns": 0,
        "fingerprint": bytes(3072).hex(),
        "occluder": {
            "position": [0, 0, 0.5],
            "quaternion": [1, 0, 0, 0],
            "min": [-0.1, -0.1, -0.1],
            "max": [0.1, 0.1, 0.1],
        },
    }
    (tmp_path / "frames/capture_1.json").write_text(json.dumps(capture))
    monkeypatch.setattr(oracle, "box_visibility", lambda camera, _: "full" if camera["blocked"] else "clear")

    def matching(row, captures):
        return [dict(captures[0], blocked=row["sequence"] < 5)]

    monkeypatch.setattr(oracle, "match", matching)
    rows = [{"sequence": n, "stage": 20, "verified": n >= 5, "aim_x": 432, "aim_y": 252} for n in range(50)]
    path = tmp_path / "video-frames.jsonl"
    path.write_text("\n".join(json.dumps(row) for row in rows))
    assert oracle.analyze(tmp_path)["passed"]
    rows[5]["aim_x"] += 100
    path.write_text("\n".join(json.dumps(row) for row in rows))
    result = oracle.analyze(tmp_path)
    assert not result["passed"] and result["wrong_verified_frames"] == 1


def test_endurance_detects_growth_and_missing_observations(tooling):
    summarize = tooling("resources").summarize_endurance
    rows = [
        {
            "tracking_seconds": t,
            "private_bytes": 200 * 1048576,
            "process_cpu_ms": t * 1000,
            "handle_count": 400,
            "gdi_objects": 80,
            "user_objects": 90,
        }
        for t in range(601)
    ]
    assert summarize(rows, 600)["passed"]
    for row in rows:
        row["private_bytes"] += row["tracking_seconds"] / 60 * 3 * 1048576
    result = summarize(rows, 600)
    assert not result["passed"] and abs(result["private_slope_mib_per_minute"] - 3) < 1e-8
    assert not summarize(rows[:400], 600)["passed"]


def test_recording_budget_excludes_copied_runtimes(tooling, tmp_path):
    resources = tooling("resources")
    for name in ("frames", "decoded", "host"):
        (tmp_path / name).mkdir()
    (tmp_path / "frames/capture.json").write_bytes(b"123")
    (tmp_path / "decoded/image.png").write_bytes(b"12345")
    (tmp_path / "video-health.jsonl").write_bytes(b"1234567")
    (tmp_path / "host/runtime.dll").write_bytes(b"excluded reference binary")
    assert resources.recording_bytes(tmp_path) == 15


def test_renderer_health_rejects_late_capture_failure(tooling, tmp_path):
    check = tooling("supervise").check_renderer
    process = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(30)"])
    try:
        check(process, tmp_path)
        (tmp_path / "capture-error.txt").write_text("late recorder failure")
        with pytest.raises(RuntimeError, match="recording failed"):
            check(process, tmp_path)
    finally:
        process.terminate()
        process.wait(timeout=2)


def test_capture_identity_is_exact_and_never_guessed_after_corruption(tooling):
    match = tooling("analyze_rendered").match
    captures = [{"sequence": 17}, {"sequence": 18}]
    assert match({"capture_sequence": 18}, captures) == [captures[1]]
    assert match({"capture_sequence": None}, captures) == []
    assert match({"capture_sequence": 19}, captures) == []


@pytest.mark.parametrize("home_workspace", [False, True])
@pytest.mark.parametrize("failure", ["readiness", "relay", "relay_at_stop", "relay_at_close", None])
def test_supervisor_faults_fail_and_clean_owned_processes(tooling, monkeypatch, tmp_path, home_workspace, failure):
    supervisor = tooling("supervise")
    workspace = tmp_path / "workspace"
    workspace.mkdir()
    (workspace / ".nomad-simulation-owned").write_text("NOMAD simulation sources v1")
    run_id = uuid.uuid4().hex
    run = tmp_path / ("run-" + run_id)
    run.mkdir()
    (run / "run.id").write_text(run_id)
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setenv("USERPROFILE", str(tmp_path))
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "supervise",
            "--workspace",
            "~/workspace" if home_workspace else str(workspace),
            "--run",
            str(run),
            "--rendered",
            "--visible",
        ],
    )
    monkeypatch.setattr(supervisor, "verify", lambda *_: {"sha256": "fixture"})
    monkeypatch.setattr(supervisor, "available", lambda *_: None)
    monkeypatch.setattr(supervisor, "record_resources", lambda *_: None)
    monkeypatch.setattr(supervisor.signal, "signal", lambda *_: None)
    monkeypatch.setattr(supervisor.signal, "SIGHUP", 1, raising=False)
    monkeypatch.setattr(supervisor, "create_world", lambda *_: run / "world.sdf")
    relay_stats = {"error": "Injected relay failure" if failure == "relay" else None}

    def close_relay():
        if failure == "relay_at_close":
            relay_stats["error"] = "Injected relay failure"

    monkeypatch.setattr(supervisor, "RtpRelay", lambda: types.SimpleNamespace(stats=relay_stats, close=close_relay))
    if failure != "readiness":
        (run / "frames").mkdir()
        (run / "frames/1.json").write_text("{}")
    monkeypatch.setattr(sys, "stdin", io.StringIO("STOP\n"))

    def ready(*_):
        if failure == "relay_at_stop":
            relay_stats["error"] = "Injected relay failure"
        return [sys.stdin], [], []

    monkeypatch.setattr(supervisor.select, "select", ready)
    original_read = Path.read_text

    def read(path, *args, **kwargs):
        if str(path).replace("\\", "/").endswith("/gz-sim8/gui/gui.config"):
            return "<gui/>"
        return original_read(path, *args, **kwargs)

    monkeypatch.setattr(Path, "read_text", read)
    processes, stopped = [], []

    def start(*_, **__):
        process = types.SimpleNamespace(pid=100 + len(processes), returncode=None)
        process.poll = lambda: process.returncode
        processes.append(process)
        return process

    def stop(process, owner):
        assert owner == run.name
        stopped.append(process.pid)
        process.returncode = -15

    def command(args, **_):
        if args[0] == "git":
            return supervisor.AP_REVISION + "\n"
        if failure == "readiness":
            raise RuntimeError("Injected camera readiness failure")
        return "pid=101,"

    monkeypatch.setattr(supervisor.subprocess, "Popen", start)
    monkeypatch.setattr(supervisor.subprocess, "check_output", command)
    monkeypatch.setattr(supervisor, "stop_owned", stop)
    if failure in ("readiness", "relay"):
        with pytest.raises(RuntimeError, match="Injected camera readiness failure|RTP relay failed"):
            supervisor.main()
    else:
        supervisor.main()
    result = json.loads((run / "linux.json").read_text())
    assert stopped == ([101, 100] if failure == "readiness" else [101, 102, 100])
    assert result["passed"] == (failure is None)
    assert result["owned_process_exited"] and result["renderer_exited"]


def test_detector_chart_scores_manual_geometry_not_confidence_alone(tooling, tmp_path):
    oracle = tooling("analyze_rendered")
    scene = {
        "detector_chart": {"primary_box": [347, 211, 43, 28], "width": 640, "height": 360, "class_id": 2},
        "plane_point": [12 / math.sqrt(2), 0, 12 - 12 / math.sqrt(2)],
    }
    captures = [
        {
            "position": [0, 0, 12],
            "quaternion": [math.cos(math.pi / 8), 0, math.sin(math.pi / 8), 0],
            "pixels": bytes(3072),
        }
    ]
    rows = [
        {
            "stage": 10,
            "DetectorIdentity": "Owned " + name + " fixture",
            "fingerprint": bytes(3072).hex(),
            "detections": []
            if name == "D"
            else [{"ClassId": 2, "Confidence": 0.9, "x": 347, "y": 271, "width": 43, "height": 28}],
        }
        for name in "ABCD"
        for _ in range(3)
    ]
    assert oracle.analyze_chart(tmp_path, scene, captures, rows)["passed"]
    rows[0]["detections"][0]["x"] += 100
    assert not oracle.analyze_chart(tmp_path, scene, captures, rows)["passed"]


def test_asset_cache_refuses_changed_input(tooling, tmp_path):
    assets = tooling("prepare_assets")
    path = tmp_path / "fixture.bin"
    path.write_bytes(b"preserve modified fixture")
    with pytest.raises(ValueError, match="preserved"):
        assets.acquire(tmp_path, {"name": path.name, "bytes": 3, "sha256": "wrong"})
    assert path.read_bytes() == b"preserve modified fixture"


def test_model_archive_cannot_escape_or_create_symlink(tooling, tmp_path):
    assets = tooling("prepare_assets")
    archive = tmp_path / "asset.zip"
    target = tmp_path / "models"
    with zipfile.ZipFile(archive, "w") as bundle:
        bundle.writestr("../escape.txt", "outside")
    with pytest.raises(ValueError):
        assets.extract_model(archive, target)
    assert not (tmp_path / "escape.txt").exists()
    with zipfile.ZipFile(archive, "w") as bundle:
        entry = zipfile.ZipInfo("outside")
        entry.external_attr = 0o120777 << 16
        bundle.writestr(entry, "../escape.txt")
    with pytest.raises(ValueError, match="symbolic"):
        assets.extract_model(archive, target)
    assert list(target.iterdir()) == []


def test_build_manifest_rejects_changed_shared_library(tooling, monkeypatch, tmp_path):
    manifest = tooling("build_manifest")
    (tmp_path / "sources/example").mkdir(parents=True)
    (tmp_path / "logs").mkdir()
    binary = tmp_path / "bridge"
    library = tmp_path / "libflight.so"
    binary.write_bytes(b"owned bridge")
    library.write_bytes(b"owned dynamics")
    monkeypatch.setattr(
        manifest.subprocess, "check_output", lambda command, **_: "pin\n" if "rev-parse" in command else ""
    )
    manifest.record(tmp_path, "example", binary)
    manifest.verify(tmp_path, "example", "pin", binary)
    library.write_bytes(b"changed dynamics")
    with pytest.raises(ValueError, match="checksum"):
        manifest.verify(tmp_path, "example", "pin", binary)


def test_build_manifest_rejects_outside_artifact(tooling, monkeypatch, tmp_path):
    manifest = tooling("build_manifest")
    (tmp_path / "sources/example").mkdir(parents=True)
    (tmp_path / "logs").mkdir()
    binary = tmp_path / "bridge"
    binary.write_bytes(b"owned")
    monkeypatch.setattr(
        manifest.subprocess, "check_output", lambda command, **_: "pin\n" if "rev-parse" in command else ""
    )
    data = manifest.record(tmp_path, "example", binary)
    data["artifacts"]["../outside"] = "not a hash"
    (tmp_path / "logs/example-build.json").write_text(json.dumps(data))
    with pytest.raises((ValueError, FileNotFoundError)):
        manifest.verify(tmp_path, "example", "pin", binary)


def test_build_manifest_rejects_changed_runtime_model(tooling, monkeypatch, tmp_path):
    manifest = tooling("build_manifest")
    (tmp_path / "sources/example").mkdir(parents=True)
    (tmp_path / "logs").mkdir()
    binary = tmp_path / "bridge"
    binary.write_bytes(b"owned")
    dirty = False

    def git(command, **_):
        if "rev-parse" in command:
            return "pin\n"
        return " M models/recipe.yaml\n" if dirty and "status" in command and "--porcelain" in command else ""

    monkeypatch.setattr(manifest.subprocess, "check_output", git)
    manifest.record(tmp_path, "example", binary)
    dirty = True
    with pytest.raises(ValueError, match="source/model changed"):
        manifest.verify(tmp_path, "example", "pin", binary)


@pytest.mark.parametrize(
    "executable, state",
    [
        (None, "recorded"),
        ("arduplane", "recorded"),
        ("other", "unrecorded"),
        ("arduplane", "modified"),
        ("arduplane", "missing"),
    ],
)
def test_component_selects_only_verified_build_artifacts(tooling, monkeypatch, tmp_path, executable, state):
    manifest = tooling("build_manifest")
    builder = tooling("interactive_world")
    (tmp_path / "sources/ardupilot").mkdir(parents=True)
    (tmp_path / "logs").mkdir()
    binaries = tmp_path / "outputs"
    binaries.mkdir()
    copter, plane = binaries / "arducopter", binaries / "arduplane"
    copter.write_bytes(b"copter")
    plane.write_bytes(b"plane")
    monkeypatch.setattr(
        manifest.subprocess, "check_output", lambda command, **_: "pin\n" if "rev-parse" in command else ""
    )
    manifest.record(tmp_path, "ardupilot", copter, [plane])
    if state == "unrecorded":
        (binaries / executable).write_bytes(b"unrecorded")
    elif state == "modified":
        plane.write_bytes(b"changed")
    elif state == "missing":
        plane.unlink()
    if state == "recorded":
        selected = builder.component(tmp_path, "ardupilot", executable)
        binary = binaries / (executable or "arducopter")
        assert selected["binary"] == str(binary)
        assert selected["sha256"] == hashlib.sha256(binary.read_bytes()).hexdigest()
    else:
        with pytest.raises((ValueError, FileNotFoundError)):
            builder.component(tmp_path, "ardupilot", executable)


def test_rtp_bridge_preserves_datagram_and_stops(tooling):
    relay_type = tooling("rtp_relay").RtpRelay
    relay = relay_type(udp_port=0, tcp_port=0)
    try:
        with (
            socket.create_connection(relay.server.getsockname(), timeout=1) as client,
            socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender,
        ):
            data = bytes([0x80, 96]) + bytes(10) + b"owned encoded pixels"
            sender.sendto(data, relay.udp.getsockname())
            client.settimeout(1)
            header = client.recv(2)
            assert struct.unpack("!H", header)[0] == len(data)
            received = bytearray()
            while len(received) < len(data):
                received.extend(client.recv(len(data) - len(received)))
            assert received == data
    finally:
        relay.close()
    assert not relay.thread.is_alive()
    assert relay.stats["forwarded"] == 1
    # 208 KB (the Linux default) overflowed on 8 Mbit/s keyframe bursts and left the decoder grey.
    assert relay.stats["udp_receive_buffer"] > 212992


def test_rtp_bridge_rejects_non_rtp(tooling):
    relay = tooling("rtp_relay").RtpRelay(udp_port=0, tcp_port=0)
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
            sender.sendto(b"not RTP data", relay.udp.getsockname())
        deadline = time.monotonic() + 1
        while relay.stats["error"] is None and time.monotonic() < deadline:
            time.sleep(0.005)
        assert relay.stats["error"] == "Unexpected RTP packet format"
        assert relay.stats["forwarded"] == 0
    finally:
        relay.close()


def test_rtp_viewer_disconnect_permits_reconnect_without_stopping_source(tooling):
    relay = tooling("rtp_relay").RtpRelay(udp_port=0, tcp_port=0)
    sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    packet = bytes([0x80, 96]) + bytes(10) + b"owned pixels"
    try:
        first = socket.create_connection(relay.server.getsockname(), timeout=1)
        sender.sendto(packet, relay.udp.getsockname())
        first.settimeout(1)
        assert first.recv(2) == struct.pack("!H", len(packet))
        assert first.recv(len(packet)) == packet
        first.shutdown(socket.SHUT_RDWR)
        first.close()
        deadline = time.monotonic() + 1
        while relay.client is not None and relay.stats["error"] is None and time.monotonic() < deadline:
            sender.sendto(packet, relay.udp.getsockname())
            time.sleep(0.005)
        assert relay.stats["error"] is None and relay.client is None and relay.thread.is_alive()
        with socket.create_connection(relay.server.getsockname(), timeout=1) as second:
            second.settimeout(1)
            sender.sendto(packet, relay.udp.getsockname())
            assert second.recv(2) == struct.pack("!H", len(packet))
            assert second.recv(len(packet)) == packet
    finally:
        sender.close()
        relay.close()


def test_slow_rtp_viewer_does_not_block_source_or_corrupt_tcp_framing(tooling):
    relay = tooling("rtp_relay").RtpRelay(udp_port=0, tcp_port=0)
    packet = bytes([0x80, 96]) + bytes(60000)
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
            client = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            client.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1024)
            with client:
                client.connect(relay.server.getsockname())
                deadline = time.monotonic() + 2
                while time.monotonic() < deadline and relay.stats["error"] is None:
                    sender.sendto(packet, relay.udp.getsockname())
                    if relay.stats.get("dropped_backpressure", 0) > 0:
                        break
                    time.sleep(0.002)
                assert relay.stats["error"] is None and relay.thread.is_alive(), relay.stats
                assert relay.stats["dropped_backpressure"] > 0
                client.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 65536)
                client.settimeout(1)

                def exact(count):
                    data = bytearray()
                    while len(data) < count:
                        chunk = client.recv(count - len(data))
                        assert chunk, "Slow viewer lost its framed connection"
                        data.extend(chunk)
                    return bytes(data)

                assert struct.unpack("!H", exact(2))[0] == len(packet)
                assert exact(len(packet)) == packet
    finally:
        relay.close()


def test_rtp_keyframe_burst_reaches_viewer_without_loss(tooling):
    # A 1080p keyframe is hundreds of datagrams at once; one lost packet greys the decoded picture.
    relay = tooling("rtp_relay").RtpRelay(udp_port=0, tcp_port=0)
    packets = [bytes([0x80, 96]) + index.to_bytes(4, "big") + bytes(1394) for index in range(400)]
    try:
        with (
            socket.create_connection(relay.server.getsockname(), timeout=2) as client,
            socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender,
        ):
            deadline = time.monotonic() + 1
            while relay.client is None and time.monotonic() < deadline:
                time.sleep(0.005)
            for packet in packets:
                sender.sendto(packet, relay.udp.getsockname())
            stream = client.makefile("rb")
            for expected in packets:
                length = struct.unpack("!H", stream.read(2))[0]
                assert stream.read(length) == expected, relay.stats
    finally:
        relay.close()
    assert relay.stats["dropped_backpressure"] == 0, relay.stats
    assert relay.stats["forwarded"] == len(packets), relay.stats


@pytest.mark.skipif(sys.platform != "linux", reason="Linux process-group ownership")
def test_owned_session_includes_child_process_groups(tooling):
    owned = tooling("owned_processes")
    resources = tooling("resources")
    marker = "test-owned-child-group"
    child_code = "import os,time; os.setpgrp(); time.sleep(30)"
    parent_code = (
        "import subprocess,sys,time; p=subprocess.Popen([sys.executable,'-c',sys.argv[1]]); "
        "print(p.pid,flush=True); time.sleep(30)"
    )
    parent = subprocess.Popen(
        [sys.executable, "-c", parent_code, child_code],
        stdout=subprocess.PIPE,
        text=True,
        start_new_session=True,
        env=dict(os.environ, NOMAD_SIMULATION_RUN_ID=marker),
    )
    child = int(parent.stdout.readline())
    try:
        deadline = time.monotonic() + 2
        while os.getpgid(child) != child and time.monotonic() < deadline:
            time.sleep(0.01)
        assert os.getpgid(child) == child and os.getsid(child) == parent.pid
        assert child in [pid for pid, _ in owned.members(parent.pid)]
        assert child in resources.snapshot({parent.pid})["members"]
        owned.stop(parent, marker)
        assert owned.members(parent.pid) == []
    finally:
        owned.stop(parent, marker)
        try:
            os.kill(child, 9)
        except ProcessLookupError:
            pass


@pytest.mark.skipif(sys.platform != "linux", reason="Linux process-group ownership")
def test_owned_group_cleans_child_after_leader_exit(tooling):
    owned = tooling("owned_processes")
    marker = "test-owned-descendant"
    child_code = "import time; time.sleep(30)"
    parent_code = (
        "import subprocess,sys; p=subprocess.Popen([sys.executable,'-c',sys.argv[1]]); print(p.pid,flush=True)"
    )
    parent = subprocess.Popen(
        [sys.executable, "-c", parent_code, child_code],
        stdout=subprocess.PIPE,
        text=True,
        start_new_session=True,
        env=dict(os.environ, NOMAD_SIMULATION_RUN_ID=marker),
    )
    try:
        child = int(parent.stdout.readline())
        parent.wait(timeout=2)
        assert any(pid == child for pid, _ in owned.members(parent.pid))
        owned.stop(parent, marker)
        assert owned.members(parent.pid) == []
    finally:
        owned.stop(parent, marker)


@pytest.mark.skipif(sys.platform != "linux", reason="Linux process-group ownership")
def test_owned_group_refuses_another_run(tooling):
    owned = tooling("owned_processes")
    child = subprocess.Popen(
        [sys.executable, "-c", "import time; time.sleep(30)"],
        start_new_session=True,
        env=dict(os.environ, NOMAD_SIMULATION_RUN_ID="other-test-run"),
    )
    try:
        with pytest.raises(RuntimeError, match="unowned"):
            owned.stop(child, "this-test-run")
        assert child.poll() is None
    finally:
        owned.stop(child, "other-test-run")
