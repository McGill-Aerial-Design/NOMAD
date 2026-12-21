# SPDX-License-Identifier: Apache-2.0
"""The soak report counts failures and never reads a missing run as a pass."""

import json

from scripts.build.soak_report import summarize


def write_run(folder, run, failed, video=""):
    target = folder / f"soak-{run}"
    target.mkdir()
    (target / "result.json").write_text(json.dumps({"run": run, "failed": failed}), encoding="utf-8")
    (target / "video.log").write_text(video, encoding="utf-8")


def test_all_clean_runs_pass(tmp_path):
    write_run(tmp_path, 1, [])
    write_run(tmp_path, 2, [])
    text, passed = summarize(tmp_path, [1, 2])
    assert passed and "Clean runs: 2/2" in text


def test_missing_run_is_not_a_pass(tmp_path):
    write_run(tmp_path, 1, [])
    text, passed = summarize(tmp_path, [1, 2])
    assert not passed and "Runs with no result: 1" in text


def test_primary_and_later_failures_are_separate(tmp_path):
    log = "FAIL: held (a) case (primary, after 12 ms)\nFAIL: next case (after primary failure, after 3 ms)\n"
    write_run(tmp_path, 1, ["video"], log)
    text, passed = summarize(tmp_path, [1])
    assert not passed
    assert "| gate: video | 1 |" in text
    assert "| held (a) case | 1 |" in text
    assert "| next case (after another failure) | 1 |" in text
