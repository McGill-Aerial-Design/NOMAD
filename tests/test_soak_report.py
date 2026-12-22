# SPDX-License-Identifier: Apache-2.0
"""The soak report counts failures and never reads a missing run as a pass."""

import json
import sys

import pytest

from scripts.build import soak_report
from scripts.build.soak_report import summarize


def write_run(folder, run, failed, video="", attempt=1):
    target = folder / f"soak-{run}-attempt-{attempt}"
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


@pytest.mark.parametrize(
    "content", ["", "{", "[]", "{}", '{"failed": null}', '{"failed": {}}', '{"failed": "video"}', '{"failed": [1]}']
)
def test_unreadable_result_is_missing_and_other_runs_are_counted(tmp_path, content):
    write_run(tmp_path, 1, [])
    (tmp_path / "soak-1-attempt-1" / "result.json").write_text(content, encoding="utf-8")
    write_run(tmp_path, 2, ["video"])
    text, passed = summarize(tmp_path, [1, 2])
    assert not passed
    assert "Clean runs: 0/2. Runs with no result: 1" in text
    assert "| gate: video | 1 |" in text


def test_failed_case_is_never_a_clean_run(tmp_path):
    write_run(tmp_path, 1, [], "FAIL: case A (primary, after 10 ms)\n")
    text, passed = summarize(tmp_path, [1])
    assert not passed and "Clean runs: 0/1" in text


def test_a_clean_attempt_does_not_hide_a_failed_one(tmp_path):
    write_run(tmp_path, 1, ["vision"])
    write_run(tmp_path, 1, [], attempt=2)
    write_run(tmp_path, 11, [])
    text, passed = summarize(tmp_path, [1, 11])
    assert not passed
    assert "Clean runs: 1/2. Runs with no result: 0. Runs with more than one attempt: 1" in text
    assert "| gate: vision | 1 |" in text


def test_a_clean_attempt_does_not_hide_one_with_no_result(tmp_path):
    write_run(tmp_path, 1, [])
    (tmp_path / "soak-1-attempt-1" / "result.json").unlink()
    write_run(tmp_path, 1, [], attempt=2)
    text, passed = summarize(tmp_path, [1])
    assert not passed and "Clean runs: 0/1. Runs with no result: 1" in text


def test_a_case_counts_once_in_each_run(tmp_path):
    write_run(tmp_path, 1, ["video"], "FAIL: case A (primary, after 10 ms)\r\nFAIL: case A (primary, after 10 ms)\r\n")
    assert "| case A | 1 |" in summarize(tmp_path, [1])[0]


@pytest.mark.parametrize(("runs", "code"), [("[1]", 0), ("[1, 2]", 1), ("[]", 1)])
def test_exit_code(tmp_path, monkeypatch, capsys, runs, code):
    write_run(tmp_path, 1, [])
    monkeypatch.setattr(sys, "argv", ["soak_report.py", str(tmp_path), "--runs", runs])
    assert soak_report.main() == code
    assert "## Soak result" in capsys.readouterr().out


def test_the_stalls_of_each_run_are_shown(tmp_path):
    write_run(tmp_path, 1, [], "Stalls: machine over 100 ms 0; disk over 100 ms 1\nVideo cases: passed 1\n")
    write_run(tmp_path, 2, [])
    text, passed = summarize(tmp_path, [1, 2])
    assert passed
    assert "- Run 1: machine over 100 ms 0; disk over 100 ms 1\n" in text + "\n"
    assert "- Run 2:" not in text
