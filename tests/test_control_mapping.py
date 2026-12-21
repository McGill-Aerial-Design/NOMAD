# SPDX-License-Identifier: Apache-2.0
"""The control mapping check finds each kind of difference and never guesses a value."""

import json
import re
from pathlib import Path

import pytest

from scripts.config import check_params

ROOT = Path(__file__).resolve().parents[1]
STANDARD = json.loads(check_params.STANDARD.read_text(encoding="utf-8"))
VEHICLE = {"copter": {"FRAME_CLASS": 1}, "quadplane": {"Q_ENABLE": 1, "Q_RTL_MODE": 1}, "plane": {"Q_ENABLE": 0}}


def standard_params(kind="copter"):
    params = {**VEHICLE[kind], **STANDARD["sticks"], "FLTMODE_CH": 8, "RC5_OPTION": 153}
    params |= {f"RC{channel}_REVERSED": 0 for channel in range(1, 5)}
    return params | {f"FLTMODE{mode['slot']}": mode[kind] for mode in STANDARD["modes"]}


def names(params):
    return [(item.name, item.expected) for item in check_params.compare(params, STANDARD)]


@pytest.mark.parametrize("kind", VEHICLE)
def test_standard_aircraft_has_no_difference(kind):
    assert check_params.vehicle(standard_params(kind)) == kind
    assert names(standard_params(kind)) == []
    assert names(standard_params(kind) | {"RC10_OPTION": 213, "RC14_OPTION": 17}) == []


@pytest.mark.parametrize(
    ("change", "expected"),
    [
        ({"RCMAP_ROLL": 4}, ("RCMAP_ROLL", 1)),
        ({"RC2_REVERSED": 1}, ("RC2_REVERSED", 0)),
        ({"FLTMODE_CH": 6}, ("FLTMODE_CH", 8)),
        ({"FLTMODE1": 0}, ("FLTMODE1", 6)),
        ({"FLTMODE6": 2}, ("FLTMODE6", 5)),
        ({"RC5_OPTION": 0}, ("RC5_OPTION", 153)),
        ({"RC8_OPTION": 17}, ("RC8_OPTION", 0)),
        ({"RC3_OPTION": 17}, ("RC3_OPTION", 0)),
        ({"RC13_OPTION": 153}, ("RC13_OPTION", None)),
        ({"RC10_OPTION": 28}, ("RC10_OPTION", None)),
        ({"RC13_OPTION": 28, "RC14_OPTION": 28}, ("RC14_OPTION", None)),
    ],
)
def test_one_wrong_value_gives_one_difference(change, expected):
    assert names(standard_params() | change) == [expected]


def test_quadplane_return_must_end_in_a_landing():
    assert names(standard_params("quadplane") | {"Q_RTL_MODE": 0}) == [("Q_RTL_MODE", None)]


def test_missing_value_is_a_difference():
    params = standard_params()
    del params["FLTMODE2"]
    assert names(params) == [("FLTMODE2", 5)]


def test_both_file_formats_give_the_same_values(tmp_path):
    comma, space = tmp_path / "a.param", tmp_path / "b.param"
    comma.write_text("# note\nRC5_OPTION,153\nQ_ENABLE,1\n", encoding="utf-8-sig")
    space.write_text("RC5_OPTION 153\r\nQ_ENABLE       1.000000 # VTOL\r\n", encoding="utf-8")
    assert check_params.read_params(comma) == check_params.read_params(space) == {"RC5_OPTION": 153, "Q_ENABLE": 1}


@pytest.mark.parametrize("text", ["RC5_OPTION", "RC5_OPTION,arm", "RC5_OPTION,nan", "A,1\nA,2", "RC5_OPTION,1"])
def test_unclear_or_partial_file_stops_the_check(tmp_path, text, capsys):
    path = tmp_path / "bad.param"
    path.write_text(text, encoding="utf-8")
    assert check_params.main([str(path)]) == 2
    assert "error:" in capsys.readouterr().err


def test_changes_file_corrects_the_aircraft_and_leaves_decisions_out(tmp_path):
    params = standard_params("quadplane") | {"FLTMODE_CH": 6, "FLTMODE1": 17, "RC13_OPTION": 163}
    source, changes = tmp_path / "vtol.param", tmp_path / "changes.param"
    source.write_text("".join(f"{name},{value}\n" for name, value in params.items()), encoding="utf-8")
    assert check_params.main([str(source), "--changes", str(changes)]) == 1
    fixes = check_params.read_params(changes)
    assert fixes == {"FLTMODE_CH": 8, "FLTMODE1": 21}
    assert names(params | fixes) == [("RC13_OPTION", None)]
    with pytest.raises(SystemExit):
        check_params.main([str(source), "--changes", str(changes)])


def test_guide_shows_the_same_mapping():
    guide = (ROOT / "docs/control-mapping.md").read_text(encoding="utf-8")
    rows = [
        [cell.strip() for cell in line.strip("|").split("|")] for line in guide.splitlines() if line.startswith("|")
    ]
    for mode in STANDARD["modes"]:
        row = next(row for row in rows if row[:2] == [str(mode["slot"]), mode["function"]])
        numbers = [int(re.search(r"\((\d+)\)", cell)[1]) for cell in row[2:5]]
        assert numbers == [mode["copter"], mode["quadplane"], mode["plane"]]
    for switch in STANDARD["switches"]:
        assert any(row[:3] == [str(switch["channel"]), switch["function"], str(switch["option"])] for row in rows)
