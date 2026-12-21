# SPDX-License-Identifier: Apache-2.0
"""Compare ArduPilot .param files with the team control mapping in control_mapping.json.

check_params.py aircraft.param [more.param ...]      list the differences; exit 1 if there are any
check_params.py aircraft.param --changes fix.param   also write only the values to change, for Mission Planner to load
It reads and writes files only. It never connects to an aircraft.
"""

import argparse
import json
import math
import re
import sys
from pathlib import Path
from typing import NamedTuple

STANDARD = Path(__file__).with_name("control_mapping.json")
CHANNELS = range(1, 17)
LINE = re.compile(r"([A-Z][A-Z0-9_]*)(?:\s*,\s*|\s+)([^\s,]+)")


class Difference(NamedTuple):
    name: str
    found: float | None
    expected: int | None  # None: a person must decide the value
    reason: str


def read_params(path):
    """Read Mission Planner (NAME,VALUE) and MAVProxy (NAME VALUE) files. A line that is not clear is an error."""
    params = {}
    for number, line in enumerate(Path(path).read_text(encoding="utf-8-sig").splitlines(), 1):
        line = line.split("#")[0].strip()
        if not line:
            continue
        match = LINE.fullmatch(line)
        try:
            value = float(match[2]) if match else math.nan
        except ValueError:
            value = math.nan
        if not math.isfinite(value):
            raise ValueError(f"{path}:{number}: not a parameter line: {line}")
        if match[1] in params:
            raise ValueError(f"{path}:{number}: {match[1]} is in the file two times")
        params[match[1]] = value
    return params


def vehicle(params):
    if "FLTMODE1" in params and "Q_ENABLE" in params:
        return "quadplane" if params["Q_ENABLE"] else "plane"
    if "FLTMODE1" in params and "FRAME_CLASS" in params:
        return "copter"
    raise ValueError("not a full Copter or Plane parameter file (it needs FLTMODE1, and Q_ENABLE or FRAME_CLASS)")


def compare(params, standard):
    kind, differences = vehicle(params), []

    def expect(name, value, reason):
        if params.get(name) != value:
            differences.append(Difference(name, params.get(name), value, reason))

    for name, channel in standard["sticks"].items():
        expect(name, channel, "stick channel")
    for channel in standard["not_reversed"]:
        expect(f"RC{channel}_REVERSED", 0, "set the stick direction in the transmitter")
    expect("FLTMODE_CH", standard["mode_channel"], "flight mode channel")
    for mode in standard["modes"]:
        expect(f"FLTMODE{mode['slot']}", mode[kind], f"flight mode button {mode['slot']}: {mode['function']}")
    if kind == "quadplane":
        # RTL lands in one of two ways. ArduPilot refuses to arm when both are set.
        by_rotors, by_mission = params.get("Q_RTL_MODE", 0), params.get("RTL_AUTOLAND", 0)
        if not (by_rotors in (1, 2, 3) and by_mission == 0 or by_rotors == 0 and by_mission in (1, 2)):
            reason = "RTL must land: set Q_RTL_MODE to 1, 2 or 3, or set RTL_AUTOLAND to 1 or 2, but not the two"
            differences.append(Difference("Q_RTL_MODE", params.get("Q_RTL_MODE"), None, reason))

    switches = {switch["channel"]: switch for switch in standard["switches"]}
    home = {switch["option"]: switch for switch in standard["switches"]}
    # Sticks and flight modes must have no second function on the same channel.
    busy = {*standard["sticks"].values(), standard["mode_channel"]}
    used = {}
    for channel in CHANNELS:
        name = f"RC{channel}_OPTION"
        option = params.get(name, 0)
        if channel in switches and switches[channel]["required"]:
            expect(name, switches[channel]["option"], switches[channel]["function"])
        elif channel in busy and option:
            differences.append(Difference(name, option, 0, "channel is for the sticks or the flight mode"))
        elif option in home and home[option]["channel"] != channel:
            wanted = home[option]
            differences.append(
                Difference(name, option, None, f"{wanted['function']} belongs on channel {wanted['channel']}")
            )
        elif channel in switches and option not in (0, switches[channel]["option"]):
            differences.append(
                Difference(name, option, None, f"channel {channel} is kept for: {switches[channel]['function']}")
            )
        elif option and option in used:
            differences.append(Difference(name, option, None, f"same function as RC{used[option]}_OPTION"))
        elif option:
            used[option] = channel
    return differences


def report(path, kind, differences):
    print(f"{path} ({kind}): {'follows the standard' if not differences else f'{len(differences)} difference(s)'}")
    for item in differences:
        found = "missing" if item.found is None else f"{item.found:g}"
        expected = "decide" if item.expected is None else item.expected
        print(f"  {item.name}: {found} -> {expected}  ({item.reason})")


def main(arguments=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("files", nargs="+", type=Path)
    parser.add_argument("--changes", type=Path, help="write the values to change to this new file (one input file)")
    options = parser.parse_args(arguments)
    if options.changes and (len(options.files) != 1 or options.changes.exists()):
        parser.error("--changes needs one input file and a file name that does not exist")
    standard = json.loads(STANDARD.read_text(encoding="utf-8"))
    different = False
    for path in options.files:
        try:
            params = read_params(path)
            differences = compare(params, standard)
            kind = vehicle(params)
        except (OSError, ValueError) as error:
            print(f"error: {error}", file=sys.stderr)
            return 2
        report(path, kind, differences)
        different |= bool(differences)
    if options.changes:
        lines = [f"{item.name},{item.expected}\n" for item in differences if item.expected is not None]
        if not lines:
            print("There is no value to write.")
            return int(different)
        try:
            options.changes.write_text("".join(lines), encoding="utf-8")
        except OSError as error:
            print(f"error: {error}", file=sys.stderr)
            return 2
        print(f"Wrote {len(lines)} value(s) to {options.changes}. Review them before you load the file.")
    return int(different)


if __name__ == "__main__":
    sys.exit(main())
