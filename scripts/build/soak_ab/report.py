# SPDX-License-Identifier: Apache-2.0
"""Compares the variants of the A/B soak. A run with no result is shown and never counts as a pass."""

import json
import re
import sys
from pathlib import Path

FIRST_WINDOW_MS, LONG_UI_MS = 5000, 300


def read(path):
    data = path.read_bytes()
    text = data.decode("utf-16" if data[:2] in (b"\xff\xfe", b"\xfe\xff") else "utf-8-sig", "replace")
    found = re.findall(r"^SOAK (\{.*\})\s*$", text, re.MULTILINE)
    return json.loads(found[-1]) if found else None


def late(gaps, over):
    return [gap for gap in gaps if gap[0] >= FIRST_WINDOW_MS and gap[1] > over]


def show(gaps):
    return ", ".join(f"{gap[1]:.0f} at {gap[0] / 1000:.1f} s" for gap in gaps) or "-"


def main():
    folder, runs = Path(sys.argv[1]), int(sys.argv[2])
    names = json.loads((Path(__file__).parent / "variants.json").read_text(encoding="utf-8"))
    rows, total = [], {name: [] for name in names}
    for log in sorted(folder.rglob("run-*.log"), key=lambda path: [int(part) for part in path.stem.split("-")[1:3]]):
        _, run, position, name = log.stem.split("-")
        value = read(log)
        total[name].append(value)
        if value is None:
            rows.append(f"| {run} | {position} | {name} | no result | | | | |")
            continue
        ui, program = late(value["ui"], LONG_UI_MS), late(value["program"], 100)
        rows.append(
            f"| {run} | {position} | {name} | {'pass' if value['passed'] else 'FAIL'} | {show(ui)} | {show(program)} | "
            f"{'pool' if value['starts'] is None else value['starts']} | {value['longest_start_ms'] or '-'} |"
        )
    print("## A/B soak: obstacle pipeline latency\n")
    print(
        "| variant | results | failed | runs with a UI stop over 300 ms | runs with a program stop over 100 ms | "
        "thread starts per second | longest start ms |\n|---|---|---|---|---|---|---|"
    )
    for name, text in names.items():
        done = [value for value in total[name] if value]
        seconds = sum(value["case_ms"] for value in done) / 1000
        starts = [value["starts"] for value in done if value["starts"] is not None]
        longest = [value["longest_start_ms"] for value in done if value["longest_start_ms"] is not None]
        print(
            f"| {name}: {text['text']} | {len(done)} of {3 * runs} | {sum(not value['passed'] for value in done)} | "
            f"{sum(bool(late(value['ui'], LONG_UI_MS)) for value in done)} | "
            f"{sum(bool(late(value['program'], 100)) for value in done)} | "
            f"{f'{sum(starts) / seconds:.2f}' if starts else 'pool'} | {max(longest) if longest else '-'} |"
        )
    print("\nAll times are in ms. A stop counts from 5 s after the start of the case.\n")
    print("| run | place | variant | result | UI stops | program stops | thread starts | longest start ms |")
    print("|---|---|---|---|---|---|---|---|")
    print("\n".join(rows))
    return 0


if __name__ == "__main__":
    sys.exit(main())
