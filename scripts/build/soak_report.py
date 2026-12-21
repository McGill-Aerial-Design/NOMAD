# SPDX-License-Identifier: Apache-2.0
"""Count how often each gate and case failed in a soak run. Exit 1 unless every requested run passed."""

import argparse
import json
import re
from collections import Counter
from pathlib import Path

FAIL = re.compile(r"FAIL: (?P<case>.+?) \((?P<role>primary|after primary failure), after \d+ ms\)")


def read_text(path):
    data = path.read_bytes()
    return data.decode("utf-16" if data[:2] in (b"\xff\xfe", b"\xfe\xff") else "utf-8-sig", errors="replace")


def summarize(folder, runs):
    """Return (markdown, passed) for the soak-<n> folders of the requested runs."""
    clean, missing, gates, primary, later = 0, [], Counter(), Counter(), Counter()
    for run in runs:
        result = folder / f"soak-{run}" / "result.json"
        if not result.is_file():
            missing.append(run)
            continue
        failed = json.loads(read_text(result))["failed"]
        gates.update(failed)
        clean += not failed
        video = result.with_name("video.log")
        for match in FAIL.finditer(read_text(video)) if video.is_file() else ():
            (primary if match["role"] == "primary" else later)[match["case"]] += 1
    lines = ["## Soak result", "", f"Clean runs: {clean}/{len(runs)}. Runs with no result: {len(missing)}", ""]
    lines += ["| Failed gate or case | Runs |", "|---|---|"]
    lines += [f"| gate: {name} | {count} |" for name, count in gates.most_common()]
    lines += [f"| {name} | {count} |" for name, count in primary.most_common()]
    lines += [f"| {name} (after another failure) | {count} |" for name, count in later.most_common()]
    return "\n".join(lines), clean == len(runs)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--runs", type=json.loads, required=True, help="JSON list of run numbers")
    options = parser.parse_args()
    text, passed = summarize(options.folder, options.runs)
    print(text)
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
