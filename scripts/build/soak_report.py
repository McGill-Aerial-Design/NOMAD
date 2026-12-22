# SPDX-License-Identifier: Apache-2.0
"""Count how often each gate and case failed in a soak run. Exit 1 unless every requested run passed."""

import argparse
import json
import re
from collections import Counter
from pathlib import Path

FAIL = re.compile(r"^FAIL: (?P<case>.+?) \((?P<role>primary|after primary failure), after \d+ ms\)\s*$", re.MULTILINE)
STALLS = re.compile(r"^Stalls: (.+?)\s*$", re.MULTILINE)


def read_text(path):
    data = path.read_bytes()
    return data.decode("utf-16" if data[:2] in (b"\xff\xfe", b"\xfe\xff") else "utf-8-sig", errors="replace")


def failed_gates(path):
    """Return the failed gates of one run, or None when the run left no usable result."""
    try:
        failed = json.loads(read_text(path))["failed"]
    except (OSError, ValueError, KeyError, TypeError):
        return None
    return failed if isinstance(failed, list) and all(isinstance(gate, str) for gate in failed) else None


def summarize(folder, runs):
    """Return (markdown, passed) for the soak-<run>-attempt-<n> folders. A run is clean only if every attempt is."""
    clean, missing, repeated, gates, primary, later = 0, [], [], Counter(), Counter(), Counter()
    stalls = []
    for run in runs:
        attempts = sorted(folder.glob(f"soak-{run}-attempt-*"))
        results = [failed_gates(attempt / "result.json") for attempt in attempts]
        if len(attempts) > 1:
            repeated.append(run)
        if not results or None in results:
            missing.append(run)
        failed = {gate for result in results for gate in result or []}
        logs = [attempt / "video.log" for attempt in attempts if (attempt / "video.log").is_file()]
        cases = {match for log in logs for match in FAIL.findall(read_text(log))}
        stalls += [f"- Run {run}: {line}" for log in logs for line in STALLS.findall(read_text(log))]
        gates.update(failed)
        primary.update(case for case, role in cases if role == "primary")
        later.update(case for case, role in cases if role != "primary")
        clean += run not in missing and not failed and not cases
    totals = f"Clean runs: {clean}/{len(runs)}. Runs with no result: {len(missing)}. "
    totals += f"Runs with more than one attempt: {len(repeated)}"
    lines = ["## Soak result", "", totals, ""]
    lines += ["| Failed gate or case | Runs |", "|---|---|"]
    lines += [f"| gate: {name} | {count} |" for name, count in gates.most_common()]
    lines += [f"| {name} | {count} |" for name, count in primary.most_common()]
    lines += [f"| {name} (after another failure) | {count} |" for name, count in later.most_common()]
    if stalls:
        lines += ["", "### Stalls that the video gate measured", "", *stalls]
    return "\n".join(lines), bool(runs) and clean == len(runs)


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
