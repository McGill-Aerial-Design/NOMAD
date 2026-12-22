# SPDX-License-Identifier: Apache-2.0
"""Compares quiet machines with machines as they are now. A run with no usable result never counts as a pass."""

import argparse
import json
import sys
from collections import Counter, defaultdict
from datetime import datetime
from pathlib import Path
from statistics import median

sys.path.insert(0, str(Path(__file__).parents[1]))
from soak_report import FAIL, failed_gates, read_text

GROUPS = ("quiet", "now")
LIMITS = (100, 300, 500)
KINDS = {
    "disk": "system drive (C:)",
    "second": "drive of the workspace (D:)",
    "program": "whole program",
    "UI": "UI thread, aircraft connected",
}


def parse(text):
    """Return the SOAK lines of one video log, or None if the witness did not measure all of it."""
    gaps, uses, witness = [], [], None
    for line in text.splitlines():
        part = line.rstrip().split("\t")
        if part[0] != "SOAK":
            continue
        if part[1] == "witness":
            witness = part[2]
        elif part[1] == "gap":
            start, ms, program, disk, pages, ran, aircraft, sleeps = map(int, part[3:11])
            # Some stops are on purpose: the test sleeps or calculates on the UI thread, or suspends the program.
            wanted = sleeps or ran * 2 >= ms or not aircraft if part[2] == "UI" else "3 s parent suspension" in part[11]
            if not wanted:
                gaps.append({"kind": part[2], "start": start, "ms": ms, "pages": pages, "case": part[11]})
        elif part[1] == "use":
            faults, read, written = map(int, part[5:8])
            uses.append({"start": int(part[2]), "end": int(part[3]), "name": part[4], "mb": read + written})
    return {"gaps": gaps, "uses": uses} if witness == "1" else None


def count(run, kind, limit):
    return sum(gap["kind"] == kind and gap["ms"] > limit for gap in run["gaps"])


def lower(quiet, now):
    """The part of all pairs (one quiet run, one run as now) in which the quiet run has the smaller number."""
    if not quiet or not now:
        return "-"
    pairs = [(a < b) + (a == b) / 2 for a in quiet for b in now]
    return f"{100 * sum(pairs) / len(pairs):.0f} %"


def compare(text, runs, value):
    quiet, now = ([value(run) for run in runs if run["group"] == group] for group in GROUPS)
    cells = [f"{median(values):.0f} ({sum(values)})" if values else "-" for values in (quiet, now)]
    return f"| {text} | {cells[0]} | {cells[1]} | {lower(quiet, now)} |"


def seconds(step):
    if not step.get("started_at") or not step.get("completed_at"):
        return None
    start, end = (datetime.fromisoformat(step[key].replace("Z", "+00:00")) for key in ("started_at", "completed_at"))
    return (end - start).total_seconds()


def durations(jobs):
    times = {group: defaultdict(list) for group in GROUPS}
    for job in jobs:
        group = next((name for name in GROUPS if job["name"].endswith(f"({name})")), None)
        if group is None:
            continue
        for step in [{**job, "name": "Complete job"}, *(job.get("steps") or [])]:
            if step.get("conclusion") in ("success", "failure") and seconds(step) is not None:
                times[group][step["name"]].append(seconds(step))
    names = dict.fromkeys(name for group in GROUPS for name in times[group])
    for name in names:
        quiet, now = (times[group][name] for group in GROUPS)
        if max(quiet + now) >= 5:
            cells = [f"{median(values):.0f} ({max(values):.0f})" if values else "-" for values in (quiet, now)]
            yield f"| {name} | {cells[0]} | {cells[1]} | {lower(quiet, now)} |"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("jobs", type=Path, help="One job of the GitHub API on each line")
    parser.add_argument("--runs", type=json.loads, required=True)
    options = parser.parse_args()
    runs, missing, rows = [], 0, []
    for number in options.runs:
        group = "quiet" if number % 2 else "now"
        folders = sorted(options.folder.glob(f"soak-{number}-attempt-*")) or [None]
        for folder in folders:
            failed = failed_gates(folder / "result.json") if folder else None
            log = folder / "video.log" if folder else None
            text = read_text(log) if log and log.is_file() else ""
            cases = [case for case, role in FAIL.findall(text) if role == "primary"]
            run = parse(text)
            if failed is None or run is None:
                missing += 1
                rows.append(f"| {number} | {group} | no complete result {'; '.join(cases)} | | | | | |")
                continue
            facts = folder / "facts.json"
            run |= {"group": group, "failed": bool(failed or cases), "cases": cases or failed}
            run["names"] = {use["name"] for use in run["uses"]}
            run["facts"] = json.loads(read_text(facts)) if facts.is_file() else {}
            runs.append(run)
            longest = [max([gap["ms"] for gap in run["gaps"] if gap["kind"] == kind] or [0]) for kind in KINDS]
            update = "yes" if any("UpdatePlatform" in name for name in run["names"]) else ""
            result = "FAIL: " + "; ".join(run["cases"]) if run["failed"] else "pass"
            rows.append(f"| {number} | {group} | {result} | {' | '.join(map(str, longest))} | {update} |")

    print("## Quiet machine (odd runs) and machine as now (even runs)\n")
    print("| group | runs with a result | failed runs |\n|---|---|---|")
    for group in GROUPS:
        mine = [run for run in runs if run["group"] == group]
        print(f"| {group} | {len(mine)} | {sum(run['failed'] for run in mine)} |")
    print(f"\nRuns with no complete result: {missing}.")
    print("\n### Stops: median of a run (sum of the group)\n")
    print("Stops on purpose are not here. `lower` is the part of all pairs in which the quiet run has less: 50 % is")
    print("no difference. With 10 and 10 runs, chance gives 77 % or more in less than 5 of 100 soaks.\n")
    print("| stop | quiet | now | lower |\n|---|---|---|---|")
    for kind, text in KINDS.items():
        for limit in LIMITS:
            print(compare(f"{text}, over {limit} ms", runs, lambda run, k=kind, ms=limit: count(run, k, ms)))
    print(
        compare(
            "UI, all time over 300 ms, in ms",
            runs,
            lambda run: sum(gap["ms"] for gap in run["gaps"] if gap["kind"] == "UI" and gap["ms"] > 300),
        )
    )
    print(
        "\n- Drop the move of the temporary files if `lower` is less than 77 % for the stops of C: over 100 ms and also"
    )
    print("  for the UI time over 300 ms, or if D: stops more in the quiet runs than C: in the others (over 300 ms).")
    print(
        "- Drop the change of TrustedInstaller if TiWorker.exe is in as many quiet runs as other runs, or if it has no"
    )
    print("  stops in the runs as now.")
    print("- Failed runs alone decide nothing: 10 and 10 runs cannot show a change from 10 % to 0 %.")
    print("\n### Programs that used a disk\n")
    print("`with stops` counts the stops of the program or the UI over 300 ms in the same seconds.\n")
    print("| program | quiet: runs, median MB, with stops | now: runs, median MB, with stops |\n|---|---|---|")
    stops = Counter()
    for run in runs:
        for gap in run["gaps"]:
            if gap["kind"] in ("program", "UI") and gap["ms"] > 300:
                near = {
                    use["name"]
                    for use in run["uses"]
                    if use["start"] < gap["start"] + gap["ms"] and use["end"] > gap["start"]
                }
                stops.update((run["group"], name) for name in near or {"(none)"})
    names = Counter(name for run in runs for name in run["names"])
    for name in [*(name for name, _ in names.most_common(25)), "(none)"]:
        cells = []
        for group in GROUPS:
            used = [
                sum(use["mb"] for use in run["uses"] if use["name"] == name)
                for run in runs
                if run["group"] == group and name in run["names"]
            ]
            cells.append(
                f"{len(used)}, {median(used):.0f}, {stops[group, name]}" if used else f"0, 0, {stops[group, name]}"
            )
        print(f"| {name} | {cells[0]} | {cells[1]} |")
    print("\n### Time of each step in s: median (longest)\n\n| step | quiet | now | lower |\n|---|---|---|---|")
    jobs = [json.loads(line) for line in options.jobs.read_text(encoding="utf-8").splitlines() if line.strip()]
    print("\n".join(durations(jobs)))
    print("\n### Runs: longest stop in ms\n\n| run | group | result | C: | D: | program | UI | Defender update |")
    print("|---|---|---|---|---|---|---|---|")
    print("\n".join(rows))
    print("\n### Machines\n")
    facts = Counter((run["group"], json.dumps(run["facts"], sort_keys=True)) for run in runs)
    print("\n".join(f"- {number} x {group}: `{text}`" for (group, text), number in sorted(facts.items())))
    return 1 if missing else 0


if __name__ == "__main__":
    sys.exit(main())
