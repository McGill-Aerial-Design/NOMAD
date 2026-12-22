# SPDX-License-Identifier: Apache-2.0
"""Puts the counters of the A/B soak into one variant tree. The case and its limits stay as they are."""

import shutil
import sys
from pathlib import Path

HERE = Path(__file__).parent


def insert(path, anchor, text):
    source = path.read_text(encoding="utf-8")
    if source.count(anchor) != 1:
        raise SystemExit(f"{path.name}: the anchor occurs {source.count(anchor)} times: {anchor!r}")
    path.write_text(source.replace(anchor, anchor + text), encoding="utf-8")


tests = Path(sys.argv[1]) / "mission_planner/tests/video"
shutil.copy(HERE / "SoakProbe.cs", tests)
insert(
    tests / "VideoLifetimeTests.Latency.cs",
    'var follow = GetField<TargetFollowController>(player, "_flightFollow");',
    "\n                SoakProbe.Watch(follow);",
)
insert(
    tests / "VideoLifetimeTests.cs",
    "Console.WriteLine(_stalls.Summary());",
    '\n        Console.WriteLine("SOAK " + _stalls.Soak(_failed.Count == 0 && _passed == 1));',
)
insert(
    tests / "StallWitness.cs",
    "    private static double ToMs(long ticks) => ticks * 1000.0 / Stopwatch.Frequency;",
    """

    // Each gap: ms from the start of the case, its length, the part in which the whole program stopped, pages from the
    // disk and the part with a disk stop.
    // UI and program gaps only while the aircraft is connected: the cleanup after the case blocks the UI on purpose.
    internal string Soak(bool passed)
    {
        lock (_gate)
        {
            long start = _cases[0].Start;
            string Gaps(string kind, int over) => "[" + string.Join(",", _gaps.Where(gap => gap.Kind == kind &&
                gap.Ms > over && gap.End > start && (gap.Aircraft || kind == "disk")).OrderBy(gap => gap.Start)
                .Select(gap => "[" + SoakProbe.Offset(gap.Start, start) + "," + SoakProbe.Number(gap.Ms) + "," +
                SoakProbe.Number(Within("program", gap)) + "," + unchecked(gap.After.DiskPages - gap.Before.DiskPages) +
                "," + SoakProbe.Number(Within("disk", gap)) + "]")) + "]";
            return "{\\"passed\\":" + (passed ? "true" : "false") +
                ",\\"case_ms\\":" + SoakProbe.Offset(_uiLast.Ticks, start) +
                ",\\"gc0\\":" + (_uiLast.Gen0 - _first.Gen0) + "," + SoakProbe.Json(start) +
                ",\\"ui\\":" + Gaps("UI", GapMs) +
                ",\\"program\\":" + Gaps("program", GapMs) + ",\\"disk\\":" + Gaps("disk", GapMs) + "}";
        }
    }""",
)
