#!/usr/bin/env python3
"""Compare Hyperreal's fixed catalogue sections with Criterion registrations.

Pass benchmarks.md and a directory containing <suite>.list for each suite
below. Capture each executable's unfiltered --list stdout with the simple
feature enabled. To test the writer too, run the same binaries with
--bench '^$' in a scratch checkout, then repeat on its regenerated report.
The dynamic promoted workloads do not have fixed per-case catalogue rows.
"""

import argparse
from collections import Counter
from pathlib import Path
import re

SUITES = ("borrowed_ops", "float_convert", "library_perf", "numerical_micro", "scalar_micro")


def registrations(path):
    """Read complete Criterion IDs, rejecting diagnostics or a missing listing."""
    ids = Counter()
    for line in path.read_text(encoding="utf-8").splitlines():
        if not line:
            continue
        if not line.endswith(": benchmark") or "/" not in line:
            raise ValueError(f"{path}: unexpected listing line {line!r}")
        ids[line.removesuffix(": benchmark")] += 1
    if not ids:
        raise ValueError(f"{path}: empty listing")
    return ids


def check(report, listings):
    """Check each binary separately so aggregate results cannot mask missing rows."""
    for suite in SUITES:
        begin, end = (f"<!-- {tag} {suite} -->" for tag in ("BEGIN", "END"))
        if report.count(begin) != 1 or report.count(end) != 1 or report.index(begin) >= report.index(end):
            yield f"{suite}: expected one ordered pair of section markers"
            continue
        section = report.split(begin)[1].split(end)[0]
        actual = Counter(re.findall(r"^\| `([^`\n]+)` \|", section, re.MULTILINE))
        expected = registrations(listings / f"{suite}.list")
        for name in sorted(expected.keys() | actual.keys()):
            if expected[name] != 1 or actual[name] != 1:
                yield f"{suite}: {name} registered {expected[name]} times, documented {actual[name]} times"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("report", type=Path)
    parser.add_argument("listings", type=Path)
    args = parser.parse_args()
    errors = list(check(args.report.read_text(encoding="utf-8"), args.listings))
    if errors:
        raise SystemExit("\n".join(errors))
