#!/usr/bin/env python3
"""Check or rebuild the historical Voxelis tables from the original Criterion intervals."""

import argparse
from decimal import Decimal
from pathlib import Path
import re


DOCS = Path(__file__).resolve().parents[1] / "crates/hypervoxel/docs"
"""Location of the archived log and its derived report."""

SIDES = (8, 16, 32, 64)
"""Finest grid widths represented in this archive."""

PICOSECONDS = {"ps": 1, "ns": 1000, "µs": 10**6, "ms": 10**9}
"""Unit factors for comparisons across Criterion display scales."""


def duration(text):
    """Convert a printed time to picoseconds without rounding its decimal digits."""
    value, unit = text.split()
    return Decimal(value) * PICOSECONDS[unit]


def estimates(raw):
    """Keep each middle estimate with its original units and validate its interval."""
    rows = {}
    for block in re.findall(r"```accesslog\n(.*?)\n```", raw, re.S):
        for entry in re.split(r"\n(?=voxtree_)", block):
            label, interval = entry.split("time:")
            key = label.strip().removeprefix("voxtree_")
            if key in rows:
                raise ValueError(f"duplicate measurement {key}")
            interval = interval.strip()
            if not (interval.startswith("[") and interval.endswith("]")):
                raise ValueError(f"malformed interval for {key}")
            fields = interval[1:-1].split()
            low, mid, high = (" ".join(fields[i:i+2]) for i in range(0, len(fields), 2))
            if not 0 < duration(low) <= duration(mid) <= duration(high):
                raise ValueError(f"inconsistent interval for {key}")
            rows[key] = mid
    if len(rows) != 289 or raw.count("time:") != len(rows):
        raise ValueError("expected all 289 historical VoxTree measurements")
    return rows


def ratio(first, second):
    """Divide the recorded estimates and round only the displayed ratio to four significant digits."""
    value = duration(first) / duration(second)
    return format(round(value, 3 - value.adjusted()).normalize(), "f")


def render(rows):
    """Cover every recorded operation, requiring complete write pairs and LOD series."""
    lines = [
        "# Historical VoxTree timings",
        "",
        "Each time is the middle estimate from the [archived intervals](benches-raw.md).",
        "Ratios use the original units and are rounded to four significant digits.",
        "See the [workload changes](benches.md#reproducing-the-workloads) before",
        "comparing runs. These ratios describe the recorded work only.",
        "",
        "## Writes",
        "",
        "The last column divides direct time by batch time. Values above one",
        "mean the batch row took less time. Preparing a reusable batch and",
        "applying it are separate costs. The old random edits also differed",
        "between paths.",
        "",
        "| Operation | Side | Single | Batch | Single / batch |",
        "| --- | ---: | ---: | ---: | ---: |",
    ]
    remaining = rows.copy()
    names = list(dict.fromkeys(key.split("/")[0] for key in rows))
    writes = [name for name in names if name.startswith(("set_", "fill"))]
    for name in writes:
        for side in SIDES:
            direct = remaining.pop(f"{name}/{side}/single")
            batch = remaining.pop(f"{name}/{side}/batch")
            lines.append(f"| `{name}` | {side}³ | {direct} | {batch} | {ratio(direct, batch)} |")

    lines.extend([
        "",
        "## Batch scaling and material patterns",
        "",
        "The first ratio compares batch times at two grid sizes. Increasing",
        "the side from 8 to 64 multiplies the cell count by 512. The second",
        "ratio compares each 32³ batch with the 32³ uniform edit loop.",
        "Timing alone cannot establish node sharing or asymptotic complexity.",
        "",
        "| Operation | 64³ / 8³ | 32³ / uniform |",
        "| --- | ---: | ---: |",
    ])
    for name in writes:
        scale = ratio(rows[f"{name}/64/batch"], rows[f"{name}/8/batch"])
        relative = ratio(rows[f"{name}/32/batch"], rows["set_uniform/32/batch"])
        lines.append(f"| `{name}` | {scale} | {relative} |")

    lines.extend([
        "",
        "## Reads and clears",
        "",
        "| Operation | 8³ | 16³ | 32³ | 64³ | 64³ / 8³ |",
        "| --- | ---: | ---: | ---: | ---: | ---: |",
    ])
    for name in names:
        if name.startswith(("get_", "clear_")):
            times = [remaining.pop(f"{name}/{side}") for side in SIDES]
            lines.append(f"| `{name}` | {' | '.join(times)} | {ratio(times[-1], times[0])} |")

    lines.extend(["", "## Operations without a size label", ""])
    for name in names:
        if name in rows:
            lines.append(f"- `{name}` took {remaining.pop(name)}.")

    lines.extend([
        "",
        "## Level of detail",
        "",
        "For each original grid, divide the full-resolution time by the time",
        "at the indicated level. Coarser levels produce different outputs.",
        "Each step divides the dense cell count by eight. The number of",
        "mesh faces and elapsed time need not follow that ratio.",
    ])
    for name in names:
        if name.startswith(("to_vec_", "naive_mesh_")):
            lines.extend(["", f"### `{name}`", "",
                          "| Side | LOD | Time | LOD 0 / time |", "| ---: | ---: | ---: | ---: |"])
            for depth, side in enumerate(SIDES, start=3):
                base = rows[f"{name}/{side}/LOD_0"]
                for lod in range(depth):
                    time = remaining.pop(f"{name}/{side}/LOD_{lod}")
                    lines.append(f"| {side}³ | {lod} | {time} | {ratio(base, time)} |")
    if remaining:
        raise ValueError(f"unreported measurements: {sorted(remaining)}")
    return "\n".join(lines) + "\n"


def main():
    """Fail on stale checked-in tables unless regeneration was explicitly requested."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--write", action="store_true", help="replace the derived Markdown tables")
    args = parser.parse_args()
    report = DOCS / "benches-tables.md"
    expected = render(estimates((DOCS / "benches-raw.md").read_text(encoding="utf-8")))
    if args.write:
        report.write_text(expected, encoding="utf-8")
    elif report.read_text(encoding="utf-8") != expected:
        raise SystemExit("stale Voxelis tables, run python3 scripts/voxelis_benchmarks.py --write")


if __name__ == "__main__":
    main()
