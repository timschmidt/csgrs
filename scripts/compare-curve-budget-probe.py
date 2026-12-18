#!/usr/bin/env python3
"""Pair two bezier_algebraic_parameter executables and verify their reported evidence.

This probe measures the unbudgeted hot paths. Its checksums/counters do not
replace exact-output tests, allocation evidence, or the competitive suite.
"""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import re
import statistics
import subprocess

from probe_support import affinity, execution_metadata, fingerprints, save_report


ROW = re.compile(
    r"(?P<name>\w+): (?P<iterations>\d+) iterations in "
    r"(?P<elapsed>[0-9.]+)(?P<unit>ns|µs|ms|s) \([^\n]+?/iter\), (?P<evidence>.+)"
)
NANOSECONDS = {"ns": 1, "µs": 1_000, "ms": 1_000_000, "s": 1_000_000_000}


def parse(output):
    """Read distinct timed workloads and retain the exact counter text for comparison."""
    rows = []
    names = set()
    for line in output.splitlines():
        match = ROW.fullmatch(line)
        if match is None or match["name"] in names:
            raise ValueError(f"unexpected or duplicate benchmark row: {line!r}")
        names.add(match["name"])
        iterations = int(match["iterations"])
        elapsed = float(match["elapsed"]) * NANOSECONDS[match["unit"]]
        if not iterations or not math.isfinite(elapsed) or elapsed <= 0 or not match["evidence"].strip():
            raise ValueError(f"invalid measurement: {line!r}")
        rows.append({
            "workload": match["name"],
            "iterations": iterations,
            "elapsed_ns": elapsed,
            "evidence": match["evidence"],
        })
    if not rows:
        raise ValueError("benchmark produced no workload rows")
    return rows


def main():
    """Run alternating pairs and publish a report only after all workloads agree."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("candidate", type=Path)
    parser.add_argument("output", type=Path, help="new or empty results directory")
    parser.add_argument("--samples", type=int, default=11)
    parser.add_argument("--warmup", type=int, default=2)
    args = parser.parse_args()
    if args.samples <= 0 or args.warmup < 0:
        parser.error("samples must be positive and warmup nonnegative")
    programs = {"before": args.baseline.resolve(), "after": args.candidate.resolve()}
    args.output.mkdir(parents=True, exist_ok=True)
    if any(args.output.iterdir()):
        parser.error(f"refusing to reuse nonempty results directory {args.output}")
    cpu, pin_cpu = affinity()
    initial = fingerprints(programs)

    expected = None
    rows = []
    raw = []
    for pair in range(args.warmup + args.samples):
        order = ["before", "after"] if pair % 2 == 0 else ["after", "before"]
        for implementation in order:
            output = subprocess.check_output(
                [str(programs[implementation])],
                preexec_fn=pin_cpu,
            )
            filename = f"{pair:02d}-{implementation}.log"
            with (args.output / filename).open("xb") as stream:
                stream.write(output)
            raw.append({"log": filename, "sha256": hashlib.sha256(output).hexdigest()})
            measured = parse(output.decode("utf-8"))
            evidence = [(row["workload"], row["iterations"], row["evidence"]) for row in measured]
            if expected is None:
                expected = evidence
            if evidence != expected:
                raise RuntimeError(f"workload or reported evidence changed in {filename}")
            if pair >= args.warmup:
                rows.extend(dict(row, implementation=implementation, sample=pair-args.warmup) for row in measured)

    with (args.output / "samples.csv").open("x", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    medians = {}
    for workload, _, _ in expected:
        values = {}
        for implementation in programs:
            values[implementation] = statistics.median(
                row["elapsed_ns"] / row["iterations"] for row in rows
                if row["implementation"] == implementation and row["workload"] == workload
            )
        values["change_percent"] = (values["after"] / values["before"] - 1) * 100
        medians[workload] = values
    metadata = {
        "scope": "Existing unbudgeted curve parameter benchmark; all reported counts and evidence must match.",
        "limitations": "No active-budget throughput, allocator, full serialized geometry, or competitive-library comparison is claimed.",
        "warmup_pairs": args.warmup,
        "sample_pairs": args.samples,
        **execution_metadata(programs, initial, cpu),
        "reported_evidence": expected,
        "median_ns_per_operation": medians,
        "raw_logs": raw,
    }
    save_report(args.output / "manifest.json", metadata)
    print(json.dumps(medians, indent=2))


if __name__ == "__main__":
    main()
