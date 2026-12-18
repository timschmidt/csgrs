#!/usr/bin/env python3
"""Retain alternating Criterion runs of two existing benchmark executables.

This compares selected workloads. It preserves Criterion samples and estimates;
it does not add exact-output assertions to the benchmark being executed.
"""

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import statistics
import subprocess

from probe_support import affinity, execution_metadata, fingerprints, save_report


def positive(value):
    """Accept finite, strictly positive JSON numbers, excluding booleans."""
    return type(value) in (int, float) and math.isfinite(value) and value > 0


def measurements(directory):
    """Require one complete Criterion record per distinct workload and check its mean."""
    rows = []
    seen = set()
    records = {p.parent for p in directory.glob("criterion/**/new/*.json")}
    for record in sorted(records):
        identity = json.loads((record / "benchmark.json").read_text())
        name = identity["full_id"]
        if not isinstance(name, str) or not name.strip() or name in seen:
            raise ValueError(f"invalid or duplicate workload in {record}")
        seen.add(name)
        sample = json.loads((record / "sample.json").read_text())
        iterations, times = sample["iters"], sample["times"]
        # Criterion groups can override --sample-size, down to ten observations.
        if (not isinstance(iterations, list) or not isinstance(times, list)
                or len(iterations) < 10 or len(iterations) != len(times)
                or not all(positive(n) and n == int(n) for n in iterations)
                or not all(positive(t) for t in times)):
            raise ValueError(f"invalid sample in {record}")
        estimates = json.loads((record / "estimates.json").read_text())
        mean = estimates["mean"]["point_estimate"]
        # Criterion averages per-observation ratios. Allow floating-point summation error.
        observed = statistics.fmean(t / n for t, n in zip(times, iterations))
        if not positive(mean) or not math.isclose(mean, observed, rel_tol=1e-12):
            raise ValueError(f"invalid or inconsistent mean in {record}")
        rows.append({"workload": name, "mean_ns": mean, "sample_size": len(times)})
    if not rows:
        raise RuntimeError(f"no benchmark measurements in {directory}")
    return rows


def main():
    """Run alternating pairs and publish a report only after all workloads agree."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("candidate", type=Path)
    parser.add_argument("filter")
    parser.add_argument("output", type=Path)
    parser.add_argument("--pairs", type=int, default=5)
    args = parser.parse_args()
    if args.pairs <= 0:
        parser.error("pairs must be positive")
    programs = {"before": args.baseline.resolve(), "after": args.candidate.resolve()}
    args.output.mkdir(parents=True, exist_ok=False)
    cpu, pin_cpu = affinity()
    initial = fingerprints(programs)
    settings = [args.filter, "--bench", "--sample-size", "30", "--warm-up-time", "0.2", "--measurement-time", "0.5", "--noplot"]
    rows = []
    expected = None

    for pair in range(args.pairs):
        order = ["before", "after"] if pair % 2 == 0 else ["after", "before"]
        for implementation in order:
            directory = args.output / f"{pair:02d}-{implementation}"
            directory.mkdir()
            with (directory / "process.log").open("x") as stream:
                subprocess.run(
                    [str(programs[implementation]), *settings],
                    env=dict(os.environ, CRITERION_HOME=str((directory / "criterion").resolve()), HYPERSOLVE_SKIP_BENCHMARK_REPORTS="1"),
                    stdout=stream, stderr=subprocess.STDOUT, check=True,
                    preexec_fn=pin_cpu,
                )
            measured = measurements(directory)
            selection = [(item["workload"], item["sample_size"]) for item in measured]
            if expected is None:
                expected = selection
            if selection != expected:
                raise RuntimeError(f"workload selection or sample size changed in {directory}")
            rows.extend(dict(item, pair=pair, implementation=implementation) for item in measured)
            print(f"Completed {pair + 1}/{args.pairs}: {implementation}", flush=True)

    summary = {}
    for name, _ in expected:
        medians = {implementation: statistics.median(
            row["mean_ns"] for row in rows if row["workload"] == name and row["implementation"] == implementation
        ) for implementation in programs}
        medians["change_percent"] = (medians["after"] / medians["before"] - 1) * 100
        summary[name] = medians
    metadata = {
        "scope": "Selected Criterion workloads; median of each process's mean estimate, in nanoseconds.",
        "limitations": "Existing benchmark setup assertions only; exact-output tests are separate. No statistical guarantee or full-suite conclusion follows from these process medians.",
        "pairs": args.pairs,
        "arguments": settings,
        **execution_metadata(programs, initial, cpu),
        "measurements": rows,
        "median_ns_per_operation": summary,
        "files": {str(path.relative_to(args.output)): hashlib.sha256(path.read_bytes()).hexdigest() for path in sorted(args.output.rglob("*")) if path.is_file()},
    }
    save_report(args.output / "manifest.json", metadata)
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
