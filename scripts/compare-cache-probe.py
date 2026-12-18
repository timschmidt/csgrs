#!/usr/bin/env python3
"""Compare warm sphere-constructor retention using two mesh_pipeline binaries.

This focused probe validates triangle counts only. Exact geometry and certainty
are covered separately by tests/solid_cache.rs; this is not a competitive suite.
"""

import argparse
import csv
import json
import os
from pathlib import Path
import re
import statistics
import subprocess

from probe_support import affinity, execution_metadata, fingerprints, save_report


def main():
    """Run alternating pairs and publish a report only after all workloads agree."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("candidate", type=Path)
    parser.add_argument("output", type=Path, help="new CSV path with a free .json sidecar")
    parser.add_argument("--samples", type=int, default=15)
    parser.add_argument("--warmup", type=int, default=2)
    parser.add_argument("--iterations", type=int, default=1_000_000)
    args = parser.parse_args()
    if args.samples <= 0 or args.warmup < 0 or args.iterations <= 0:
        parser.error("samples and iterations must be positive; warmup must be nonnegative")

    programs = {"before": args.baseline.resolve(), "after": args.candidate.resolve()}
    report = args.output.with_suffix(".json")
    if args.output == report:
        parser.error("CSV output and JSON metadata must have different paths")
    for path in (args.output, report):
        if path.exists() or path.is_symlink():
            parser.error(f"refusing to overwrite {path}")
    settings = {
        "CSGRS_CONSTRUCTION_BENCH_ITERS": str(args.iterations),
        "CSGRS_BUFFER_BENCH_ITERS": "1",
        "CSGRS_BOOLEAN_BENCH_ITERS": "0",
        "CSGRS_HULL_BENCH_ITERS": "0",
        "CSGRS_RAW_HULL_BENCH_ITERS": "0",
        "CSGRS_MINKOWSKI_BENCH_ITERS": "0",
    }
    environment = dict(os.environ, **settings)
    cpu, pin_cpu = affinity()
    initial = fingerprints(programs)
    rows = []
    for sample in range(args.warmup + args.samples):
        order = ["before", "after"] if sample % 2 == 0 else ["after", "before"]
        for name in order:
            output = subprocess.check_output(
                [str(programs[name])], env=environment, text=True,
                preexec_fn=pin_cpu,
            )
            records = [line for line in output.splitlines() if line.startswith("mesh_construction")]
            if len(records) != 1:
                raise RuntimeError(f"{name}: expected one mesh_construction row")
            match = re.fullmatch(
                r"mesh_construction iterations=(\d+) polygons=(\d+) elapsed_us=(\d+)",
                records[0],
            )
            if match is None:
                raise RuntimeError(f"{name}: malformed mesh_construction row")
            iterations, triangles, elapsed = map(int, match.groups())
            if iterations != args.iterations or triangles != 528 * iterations:
                raise RuntimeError(f"{name}: constructor workload or triangle count changed")
            if elapsed == 0:
                raise RuntimeError(f"{name}: below timer resolution, increase --iterations")
            if sample >= args.warmup:
                rows.append([name, sample - args.warmup, iterations, triangles, elapsed])

    metadata = {
        "scope": "Warm sphere(10, 24, 12) constructor probe; each process includes one cold miss.",
        "correctness": "Triangle counts only; exact row and certainty checks are separate tests.",
        "environment": settings,
        "samples": args.samples,
        "warmup_process_pairs": args.warmup,
        **execution_metadata(programs, initial, cpu),
        "median_ns_per_operation": {},
    }
    for name in programs:
        metadata["median_ns_per_operation"][name] = statistics.median(
            row[4] / row[2] * 1000 for row in rows if row[0] == name
        )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["implementation", "sample", "iterations", "triangles", "elapsed_us"])
        writer.writerows(rows)
    save_report(report, metadata)
    print(json.dumps(metadata["median_ns_per_operation"], indent=2))


if __name__ == "__main__":
    main()
