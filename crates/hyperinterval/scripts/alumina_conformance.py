#!/usr/bin/env python3
"""Check Q30 arithmetic and optionally inverse clock bounds in an Alumina checkout."""

import argparse
import csv
from fractions import Fraction
import hashlib
import json
import math
import operator
from pathlib import Path
import re
import subprocess
import sys

CRATE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CRATE / "conformance"))
from wasi_libtest import completed


def check_tests(transcript, *, clock=False):
    """Require exactly one complete run of every selected suite in any Cargo order."""
    # Cargo also tests the fixed_cost binary. Its empty harness proves no comparisons.
    expected = [set(), {"q30_boundary_cartesian_matrix_matches", "q30_extreme_ratio_matrix_matches",
                        "q30_deterministic_random_matrix_matches"}]
    if clock:
        expected.append({"fractional_edges_require_the_outward_radius", "inverse_bounds_are_tight_for_points_and_spans",
                         "inverse_bounds_respect_the_time_domain", "drift_intersection_rounds_both_inverse_edges_outward"})
    runs = re.split(r"(?=^running \d+ tests?$)", transcript, flags=re.MULTILINE)[1:]
    if len(runs) != len(expected) or not all(any(completed(run, suite) for run in runs) for suite in expected):
        raise ValueError("incomplete Q30 or clock tests" if clock else "incomplete Q30 differential tests")


def expected_checksum(operation):
    """Compute the timed fixtures' exact Q2.30 hulls independently in eighths."""
    mask = (1 << 64) - 1
    checksum = 0
    for a, b, c, d in [(1, 2, 4, 6), (-2, -1, -6, -4), (-2, 2, 4, 6), (4, 4, 8, 8)]:
        x, y = (Fraction(a, 8), Fraction(b, 8)), (Fraction(c, 8), Fraction(d, 8))
        if operation == "square":
            images = [p * p for p in x]
            if a <= 0 <= b:
                images.append(0)
        else:
            apply = {"add": operator.add, "subtract": operator.sub,
                     "multiply": operator.mul, "divide": operator.truediv}[operation]
            images = [apply(p, q) for p in x for q in y]
        lower = math.floor(min(images) * (1 << 30)) & mask
        upper = math.ceil(max(images) * (1 << 30)) & mask
        checksum += ((lower << 17) | (lower >> 47)) ^ upper
    return (checksum * 16_384) & mask


def check_samples(path):
    """Check all fixed_cost rows in execution order, including the repeated endpoint checksum."""
    with path.open(newline="") as stream:
        rows = csv.reader(stream, strict=True)
        if next(rows, None) != ["operation", "sample", "backend", "elapsed_ns",
                                "completed_operations", "checksum"]:
            raise ValueError("missing fixed_cost header")
        for operation in ("add", "subtract", "multiply", "divide", "square"):
            checksum = expected_checksum(operation)
            for sample in range(30):
                order = ("legacy", "shared") if sample % 2 == 0 else ("shared", "legacy")
                for backend in order:
                    row = next(rows, [])
                    if (len(row) != 6 or row[:3] != [operation, str(sample), backend]
                            or not re.fullmatch("[0-9]+", row[3]) or not 0 < int(row[3]) < 2**128
                            or row[4] != "65536" or not re.fullmatch("[0-9]+", row[5])
                            or int(row[5]) >= 2**64):
                        raise ValueError(f"invalid sample for {operation} {sample} {backend}")
                    if checksum != int(row[5]):
                        raise ValueError(f"checksum mismatch for {operation} {sample} {backend}")
        if next(rows, None) is not None:
            raise ValueError("unexpected trailing fixed_cost data")



def main():
    """Run the tests before optional sampling and retain failed evidence with a nonzero exit."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--firmware", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--toolchain", default="1.88.0")
    parser.add_argument("--clock", action="store_true", help="also check inverse clock enclosures")
    parser.add_argument("--bench", action="store_true", help="run the paired out-of-line cost probe")
    args = parser.parse_args()
    firmware = args.firmware.resolve()
    if not (firmware / "crates/alumina-foc/Cargo.toml").is_file():
        parser.error("--firmware must name an Alumina Firmware checkout")
    clock_source = firmware / "crates/alumina-clock/src/lib.rs"
    if args.clock and not clock_source.is_file():
        parser.error("--clock requires the Alumina clock estimator")
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    manifest = output / "Cargo.toml"
    if any(output.iterdir()):
        parser.error("use a fresh output directory to preserve prior evidence")
    # Keep non-BMP path characters literal. JSON surrogate pairs are invalid in TOML.
    manifest.write_text(f'''[package]
name = "interval-alumina-conformance"
version = "0.0.0"
edition = "2024"
publish = false
[dependencies]
hyperinterval = {{ path = {json.dumps(str(CRATE), ensure_ascii=False)}, features = ["fixed"] }}
alumina-foc = {{ path = {json.dumps(str(firmware / "crates/alumina-foc"), ensure_ascii=False)} }}
[[test]]
name = "q30"
path = {json.dumps(str(CRATE / "conformance/alumina_q30.rs"), ensure_ascii=False)}
[[bin]]
name = "fixed_cost"
path = {json.dumps(str(CRATE / "conformance/fixed_cost.rs"), ensure_ascii=False)}
[workspace]
''', encoding='utf-8')
    test_command = ["cargo", "+" + args.toolchain, "test", "--manifest-path", str(manifest)]
    evidence = {}
    if args.clock:
        evidence["firmware_clock_sha256"] = hashlib.sha256(clock_source.read_bytes()).hexdigest()
        with manifest.open("a", encoding="utf-8") as stream:
            stream.write(f'''[dev-dependencies]
alumina-clock = {{ path = {json.dumps(str(firmware / "crates/alumina-clock"), ensure_ascii=False)} }}
alumina-protocol = {{ path = {json.dumps(str(firmware / "crates/alumina-protocol"), ensure_ascii=False)} }}
[[test]]
name = "clock"
path = {json.dumps(str(CRATE / "conformance/alumina_clock.rs"), ensure_ascii=False)}
''')
        test_command.append("--no-fail-fast")
    command = test_command
    revision = subprocess.check_output(
        ["git", "-C", str(firmware), "rev-parse", "HEAD"], text=True
    ).strip()
    error = None
    with (output / "test.log").open("x") as log:
        result = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT)
    try:
        if result.returncode == 0:
            check_tests((output / "test.log").read_text(), clock=args.clock)
            if args.bench:
                command = ["cargo", "+" + args.toolchain, "run", "--locked", "--release",
                           "--manifest-path", str(manifest), "--bin", "fixed_cost"]
                with (output / "samples.csv").open("x") as samples, (output / "bench-build.log").open("x") as log:
                    result = subprocess.run(command, stdout=samples, stderr=log)
                if result.returncode == 0:
                    check_samples(output / "samples.csv")
    except (ValueError, csv.Error) as exc:
        error = str(exc)
        print(error, file=sys.stderr)
    status = result.returncode if error is None else 1
    (output / "result.json").write_text(json.dumps({
        "test_command": test_command, "command": command, "exit": status,
        "command_exit": result.returncode, "validation_error": error,
        "firmware_revision": revision, **evidence,
    }, indent=2) + "\n")
    print((output / "test.log").read_text())
    return status


if __name__ == "__main__":
    raise SystemExit(main())
