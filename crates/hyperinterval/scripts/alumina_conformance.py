#!/usr/bin/env python3
"""Run the maintained Q30 differential client against an exact sibling checkout."""

import argparse
import csv
import json
from pathlib import Path
import re
import subprocess
import sys

CRATE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CRATE / "conformance"))
from wasi_libtest import completed


def check_tests(transcript):
    """Require the three named differential comparisons, including the extreme ratios."""
    expected = {"q30_boundary_cartesian_matrix_matches", "q30_extreme_ratio_matrix_matches",
                "q30_deterministic_random_matrix_matches"}
    # Cargo also tests the fixed_cost binary. Its empty harness proves no comparisons.
    runs = re.split(r"(?=^running \d+ tests?$)", transcript, flags=re.MULTILINE)[1:]
    if (len(runs) != 2 or not any(completed(run, set()) for run in runs)
            or not any(completed(run, expected) for run in runs)):
        raise ValueError("incomplete Q30 differential tests")


def check_samples(path):
    """Check all fixed_cost rows in execution order, including the repeated endpoint checksum."""
    with path.open(newline="") as stream:
        rows = csv.reader(stream, strict=True)
        if next(rows, None) != ["operation", "sample", "backend", "elapsed_ns",
                                "completed_operations", "checksum"]:
            raise ValueError("missing fixed_cost header")
        for operation in ("add", "subtract", "multiply", "divide", "square"):
            checksum = None
            for sample in range(30):
                order = ("legacy", "shared") if sample % 2 == 0 else ("shared", "legacy")
                for backend in order:
                    row = next(rows, [])
                    if (len(row) != 6 or row[:3] != [operation, str(sample), backend]
                            or not re.fullmatch("[0-9]+", row[3]) or not 0 < int(row[3]) < 2**128
                            or row[4] != "65536" or not re.fullmatch("[0-9]+", row[5])
                            or int(row[5]) >= 2**64):
                        raise ValueError(f"invalid sample for {operation} {sample} {backend}")
                    if checksum is None:
                        checksum = int(row[5])
                    elif checksum != int(row[5]):
                        raise ValueError(f"checksum mismatch for {operation} {sample} {backend}")
        if next(rows, None) is not None:
            raise ValueError("unexpected trailing fixed_cost data")



def main():
    """Run the tests before optional sampling and retain failed evidence with a nonzero exit."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--firmware", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--toolchain", default="1.88.0")
    parser.add_argument("--bench", action="store_true", help="run the paired out-of-line cost probe")
    args = parser.parse_args()
    firmware = args.firmware.resolve()
    if not (firmware / "crates/alumina-foc/Cargo.toml").is_file():
        parser.error("--firmware must name an Alumina Firmware checkout")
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
    command = test_command
    revision = subprocess.check_output(
        ["git", "-C", str(firmware), "rev-parse", "HEAD"], text=True
    ).strip()
    error = None
    with (output / "test.log").open("x") as log:
        result = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT)
    try:
        if result.returncode == 0:
            check_tests((output / "test.log").read_text())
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
        "firmware_revision": revision,
    }, indent=2) + "\n")
    print((output / "test.log").read_text())
    return status


if __name__ == "__main__":
    raise SystemExit(main())
