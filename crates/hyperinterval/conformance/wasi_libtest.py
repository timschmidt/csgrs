"""Build and run Cargo libtest executables in isolated WASI Preview 1 guests."""

import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "scripts"))
from check_rustdoc_tests import libtest_names

RUNNER = ROOT / "crates/hyperlattice-interval/conformance/run-wasi-test.mjs"
TARGET = "wasm32-wasip1"


def build_tests(cargo, selection, env):
    """Select distinct test executables from one successful Cargo invocation."""
    output = subprocess.check_output([*cargo, *selection, "--no-run", "--message-format=json-render-diagnostics"],
                                     env=env, cwd=ROOT, text=True)
    executables = {}
    finished = False
    for row in map(json.loads, output.splitlines()):
        if finished:
            raise SystemExit("Unexpected Cargo output after build completion")
        if row["reason"] == "build-finished":
            if row.get("success") is not True:
                raise SystemExit("Unsuccessful Cargo test build")
            finished = True
        elif row["reason"] == "compiler-artifact" and row.get("executable") and row["profile"]["test"] is True:
            name = row["target"]["name"]
            if name in executables or row["executable"] in executables.values():
                raise SystemExit(f"Duplicate test executable for {name}")
            executables[name] = row["executable"]
    if not finished or not executables:
        raise SystemExit("Incomplete or empty Cargo test build")
    return executables


def test_names(command):
    """Reject partial or duplicated listings. Callers decide which empty suites are legal."""
    listing = subprocess.check_output([*command, "--list"], cwd=ROOT, text=True, stderr=subprocess.PIPE)
    return listed_names(listing, command)


def listed_names(listing, source):
    """Parse exactly one test-only libtest listing, preserving explicit empty runs."""
    if listing.rstrip() == "0 tests, 0 benchmarks":
        return set()
    try:
        counts = libtest_names(listing)
    except ValueError as error:
        raise SystemExit(f"Invalid test inventory for {source}: {error}") from error
    if any(count != 1 for count in counts.values()):
        raise SystemExit(f"Duplicate test names for {source}")
    return set(counts)


def completed(transcript, expected):
    """Check one libtest run including its counts, unique cases and final statuses.

    Callers check process exit separately. The maintained suites print ordinary
    libtest rows or single-threaded evidence ending in a separate ok line.
    Platform probes may intentionally select zero tests. Filter counts depend
    on the caller's exact selection. This checks structure, not evidence content.
    """
    count = len(expected)
    starts = list(re.finditer(r"^running (\d+) tests?$", transcript, re.MULTILINE))
    ends = list(re.finditer(r"^test result: .*$", transcript, re.MULTILINE))
    if len(starts) != 1 or len(ends) != 1 or int(starts[0][1]) != count:
        return False
    start, end = starts[0], ends[0]
    if start.end() >= end.start() or not re.fullmatch(
        rf"test result: ok\. {count} passed; 0 failed; 0 ignored; 0 measured; "
        r"\d+ filtered out; finished in \d+(?:\.\d+)?s", end[0]
    ):
        return False
    rows = list(re.finditer(r"^test (\S+)(?: - should panic)? \.\.\. ", transcript, re.MULTILINE))
    if len(rows) != count or {row[1] for row in rows} != expected:
        return False
    for row, following in zip(rows, [*rows[1:], end]):
        if not start.end() < row.start() < end.start():
            return False
        status = transcript[row.end():following.start()].rstrip()
        if status != "ok" and not status.endswith("\nok"):
            return False
    return True


def execute(command, log, env=None):
    """Retain merged output on disk and return the exit status and decoded transcript."""
    # Node's WASI stdout can return EAGAIN on a full pipe. Write large trace
    # transcripts directly to a regular file so guest println! completes.
    with log.open("w") as stream:
        result = subprocess.run(command, cwd=ROOT, env=env, stdout=stream, stderr=subprocess.STDOUT)
    return subprocess.CompletedProcess(command, result.returncode, log.read_text())


def run_replay_child(guest, args, case, options, receipt):
    """Run the guest with a regular stdout file, then forward its evidence to the native parent."""
    with tempfile.TemporaryDirectory() as temp:
        run = execute(["node", str(RUNNER), *options, guest, *args], Path(temp) / "child.log")
    if run.returncode or not completed(run.stdout, {case}):
        raise SystemExit(run.stdout)
    # On single-thread libtest the first evidence row can follow the test label.
    lines = [line.removeprefix(f"test {case} ... ") for line in run.stdout.splitlines()]
    for line in lines:
        print(line)
    with receipt.open("a") as stream:
        print(case, file=stream)
    return lines


def compare_dispatch(guest, native, case, variable, marker, expected, output):
    """Compare full ordered results and counters across implementations and targets."""
    prefix = f"{marker} TraceSnapshot "
    baseline = None
    for backend in ("legacy", "shared"):
        runs = [
            ("native", [native], os.environ | {variable: backend}),
            ("wasi", ["node", str(RUNNER), "--env", variable, backend, guest], None),
        ]
        for target, command, env in runs:
            log = output / f"{case.replace('::', '.')}-{target}-{backend}.log"
            run = execute([*command, "--exact", case, "--test-threads=1", "--nocapture"], log, env)
            if run.returncode or not completed(run.stdout, {case}):
                raise SystemExit(f"{case} did not complete. See {log}")
            # Single-thread libtest prints the test name and first row on one line.
            lines = (line.removeprefix(f"test {case} ... ") for line in run.stdout.splitlines())
            rows = [line for line in lines if line.startswith(prefix)]
            if len(rows) != expected:
                raise SystemExit(f"Expected {expected} {marker} rows, found {len(rows)} in {log}")
            if baseline is None:
                baseline = rows
                continue
            for index, (old, new) in enumerate(zip(baseline, rows)):
                if old != new:
                    raise SystemExit(f"{case} row {index + 1} differs in {log}\nnative legacy: {old}\nobserved: {new}")
    return expected
