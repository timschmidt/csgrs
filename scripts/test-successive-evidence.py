#!/usr/bin/env python3
"""Exercise an attributed release benchmark, interruption and damaged journal recovery.

Usage: test-successive-evidence.py --binary /tmp/build/successive_operations \
           --output /tmp/evidence-check [--baseline /tmp/old-rows.tsv]

Creates retained directories, an unrelated Git checkout and executable runtime-tool
stubs, then runs real geometry probes and sends termination signals. A replay
stub writes modified copies of the validated journal to test parser failures.
The interruption deadline assumes an optimized binary.
"""

import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time


# Driver under test, resolved relative to this integration test script.
DRIVER = Path(__file__).with_name("successive-operations.py").resolve()


def rows(path, *, interrupted=False):
    """Read only complete data lines. Allow an unfinished tail during live or interrupted runs."""
    *lines, tail = path.read_bytes().split(b"\n")
    if tail and not interrupted:
        raise ValueError(f"unfinished row in {path}")
    return [
        line.decode("utf-8").split("\t") for line in lines
        if line and not line.startswith((b"#", b"chain\t"))
    ]


def check_journals(output):
    """Replay edits to the real validated journal through the driver without rerunning geometry."""
    original = (output / "validated" / "rows.tsv").read_bytes()
    lines = original.splitlines(keepends=True)
    header = b"".join(lines[:4])
    first, second = lines[4:6]
    end = b"# completed\n"
    assert lines[-1] == end
    probe = output / "replay"
    probe.write_text(
        '#!/bin/sh\n'
        'if [ "$1" = --build-info ]; then cat "$0.json"; exit; fi\n'
        'cat "$0.tsv" > "$SUCCESSIVE_OPERATIONS_RAW" || exit 2\n'
        'exit "$REPLAY_STATUS"\n'
    )
    probe.chmod(0o755)
    probe.with_suffix(".json").write_bytes(lines[1].split(b"\t", 1)[1])

    def replay(name, data, expected, *, child=0):
        """Check the driver exit separately from the child's and retain the exact submitted bytes."""
        destination = output / name
        probe.with_suffix(".tsv").write_bytes(data)
        result = subprocess.run([
            sys.executable, str(DRIVER), "run", "--binary", str(probe),
            "--output", str(destination), "--", "4-gon drills",
        ], env={**os.environ, "REPLAY_STATUS": str(child)}, timeout=30)
        state = json.loads((destination / "run.json").read_text())
        assert result.returncode == state["driver_exit_code"] == expected, (name, state)
        assert state["process_returncode"] == child
        assert state["rows_sha256"] == hashlib.sha256(data).hexdigest()
        return state

    def replace(index, value):
        """Corrupt a single field without changing the TSV width."""
        fields = second.rstrip(b"\n").split(b"\t")
        fields[index] = value
        return original.replace(second, b"\t".join(fields) + b"\n")

    for name, data, count in [
        ("foreign-build", original.replace(lines[1], b"# build\t{}\n"), 0),
        ("wrong-header", original.replace(lines[3], lines[3].replace(b"step_ns", b"step_ms")), 0),
        ("unknown-outcome", replace(2, b"pending"), 1),
        ("negative-count", replace(4, b"-1"), 1),
        ("untimed-validation", replace(12, b"-"), 1),
        ("short-row", original.replace(second, b"broken\trow\n"), 1),
        ("missing-step", original.replace(second, b""), 1),
        ("double-marker", original + end, 16),
        ("trailing-data", original + b"x", 16),
    ]:
        state = replay(name, data, 1)
        assert state["status"] == "incomplete" and state["journal_error"]
        assert state["rows"] == count and not state["completion_marker"]

    # A typed failure ends one chain. Another can still complete the harness.
    failed = b"cut\t1\tunsupported\t-" + b"\t0" * 8 + b"\t-" + b"\t0" * 5 + b"\n"
    detail = '# failure\t"cut"\t1\t"missing π"\n'.encode()
    state = replay("typed", header + failed + detail + first + end, 0)
    assert state["status"] == "completed"
    assert state["outcomes"] == {"unsupported": 1, "certified": 1}
    for name, body in [
        ("lost-detail", failed),
        ("wrong-detail", failed + detail.replace(b'"cut"', b'"other"')),
        ("resumed-failure", failed + detail + failed.replace(b"\t1\t", b"\t2\t")),
    ]:
        state = replay(name, header + body + end, 1)
        assert state["journal_error"] and state["outcomes"] == {"unsupported": 1}
    state = replay("torn", header + first + failed + detail[:-3], 7, child=7)
    assert state["status"] == "failed" and state["journal_error"]
    assert state["outcomes"] == {"certified": 1, "unsupported": 1}
    assert len(rows(output / "torn" / "rows.tsv", interrupted=True)) == 2


def main():
    """Exercise moved-binary identity, validation modes, interruption and timeout evidence.

    Requires an attributed executable and creates a new retained output directory.
    Validated/untouched four-gon runs must report sixteen certified steps; optional
    baseline checks compare receipt/representation columns and operation allocation
    traffic/calls, excluding timing and live memory. Interruptions wait for a row,
    then kill the child group or terminate the driver; a separate short timeout
    must return 124. Assertions/subprocess errors propagate and artifacts remain.
    """
    if not __debug__:
        raise SystemExit("run this integration test with Python assertions enabled")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--baseline", type=Path)
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    binary = args.binary.resolve()
    build = json.loads(subprocess.check_output([str(binary), "--build-info"], text=True))
    checkout = output / "new-checkout"
    checkout.mkdir()
    subprocess.run(["git", "init", "-q", str(checkout)], check=True)
    subprocess.run([
        "git", "-C", str(checkout), "-c", "user.name=Evidence test", "-c",
        "user.email=evidence@example.invalid", "commit", "-q", "--allow-empty",
        "-m", "unrelated runtime checkout",
    ], check=True)
    revision = subprocess.check_output(["git", "-C", str(checkout), "rev-parse", "HEAD"], text=True).strip()
    assert revision != build["source"]["revision"]
    moved = checkout / "moved-binary"
    shutil.copy2(binary, moved)
    replacement_tools = output / "runtime-tools"
    replacement_tools.mkdir()
    for name in ["git", "rustc"]:
        tool = replacement_tools / name
        tool.write_text("#!/bin/sh\nexit 99\n")
        tool.chmod(0o755)
    environment = os.environ.copy()
    environment["PATH"] = str(replacement_tools) + os.pathsep + environment["PATH"]

    def command(destination, *arguments):
        """Build a driver-run argv for the moved executable with a 120-second timeout."""
        return [sys.executable, str(DRIVER), "run", "--binary", str(moved), "--output",
                str(destination), "--timeout", "120", "--", *arguments]

    for mode in ["validated", "untouched"]:
        destination = output / mode
        arguments = ["4-gon drills"] if mode == "validated" else ["--untouched", "4-gon drills"]
        subprocess.run(command(destination, *arguments), cwd=checkout, env=environment, check=True)
        manifest = json.loads((destination / "run.json").read_text())
        assert manifest["status"] == "completed"
        assert manifest["build"] == build
        assert manifest["binary_sha256"] == hashlib.sha256(moved.read_bytes()).hexdigest()
        assert manifest["rows"] == 16 and manifest["outcomes"] == {"certified": 16}
        header = next(line for line in (destination / "rows.tsv").read_text().splitlines() if line.startswith("# build\t"))
        assert json.loads(header.split("\t", 1)[1]) == build
        measured = rows(destination / "rows.tsv")
        assert all(row[3] == ("yes" if mode == "validated" else "-") for row in measured)
        if mode == "validated" and args.baseline:
            # Geometry, receipts, representation sizes, operation allocation
            # traffic and calls stay identical. Timing and live process memory
            # include different evidence-collection overhead and are separate.
            before = rows(args.baseline)
            assert len(before) == len(measured)
            for old, new in zip(before, measured):
                assert old[:11] == new[:11], (old, new)
                assert (old[14], old[17]) == (new[14], new[17]), (old, new)

    check_journals(output)

    for mode in ["killed", "driver-terminated"]:
        destination = output / mode
        with (output / f"{mode}.log").open("w") as log:
            driver = subprocess.Popen(command(destination, "32-gon drills"), cwd=checkout, env=environment,
                                      stdout=log, stderr=subprocess.STDOUT)
            try:
                deadline = time.monotonic() + 90
                while time.monotonic() < deadline:
                    journal = destination / "rows.tsv"
                    if journal.exists() and rows(journal, interrupted=True):
                        manifest = json.loads((destination / "run.json").read_text())
                        assert driver.poll() is None
                        assert b"# completed\n" not in journal.read_bytes()
                        if mode == "killed":
                            os.killpg(manifest["pid"], signal.SIGKILL)
                        else:
                            driver.terminate()
                        break
                    if driver.poll() is not None:
                        raise AssertionError("probe ended before the interruption test")
                    time.sleep(0.01)
                else:
                    raise AssertionError("no complete row before the interruption deadline")
                assert driver.wait(timeout=30) != 0
            finally:
                if driver.poll() is None:
                    state = destination / "run.json"
                    if state.exists():
                        pid = json.loads(state.read_text()).get("pid")
                        if pid:
                            try:
                                os.killpg(pid, signal.SIGKILL)
                            except ProcessLookupError:
                                pass
                    driver.terminate()
                    driver.wait(timeout=15)
        manifest = json.loads((destination / "run.json").read_text())
        assert manifest["status"] == "interrupted", manifest
        expected_signal = signal.SIGKILL if mode == "killed" else signal.SIGTERM
        assert manifest["process_returncode"] == -expected_signal
        assert manifest["rows"] >= 1 and not manifest["completion_marker"]
        retained = rows(destination / "rows.tsv", interrupted=True)
        assert len(retained) == manifest["rows"]
        assert all(row[2:4] == ["certified", "yes"] for row in retained)
    timed = output / "timed-out"
    timeout_command = command(timed, "32-gon drills")
    timeout_command[timeout_command.index("--timeout") + 1] = "0.1"
    result = subprocess.run(timeout_command, cwd=checkout, env=environment, check=False)
    assert result.returncode == 124
    state = json.loads((timed / "run.json").read_text())
    assert state["status"] == "timeout" and not state["completion_marker"]
    print("passed: moved binary, replaced runtime tools, both validation modes, "
          "damaged journals, preserved rows, child/driver termination, timeout")


if __name__ == "__main__":
    main()
