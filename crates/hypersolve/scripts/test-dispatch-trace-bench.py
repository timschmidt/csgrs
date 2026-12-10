#!/usr/bin/env python3
"""Exercise the dispatch-trace executable's publication modes and evidence tables."""

from collections import Counter
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory


def check_report(report, console):
    """Reconcile console workloads, marker identities and per-row dependency counts."""
    summary, paths = report.split("## Dispatch Paths")
    totals = {}
    for line in summary.splitlines():
        if line.startswith("| `"):
            name, dispatch, *categories = line.strip("|").split("|")
            key = name.strip(" `")
            assert key not in totals
            totals[key] = int(dispatch)
            assert totals[key] > 0 or int(categories[-3]) > 0
    names = [line.partition(":")[0] for line in console.splitlines()]
    assert names == sorted(totals)
    expected = {
        "affine_krawczyk_certification", "algebraic_comparison", "algebraic_evaluation",
        "algebraic_rational_images", "candidate_batch_and_active_set",
        "direct_and_fraction_free_linear", "domain_certification",
        "lossy_proposal_exact_replay_boundary", "resultants_and_curve_substitution",
        "roots_and_interval_certification", "rounded_affine_proposal_exact_residual",
        "sketch_lowering_and_preflight",
    }
    assert expected <= totals.keys()
    dependencies = Counter()
    markers = Counter()
    for line in paths.splitlines():
        if line.startswith("| `"):
            name, layer, operation, path, count = (
                cell.strip(" `") for cell in line.strip("|").split("|")
            )
            assert name in totals and int(count) > 0
            if layer == "hypersolve-benchmark":
                assert operation == name and path == "recorded-workload"
                markers[name] += int(count)
            else:
                dependencies[name] += int(count)
    assert markers == dict.fromkeys(totals, 1)
    assert all(dependencies[name] == total for name, total in totals.items())


def main(binary):
    """Run each mode in an owned directory, including a short write on POSIX systems."""
    env = os.environ.copy()
    skip = "HYPERSOLVE_SKIP_BENCHMARK_REPORTS"
    env.pop(skip, None)
    with TemporaryDirectory() as scratch:
        report = Path(scratch, "dispatch_trace.md")
        original = b"previous evidence\n"
        report.write_bytes(original)
        modes = [
            ([], False), (["--test"], False), (["--bench", "--test"], False),
            (["--bench", "--list"], False), (["--bench", "--help"], False),
            (["--bench"], True),
        ]
        if os.name == "posix":
            modes.append((["--test", os.fsdecode(b"fixture-\xff")], False))
        for args, disabled in modes:
            run = subprocess.run(
                [binary, *args], cwd=scratch, env={**env, skip: ""} if disabled else env,
                capture_output=True, check=True, text=True,
            )
            assert run.stdout and report.read_bytes() == original, args

        if os.name == "posix":
            import resource
            import signal

            def limit_file_size():
                """Make a write beyond 1 KiB return EFBIG in the benchmark process."""
                signal.signal(signal.SIGXFSZ, signal.SIG_IGN)
                resource.setrlimit(resource.RLIMIT_FSIZE, (1024, 1024))

            failed = subprocess.run([binary, "--bench"], cwd=scratch, env=env,
                                    preexec_fn=limit_file_size, capture_output=True)
            assert failed.returncode and b"dispatch trace report should be writable" in failed.stderr
            assert report.read_bytes() == original
            assert list(Path(scratch).iterdir()) == [report]

            # A report symlink may point at a pipe. A publisher must leave both intact.
            report.unlink()
            pipe = Path(scratch, "pipe")
            os.mkfifo(pipe)
            report.symlink_to(pipe)
            reader = os.open(pipe, os.O_RDONLY | os.O_NONBLOCK)
            try:
                failed = subprocess.run([binary, "--bench"], cwd=scratch, env=env,
                                        capture_output=True, timeout=10)
                assert failed.returncode and b"regular report file" in failed.stderr
                assert report.is_symlink() and pipe.is_fifo()
            finally:
                os.close(reader)
        report.unlink()
        for attempt in range(2):
            run = subprocess.run([binary, "--bench"], cwd=scratch, env=env,
                                 capture_output=True, check=True, text=True)
            snapshot = report.read_bytes()
            check_report(snapshot.decode(), run.stdout)
            if attempt == 0:
                first = snapshot
            else:
                assert snapshot == first


if __name__ == "__main__":
    main(Path(sys.argv[1]).resolve(strict=True))
