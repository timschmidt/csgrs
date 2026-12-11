"""Exercise Criterion registration with zero and one replayable Hyperreal promotion.

Run with Python 3 from any directory. An optional argument selects an already
built adversarial_library benchmark executable. All inputs and Criterion
measurements live in temporary directories.
"""

import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile


def build_benchmark():
    """Resolve the executable from Cargo's artifact message for the locked release build."""
    manifest = Path(__file__).resolve().parents[2] / "Cargo.toml"
    build = subprocess.run(
        ["cargo", "bench", "--locked", "--manifest-path", str(manifest),
         "--bench", "adversarial_library", "--no-run", "--message-format=json"],
        cwd=manifest.parent, check=True, stdout=subprocess.PIPE, text=True,
    )
    return next(
        message["executable"] for line in build.stdout.splitlines()
        if (message := json.loads(line)).get("executable")
        and message["target"]["name"] == "adversarial_library"
    )


def check_roster(executable, roster, expected):
    """Compare actual Criterion result identities with the eligible case count."""
    with tempfile.TemporaryDirectory() as tmp:
        directory = Path(tmp)
        (directory / "promoted_slow_offenders.txt").write_text(roster, encoding="utf-8")
        results = directory / "criterion"
        subprocess.run(
            [executable, "--bench", "--noplot", "promoted_slow_offender_score"],
            cwd=directory, check=True,
            env={**os.environ, "HYPERREAL_SKIP_BENCHMARK_REPORTS": "1",
                 "CRITERION_HOME": str(results)},
        )
        ids = sorted(
            json.loads(path.read_text(encoding="utf-8"))["full_id"]
            for path in results.rglob("new/benchmark.json")
        )
        if ids != expected:
            raise AssertionError(f"expected {expected}, measured {ids}")


if __name__ == "__main__":
    binary = str(Path(sys.argv[1]).resolve()) if len(sys.argv) > 1 else build_benchmark()
    check_roster(binary, "", [])
    check_roster(binary, "generated_tan_p96\tgenerated[7] 1/3\t42\tfixture\n",
                 ["promoted_slow_offender_score/score_promoted_1"])
