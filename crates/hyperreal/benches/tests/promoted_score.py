"""Exercise both Hyperreal Criterion readers with valid and malformed promotions.

Run with Python 3 from any directory. Optional positional arguments select
already built adversarial_library and adversarial_transcendentals executables. All inputs and Criterion
measurements live in temporary directories.
"""

import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile


def build_benchmark(name):
    """Resolve the executable from Cargo's artifact message for the locked release build."""
    manifest = Path(__file__).resolve().parents[2] / "Cargo.toml"
    build = subprocess.run(
        ["cargo", "bench", "--locked", "--manifest-path", str(manifest),
         "--bench", name, "--no-run", "--message-format=json"],
        cwd=manifest.parent, check=True, stdout=subprocess.PIPE, text=True,
    )
    return next(
        message["executable"] for line in build.stdout.splitlines()
        if (message := json.loads(line)).get("executable")
        and message["target"]["name"] == name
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


def listed_promotions(executable, roster):
    """Read the individual case names Criterion registers for a supplied roster."""
    with tempfile.TemporaryDirectory() as tmp:
        directory = Path(tmp)
        (directory / "promoted_slow_offenders.txt").write_text(roster, encoding="utf-8")
        result = subprocess.run(
            [executable, "--list"], cwd=directory, check=True, text=True,
            stdout=subprocess.PIPE,
            env={**os.environ, "HYPERREAL_SKIP_BENCHMARK_REPORTS": "1",
                 "CRITERION_HOME": str(directory / "criterion")},
        )
        prefix = "promoted_library_slow_offenders_approx/"
        return sorted(line.removeprefix(prefix).removesuffix(": benchmark")
                      for line in result.stdout.splitlines() if line.startswith(prefix))


if __name__ == "__main__":
    library = (str(Path(sys.argv[1]).resolve()) if len(sys.argv) > 1
               else build_benchmark("adversarial_library"))
    transcendental = (str(Path(sys.argv[2]).resolve()) if len(sys.argv) > 2
                      else build_benchmark("adversarial_transcendentals"))
    check_roster(library, "", [])
    check_roster(library, "generated_tan_p96\tgenerated[7] 1/3\t42\tfixture\n",
                 ["promoted_slow_offender_score/score_promoted_1"])
    roster = (
        "generated_cos_p96\tgenerated[1] 1/0\t9\tinvalid\n"
        "generated_atan_p96\tgenerated[2] 2 9223372036854775808/3\t8\twide\n"
        "generated_tan_p96\tgenerated[3] -2 -1/3\t7\tsigned_mixed\n"
        "generated_cos_p96\tgenerated[legacy] 1/2\tignored\tlegacy_seed\n"
        "generated_sin_p96\tgenerated[4] 1/2\t6\n"
    )
    check_roster(library, roster, ["promoted_slow_offender_score/score_promoted_3"])
    names = listed_promotions(transcendental, roster)
    if names != ["legacy_seed", "signed_mixed", "wide"]:
        raise AssertionError(f"unexpected individual promotions: {names}")
    fallback = listed_promotions(transcendental, "")
    if len(fallback) != 50 or listed_promotions(transcendental, roster.splitlines()[0]) != fallback:
        raise AssertionError("an entirely invalid roster must select the full historical fallback")
