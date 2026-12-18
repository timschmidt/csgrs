#!/usr/bin/env python3
"""Seed geodesy/projection fuzz domains and run bounded, address-sanitized campaigns."""

import argparse
import hashlib
import json
import re
from pathlib import Path
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[3]
CRATE = ROOT / "crates/hyperspatial"

# Original watchdog failures remain mandatory even if lexicase rankings change.
INVERSE_ISOMETRIC_REGRESSIONS = (
    bytes([9, 9, 224, 14, 7, 0]),
    bytes([11, 9, 74, 223, 97, 1]),
)


# Command-line prefix for each directed workload. The forward grid has no selector.
DIRECTED = {
    "normal_offset": "selected", "mercator": "mercator", "inverse_isometric": "isometric",
    "ellipsoidal_mercator": "ellipsoidal", "transverse_mercator": "transverse",
    "elliptic": "elliptic", "inverse_legendre": "inverse_legendre", "jacobi": "jacobi",
    "complex_jacobi": "complex_jacobi", "jacobi_epsilon": "epsilon",
    "complex_atanh": "atanh", "parameter_encodings": "encodings",
}
TARGETS = ("forward_local", *DIRECTED)


def snapshot(directory):
    """Record each file by name and exact bytes before and after the campaign."""
    return {p.name: p.read_bytes().hex() for p in sorted(directory.iterdir()) if p.is_file()}


def source_hashes():
    """Fingerprint local library trees, manifests, shared cases and fuzz drivers."""
    files = [ROOT / "Cargo.toml", CRATE / "README.md", CRATE / "fuzz/Cargo.toml",
             CRATE / "fuzz/Cargo.lock", Path(__file__).resolve(),
             ROOT / "crates/hyperreal/tests/support/representations.rs"]
    for name in ("hyperspatial", "hyperreal", "hyperlattice", "hyperlimit"):
        package = ROOT / "crates" / name
        files.append(package / "Cargo.toml")
        files.extend((package / "src").rglob("*.rs"))
    files.extend((CRATE / "fuzz/fuzz_targets").glob("*.rs"))
    files.extend(CRATE / "dev" / f"{target}.rs" for target in DIRECTED)
    return {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in sorted(files)}


def mutation_evidence(log):
    """Require one ordered run with matching final counts after initialization.

    Extra executions can include short inputs skipped by the target. This
    measures entry into mutation, not new coverage or geometric completion.
    """
    events = re.findall(
        r"^#([0-9]+)[ \t]+(INITED|DONE)(?=[ \t]|$)|^Done ([0-9]+) runs in [0-9]+ second\(s\)$",
        log, re.MULTILINE,
    )
    initialized = completed = None
    if [kind for _, kind, _ in events] == ["INITED", "DONE", ""]:
        initialized = int(events[0][0])
        completed = int(events[1][0])
    return {
        "initialized_runs": initialized,
        "completed_runs": completed,
        "mutated": (initialized is not None and 0 < initialized < completed
                    and completed == int(events[2][2])),
    }


def main():
    """Check campaign inputs, then retain logs and stop on the first failed target."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT / "target/hyperspatial-asan")
    for prefix in DIRECTED.values():
        parser.add_argument("--" + prefix.replace("_", "-") + "-corpus", type=Path,
                            help="directory of selected six-byte inputs")
    parser.add_argument("--seconds", type=int, default=60)
    parser.add_argument("--isometric-seconds", type=int, default=900,
                        help="inverse campaign budget; its full seed replay is more expensive")
    parser.add_argument("--ellipsoidal-seconds", type=int, default=900,
                        help="ellipsoidal projection budget, including full seed replay")
    parser.add_argument("--transverse-seconds", type=int, default=900,
                        help="transverse chart budget, including full seed replay")
    parser.add_argument("--elliptic-seconds", type=int, default=900,
                        help="native elliptic prerequisite budget, including full seed replay")
    parser.add_argument("--inverse-legendre-seconds", type=int, default=900,
                        help="inverse integral budget, including full seed replay")
    parser.add_argument("--jacobi-seconds", type=int, default=1800,
                        help="Jacobi budget, including full seed replay and mutations")
    parser.add_argument("--complex-jacobi-seconds", type=int, default=1800,
                        help="complex continuation budget, including full seed replay and mutations")
    parser.add_argument("--epsilon-seconds", type=int, default=1800,
                        help="epsilon budget, including full seed replay and mutations")
    parser.add_argument("--targets", nargs="+", action="extend", choices=TARGETS)
    parser.add_argument("--seed", type=int, default=20261018,
                        help="unsigned 32-bit libFuzzer seed (zero generates a seed per target)")
    parser.add_argument("--toolchain", default="nightly")
    args = parser.parse_args()
    targets = args.targets or TARGETS
    if len(set(targets)) != len(targets):
        parser.error("each target may be requested only once")
    if not 0 <= args.seed < 2**32:
        parser.error("expected an unsigned 32-bit seed")
    if any(not 0 < value < 2**31 for key, value in vars(args).items() if key.endswith("seconds")):
        parser.error("positive signed 32-bit campaign duration required")

    directed = {}
    durations = {}
    for target in targets:
        if target == "forward_local":
            durations[target] = args.seconds
            continue
        prefix = DIRECTED[target]
        durations[target] = getattr(args, f"{prefix}_seconds", args.seconds)
        selected = getattr(args, f"{prefix}_corpus")
        if selected is not None:
            if not selected.is_dir():
                parser.error(f"expected a corpus directory for {target}: {selected}")
            cases = [p.read_bytes() for p in sorted(selected.iterdir()) if p.is_file()]
            if not cases or any(len(case) != 6 for case in cases):
                parser.error(f"expected a nonempty corpus of six-byte inputs for {target}: {selected}")
            directed[target] = cases

    args.output = args.output.resolve()
    args.output.mkdir(parents=True, exist_ok=True)
    report = {
        "seed": args.seed, "sanitizer": "address", "campaign_seconds": durations,
        "seconds_per_input": 10, "rss_limit_mib": 2048, "max_input_bytes": 6,
        "compiler": subprocess.check_output(["rustc", "+" + args.toolchain, "-vV"], text=True),
        "cargo_fuzz": subprocess.check_output(["cargo", "+" + args.toolchain, "fuzz", "--version"], text=True),
        "source_revision": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip(),
        "source_sha256": source_hashes(),
        "limitations": ("External timeout/RSS containment, not native resource bounds. "
                        "Post-initialization runs may skip short inputs. Instrumented counters "
                        "do not establish production line or branch coverage."),
        "campaigns": [],
    }
    failed = False
    for target in targets:
        seconds = report["campaign_seconds"][target]
        corpus = args.output / (target + "-corpus")
        corpus.mkdir(exist_ok=True)
        if target == "forward_local":
            seeds = [bytes([a, b, latitude, longitude, axes, 3])
                     for a, b in [(4, 2), (2, 4), (3, 3)]
                     for latitude in range(9) for longitude in range(17) for axes in range(2)]
        else:
            seeds = [bytes([family, (family + 7) % 22, 0, 0, 0, flags])
                     for family in range(22) for flags in (0, 3)]
            if target == "inverse_isometric":
                seeds += INVERSE_ISOMETRIC_REGRESSIONS
            if target in ("transverse_mercator", "elliptic", "inverse_legendre", "jacobi", "complex_jacobi", "jacobi_epsilon", "complex_atanh", "parameter_encodings"):
                seeds = [bytes([family, (family + 7) % 22, 127, 39, mode, flags])
                         for family in range(22) for mode in range(4) for flags in (0, 4)]
            if target == "complex_jacobi":
                # Keep minimized and original failures alongside the full domain.
                seeds += [bytes(data) for data in ([7, 19, 2, 2, 0, 0],
                                                  [21, 6, 127, 39, 1, 4],
                                                  [21, 6, 0, 0, 1, 4],
                                                  [12, 12, 66, 201, 7, 1],
                                                  [0, 120, 113, 108, 1, 0],
                                                  [0, 10, 0, 0, 1, 0])]
            if target == "jacobi_epsilon":
                seeds += [bytes(data) for data in ([0, 0, 2, 2, 0, 0],
                                                  [0, 0, 2, 2, 1, 0],
                                                  [0, 7, 127, 39, 0, 0])]
            seeds.extend(directed.get(target, ()))
        for seed in seeds:
            (corpus / seed.hex()).write_bytes(seed)
        command = ["cargo", "+" + args.toolchain, "fuzz", "run", target,
                   "--fuzz-dir", "crates/hyperspatial/fuzz", "--sanitizer", "address", str(corpus),
                   "--", f"-max_total_time={seconds}", "-timeout=10", "-rss_limit_mb=2048",
                   "-max_len=6", f"-seed={args.seed}"]
        campaign = {"target": target, "command": command, "input_corpus": snapshot(corpus)}
        artifact_dir = CRATE / "fuzz/artifacts" / target
        campaign["preexisting_artifacts"] = snapshot(artifact_dir) if artifact_dir.exists() else {}
        print(" ".join(command), flush=True)
        with (args.output / (target + ".log")).open("w") as log:
            try:
                result = subprocess.run(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                                        timeout=1200 + seconds)
                campaign["returncode"] = result.returncode
            except subprocess.TimeoutExpired:
                campaign["returncode"] = "outer_timeout"
        campaign["output_corpus"] = snapshot(corpus)
        campaign["artifacts"] = snapshot(artifact_dir) if artifact_dir.exists() else {}
        report["campaigns"].append(campaign)
        transcript = (args.output / (target + ".log")).read_text(errors="replace")
        seeds_used = re.findall(r"^INFO: Seed: ([0-9]+)$", transcript, re.MULTILINE)
        actual = int(seeds_used[0]) if len(seeds_used) == 1 else None
        campaign["actual_seed"] = actual
        campaign["mutation_evidence"] = mutation_evidence(transcript)
        failed = (campaign["returncode"] != 0 or not campaign["mutation_evidence"]["mutated"]
                  or actual is None or actual >= 2**32 or args.seed not in (0, actual))
        (args.output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
        if failed:
            break
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
