#!/usr/bin/env python3
"""Verify Hyperdynamics suites, fresh source replays and the point-mass consumer on WASI Preview 1."""

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

from wasi_libtest import RUNNER, TARGET, build_tests, completed, execute, run_replay_child, test_names

THREAD_DROP = ("flow_noise_witness", "closure::unique_history_drops_iteratively_with_a_retained_intermediate_state")
ATLAS_RETURN = "tests::default_scalar_limit_is_restored_after_return"
ATLAS_UNWIND = "tests::default_scalar_limit_is_restored_after_unwind"
RK_MXCSR = "negative_subnormal_padding_is_invalid_in_every_mxcsr_mode"
REPLAY_DIRECTORY = "CSGRS_FLOW_NOISE_REPLAY_DIR"


def replay_child(args):
    """Execute the original child with the exact source supplied by its native parent."""
    guest = os.environ["DYNAMICS_WASI_GUEST"]
    keys = [key for key in os.environ if key in {REPLAY_DIRECTORY, "HYPERPHYSICS_FLOW_REPLAY_CHILD"}
            or (key.startswith("HYPERDYNAMICS_") and key.endswith("_REPLAY"))]
    if len(keys) != 1 or "--exact" not in args:
        raise SystemExit("Expected one replay input and an exact child test")
    key = keys[0]
    case = args[args.index("--exact") + 1]
    options = ["--env", key, os.environ[key]]
    if key == REPLAY_DIRECTORY:
        options = ["--env", key, "/replay", "--replay-dir", os.environ[key]]
    run_replay_child(guest, args, case, options, Path(os.environ["DYNAMICS_WASI_RECEIPT"]))


def suite_binaries(cargo, target_args, env):
    """Build the numerical suites and the downstream point-mass fixture for the same target."""
    dynamics = build_tests([*cargo, "-p", "hyperdynamics", "--all-features", *target_args],
                           ["--lib", "--tests"], env)
    physics = build_tests([*cargo, "-p", "hyperphysics", "--features", "certified-flow,dispatch-trace", *target_args],
                          ["--test", "certified_flow"], env)
    dynamics["hyperphysics-certified_flow"] = physics["certified_flow"]
    return dynamics


def main():
    """Record completed guest tests and replay receipts, with native verification of thread destruction and panic unwinding."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--toolchain", default="stable")
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    cargo = ["cargo", f"+{args.toolchain}", "test", "--locked", "--release"]
    guest_env = os.environ.copy()
    guest_env.pop("HYPERDYNAMICS_REPLAY_DRIVER", None)
    guests = suite_binaries(cargo, ["--target", TARGET], guest_env)
    host_env = guest_env | {"HYPERDYNAMICS_REPLAY_DRIVER": str(Path(__file__).resolve())}
    hosts = suite_binaries(cargo, [], host_env)
    if set(guests) != set(hosts):
        raise SystemExit("Native and guest executable inventories differ")
    cfg = set(subprocess.check_output(["rustc", f"+{args.toolchain}", "--print", "cfg"], text=True).splitlines())
    native_only = {}
    if 'panic="unwind"' in cfg:
        native_only["perf_atlas"] = ATLAS_UNWIND
    if 'target_arch="x86_64"' in cfg and 'target_env="msvc"' not in cfg:
        native_only["rk_proposal"] = RK_MXCSR
    report = {"guest": {}, "fresh_replays": {}, "host_threads": [], "native_only": {}}
    for suite, guest in sorted(guests.items()):
        command = ["node", str(RUNNER), guest]
        names = test_names(command)
        native = test_names([hosts[suite]])
        # Preview 1 has neither native x86 floating-point control registers nor panic unwinding.
        case = native_only.get(suite)
        if native != (names | {case} if case else names) or (not names and suite != "hyperdynamics"):
            raise SystemExit(f"Empty or unequal native/WASI test inventories for {suite}: {native ^ names}")
        if case:
            log = output / f"{suite}.{case}.native.log"
            run = execute([hosts[suite], "--exact", case], log)
            if run.returncode or not completed(run.stdout, {case}):
                raise SystemExit(f"Incomplete native platform test {case}. See {log}")
            report["native_only"][suite] = case
        if suite == "perf_atlas" and ATLAS_RETURN not in names:
            raise SystemExit("Missing portable atlas scalar-limit restoration witness")
        if suite == "hyperphysics-certified_flow" and not {
                "constant_force_flow_retains_all_sources_and_differs_from_discrete_replay",
                "exact_source_replay_rebuilds_physics_and_native_proofs_in_a_fresh_process"} <= names:
            raise SystemExit("Missing point-mass solution or fresh source replay witness")
        replays = {name for name in names if "fresh_process" in name}
        thread = {THREAD_DROP[1]} if suite == THREAD_DROP[0] else set()
        direct = names - replays - thread
        skip = [arg for name in sorted(replays | thread) for arg in ("--skip", name)]
        log = output / f"{suite}.log"
        run = execute([*command, "--exact", "--test-threads=1", *skip], log)
        if run.returncode or not completed(run.stdout, direct):
            raise SystemExit(f"Incomplete WASI {suite} suite. See {log}")
        report["guest"][suite] = sorted(direct)
        for case in sorted(replays):
            stem = suite + "." + case.replace("::", ".")
            receipt = output / (stem + ".children")
            env = os.environ | {"DYNAMICS_WASI_GUEST": guest, "DYNAMICS_WASI_RECEIPT": str(receipt)}
            log = output / (stem + ".log")
            with tempfile.TemporaryDirectory(dir=output) as temp:
                run = execute([hosts[suite], "--exact", case, "--nocapture"], log, env | {"TMPDIR": temp})
            if run.returncode or not completed(run.stdout, {case}):
                raise SystemExit(f"Fresh WASI replay differs from its native parent. See {log}")
            calls = receipt.read_text().splitlines() if receipt.is_file() else []
            if set(calls) != {case}:
                raise SystemExit(f"Missing or incorrect guest replay receipt for {case}")
            report["fresh_replays"].setdefault(suite, {})[case] = len(calls)
        for case in thread:
            log = output / "wasi-thread-drop.log"
            run = execute([*command, "--exact", case, "--nocapture"], log)
            if not run.returncode or "kind: Unsupported" not in run.stdout:
                raise SystemExit(f"Unexpected WASI thread creation outcome. See {log}")
            log = output / "native-thread-drop.log"
            run = execute([hosts[suite], "--exact", case], log)
            if run.returncode or not completed(run.stdout, {case}):
                raise SystemExit(f"Native small-stack destruction failed. See {log}")
            report["host_threads"].append(case)
    if not report["fresh_replays"] or report["host_threads"] != [THREAD_DROP[1]] or report["native_only"] != native_only:
        raise SystemExit("Missing fresh replay or thread-destruction or native platform coverage")
    (output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(f"{sum(map(len, report['guest'].values()))} direct WASI tests, "
          f"{sum(map(len, report['fresh_replays'].values()))} fresh WASI replay cases, "
          f"{len(report['host_threads'])} native thread test and {len(report['native_only'])} native platform tests.")


if __name__ == "__main__":
    if "--exact" in sys.argv[1:]:
        replay_child(sys.argv[1:])
    else:
        main()
