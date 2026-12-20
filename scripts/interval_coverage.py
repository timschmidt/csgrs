#!/usr/bin/env python3
"""Measure production source coverage from a package's native all-feature test targets."""
# This measures executed LLVM regions/lines/functions/branches, not Rustdoc item
# coverage or mathematical correctness. It invokes the selected package's real
# tests and rejects incomplete measured metrics; an uninstrumented branch metric
# is reported as unmeasured. No subprocess has an internal timeout or memory cap.

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile


# Resolve the checkout owning this script, including when invoked via a symlink.
WORKSPACE = Path(__file__).resolve().parents[1]
# Explicit file-level exclusions from production totals. Other inline cfg(test)
# code is not automatically removed; these are not directories to skip compiling.
TEST_MODULES = {
    "hyperinterval": {"src/dyadic_quotient_tests.rs", "src/ieee_tests.rs"},
    "hyperlattice-interval": {"src/tests.rs"},
    "hyperdynamics": set(),
}
# LLVM summary counters, preserving zero branch counts rather than inventing 100%.
METRICS = ("lines", "regions", "functions", "branches")


def summarize(export, crate, sources, test_modules):
    """Validate file identities and counters before summing one merged LLVM export.

    Source and exclusion names are relative to the crate. Keep test records
    visible but omit them from production totals. Only the two roots that
    declare modules and re-exports alone can lack records. Zero branches
    mean unmeasured. The caller decides whether uncovered counters fail.
    """
    files = {}
    for dataset in export["data"]:
        for row in dataset["files"]:
            name = Path(row["filename"]).relative_to(crate).as_posix()
            if name in files:
                raise ValueError(f"duplicate LLVM record for {name}")
            summary = row["summary"]
            for metric in METRICS:
                count = summary[metric]["count"]
                covered = summary[metric]["covered"]
                if type(count) is not int or type(covered) is not int or not 0 <= covered <= count:
                    raise ValueError(f"invalid {metric} in {name}: {covered!r}/{count!r}")
            files[name] = summary

    missing = sources - files.keys()
    extra = files.keys() - sources
    # The Hyperlattice interval root implements arithmetic and error handling.
    optional = {"src/lib.rs"} if crate.name in {"hyperinterval", "hyperdynamics"} else set()
    if missing - optional or extra:
        raise ValueError(f"source inventory differs from LLVM: {missing=}, {extra=}")
    if test_modules - files.keys():
        raise ValueError(f"missing excluded test modules: {test_modules - files.keys()}")
    production = {name: row for name, row in files.items() if name not in test_modules}
    totals = {
        metric: {key: sum(row[metric][key] for row in production.values())
                 for key in ("count", "covered")}
        for metric in METRICS
    }
    if any(not totals[key]["count"] for key in ("lines", "regions", "functions")):
        raise ValueError("empty production coverage denominator")
    return {"files": files, "without_records": sorted(missing),
            "excluded_test_modules": sorted(test_modules), "production": totals}


def test_targets(messages):
    """Index Cargo test artifacts by executable for the merged LLVM profile.

    Cargo's --tests also selects examples with test = true. Keep each
    target's kind and name together because distinct kinds can share a
    name. Repeated identical records still describe one object.
    """
    targets = {}
    for row in messages:
        if row["reason"] != "compiler-artifact" or not row["profile"]["test"]:
            continue
        path = row["executable"]
        if path:
            target = row["target"]
            identity = {"name": target["name"], "kind": target["kind"]}
            if targets.setdefault(path, identity) != identity:
                raise ValueError(f"ambiguous test target for {path}")
    return targets


def main():
    """Run native tests and retain the summary even when coverage is incomplete.

    The counters include calls from all selected test harnesses, but
    only src/**/*.rs contributes to the file inventory. Doctests and
    separate conformance manifests are outside this invocation.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--package", choices=sorted(TEST_MODULES), default="hyperinterval")
    package = parser.parse_args().package
    crate = WORKSPACE / "crates" / package
    test_modules = TEST_MODULES[package]
    rustc = subprocess.check_output(["rustc", "-vV"], text=True)
    host = next(line.removeprefix("host: ") for line in rustc.splitlines() if line.startswith("host: "))
    sysroot = subprocess.check_output(["rustc", "--print", "sysroot"], text=True).strip()
    llvm = Path(sysroot) / "lib/rustlib" / host / "bin"
    suffix = ".exe" if os.name == "nt" else ""
    cov, profdata = (llvm / (name + suffix) for name in ("llvm-cov", "llvm-profdata"))
    if not cov.is_file() or not profdata.is_file():
        sys.exit("Install llvm-tools-preview for the active Rust toolchain.")
    target = Path(os.environ.get("CARGO_TARGET_DIR", WORKSPACE / "target")).resolve()
    target.mkdir(parents=True, exist_ok=True)
    # Keep reports and instrumented artifacts in the caller's target directory.
    # This unique report directory survives failure; only raw profiles below are
    # automatically cleaned up. Separate checkouts need separate target paths.
    output = Path(tempfile.mkdtemp(prefix=f"{package}-coverage-", dir=target))
    print(f"Coverage artifacts in {output}", flush=True)
    env = dict(os.environ, CARGO_TARGET_DIR=str(target))
    # Keep mappings for cross-crate inline functions together with the counters.
    # The default link can leave zero-hash records in individual test binaries.
    coverage_flags = ["-C", "instrument-coverage", "-C", "link-dead-code=yes", "-C", "codegen-units=1"]
    # Append to encoded flags when present; Cargo then ignores ordinary RUSTFLAGS.
    # Nightly branch instrumentation must be supplied through the active channel.
    if "CARGO_ENCODED_RUSTFLAGS" in env:
        env["CARGO_ENCODED_RUSTFLAGS"] = "\x1f".join(
            filter(None, [env["CARGO_ENCODED_RUSTFLAGS"], *coverage_flags])
        )
    else:
        env["RUSTFLAGS"] = " ".join([env.get("RUSTFLAGS", ""), *coverage_flags]).strip()
    cargo = ["cargo", "test", "--locked", "-p", package, "--target", host,
             "--all-features", "--lib", "--tests"]
    with tempfile.TemporaryDirectory(dir=output) as profiles:
        # Process/module components prevent different test objects sharing one raw
        # profile filename. Discover executable test artifacts before running Cargo;
        # the subsequent test command must succeed before profiles are accepted.
        env["LLVM_PROFILE_FILE"] = str(Path(profiles) / "%p-%m.profraw")
        manifest = subprocess.check_output(cargo + ["--no-run", "--message-format=json-render-diagnostics"],
                                           cwd=crate, env=env, text=True)
        targets = test_targets(map(json.loads, manifest.splitlines()))
        objects = sorted(targets)
        if not objects:
            sys.exit("Cargo returned no test executables.")
        subprocess.run(cargo, cwd=crate, env=env, check=True)
        raw = sorted(Path(profiles).glob("*.profraw"))
        if not raw:
            sys.exit("No test profiles were produced.")
        merged = output / "merged.profdata"
        merge = subprocess.run([profdata, "merge", "--failure-mode=any", "-sparse", *raw, "-o", merged],
                               stderr=subprocess.PIPE, text=True, check=True)
        # Even successful merge diagnostics reject the evidence; preserve any
        # merged artifact, while the context manager still removes raw profiles.
        if merge.stderr:
            sys.exit(merge.stderr)

    sources = sorted((crate / "src").rglob("*.rs"))
    args = [objects[0], *(arg for obj in objects[1:] for arg in ("--object", obj)),
            f"--instr-profile={merged}"]
    result = subprocess.run([cov, "export", "--summary-only", *args, *map(str, sources)], capture_output=True,
                            text=True, check=True)
    source_names = {p.relative_to(crate).as_posix() for p in sources}
    summary = summarize(json.loads(result.stdout), crate, source_names, test_modules)
    summary.update(rustc=rustc, command=cargo, objects=objects, test_targets=targets,
                   llvm_diagnostics=result.stderr,
                   flags=env.get("CARGO_ENCODED_RUSTFLAGS", env.get("RUSTFLAGS")), profiles=len(raw))
    # Write the summary before checking diagnostics/completion. Its existence is
    # not a passing result: callers must also observe the process exit status.
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(f"Production coverage ({host}, all features)")
    for metric, row in summary["production"].items():
        value = f"{row['covered']}/{row['count']}" if row["count"] else "unmeasured"
        print(f"  {metric}: {value}")
    if result.stderr:
        sys.stderr.write(result.stderr)
        sys.exit("LLVM emitted diagnostics. Inspect the profiles before accepting coverage.")
    # Zero/unmeasured branches do not fail this equality check. For any incomplete
    # measured metric, render production details and exit unsuccessfully; do not
    # lower the denominator or omit uncovered files to obtain a passing report.
    if any(row["covered"] != row["count"] for row in summary["production"].values()):
        production_sources = [str(crate / name) for name in sorted(summary["files"])
                              if name not in test_modules]
        branch_detail = ["--show-branches=count"] if summary["production"]["branches"]["count"] else []
        with (output / "uncovered.txt").open("w", encoding="utf-8") as report:
            subprocess.run([cov, "show", "--show-line-counts-or-regions",
                            *branch_detail, *args, *production_sources], stdout=report, check=True)
        sys.exit("Production coverage is below 100% on the instrumented metrics.")


if __name__ == "__main__":
    main()
