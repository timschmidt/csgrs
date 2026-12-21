#!/usr/bin/env python3
"""Check that baseline qualification is complete and bound to current inputs.

This checks the assessment record and its evidence identity. It does not infer
performance equivalence or replace the source, proof and measurement audits.
"""
import argparse
import json
import os
from pathlib import Path
import sys

from verus_dependencies import production_root, sha256

BASELINE = "a2da8e2b5de9a1a4653d3662f2f05cb6533fd7ef"
PRIORITIES = ["exactness", "completeness", "performance", "memory_use", "binary_size", "code_size"]
ROOT = Path(__file__).resolve().parents[1]


def qualification_inputs(root, *, include_assessment=False):
    """Hash the current source, proof, workload and build inputs relative to Hyperreal.

    Include the workspace tools that produce benchmark and coverage results.
    Only the proof report can include the assessment record without making
    its candidate hash list self-referential. Check evidence artifacts separately.
    """
    build = ["Cargo.toml", "Cargo.lock", ".cargo/**/*", "rust-toolchain", "rust-toolchain.toml"]
    patterns = build + [
        "src/**/*", "tests/**/*", "benches/**/*", "examples/**/*", "build.rs",
        "fuzz/fuzz_targets/**/*", "fuzz/directed/**/*.py", "fuzz/corpus/**/*",
        "proptest-regressions/**/*", "fuzz/Cargo.toml", "fuzz/Cargo.lock",
        "scripts/*.py", "scripts/*.sh", ".github/workflows/*.yml", ".github/workflows/*.yaml",
        "verification/**/*", "README.md", "benchmarks.md",
        "promoted_slow_offenders.txt", "slow_performers.txt",
    ]
    locations = [(root, patterns)]
    workspace = production_root(root)
    if workspace != root:
        locations.append((workspace, build + [".github/workflows/hyperreal.yml",
                                              ".github/workflows/hyperreal.yaml"]))
        locations.append((root.parent / "perf-atlas", ["Cargo.toml", "build.rs", "src/**/*"]))
        # coverage.sh sources report.sh, which runs the separately locked host tool.
        locations.append((workspace / "scripts/coverage-lines",
                          ["report.sh", "Cargo.toml", "Cargo.lock", "build.rs", "src/**/*"]))
    sources = {
        path for directory, globs in locations for pattern in globs for path in directory.glob(pattern)
        if path.is_file() and (include_assessment or path != root / "verification/acceptance.json")
        and not {"target", "__pycache__", ".git"}.intersection(path.relative_to(directory).parts)
    }
    return {os.path.relpath(path, root): sha256(path) for path in sorted(sources)}


def unique_fields(pairs):
    """Reject ambiguous assessments before JSON decoding drops earlier values."""
    result = {}
    for name, value in pairs:
        if name in result:
            raise RuntimeError(f"Duplicate assessment field: {name}")
        result[name] = value
    return result


def check_acceptance(root):
    """Require complete assessments tied to current inputs and intact local artifacts."""
    report = json.loads((root / "verification/acceptance.json").read_text(), object_pairs_hook=unique_fields)
    if not isinstance(report, dict):
        raise RuntimeError("Baseline qualification must be an assessment object")
    if type(report.get("schema")) is not int or report["schema"] != 1 or report.get("baseline") != BASELINE:
        raise RuntimeError("Baseline qualification has an invalid schema or reference commit")
    if report.get("priority_order") != PRIORITIES:
        raise RuntimeError("Baseline qualification does not preserve the ordered priorities")
    if report.get("status") != "accepted":
        raise RuntimeError("Baseline qualification is pending; empirical acceptance is not established")
    if report.get("unresolved") != []:
        raise RuntimeError("Baseline qualification has unresolved items or omits their ledger")
    inputs = qualification_inputs(root)
    if not inputs or report.get("candidate_sources") != inputs:
        raise RuntimeError("Baseline qualification is stale or does not cover the current source inputs")
    evidence = report.get("evidence")
    if not isinstance(evidence, dict) or not evidence:
        raise RuntimeError("Baseline qualification has no source-bound evidence artifacts")
    for name, expected in evidence.items():
        path = (root / name).resolve()
        if Path(name).is_absolute() or not path.is_relative_to(root.resolve()) or not path.is_file():
            raise RuntimeError(f"Invalid baseline evidence path: {name}")
        if sha256(path) != expected:
            raise RuntimeError(f"Baseline evidence artifact changed: {name}")
    assessments = report.get("assessments")
    if not isinstance(assessments, dict) or set(assessments) != set(PRIORITIES):
        raise RuntimeError("Baseline qualification must assess all six priorities")
    for priority in PRIORITIES:
        assessment = assessments[priority]
        if not isinstance(assessment, dict) or assessment.get("status") != "qualified":
            raise RuntimeError(f"Baseline assessment is incomplete: {priority}")
        rationale = assessment.get("rationale")
        references = assessment.get("evidence")
        if not isinstance(rationale, str) or not rationale.strip():
            raise RuntimeError(f"Baseline assessment has no rationale: {priority}")
        if not isinstance(references, list) or not references or any(
            not isinstance(name, str) or name not in evidence for name in references
        ):
            raise RuntimeError(f"Baseline assessment has missing evidence: {priority}")
    if qualification_inputs(root) != inputs:
        raise RuntimeError("Qualification inputs changed while checking baseline acceptance")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sources", action="store_true", help="print current qualification input hashes")
    args = parser.parse_args()
    if args.sources:
        print(json.dumps(qualification_inputs(ROOT), indent=2))
    else:
        check_acceptance(ROOT)
        print("Baseline assessment and evidence identity checks passed; review the recorded measurement conclusions.")


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, OSError, ValueError, TypeError) as error:
        sys.exit(f"error: {error}")
