#!/usr/bin/env python3
"""Exercise the completion gate's stale, missing and invalid evidence boundaries."""
import copy
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import check_verification_acceptance as acceptance  # noqa: E402
import test_rejections as kernels  # noqa: E402
import test_structural_rejections as structural  # noqa: E402
# Keep dependency identity checks on the existing CI acceptance-test entry point.
from test_dependency_identity import DependencyIdentityTests  # noqa: E402,F401


class MutationTests(unittest.TestCase):
    """Check the mutation harness independently of any real proof outcome."""

    def test_missing_and_unchanged_mutations(self):
        with self.assertRaisesRegex(RuntimeError, "not unique"):
            kernels.mutate_once("source", "absent", "changed", "fixture")
        with self.assertRaisesRegex(RuntimeError, "no effect"):
            kernels.mutate_once("source", "source", "source", "fixture")
        self.assertEqual(kernels.mutate_once("a + b", "+", "-", "fixture"), "a - b")

    def test_ambiguous_mutations_stop_before_verifying_changed_source(self):
        for suite, target, anchor in [
            (structural, "structural.rs", "pub const NONE: Self = Self(0);"),
            (kernels, "verified/word.rs", "let left = left_numerator.checked_mul(right_denominator)?;"),
        ]:
            with self.subTest(target=target), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                source = root / "src" / target
                source.parent.mkdir(parents=True)
                source.write_text((anchor + "\n") * 2)
                baseline = subprocess.CompletedProcess([], 0, "", "")
                with (patch.object(suite, "ROOT", root), patch.object(suite, "MUTATIONS", []),
                      patch.object(kernels, "MODEL_FILES", set()), patch.object(suite, "verifier", return_value="fixture"),
                      patch.object(subprocess, "run", side_effect=[baseline, AssertionError("ran ambiguous mutation")])):
                    with self.assertRaisesRegex(RuntimeError, "not unique"):
                        suite.main()


class AcceptanceTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        (self.root / "src").mkdir()
        (self.root / "src/lib.rs").write_text("pub fn fixture() -> u32 { 7 }\n")
        (self.root / "verification").mkdir()
        (self.root / "measurements.json").write_text('{"fixture": true}\n')
        self.report = {
            "schema": 1, "baseline": acceptance.BASELINE,
            "priority_order": acceptance.PRIORITIES, "status": "accepted", "unresolved": [],
            "candidate_sources": acceptance.qualification_inputs(self.root),
            "evidence": {"measurements.json": acceptance.sha256(self.root / "measurements.json")},
            "assessments": {priority: {"status": "qualified", "rationale": "Schema test fixture only.",
                                      "evidence": ["measurements.json"]} for priority in acceptance.PRIORITIES},
        }

    def check(self, report=None):
        (self.root / "verification/acceptance.json").write_text(json.dumps(self.report if report is None else report))
        acceptance.check_acceptance(self.root)

    def test_complete_fixture_and_self_reference_exclusion(self):
        self.check()
        inputs = self.report["candidate_sources"]
        self.assertEqual(acceptance.qualification_inputs(self.root), inputs)
        assessment = "verification/acceptance.json"
        self.assertEqual(acceptance.qualification_inputs(self.root, include_assessment=True),
                         inputs | {assessment: acceptance.sha256(self.root / assessment)})

    def test_status_reference_order_and_unresolved_items(self):
        for key, value in [("schema", 2), ("schema", True), ("schema", 1.0),
                           ("baseline", "0" * 40), ("priority_order", list(reversed(acceptance.PRIORITIES))),
                           ("status", "pending"), ("unresolved", ["timing regression"]), ("unresolved", None)]:
            with self.subTest(key=key, value=value), self.assertRaises(RuntimeError):
                report = copy.deepcopy(self.report)
                report[key] = value
                self.check(report)

    def test_changed_added_and_removed_sources(self):
        path = self.root / "src/lib.rs"
        path.write_text("pub fn fixture() -> u32 { 8 }\n")
        with self.assertRaisesRegex(RuntimeError, "stale"):
            self.check()
        path.write_text("pub fn fixture() -> u32 { 7 }\n")
        extra = self.root / "src/extra.rs"
        extra.write_text("pub fn extra() {}\n")
        with self.assertRaisesRegex(RuntimeError, "stale"):
            self.check()
        extra.unlink()
        path.unlink()
        with self.assertRaisesRegex(RuntimeError, "stale"):
            self.check()

    def test_workload_and_build_changes_invalidate_evidence(self):
        for name in ["fuzz/directed/campaign.py", "proptest-regressions/real/convert.txt",
                     "fuzz/corpus/string_parsing/integer", "README.md", "benchmarks.md",
                     "benches/input.rs", "tests/oracle.rs", "fuzz/fuzz_targets/real.rs", "Cargo.toml",
                     "scripts/check.sh", ".github/workflows/ci.yml", ".cargo/config.toml",
                     "verification/dependencies/Cargo.lock", "verification/dependencies/src/lib.rs"]:
            with self.subTest(name=name):
                path = self.root / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text("changed qualification input\n")
                with self.assertRaisesRegex(RuntimeError, "stale"):
                    self.check()
                path.unlink()

    def test_duplicate_fields_are_ambiguous(self):
        for field in ['"status": "accepted"', '"rationale": "Schema test fixture only."']:
            with self.subTest(field=field):
                text = json.dumps(self.report).replace(field, field + ", " + field, 1)
                (self.root / "verification/acceptance.json").write_text(text)
                with self.assertRaisesRegex(RuntimeError, "Duplicate"):
                    acceptance.check_acceptance(self.root)

    def test_workspace_and_benchmark_inputs(self):
        workspace = self.root / "project"
        crate = workspace / "crates/hyperreal"
        crate.mkdir(parents=True)
        (workspace / "Cargo.toml").write_text('[workspace]\nmembers = ["crates/*"]\n')
        for name in ["src", "verification", "measurements.json"]:
            (self.root / name).rename(crate / name)
        self.root = crate
        self.report["candidate_sources"] = acceptance.qualification_inputs(crate)
        self.check()
        for name in ["../../Cargo.toml", "../../Cargo.lock", "../../.cargo/config.toml",
                     "../../rust-toolchain.toml", "../../.github/workflows/hyperreal.yml",
                     "../perf-atlas/Cargo.toml", "../perf-atlas/src/scalars.rs"]:
            with self.subTest(name=name):
                path = crate / name
                path.parent.mkdir(parents=True, exist_ok=True)
                previous = path.read_bytes() if path.exists() else None
                path.write_bytes((previous or b"") + b"# changed\n")
                with self.assertRaisesRegex(RuntimeError, "stale"):
                    self.check()
                if previous is None:
                    path.unlink()
                else:
                    path.write_bytes(previous)
        self.check()

    def test_source_edit_during_artifact_check_is_rejected(self):
        original = acceptance.sha256

        def change_source_after_reading_evidence(path):
            result = original(path)
            if path.name == "measurements.json":
                (self.root / "src/lib.rs").write_text("pub fn fixture() -> u32 { 9 }\n")
            return result

        with patch.object(acceptance, "sha256", side_effect=change_source_after_reading_evidence):
            with self.assertRaisesRegex(RuntimeError, "changed while checking"):
                self.check()

    def test_changed_and_missing_artifacts(self):
        artifact = self.root / "measurements.json"
        artifact.write_text("modified\n")
        with self.assertRaisesRegex(RuntimeError, "artifact changed"):
            self.check()
        artifact.unlink()
        with self.assertRaisesRegex(RuntimeError, "evidence path"):
            self.check()

    def test_external_artifacts_and_incomplete_assessments(self):
        for evidence in [{}, {str(self.root / "measurements.json"): "bad"}, {"../outside": "bad"}]:
            with self.subTest(evidence=evidence), self.assertRaises(RuntimeError):
                report = copy.deepcopy(self.report)
                report["evidence"] = evidence
                self.check(report)
        for value in [{}, {"status": "pending"}, {"status": "qualified", "rationale": " "},
                      {"status": "qualified", "rationale": "reason", "evidence": ["absent.json"]}]:
            with self.subTest(assessment=value), self.assertRaises(RuntimeError):
                report = copy.deepcopy(self.report)
                report["assessments"]["performance"] = value
                self.check(report)
        report = copy.deepcopy(self.report)
        del report["assessments"]["code_size"]
        with self.assertRaisesRegex(RuntimeError, "all six"):
            self.check(report)


if __name__ == "__main__":
    unittest.main()
