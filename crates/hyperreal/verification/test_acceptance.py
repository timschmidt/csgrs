#!/usr/bin/env python3
"""Exercise the completion gate's stale, missing and invalid evidence boundaries."""
import copy
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import tomllib
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import check_verification_acceptance as acceptance  # noqa: E402
import verify_verus as verus  # noqa: E402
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


class ProofScopeTests(unittest.TestCase):
    """Require unique proof identities and explicit obligations before running Verus."""

    def setUp(self):
        """Use an independent scope so no test rewrites the tracked ledger."""
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.path = self.root / "verification/scope.json"
        self.path.parent.mkdir()
        self.scope = json.loads((verus.ROOT / "verification/scope.json").read_text())

    def check_rejected(self, raw):
        """A malformed scope must stop before preparing dependencies or publishing a report."""
        self.path.write_text(raw)
        with (patch.object(verus, "ROOT", self.root),
              patch.object(verus, "REPORTS", self.root / "reports"),
              patch.object(verus, "verifier", return_value=Path("verus")),
              patch.object(verus, "prepare_dependencies", side_effect=AssertionError("started proof")),
              self.assertRaises(RuntimeError)):
            verus.verify(False)

    def test_unique_proof_names(self):
        """An executable or theorem contributes once, even across the two lists."""
        for key in ("verified_executable_contracts", "verified_model_theorems"):
            for other in ("verified_executable_contracts", "verified_model_theorems"):
                with self.subTest(key=key, other=other):
                    scope = copy.deepcopy(self.scope)
                    scope[key].append(scope[other][0])
                    self.check_rejected(json.dumps(scope))

    def test_explicit_obligations(self):
        """An absent workload or repeated area cannot support a completion claim."""
        for key in ("verified_executable_contracts", "verified_model_theorems", "obligations"):
            for value in ([], None, "missing", [""]):
                with self.subTest(key=key, value=value):
                    self.check_rejected(json.dumps({**self.scope, key: value}))
        group = self.scope["obligations"][0]
        for change in ({"area": " "}, {"status": ""}, {"status": "complete"}):
            with self.subTest(change=change):
                groups = [{**group, **change}]
                if change.get('status') == 'complete':
                    groups.append(group)
                self.check_rejected(json.dumps({**self.scope, "obligations": groups}))

    def test_ambiguous_scope_json(self):
        """A repeated JSON field must not replace the original obligation list."""
        raw = json.dumps(self.scope)
        self.check_rejected('{"obligations": [], ' + raw[1:])

    def test_checked_in_scope(self):
        """Keep the documented production, model and work-group counts tied to the ledger."""
        self.assertEqual(len(self.scope["verified_executable_contracts"]), 95)
        self.assertEqual(len(self.scope["verified_model_theorems"]), 119)
        self.assertEqual(len(self.scope["obligations"]), 13)
        self.assertEqual(verus.read_scope(verus.ROOT), self.scope)


class BaselineGuideTests(unittest.TestCase):
    """Keep the current qualification instructions distinct from historical results."""

    def test_benchmark_inventory(self):
        """Cover new Cargo targets even if the original comparison predates them."""
        guide = (acceptance.ROOT / "verification/BASELINE.md").read_text()
        instructions = guide.split("## Required qualification evidence", 1)[1].split("\n## ", 1)[0]
        manifest = tomllib.loads((acceptance.ROOT / "Cargo.toml").read_text())
        targets = {target["name"] for target in manifest["bench"]}
        if manifest["package"].get("autobenches", True):
            benches = acceptance.ROOT / "benches"
            targets.update(path.stem for path in benches.glob("*.rs"))
            targets.update(path.parent.name for path in benches.glob("*/main.rs"))
        for target in sorted(targets):
            with self.subTest(target=target):
                self.assertIn(f"`{target}`", instructions)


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

    def workspace_member(self):
        """Move the same standalone fixture into the production workspace layout."""
        workspace = self.root / "project"
        crate = workspace / "crates/hyperreal"
        crate.mkdir(parents=True)
        (workspace / "Cargo.toml").write_text('[workspace]\nmembers = ["crates/*"]\n')
        for name in ["src", "verification", "measurements.json"]:
            (self.root / name).rename(crate / name)
        self.root = crate
        return crate

    def test_workspace_and_benchmark_inputs(self):
        """Shared Cargo, benchmark and coverage inputs belong to the member's assessment."""
        crate = self.workspace_member()
        self.report["candidate_sources"] = acceptance.qualification_inputs(crate)
        self.check()
        for name in ["../../Cargo.toml", "../../Cargo.lock", "../../.cargo/config.toml",
                     "../../rust-toolchain.toml", "../../.github/workflows/hyperreal.yml",
                     "../perf-atlas/Cargo.toml", "../perf-atlas/src/scalars.rs",
                     "../../scripts/coverage-lines/report.sh",
                     "../../scripts/coverage-lines/Cargo.toml",
                     "../../scripts/coverage-lines/Cargo.lock",
                     "../../scripts/coverage-lines/build.rs",
                     "../../scripts/coverage-lines/src/main.rs"]:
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

    def test_coverage_count_change_invalidates_the_assessment_and_proof(self):
        """An unchanged coverage wrapper can report the opposite result after a helper edit."""
        crate = self.workspace_member()
        counter = crate.parents[1] / "scripts/coverage-lines/src/main.rs"
        counter.parent.mkdir(parents=True)
        counter.write_text("let hit = mapped.values().filter(|&&hit| hit).count();\n")
        self.report["candidate_sources"] = acceptance.qualification_inputs(crate)
        self.check()
        original = acceptance.qualification_inputs(crate, include_assessment=True)
        counter.write_text("let hit = mapped.values().filter(|&&hit| !hit).count();\n")
        with self.assertRaisesRegex(RuntimeError, "stale"):
            self.check()
        updated = acceptance.qualification_inputs(crate, include_assessment=True)
        changed = {path for path in original if original[path] != updated[path]}
        self.assertEqual(changed, {"../../scripts/coverage-lines/src/main.rs"})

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
