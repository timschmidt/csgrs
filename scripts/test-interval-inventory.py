#!/usr/bin/env python3
"""Regression checks for the interval inventory command."""

import csv
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import interval_inventory
from interval_inventory import FIELDS


SCRIPT = Path(__file__).with_name("interval_inventory.py")
CANDIDATE = "lexical candidate; not yet audited"


class InventoryRefresh(unittest.TestCase):
    """Run the lexical scanner on temporary checkouts and preserve manual evidence."""
    def setUp(self):
        """Create a fresh root checkout without either optional sibling."""
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.workspace = Path(temp.name)
        self.repo = self.workspace / "csgrs"
        self.repo.mkdir()
        self.inventory = self.repo / "interval-inventory.tsv"

    def source(self, relative, contents):
        """Write a source or package fixture relative to the root checkout."""
        path = self.repo / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(contents)

    def refresh(self, destination, *, check=True):
        """Run the public command with an explicit parent and capture diagnostics."""
        return subprocess.run(
            [sys.executable, SCRIPT, "--workspace", self.workspace, "--output", destination],
            check=check, capture_output=True, text=True,
        )

    def write_review(self, path, name, line):
        """Seed a historical review with an embedded tab in the consumers field."""
        row = dict.fromkeys(FIELDS, "")
        row.update(repository="csgrs", path="crates/core/src/lib.rs", line=line,
                   symbol=name, kind="fn", review_status="body reviewed at fixture revision A",
                   semantics="old body and its exact caller", consumers="caller A\tcaller B")
        with path.open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=FIELDS, delimiter="\t", lineterminator="\n")
            writer.writeheader()
            writer.writerow(row)
        return row

    def rows(self, path):
        """Read candidate and review fields with TSV quoting intact."""
        with path.open(newline="") as stream:
            return list(csv.DictReader(stream, delimiter="\t"))

    def test_scan_and_historical_reviews_survive_repeated_refresh(self):
        """Keep matching and removed reviews separate from current declarations across refreshes."""
        manifest = "crates/core/Cargo.toml"
        self.source(manifest, '[package]\nname = "hyperinterval"\n')
        self.source("crates/core/src/lib.rs",
                    "\n\nimpl A {\n    pub const fn sqrt() {}\n}\n\n"
                    "impl B {\n    pub fn sqrt() {}\n}\n\nfn sqrt() {}\n")
        self.source("crates/core/tool/Cargo.toml", '[package]\nname = "external-probe"\n')
        self.source("crates/core/tool/src/lib.rs",
                    "pub fn sqrt() {}\n\nfn interval_probe() {}\n")
        self.source("crates/solver/src/lib.rs", "pub fn certify_quadratic_krawczyk_box() {}\n")
        old = self.write_review(self.inventory, "sqrt", "1")
        output = self.workspace / "preview.tsv"
        extra = self.write_review(output, "removed", "2")
        self.refresh(output)
        first = output.read_bytes()
        rows = self.rows(output)
        self.assertEqual([r for r in rows if r["review_status"] == old["review_status"]],
                         [old, extra])
        fresh = [r for r in rows if r["review_status"] == CANDIDATE]
        self.assertEqual([(r["symbol"], r["line"], r["owner"]) for r in fresh],
                         [("sqrt", "4", "hyperinterval"), ("sqrt", "8", "hyperinterval"),
                          ("sqrt", "11", "hyperinterval"),
                          ("interval_probe", "3", "external-probe"),
                          ("certify_quadratic_krawczyk_box", "1", "csgrs")])
        self.assertEqual(fresh[2]["visibility"], "private")
        self.assertIn("crates/core/tool/Cargo.toml", fresh[3]["baseline_tests"])
        self.assertEqual([r["repository"] for r in rows if r["review_status"] == "repository unavailable"],
                         ["alumina-interface", "alumina-firmware"])
        self.refresh(output)
        self.assertEqual(output.read_bytes(), first)
        self.inventory.write_bytes(first)
        self.refresh(self.inventory)
        self.assertEqual(self.inventory.read_bytes(), first)
        output.write_bytes(b"")
        self.refresh(output)
        self.assertEqual(output.read_bytes(), first)

    def test_candidate_review_prompts_leave_reviewed_evidence_intact(self):
        """Keep repeated prompts short and specific without editing a review for the same symbol."""
        self.source("crates/core/src/lib.rs", "fn interval_probe() {}\n")
        old = self.write_review(self.inventory, "interval_probe", "1")
        self.refresh(self.inventory)
        candidate, *reviews = [row for row in self.rows(self.inventory)
                               if row["repository"] == "csgrs"]
        self.assertEqual(reviews, [old])
        self.assertEqual(candidate["review_status"], CANDIDATE)
        for field, prompt in {
            "endpoint_representation": "review body",
            "allocation": "review body",
            "platform": "review manifest/features",
            "serialization": "review derives/codecs",
            "consumers": "review callers",
            "baseline_benchmarks": "map benchmarks",
        }.items():
            self.assertEqual(candidate[field], prompt, field)

    def test_default_checkout_can_be_a_named_worktree(self):
        """Discover the default checkout by script location and report missing siblings."""
        checkout = self.workspace / "feature-worktree"
        self.repo.rename(checkout)
        command = checkout / "scripts" / SCRIPT.name
        command.parent.mkdir()
        command.write_bytes(SCRIPT.read_bytes())
        (checkout / "lib.rs").write_text("pub struct PrivateIntervalFixture;\n")
        (self.workspace / "alumina-interface").mkdir()
        output = self.workspace / "preview.tsv"
        subprocess.run([sys.executable, command, "--output", output], check=True, capture_output=True)
        rows = self.rows(output)
        self.assertEqual([(r["repository"], r["symbol"]) for r in rows],
                         [("csgrs", "PrivateIntervalFixture"), ("alumina-firmware", "")])

    def test_extern_functions_keep_their_owner_visibility_and_declaration_line(self):
        """Include qualified and foreign declarations while excluding extern crate directives."""
        self.source("Cargo.toml", '[package]\nname = "hyperlattice-interval"\n')
        self.source("src/lib.rs", 'pub extern "C" fn image(input: i32) -> i32 { input }\n'
                    'pub(crate) unsafe extern "C-unwind" fn interval_hook() {}\n'
                    'extern fn private_bounds() {}\n'
                    'pub unsafe extern\n    "C" fn split() {}\n'
                    'unsafe extern "C" {\n    fn foreign_bounds();\n}\n'
                    'extern crate core as interval_core;\n')
        self.refresh(self.inventory)
        rows = [r for r in self.rows(self.inventory) if r["review_status"] == CANDIDATE]
        self.assertEqual(
            [(r["symbol"], r["kind"], r["visibility"], r["line"], r["owner"]) for r in rows],
            [(name, "fn", visibility, line, "hyperlattice-interval") for name, visibility, line in
             [("image", "pub", "1"), ("interval_hook", "pub(crate)", "2"),
              ("private_bounds", "private", "3"), ("split", "pub", "5"),
              ("foreign_bounds", "private", "7")]],
        )

    def test_source_map_picks_private_algorithms_by_package_and_module(self):
        """Include private seed declarations without selecting similarly named directories."""
        self.source("math/Cargo.toml", '[package]\nname = "hypersolve"\n')
        self.source("math/src/interval.rs", "fn gauss_jordan() {}\n")
        self.source("math/src/elsewhere.rs", "fn unrelated() {}\n")
        self.source("path/Cargo.toml", '[package]\nname = "hyperpath"\n')
        self.source("path/src/routing/jerk_schedule.rs", "fn propagate() {}\n")
        self.source("path/src/routing_extra/other.rs", "pub fn unrelated() {}\n")
        self.refresh(self.inventory)
        fresh = [r for r in self.rows(self.inventory) if r["review_status"] == CANDIDATE]
        self.assertEqual([(r["symbol"], r["owner"]) for r in fresh],
                         [("gauss_jordan", "hypersolve"), ("propagate", "hyperpath")])

    def test_path_extraction_keeps_adjacent_report_and_replay_owners(self):
        """Select the routing, tangent and solver modules only for Hyperpath."""
        for package in ("hyperpath", "another-path"):
            self.source(f"{package}/Cargo.toml", f'[package]\nname = "{package}"\n')
            for name in ("routing", "tangent", "solve", "unrelated"):
                self.source(f"{package}/src/{name}.rs", "fn replay() {}\n")
        self.refresh(self.inventory)
        actual = [(r["path"], r["symbol"], r["owner"]) for r in self.rows(self.inventory)
                  if r["review_status"] == CANDIDATE]
        self.assertEqual(actual, [(f"hyperpath/src/{name}.rs", "replay", "hyperpath")
                                  for name in ("routing", "solve", "tangent")])

    def test_machine_migration_modules_include_private_declarations(self):
        """Keep machine seeds package-relative across checkout layouts."""
        expected = set()
        for repository, package, files in [
            ("alumina-interface", "alumina-interface-core",
             ["compiler.rs", "direct_motion.rs", "servo_motion.rs", "shared_timing_evidence.rs",
              "graph.rs", "graph/storage.rs", "graph/nested/replay.rs"]),
            ("alumina-firmware", "alumina-foc", ["angle.rs", "pwm.rs", "current/interval_widening.rs"]),
            ("alumina-firmware", "alumina-sim", ["foc.rs"]),
            ("alumina-firmware", "unrelated", []),
        ]:
            # A checkout's directory names need not equal Cargo package names.
            root = self.workspace / repository
            crate = root / ("impl-" + package)
            crate.mkdir(parents=True)
            (crate / "Cargo.toml").write_text(f'[package]\nname = "{package}"\n')
            for filename in set(files) | {"graph_extra/storage.rs", "other/angle.rs", "pwm.rs"}:
                path = crate / "src" / filename
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text("fn calibrate() {}\n")
                if filename in files:
                    expected.add((repository, package, path.relative_to(root).as_posix()))
        self.refresh(self.inventory)
        found = [(r["repository"], r["owner"], r["path"]) for r in self.rows(self.inventory)
                 if r["symbol"] == "calibrate"]
        self.assertCountEqual(found, expected)

    def test_firmware_contract_targets(self):
        """Select only the FOC contract targets and record commands that execute them."""
        root = self.workspace / "alumina-firmware"
        for package in ("alumina-foc", "other"):
            crate = root / package
            crate.mkdir(parents=True)
            (crate / "Cargo.toml").write_text(f'[package]\nname = "{package}"\n')
            for relative in ("tests/q30_contract.rs", "examples/current_calibration.rs",
                             "tests/another.rs", "examples/another.rs"):
                path = crate / relative
                path.parent.mkdir(exist_ok=True)
                path.write_text("fn calibrate() {}\nfn other_bounds() {}\n")
        self.refresh(self.inventory)
        found = [(row["path"], row["symbol"], row["baseline_tests"]) for row in self.rows(self.inventory)
                 if row["review_status"] == CANDIDATE]
        self.assertCountEqual(found, [
            (f"alumina-foc/{path}", name, f"cargo {action} --manifest-path alumina-foc/Cargo.toml {flag}")
            for name in ("calibrate", "other_bounds")
            for path, action, flag in [
                ("tests/q30_contract.rs", "test", "--test q30_contract"),
                ("examples/current_calibration.rs", "run", "--example current_calibration"),
            ]
        ])

    def test_alumina_clients_use_external_runner(self):
        """Keep private client cases and their matching option outside the normal Cargo suite."""
        self.source("owner/Cargo.toml", '[package]\nname = "hyperinterval"\n')
        for suite in ("q30", "clock", "other"):
            self.source(f"owner/conformance/alumina_{suite}.rs", f"fn {suite}() {{}}\n")
        self.refresh(self.inventory)
        command = ("python3 owner/scripts/alumina_conformance.py "
                   '--firmware ../alumina-firmware --output "$(mktemp -d)"')
        self.assertCountEqual(
            [(row["symbol"], row["baseline_tests"]) for row in self.rows(self.inventory)
             if row["review_status"] == CANDIDATE],
            [("q30", command), ("clock", command + " --clock")],
        )

    def test_solver_migration_modules_follow_package_and_source_boundaries(self):
        """Cover solver seeds and their split tests without matching unrelated packages."""
        paths = {
            "src/jacobian.rs", "src/linalg.rs", "src/alpha.rs", "src/root_isolation.rs",
            "src/certification.rs", "src/residual_replay.rs", "src/algebraic.rs",
            "src/failed_constraints.rs", "src/sketch_failed_constraints.rs",
            "src/algebraic_new_image.rs", "src/algebraic_fiber/refinement.rs",
            "src/algebraic_fiber/tests/projection_budget.rs",
            "src/jacobian_tests.rs", "src/root_isolation_monic_tests.rs", "src/interval_migration/root_isolation.rs",
            "src/interval_migration/algebraic.rs",
        }
        outside = {"src/analysis.rs", "src/other/algebraic.rs", "src/certification_extra.rs",
                   "src/interval_migration/other.rs", "tests/algebraic.rs"}
        for directory, package in [("solver", "hypersolve"), ("unrelated", "other")]:
            self.source(f"{directory}/Cargo.toml", f'[package]\nname = "{package}"\n')
            for path in paths | outside:
                self.source(f"{directory}/{path}", "fn evaluate() {}\n")
        self.refresh(self.inventory)
        found = [r["path"] for r in self.rows(self.inventory) if r["symbol"] == "evaluate"]
        self.assertCountEqual(found, ["solver/" + path for path in paths])

    def test_disposition_follows_the_manifest(self):
        """A nested package can shadow a directory and a renamed checkout keeps its role."""
        for directory, owner, relative in [
            ("math", "hypersolve", "src/real_interval.rs"),
            ("math/src/hyperpath/fake", "unrelated", "src/lib.rs"),
            ("scalars", "hyperreal", "src/lib.rs"),
            ("paths", "hyperpath", "src/routing.rs"),
            ("filters", "hyperlimit", "src/resolve.rs"),
        ]:
            self.source(f"{directory}/Cargo.toml", f'[package]\nname = "{owner}"\n')
            self.source(f"{directory}/{relative}", "fn bound_interval() {}\n")
        self.refresh(self.inventory)
        found = [(r["owner"], r["semantics"]) for r in self.rows(self.inventory)
                 if r["symbol"] == "bound_interval"]
        self.assertCountEqual(found, [
            ("hypersolve", "exact Real proof adapter"),
            ("unrelated", "requires body review"),
            ("hyperreal", "point enclosure implementation"),
            ("hyperpath", "path domain"),
            ("hyperlimit", "predicate / certified filter"),
        ])

    def test_source_tests_belong_to_their_seed_module(self):
        """A tests directory in a checkout prefix must not hide a package's source."""
        self.source("tests/solver/Cargo.toml", '[package]\nname = "hypersolve"\n')
        self.source("tests/solver/src/jacobian.rs", "fn approximate() {}\n")
        self.source("tests/solver/tests/other.rs", "fn unrelated_interval() {}\n")
        self.refresh(self.inventory)
        self.assertEqual([r["symbol"] for r in self.rows(self.inventory)
                          if r["review_status"] == CANDIDATE], ["approximate"])

    def test_failed_refresh_leaves_existing_evidence_intact(self):
        """Preserve input and output bytes on malformed manifests or inventory columns."""
        self.write_review(self.inventory, "retired_bounds", "7")
        before = self.inventory.read_bytes()
        self.source("src/lib.rs", "pub fn bounds() {}\n")
        self.source("Cargo.toml", "[package\n")
        self.assertNotEqual(self.refresh(self.inventory, check=False).returncode, 0)
        self.assertEqual(self.inventory.read_bytes(), before)
        self.source("Cargo.toml", '[package]\nname = "csgrs"\n')
        output = self.workspace / "preview.tsv"
        output.write_text("unrecognized\tcolumns\n")
        invalid = output.read_bytes()
        self.assertNotEqual(self.refresh(output, check=False).returncode, 0)
        self.assertEqual(output.read_bytes(), invalid)

    def test_review_edited_during_scan_remains_in_place(self):
        """Abort publication when historical evidence changes during scanning."""
        self.write_review(self.inventory, "old", "3")
        scan = interval_inventory.scan

        def update_then_scan(root, repository, reviewed_names):
            """Replace the review after the initial read, then run the real scanner."""
            if repository == "csgrs":
                self.write_review(self.inventory, "new", "5")
            return scan(root, repository, reviewed_names)

        with patch.object(interval_inventory, "scan", update_then_scan):
            with self.assertRaisesRegex(RuntimeError, "review records changed"):
                interval_inventory.refresh(self.workspace, self.repo, self.inventory)
        self.assertEqual([r["symbol"] for r in self.rows(self.inventory)], ["new"])


if __name__ == "__main__":
    unittest.main()
