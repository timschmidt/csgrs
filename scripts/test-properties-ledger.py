#!/usr/bin/env python3
"""Compare the execution ledger with its source without assigning review credit."""

import json
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]


def requirements(source):
    """Read property paragraphs and numbered review items, joining wrapped lines."""
    properties = []
    targets = []
    for paragraph in source.split("\n\n"):
        if paragraph.startswith("**P"):
            match = re.fullmatch(r"\*\*(P\d+)\. (.+?)\*\*(.*)", paragraph, re.DOTALL)
            if match is None:
                raise ValueError(f"Unrecognized property heading {paragraph[:40]!r}")
            key, title, body = match.groups()
            properties.append((key, " ".join((title + body).split())))

    _, heading, review = source.partition("## 9. Known open targets")
    if not heading:
        raise ValueError("Missing numbered review section")
    for line in review.splitlines():
        if re.match(r"^\d+\. ", line):
            match = re.fullmatch(r"(\d+)\. \*\*(.+?)\*\* - (.+)", line)
            if match is None:
                raise ValueError(f"Unrecognized review target {line!r}")
            number, title, body = match.groups()
            targets.append((f"T{number}", title, body))
        elif targets and line.startswith("    "):
            key, title, body = targets[-1]
            targets[-1] = (key, title, f"{body} {line.strip()}")
    return properties, targets


class ClosurePlanTests(unittest.TestCase):
    """Check the supporting plans for closure (P17–P20) and HyperBREP generality (T23)."""

    def test_hyperbrep_plan_covers_every_property_and_review_target(self):
        """Compare grouped property ranges and target rows with the normative list."""
        source = (ROOT / "properties.md").read_text(encoding="utf-8")
        properties, targets = requirements(source)
        plan = (ROOT / "crates/hyperbrep/docs/DEVELOPMENT_PLAN.md").read_text(encoding="utf-8")
        grouped = re.findall(r"^\| P(\d+)(?:–P(\d+))? \|", plan, re.MULTILINE)
        rows = [f"P{i}" for a, b in grouped for i in range(int(a), int(b or a) + 1)]
        self.assertEqual(rows, [key for key, _ in properties])
        target_rows = re.findall(r"^\| (T\d+) ", plan, re.MULTILINE)
        self.assertEqual(target_rows, [key for key, _, _ in targets])

    def test_hyperbrep_development_plan_tracks_current_ownership(self):
        """Keep the package sequence and current migration authority consistent after integration."""
        docs = ROOT / "crates/hyperbrep/docs"
        status = json.loads((docs / "IMPLEMENTATION_STATUS.json").read_text(encoding="utf-8"))
        plan = (docs / status["plan"]).read_text(encoding="utf-8")
        packages = re.findall(r"^\| (WP\d+[a-z]?) \|", plan, re.MULTILINE)
        self.assertTrue(packages)
        self.assertEqual(len(packages), len(set(packages)))
        self.assertEqual(packages, [row["id"] for row in status["work_packages"]])
        ownership = status["acceptance_contract"]["implementation_ownership"]
        instructions = " ".join([plan, *status["next_actions"], ownership["surrounding_crates"]])
        normalized = " ".join(instructions.split())
        for obsolete in [
            "remains with the concurrent thread",
            "thread continues to handle",
            "being developed concurrently in another thread",
            "Concurrent upstream development in another thread",
        ]:
            self.assertNotIn(obsolete, normalized, msg=f"Stale ownership instruction: {obsolete}")
        migration = status["compatibility"]["migration_ledger"]
        self.assertIn(f"]({migration})", plan)
        self.assertEqual((docs / migration).resolve(), ROOT / "docs/MIGRATIONS.md")

    def test_pre_release_changes_update_callers_directly(self):
        """Keep the stack and HyperBREP plans aligned with the pre-release API contract."""
        docs = ROOT / "crates/hyperbrep/docs"
        status = json.loads((docs / "IMPLEMENTATION_STATUS.json").read_text(encoding="utf-8"))
        self.assertIs(status["compatibility"]["compatibility_shims"], False)
        for path in [
            ROOT / "AGENTS.md",
            ROOT / "docs/research/simplification-and-api-program.md",
            docs / status["plan"],
        ]:
            with self.subTest(path=path):
                text = " ".join(path.read_text(encoding="utf-8").split())
                self.assertRegex(text, r"(?i)\b(?:change|update)\b[^.]{0,90}\bcallers\b[^.]{0,60}\btogether\b")
                self.assertNotRegex(text, r"(?i)deprecat\w*[^.]{0,70}\bfor one release\b")
        self.assertNotIn("deprecation", status["compatibility"]["scope"].lower())

    def test_plan_preserves_pcurve_errors_and_current_archive_version(self):
        """Keep the documented result types and current format tied to their owners."""
        root = ROOT / "crates/hyperbrep"
        plan = (root / "docs/DEVELOPMENT_PLAN.md").read_text(encoding="utf-8")
        pcurve = (root / "src/geometry/pcurve.rs").read_text(encoding="utf-8")
        for owner, method, value in [
            ("MaterializedSurfacePcurve", "spatial_parameter_at", "Parameter"),
            ("SurfaceIntersectionPcurve", "subcurve", "Self"),
        ]:
            signature = pcurve.split(f"impl {owner} {{")[1].split(f"pub fn {method}(")[1].split("{")[0]
            self.assertTrue(signature.strip().endswith(f"-> GeometryResult<{value}>"))
            claim = f"`{owner}::{method}` returns `GeometryResult<{value}>`"
            self.assertTrue(claim in " ".join(plan.split()), claim)
        persistence = (root / "src/persistence.rs").read_text(encoding="utf-8")
        version, = re.findall(r"^const FORMAT_VERSION: u32 = (\d+);", persistence, re.MULTILINE)
        guide = (root / "docs/SELECTED_ARCHIVE.md").read_text(encoding="utf-8")
        self.assertIn(f"archive version {version}", guide.splitlines()[0])
        self.assertIn(f"[archive version {version}](SELECTED_ARCHIVE.md)", plan)

    def test_spatial_inverse_coverage(self):
        """Connect inverse claims to the owning result types and executable witnesses."""
        root = ROOT / "crates/hyperbrep"
        docs = root / "docs"
        architecture = (docs / "ARCHITECTURE.md").read_text(encoding="utf-8")
        inverse = architecture.split("## Retained inverse parameters")[1].split("\n## ")[0]
        self.assertIn("CurveParameterLocation::Components", inverse)
        self.assertNotIn("Partly constant preimages remain an explicit unsupported result", inverse)
        matrix = (docs / "SUPPORT_MATRIX.md").read_text(encoding="utf-8")
        self.assertIn("geometry/translation.rs", inverse)
        status = json.loads((docs / "IMPLEMENTATION_STATUS.json").read_text(encoding="utf-8"))
        witnesses = {
            "Translation": [
                ("selected_procedural_profiles", "selected_origin_lines_retain_source_and_replay"),
                ("retained_points", "translation_inverse_certifies_the_query_independently_of_source_controls"),
                ("retained_points", "translation_inverse_retains_resource_stops_and_retries"),
                ("retained_points", "translation_inverse_preserves_certified_dispatch"),
                ("surface_evaluation", "joint_plane_images_compose_and_replay"),
                ("rational_surface_evaluation", "joint_tensor_images_compose_transform_and_replay"),
                ("rational_surface_evaluation", "selected_rational_extrusions_and_knot_boundaries"),
            ],
            "Rotation": [
                ("closed_edges", "rational_seams_replay_in_both_frames_and_split_at_the_antipode"),
                ("selected_revolution", "rotation_inverse_checks_the_orbit_and_the_signed_chart"),
                ("selected_revolution", "retained_rotation_closed_edges_split_and_replay"),
                ("retained_parameters", "rotation_inverse_preserves_uncertainty_unless_radius_excludes_the_point"),
                ("retained_parameters", "circular_and_rotation_inverse_dispatch_keeps_exact_phase"),
            ],
        }
        for family, cases in witnesses.items():
            prefix = f"| {family} of retained point |"
            row, = (line for line in matrix.splitlines() if line.startswith(prefix))
            self.assertIn("selected", row.split("|")[4].lower())
            key = f"{family.lower()}-inverse"
            record, = (item for item in status["increments"] if item["id"] == key)
            for target, name in cases:
                with self.subTest(witness=name):
                    self.assertIn(name, record["regressions"])
                    source = (root / "tests" / f"{target}.rs").read_text(encoding="utf-8")
                    self.assertIn(f"#[test]\nfn {name}() {{", source)

    def test_spatial_equations_survive_plain_text_export(self):
        """Preserve display equations and inline selections in the October assessment."""
        guide = ROOT / "crates/hyperbrep/docs/CURVE_SURFACE_CLOSURE_PLAN.md"
        source = guide.read_text(encoding="utf-8")
        plan = ROOT / "docs/research/hyperbrep_exact_geometry_closure_plan.txt"
        plain = " ".join(plan.read_text(encoding="utf-8").split())
        blocks = re.findall(r"^```text\n(.+?)\n```$", source, re.MULTILINE | re.DOTALL)
        # Include signs, ranges, selected roots and chart maps that occur only inline.
        inline = re.findall(r"(?<!`)`([^`\n]+)`(?!`)", source)
        self.assertGreaterEqual(len(blocks), 5)
        self.assertIn("z = -sqrt(2-y^2)", inline)
        for formula in blocks + inline:
            with self.subTest(formula=formula):
                if " ".join(formula.split()) not in plain:
                    self.fail(f"Missing {formula!r}")

    def test_plan_distinguishes_historical_blockers_from_qualified_cases(self):
        """Tie the two later examples to exact-success claims on their own inputs."""
        plan = ROOT / "docs/research/hypercurve_exact_curve_closure_plan.txt"
        introduction = plan.read_text(encoding="utf-8").split("Findings and recommendation")[0]
        catalog = ROOT / "crates/hypercurve/qualification/capabilities.json"
        rows = json.loads(catalog.read_text(encoding="utf-8"))["fixtures"]
        for name, stage in [
            ("implicit_region_admission", "region_admission"),
            ("native_restriction_replay_fresh", "exact_replay"),
        ]:
            with self.subTest(fixture=name):
                row, = (item for item in rows if item["id"] == name)
                self.assertIn(name, introduction)
                self.assertIn(f'crates/hypercurve/tests/{row["target"]}.rs', introduction)
                outcomes = {(claim["stage"], claim["outcome"]) for claim in row["claims"]}
                self.assertIn((stage, "exact_success"), outcomes)


class LedgerTests(unittest.TestCase):
    """Reject missing, repeated or stale requirements and unsupported status labels."""

    @classmethod
    def setUpClass(cls):
        ledger = ROOT / "docs/properties-status.json"
        cls.ledger = json.loads(ledger.read_text(encoding="utf-8"))
        source = (ROOT / "properties.md").read_text(encoding="utf-8")
        cls.properties, cls.targets = requirements(source)

    def check_rows(self, section, prefix, expected, fields):
        self.assertTrue(expected)
        rows = self.ledger[section]
        ids = [f"{prefix}{i}" for i in range(1, len(expected) + 1)]
        self.assertEqual([item[0] for item in expected], ids)
        with self.subTest(section=section):
            self.assertEqual([row["id"] for row in rows], ids)
        for row, (key, *values) in zip(rows, expected):
            with self.subTest(key=key):
                self.assertEqual([row[field] for field in fields], values)

    def test_properties(self):
        self.assertEqual(self.ledger["source"], "properties.md")
        self.check_rows("properties", "P", self.properties, ["requirement"])

    def test_review_targets(self):
        self.check_rows("targets", "T", self.targets, ["title", "requirement"])

    def test_status_records(self):
        for row in self.ledger["properties"] + self.ledger["targets"]:
            with self.subTest(key=row["id"]):
                self.assertIn(row["status"], self.ledger["status_meanings"])
                for path in row.get("review_sources", []):
                    self.assertTrue((ROOT / path).is_file(), path)
                if row["status"] == "verified":
                    self.assertTrue(row["evidence"])
                    self.assertTrue(row["verification"].strip())
                    self.assertFalse(row["remaining"].strip())
                else:
                    self.assertTrue(row["remaining"].strip())


if __name__ == "__main__":
    unittest.main()
