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

    def test_spatial_inverse_coverage(self):
        """Connect inverse claims to the owning result types and executable witnesses."""
        root = ROOT / "crates/hyperbrep"
        docs = root / "docs"
        architecture = (docs / "ARCHITECTURE.md").read_text(encoding="utf-8")
        inverse = architecture.split("## Retained inverse parameters")[1].split("\n## ")[0]
        self.assertIn("CurveParameterLocation::Components", inverse)
        self.assertNotIn("Partly constant preimages remain an explicit unsupported result", inverse)
        matrix = (docs / "SUPPORT_MATRIX.md").read_text(encoding="utf-8")
        row, = (line for line in matrix.splitlines() if line.startswith("| Rotation of retained point |"))
        self.assertIn("selected", row.split("|")[4].lower())
        status = json.loads((docs / "IMPLEMENTATION_STATUS.json").read_text(encoding="utf-8"))
        record, = (item for item in status["increments"] if item["id"] == "rotation-inverse")
        for target, name in [
            ("closed_edges", "rational_seams_replay_in_both_frames_and_split_at_the_antipode"),
            ("selected_revolution", "rotation_inverse_checks_the_orbit_and_the_signed_chart"),
            ("selected_revolution", "retained_rotation_closed_edges_split_and_replay"),
            ("retained_parameters", "rotation_inverse_preserves_uncertainty_unless_radius_excludes_the_point"),
            ("retained_parameters", "circular_and_rotation_inverse_dispatch_keeps_exact_phase"),
        ]:
            with self.subTest(witness=name):
                self.assertIn(name, record["regressions"])
                source = (root / "tests" / f"{target}.rs").read_text(encoding="utf-8")
                self.assertIn(f"fn {name}() {{", source.splitlines())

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
