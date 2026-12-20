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
