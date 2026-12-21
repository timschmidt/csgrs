#!/usr/bin/env python3
"""Check the Hypercurve blocker index against authored test declarations and saved cases."""
import re
import unittest
from pathlib import Path

CRATES = Path(__file__).resolve().parents[1] / "crates"
CURVE = CRATES / "hypercurve"
CORPUS = CURVE / "tests/hypercurve_curve_region_boolean_fuzz.rs"


class BlockerIndex(unittest.TestCase):
    """Keep Markdown witness names and the exhaustive retired-case catalog in sync."""

    def test_witnesses(self):
        """Resolve each table entry and require a named test for every blocker row."""
        declared = set()
        for crate in ("hypercurve", "hypersolve", "hyperreal"):
            for directory in ("src", "tests"):
                for source in (CRATES / crate / directory).rglob("*.rs"):
                    declared.update(re.findall(
                        r"(?m)^\s*#\[test\]\s*(?:(?:#\[[^\n]*\]|//[^\n]*)\s*)*fn\s+(\w+)\s*\(",
                        source.read_text(),
                    ))
        corpus = CORPUS.read_text()
        variants = re.search(r"enum RetiredFailure \{([^}]+)\}", corpus).group(1)
        categories = set(re.findall(r"(?m)^\s*(\w+),", variants))
        inventory = re.search(r"const ALL: \[Self; \d+\] = \[([^\]]+)\];", corpus).group(1)
        self.assertCountEqual(re.findall(r"Self::(\w+)", inventory), categories)
        seeds = set()
        for line in CORPUS.with_suffix(".proptest-regressions").read_text().splitlines():
            record = line.partition("#")[0].strip()
            if record:
                self.assertRegex(record, r"^cc [a-f0-9]{64}$")
                seed = record.removeprefix("cc ")
                self.assertNotIn(seed, seeds, "duplicate saved seed")
                seeds.add(seed)
        self.assertTrue(seeds, "missing Boolean regressions")
        indexed_seeds = set()
        documented = set()
        for row in (CURVE / "BLOCKER_REGRESSIONS.md").read_text().splitlines():
            if not row.startswith("| ") or row.startswith(("| ---", "| Resolved blocker")):
                continue
            witnesses = re.findall(r"`([^`]+)`", row.split("|")[2])
            with self.subTest(blocker=row.split("|")[1].strip()):
                self.assertTrue(declared.intersection(witnesses), "missing named test")
                self.assertEqual(set(witnesses) - declared - categories - seeds, set())
            documented.update(categories.intersection(witnesses))
            indexed_seeds.update(seeds.intersection(witnesses))
        self.assertEqual(documented, categories)
        self.assertEqual(indexed_seeds, seeds, "saved seed missing from the blocker index")


if __name__ == "__main__":
    unittest.main()
