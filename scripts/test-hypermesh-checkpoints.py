#!/usr/bin/env python3
"""Recompute Hypermesh changes from integer counters in the archived reports."""

from decimal import Decimal
from pathlib import Path
import re
import tomllib
import unittest


ROOT = Path(__file__).resolve().parents[1] / "crates/hypermesh/benchmarks"
REPORTS = sorted(ROOT.glob("baselines/*.toml")) + sorted(ROOT.glob("ember-replacement/*.toml"))


def rows(value):
    """Include nested tables and arrays of observations."""
    if isinstance(value, dict):
        yield value
        for child in value.values():
            yield from rows(child)
    elif isinstance(value, list):
        for child in value:
            yield from rows(child)


class CheckpointTests(unittest.TestCase):
    """Use each summary's printed precision and leave measured inputs intact."""

    def check_change(self, before, after, reported):
        """Round only the final percentage, even for changes near zero."""
        change = Decimal(after - before) * 100 / before
        self.assertEqual(change.quantize(reported), reported)

    def test_integer_counter_changes(self):
        """Check paired integer counts. Rounded timing samples can lose precision."""
        labels = {
            "instructions": ("instruction", "instructions"),
            "branches": ("branch", "branches"),
            "cycles": ("cycle", "cycles"),
            "cache_misses": ("cache_miss", "cache_misses"),
            "branch_misses": ("branch_miss", "branch_misses"),
            "bytes": ("",),
        }
        checked = 0
        for path in REPORTS:
            for row in rows(tomllib.loads(path.read_text(), parse_float=Decimal)):
                for metric, names in labels.items():
                    before = row.get(f"parent_{metric}")
                    after = row.get(f"candidate_{metric}", row.get(f"current_{metric}"))
                    if type(before) is not int or type(after) is not int or not before:
                        continue
                    for name in names:
                        for suffix in ("change", "delta", "movement"):
                            key = f"{name}_{suffix}_percent".lstrip("_")
                            if key in row:
                                with self.subTest(report=path.name, key=key, parent=before):
                                    self.check_change(before, after, Decimal(row[key]))
                                    checked += 1
        self.assertGreater(checked, 0)

    def test_printed_counter_changes(self):
        """Read consecutive parent, current or candidate, and percentage columns."""
        checked = 0
        for report in REPORTS:
            path = report.with_suffix(".md")
            header = None
            for number, line in enumerate(path.read_text().splitlines(), 1):
                if not line.startswith("|"):
                    header = None
                    continue
                cells = [cell.strip() for cell in line.strip("|").split("|")]
                if header is None:
                    header = [cell.lower() for cell in cells]
                    continue
                for i in range(2, min(len(cells), len(header))):
                    if "parent" not in header[i - 2]:
                        continue
                    if not header[i - 1].startswith(("candidate", "current")):
                        continue
                    a, b, percent = cells[i - 2:i + 1]
                    if not re.fullmatch(r"[+−-]?\d+(?:\.\d+)?%", percent):
                        continue
                    if not all(re.fullmatch(r"\d+(?:,\d{3})*", s) for s in (a, b)):
                        continue
                    before, after = (int(s.replace(",", "")) for s in (a, b))
                    if before:
                        with self.subTest(report=path.name, line=number, parent=before):
                            value = Decimal(percent[:-1].replace("−", "-"))
                            self.check_change(before, after, value)
                            checked += 1
        self.assertGreater(checked, 0)


if __name__ == "__main__":
    unittest.main()
