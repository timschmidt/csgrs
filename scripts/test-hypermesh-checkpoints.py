#!/usr/bin/env python3
"""Check Hypermesh guides, recorded measurements and archived benchmark reports."""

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

    def test_hull_entry_points_and_error_contract(self):
        """Check that the hull guide lists every free constructor and both input errors."""
        mesh = ROOT.parent
        definitions = (mesh / "src/convex_hull.rs").read_text(encoding="utf-8")
        constructors = re.findall(r"^pub fn (convex_hull\w*)\(", definitions, re.MULTILINE)
        guide = (mesh / "README.md").read_text(encoding="utf-8")
        row, = (line for line in guide.splitlines() if line.startswith("| Convex hull |"))
        self.assertTrue(constructors)
        for name in [*constructors, "TriangleMesh::convex_hull"]:
            with self.subTest(constructor=name):
                self.assertIn(f"`{name}`", row)
        wrapper = (mesh.parents[1] / "src/solid.rs").read_text(encoding="utf-8")
        docs = wrapper.split("pub fn convex_hull(", 1)[0].rsplit("\n\n", 1)[-1]
        for cause in ("EmptyInput", "DegeneratePointSet"):
            with self.subTest(cause=cause):
                self.assertIn(f"HypermeshError::{cause}", definitions)
                self.assertIn(f"HypermeshError::{cause}", docs)

    def test_hull_trace_counts_points_and_coordinates_separately(self):
        """R30 tie-only trace, grouped by the axes whose binary64 bits differ."""
        # Minimized from the two KEY blocks in csgrs-r30-tie-only-trace.txt.
        by_axes = {"x": 16, "z": 16, "xz": 8}
        points = sum(by_axes.values())
        coordinates = sum(len(axes) * count for axes, count in by_axes.items())
        for name in ("PERFORMANCE.md", "FUTURE_WORK.md"):
            with self.subTest(file=name):
                text = (ROOT.parent / name).read_text(encoding="utf-8")
                counts = re.findall(
                    r"(\d+) coordinate values across (\d+) points", " ".join(text.split())
                )
                self.assertEqual(counts, [(str(coordinates), str(points))])

    def check_change(self, before, after, reported):
        """Round only the final percentage, even for changes near zero."""
        change = Decimal(after - before) * 100 / before
        self.assertEqual(change.quantize(reported), reported)

    def test_immediate_api_interval_midpoints(self):
        """Compute the July comparisons directly from both printed interval endpoints."""
        text = (ROOT.parent / "PERFORMANCE.md").read_text(encoding="utf-8")
        section = text.split("## 2026-07-28: immediate construction", 1)[1].split("\n## ", 1)[0]
        interval = r"([\d.]+)--([\d.]+) (us|ms)"
        rows = re.findall(
            rf"{interval} \| {interval} \| ([+-][\d.]+)%",
            section,
        )
        self.assertEqual(len(rows), 5)
        for a, b, unit, c, d, other, reported in rows:
            with self.subTest(before=a, after=c):
                self.assertEqual(unit, other)
                self.check_change(
                    (Decimal(a) + Decimal(b)) / 2,
                    (Decimal(c) + Decimal(d)) / 2,
                    Decimal(reported),
                )

    def test_public_trace_workloads(self):
        """Keep the trace guide aligned with the direct recording windows in the bench."""
        mesh = ROOT.parent
        source = (mesh / "benches/dispatch_trace.rs").read_text(encoding="utf-8")
        workloads = set(re.findall(r'trace_workload\("([^"]+)"', source))
        text = (mesh / "PERFORMANCE.md").read_text(encoding="utf-8")
        section = text.split("## Public-path trace coverage", 1)[1].split("\n## ", 1)[0]
        self.assertTrue(workloads)
        self.assertEqual(workloads, set(re.findall(r"^\| `(\w+)` \|", section, re.MULTILINE)))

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
