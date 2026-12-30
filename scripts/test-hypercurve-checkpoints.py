#!/usr/bin/env python3
"""Reconcile historical Hypercurve benchmark summaries with their recorded counters."""

from decimal import Decimal
import json
from pathlib import Path
from statistics import median
import unittest


CHECKPOINTS = Path(__file__).resolve().parents[1] / "crates/hypercurve/benchmarks/checkpoints"


class CheckpointTests(unittest.TestCase):
    """Check the arithmetic of stored observations independently of current performance."""

    def test_k06_intercepts(self):
        """Keep the two absolute intercepts distinct from the cusp displacements."""
        report = (CHECKPOINTS.parents[1] / "PERFORMANCE.md").read_text()
        fixtures = report.split("## K06:", 1)[1].split("### Agreement", 1)[0]
        header = "| Fixture | Center (1024 k) | Above (1024 k) | Below (1024 k) |"
        self.assertEqual(fixtures.count(header), 1)
        table = fixtures.split(header)[1].strip().split("\n\n", 1)[0]
        rows = []
        for line in table.splitlines()[1:]:
            name, *values = map(str.strip, line.strip("|").split("|"))
            rows.append((name.strip("`"), *map(int, values)))
        self.assertCountEqual(rows, [
            ("sqrt-center", -241, 1024, -1024),
            ("cubic-cusp", -1883, -1883 + 154, -1883 - 154),
            ("ellipse-cusp", -635, -635 + 154, -635 - 154),
        ])

    def test_recorded_medians(self):
        """Match sample arrays and medians by workload and unit in the same object."""
        def objects(value):
            """Visit nested benchmark rows, including rows in arrays."""
            if isinstance(value, dict):
                yield value
                for child in value.values():
                    yield from objects(child)
            elif isinstance(value, list):
                for child in value:
                    yield from objects(child)

        checked = 0
        for path in sorted(CHECKPOINTS.glob("*.json")):
            report = json.loads(path.read_text(), parse_float=Decimal, parse_int=Decimal)
            for row in objects(report):
                # Both baseline_ns and baseline_samples_ns occur. The median
                # marker can precede either the workload or its unit.
                samples = {
                    tuple(part for part in key.split("_") if part != "samples"): values
                    for key, values in row.items()
                    if isinstance(values, list) and all(isinstance(x, Decimal) for x in values)
                }
                for key, value in row.items():
                    parts = key.split("_")
                    if "median" not in parts:
                        continue
                    parts.remove("median")
                    if tuple(parts) not in samples:
                        continue
                    values = samples[tuple(parts)]
                    with self.subTest(report=path.name, field=key, samples=values):
                        self.assertTrue(values)
                        expected = median(values)
                        if len(values) % 2:
                            self.assertEqual(value, expected)
                        else:
                            # Averaging two observations may need one more
                            # decimal place than the published summary.
                            unit = Decimal(1).scaleb(value.as_tuple().exponent)
                            self.assertLessEqual(abs(value - expected), unit / 2)
                        checked += 1
        self.assertGreater(checked, 0)

    def test_line_overlap_comparisons(self):
        """Check each matched lane at its published speedup precision."""
        for checkpoint, control, places in (
            ("rational-parallel-overlap", "baseline", 3),
            ("split-rational-component-residual", "historical", 6),
        ):
            path = CHECKPOINTS / f"2026-07-31-{checkpoint}.json"
            report = json.loads(path.read_text(), parse_float=Decimal)
            lanes = report["matched_release_benchmark"]["lanes"]
            self.assertIn("line_overlap_candidates", lanes)
            self.assertIn("line_overlap_contacts", lanes)
            for name, lane in lanes.items():
                with self.subTest(checkpoint=checkpoint, lane=name):
                    unit = "microseconds" if "candidate_samples_microseconds" in lane else "milliseconds"
                    before = median(lane[f"{control}_samples_{unit}"])
                    after = median(lane[f"candidate_samples_{unit}"])
                    change = (after - before) * 100 / before
                    self.assertEqual(lane["median_change_percent"], round(change, 6))
                    self.assertEqual(lane[f"{control}_median_{unit}"], before)
                    self.assertEqual(lane[f"candidate_median_{unit}"], after)
                    if "speedup" in lane or (control, name) != ("baseline", "line_overlap_candidates"):
                        self.assertEqual(lane["speedup"], round(before / after, places))

    def test_mapped_cap_context_ratios(self):
        """Compare completed exact work with the two separate context measurements."""
        path = CHECKPOINTS / "2026-08-07-nonendpoint-rational-mapped-cap-reoffset.json"
        timing = json.loads(path.read_text(), parse_float=Decimal)["capability_wall_performance"]
        current = median(timing["current_exact_ns_samples"])
        self.assertEqual(timing["current_exact_median_ns"], current)
        for sample, label in (
            ("historical_rejection", "historical_rejection"),
            ("cavalier_f64", "cavalier"),
        ):
            reference = median(timing[f"{sample}_ns_samples"])
            self.assertEqual(timing[f"{sample}_median_ns"], reference)
            self.assertEqual(
                timing[f"current_over_{label}_context_ratio"], round(current / reference, 6)
            )

    def test_native_fillet_heap(self):
        """Compare automatic solving to supplied parameters for each carrier and pair."""
        path = CHECKPOINTS / "2026-08-04-native-arc-fillet-solver.json"
        heap = json.loads(path.read_text(), parse_float=Decimal)["heaptrack_1000_operations"]
        for carrier in ("curve_path", "curve_region"):
            for pair in ("line_arc", "arc_arc"):
                lane = f"{carrier}_{pair}"
                with self.subTest(lane=lane):
                    control = heap[lane + "_parameter"]
                    design = heap[lane + "_design"]
                    for metric, label in (
                        ("allocation_calls", "allocation"),
                        ("temporary_allocations", "temporary"),
                        ("peak_heap_kib", "peak"),
                    ):
                        before = Decimal(control[metric])
                        change = (design[metric] - before) * 100 / before
                        self.assertEqual(round(change, 6), design[label + "_change_percent"])
                    # Include the direction even for a small increase in one lane.
                    name = carrier.replace("_", " ").title().replace(" ", "")
                    caption = f"{name} {pair.replace('_', '/')} {design['peak_change_percent']:+.2f}%"
                    self.assertIn(caption, heap["interpretation"])


if __name__ == "__main__":
    unittest.main()
