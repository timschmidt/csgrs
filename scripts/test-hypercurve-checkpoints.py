#!/usr/bin/env python3
"""Reconcile historical Hypercurve benchmark summaries with their recorded counters."""

from decimal import Decimal
import json
from pathlib import Path
import unittest


CHECKPOINTS = Path(__file__).resolve().parents[1] / "crates/hypercurve/benchmarks/checkpoints"


class CheckpointTests(unittest.TestCase):
    """Check the arithmetic of stored observations independently of current performance."""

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
