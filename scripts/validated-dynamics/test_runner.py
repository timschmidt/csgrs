"""Timing completeness and assertion-mode rejection witnesses."""
import copy
import os
from pathlib import Path
import subprocess
import sys
import unittest

import run


class RunnerContract(unittest.TestCase):
    """Check adapter count parsing and the evidence required to aggregate a block."""

    @unittest.skipUnless(os.environ.get("CAPD_COMPARISON_BIN"), "requires the built CAPD adapter")
    def test_capd_rejects_invalid_counts_before_integration(self):
        """Use the real adapter entry point and require failure before the first certificate."""
        for args in [("4294967297", "0"), ("1trailing", "0"), ("1", "-0"),
                     ("1", "4294967296"), ("100001", "0"), ("1", "101"), ("0", "0")]:
            with self.subTest(args=args):
                result = subprocess.run([os.environ["CAPD_COMPARISON_BIN"], *args],
                                        capture_output=True, text=True, timeout=30)
                self.assertEqual(result.returncode, 1)
                self.assertEqual(result.stdout, "")
                self.assertIn("invalid measurement bounds", result.stderr)

    def test_optimized_python_cannot_disable_the_acceptance_oracle(self):
        """Start a fresh optimized interpreter and require an explicit refusal."""
        result = subprocess.run([sys.executable, "-B", "-O", "-c", "from validate import validate; validate([])"],
                                cwd=Path(__file__).parent, capture_output=True, text=True)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("assertions enabled", result.stderr)

    def test_each_case_mode_sample_and_actual_work_must_be_present(self):
        """Mutate complete timing rows across producer, case, mode, count and elapsed time."""
        cases = ["constant_point", "time_growth_box", "two_rate_point"]
        rows = [{"kind": "timing", "solver": "hyperdynamics", "case": c, "mode": mode,
                 "sample": sample, "iterations": 5, "total_ns": 1000}
                for c in cases for mode in ("reuse", "fresh") for sample in range(2)]
        run.validate_samples(rows, "hyperdynamics", cases, 5, 2)
        mutations = [lambda r: r.pop(), lambda r: r.__setitem__(0, copy.deepcopy(r[1])),
                     lambda r: r[0].__setitem__("solver", "capd"),
                     lambda r: r[0].__setitem__("case", "unknown"),
                     lambda r: r[0].__setitem__("mode", "other"),
                     lambda r: r[0].__setitem__("sample", 2),
                     lambda r: r[0].__setitem__("sample", False),
                     lambda r: r[0].__setitem__("iterations", 4),
                     lambda r: r[0].__setitem__("total_ns", 0),
                     lambda r: r[0].__setitem__("total_ns", -1),
                     lambda r: r[0].__setitem__("total_ns", True)]
        for mutate in mutations:
            invalid = copy.deepcopy(rows)
            mutate(invalid)
            with self.assertRaises(AssertionError):
                run.validate_samples(invalid, "hyperdynamics", cases, 5, 2)


if __name__ == "__main__":
    unittest.main()
