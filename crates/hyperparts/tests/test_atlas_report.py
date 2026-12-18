"""Check the positive-gap and contact axes in JSON emitted by the HyperParts atlas."""

import json
from pathlib import Path
import subprocess
import tempfile
import unittest


class VoltageGapReport(unittest.TestCase):
    """Check coordinates and completed rail decisions without asserting durations."""

    def test_contact_has_its_own_zero_gap_axis(self):
        """All positive-gap exponents describe disjoint rails. Contact has magnitude zero."""
        root = Path(__file__).resolve().parents[3]
        with tempfile.TemporaryDirectory() as directory:
            report = Path(directory) / "report.json"
            for name, label, magnitudes in [
                ("safe_connection near touching", "envelope gap exponent k (gap 2^-k)", [2**i for i in range(13)]),
                ("safe_connection touching", "voltage gap", [0]),
            ]:
                with self.subTest(operation=name):
                    subprocess.run(
                        ["cargo", "run", "--locked", "-p", "hyperparts", "--example", "perf_atlas",
                         "--", "--quick", "--resources", "--filter", name, "--out", str(report)],
                        cwd=root, check=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                    )
                    doc = json.loads(report.read_text())
                    self.assertEqual(doc["metric"], "resources")
                    operations = doc["operations"]
                    self.assertEqual([op["name"] for op in operations], [name])
                    self.assertEqual(operations[0]["magnitude"], label)
                    series = operations[0]["series"]
                    self.assertCountEqual([s["kind"] for s in series], ["rational 7/3", "sqrt(2)", "pi"])
                    for case in series:
                        self.assertEqual([point[0] for point in case["points"]], magnitudes)
                        for point in case["points"]:
                            self.assertEqual(point[5], "ok", point)
                            self.assertIs(point[7]["succeeded"], True)


if __name__ == "__main__":
    unittest.main()
