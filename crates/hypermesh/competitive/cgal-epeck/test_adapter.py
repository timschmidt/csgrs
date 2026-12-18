"""Run the pinned CGAL adapter on exact box fixtures and malformed records."""
from fractions import Fraction
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

CORPUS = Path(__file__).resolve().parents[2] / "benchmarks/corpus/exact"
LEFT, RIGHT = [(CORPUS / f"overlapping-boxes-{side}.off").read_text() for side in ("left", "right")]


def scale(source, factor):
    """Scale all eight vertices without a floating-point conversion."""
    lines = source.splitlines()
    for i in range(2, 10):
        lines[i] = " ".join(str(Fraction(x) * factor) for x in lines[i].split())
    return "\n".join(lines) + "\n"


def crossing_shells():
    """Combine the two overlapping closed boxes into a self-intersecting operand."""
    a, b = LEFT.splitlines(), RIGHT.splitlines()
    faces = ["3 " + " ".join(str(int(i) + 8) for i in row.split()[1:]) for row in b[10:]]
    return "\n".join(["OFF", "16 24 0"] + a[2:10] + b[2:10] + a[10:] + faces) + "\n"


class Adapter(unittest.TestCase):
    """Require explicit refusals before timing and complete JSON for successes."""

    def invoke(self, left=LEFT, right=RIGHT, operation="intersection", count="1", timing="outside"):
        with tempfile.TemporaryDirectory() as work:
            a, b = Path(work) / "a.off", Path(work) / "b.off"
            a.write_text(left)
            b.write_text(right)
            return subprocess.run([self.binary, a, b, operation, count, timing],
                                  text=True, capture_output=True, timeout=5)

    def reject(self, **kwargs):
        result = self.invoke(**kwargs)
        self.assertEqual(result.returncode, 1, result.stderr)
        self.assertEqual(result.stdout, "")
        self.assertIn("hypermesh_cgal_epeck:", result.stderr)

    def test_invalid_records(self):
        for token in ("+", "-", "/2", "0/0", "1/-00", "1/2/3", "0junk"):
            with self.subTest(token=token):
                self.reject(left=LEFT.replace("0 0 0", token + " 0 0", 1))
        self.reject(left=LEFT + "3 0 1 2\n")
        self.reject(right=RIGHT.replace("8 12 0", "8 12 -1"))
        for count in ("0", "1tail", "-18446744073709551615", "18446744073709551616"):
            with self.subTest(count=count):
                self.reject(count=count)

    def test_intersecting_shells(self):
        self.reject(left=crossing_shells())

    def test_repetitions_and_outputs(self):
        volumes = {"union": 84, "intersection": 12, "difference": 52, "reverse-difference": 20}
        for timing in ("inside", "outside"):
            result = self.invoke(operation="all", count="2", timing=timing)
            self.assertEqual(result.returncode, 0, result.stderr)
            rows = [json.loads(line) for line in result.stdout.splitlines()]
            self.assertEqual([row["repetition"] for row in rows], [0, 1])
            for row in rows:
                self.assertEqual(row["copy_timing"], timing)
                self.assertEqual(row["outputs"].keys(), volumes.keys())
                for name, output in row["outputs"].items():
                    self.assertTrue(output["valid"] and output["closed"] and output["structurally_valid"])
                    self.assertEqual(Fraction(output["volume_exact"]), volumes[name])
                    self.assertEqual(output["volume_f64"], volumes[name])

    def test_xor_reports_both_differences_even_when_empty(self):
        for source, volumes in ((LEFT, (0, 0)), (RIGHT, (52, 20))):
            result = self.invoke(right=source, operation="xor")
            self.assertEqual(result.returncode, 0, result.stderr)
            outputs = json.loads(result.stdout)["outputs"]
            names = ("difference", "reverse-difference")
            self.assertEqual(set(outputs), set(names))
            for name, volume in zip(names, volumes):
                self.assertEqual(Fraction(outputs[name]["volume_exact"]), volume)
                self.assertEqual(outputs[name]["triangles"] == 0, volume == 0)

    def test_preserve_exact_coordinate_forms(self):
        source = LEFT.replace("4 0 0", "8/2 0.00 0e-3")
        result = self.invoke(left=source)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(Fraction(json.loads(result.stdout)["outputs"]["intersection"]["volume_exact"]), 12)

    def test_projection_limits(self):
        for factor in (Fraction(1, 7), Fraction(1, 2**512), 10**110):
            with self.subTest(factor=factor):
                result = self.invoke(scale(LEFT, factor), scale(RIGHT, factor))
                self.assertEqual(result.returncode, 0, result.stderr)
                output = json.loads(result.stdout)["outputs"]["intersection"]
                self.assertEqual(Fraction(output["volume_exact"]), 12 * factor**3)
                if factor == 10**110:
                    self.assertIsNone(output["volume_f64"])
                elif factor == Fraction(1, 7):
                    self.assertAlmostEqual(output["volume_f64"], 12 / 343, places=15)
                else:
                    self.assertEqual(output["volume_f64"], 0)


if __name__ == "__main__":
    Adapter.binary = Path(sys.argv.pop(1)).resolve()
    unittest.main()
