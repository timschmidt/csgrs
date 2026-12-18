"""Negative controls for the benchmark admission checker."""

from dataclasses import replace
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from benchmark_receipt import compare, expected_cases, nanoseconds, read_receipt


class BenchmarkReceiptTests(unittest.TestCase):
    source = '''
        println!("spline_kernel/multi_section_c0_loft: {N} iterations in {t:?}");
        println!("spline_kernel/area-pair: {N} paired iterations in {t:?}");
    '''
    log = '''    Finished `bench` profile
spline_kernel/multi_section_c0_loft: 10 iterations in 10µs (1µs/iter), checksum=20
spline_kernel/area-pair: 2 paired iterations in 3ms (1.5ms/pair), checksum=4
'''

    def setUp(self):
        self.names = expected_cases(self.source)
        self.cases = read_receipt(self.log, self.names)

    def test_digits_and_punctuation_in_labels_are_retained(self):
        self.assertEqual(len(self.cases), 2)
        self.assertEqual(self.cases[0].name, 'spline_kernel/multi_section_c0_loft')
        self.assertEqual(self.cases[1].per_iteration_ns, 1_500_000)

    def test_missing_row_fails(self):
        with self.assertRaises(ValueError):
            read_receipt('\n'.join(self.log.splitlines()[:-1]), self.names)

    def test_duplicate_row_fails(self):
        with self.assertRaises(ValueError):
            read_receipt(self.log + self.log.splitlines()[1] + '\n', self.names)

    def test_indented_duplicate_fails(self):
        with self.assertRaises(ValueError):
            read_receipt(self.log + "  " + self.log.splitlines()[-1], self.names)

    def test_extra_row_fails(self):
        with self.assertRaises(ValueError):
            read_receipt(self.log + 'extra/case: 1 iterations in 1ns (1ns/iter), checksum=0\n', self.names)

    def test_malformed_row_fails(self):
        with self.assertRaises(ValueError):
            read_receipt(self.log.replace('checksum=20', 'checksum=not-a-number'), self.names)

    def test_reordered_rows_fail(self):
        with self.assertRaises(ValueError):
            read_receipt('\n'.join(reversed(self.log.splitlines()[1:])), self.names)

    def test_changed_counts_units_and_checksums_fail(self):
        for field, value in [('iterations', 11), ('unit', 'pair'), ('checksum', 21)]:
            with self.subTest(field=field), self.assertRaises(ValueError):
                compare(self.cases, [replace(self.cases[0], **{field: value}), self.cases[1]])

    def test_inconsistent_duration_fails(self):
        with self.assertRaises(ValueError):
            read_receipt(self.log.replace('(1µs/iter)', '(2µs/iter)'), self.names)

    def test_tessellation_must_be_explicitly_excluded(self):
        """Match the live gated block. Missing chordal output alone cannot select a shorter run."""
        source = (Path(__file__).resolve().parents[1] / "benches/kernel.rs").read_text()
        full = expected_cases(source)
        plain = expected_cases(source, without_tessellation=True)
        chordal = ["derived_output/face_exact_vertex_chordal_approximation",
                   "derived_output/analytic_face_exact_vertex_chordal_approximation"]
        self.assertEqual([n for n in full if n not in plain], chordal)
        self.assertEqual(plain, [n for n in full if n not in chordal])
        rows = "\n".join(f"{name}: 1 iterations in 2ns (2ns/iter), checksum=2" for name in plain)
        self.assertEqual(len(read_receipt(rows, plain)), len(plain))
        with self.assertRaises(ValueError):
            read_receipt(rows, full)
        with self.assertRaises(ValueError):
            expected_cases(source.replace('feature = "tessellation"', 'feature = "unknown"'),
                           without_tessellation=True)

    def test_integral_duration_without_decimal_rounding(self):
        """Precision settings cannot round a fraction of a nanosecond to a valid integer."""
        self.assertEqual(nanoseconds("18446744073709551615.999999999s"), 2**64 * 10**9 - 1)
        for text in ["1.000000000000000000000000000001ns", "18446744073709551616s"]:
            with self.subTest(text=text), self.assertRaises(ValueError):
                nanoseconds(text)

    def test_output_cannot_destroy_input(self):
        """Never overwrite either receipt, source or an earlier comparison."""
        script = Path(__file__).with_name("benchmark_receipt.py")
        with tempfile.TemporaryDirectory() as d:
            source, before, after, previous = [Path(d) / x for x in ("kernel.rs", "a", "b", "result")]
            for output in (source, before, after, previous):
                with self.subTest(output=output.name):
                    for f, text in [(source, self.source), (before, self.log),
                                    (after, self.log), (previous, "prior evidence")]:
                        f.write_text(text)
                    prior = output.read_bytes()
                    result = subprocess.run([sys.executable, script, "--source", source,
                                             "--baseline", before, "--candidate", after,
                                             "--output", output], capture_output=True)
                    self.assertEqual(output.read_bytes(), prior)
                    self.assertNotEqual(result.returncode, 0)


if __name__ == '__main__':
    unittest.main()
