#!/usr/bin/env python3
"""Exercise the native interval coverage gate with minimal LLVM summary records."""

from pathlib import Path
import unittest

from interval_coverage import METRICS, summarize


class CoverageTotals(unittest.TestCase):
    """Reject evidence that can make incomplete production coverage look complete."""

    def setUp(self):
        """Use a root with real functions, a production module and a separate test file."""
        self.crate = Path("/checkout/crates/hyperlattice-interval")
        self.tests = {"src/tests.rs"}
        self.sources = {"src/lib.rs", "src/backend.rs", *self.tests}
        self.files = [
            {"filename": str(self.crate / name), "summary": {
                metric: {"count": count, "covered": covered} if metric != "branches"
                else {"count": 0, "covered": 0} for metric in METRICS
            }}
            for name, count, covered in [("src/lib.rs", 3, 2), ("src/backend.rs", 1, 1),
                                         ("src/tests.rs", 5, 3)]
        ]
        self.export = {"data": [{"files": self.files}]}

    def report(self):
        """Reconcile the fixture against an independent source inventory."""
        return summarize(self.export, self.crate, self.sources, self.tests)

    def test_uncovered_and_unmeasured(self):
        """Keep uncovered rows and excluded records while leaving absent branches unmeasured."""
        report = self.report()
        self.assertEqual(report["production"]["lines"], {"count": 4, "covered": 3})
        self.assertEqual(report["production"]["branches"], {"count": 0, "covered": 0})
        self.assertEqual(set(report["files"]), self.sources)
        self.assertEqual(report["excluded_test_modules"], ["src/tests.rs"])

    def test_duplicate_record(self):
        """A second dataset cannot replace the partially covered file with a complete one."""
        duplicate = dict(self.files[1], filename=self.files[0]["filename"])
        self.export["data"].append({"files": [duplicate]})
        with self.assertRaisesRegex(ValueError, "duplicate"):
            self.report()

    def test_root_has_code(self):
        """The lattice root contains array and dot helpers and must contribute its counters."""
        del self.files[0]
        with self.assertRaisesRegex(ValueError, "lib.rs"):
            self.report()

    def test_module_only_roots(self):
        """Allow no LLVM root record where only modules and re-exports exist."""
        for name in ("hyperinterval", "hyperdynamics"):
            crate = self.crate.with_name(name)
            file = dict(self.files[1], filename=str(crate / "src/field.rs"))
            report = summarize({"data": [{"files": [file]}]}, crate,
                               {"src/lib.rs", "src/field.rs"}, set())
            self.assertEqual(report["without_records"], ["src/lib.rs"])

    def test_inconsistent_counters(self):
        """Do not let an impossible count cover a missed region in another file."""
        for count, covered in ((1, 2), (-1, -1), (True, True), (1.5, 1.5), (2, -1)):
            with self.subTest(count=count, covered=covered):
                self.files[1]["summary"]["regions"] = {"count": count, "covered": covered}
                with self.assertRaisesRegex(ValueError, "regions"):
                    self.report()

    def test_missing_exclusion(self):
        """A stale exclusion cannot describe a file that is no longer in the package."""
        self.tests.add("src/removed.rs")
        with self.assertRaisesRegex(ValueError, "removed.rs"):
            self.report()

    def test_file_inventory(self):
        """Reject a missing test module, extra source and path outside the package."""
        for path in ("src/unexpected.rs", "/elsewhere/src/tests.rs"):
            with self.subTest(path=path):
                self.files[-1]["filename"] = str(self.crate / path)
                with self.assertRaises(ValueError):
                    self.report()
        del self.files[-1]
        with self.assertRaises(ValueError):
            self.report()

    def test_empty_denominator(self):
        """Measured metrics require a production denominator independently of test records."""
        for row in self.files[:2]:
            row["summary"]["functions"] = {"count": 0, "covered": 0}
        with self.assertRaisesRegex(ValueError, "denominator"):
            self.report()


if __name__ == "__main__":
    unittest.main()
