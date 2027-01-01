"""Regress independent changed-function denominators, not production execution."""
import hashlib
from pathlib import Path
import unittest
import coverage_common as coverage

ROOT = Path(__file__).resolve().parents[3]


class FunctionCoverageTests(unittest.TestCase):
    def report(self, missing=None, uncovered=None):
        ranges = coverage.native_function_ranges(ROOT)
        texts = {}
        for label, entries in ranges.items():
            for index, entry in enumerate(entries):
                if (label, index) == missing:
                    continue
                text = texts.setdefault(entry["path"], [])
                text.append(f'{entry["start"]}|1|fn body')
                text.append(f'{entry["start"] + 1}|{0 if (label,index) == uncovered else 1}|body')
                text.append(f'{entry["end_exclusive"]}|10000|unrelated outside the function')
        annotated = "\n".join(path+":\n"+"\n".join(lines) for path,lines in texts.items())
        return coverage.count_function_lines(annotated, ranges, ROOT)

    def test_functions_are_independent_of_unrelated_file_lines(self):
        report = self.report()
        self.assertEqual(report["native_atan2"]["physical_executable_lines"], {"count":4,"covered":4,"percent":100.0})
        self.assertEqual(report["computable_atan2"]["physical_executable_lines"], {"count":2,"covered":2,"percent":100.0})
        self.assertEqual(report["native_atan_deferred"]["physical_executable_lines"], {"count":2,"covered":2,"percent":100.0})
        coverage.check_native_function_coverage(report)

    def test_unselected_source_cannot_supply_counts_to_the_previous_file(self):
        entry = coverage.native_function_ranges(ROOT)["native_atan2"][0]
        name, start = entry["path"], entry["start"]
        listings = [
            f"{name}:",
            f"{start}|0|missed",
            f"{start + 1}|1|// An executed line ending in a colon:",
            f"{ROOT}/unrelated.rs:",
            f"{start}|4|hit elsewhere",
            f"{start + 2}|7|extra executable line",
            f"{name}:",
            f"{start + 3}|1|resumed",
        ]
        report = coverage.count_function_lines("\n".join(listings), {"selected": [entry]}, ROOT)
        rows, = report["selected"]["files"].values()
        row, = rows
        self.assertEqual((row["count"], row["covered"], row["uncovered"]), (3, 2, [start]))

    def test_unselected_file_cannot_fill_an_empty_function_range(self):
        entry = coverage.native_function_ranges(ROOT)["native_atan2"][0]
        listing = f'{entry["path"]}:\n{ROOT}/another.rs:\n{entry["start"]}|5|other function'
        with self.assertRaisesRegex(SystemExit, "no selected function"):
            coverage.count_function_lines(listing, {"selected": [entry]}, ROOT)

    def test_each_floor_rejects_its_own_regression(self):
        for label in coverage.native_function_ranges(ROOT):
            with self.subTest(label=label):
                with self.assertRaisesRegex(SystemExit,label):
                    coverage.check_native_function_coverage(self.report(uncovered=(label,0)))

    def test_separate_executables_union_their_measurements(self):
        ranges = coverage.native_function_ranges(ROOT)
        entry = ranges["native_atan2"][0]
        body = entry["start"] + 1
        # Every other function is fully executed in a third executable.
        others = [(label, index) for label, entries in ranges.items()
                  for index in range(len(entries)) if (label, index) != ("native_atan2", 0)]
        rest = "\n".join(
            ranges[label][index]["path"] + ":\n" + f'{ranges[label][index]["start"]}|1|fn body'
            for label, index in others)
        def listing(hit, extra=()):
            rows = [f'{entry["start"]}|1|fn body', f'{body}|{hit}|body', *extra]
            return entry["path"] + ":\n" + "\n".join(rows)
        def row(listings):
            files = coverage.count_function_lines(listings + [rest], ranges, ROOT)["native_atan2"]["files"]
            measured = next(r for rows in files.values() for r in rows if r["start"] == entry["start"])
            return measured["count"], measured["covered"], measured["uncovered"]
        # An unexecuted copy in one executable does not mask the executed
        # copy in another, in either order.
        self.assertEqual(row([listing(0), listing(3)]), (2, 2, []))
        self.assertEqual(row([listing(3), listing(0)]), (2, 2, []))
        # A line mapped only by an unexecuted copy still joins the denominator.
        extra = [f'{body + 1}|0|unexecuted elsewhere']
        self.assertEqual(row([listing(1), listing(1, extra)]), (3, 2, [body + 1]))

    def test_replayed_function_floor_checks_its_original_evidence(self):
        for defect in ("missing function", "missing source hash", "stale percentage"):
            with self.subTest(defect=defect):
                report = self.report(uncovered=("native_atan2", 0) if defect == "stale percentage" else None)
                group = report["native_atan2"]
                if defect == "missing function":
                    rows = next(iter(group["files"].values()))
                    rows.pop(0)
                    group["physical_executable_lines"] = {"count": 2, "covered": 2, "percent": 100.0}
                elif defect == "missing source hash":
                    group["source_sha256"].clear()
                else:
                    group["physical_executable_lines"]["percent"] = 100.0
                with self.assertRaisesRegex(SystemExit, "native_atan2"):
                    coverage.check_native_function_coverage(report)

    def test_historical_function_counts_without_uncovered_line_numbers(self):
        report = self.report()
        for group in report.values():
            for rows in group["files"].values():
                for row in rows:
                    del row["uncovered"]
        coverage.check_native_function_coverage(report)

    def test_replayed_crate_inverse_and_exponential_measurements(self):
        crate = ROOT / "crates/hyperspatial"
        paths = sorted((crate / "src").rglob("*.rs"))
        metrics = ("lines", "regions", "functions")
        files = {str(p.relative_to(crate)): {m: {"count": 1, "covered": 1} for m in metrics}
                 for p in paths if p.name != "lib.rs"}
        report = {
            "files": files,
            "source_sha256": {str(p.relative_to(crate)): hashlib.sha256(p.read_bytes()).hexdigest()
                              for p in paths},
            "totals": {m: {"count": len(files), "covered": len(files), "percent": 100.0}
                       for m in metrics},
        }
        for label, ranges in (("native_inverse", coverage.inverse_line_ranges(ROOT)),
                              ("native_exponential", coverage.exponential_line_ranges(ROOT))):
            rows = {str(Path(p).relative_to(ROOT)): dict(row, count=1, covered=int(label == "native_inverse"))
                    for p, row in ranges.items()}
            report[label] = {"files": rows, "source_sha256": {
                p: hashlib.sha256((ROOT / p).read_bytes()).hexdigest() for p in rows}}
        size = len(report["native_inverse"]["files"])
        report["native_inverse"]["physical_executable_lines"] = {
            "count": size, "covered": size, "percent": 100.0}
        coverage.check_replayed_production_coverage(report, ROOT)
        for label, data in (("native_inverse", report["native_inverse"]["files"]),
                            ("hyperspatial", report["source_sha256"]),
                            ("hyperspatial", report["files"]),
                            ("native_exponential", report["native_exponential"]["files"])):
            with self.subTest(label=label):
                path, row = data.popitem()
                with self.assertRaisesRegex(SystemExit, label):
                    coverage.check_replayed_production_coverage(report, ROOT)
                data[path] = row
        for label, total in (("hyperspatial", report["totals"]["lines"]),
                             ("native_inverse", report["native_inverse"]["physical_executable_lines"])):
            with self.subTest(label=label):
                total["percent"] = 99.0
                with self.assertRaisesRegex(SystemExit, label):
                    coverage.check_replayed_production_coverage(report, ROOT)
                total["percent"] = 100.0

    def test_missing_function_measurements_cannot_be_hidden_by_the_other_function(self):
        for label,entries in coverage.native_function_ranges(ROOT).items():
            for index in range(len(entries)):
                with self.subTest(label=label,index=index):
                    with self.assertRaisesRegex(SystemExit,label):
                        self.report(missing=(label,index))


if __name__ == "__main__":
    unittest.main()
