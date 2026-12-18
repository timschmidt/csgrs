"""Exercise the native and WASI conformance readers on damaged evidence."""

import json
from pathlib import Path
import runpy
import unittest
from unittest.mock import patch

import wasi_libtest as driver


class Evidence(unittest.TestCase):
    """Accept one complete suite, including any required single-test replay."""

    def test_build(self):
        """Duplicate paths, test aliases and truncated Cargo output cannot identify a suite."""
        item = {"reason": "compiler-artifact", "target": {"name": "suite"},
                "profile": {"test": True}, "executable": "suite.wasm"}
        done = {"reason": "build-finished", "success": True}

        def build(*messages):
            with patch("subprocess.check_output", return_value="\n".join(map(json.dumps, messages))):
                return driver.build_tests(["cargo", "test"], [], {})

        self.assertEqual(build(item, done), {"suite": "suite.wasm"})
        for rows in [
            [item], [item, dict(done, success=False)], [done, item], [item, done, done],
            [item, item, done], [item, dict(item, target={"name": "alias"}), done],
            [dict(item, reason="other"), done], [done],
        ]:
            with self.subTest(rows=rows), self.assertRaises(SystemExit):
                build(*rows)

    def test_listing(self):
        """Check the declared total before collapsing names into a set."""
        def listing(text):
            with patch("subprocess.check_output", return_value=text):
                return driver.test_names(["fixture"])

        self.assertEqual(listing("a: test\nb: test\n\n2 tests, 0 benchmarks\n"), {"a", "b"})
        self.assertEqual(listing("0 tests, 0 benchmarks\n"), set())
        for text in [
            "", "a: test\n", "a: test\n\n2 tests, 0 benchmarks\n",
            "a: test\na: test\n\n2 tests, 0 benchmarks\n",
            "a: test\n\n1 test, 0 benchmarks\nb: test\n",
            "a: test\nb: benchmark\n\n1 test, 1 benchmark\n",
        ]:
            with self.subTest(text=text), self.assertRaises(SystemExit):
                listing(text)

    def test_solver_pointer_width(self):
        """The guest must run the 32-bit witness even when both listings omit it."""
        solver = runpy.run_path(str(Path(__file__).with_name("wasi-solver.py")))
        check = solver["check_inventory"]
        common = {"ordinary"}
        guest = common | {solver["DEGREE_OVERFLOW"]}
        check("hypersolve", guest, common, False)
        check("hypersolve", guest, guest, True)
        for suite, names, host, host32 in [
            ("hypersolve", common, common, False),
            ("hypersolve", guest, common, True),
            ("hypersolve", guest, guest, False),
            ("hypersolve", guest | {"extra"}, common, False),
            ("hypersolve", guest, common | {"extra"}, False),
            ("other", guest, common, False),
        ]:
            with self.subTest(suite=suite, guest=names, host=host, host32=host32), self.assertRaises(SystemExit):
                check(suite, names, host, host32)

    def test_affine_replays(self):
        """A complete call count cannot substitute for a missing remainder form."""
        solver = runpy.run_path(str(Path(__file__).with_name("wasi-solver.py")))
        check = solver["check_affine_records"]
        records = [["AFFINE " + json.dumps([{"form": form}, 2, 3])]
                   for form in ("Lagrange", "MeanValue", "Adaptive") for _ in range(2)]
        _, _, count = next(iter(solver["REPLAYS"]["program_taylor_affine"].values()))
        self.assertEqual(count, len(records))
        check(records)
        for invalid in (records[:2], records[:2] * 3, records[::-1], records + records[:2],
                        [*records[:-1], [records[-1][0].replace("3]", "4]")]]):
            with self.subTest(records=invalid), self.assertRaises(SystemExit):
                check(invalid)

    def test_transcript(self):
        """Require one passed row per case and the complete successful run footer."""
        end = ("test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; "
               "3 filtered out; finished in 0.00s\n")
        row = "test a ... ok\n"
        start = "\nrunning 1 test\n"
        good = start + row + "\n" + end
        for output in [row, "test a ... TRACE result\nsecond line\nok\n",
                       "test a - should panic ... \npanic message\nok\n"]:
            with self.subTest(output=output):
                self.assertTrue(driver.completed(start + output + "\n" + end, {"a"}))
        empty = good.replace("1 test\n", "0 tests\n").replace(row, "").replace("1 passed", "0 passed")
        self.assertTrue(driver.completed(empty, set()))
        for malformed in [
            good + good, good + row, good + end, end + start + row,
            good.replace(row, row * 2), good.replace(row, "test a ... FAILED\n"),
            good.replace(row, "test a ... ignored\n"), good.replace(row, "test a ... \n"),
            good.replace(start, ""), good.replace(start, "running 2 tests\n"),
            good.split(" 0 measured")[0], good.replace("0 measured", "1 measured"),
            good.replace("test a ...", "test b ..."),
        ]:
            with self.subTest(transcript=malformed):
                self.assertFalse(driver.completed(malformed, {"a"}))


if __name__ == "__main__":
    unittest.main()
