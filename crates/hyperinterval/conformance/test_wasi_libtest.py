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

    def test_dyadic_guest_coverage(self):
        """Both guest portfolios must exercise coarse domains and every grid and power pair."""
        scalar = runpy.run_path(str(Path(__file__).with_name("wasi-tests.py")))
        for real in (False, True):
            guest = scalar["required_guest_oracles"](real)
            for suite, case in [
                ("dyadic", "division_grid_and_power_vary_independently"),
                ("inverse_functions", "coarse_sources_clip_to_the_closed_unit_domain"),
                ("inverse_functions", "coarse_sources_outside_the_unit_domain_are_decided_by_sign"),
                ("inverse_functions", "coarse_sources_retain_open_limits_without_expanding_the_grid"),
            ]:
                with self.subTest(real=real, case=case):
                    remaining = [name for name in guest.get(suite, []) if name != case]
                    with self.assertRaisesRegex(SystemExit, case):
                        scalar["require_guest_oracles"](guest | {suite: remaining}, real)

    def test_real_bridge_guest_coverage(self):
        """A thread probe cannot replace the numerical checks in the WASI report."""
        scalar = runpy.run_path(str(Path(__file__).with_name("wasi-tests.py")))
        check = scalar["require_guest_oracles"]
        required = scalar["required_guest_oracles"]
        check(required(False), False)
        guest = required(True)
        check(guest, True)
        for suite, case in [
            ("real_bridge", "mpfr::real_bridges_enclose_independently_directed_mpfr_bounds"),
            ("real_dyadic_lifecycle", "a_cancelled_dyadic_reader_can_retry_after_an_independent_reader_refines"),
        ]:
            probe, _ = scalar["OS_PROBES"][suite]
            self.assertNotEqual(case, probe)
            self.assertIn(case, guest[suite])
            self.assertNotIn(suite, required(False))
            for replacement in ([], [probe]):
                with self.subTest(suite=suite, replacement=replacement), self.assertRaisesRegex(SystemExit, case):
                    check(guest | {suite: replacement}, True)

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


class LatticeEvidence(unittest.TestCase):
    """Match concatenated guest suites and source replay receipts."""

    @classmethod
    def setUpClass(cls):
        cls.wasm = runpy.run_path(str(driver.ROOT / "scripts/check_interval_wasm.py"))

    def test_cartesian_witnesses(self):
        """A passing subset cannot stand in for either replay suite or either IEEE path."""
        required = self.wasm["required_lattice_cases"]("midpoint")
        floating = {"exhaustive_strict_float_exact_oracles", "rectangular_ieee_products"}
        for group, cases in {
            "replay": {"arbitrary_dimensions_and_output_replay", "malformed_replay_and_empty_canonicalization",
                       "unit_and_empty_products_have_distinct_replays", "receiving_scale_controls_the_replayed_product"},
            "shape_replay": {"rectangular_replay_and_action", "retained_shape_inputs"},
            "arithmetic": floating | {"shared_budget_copies_exhaustion_and_retry",
                                      "allocation_requests_and_reset",
                                      "ordered_relations_stop_before_unaffordable_lanes"},
            "unqualified_cartesian": floating,
            "qualified_layout_abi": {"tests::qualification_and_wrapped_seed"},
            "unqualified_layout_abi": {"tests::qualification_and_wrapped_seed"},
        }.items():
            for case in cases:
                with self.subTest(group=group, missing=case):
                    names = sorted((required.get(group, set()) | {"control"}) - {case})
                    count = len(names)
                    listing = "".join(f"{name}: test\n" for name in names) + f"\n{count} tests, 0 benchmarks\n"
                    run = f"running {count} tests\n" + "".join(f"test {name} ... ok\n" for name in names)
                    run += (f"\ntest result: ok. {count} passed; 0 failed; 0 ignored; "
                            "0 measured; 0 filtered out; finished in 0.00s\n")
                    check = self.wasm["lattice_count"]
                    self.assertEqual(check(group, listing, run, set()), count)
                    with self.assertRaisesRegex(SystemExit, case):
                        check(group, listing, run, required.get(group, set()))

    def test_grouped_suites(self):
        """Zero-test harnesses remain explicit and other suites may reuse a name."""
        count = self.wasm["lattice_count"]
        one = "a: test\n\n1 test, 0 benchmarks\n"
        empty = "0 tests, 0 benchmarks\n"
        listing = one + empty + one
        row = "test a ... ok\n"
        good = ("\nrunning 1 test\n" + row + "\ntest result: ok. 1 passed; 0 failed; "
                "0 ignored; 0 measured; 0 filtered out; finished in 0.00s\n\n")
        zero = good.replace(row, "").replace("1 test\n", "0 tests\n").replace("1 passed", "0 passed")
        transcript = good + zero + good
        self.assertEqual(count("fixture", listing, transcript, {"a"}), 2)
        for inventory, output in [
            (empty, zero), (listing, good * 2), (listing, transcript * 2),
            (listing, zero + good * 2), (one, good.replace(row, "")),
            (one, good.replace(row, row * 2)), (one, good.replace("... ok", "... FAILED")),
            (one, good.replace("1 passed", "99 passed")), (one, good.split(" 0 ignored")[0]),
            (one, good.replace("test a", "test b")), (one, row + good),
            (one + "lost: test\n", good), (one.replace("1 test,", "2 tests,"), good),
        ]:
            with self.subTest(inventory=inventory, output=output), self.assertRaises(SystemExit):
                count("fixture", inventory, output, set())
        with self.assertRaises(SystemExit):
            count("fixture", listing, transcript, {"absent"})

    def test_lattice_sources(self):
        """Require the same authored sources on both receiving environments."""
        entries = list(self.wasm["lattice_replays"]())
        sources = {name: (features, case, wires) for name, features, case, wires in entries}
        self.assertEqual(len(sources), len(entries))
        for suite in ("affine_replay", "affine_chain_replay", "norm_replay"):
            self.assertEqual(len(sources[suite][2]), 1)
        for suite, count in [("width", 2), ("centered", 2), ("midpoint_radius", 3)]:
            qualified = sources[f"qualified_{suite}_replay"]
            unqualified = sources[f"unqualified_{suite}_replay"]
            self.assertIn("float-enclosure-wasip1", qualified[0].split(","))
            self.assertIn("float-enclosure", unqualified[0].split(","))
            self.assertNotIn("float-enclosure-wasip1", unqualified[0].split(","))
            self.assertEqual(qualified[1:], unqualified[1:])
            self.assertEqual(len(qualified[2]), count)

    def test_lattice_replay(self):
        """Record each source once inside the sole passing test, in either order."""
        check = self.wasm["check_lattice_replay"]
        wires = {"FIXED": "[1]", "FLOAT": "[2]"}
        fixed = "HYPERINTERVAL_REPLAYED child FIXED=[1]\n"
        ieee = "HYPERINTERVAL_REPLAYED child FLOAT=[2]\n"
        start = "\nrunning 1 test\ntest child ... "
        end = ("ok\n\ntest result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; "
               "1 filtered out; finished in 0.01s\n")
        good = start + ieee + fixed + end
        check("fixture", good, "child", wires)
        check("fixture", start + fixed + ieee + end, "child", wires)
        for damaged in [
            good.replace("\nok\n", "\nok\nFAILED\nok\n"),
            good.replace("\nok\n", "\nFAILED\n"), good.replace("test child ... ", ""),
            good.split(" 0 ignored")[0], good.replace(ieee, ""), good.replace(fixed, fixed * 2),
            good.replace(fixed, fixed + fixed.replace("[1]", "[2]")), good + ieee,
            fixed + start + ieee + end, good.replace("FLOAT=[2]", "FLOAT=[3]"),
        ]:
            with self.subTest(transcript=damaged), self.assertRaises(SystemExit):
                check("fixture", damaged, "child", wires)


if __name__ == "__main__":
    unittest.main()
