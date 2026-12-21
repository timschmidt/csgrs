"""Independent contract witnesses for the maintained comparison oracle."""
import copy
from fractions import Fraction as Q
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from validate import CASES, decode, horizon, oracle, read_transcript, series, sqrt_bounds, validate

FIELDS = ("constant", "exponential", "riccati", "oscillator", "time_growth",
          "turnaround", "noncommuting", "two_rate", "oscillator_long", "riccati_long")


def dyadic(pair):
    """Round a rational interval outward to a 160-bit dyadic test enclosure."""
    scale = 1 << 160
    lo, hi = pair
    return [str(lo * scale // 1), str(-(-hi * scale // 1)), -160]


def synthetic_corpus():
    """Outward dyadic oracle hulls for validator tests, never solver certificates."""
    rows = []
    for kind, box in CASES:
        initial, end, tube = oracle(kind, box)
        end_time, cap, _ = horizon(kind)
        pieces = int(end_time / cap)
        rows.append({"kind": "certificate", "solver": "test_only", "case": f"{kind}_{'box' if box else 'point'}",
                     "status": "certified", "encoding": "dyadic", "pieces": pieces,
                     "start": dyadic((Q(0), Q(0))), "end_time": dyadic((end_time, end_time)),
                     "time_domains": [dyadic((i * cap, i * cap)) for i in range(pieces + 1)],
                     "initial": [dyadic(v) for v in initial], "end": [dyadic(v) for v in end],
                     "tube": [dyadic(v) for v in tube]})
    return rows


def hyperdynamics_corpus():
    """Give the synthetic bounds the current adapter's settings and positive work counts."""
    rows = synthetic_corpus()
    for row in rows:
        kind = row["case"].rsplit("_", 1)[0]
        long = kind.endswith("_long")
        config = dict(coefficients="Recurrence", precision=-64, graph_entries=1_000_000,
                      graph_work=100_000_000, scalar_bits=16_384, scalar_work=10**12,
                      maximum_steps=256, maximum_halvings=16, maximum_expansions=4,
                      maximum_step=dyadic((horizon(kind)[1],) * 2))
        if long:
            config.update(maximum_noise=16, remainder="Adaptive", round_coefficients=True,
                          column_cutoff_bits=16)
        row.update(solver="hyperdynamics", order=3, configuration=config, graph_work=1,
                   scalar_work=1, method="affine_noise" if long else "cartesian")
    return rows


class OracleContract(unittest.TestCase):
    """Exercise the independent analytic bounds, record encodings and corpus identity."""

    def test_all_original_and_extended_fields_have_both_initial_sets(self):
        self.assertEqual(CASES, [(kind, box) for kind in FIELDS for box in (False, True)])

    def test_turnaround_endpoint_does_not_cover_interior_maximum(self):
        for box in (False, True):
            initial, end, tube = oracle("turnaround", box)
            self.assertEqual(end, initial)
            self.assertEqual(tube, [(initial[0][0], initial[0][1] + Q(1, 16))])

    def test_noncommuting_polynomial_has_an_interior_minimum(self):
        initial, end, tube = oracle("noncommuting", False)
        self.assertEqual(initial, [(1, 1), (0, 0), (1, 1)])
        self.assertEqual(end, [(Q(385, 384), Q(385, 384)), (Q(1, 32), Q(1, 32)), (1, 1)])
        self.assertEqual(tube, [(1, Q(385, 384)), (0, Q(1, 32)), (1, 1)])
        initial, end, tube = oracle("noncommuting", True)
        a, b = initial[0]
        r, t = Q(1, 1024), Q(1, 32)
        interior = a - r * t + a * t**3 / 6
        self.assertLess(interior, a)
        self.assertLessEqual(tube[0][0], interior)
        self.assertGreater(end[0][0], a)
        self.assertEqual(end[0], (a-r/4+a/Q(384), b+r/4+b/Q(384)))

    def test_time_growth_and_two_decay_rates(self):
        initial, end, tube = oracle("time_growth", False)
        self.assertEqual(initial, [(1, 1)])
        self.assertTrue(1 + Q(1, 32) < end[0][0] <= end[0][1] < Q(32, 31))
        self.assertEqual(tube, [(1, end[0][1])])
        initial, end, tube = oracle("two_rate", False)
        self.assertEqual(initial, [(1, 1), (1, 1)])
        self.assertTrue(Q(3, 4) < end[0][0] <= end[0][1] < Q(4, 5))
        self.assertTrue(Q(1, 8) < end[1][0] <= end[1][1] < Q(1, 7))
        self.assertEqual(tube, [(v[0], 1) for v in end])

    def test_original_series_identities_and_sqrt_bounds(self):
        self.assertEqual(series("exp", Q(0)), (1, 1))
        self.assertEqual(series("cos", Q(0)), (1, 1))
        self.assertEqual(series("sin", Q(0)), (0, 0))
        lo, hi = series("exp", Q(2))
        self.assertTrue(7 < lo <= hi < 8)
        for numerator in range(50):
            for denominator in range(1, 31):
                x = Q(numerator, denominator)
                lo, hi = sqrt_bounds(x)
                self.assertTrue(lo >= 0 and lo*lo <= x <= hi*hi)
                self.assertLessEqual(hi-lo, Q(1, 1 << 180))

    def test_validator_requires_new_dimensions_extrema_and_step_cap(self):
        rows = synthetic_corpus()
        self.assertEqual(len(validate(rows)), 20)
        cases = {row["case"]: i for i, row in enumerate(rows)}
        for name in ("turnaround_point", "noncommuting_box"):
            broken = copy.deepcopy(rows)
            row = broken[cases[name]]
            initial, end, _ = oracle(name.rsplit('_', 1)[0], name.endswith('box'))
            row["tube"][0] = dyadic((min(initial[0][0], end[0][0]), max(initial[0][1], end[0][1])))
            with self.assertRaises(AssertionError):
                validate(broken)
        broken = copy.deepcopy(rows)
        broken[cases["noncommuting_point"]]["end"].pop()
        with self.assertRaises(AssertionError):
            validate(broken)
        broken = copy.deepcopy(rows)
        row = broken[cases["two_rate_point"]]
        row["pieces"] = 4
        row["time_domains"] = [dyadic((Q(i, 16), Q(i, 16))) for i in range(5)]
        with self.assertRaises(AssertionError):
            validate(broken)

    def test_long_rotation_crosses_a_full_turn_and_long_steps_are_capped(self):
        initial, end, tube = oracle("oscillator_long", False)
        self.assertEqual(initial, [(1, 1), (0, 0)])
        cos, sin = series("cos", Q(8)), series("sin", Q(8))
        self.assertTrue(Q(-15, 100) < cos[0] <= cos[1] < Q(-14, 100))
        self.assertTrue(Q(98, 100) < sin[0] <= sin[1] < Q(99, 100))
        self.assertEqual(end, [cos, (-sin[1], -sin[0])])
        self.assertEqual(tube, [(-1, 1), (-1, 1)])
        rows = synthetic_corpus()
        cases = {row["case"]: i for i, row in enumerate(rows)}
        broken = copy.deepcopy(rows)
        row = broken[cases["oscillator_long_box"]]
        # A hull of the initial and final sets misses the turn's extrema.
        row["tube"] = [dyadic((min(a[0], b[0]), max(a[1], b[1])))
                       for a, b in zip(*oracle("oscillator_long", True)[:2])]
        with self.assertRaises(AssertionError):
            validate(broken)
        broken = copy.deepcopy(rows)
        row = broken[cases["riccati_long_point"]]
        row["pieces"] = 4
        row["time_domains"] = [dyadic((Q(i, 8), Q(i, 8))) for i in range(5)]
        with self.assertRaises(AssertionError):
            validate(broken)

    def test_decode_preserves_only_exact_encoded_endpoints(self):
        """Coercing fractional mantissas or rounding hex strings changes the certificate."""
        for pair in [[1.75, 1.75, 0], [True, True, 0], ["1", "1", False]]:
            with self.subTest(pair=pair), self.assertRaises(AssertionError):
                decode({"encoding": "dyadic"}, pair)
        self.assertEqual(decode({"encoding": "dyadic"}, ["-3", 5, -2]), (Q(-3, 4), Q(5, 4)))
        for pair in ["12", [1, 2], ["1", "2", "3"]]:
            with self.subTest(pair=pair), self.assertRaises(AssertionError):
                decode({"encoding": "ieee_hex"}, pair)
        for text in ["0x1.00000000000001p+0", "0x1p-1075", "0x1p+1024"]:
            with self.subTest(text=text), self.assertRaises(AssertionError):
                decode({"encoding": "ieee_hex"}, [text, text])
        for text, expected in [("-0x0p+0", Q(0)), ("0x.8p-1073", Q(1, 2**1074)),
                               ("0x1.fffffffffffffp1023", Q(2**1024 - 2**971))]:
            self.assertEqual(decode({"encoding": "ieee_hex"}, [text, text]), (expected, expected))

    def test_solver_identity_and_integer_piece_count(self):
        """A different adapter or a coerced piece count cannot certify this run."""
        rows = synthetic_corpus()
        with self.assertRaises(AssertionError):
            validate(rows, "hyperdynamics")
        rows[0]["pieces"] = float(rows[0]["pieces"])
        with self.assertRaises(AssertionError):
            validate(rows)

    def test_pinned_adapter_settings_are_part_of_acceptance(self):
        """Identical enclosures can be labeled with the wrong order, method or encoding."""
        rows = hyperdynamics_corpus()
        self.assertEqual(len(validate(rows, "hyperdynamics")), 20)
        for case, field, wrong in [("constant_point", "order", 12),
                                   ("constant_point", "order", 3.0),
                                   ("constant_box", "method", "affine_noise"),
                                   ("oscillator_long_point", "method", "cartesian"),
                                   ("riccati_long_box", "method", None)]:
            incorrect = copy.deepcopy(rows)
            next(r for r in incorrect if r["case"] == case)[field] = wrong
            with self.subTest(case=case, field=field, wrong=wrong), self.assertRaises(AssertionError):
                validate(incorrect, "hyperdynamics")
        for row in rows:
            row.update(solver="capd", order=12)
        with self.assertRaises(AssertionError):
            validate(rows, "capd")

    def test_historical_records_cannot_certify_a_current_measurement(self):
        """Old records remain usable for analytic checks only as a whole historical run."""
        rows = hyperdynamics_corpus()
        settings = [row.pop("configuration") for row in rows]
        self.assertEqual(len(validate(rows)), 20)
        with self.assertRaises(AssertionError):
            validate(rows, "hyperdynamics")
        rows[-1]["configuration"] = settings[-1]
        with self.assertRaises(AssertionError):
            validate(rows)

    def test_changed_solver_controls_do_not_relabel_the_same_enclosures(self):
        """A previous method or even a numerically equal mistyped limit invalidates the run."""
        rows = hyperdynamics_corpus()
        for index, field, value in [
            (0, "coefficients", "Formulas"), (0, "precision", -63),
            (0, "graph_entries", 0), (0, "graph_work", 100_000_000.0),
            (0, "scalar_work", 10**13), (0, "scalar_bits", 8192),
            (0, "maximum_steps", 257), (0, "maximum_halvings", 17),
            (0, "maximum_expansions", 5), (0, "maximum_noise", 16),
            (14, "maximum_step", ["1", "1", -4]), (16, "maximum_noise", 2),
            (17, "remainder", "Lagrange"), (18, "round_coefficients", 1),
            (19, "column_cutoff_bits", None),
        ]:
            wrong = copy.deepcopy(rows)
            wrong[index]["configuration"][field] = value
            with self.subTest(field=field), self.assertRaises(AssertionError):
                validate(wrong, "hyperdynamics")

    def test_integration_work_requires_bounded_integer_counts(self):
        """A reported counter must fit its own policy and stay separate from preparation."""
        rows = hyperdynamics_corpus()
        for field in ("graph_work", "scalar_work"):
            for value in (False, 1.0, -1, 0, rows[0]["configuration"][field] + 1, None):
                wrong = copy.deepcopy(rows)
                if value is None:
                    del wrong[0][field]
                else:
                    wrong[0][field] = value
                with self.subTest(field=field, value=value), self.assertRaises(AssertionError):
                    validate(wrong, "hyperdynamics")

    def test_transcript_cannot_overwrite_evidence(self):
        """The last value for a repeated setting or status cannot erase an earlier value."""
        with TemporaryDirectory() as directory:
            path = Path(directory) / "block.jsonl"
            for text in ['{"configuration":{"coefficients":"Formulas","coefficients":"Recurrence"}}',
                         '{"status":"stopped","status":"certified"}', '{"sample":1,"sample":1}', '[]']:
                path.write_text(text)
                with self.subTest(text=text), self.assertRaises(ValueError):
                    read_transcript(path)

    def test_producer_must_be_named(self):
        """Consistently unnamed records do not identify a solver."""
        rows = synthetic_corpus()
        for label in (None, False, "   "):
            for row in rows:
                row["solver"] = label
            with self.subTest(label=label), self.assertRaises(AssertionError):
                validate(rows)

    def test_one_transcript_cannot_combine_two_producers(self):
        """Replacing one case with a different producer cannot complete the original corpus."""
        rows = synthetic_corpus()
        rows[-1]["solver"] = "second_test_only"
        with self.assertRaises(AssertionError):
            validate(rows)

    def test_unknown_field_is_not_silently_an_oscillator(self):
        with self.assertRaises(ValueError):
            oracle("unknown", False)


if __name__ == "__main__":
    unittest.main()
