#!/usr/bin/env python3
"""Exact analytic acceptance for the external IVP corpus; no solver-to-solver oracle."""
import argparse
from fractions import Fraction as Q
import json
import math
import re
import sys
from pathlib import Path

if not __debug__:
    raise RuntimeError("validation requires Python assertions enabled")

CASES = [(kind, box) for kind in ("constant", "exponential", "riccati", "oscillator",
                                "time_growth", "turnaround", "noncommuting", "two_rate",
                                "oscillator_long", "riccati_long")
         for box in (False, True)]
END_WIDTH = Q(1, 64)


def read_transcript(path):
    """Read one JSON object per nonblank line, rejecting conflicting or repeated fields."""
    def fields(pairs):
        """Require each key exactly once, also inside the integration settings."""
        record = dict(pairs)
        if len(record) != len(pairs):
            raise ValueError("duplicate transcript field")
        return record

    rows = []
    for line in path.read_text().splitlines():
        if line.strip():
            row = json.loads(line, object_pairs_hook=fields)
            if not isinstance(row, dict):
                raise ValueError("expected a transcript object")
            rows.append(row)
    return rows


def horizon(kind):
    """Exact horizon, per-piece step cap and whole-tube width limit."""
    if kind == "oscillator_long":
        return Q(8), Q(1, 8), Q(4)
    if kind == "riccati_long":
        return Q(1, 2), Q(1, 16), Q(4)
    return Q(1, 4), Q(1, 64) if kind == "two_rate" else Q(1, 16), Q(1)


def product(u, v):
    """Exact hull of {x*y : x in u, y in v} for closed rational intervals."""
    corners = [x * y for x in u for y in v]
    return min(corners), max(corners)


def series(kind, x):
    """Rational bounds from a positive-series tail or the alternating-series theorem."""
    if kind == "exp":
        term = total = Q(1)
        for k in range(1, 50):
            term *= x / k
            total += term
        first = term * x / 50
        return total, total + first / (1 - x / 51)
    term = Q(1) if kind == "cos" else x
    total = term
    for k in range(1, 40):
        a = 2 * k if kind == "cos" else 2 * k + 1
        term *= -x * x / (a * (a - 1))
        total += term
    a = 80 if kind == "cos" else 81
    following = term * -x * x / (a * (a - 1))
    return min(total, total + following), max(total, total + following)


def sqrt_bounds(x):
    """Enclose the nonnegative square root on the 180-bit dyadic grid."""
    scale = 1 << 180
    lower = math.isqrt(x.numerator * scale * scale // x.denominator)
    lo = Q(lower, scale)
    return lo, lo if lo * lo == x else Q(lower + 1, scale)


def oracle(kind, box):
    """Bound the initial set, terminal set and full-time coordinate ranges for one corpus IVP."""
    radius = Q(1, 1024) if box else Q(0)
    a, b, t = 1 - radius, 1 + radius, horizon(kind)[0]
    initial = [(a, b)]
    if kind == "constant":
        end = [(a + 2 * t, b + 2 * t)]
        tube = [(a, end[0][1])]
    elif kind == "exponential":
        lo, hi = series("exp", t)
        end = [(a * lo, b * hi)]
        tube = [(a, end[0][1])]
    elif kind in ("riccati", "riccati_long"):
        end = [(a / (1 - t * a), b / (1 - t * b))]
        tube = [(a, end[0][1])]
    elif kind == "oscillator":
        initial.append((-radius, radius))
        cl, cu = series("cos", t)
        sl, su = series("sin", t)
        end = [(a * cl - radius * su, b * cu + radius * su),
               (-b * su - radius * cu, -a * sl + radius * cu)]
        # x extrema: minimum at T, maximum at atan(radius/b), in [0,T].
        # y decreases throughout [0,T] for this entire initial rectangle.
        tube = [(end[0][0], sqrt_bounds(b * b + radius * radius)[1]),
                (end[1][0], radius)]
    elif kind == "oscillator_long":
        initial.append((-radius, radius))
        c, s = series("cos", t), series("sin", t)
        x0, y0 = (a, b), (-radius, radius)
        x = [sum(p) for p in zip(product(x0, c), product(y0, s))]
        minus_x0 = (-b, -a)
        y = [sum(p) for p in zip(product(minus_x0, s), product(y0, c))]
        end = [tuple(x), tuple(y)]
        # Horizon 8 exceeds a full turn, so both coordinates reach +-|(x0,y0)|;
        # the (b, radius) corner has the largest modulus.
        modulus = sqrt_bounds(b * b + radius * radius)[1]
        tube = [(-modulus, modulus), (-modulus, modulus)]
    elif kind == "time_growth":
        lo, hi = series("exp", t*t/2)
        end = [(a*lo, b*hi)]
        tube = [(a, end[0][1])]
    elif kind == "turnaround":
        end = initial.copy()  # t-4t² = 0 at T=1/4.
        tube = [(a, b+Q(1, 16))]  # Interior maximum at t=1/8.
    elif kind == "noncommuting":
        initial += [(-radius, radius), (a, b)]
        end = [(a-t*radius+t**3*a/6, b+t*radius+t**3*b/6),
               (-radius+t*t*a/2, radius+t*t*b/2), (a, b)]
        # The lower x envelope decreases until sqrt(2r/a), then increases.
        # At this root its value is a-(2/3)r*sqrt(2r/a). An upper sqrt bound
        # gives a certified lower bound on that minimum. Other extrema are monotone.
        assert 0 <= 2*radius/a <= t*t
        minimum = a-Q(2, 3)*radius*sqrt_bounds(2*radius/a)[1]
        tube = [(minimum, end[0][1]), (-radius, end[1][1]), (a, b)]
    elif kind == "two_rate":
        initial.append((a, b))
        end = []
        for rate in (1, 8):
            lo, hi = series("exp", rate*t)
            end.append((a/hi, b/lo))
        tube = [(value[0], b) for value in end]
    else:
        raise ValueError(f"unknown IVP: {kind}")
    return initial, end, tube


def binary64_endpoint(text):
    """Decode a finite hexadecimal binary64 exactly, including subnormals and signed zero."""
    assert isinstance(text, str), "expected a hexadecimal string"
    match = re.fullmatch(r"([+-]?)(?:0[xX])?([0-9a-fA-F]*)(?:\.([0-9a-fA-F]*))?(?:[pP]([+-]?[0-9]+))?",
                         text.strip())
    assert match, "invalid hexadecimal endpoint"
    sign, whole, fraction, power = match.groups()
    fraction = fraction or ""
    assert whole or fraction, "missing hexadecimal significand"
    significand = int(whole + fraction, 16)
    if not significand:
        return Q(0)
    # Remove binary trailing zeros so representability depends only on the
    # significant bits and their actual exponents. No intermediate float rounds.
    trailing = (significand & -significand).bit_length() - 1
    significand >>= trailing
    exponent = int(power or 0) - 4 * len(fraction) + trailing
    bits = significand.bit_length()
    assert bits <= 53 and exponent >= -1074 and exponent + bits <= 1024, "not an exact finite binary64"
    return (-significand if sign == "-" else significand) * Q(2) ** exponent


def decode(row, pair):
    """Return the ordered rational bounds of one dyadic triple or binary64 pair."""
    assert isinstance(pair, (list, tuple)), "expected an endpoint array"
    if row["encoding"] == "dyadic":
        lo, hi, exponent = pair
        assert type(exponent) is int and -10000 <= exponent <= 10000
        assert all(type(v) is int or (isinstance(v, str) and re.fullmatch(r"[+-]?[0-9]+", v))
                   for v in (lo, hi)), "noninteger dyadic mantissa"
        scale = Q(2) ** exponent
        result = Q(int(lo)) * scale, Q(int(hi)) * scale
    else:
        assert row["encoding"] == "ieee_hex" and len(pair) == 2
        result = tuple(binary64_endpoint(v) for v in pair)
    assert result[0] <= result[1]
    return result


def validate_configuration(row, kind, required):
    """Check reported work and bind current campaigns to the pinned integration policy."""
    for counter in ("graph_work", "scalar_work"):
        if required or counter in row:
            work = row.get(counter)
            assert type(work) is int and work > 0, (row["case"], counter)
    if not required:
        return

    expected = dict(coefficients="Recurrence", precision=-64, graph_entries=1_000_000,
                    graph_work=100_000_000, scalar_bits=16_384, scalar_work=10**12,
                    maximum_steps=256, maximum_halvings=16, maximum_expansions=4)
    if kind.endswith("_long"):
        expected.update(maximum_noise=16, remainder="Adaptive", round_coefficients=True,
                        column_cutoff_bits=16)
    settings = row.get("configuration")
    assert isinstance(settings, dict) and settings.keys() == expected.keys() | {"maximum_step"}, (
        row["case"], "missing or unexpected integration settings")
    for name, value in expected.items():
        actual = settings[name]
        assert type(actual) is type(value) and actual == value, (row["case"], name)
    for counter in ("graph_work", "scalar_work"):
        assert row[counter] <= settings[counter], (row["case"], counter)
    cap = horizon(kind)[1]
    assert decode(row, settings["maximum_step"]) == (cap, cap), (row["case"], "maximum_step")


def validate(rows, expected_solver=None):
    """Check one producer's full corpus, exact bounds and pinned adapter settings.

    An explicit expected solver binds a preflight or measurement block to its process.
    Only standalone analytic checks accept an entire historical Hyperdynamics
    transcript without settings. Other producers may use the common analytic oracle.
    """
    names = {f"{kind}_{'box' if box else 'point'}": (kind, box) for kind, box in CASES}
    assert len(rows) == len(names), "missing/duplicate corpus records"
    assert {row["case"] for row in rows} == set(names), "wrong corpus"
    solver = rows[0]["solver"] if expected_solver is None else expected_solver
    assert isinstance(solver, str) and solver.strip(), "missing certificate producer"
    require_settings = expected_solver is not None or any("configuration" in row for row in rows)
    result = []
    for row in rows:
        kind, box = names[row["case"]]
        assert row.get("kind", "certificate") == "certificate"
        assert row["solver"] == solver, "inconsistent certificate producer"
        if solver in ("hyperdynamics", "capd"):
            order = 3 if solver == "hyperdynamics" else 12
            assert type(row.get("order")) is int and row["order"] == order, "wrong Taylor order"
            encoding = "dyadic" if solver == "hyperdynamics" else "ieee_hex"
            assert row["encoding"] == encoding, "wrong adapter interval encoding"
            if solver == "hyperdynamics":
                method = "affine_noise" if kind.endswith("_long") else "cartesian"
                assert row.get("method") == method, "wrong evolution method"
                validate_configuration(row, kind, require_settings)
        assert row["status"] == "certified"
        assert type(row["pieces"]) is int and 0 < row["pieces"] <= 256
        assert decode(row, row["start"]) == (0, 0)
        end_time, cap, tube_width = horizon(kind)
        assert decode(row, row["end_time"]) == (end_time, end_time)
        times = [decode(row, value) for value in row["time_domains"]]
        assert len(times) == row["pieces"] + 1
        assert times[0] == (0, 0) and times[-1] == (end_time, end_time)
        for left, right in zip(times, times[1:]):
            assert 0 < right[0] - left[1] <= right[1] - left[0] <= cap
        initial, expected_end, expected_tube = oracle(kind, box)
        assert [decode(row, v) for v in row["initial"]] == initial
        widths = {}
        for label, expected, limit in [("end", expected_end, END_WIDTH),
                                        ("tube", expected_tube, tube_width)]:
            actual = [decode(row, v) for v in row[label]]
            assert len(actual) == len(expected)
            for lane, ((lo, hi), (el, eh)) in enumerate(zip(actual, expected)):
                assert lo <= el <= eh <= hi, (row["case"], label, lane, "analytic containment")
                assert hi - lo <= limit, (row["case"], label, lane, "width limit")
            widths[label] = [str(hi - lo) for lo, hi in actual]
        result.append({"case": row["case"], "solver": row["solver"],
                       "analytic_containment": True, "exact_widths": widths})
    return result


def main():
    """Read certificate rows from each JSON-lines transcript and emit exact width summaries."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("records", type=Path, nargs="+")
    args = parser.parse_args()
    output = []
    for path in args.records:
        rows = [row for row in read_transcript(path) if row.get("kind", "certificate") == "certificate"]
        output.extend(validate(rows))
        if rows[0]["solver"] == "hyperdynamics" and "configuration" not in rows[0]:
            print(f"{path}: historical transcript, integration settings unverified", file=sys.stderr)
    print(json.dumps(output, indent=2))


if __name__ == "__main__":
    main()
