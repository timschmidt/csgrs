"""Validate the exact Wasm call schedule before replay on the simulated Cortex-M4.

The Node host checks the mathematics. This layer checks which observations cross
the ABI and rejects conversions that would hide a change in the saved corpus.
"""
from collections import Counter

CALLS = {"conformance_probe": 837, "output_word": 3363, "range_probe": 269}


def schedule(reverse):
    """Yield the expected export and raw arguments, including repeated selector controls."""
    samples = range(164, -1, -1) if reverse else range(165)
    for index in samples:
        for action in range(5):
            yield "conformance_probe", [index, action]
            for word in (3, 0, 1, 2):
                yield "output_word", [index, action, word]
            if index == 0:
                for word in (4, 0, 0xffffffff):
                    yield "output_word", [index, action, word]

    # Both orders finish with the same Park boundary cases.
    low, high = -(1 << 31), (1 << 31) - 1
    extremes = (low, low + 1, -1, 0, 1, high)
    for a in extremes:
        for b in extremes:
            for rotation in (4, 0, 1, 2, 3):
                yield "range_probe", [a, b, rotation]
    for limit in (low, high):
        # BigInt division in the host truncates toward zero even for the lower limit.
        center = (abs(limit) * 5 // 7) * (-1 if limit < 0 else 1)
        for a in range(center - 8, center + 9):
            for b in (a, -a):
                yield "range_probe", [a, b, 4]
    for value in (low, 0, high):
        yield "range_probe", [value, value, 4]

    # Preserve the unsigned words. Reducing these on the host would bypass
    # the guest's action, sample and rotation selection.
    wrapped = (5, 6, 7, 8, 9, 0xffffffff)
    for index in (0xfffffffe, 0xffffffff):
        for action in wrapped:
            yield "conformance_probe", [index, action]
            for word in (3, 0, 1, 2):
                yield "output_word", [index, action, word]
    for rotation in wrapped:
        for a, b in ((low, 0), (0, low), (high, high)):
            yield "range_probe", [a, b, rotation]


def validate_orders(orders):
    """Reject missing, substituted or inconsistent observations before any simulator call.

    Expect JSON arrays with integer arguments and canonical signed decimal strings
    from the Wasm JS ABI. The two instances must agree on every repeated request.
    Matching responses alone do not validate the underlying transform.
    """
    if not isinstance(orders, list) or len(orders) != 2:
        raise ValueError("expected forward and reverse WASM replays")
    seen = {}
    for order, calls in enumerate(orders):
        if not isinstance(calls, list) or len(calls) != sum(CALLS.values()):
            raise ValueError(f"incomplete FOC call corpus in order {order}")
        counts = Counter()
        for pos, (name, args) in enumerate(schedule(order)):
            at = f"order {order}, call {pos}"
            row = calls[pos]
            if not isinstance(row, list) or len(row) != 3:
                raise ValueError(f"{at}: expected an export, arguments and return value")
            export, actual, value = row
            if export != name or actual != args or any(type(n) is not int for n in actual):
                raise ValueError(f"{at}: expected {name}{args}")
            counts[name] += 1
            if not isinstance(value, str) or not 1 <= len(value) <= 20:
                raise ValueError(f"{at}: expected a decimal return string")
            number = int(value)
            if str(number) != value or not -(1 << 63) <= number < 1 << 63:
                raise ValueError(f"{at}: expected a signed Wasm i64 result")
            if name == "range_probe" and number not in (0, 1):
                raise ValueError(f"{at}: invalid Park range status")
            if seen.setdefault((name, *args), number) != number:
                raise ValueError(f"{at}: inconsistent result for {name}{args}")
        if counts != CALLS:
            raise ValueError(f"incomplete FOC call corpus in order {order}")
