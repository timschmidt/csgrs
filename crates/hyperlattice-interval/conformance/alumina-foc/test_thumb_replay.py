"""Check the replay contract without a compiler, firmware sibling or ARM emulator."""
from hashlib import sha256
import json
import unittest

from thumb_replay import schedule, validate_orders


class Replay(unittest.TestCase):
    """Exercise transport only. The live Node oracle supplies the actual transform results."""

    def setUp(self):
        """Use a complete pair of schedules with consistent placeholder result strings."""
        self.orders = [[[name, args, "0"] for name, args in schedule(reverse)]
                       for reverse in (False, True)]

    def test_order_matches_node_exports(self):
        """Pin the transform and boundary calls, then the common unsigned selector cases."""
        for calls, digest in zip(self.orders, (
            "902a2a585ae2c3c2747357546cca3741b1666d79de13d180646b54ed32bd088d",
            "ff4752e784a02672c4b0cac8664bb0bc1c73282db1d2064b0e794eb3f378fa7a",
        )):
            for rows, expected in (
                (calls[:4391], digest),
                (calls[4391:], "c4d8e1e1cbf9c169be5384d750e8033102242678cbe618f363d6a251c12ff746"),
            ):
                raw = json.dumps([row[:2] for row in rows], separators=(",", ":")).encode()
                self.assertEqual(sha256(raw).hexdigest(), expected)
        validate_orders(self.orders)

    def test_same_count_substitution(self):
        """The wrap control and the last range boundary must both be exercised."""
        for order, index, replacement in [(0, 5, 6), (1, 4390, 4389), (1, -1, -2)]:
            calls = self.orders[order]
            original = calls[index]
            calls[index] = calls[replacement]
            with self.subTest(order=order), self.assertRaises(ValueError):
                validate_orders(self.orders)
            calls[index] = original

    def test_host_must_not_reduce_selectors(self):
        """Even equal results cannot justify sending a pre-reduced argument to Thumb."""
        for index, argument, modulus in [(4391, 0, 165), (4392, 1, 5), (-1, 2, 5)]:
            args = self.orders[0][index][1]
            original = args[argument]
            args[argument] %= modulus
            with self.subTest(index=index), self.assertRaisesRegex(ValueError, "expected"):
                validate_orders(self.orders)
            args[argument] = original

    def test_register_aliases(self):
        """Reject extra arguments, modulo aliases and noninteger JSON numbers before zip/mask."""
        for args in ([0, 0, 3, 9], [0, 0], [0, 0, 3 + (1 << 32)], [False, 0, 3], [0, 0., 3]):
            self.orders[0][1][1] = args
            with self.subTest(args=args), self.assertRaises(ValueError):
                validate_orders(self.orders)

    def test_return_encoding(self):
        """A result that would agree after truncation must still be a canonical ABI string."""
        for result in (0, "00", "0_0", "-0", str(1 << 64), str(-(1 << 63) - 1)):
            for calls in self.orders:
                next(row for row in calls if row[:2] == ["conformance_probe", [0, 0]])[2] = result
            with self.subTest(result=result), self.assertRaises(ValueError):
                validate_orders(self.orders)

    def test_range_status(self):
        """Even consistent range observations have only two permitted status values."""
        for calls in self.orders:
            for row in calls:
                if row[0] == "range_probe":
                    row[2] = "2"
        with self.assertRaises(ValueError):
            validate_orders(self.orders)

    def test_instance_disagreement(self):
        """The same request cannot acquire another result when fixture order reverses."""
        self.orders[1][0][2] = "1"
        with self.assertRaisesRegex(ValueError, "inconsistent"):
            validate_orders(self.orders)

    def test_missing_call(self):
        """Truncating the last order must fail even if every remaining row is valid."""
        self.orders[1].pop()
        with self.assertRaises(ValueError):
            validate_orders(self.orders)


if __name__ == "__main__":
    unittest.main()
