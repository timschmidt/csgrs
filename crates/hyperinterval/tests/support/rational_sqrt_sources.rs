//! Independent source instances for square-root and fractional-power admission tests.
use hyperinterval::RationalInterval;
use hyperreal::Rational;

use crate::coordinate;

/// Return a fresh source and its lower square-root mantissa on the sixteenths grid.
/// Cases 0 and 1 both represent {3} using shared or independently constructed endpoints.
/// Case 2 represents `[2,3]`. Every upper endpoint stores an initially unreduced ratio
/// with 98-bit reduction input. `warm` requests its numerator before interval construction.
pub fn source(case: u8, warm: bool) -> (RationalInterval, i64) {
    let right = coordinate(281_474_976_710_662., 3.);
    assert_eq!(right.reduction_input_bits(), 98);
    if warm {
        assert_eq!(right.numerator().bits(), 2);
    }
    let (left, lower_root) = match case {
        0 => return (RationalInterval::point(right), 27),
        1 => (Rational::from(3), 27),
        2 => (coordinate(6., 2.), 22),
        _ => unreachable!(),
    };
    (RationalInterval::new(left, right).unwrap(), lower_root)
}
