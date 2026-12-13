//! Integer-grid acceptance for independently directed MPFR bounds in scalar tests.

use num::BigInt;
use rug::{Float, Integer};

/// Require both directed MPFR endpoints to lie within one unit of the sample.
/// Compare exact integer endpoints against the MPFR dyadics without rounding the acceptance interval.
pub(crate) fn assert_enclosed(actual: BigInt, lower: Float, upper: Float, context: &str) {
    let sample = Integer::from_str_radix(&actual.to_string(), 10).unwrap();
    let bottom = Integer::from(&sample - 1);
    let top = Integer::from(&sample + 1);
    assert!(
        lower <= upper && lower >= bottom && upper <= top,
        "{context}: [{lower}, {upper}] falls outside [{bottom}, {top}]"
    );
}
