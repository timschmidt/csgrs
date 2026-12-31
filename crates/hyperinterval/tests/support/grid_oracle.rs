//! Exact directed GMP grid conversion shared by transcendental oracles.
use rug::Rational;
/// Convert signed mantissa and exponent pairs into exact GMP rationals.
#[path = "dyadic_oracle.rs"]
mod dyadic_oracle;
/// Recover the exact rational value of a signed integer on a binary grid.
pub use dyadic_oracle::q;
/// Scale the two rational bounds to grid units, floor the lower and ceil the
/// upper, then restore the binary exponent. Round each argument independently.
/// These are outward bounds even when the arguments enclose only one value.
/// Tight point oracles must also rule out ambiguity within that enclosure.
/// Large shifts allocate exact integers.
pub fn bounds(lower: Rational, upper: Rational, precision: i32) -> (Rational, Rational) {
    let mut lo = lower;
    let mut hi = upper;
    if precision >= 0 {
        lo >>= precision as u32;
        hi >>= precision as u32;
    } else {
        lo <<= precision.unsigned_abs();
        hi <<= precision.unsigned_abs();
    }
    let expected_lower = q(lo.floor().numer(), precision);
    let expected_upper = q(hi.ceil().numer(), precision);
    (expected_lower, expected_upper)
}
