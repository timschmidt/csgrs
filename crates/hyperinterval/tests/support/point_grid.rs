//! Decide tight grid bounds for one value from a closed rational enclosure.
use super::bounds;
use rug::Rational;

/// Require the same grid floor and ceiling at both extremes. Monotonicity
/// then fixes both for every possible value, even at negative coordinates.
/// A bracket touching a grid line needs more evidence unless it is a singleton.
/// Fail the fixture on ambiguity or reversed bounds. Only use materializable
/// grids here, since exact GMP shifts can allocate in proportion to the exponent.
pub fn resolve((lo, hi): (Rational, Rational), precision: i32) -> (Rational, Rational) {
    assert!(lo <= hi, "reversed point enclosure");
    let lower = bounds(lo.clone(), lo, precision);
    let upper = bounds(hi.clone(), hi, precision);
    assert!(lower == upper, "unresolved grid at exponent {precision}");
    lower
}
