//! Exact small-coordinate fixtures shared by route and footprint replays.

use hyperlimit::Point2;
use hyperreal::{Rational, Real};

/// Lift an integer without a binary floating-point conversion.
pub fn r(value: i64) -> Real {
    Real::from(value)
}

/// Keep an exact fraction, including half-grid pad centers. The fixtures
/// supply strictly positive denominators.
pub fn rq(numerator: i64, denominator: i64) -> Real {
    Real::new(Rational::new(numerator) / Rational::new(denominator))
}

/// Make an integer point in the same units as the fixture dimensions.
pub fn p(x: i64, y: i64) -> Point2 {
    Point2::new(r(x), r(y))
}

/// Select a value in 1..=max by reducing one byte. Callers use positive
/// maxima no greater than 255.
pub fn positive(byte: u8, max: i64) -> i64 {
    i64::from(byte) % max + 1
}

/// Interpret a two’s-complement byte as a grid coordinate in −128..=127.
pub fn signed(byte: u8) -> i64 {
    i64::from(i8::from_ne_bytes([byte]))
}
