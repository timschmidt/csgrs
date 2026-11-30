//! Exact value transfer to independent GMP without floating conversion.
use rug::{Integer, Rational as Q};

/// Parse an integer mantissa in decimal and scale its exact GMP rational by
/// two to the signed exponent. The fixture must display a parseable integer.
/// Large shifts allocate storage proportional to the resulting bit length.
pub fn q(mantissa: &impl core::fmt::Display, exponent: i32) -> Q {
    let mut value = Q::from(mantissa.to_string().parse::<Integer>().unwrap());
    if exponent >= 0 {
        value <<= exponent as u32;
    } else {
        value >>= exponent.unsigned_abs();
    }
    value
}
