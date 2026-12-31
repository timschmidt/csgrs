//! Independent directed MPFR arctangent and GMP output-grid conversion.
use hyperinterval::DyadicInterval;
use rug::{Float, Rational};

/// Resolve finite arctangents by monotonicity.
#[path = "monotone_oracle.rs"]
mod monotone_oracle;
/// Distinguish reversed reference data from an unresolved grid.
pub use monotone_oracle::GridError;
/// Transfer dyadic inputs and result bounds to exact GMP rationals.
pub use monotone_oracle::q;
/// Shared directed MPFR bounds for the infinite argument limits.
#[path = "half_pi.rs"]
mod quarter_turn;
/// Bracket the positive limit of principal arctangent.
pub use quarter_turn::half_pi;

/// Check both finite endpoints against independently resolved grid values.
fn finite(result: &DyadicInterval, lo: Rational, hi: Rational) {
    let (a, b, e) = result.bounds().unwrap();
    assert_eq!(q(a, e), lo);
    assert_eq!(q(b, e), hi);
}

/// Check the tight image of ordered rational endpoints. Require directed
/// 4096-bit MPFR to resolve the grid at both endpoints.
pub fn verify(result: &DyadicInterval, a: &Rational, b: &Rational, precision: i32) {
    let (lo, hi) =
        monotone_oracle::range(a, b, precision, Float::atan_round).expect("finite atan fixture");
    finite(result, lo, hi);
}

/// Check a finite image given separate brackets for its two extrema.
/// Each bracket must resolve a single grid decision, including when both
/// describe the same large finite argument or when one limit is exactly zero.
/// Report invalid brackets or ambiguity before asserting the native bounds.
pub fn verify_limits(
    result: &DyadicInterval,
    lower: (Rational, Rational),
    upper: (Rational, Rational),
    precision: i32,
) -> Result<(), GridError> {
    if lower.0 > upper.1 {
        return Err(GridError::Reversed);
    }
    let (lo, _) = monotone_oracle::resolve(lower, precision)?;
    let (_, hi) = monotone_oracle::resolve(upper, precision)?;
    finite(result, lo, hi);
    Ok(())
}
