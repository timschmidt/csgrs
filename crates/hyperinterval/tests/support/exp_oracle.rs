//! Independent directed MPFR exponential and exact GMP grid conversion.
use hyperinterval::DyadicInterval;
use rug::{Float, Rational};

/// Resolve each endpoint independently by monotonicity.
#[path = "monotone_oracle.rs"]
mod monotone_oracle;
/// Distinguish reversed reference data from an unresolved grid.
pub use monotone_oracle::GridError;
/// Scale integer fixtures by a binary exponent before directed evaluation.
pub use monotone_oracle::q;

/// Check the tight exponential range on an ordered rational interval.
/// Return an error when the ordered input or either 4096-bit grid decision
/// cannot be established. A missing or mismatched native bound fails the test.
pub fn verify(
    result: &DyadicInterval,
    a: &Rational,
    b: &Rational,
    precision: i32,
) -> Result<(), GridError> {
    let (expected_lower, expected_upper) =
        monotone_oracle::range(a, b, precision, Float::exp_round)?;
    let (actual_lower, actual_upper, e) = result.bounds().unwrap();
    assert_eq!(
        q(actual_lower, e),
        expected_lower,
        "lower exp({a}), p={precision}"
    );
    assert_eq!(
        q(actual_upper, e),
        expected_upper,
        "upper exp({b}), p={precision}"
    );
    Ok(())
}
