//! Independent exact grid tightness and directed MPFR square-root oracle.
use hyperinterval::DyadicInterval;
use rug::{Complete, Float, Rational as Q, float::Round};

#[path = "dyadic_oracle.rs"]
mod dyadic_oracle;
/// Transfer dyadic inputs and candidate square roots exactly for rational squaring.
///
pub use dyadic_oracle::q;

/// Verify tight outward grid bounds for a nonempty, clipped input `[a,b]`.
/// Exact GMP squares establish containment and rule out each inward neighbor.
/// A separate directed MPFR calculation checks both endpoints. Fixtures must
/// fit GMP allocation limits and MPFR's exponent and precision ranges.
pub fn verify(result: &DyadicInterval, a: Q, b: Q, precision: i32) {
    let (lo, hi, exponent) = result.bounds().unwrap();
    // At this precision both grid endpoints and their squares are exactly
    // representable. Directed input conversion therefore cannot cross either
    // squared bound, even when a rational source rounds to that bound.
    let check_bits = u32::try_from(lo.bits().max(hi.bits()).saturating_mul(2))
        .expect("fixture exceeds MPFR precision range")
        .max(4096);
    let lo = q(lo, exponent);
    let hi = q(hi, exponent);
    let step = q(&1, precision);
    assert!(lo >= 0 && hi >= 0);
    assert!(lo.clone().square() <= a);
    assert!(hi.clone().square() >= b);
    assert!((lo.clone() + &step).square() > a);
    if hi > 0 {
        assert!((hi.clone() - &step).square() < b);
    }
    assert!((&lo / &step).complete().is_integer());
    assert!((&hi / &step).complete().is_integer());
    crate::mpfr_cache::cleanup_on_thread_exit();
    let (mut down, _) = Float::with_val_round(check_bits, &a, Round::Down);
    let (mut up, _) = Float::with_val_round(check_bits, &b, Round::Up);
    down.sqrt_round(Round::Down);
    up.sqrt_round(Round::Up);
    assert!(lo <= down.to_rational().unwrap());
    assert!(hi >= up.to_rational().unwrap());
}
