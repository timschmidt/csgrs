//! Independent directed MPFR logarithm and exact GMP grid rounding.
use hyperinterval::{DyadicInterval, ExtendedInterval, ExtendedIntervalView as View};
use rug::{Float, Rational, float::Round};

/// Verify that each finite endpoint selects a unique grid cell.
#[path = "monotone_oracle.rs"]
mod monotone_oracle;
/// Supply exact rational endpoints for the logarithm and its clipped domain.
pub use monotone_oracle::q;

/// Check the tight logarithm of ordered rational endpoints with positive
/// upper bound. A nonpositive lower bound requires a lower-unbounded ray.
/// Reject an unresolved finite bound at the 4096-bit reference precision.
pub fn verify(
    result: &ExtendedInterval<DyadicInterval>,
    a: &Rational,
    b: &Rational,
    precision: i32,
) {
    assert!(b > &0);
    // A ray has only one finite extremum, at b.
    let first = if a <= &0 { b } else { a };
    let (lower, upper) =
        monotone_oracle::range(first, b, precision, Float::ln_round).expect("finite log fixture");
    if a <= &0 {
        let View::Below(point) = result.view() else {
            panic!("expected lower-unbounded image");
        };
        let (a, b, e) = point.bounds().unwrap();
        assert_eq!(a, b);
        assert_eq!(q(b, e), upper);
    } else {
        finite(result, (lower, upper));
    }
}

/// Compare the finite image against the independently resolved grid endpoints.
fn finite(result: &ExtendedInterval<DyadicInterval>, (lo, hi): (Rational, Rational)) {
    let (a, b, e) = result.as_finite().unwrap().bounds().unwrap();
    assert_eq!(q(a, e), lo);
    assert_eq!(q(b, e), hi);
}

/// Check log(2^k) using directed bounds for log(2). Multiplication by negative
/// k reverses their order and avoids constructing a rational of size |k| bits.
pub fn log_two_multiple(result: &ExtendedInterval<DyadicInterval>, k: i64, precision: i32) {
    crate::mpfr_cache::cleanup_on_thread_exit();
    let mut lo = Float::with_val(4096, 2);
    let mut hi = lo.clone();
    lo.ln_round(Round::Down);
    hi.ln_round(Round::Up);
    let a = lo.to_rational().unwrap() * k;
    let b = hi.to_rational().unwrap() * k;
    let bracket = if k >= 0 { (a, b) } else { (b, a) };
    finite(
        result,
        monotone_oracle::resolve(bracket, precision).expect("log(2) multiple fixture"),
    );
}
