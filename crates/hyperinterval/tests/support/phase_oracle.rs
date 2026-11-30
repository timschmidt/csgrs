//! Directed MPFR pi bounds and independent exact GMP phase selection.
use rug::{
    Float, Integer, Rational,
    float::{Constant, Round},
};
/// Return directed 4096-bit bounds for π divided by two as exact GMP rationals.
pub fn half_pi() -> (Rational, Rational) {
    crate::mpfr_cache::cleanup_on_thread_exit();
    let (a, _) = Float::with_val_round(4096, Constant::Pi, Round::Down);
    let (b, _) = Float::with_val_round(4096, Constant::Pi, Round::Up);
    (a.to_rational().unwrap() / 2, b.to_rational().unwrap() / 2)
}
/// Determine the floor of x/(π/2). Both quotient bounds must agree on that integer
/// for the oracle precision to resolve the fixture, including when x is negative.
pub fn index(x: &Rational, pi: &(Rational, Rational)) -> Integer {
    let a = (x.clone() / &pi.0).floor().numer().clone();
    let b = (x.clone() / &pi.1).floor().numer().clone();
    assert_eq!(a, b, "independent phase oracle needs more precision");
    a
}
