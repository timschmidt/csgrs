//! Common directed quarter-turn reference for inverse and periodic images.
use rug::{
    Float, Rational,
    float::{Constant, Round},
};
/// Return directed 4096-bit bounds for π divided by two as exact GMP rationals.
pub fn half_pi() -> (Rational, Rational) {
    crate::mpfr_cache::cleanup_on_thread_exit();
    let (a, _) = Float::with_val_round(4096, Constant::Pi, Round::Down);
    let (b, _) = Float::with_val_round(4096, Constant::Pi, Round::Up);
    (a.to_rational().unwrap() / 2, b.to_rational().unwrap() / 2)
}
