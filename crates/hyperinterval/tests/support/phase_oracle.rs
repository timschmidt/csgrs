//! Directed MPFR pi bounds and independent exact GMP phase selection.
use rug::{Integer, Rational};

/// Shared 4096-bit MPFR bracket for a quarter turn.
#[path = "half_pi.rs"]
mod quarter_turn;
/// Locate extrema and poles relative to both bounds on π/2.
pub use quarter_turn::half_pi;

/// Determine the floor of x/(π/2). Both quotient bounds must agree on that integer
/// for the oracle precision to resolve the fixture, including when x is negative.
pub fn index(x: &Rational, pi: &(Rational, Rational)) -> Integer {
    let a = (x.clone() / &pi.0).floor().numer().clone();
    let b = (x.clone() / &pi.1).floor().numer().clone();
    assert_eq!(a, b, "independent phase oracle needs more precision");
    a
}
