//! Strict and approximate predicate fixtures shared by board integration tests.

use hypercircuit::Real;

/// An identity from the sine addition formula whose two sides are structurally distinct.
pub(super) fn symbolic_zero() -> Real {
    // Independently zero by the sine addition formula, but undecided by the
    // current strict predicate kernel. This is a real terminal-consumption gate.
    (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin()
}
