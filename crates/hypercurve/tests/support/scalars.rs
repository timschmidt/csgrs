//! Exact trigonometric identities used to distinguish proof from a policy terminal.
#![allow(dead_code)]

use hyperreal::Real;

/// A nonliteral expression for zero whose exact normal form proves the unit-circle identity.
pub(crate) fn proved_trigonometric_zero() -> Real {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let original = &sine * &sine + &cosine * &cosine - Real::one();
    assert_ne!(original, Real::zero());
    original
}

/// A mathematical zero whose identity is intentionally outside bounded exact
/// normalization, so STRICT remains undecided and APPROXIMATE_512 may consume
/// only its terminal equality predicate.
pub(crate) fn terminally_unresolved_zero() -> Real {
    // Preserve the original identity as a newly certified proof case.
    assert_eq!(
        proved_trigonometric_zero().exact_rational_normal_form(),
        Some(hyperreal::Rational::zero())
    );
    // Angle addition keeps a separate exact zero outside the current proof frontier.
    (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin()
}

/// Pair a value with its sum with the angle-addition zero. The represented values are
/// mathematically equal, while the second carries the fixture’s distinct expression.
pub(crate) fn terminally_equal_pair(value: Real) -> (Real, Real) {
    let other = value.clone() + terminally_unresolved_zero();
    (value, other)
}
