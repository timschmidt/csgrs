//! Symbolic zero shared by library and integration controls for unresolved comparisons.

use hyperreal::Real;

/// An exact angle-addition zero outside the admitted normal-form frontier.
/// Terminal-policy tests must consume an actual unresolved decision.
pub(crate) fn terminally_unresolved_zero() -> Real {
    (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin()
}
