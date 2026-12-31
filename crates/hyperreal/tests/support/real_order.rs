//! Certified numerical comparisons for exact scalar fixtures.

use hyperreal::Real;

/// Require a certified numerical order for two finite fixtures. Fixtures
/// using this helper promise separation or proved equality by the default
/// comparison floor. An unresolved order fails the test.
#[track_caller]
pub(crate) fn real_order(left: &Real, right: &Real) -> std::cmp::Ordering {
    left.certified_cmp_until(right, Real::DEFAULT_COMPARISON_FLOOR)
        .ordering()
        .expect("fixture requires a certified order")
}
