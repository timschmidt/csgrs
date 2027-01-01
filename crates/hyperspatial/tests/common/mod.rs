//! Shared exact inputs and strict comparison assertions for Hyperspatial integration tests.

#![allow(dead_code)]
use hyperlimit::{PredicatePolicy, compare_reals};
use hyperreal::Real;
use hyperspatial::*;
use std::sync::Arc;

/// Use the angle-addition identity sin(e + 1) − sin(e) cos(1) − cos(e) sin(1).
/// Its mathematical value is zero. Tests that require a particular proof
/// refusal should check that outcome on the relevant expression and policy.
pub fn unresolved_zero() -> Real {
    (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin()
}
/// Start a fresh strict comparison context with the default orchestration limits.
pub fn context() -> Context {
    Context::new(PredicatePolicy::STRICT, Limits::default())
}
/// Parse exact numeric fixture text, panicking on invalid authored literals.
pub fn r(value: &str) -> Real {
    value.parse().unwrap()
}
/// Label the fixture as an exact mathematical model at coordinate ingress.
pub fn input() -> InputProvenance {
    InputProvenance::new("analytical fixture", InputAccuracy::ExactModel)
}
/// Create the fixed terrestrial frame shared by compatible fixture positions.
pub fn reference() -> ReferenceFrame {
    ReferenceFrame::fixed("fixture:static-earth").unwrap()
}
/// Validate latitude in degrees and build a position with unrolled longitude, metre height and shared fixture provenance.
pub fn position(
    latitude: Real,
    longitude: Real,
    height: Real,
    ellipsoid: Arc<Ellipsoid>,
    ctx: &mut Context,
) -> GeodeticPosition {
    let latitude = Latitude::new(Angle::degrees(latitude), ctx).unwrap();
    GeodeticPosition::new(
        latitude,
        Longitude::unrolled(Angle::degrees(longitude)),
        Length::metres(height),
        ellipsoid,
        reference(),
        input(),
        ctx,
    )
    .unwrap()
}
/// Require a decided exact-value tie under the strict comparison policy.
pub fn equal(left: &Real, right: &Real) {
    let outcome = compare_reals(left, right, PredicatePolicy::STRICT);
    assert_eq!(
        outcome.value(),
        Some(std::cmp::Ordering::Equal),
        "{outcome:?}: {left} versus {right}"
    );
}
/// Require the actual value to lie in the closed expected ± half-unit interval under strict comparisons.
pub fn rounded(actual: &Real, expected: &str, half_unit: &str) {
    let expected = r(expected);
    let half_unit = r(half_unit);
    let lower = compare_reals(actual, &(&expected - &half_unit), PredicatePolicy::STRICT)
        .value()
        .unwrap();
    let upper = compare_reals(actual, &(&expected + &half_unit), PredicatePolicy::STRICT)
        .value()
        .unwrap();
    assert_ne!(
        lower,
        std::cmp::Ordering::Less,
        "{actual} below rounded fixture {expected}"
    );
    assert_ne!(
        upper,
        std::cmp::Ordering::Greater,
        "{actual} above rounded fixture {expected}"
    );
}
