//! Checks even–odd fill between two parabolas sharing a horizontal tangent at
//! the origin. The point halfway between the branches at `x = 1/2` must be
//! inside, the common origin on the boundary and the opposite half-plane
//! outside. Require certification for either sign and either policy. The
//! first two bytes select distinct magnitudes from 1 through 16 modulo 16.
//! The third chooses reflection and policy. Short inputs and ties return.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

mod support;

use hypercurve::{
    Curve2, CurvePath2, CurveRegion2, FillRule, LineSeg2, Point2, PredicatePolicy,
    QuadraticBezier2, Real, RegionPointLocation,
};
use libfuzzer_sys::fuzz_target;

/// Provides the exact abscissa used for the middle control and the membership probes.
fn half() -> Real {
    (Real::from(1) / Real::from(2)).unwrap()
}

/// The graph `y = k x^2` on `x` in `[0, 1]`, leaving the origin horizontally.
fn parabola(k: &Real) -> QuadraticBezier2 {
    QuadraticBezier2::new(
        Point2::new(Real::zero(), Real::zero()),
        Point2::new(half(), Real::zero()),
        Point2::new(Real::one(), k.clone()),
    )
}

fuzz_target!(|data: &[u8]| {
    if data.len() < 3 {
        return;
    }
    // Two distinct curvatures with a common horizontal tangent at the origin.
    // The origin is a branch vertex that only second-order tangent ordering
    // resolves; the sign bit reflects the lens below the axis.
    let first = i32::from(data[0] % 16) + 1;
    let second = i32::from(data[1] % 16) + 1;
    if first == second {
        return;
    }
    let sign = if data[2] & 1 == 0 { 1 } else { -1 };
    let (a, b) = (Real::from(sign * first), Real::from(sign * second));
    let policy = if data[2] & 2 == 0 {
        PredicatePolicy::STRICT
    } else {
        PredicatePolicy::APPROXIMATE_512
    };
    let outgoing = Curve2::try_from(parabola(&a)).unwrap();
    let returning = support::certified_under(&policy, || {
        Curve2::try_from(parabola(&b)).unwrap().reversed()
    })
    .expect("reversal is exact");
    let closing = LineSeg2::try_new(
        Point2::new(Real::one(), a.clone()),
        Point2::new(Real::one(), b.clone()),
    )
    .expect("distinct curvatures give a nonzero closing segment");
    let path = CurvePath2::try_new(vec![outgoing, closing.try_into().unwrap(), returning])
        .expect("the lens boundary is connected");
    let region = support::certified_under(&policy, || {
        CurveRegion2::try_from_boundary_paths(&[path], FillRule::EvenOdd)
    })
    .expect("a simple tangent lens must be admitted");

    // At x = 1/2 the curves sit at a/4 and b/4, so (a+b)/8 is strictly inside.
    let eighth = (Real::from(1) / Real::from(8)).unwrap();
    let inside = Point2::new(half(), (&a + &b) * &eighth);
    let outside = Point2::new(half(), Real::from(-sign * 32));
    for (point, expected) in [
        (inside, RegionPointLocation::Inside),
        (outside, RegionPointLocation::Outside),
        (
            Point2::new(Real::zero(), Real::zero()),
            RegionPointLocation::Boundary,
        ),
    ] {
        let location = support::certified_under(&policy, || region.classify_point(&point.into()))
            .expect("classification completes");
        assert_eq!(location, expected);
    }
});
