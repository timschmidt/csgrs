//! Every retained-point probe direction, replayed one at a time.
//!
//! Axis probes and direct ray classification usually decide these targets
//! before an oblique probe runs, so whole-query tests cannot show what one
//! oblique direction does. The original wrong answers came from oblique probes
//! meeting uncertified contacts: for y^2 <= x <= 1/4, a line through the branch
//! junction at the origin; below y = x^3 + 2x, the line y = 2x, which crosses
//! the graph in an odd-order contact at the origin. Skipping such a contact
//! drops a crossing. Each candidate may refuse, but none may misclassify.
use super::fragment_location::FORCED_PROBE_CANDIDATE;
use super::{
    CurveRegionBooleanContext, CurveRegionBooleanOperand2, RetainedPointProbeClassification,
};
use crate::{
    Classification, Curve2, CurveContext, CurveParameterRange2, CurvePath2, CurveRegion2, FillRule,
    LineSeg2, Point2, PolynomialCurveSet2, Real, RegionPointLocation,
};
use hypersolve::BivariatePolynomial;
use hypersolve::bivariate_topology::{BivariateCurveDomain, decompose_bivariate_curve};

/// Construct an exact rational coordinate with a nonzero denominator.
fn q(n: i32, d: i32) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}

/// Retain the selected graph branches over the fixture abscissas from −1 to 1.
fn branches(equation: BivariatePolynomial, y: [i32; 2]) -> PolynomialCurveSet2 {
    let topology = decompose_bivariate_curve(
        &equation,
        &BivariateCurveDomain {
            first: [(-1).into(), 1.into()],
            second: [y[0].into(), y[1].into()],
        },
        Default::default(),
    )
    .unwrap();
    PolynomialCurveSet2::from_topology(topology, Default::default()).unwrap()
}

/// Join two exact fixture vertices in traversal order.
fn line(start: Point2, end: Point2) -> Curve2 {
    LineSeg2::try_new(start, end).unwrap().try_into().unwrap()
}

/// y^2 <= x <= 1/4.
fn parabola_path() -> CurvePath2 {
    let source = branches(
        BivariatePolynomial::new(vec![vec![0.into(), 0.into(), 1.into()], vec![(-1).into()]]),
        [-2, 2],
    );
    let range = CurveParameterRange2::try_new(Real::zero().into(), q(1, 4).into()).unwrap();
    CurvePath2::try_new(vec![
        source.curves()[0].restrict_source(range.clone()).unwrap(),
        line(
            Point2::new(q(1, 4), q(-1, 2)),
            Point2::new(q(1, 4), q(1, 2)),
        ),
        source.curves()[1]
            .restrict_source(range)
            .unwrap()
            .reversed()
            .unwrap(),
    ])
    .unwrap()
}

/// Below y = x^3 + 2x on [-1, 1], closed through (1, -3) and (-1, -3).
fn cubic_path(y: [i32; 2]) -> CurvePath2 {
    let source = branches(
        BivariatePolynomial::new(vec![
            vec![0.into(), 1.into()],
            vec![(-2).into()],
            vec![],
            vec![(-1).into()],
        ]),
        y,
    );
    CurvePath2::try_new(vec![
        source.curves()[0].clone(),
        line(pt!(1, 3), pt!(1, -3)),
        line(pt!(1, -3), pt!(-1, -3)),
    ])
    .unwrap()
}

/// Classifies `point` using only probe candidate `index`.
fn probe_once(
    path: &CurvePath2,
    point: &Point2,
    index: usize,
    kind: RetainedPointProbeClassification,
) -> Classification<RegionPointLocation> {
    let region =
        CurveRegion2::try_from_boundary_paths(std::slice::from_ref(path), FillRule::NonZero)
            .unwrap();
    let policy = CurveContext::STRICT;
    let context = CurveRegionBooleanContext::try_new_unary(&region, &policy).unwrap();
    FORCED_PROBE_CANDIDATE.with(|forced| forced.set(Some(index)));
    let location = context.classify_retained_point_off_boundary_by_probe_once(
        0,
        point.clone().into(),
        CurveRegionBooleanOperand2::First,
        kind,
    );
    FORCED_PROBE_CANDIDATE.with(|forced| forced.set(None));
    location.unwrap()
}

/// Check each exterior direction against analytically interior points, including reversed traversal.
#[test]
fn no_single_probe_direction_misclassifies_polynomial_interiors() {
    // Independently: (3/16)^2 = 9/256 < 1/8 < 1/4, and
    // -3 < 1 < (1/2)^3 + 2(1/2) = 9/8 with -1 < 1/2 < 1.
    let parabola_inside = Point2::new(q(1, 8), q(3, 16));
    let cubic_inside = Point2::new(q(1, 2), 1.into());
    let cases = [
        ("parabola", parabola_path(), parabola_inside.clone()),
        (
            "reversed parabola",
            parabola_path().reversed().unwrap(),
            parabola_inside,
        ),
        ("tight cubic", cubic_path([-3, 3]), cubic_inside.clone()),
        ("loose cubic", cubic_path([-4, 4]), cubic_inside),
    ];
    for (label, path, inside) in cases {
        for kind in [
            RetainedPointProbeClassification::FilledRegion,
            RetainedPointProbeClassification::LoopParity,
        ] {
            let mut decided = 0;
            // Each path has three carriers: 2*3+1 fallbacks, four corners and
            // four axis probes. Indices past the last candidate are empty.
            for index in 0..16 {
                match probe_once(&path, &inside, index, kind) {
                    Classification::Decided(RegionPointLocation::Inside) => decided += 1,
                    Classification::Decided(location) => {
                        panic!("{label}: probe candidate {index} classified {location:?}")
                    }
                    Classification::Uncertain(_) => {}
                }
            }
            assert!(decided > 0, "{label}: some probe direction must decide");
        }
    }
}

/// Require the oblique probe meeting the cubic with third-order contact to decline.
#[test]
fn original_oblique_cubic_probe_refuses_its_odd_order_contact() {
    // Corner 0 of the tight enclosure is (-2, -4), so this probe is y = 2x.
    // Its one contact with the graph is uncertified; ignoring it would report
    // no crossing and an outside point.
    for kind in [
        RetainedPointProbeClassification::FilledRegion,
        RetainedPointProbeClassification::LoopParity,
    ] {
        assert!(matches!(
            probe_once(
                &cubic_path([-3, 3]),
                &Point2::new(q(1, 2), 1.into()),
                0,
                kind
            ),
            Classification::Uncertain(_)
        ));
    }
}

/// The two graphs of x² + y² = 1/2 form a circle. The image
/// (−x − x²/4, y) reverses orientation on the entire source box.
/// A refused list of source branches must stop the pullback.
#[test]
fn orientation_source_storage_retry() {
    use crate::test_support::bivariate;
    use crate::{CurveFamily2, CurveOperation2, ExactCurveError, UncertaintyReason};
    let circle = branches(bivariate(&[&[-1, 0, 2], &[0], &[2]]), [-1, 1]);
    let map = crate::RationalMap2::new(
        [bivariate(&[&[0], &[-4], &[-1]]), bivariate(&[&[0, 4]])],
        bivariate(&[&[4]]),
    );
    let source = CurvePath2::try_new(vec![
        circle.curves()[0].clone(),
        circle.curves()[1].reversed().unwrap(),
    ])
    .unwrap();
    let image = CurvePath2::try_new(
        source
            .curves()
            .iter()
            .map(|c| c.rational_image(&map).unwrap())
            .collect(),
    )
    .unwrap();
    // Traverse the lower graph left to right, then the upper graph back.
    assert_eq!(
        source.simple_loop_orientation().unwrap(),
        crate::CurveLoopOrientation2::Counterclockwise
    );
    for policy in [
        crate::PredicatePolicy::STRICT,
        crate::PredicatePolicy::APPROXIMATE_512,
    ] {
        let query = || {
            crate::evaluate_under(policy, || image.simple_loop_orientation())
                .certified()
                .unwrap()
        };
        assert_eq!(query().unwrap(), crate::CurveLoopOrientation2::Clockwise);
        assert_eq!(
            crate::storage::with_refused_workspace(2, 0, query),
            Err(ExactCurveError::blocked(
                CurveOperation2::Classification,
                CurveFamily2::ImplicitPolynomial,
                UncertaintyReason::StorageUnavailable
            ))
        );
        assert_eq!(query().unwrap(), crate::CurveLoopOrientation2::Clockwise);
    }
}
