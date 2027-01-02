//! Every retained-point probe direction, replayed one at a time.
//!
//! Axis probes and direct ray classification usually decide these targets
//! before an oblique probe runs, so whole-query tests cannot show what one
//! oblique direction does. The original wrong answers came from oblique probes
//! meeting uncertified contacts: for y^2 <= x <= 1/4, a line through the branch
//! junction at the origin; below y = x^3 + 2x, the line y = 2x, which crosses
//! the graph in an odd-order contact at the origin. Skipping such a contact
//! drops a crossing. Check all fifteen directions for the three-carrier
//! paths, including the precise reason for each declined probe.
use super::fragment_location::FORCED_PROBE_CANDIDATE;
use super::{
    CurveRegionBooleanContext, CurveRegionBooleanOperand2, RetainedPointProbeClassification,
};
use crate::test_support::ratio as q;
use crate::{
    Classification, Curve2, CurveContext, CurveParameterRange2, CurvePath2, CurveRegion2, FillRule,
    LineSeg2, Point2, PolynomialCurveSet2, Real, RegionPointLocation,
};
use hypersolve::BivariatePolynomial;
use hypersolve::bivariate_topology::{BivariateCurveDomain, decompose_bivariate_curve};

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

/// Traverse the lower and upper sheets of y² = x, closed at x = 1/4.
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

/// Restrict one strict classification to the specified exterior candidate.
/// An out-of-range index leaves no chord and returns `Unsupported`.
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

/// Exercise the four corners, seven fallback points and four axes.
/// A missing candidate must decline rather than leaking the default search.
fn check_directions(
    path: &CurvePath2,
    point: &Point2,
    expected: RegionPointLocation,
    face_declines: &[usize],
    parity_declines: &[usize],
) {
    use crate::UncertaintyReason::{Boundary, Unsupported};
    use RetainedPointProbeClassification::{FilledRegion, LoopParity};
    for (kind, declined) in [(FilledRegion, face_declines), (LoopParity, parity_declines)] {
        for index in 0..=15 {
            let want = if index == 15 {
                Classification::Uncertain(Unsupported)
            } else if declined.contains(&index) {
                Classification::Uncertain(Boundary)
            } else {
                Classification::Decided(expected)
            };
            assert_eq!(
                probe_once(path, point, index, kind),
                want,
                "probe {index} at {point:?}"
            );
        }
    }
}

/// Check each exterior direction against analytically interior points, including reversed traversal.
#[test]
fn no_single_probe_direction_misclassifies_polynomial_interiors() {
    use RegionPointLocation::Inside;
    // (3/16)² = 9/256 < 1/8 < 1/4.
    let inside = Point2::new(q(1, 8), q(3, 16));
    let cap = parabola_path();
    check_directions(&cap, &inside, Inside, &[], &[]);
    check_directions(&cap.reversed().unwrap(), &inside, Inside, &[], &[]);
    // At x = 1/2 the graph lies at 9/8. Only the tight enclosure's
    // first corner produces the third-order contact below.
    let inside = Point2::new(q(1, 2), 1.into());
    check_directions(&cubic_path([-3, 3]), &inside, Inside, &[0], &[0]);
    check_directions(&cubic_path([-4, 4]), &inside, Inside, &[], &[]);
}

/// A probe can cross into material and leave again. Verify that parity
/// and the last crossing agree on points above both upper graphs.
#[test]
fn exterior_probes_keep_the_exit_crossing() {
    // (1/2)² > 1/8. Probe 4 hits the branch junction. Probe 14 runs
    // left along y = 1/2 through the upper corner. Its two opposite
    // crossing signs leave parity unchanged, but their conflicting face
    // labels cannot certify a last crossing.
    check_directions(
        &parabola_path(),
        &Point2::new(q(1, 8), q(1, 2)),
        RegionPointLocation::Outside,
        &[4, 14],
        &[4],
    );
    // 5/4 > 9/8 even though the target lies inside the cubic's box.
    check_directions(
        &cubic_path([-3, 3]),
        &Point2::new(q(1, 2), q(5, 4)),
        RegionPointLocation::Outside,
        &[],
        &[],
    );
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
        assert_eq!(
            probe_once(
                &cubic_path([-3, 3]),
                &Point2::new(q(1, 2), 1.into()),
                0,
                kind
            ),
            Classification::Uncertain(crate::UncertaintyReason::Boundary)
        );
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
