//! Region intersection and regularized Boolean regressions.
//!
//! Test exact chart replay, filled-set ownership and reuse of generated
//! boundaries. Separate local predicate receipts from the qualification
//! retained by earlier terminal decisions.

#[path = "support/boolean_membership.rs"]
mod boolean_membership;
use boolean_membership::expected_locations;
use support::IntoCertified;

#[macro_use]
mod support;
use hypercurve::{
    BooleanOp, BulgeVertex2, Classification, Contour2, Curve2, CurveCertainty,
    CurveParameterRange2, CurvePath2, CurveRegion2, ExactCurveError, LineSeg2, Point2,
    PredicatePolicy, Real, RegionPointLocation, Segment2,
};
use hypercurve::{
    CircularArc2, CubicBezier2, CurveRegionLoopRole, FillRule, OffsetCornerStyle2,
    QuadraticBezier2, RationalBezier2,
};

/// Construct an exact Cartesian fixture point from signed integers.
fn point(x: i64, y: i64) -> Point2 {
    Point2::new(Real::from(x), Real::from(y))
}

/// Fail on a consumed terminal before extracting the operation's payload.
fn certified<T>(outcome: impl support::IntoCertified<T>) -> T {
    outcome.into_certified()
}

use crate::support::decided;

/// Rechart the cap between x = −y² and x = −y on 0 ≤ y ≤ 1. Check
/// bounds and membership in both directions on three shifted domains,
/// including degree elevation to a rational quintic.
#[test]
fn finite_bezier_charts_preserve_bounds_boundary_and_winding() {
    use hypercurve::{CurveGeometry2, RationalQuadraticBezier2};
    let ratio = |n, d| (Real::from(n) / Real::from(d)).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for shift in [0, 1, -2] {
            let s = Real::from(shift);
            // Every chart traces the same cap, P(t) = (-(t-s)^2, t-s).
            let controls = [
                Point2::new(-(&s * &s), -&s),
                Point2::new(-(&s * &s) + &s, ratio(1, 2) - &s),
                Point2::new(-((Real::one() - &s) * (Real::one() - &s)), Real::one() - &s),
            ];
            let blend = |a: &Point2, b: &Point2| {
                Point2::new(
                    (a.x() + Real::from(2) * b.x()) * ratio(1, 3),
                    (a.y() + Real::from(2) * b.y()) * ratio(1, 3),
                )
            };
            let sources = [
                CurveGeometry2::QuadraticBezier(QuadraticBezier2::new(
                    controls[0].clone(),
                    controls[1].clone(),
                    controls[2].clone(),
                )),
                CurveGeometry2::CubicBezier(CubicBezier2::new(
                    controls[0].clone(),
                    blend(&controls[0], &controls[1]),
                    blend(&controls[2], &controls[1]),
                    controls[2].clone(),
                )),
                CurveGeometry2::RationalQuadraticBezier(
                    RationalQuadraticBezier2::try_new(
                        controls[0].clone(),
                        controls[1].clone(),
                        controls[2].clone(),
                        Real::one(),
                        Real::one(),
                        Real::one(),
                    )
                    .unwrap(),
                ),
                CurveGeometry2::RationalBezier(
                    RationalBezier2::try_new(controls.to_vec(), vec![Real::one(); 3])
                        .unwrap()
                        .elevated_to_degree(5)
                        .unwrap(),
                ),
            ];
            for source in sources {
                for reversed in [false, true] {
                    let endpoints = if reversed {
                        [point(0, 0), point(-1, 1)]
                    } else {
                        [point(-1, 1), point(0, 0)]
                    };
                    let (start, end) = if reversed {
                        (&s + Real::one(), s.clone())
                    } else {
                        (s.clone(), &s + Real::one())
                    };
                    let range = decided(
                        crate::support::under_classified_result(&policy, || {
                            CurveParameterRange2::try_new(start.into(), end.into())
                        })
                        .unwrap(),
                    );
                    let curve = certified(
                        crate::support::under(&policy, || {
                            Curve2::try_from_bezier_range(source.clone(), range)
                        })
                        .unwrap(),
                    );
                    let curve_bounds = curve.bounds().unwrap().clone();
                    let chord = crate::support::under(&policy, || {
                        Curve2::try_line(endpoints[0].clone().into(), endpoints[1].clone().into())
                    })
                    .unwrap()
                    .into_certified();
                    let path = certified(
                        crate::support::under(&policy, || CurvePath2::try_new(vec![curve, chord]))
                            .unwrap(),
                    );
                    let region = certified(
                        crate::support::under(&policy, || {
                            CurveRegion2::try_from_boundary_paths_with_loop_semantics(
                                &[path],
                                &[CurveRegionLoopRole::Material],
                                &[FillRule::NonZero],
                            )
                        })
                        .unwrap(),
                    );
                    let paths = certified(
                        crate::support::under(&policy, || region.boundary_paths()).unwrap(),
                    );
                    assert_eq!(paths.len(), 1);
                    let region_bounds = crate::support::under(&policy, || region.bounds()).unwrap();
                    assert_eq!(region_bounds.certainty, CurveCertainty::Certified);
                    let region_bounds = region_bounds.value.expect("a nonempty region has bounds");
                    for n in 0..=4 {
                        let t = ratio(n, 4);
                        let sample = Point2::new(-(&t * &t), t);
                        for bounds in [&curve_bounds, &region_bounds] {
                            assert_eq!(
                                crate::support::under_classified(&policy, || bounds
                                    .contains_point(&sample)),
                                Classification::Decided(true)
                            );
                        }
                    }
                    for (n, expected) in [
                        (-5, RegionPointLocation::Outside),
                        (-4, RegionPointLocation::Boundary),
                        (-3, RegionPointLocation::Inside),
                        (-2, RegionPointLocation::Boundary),
                        (-1, RegionPointLocation::Outside),
                        (0, RegionPointLocation::Outside),
                        (1, RegionPointLocation::Outside),
                    ] {
                        let location = crate::support::under(&policy, || {
                            region.classify_point(&Point2::new(ratio(n, 8), ratio(1, 2)).into())
                        })
                        .unwrap();
                        assert_eq!(location.certainty, CurveCertainty::Certified);
                        assert_eq!(
                            location.value, expected,
                            "shift={shift}, reversed={reversed}, n={n}, source={source:?}"
                        );
                    }
                }
            }
        }
    }
}

/// Test finite restrictions on either side of the weight zero at 1 − 1/√2.
/// The pole in the original chart must not invalidate either retained cap.
#[test]
fn native_chart_poles_do_not_block_finite_region_queries() {
    use hypercurve::CurveGeometry2;
    let q = |n, d| (Real::from(n) / Real::from(d)).unwrap();
    let source = RationalBezier2::try_new(
        vec![point(0, 0), point(0, 1), point(1, 0)],
        vec![Real::one(), -Real::one(), -Real::one()],
    )
    .unwrap();
    // W = 1-4t+2t² vanishes between the two finite restrictions.
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (start, end) in [(Real::zero(), q(1, 4)), (q(3, 4), Real::one())] {
            let a = crate::support::under_value(&policy, || source.point_at(&start)).unwrap();
            let b = crate::support::under_value(&policy, || source.point_at(&end)).unwrap();
            let middle = crate::support::under_value(&policy, || {
                source.point_at(&((&start + &end) * q(1, 2)))
            })
            .unwrap();
            let inside = Point2::new(
                (a.x() + b.x() + Real::from(2) * middle.x()) * q(1, 4),
                (a.y() + b.y() + Real::from(2) * middle.y()) * q(1, 4),
            );
            let chord = crate::support::under(&policy, || {
                Curve2::try_line(b.clone().into(), a.clone().into())
            })
            .unwrap()
            .into_certified();
            let range = decided(
                crate::support::under_classified_result(&policy, || {
                    CurveParameterRange2::try_new(start.into(), end.into())
                })
                .unwrap(),
            );
            let curve = certified(
                crate::support::under(&policy, || {
                    Curve2::try_from_bezier_range(
                        CurveGeometry2::RationalBezier(source.clone()),
                        range,
                    )
                })
                .unwrap(),
            );
            let path = certified(
                crate::support::under(&policy, || CurvePath2::try_new(vec![curve, chord])).unwrap(),
            );
            let region = certified(
                crate::support::under(&policy, || {
                    CurveRegion2::try_from_boundary_paths_with_loop_semantics(
                        &[path],
                        &[CurveRegionLoopRole::Material],
                        &[FillRule::NonZero],
                    )
                })
                .unwrap(),
            );
            let bounds = crate::support::under(&policy, || region.bounds()).unwrap();
            assert_eq!(bounds.certainty, CurveCertainty::Certified);
            let bounds = bounds.value.expect("a nonempty region has bounds");
            for sample in [&a, &b, &middle, &inside] {
                assert_eq!(
                    crate::support::under_classified(&policy, || bounds.contains_point(sample)),
                    Classification::Decided(true)
                );
            }
            for (sample, expected) in [
                (middle, RegionPointLocation::Boundary),
                (inside, RegionPointLocation::Inside),
                (point(1, 1), RegionPointLocation::Outside),
            ] {
                let location = crate::support::under(&policy, || {
                    region.classify_point(&sample.clone().into())
                })
                .unwrap();
                assert_eq!(location.certainty, CurveCertainty::Certified);
                assert_eq!(location.value, expected);
            }
        }
    }
}

/// Choose a miter limit of 1,000 for the symbolic zero-offset fixture.
fn sharp_offset() -> OffsetCornerStyle2 {
    OffsetCornerStyle2::Miter {
        limit: Real::from(1_000),
    }
}

/// Connect the corners of a positive-size axis-aligned rectangle counterclockwise.
fn square_path(min_x: i64, min_y: i64, max_x: i64, max_y: i64) -> CurvePath2 {
    let points = [
        point(min_x, min_y),
        point(max_x, min_y),
        point(max_x, max_y),
        point(min_x, max_y),
    ];
    let curves = (0..points.len())
        .map(|index| {
            Curve2::try_from(
                LineSeg2::try_new(
                    points[index].clone(),
                    points[(index + 1) % points.len()].clone(),
                )
                .unwrap(),
            )
            .unwrap()
        })
        .collect();
    CurvePath2::try_new(curves).unwrap()
}

/// Admit a single material loop with even-odd fill. One caller deliberately
/// supplies qualified connectivity and checks its later normalization.
fn path_region(path: &CurvePath2, policy: &PredicatePolicy) -> CurveRegion2 {
    crate::support::under(policy, || {
        CurveRegion2::try_from_boundary_paths_with_loop_semantics(
            std::slice::from_ref(path),
            &[CurveRegionLoopRole::Material],
            &[FillRule::EvenOdd],
        )
    })
    .unwrap()
    .into_value()
}

/// Apply one regularized operation to two material paths under the supplied
/// policy. Fixtures using this helper require an exact decision.
fn boolean_paths(
    first: &CurvePath2,
    second: &CurvePath2,
    operation: BooleanOp,
    policy: &PredicatePolicy,
) -> CurveRegion2 {
    crate::support::under(policy, || {
        path_region(first, policy).boolean_region(&path_region(second, policy), operation)
    })
    .unwrap()
    .into_certified()
}

/// Fill a positive-size rectangle by even-odd winding, allowing unequal side lengths.
fn square(min_x: i64, min_y: i64, max_x: i64, max_y: i64) -> CurveRegion2 {
    CurveRegion2::try_from_boundary_paths(
        &[square_path(min_x, min_y, max_x, max_y)],
        hypercurve::FillRule::EvenOdd,
    )
    .unwrap()
}

/// Nested squares share material without touching. Adjacent squares share
/// a full edge without sharing regularized material. Check both directions
/// under both policies and replay the common edge on the source charts.
#[test]
fn boundary_intersection_and_filled_intersection_are_independent() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let outer = square(0, 0, 6, 6);
        let inner = square(2, 2, 4, 4);
        let adjacent = square(6, 0, 12, 6);
        for (a, b) in [(&outer, &inner), (&inner, &outer)] {
            let report = support::under(&policy, || a.intersect_boundaries(b))
                .unwrap()
                .into_certified();
            assert!(report.is_complete());
            assert!(report.is_disjoint());
            let common = support::under(&policy, || a.boolean_region(b, BooleanOp::Intersection))
                .unwrap()
                .into_certified();
            assert!(!common.is_empty());
            assert_location(&common, point(3, 3), RegionPointLocation::Inside);
            assert_location(&common, point(2, 3), RegionPointLocation::Boundary);
            assert_location(&common, point(1, 3), RegionPointLocation::Outside);
            let remainder =
                support::under(&policy, || common.boolean_region(&inner, BooleanOp::Xor))
                    .unwrap()
                    .into_certified();
            assert!(remainder.is_empty());
        }
        for (a, b) in [(&outer, &adjacent), (&adjacent, &outer)] {
            let report = support::under(&policy, || a.intersect_boundaries(b))
                .unwrap()
                .into_certified();
            assert!(report.is_complete());
            assert!(!report.is_disjoint());
            assert_eq!(report.overlaps().len(), 1);
            assert_report_replays(&report, &policy);
            // At each endpoint four carrier pairs meet. One pair overlaps
            // along the shared edge and the other three meet only here.
            let mut visits = [0; 2];
            let mut pairs = std::collections::HashSet::new();
            for contact in report.contacts() {
                assert!(pairs.insert((
                    contact.first().carrier_index(),
                    contact.second().carrier_index()
                )));
                let visit = replay_carrier(contact.first(), contact.first_parameter(), &policy);
                if certified(
                    support::under(&policy, || visit.coincides_with(&point(6, 0).into())).unwrap(),
                ) {
                    visits[0] += 1;
                } else {
                    assert_same_point(&visit, &point(6, 6).into(), &policy);
                    visits[1] += 1;
                }
            }
            assert_eq!(visits, [3, 3]);
            assert!(
                support::under(&policy, || a.boolean_region(b, BooleanOp::Intersection))
                    .unwrap()
                    .into_certified()
                    .is_empty()
            );
        }
    }
}

/// Evaluate a published parameter in its report's retained chart and require certification.
fn replay_carrier(
    carrier: &hypercurve::CurveRegionCarrier2,
    parameter: &hypercurve::CurveParameter2,
    policy: &PredicatePolicy,
) -> hypercurve::CurvePoint2 {
    let point = crate::support::under(policy, || carrier.curve().point_at(parameter)).unwrap();
    assert_eq!(point.certainty, CurveCertainty::Certified);
    point.value
}

/// Require a certified decision of point equality across the two representations.
fn assert_same_point(
    first: &hypercurve::CurvePoint2,
    second: &hypercurve::CurvePoint2,
    policy: &PredicatePolicy,
) {
    let same =
        crate::support::under_outcome_classification(policy, || first.coincides_with(second));
    assert_eq!(same.certainty, CurveCertainty::Certified);
    assert_eq!(same.value, Classification::Decided(true));
}

/// Replay both charts of every contact and both endpoint pairs of each
/// overlap. Repeated carrier indices must share storage, including blockers.
/// Geometric agreement is checked separately by point coincidence.
fn assert_report_replays(
    report: &hypercurve::BoundaryIntersectionResult2,
    policy: &PredicatePolicy,
) {
    let mut carriers = std::collections::HashMap::new();
    let mut remember = |carrier: &hypercurve::CurveRegionCarrier2| {
        let pointer = carrier.curve() as *const Curve2;
        if let Some(previous) = carriers.insert(carrier.carrier_index(), pointer) {
            assert_eq!(previous, pointer, "one shared curve per reported carrier");
        }
    };
    for contact in report.contacts() {
        remember(contact.first());
        remember(contact.second());
        let first = replay_carrier(contact.first(), contact.first_parameter(), policy);
        let second = replay_carrier(contact.second(), contact.second_parameter(), policy);
        assert_same_point(&first, &second, policy);
        if let Some(point) = contact.point() {
            assert_same_point(&first, point, policy);
        }
    }
    for overlap in report.overlaps() {
        remember(overlap.first());
        remember(overlap.second());
        for (first, second) in [
            (
                overlap.overlap().first_range().start(),
                overlap.overlap().second_range().start(),
            ),
            (
                overlap.overlap().first_range().end(),
                overlap.overlap().second_range().end(),
            ),
        ] {
            assert_same_point(
                &replay_carrier(overlap.first(), first, policy),
                &replay_carrier(overlap.second(), second, policy),
                policy,
            );
        }
    }
    for blocker in report.blockers() {
        remember(blocker.first());
        remember(blocker.second());
    }
}

/// Swap and reverse rectangular inputs with or without an overlapping side.
/// A cloned chord contact must remain evaluable after dropping both inputs.
#[test]
fn region_intersection_carriers_replay_prepared_charts_and_outlive_inputs() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for reversed in [false, true] {
            for shared_edge in [false, true] {
                let first_path = square_path(0, 0, 4, 4);
                let second_path = square_path(2, if shared_edge { 0 } else { -1 }, 6, 3);
                let second_path = if reversed {
                    let reversed =
                        crate::support::under(&policy, || second_path.reversed()).unwrap();
                    assert_eq!(reversed.certainty, CurveCertainty::Certified);
                    reversed.value
                } else {
                    second_path
                };
                let first = crate::support::under(&policy, || {
                    CurveRegion2::try_from_boundary_paths(
                        &[first_path],
                        hypercurve::FillRule::EvenOdd,
                    )
                })
                .unwrap()
                .into_certified();
                let second = crate::support::under(&policy, || {
                    CurveRegion2::try_from_boundary_paths(
                        &[second_path],
                        hypercurve::FillRule::EvenOdd,
                    )
                })
                .unwrap()
                .into_certified();
                for (first, second) in [(&first, &second), (&second, &first)] {
                    let report =
                        crate::support::under(&policy, || first.intersect_boundaries(second))
                            .unwrap();
                    assert_eq!(report.certainty, CurveCertainty::Certified);
                    assert!(report.value.is_complete());
                    assert!(!report.value.contacts().is_empty());
                    assert_eq!(!report.value.overlaps().is_empty(), shared_edge);
                    assert_report_replays(&report.value, &policy);
                }
                let contact =
                    crate::support::under(&policy, || first.intersect_boundaries(&second))
                        .unwrap()
                        .into_certified()
                        .contacts()[0]
                        .clone();
                assert_eq!(
                    contact.first().curve().family(),
                    hypercurve::CurveFamily2::Line
                );
                assert!(contact.first_parameter().is_algebraic_chord());
                drop(first);
                drop(second);
                assert_same_point(
                    &replay_carrier(contact.first(), contact.first_parameter(), &policy),
                    &replay_carrier(contact.second(), contact.second_parameter(), &policy),
                    &policy,
                );
                let repeated = crate::support::under(&policy, || {
                    contact
                        .first()
                        .curve()
                        .intersect_curve(contact.second().curve())
                })
                .unwrap();
                assert_eq!(repeated.certainty, CurveCertainty::Certified);
                assert!(repeated.value.is_complete());
                assert!(
                    !repeated.value.contacts().is_empty() || !repeated.value.overlaps().is_empty()
                );
            }
        }
    }
}

/// Intersect a probe with a union and with canceled material. Internal seams
/// and a matching material and hole must contribute no boundary evidence.
#[test]
fn region_intersection_removes_authored_internal_and_canceled_boundaries() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let paths = [square_path(0, 0, 4, 4), square_path(2, 0, 6, 4)];
        let region = crate::support::under(&policy, || {
            CurveRegion2::try_from_boundary_paths_with_loop_semantics(
                &paths,
                &[CurveRegionLoopRole::Material; 2],
                &[FillRule::NonZero; 2],
            )
        })
        .unwrap()
        .into_certified();
        let probe = square(1, 1, 5, 3);
        // The probe crosses both authored interior seams, but lies wholly
        // inside the represented union. Neither seam belongs to its boundary.
        for (first, second) in [(&region, &probe), (&probe, &region)] {
            let report =
                crate::support::under(&policy, || first.intersect_boundaries(second)).unwrap();
            assert_eq!(report.certainty, CurveCertainty::Certified);
            assert!(report.value.is_complete());
            assert!(report.value.contacts().is_empty());
            assert!(report.value.overlaps().is_empty());
        }
        let canceled = crate::support::under(&policy, || {
            CurveRegion2::try_from_boundary_paths_with_loop_semantics(
                &[paths[0].clone(), paths[0].clone()],
                &[CurveRegionLoopRole::Material, CurveRegionLoopRole::Hole],
                &[FillRule::NonZero; 2],
            )
        })
        .unwrap()
        .into_certified();
        for (first, second) in [(&canceled, &probe), (&probe, &canceled)] {
            let report =
                crate::support::under(&policy, || first.intersect_boundaries(second)).unwrap();
            assert_eq!(report.certainty, CurveCertainty::Certified);
            assert!(report.value.is_complete());
            assert!(report.value.contacts().is_empty());
            assert!(report.value.overlaps().is_empty());
        }
    }
}

/// Intersect the unique radius-1/4 trim-only fillet with the same parabolic
/// cap on three parameter domains. Reuse the resulting region in another
/// intersection and replay all reported contact and overlap parameters.
#[test]
fn selected_fillet_region_intersection_closes_through_exterior_cap_booleans() {
    use hypercurve::{CurveCornerMode2, CurveGeometry2};
    let ratio = |n: i32, d: i32| (Real::from(n) / Real::from(d)).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let path = CurvePath2::try_new(vec![
            LineSeg2::try_new(point(-4, 0), point(0, 0))
                .unwrap()
                .try_into()
                .unwrap(),
            QuadraticBezier2::new(point(0, 0), point(0, 1), point(1, 2))
                .try_into()
                .unwrap(),
            LineSeg2::try_new(point(1, 2), point(-4, 0))
                .unwrap()
                .try_into()
                .unwrap(),
        ])
        .unwrap();
        let fillet = crate::support::under(&policy, || {
            path.fillet_vertex(
                1,
                &hypercurve::CurveFillet2::new(ratio(1, 4)),
                CurveCornerMode2::TrimOnly,
            )
        })
        .unwrap();
        assert_eq!(fillet.certainty, CurveCertainty::Certified);
        let path = {
            let solutions = fillet.value;
            let mut candidates = solutions.into_solutions();
            assert_eq!(candidates.len(), 1, "expected one isolated fillet");
            candidates.pop().unwrap()
        };
        for shift in [0, 1, -2] {
            // Q(t) = (-(t-shift)^2, t-shift), retained on [shift, shift+1].
            // Its native unit image differs on both exterior charts.
            let shift = Real::from(shift);
            let source = QuadraticBezier2::new(
                Point2::new(-(&shift * &shift), -&shift),
                Point2::new(-(&shift * &shift) + &shift, ratio(1, 2) - &shift),
                Point2::new(
                    -((Real::one() - &shift) * (Real::one() - &shift)),
                    Real::one() - &shift,
                ),
            );
            let range = decided(
                crate::support::under_classified_result(&policy, || {
                    CurveParameterRange2::try_new(
                        shift.clone().into(),
                        (&shift + Real::one()).into(),
                    )
                })
                .unwrap(),
            );
            let curve = certified(
                crate::support::under(&policy, || {
                    Curve2::try_from_bezier_range(CurveGeometry2::QuadraticBezier(source), range)
                })
                .unwrap(),
            );
            let chord = crate::support::under(&policy, || {
                Curve2::try_line(point(-1, 1).into(), point(0, 0).into())
            })
            .unwrap()
            .into_certified();
            let cap_path = certified(
                crate::support::under(&policy, || CurvePath2::try_new(vec![curve, chord])).unwrap(),
            );
            let cap = certified(
                crate::support::under(&policy, || {
                    CurveRegion2::try_from_boundary_paths_with_loop_semantics(
                        &[cap_path],
                        &[CurveRegionLoopRole::Material],
                        &[FillRule::NonZero],
                    )
                })
                .unwrap(),
            );
            let region = crate::support::under(&policy, || {
                CurveRegion2::try_from_boundary_paths(
                    std::slice::from_ref(&path),
                    hypercurve::FillRule::EvenOdd,
                )
            })
            .unwrap()
            .into_certified();
            // Let intersection and Boolean preparation handle both admitted regions.
            for (first, second) in [(&region, &cap), (&cap, &region)] {
                let report =
                    crate::support::under(&policy, || first.intersect_boundaries(second)).unwrap();
                assert_eq!(report.certainty, CurveCertainty::Certified);
                assert!(report.value.is_complete(), "{:?}", report.value.blockers());
                assert!(!report.value.contacts().is_empty());
                assert_report_replays(&report.value, &policy);
                let result = crate::support::under(&policy, || {
                    first.boolean_region(second, BooleanOp::Intersection)
                })
                .unwrap();
                assert_eq!(result.certainty, CurveCertainty::Certified);
                assert!(!result.value.is_empty());
                let reentry =
                    crate::support::under(&policy, || result.value.intersect_boundaries(first))
                        .unwrap();
                assert_eq!(reentry.certainty, CurveCertainty::Certified);
                assert!(
                    reentry.value.is_complete(),
                    "{:?}",
                    reentry.value.blockers()
                );
                assert_report_replays(&reentry.value, &policy);
            }
        }
    }
}

/// Admit a radius-two disk centered on the x axis under strict policy.
fn circle(center_x: Real) -> CurveRegion2 {
    circle_with_policy(center_x, &PredicatePolicy::STRICT)
}

/// Construct a native disk from two semicircles with positive integer radius.
fn integer_circle(center_x: i64, radius: i64) -> CurveRegion2 {
    let contour = Contour2::from_bulge_vertices(&[
        BulgeVertex2::new(point(center_x - radius, 0), Real::one()),
        BulgeVertex2::new(point(center_x + radius, 0), Real::one()),
    ])
    .unwrap();
    CurveRegion2::try_from_native_material_contours(vec![contour]).unwrap()
}

/// Use two unit bulges for a radius-two disk at a possibly symbolic abscissa.
/// The calling fixture checks the policy consumed by subsequent Booleans.
fn circle_with_policy(center_x: Real, policy: &PredicatePolicy) -> CurveRegion2 {
    let contour = Contour2::from_bulge_vertices(&[
        BulgeVertex2::new(
            Point2::new(&center_x - Real::from(2_i8), Real::zero()),
            Real::one(),
        ),
        BulgeVertex2::new(
            Point2::new(center_x + Real::from(2_i8), Real::zero()),
            Real::one(),
        ),
    ])
    .unwrap();
    crate::support::under(policy, || {
        CurveRegion2::try_from_native_material_contours(vec![contour])
    })
    .unwrap()
    .into_value()
}

/// Center the horizontal capsule on the x axis.
fn capsule(center_x: i64) -> CurveRegion2 {
    capsule_at(center_x, 0)
}

/// Sweep a radius-two disk along a horizontal segment of length six.
/// The two straight sides and two semicircles form a native contour.
fn capsule_at(center_x: i64, center_y: i64) -> CurveRegion2 {
    let contour = Contour2::from_bulge_vertices(&[
        BulgeVertex2::new(point(center_x - 3, center_y - 2), Real::zero()),
        BulgeVertex2::new(point(center_x + 3, center_y - 2), Real::one()),
        BulgeVertex2::new(point(center_x + 3, center_y + 2), Real::zero()),
        BulgeVertex2::new(point(center_x - 3, center_y + 2), Real::one()),
    ])
    .unwrap();
    CurveRegion2::try_from_native_material_contours(vec![contour]).unwrap()
}

/// Build a unit-height rectangle from the origin with an exact positive symbolic width.
fn symbolic_rectangle(width: Real) -> CurveRegion2 {
    let points = [
        Point2::new(Real::zero(), Real::zero()),
        Point2::new(width.clone(), Real::zero()),
        Point2::new(width, Real::one()),
        Point2::new(Real::zero(), Real::one()),
    ];
    let curves = (0..points.len())
        .map(|index| {
            Curve2::try_from(
                LineSeg2::try_new(
                    points[index].clone(),
                    points[(index + 1) % points.len()].clone(),
                )
                .unwrap(),
            )
            .unwrap()
        })
        .collect();
    CurveRegion2::try_from_boundary_paths(
        &[CurvePath2::try_new(curves).unwrap()],
        hypercurve::FillRule::EvenOdd,
    )
    .unwrap()
}

/// Close the quadratic through (−2, 4) and (2, 4) with its chord. The
/// symbolic middle control sets the depth of the cap below y = 4.
fn symbolic_quadratic_cap(control_y: Real, policy: &PredicatePolicy) -> CurveRegion2 {
    let path = CurvePath2::try_new(vec![
        Curve2::try_from(QuadraticBezier2::new(
            point(-2, 4),
            Point2::new(Real::zero(), control_y),
            point(2, 4),
        ))
        .unwrap(),
        Curve2::try_from(LineSeg2::try_new(point(2, 4), point(-2, 4)).unwrap()).unwrap(),
    ])
    .unwrap();
    crate::support::under(policy, || {
        CurveRegion2::try_from_boundary_paths_with_loop_semantics(
            &[path],
            &[CurveRegionLoopRole::Material],
            &[FillRule::NonZero],
        )
    })
    .unwrap()
    .into_value()
}

/// Embed a symbolic first interior height in a unit-weight rational cubic.
/// When the height is zero, its image is the bottom of the four-unit square.
fn symbolic_general_line_region(control_y: Real, policy: &PredicatePolicy) -> CurveRegion2 {
    let bottom = RationalBezier2::try_new(
        vec![
            point(0, 0),
            Point2::new(r!(4 / 3), control_y),
            Point2::new(r!(8 / 3), Real::zero()),
            point(4, 0),
        ],
        vec![Real::one(); 4],
    )
    .unwrap();
    let path = CurvePath2::try_new(vec![
        Curve2::try_from(bottom).unwrap(),
        Curve2::try_from(LineSeg2::try_new(point(4, 0), point(4, 4)).unwrap()).unwrap(),
        Curve2::try_from(LineSeg2::try_new(point(4, 4), point(0, 4)).unwrap()).unwrap(),
        Curve2::try_from(LineSeg2::try_new(point(0, 4), point(0, 0)).unwrap()).unwrap(),
    ])
    .unwrap();
    crate::support::under(policy, || {
        CurveRegion2::try_from_boundary_paths_with_loop_semantics(
            &[path],
            &[CurveRegionLoopRole::Material],
            &[FillRule::NonZero],
        )
    })
    .unwrap()
    .into_value()
}

/// Split two radius-two semicircles into rational spans and elevate each to
/// degree three before admission, preserving the symbolic center.
fn symbolic_elevated_circle(center_x: Real, policy: &PredicatePolicy) -> CurveRegion2 {
    let left = Point2::new(&center_x - Real::from(2_i8), Real::zero());
    let right = Point2::new(center_x + Real::from(2_i8), Real::zero());
    let arcs = [
        CircularArc2::from_bulge(left.clone(), right.clone(), Real::one()).unwrap(),
        CircularArc2::from_bulge(right, left, Real::one()).unwrap(),
    ];
    let mut curves = Vec::with_capacity(4);
    for arc in &arcs {
        let decomposition = crate::support::under(policy, || arc.rational_bezier_decomposition())
            .unwrap()
            .into_value();
        for span in decomposition.spans() {
            let general = RationalBezier2::try_from(span.curve())
                .unwrap()
                .elevated_to_degree(3)
                .unwrap();
            curves.push(Curve2::try_from(general).unwrap());
        }
    }
    crate::support::under(policy, || {
        CurveRegion2::try_from_boundary_paths_with_loop_semantics(
            &[
                crate::support::under(policy, || CurvePath2::try_new(curves))
                    .unwrap()
                    .into_value(),
            ],
            &[CurveRegionLoopRole::Material],
            &[FillRule::NonZero],
        )
    })
    .unwrap()
    .into_value()
}

/// Require certified strict membership at an exact probe, including on the boundary.
fn assert_location(region: &CurveRegion2, point: Point2, expected: RegionPointLocation) {
    assert_eq!(
        crate::support::under(&PredicatePolicy::STRICT, || region
            .classify_point(&point.clone().into()))
        .unwrap()
        .into_certified(),
        expected
    );
}

/// Require strict rejection on both sides of an authorized readback.
/// The approximate query must report both the expected location and its
/// inherited terminal decision.
fn assert_qualified_location(region: &CurveRegion2, point: Point2, expected: RegionPointLocation) {
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let outcome =
            crate::support::under(&policy, || region.classify_point(&point.clone().into()));
        if policy == PredicatePolicy::STRICT {
            assert!(
                matches!(outcome, Err(ExactCurveError::Blocked(reason)) if reason.reason() == hypercurve::UncertaintyReason::Predicate)
            );
        } else {
            let outcome = outcome
                .expect("authorized readback must retain the geometry and its qualification");
            assert_eq!(outcome.certainty, CurveCertainty::Approximate512Consumed);
            assert_eq!(outcome.into_value(), expected);
        }
    }
}

/// Count lines and arcs across material and hole contours. A missing native
/// view or an uncertified publication fails these line and circle fixtures.
fn native_segment_counts(region: &CurveRegion2, policy: &PredicatePolicy) -> (usize, usize) {
    let native = crate::support::under(policy, || region.native_contours_fast_path())
        .expect("native publication must not fail")
        .into_certified();
    let Some(native) = native else {
        panic!("certified line/circular Boolean output must publish native contours");
    };
    native
        .material_contours()
        .iter()
        .chain(native.hole_contours())
        .flat_map(Contour2::segments)
        .fold((0, 0), |(lines, arcs), segment| match segment {
            Segment2::Line(_) => (lines + 1, arcs),
            Segment2::Arc(_) => (lines, arcs + 1),
        })
}

/// Exercise empty and identical operands. Check all four set identities
/// and require the shortcuts to avoid new candidate pairs and fragments.
#[test]
fn boolean_batch_short_circuits_empty_and_identical_operands() {
    let empty = CurveRegion2::empty();
    let policy = PredicatePolicy::STRICT;
    let region = crate::support::under(&policy, || square(0, 0, 4, 4).regularized_region())
        .unwrap()
        .into_certified();

    let empty_first = crate::support::under(&policy, || empty.boolean_regions(&region))
        .unwrap()
        .into_certified();
    assert_eq!(empty_first.union(), &region);
    assert!(empty_first.intersection().is_empty());
    assert!(empty_first.difference().is_empty());
    assert_eq!(empty_first.xor(), &region);
    assert_eq!(empty_first.candidate_carrier_pair_count(), 0);
    assert_eq!(empty_first.topology_fragment_count(), 0);

    let empty_second = crate::support::under(&policy, || region.boolean_regions(&empty))
        .unwrap()
        .into_certified();
    assert_eq!(empty_second.union(), &region);
    assert!(empty_second.intersection().is_empty());
    assert_eq!(empty_second.difference(), &region);
    assert_eq!(empty_second.xor(), &region);
    assert_eq!(empty_second.candidate_carrier_pair_count(), 0);
    assert_eq!(empty_second.topology_fragment_count(), 0);

    let identical = crate::support::under(&policy, || region.boolean_regions(&region))
        .unwrap()
        .into_certified();
    assert_eq!(identical.union(), &region);
    assert_eq!(identical.intersection(), &region);
    assert!(identical.difference().is_empty());
    assert!(identical.xor().is_empty());
    assert_eq!(identical.candidate_carrier_pair_count(), 0);
    assert_eq!(identical.topology_fragment_count(), 0);
    for batch in [&empty_first, &empty_second, &identical] {
        assert_eq!(batch.topology_point_classification_count(), 0);
    }
}

/// For overlapping rectangles, replay cross-operand evidence, check sharing
/// of split and classification work, and locate material in all four results.
#[test]
fn affine_line_batch_reuses_the_authoritative_arrangement_topology() {
    let first = square(0, 0, 4, 4);
    let second = square(2, 0, 6, 4);
    let policy = PredicatePolicy::STRICT;
    let contacts = crate::support::under(&policy, || first.intersect_boundaries(&second)).unwrap();
    assert_eq!(contacts.certainty, CurveCertainty::Certified);
    let contacts = contacts.value;
    assert!(contacts.is_complete());
    assert!(!contacts.is_disjoint());
    assert!(!contacts.contacts().is_empty());
    assert!(!contacts.overlaps().is_empty());
    assert!(contacts.blockers().is_empty());
    assert_report_replays(&contacts, &policy);
    assert!(contacts.contacts().iter().all(|contact| {
        contact.first().operand() == hypercurve::CurveRegionBooleanOperand2::First
            && contact.second().operand() == hypercurve::CurveRegionBooleanOperand2::Second
            && contact.first().loop_index() == 0
            && contact.second().loop_index() == 0
    }));

    let results = crate::support::under(&policy, || first.boolean_regions(&second)).unwrap();
    assert_eq!(results.certainty, CurveCertainty::Certified);
    let results = results.value;
    assert_eq!(results.authored_carrier_pair_count(), 16);
    assert!(results.candidate_carrier_pair_count() < results.authored_carrier_pair_count());
    assert_eq!(
        contacts.authored_carrier_pair_count(),
        results.authored_carrier_pair_count()
    );
    assert!(results.candidate_carrier_pair_count() > 0);
    assert!(results.topology_fragment_count() > 0);
    assert!(
        results.topology_point_classification_count() < results.topology_fragment_count(),
        "all four operations must share propagated fragment classifications"
    );
    let union = results.union();
    assert_eq!(union.boundary_loops()[0].len(), 4);
    assert_location(union, point(1, 2), RegionPointLocation::Inside);
    assert_location(union, point(3, 2), RegionPointLocation::Inside);
    assert_location(union, point(5, 2), RegionPointLocation::Inside);

    let intersection = results.intersection();
    assert_eq!(intersection.boundary_loops()[0].len(), 4);
    assert_location(intersection, point(1, 2), RegionPointLocation::Outside);
    assert_location(intersection, point(3, 2), RegionPointLocation::Inside);

    let difference = results.difference();
    assert_eq!(difference.boundary_loops()[0].len(), 4);
    assert_location(difference, point(1, 2), RegionPointLocation::Inside);
    assert_location(difference, point(3, 2), RegionPointLocation::Outside);

    let xor = results.xor();
    assert_eq!(
        xor.boundary_loops()
            .iter()
            .map(|loop_| loop_.len())
            .sum::<usize>(),
        8
    );
    assert_location(xor, point(1, 2), RegionPointLocation::Inside);
    assert_location(xor, point(3, 2), RegionPointLocation::Outside);
    assert_location(xor, point(5, 2), RegionPointLocation::Inside);
}

/// Accumulate three overlapping rectangular CurveRegion2 operands. The
/// union must span x = 0 through 8 without retaining internal seams.
#[test]
fn curved_region_boolean_output_can_feed_another_boolean() {
    let first = square(0, 0, 4, 4);
    let second = square(2, 0, 6, 4);
    let third = square(4, 0, 8, 4);
    let policy = PredicatePolicy::STRICT;

    let first_union =
        crate::support::under(&policy, || first.boolean_region(&second, BooleanOp::Union))
            .unwrap()
            .into_certified();
    let chained = crate::support::under(&policy, || {
        first_union.boolean_region(&third, BooleanOp::Union)
    })
    .unwrap()
    .into_certified();

    assert_eq!(chained.boundary_loops().len(), 1);
    assert_eq!(chained.boundary_loops()[0].len(), 4);
    for x in 1..8 {
        assert_location(&chained, point(x, 2), RegionPointLocation::Inside);
    }
    for x in [0, 8] {
        assert_location(&chained, point(x, 2), RegionPointLocation::Boundary);
    }
    assert_location(&chained, point(9, 2), RegionPointLocation::Outside);
}

/// Intersect a square frame with an inset that contains the hole. Check
/// both boundary loops and distinguish the ring, void and exterior.
#[test]
fn affine_line_batch_preserves_material_and_hole_roles() {
    let policy = PredicatePolicy::STRICT;
    let frame = crate::support::under(&policy, || {
        square(0, 0, 10, 10).boolean_region(&square(3, 3, 7, 7), BooleanOp::Difference)
    })
    .unwrap()
    .into_certified();
    let inset = square(1, 1, 9, 9);
    let results = crate::support::under(&policy, || frame.boolean_regions(&inset))
        .unwrap()
        .into_certified();
    let intersection = results.intersection();

    assert_eq!(intersection.boundary_loops().len(), 2);
    assert_location(intersection, point(2, 2), RegionPointLocation::Inside);
    assert_location(intersection, point(5, 5), RegionPointLocation::Outside);
    assert_location(intersection, point(0, 0), RegionPointLocation::Outside);
}

/// Point and edge contact both yield empty regularized intersection.
/// Only the shared edge coalesces the two material loops in union and XOR.
#[test]
fn regularized_affine_contacts_discard_lower_dimensional_intersections() {
    let point_touching = (square(0, 0, 2, 2), square(2, 2, 4, 4));
    let edge_touching = (square(0, 0, 2, 2), square(2, 0, 4, 2));

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (label, (first, second), second_interior, expected_union_loops) in [
            ("point", &point_touching, point(3, 3), 2_usize),
            ("edge", &edge_touching, point(3, 1), 1_usize),
        ] {
            let evidence =
                crate::support::under(&policy, || first.intersect_boundaries(second)).unwrap();
            assert_eq!(evidence.certainty, CurveCertainty::Certified, "{label}");
            assert!(evidence.value.is_complete(), "{label}");
            assert!(!evidence.value.contacts().is_empty(), "{label}");
            if label == "point" {
                assert!(evidence.value.overlaps().is_empty(), "{label}");
            } else {
                assert!(!evidence.value.overlaps().is_empty(), "{label}");
            }

            let results = crate::support::under(&policy, || first.boolean_regions(second)).unwrap();
            assert_eq!(results.certainty, CurveCertainty::Certified, "{label}");
            let results = results.into_certified();
            assert!(results.intersection().is_empty(), "{label}");
            assert_eq!(
                results.union().boundary_loops().len(),
                expected_union_loops,
                "{label} union"
            );
            assert_eq!(
                results.difference().boundary_loops().len(),
                1,
                "{label} difference"
            );
            assert_location(
                results.difference(),
                point(1, 1),
                RegionPointLocation::Inside,
            );
            assert_location(
                results.difference(),
                second_interior.clone(),
                RegionPointLocation::Outside,
            );
            assert_eq!(
                results.xor().boundary_loops().len(),
                expected_union_loops,
                "{label} xor"
            );
            for (operation, result) in [("union", results.union()), ("xor", results.xor())] {
                for sample in [point(1, 1), second_interior.clone()] {
                    assert_eq!(
                        crate::support::under(&policy, || result
                            .classify_point(&sample.clone().into()))
                        .unwrap()
                        .into_certified(),
                        RegionPointLocation::Inside,
                        "{label} {operation} result at {sample:?}"
                    );
                }
            }
        }
    }
}

/// Compare external disk tangency with a smaller disk tangent from inside.
/// The internal case keeps the small disk in the intersection and leaves
/// a touching hole in the difference.
#[test]
fn regularized_conic_tangencies_preserve_regions_but_not_point_intersections() {
    let external = (integer_circle(0, 2), integer_circle(4, 2));
    let internal = (integer_circle(0, 3), integer_circle(2, 1));

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let external_evidence =
            crate::support::under(&policy, || external.0.intersect_boundaries(&external.1))
                .unwrap();
        assert_eq!(external_evidence.certainty, CurveCertainty::Certified);
        assert!(external_evidence.value.is_complete());
        assert!(!external_evidence.value.contacts().is_empty());
        assert!(external_evidence.value.overlaps().is_empty());
        let external_results =
            crate::support::under(&policy, || external.0.boolean_regions(&external.1)).unwrap();
        assert_eq!(external_results.certainty, CurveCertainty::Certified);
        let external_results = external_results.into_certified();
        assert!(external_results.intersection().is_empty());
        assert_eq!(external_results.union().boundary_loops().len(), 2);
        assert_eq!(external_results.difference().boundary_loops().len(), 1);
        assert_eq!(external_results.xor().boundary_loops().len(), 2);
        for result in [external_results.union(), external_results.xor()] {
            assert_location(result, point(0, 0), RegionPointLocation::Inside);
            assert_location(result, point(4, 0), RegionPointLocation::Inside);
        }

        let internal_evidence =
            crate::support::under(&policy, || internal.0.intersect_boundaries(&internal.1))
                .unwrap();
        assert_eq!(internal_evidence.certainty, CurveCertainty::Certified);
        assert!(internal_evidence.value.is_complete());
        assert!(!internal_evidence.value.contacts().is_empty());
        assert!(internal_evidence.value.overlaps().is_empty());
        let internal_results =
            crate::support::under(&policy, || internal.0.boolean_regions(&internal.1)).unwrap();
        assert_eq!(internal_results.certainty, CurveCertainty::Certified);
        let internal_results = internal_results.into_certified();
        assert_eq!(internal_results.union().boundary_loops().len(), 1);
        assert_eq!(internal_results.intersection().boundary_loops().len(), 1);
        assert_eq!(internal_results.difference().boundary_loops().len(), 2);
        assert_eq!(internal_results.xor().boundary_loops().len(), 2);
        assert_location(
            internal_results.union(),
            point(0, 0),
            RegionPointLocation::Inside,
        );
        assert_location(
            internal_results.intersection(),
            point(2, 0),
            RegionPointLocation::Inside,
        );
        for result in [internal_results.difference(), internal_results.xor()] {
            assert_location(result, point(-2, 0), RegionPointLocation::Inside);
            assert_location(result, point(2, 0), RegionPointLocation::Outside);
        }
    }
}

/// A partial shared edge can join adjacent material or bound an inset.
/// Check the seam and notch membership under both policies.
#[test]
fn regularized_partial_shared_edges_resolve_exact_side_ownership() {
    let attached = (square(0, 0, 4, 4), square(4, 1, 6, 3));
    let boundary_contained = (square(0, 0, 4, 4), square(1, 0, 3, 2));

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let attached_results =
            crate::support::under(&policy, || attached.0.boolean_regions(&attached.1)).unwrap();
        assert_eq!(attached_results.certainty, CurveCertainty::Certified);
        let attached_results = attached_results.into_certified();
        assert!(attached_results.intersection().is_empty());
        assert_eq!(attached_results.union().boundary_loops().len(), 1);
        assert_eq!(attached_results.difference().boundary_loops().len(), 1);
        assert_eq!(attached_results.xor().boundary_loops().len(), 1);
        for result in [attached_results.union(), attached_results.xor()] {
            assert_location(result, point(2, 2), RegionPointLocation::Inside);
            assert_location(result, point(5, 2), RegionPointLocation::Inside);
            assert_location(result, point(4, 2), RegionPointLocation::Inside);
        }

        let contained_results = crate::support::under(&policy, || {
            boundary_contained.0.boolean_regions(&boundary_contained.1)
        })
        .unwrap();
        assert_eq!(contained_results.certainty, CurveCertainty::Certified);
        let contained_results = contained_results.into_certified();
        assert_eq!(contained_results.union().boundary_loops().len(), 1);
        assert_eq!(contained_results.intersection().boundary_loops().len(), 1);
        assert_eq!(contained_results.difference().boundary_loops().len(), 1);
        assert_eq!(contained_results.xor().boundary_loops().len(), 1);
        assert_location(
            contained_results.union(),
            point(2, 1),
            RegionPointLocation::Inside,
        );
        assert_location(
            contained_results.intersection(),
            point(2, 1),
            RegionPointLocation::Inside,
        );
        for result in [contained_results.difference(), contained_results.xor()] {
            assert_location(result, point(2, 1), RegionPointLocation::Outside);
            assert_location(result, point(2, 3), RegionPointLocation::Inside);
        }
    }
}

/// Classify a half-grid point against a radius-two disk swept along the
/// horizontal segment centered at `center` and extending `half_length`
/// each way. All arguments are doubled coordinates within ±15. A point
/// centerline gives the ordinary disk. Squared distances fit in i16.
fn capsule_location(x: i8, y: i8, center: i8, half_length: i8) -> RegionPointLocation {
    let dx = ((i16::from(x) - i16::from(center)).abs() - i16::from(half_length)).max(0);
    match (dx * dx + i16::from(y).pow(2)).cmp(&16) {
        std::cmp::Ordering::Less => RegionPointLocation::Inside,
        std::cmp::Ordering::Equal => RegionPointLocation::Boundary,
        std::cmp::Ordering::Greater => RegionPointLocation::Outside,
    }
}

/// Check a pair of radius-two disks one unit apart. Require topology reuse
/// and compare batch and separate results with the disk equations on a half grid.
#[test]
fn circular_conic_batch_reuses_one_authoritative_topology() {
    let first = circle(Real::zero());
    let second = circle(Real::one());
    let policy = PredicatePolicy::STRICT;
    let batch = crate::support::under(&policy, || first.boolean_regions(&second)).unwrap();
    assert_eq!(batch.certainty, CurveCertainty::Certified);
    let batch = batch.into_certified();
    assert_eq!(batch.authored_carrier_pair_count(), 16);
    assert!(batch.candidate_carrier_pair_count() > 0);
    assert!(batch.candidate_carrier_pair_count() < batch.authored_carrier_pair_count());
    assert!(batch.topology_fragment_count() > 0);
    assert!(batch.topology_point_classification_count() < batch.topology_fragment_count());

    let operations = [
        BooleanOp::Union,
        BooleanOp::Intersection,
        BooleanOp::Difference,
        BooleanOp::Xor,
    ];
    let shared = [
        batch.union(),
        batch.intersection(),
        batch.difference(),
        batch.xor(),
    ];
    let independent = operations.map(|operation| {
        crate::support::under(&policy, || first.boolean_region(&second, operation))
            .unwrap()
            .into_certified()
    });
    for (index, (shared, independent)) in shared.into_iter().zip(&independent).enumerate() {
        for x_numerator in -5_i8..=7 {
            for y_numerator in -5_i8..=5 {
                let sample = Point2::new(
                    (Real::from(x_numerator) / Real::from(2_i8)).unwrap(),
                    (Real::from(y_numerator) / Real::from(2_i8)).unwrap(),
                );
                let expected = expected_locations(
                    capsule_location(x_numerator, y_numerator, 0, 0),
                    capsule_location(x_numerator, y_numerator, 2, 0),
                )
                .expect("disk intersections at y = ±√15/2 miss the half grid");
                let actual = crate::support::under(&policy, || {
                    shared.classify_point(&sample.clone().into())
                })
                .unwrap()
                .into_certified();
                assert_eq!(
                    actual, expected[index],
                    "circle operation {index} at {sample:?}"
                );
                assert_eq!(
                    actual,
                    crate::support::under(&policy, || independent
                        .classify_point(&sample.clone().into()))
                    .unwrap()
                    .into_certified(),
                    "shared and separate circle results differ at ({x_numerator}/2, {y_numerator}/2)",
                );
            }
        }
    }
}

/// Check horizontally displaced capsules. Compare batch and separate results
/// with squared distance to each center segment, including the shared seams.
#[test]
fn mixed_line_circular_conic_batch_reuses_one_authoritative_topology() {
    let first = capsule(0);
    let second = capsule(2);
    let policy = PredicatePolicy::STRICT;
    let batch = crate::support::under(&policy, || first.boolean_regions(&second)).unwrap();
    assert_eq!(batch.certainty, CurveCertainty::Certified);
    let batch = batch.into_certified();
    assert!(batch.authored_carrier_pair_count() > 16);
    assert!(batch.candidate_carrier_pair_count() > 0);
    assert!(batch.candidate_carrier_pair_count() < batch.authored_carrier_pair_count());
    assert!(batch.topology_fragment_count() > 0);
    assert!(batch.topology_point_classification_count() < batch.topology_fragment_count());

    let independent = [
        BooleanOp::Union,
        BooleanOp::Intersection,
        BooleanOp::Difference,
        BooleanOp::Xor,
    ]
    .map(|operation| {
        crate::support::under(&policy, || first.boolean_region(&second, operation))
            .unwrap()
            .into_certified()
    });
    for (index, (shared, independent)) in [
        batch.union(),
        batch.intersection(),
        batch.difference(),
        batch.xor(),
    ]
    .into_iter()
    .zip(&independent)
    .enumerate()
    {
        for x_numerator in -11_i8..=15 {
            for y_numerator in -7_i8..=7 {
                let sample = Point2::new(
                    (Real::from(x_numerator) / Real::from(2_i8)).unwrap(),
                    (Real::from(y_numerator) / Real::from(2_i8)).unwrap(),
                );
                let expected = expected_locations(
                    capsule_location(x_numerator, y_numerator, 0, 6),
                    capsule_location(x_numerator, y_numerator, 4, 6),
                )
                .unwrap_or_else(|| {
                    use RegionPointLocation::{Boundary, Outside};
                    // At y = ±2 the two horizontal sides coincide for −1 ≤ x ≤ 3.
                    // The left crescent ends at −1 and the right starts at 3.
                    assert_eq!(y_numerator.abs(), 4);
                    assert!((-2..=6).contains(&x_numerator));
                    let left = if x_numerator == -2 { Boundary } else { Outside };
                    let xor = if x_numerator == 6 { Boundary } else { left };
                    [Boundary, Boundary, left, xor]
                });
                let actual = crate::support::under(&policy, || {
                    shared.classify_point(&sample.clone().into())
                })
                .unwrap()
                .into_certified();
                assert_eq!(
                    actual, expected[index],
                    "capsule operation {index} at {sample:?}"
                );
                assert_eq!(
                    actual,
                    crate::support::under(&policy, || independent
                        .classify_point(&sample.clone().into()))
                    .unwrap()
                    .into_certified(),
                    "shared and separate capsule results differ at ({x_numerator}/2, {y_numerator}/2)",
                );
            }
        }
    }
}

/// Require arc-only native boundaries for overlapping disks and both lines
/// and arcs for overlapping capsules under either predicate policy.
#[test]
fn circular_boolean_outputs_publish_native_boundaries_under_both_policies() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let first = circle_with_policy(Real::zero(), &policy);
        let second = circle_with_policy(Real::one(), &policy);
        let batch = crate::support::under(&policy, || first.boolean_regions(&second))
            .expect("overlapping circles must complete under either policy")
            .into_certified();
        for region in [
            batch.union(),
            batch.intersection(),
            batch.difference(),
            batch.xor(),
        ] {
            let (lines, arcs) = native_segment_counts(region, &policy);
            assert_eq!(lines, 0);
            assert!(arcs > 0);
        }

        let first = capsule(0);
        let second = capsule(2);
        let batch = crate::support::under(&policy, || first.boolean_regions(&second))
            .expect("overlapping capsules must complete under either policy")
            .into_certified();
        for region in [
            batch.union(),
            batch.intersection(),
            batch.difference(),
            batch.xor(),
        ] {
            let (lines, arcs) = native_segment_counts(region, &policy);
            assert!(lines > 0);
            assert!(arcs > 0);
        }
    }
}

/// The parabolic cap survives self-union but has no exact native line and arc view.
#[test]
fn noncircular_conic_boolean_output_is_not_mislabeled_as_native_arc() {
    let region = symbolic_quadratic_cap(Real::from(-4_i8), &PredicatePolicy::STRICT);
    let union = region
        .boolean_region(&region, BooleanOp::Union)
        .expect("identical exact conic regions have an exact union");
    assert!(
        union
            .native_contours_fast_path()
            .expect("native classification is evidence, not an API failure")
            .is_none()
    );
}

/// Combine a native circle with an elevated rational circle. Every Boolean
/// result must still admit an arc-only native boundary.
#[test]
fn elevated_circular_boolean_outputs_publish_native_boundaries() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let first = circle_with_policy(Real::zero(), &policy);
        let second = symbolic_elevated_circle(Real::one(), &policy);
        let batch = crate::support::under(&policy, || first.boolean_regions(&second))
            .expect("a native and degree-elevated circle must share exact circle topology")
            .into_certified();
        for region in [
            batch.union(),
            batch.intersection(),
            batch.difference(),
            batch.xor(),
        ] {
            let (lines, arcs) = native_segment_counts(region, &policy);
            assert_eq!(lines, 0);
            assert!(arcs > 0);
        }
    }
}

/// Check batch and separate operations against the defining inequalities
/// for displaced capsules and for a disk with four rectangles. The only
/// common boundary point on the integer grid is an external tangency.
/// Touching and disjoint intersections have no filled-side entries.
#[test]
fn mixed_line_circular_conic_degeneracy_matrix_matches_defining_sets() {
    use RegionPointLocation::{Boundary, Inside, Outside};

    let cases = [
        None,
        Some([-1_i8, -3, 1, 3]),
        Some([2, -1, 4, 1]),
        Some([3, -1, 5, 1]),
        Some([-1, -1, 1, 1]),
    ];
    let policy = PredicatePolicy::STRICT;
    for (case_index, rectangle) in cases.into_iter().enumerate() {
        let (first, second) = match rectangle {
            None => (capsule_at(0, 0), capsule_at(2, 1)),
            Some([l, b, r, t]) => (
                circle(Real::zero()),
                square(l.into(), b.into(), r.into(), t.into()),
            ),
        };
        let expected = |x: i8, y: i8| {
            let (left, right) = match rectangle {
                None => (
                    capsule_location(2 * x, 2 * y, 0, 6),
                    capsule_location(2 * x, 2 * (y - 1), 4, 6),
                ),
                Some([l, b, r, t]) => {
                    let side = match (l - x).max(x - r).max(b - y).max(y - t).cmp(&0) {
                        std::cmp::Ordering::Less => Inside,
                        std::cmp::Ordering::Equal => Boundary,
                        std::cmp::Ordering::Greater => Outside,
                    };
                    (capsule_location(2 * x, 2 * y, 0, 0), side)
                }
            };
            expected_locations(left, right).unwrap_or_else(|| {
                // The disk and rectangle meet only at (2,0). The intersection
                // has no interior. Both exterior and material points approach
                // the point, so it remains on the other three boundaries.
                assert_eq!((case_index, x, y), (2, 2, 0));
                [Boundary, Outside, Boundary, Boundary]
            })
        };
        let batch = crate::support::under(&policy, || first.boolean_regions(&second))
            .unwrap()
            .into_certified();
        if matches!(case_index, 2 | 3) {
            assert!(batch.intersection().is_empty());
            assert!(matches!(
                crate::support::under(&policy, || batch
                    .intersection()
                    .filled_side_is_left())
                    .unwrap()
                    .into_certified(),
                sides if sides.is_empty()
            ));
        }
        let independent = [
            BooleanOp::Union,
            BooleanOp::Intersection,
            BooleanOp::Difference,
            BooleanOp::Xor,
        ]
        .map(|operation| {
            crate::support::under(&policy, || first.boolean_region(&second, operation))
                .unwrap()
                .into_certified()
        });
        for (operation_index, (shared, independent)) in [
            batch.union(),
            batch.intersection(),
            batch.difference(),
            batch.xor(),
        ]
        .into_iter()
        .zip(&independent)
        .enumerate()
        {
            for x in -5..=7 {
                for y in -4..=4 {
                    let sample = point(x.into(), y.into());
                    let actual = crate::support::under(&policy, || {
                        shared.classify_point(&sample.clone().into())
                    })
                    .unwrap()
                    .into_certified();
                    assert_eq!(
                        actual,
                        expected(x, y)[operation_index],
                        "mixed case {case_index}, operation {operation_index} at ({x}, {y})"
                    );
                    assert_eq!(
                        actual,
                        crate::support::under(&policy, || independent
                            .classify_point(&sample.clone().into()))
                        .unwrap()
                        .into_certified(),
                        "mixed case {case_index}, operation {operation_index} differs at ({x}, {y})",
                    );
                }
            }
        }
    }
}

/// Clip a disk whose center contains a symbolic zero. The strict batch
/// blocks and the authorized batch must report terminal consumption.
#[test]
fn mixed_line_circular_conic_batch_obeys_the_approximate_512_terminal() {
    let undecidable_zero = support::terminally_unresolved_zero();
    let disk = circle_with_policy(undecidable_zero, &PredicatePolicy::APPROXIMATE_512);
    let right_half = square(0, -3, 3, 3);
    // Completed boundaries must retain endpoint identity when a later
    // contact reaches the same point through a different scalar expression.
    let disk = crate::support::under(&PredicatePolicy::APPROXIMATE_512, || {
        disk.regularized_region()
    })
    .unwrap()
    .value;
    let right_half = crate::support::under(&PredicatePolicy::APPROXIMATE_512, || {
        right_half.regularized_region()
    })
    .unwrap()
    .value;

    assert!(matches!(
        crate::support::under(&PredicatePolicy::STRICT, || disk
            .boolean_regions(&right_half)),
        Err(hypercurve::ExactCurveError::Blocked(_))
    ));
    let batch = crate::support::under(&PredicatePolicy::APPROXIMATE_512, || {
        disk.boolean_regions(&right_half)
    })
    .expect("the authorized terminal should decide mixed line/conic contacts");
    assert_eq!(batch.certainty, CurveCertainty::Approximate512Consumed);

    for (region, sample, expected) in [
        (
            batch.value.union(),
            point(-1, 0),
            RegionPointLocation::Inside,
        ),
        (
            batch.value.intersection(),
            point(1, 0),
            RegionPointLocation::Inside,
        ),
        (
            batch.value.difference(),
            point(-1, 0),
            RegionPointLocation::Inside,
        ),
        (batch.value.xor(), point(1, 0), RegionPointLocation::Outside),
    ] {
        assert_qualified_location(region, sample, expected);
    }
}

/// Reconcile equal disk centers expressed differently. Check the qualified
/// union and the empty difference and XOR after strict refusal.
#[test]
fn circular_conic_batch_obeys_the_approximate_512_terminal() {
    let (first_center, second_center) = support::terminally_equal_pair(Real::pi() + Real::e());
    let first = circle_with_policy(first_center.clone(), &PredicatePolicy::APPROXIMATE_512);
    let second = circle_with_policy(second_center, &PredicatePolicy::APPROXIMATE_512);

    assert!(matches!(
        crate::support::under(&PredicatePolicy::STRICT, || first.boolean_regions(&second)),
        Err(hypercurve::ExactCurveError::Blocked(_))
    ));
    let batch = crate::support::under(&PredicatePolicy::APPROXIMATE_512, || {
        first.boolean_regions(&second)
    })
    .expect("the authorized terminal should decide equal circle supports");
    assert_eq!(batch.certainty, CurveCertainty::Approximate512Consumed);
    assert!(batch.value.difference().is_empty());
    assert!(batch.value.xor().is_empty());
    assert_qualified_location(
        batch.value.union(),
        Point2::new(first_center, Real::zero()),
        RegionPointLocation::Inside,
    );
}

/// Test equal symbolic widths through both single and batched union.
/// Every successful union and authorized readback must stay qualified.
#[test]
fn approximate_policy_reports_a_consumed_terminal_instead_of_relabeling_it_exact() {
    let (first_x, second_x) = support::terminally_equal_pair(Real::pi() + Real::e());
    let first = symbolic_rectangle(first_x);
    let second = symbolic_rectangle(second_x);

    assert!(matches!(
        crate::support::under(&PredicatePolicy::STRICT, || first
            .boolean_region(&second, BooleanOp::Union)),
        Err(hypercurve::ExactCurveError::Blocked(_))
    ));
    let outcome = crate::support::under(&PredicatePolicy::APPROXIMATE_512, || {
        first.boolean_region(&second, BooleanOp::Union)
    })
    .expect("the authorized 512-bit terminal should complete equal symbolic boundaries");
    assert_eq!(outcome.certainty, CurveCertainty::Approximate512Consumed);
    assert_qualified_location(
        &outcome.value,
        Point2::new(Real::one(), r!(1 / 2)),
        RegionPointLocation::Inside,
    );

    assert!(matches!(
        crate::support::under(&PredicatePolicy::STRICT, || first.boolean_regions(&second)),
        Err(hypercurve::ExactCurveError::Blocked(_))
    ));
    let batch = crate::support::under(&PredicatePolicy::APPROXIMATE_512, || {
        first.boolean_regions(&second)
    })
    .expect("the shared arrangement must obey the authorized 512-bit terminal");
    assert_eq!(batch.certainty, CurveCertainty::Approximate512Consumed);
    assert_qualified_location(
        batch.value.union(),
        Point2::new(Real::one(), r!(1 / 2)),
        RegionPointLocation::Inside,
    );
}

/// Prove an actual gap in the retained loop after terminal connectivity.
/// Normalization and reflection must preserve the qualification and deny
/// strict replay of that disconnected boundary.
#[test]
fn regularized_topology_does_not_upgrade_terminal_connectivity() {
    let delta = support::terminally_unresolved_zero() + Real::from(2_i8).powi_i64(-1024).unwrap();
    let curves = vec![
        Curve2::try_from(LineSeg2::try_new(point(0, 0), point(1, 0)).unwrap()).unwrap(),
        Curve2::try_from(
            LineSeg2::try_new(Point2::new(Real::one() + delta, Real::zero()), point(1, 1)).unwrap(),
        )
        .unwrap(),
        Curve2::try_from(QuadraticBezier2::new(point(1, 1), point(1, 2), point(0, 1))).unwrap(),
        Curve2::try_from(LineSeg2::try_new(point(0, 1), point(0, 0)).unwrap()).unwrap(),
    ];
    assert!(
        crate::support::under(&PredicatePolicy::STRICT, || CurvePath2::try_new(
            curves.clone()
        ))
        .is_err()
    );
    let path = crate::support::under(&PredicatePolicy::APPROXIMATE_512, || {
        CurvePath2::try_new(curves)
    })
    .unwrap();
    assert_eq!(path.certainty, CurveCertainty::Approximate512Consumed);
    let authored = path_region(&path.value, &PredicatePolicy::APPROXIMATE_512);
    let normalized = crate::support::under(&PredicatePolicy::APPROXIMATE_512, || {
        authored.regularized_region()
    })
    .unwrap();
    assert_eq!(normalized.certainty, CurveCertainty::Approximate512Consumed);
    let has_certified_gap = normalized.value.boundary_loops().iter().any(|boundary| {
        let fragments = boundary.curves().unwrap();
        fragments
            .iter()
            .zip(fragments.iter().cycle().skip(1))
            .any(|(first, second)| {
                let endpoint = |curve: &Curve2, start: bool| {
                    let point = if start { curve.start() } else { curve.end() };
                    point.coordinates().cloned()
                };
                let (Some(first), Some(second)) = (endpoint(first, false), endpoint(second, true))
                else {
                    return false;
                };
                let (dx, dy) = first.delta_from(&second);
                [dx, dy].iter().any(|value| {
                    matches!(
                        value.certified_sign_until(-2048).sign(),
                        Some(hyperreal::RealSign::Positive | hyperreal::RealSign::Negative),
                    )
                })
            })
    });
    assert!(
        has_certified_gap,
        "the independently checked output must retain an actual gap"
    );
    assert_eq!(
        crate::support::under(&PredicatePolicy::APPROXIMATE_512, || normalized
            .value
            .regularized_region())
        .unwrap()
        .certainty,
        CurveCertainty::Approximate512Consumed,
        "replaying retained topology must preserve its decision requirement",
    );
    assert!(
        crate::support::under(&PredicatePolicy::STRICT, || normalized
            .value
            .regularized_region())
        .is_err(),
        "an approximate topology marker cannot certify an exactly disconnected boundary",
    );
    let reflected = crate::support::under(&PredicatePolicy::APPROXIMATE_512, || {
        normalized.value.transform_affine(
            &Real::from(-1),
            &Real::zero(),
            &Real::zero(),
            &Real::one(),
            &Real::zero(),
            &Real::zero(),
        )
    })
    .unwrap();
    assert_eq!(reflected.certainty, CurveCertainty::Approximate512Consumed);
    assert_eq!(
        crate::support::under(&PredicatePolicy::APPROXIMATE_512, || reflected
            .value
            .regularized_region())
        .unwrap()
        .certainty,
        CurveCertainty::Approximate512Consumed,
    );
    assert!(
        crate::support::under(&PredicatePolicy::STRICT, || reflected
            .value
            .regularized_region())
        .is_err()
    );
}

/// A positive cap can collapse under a terminal decision. Repeated
/// construction and replay must preserve the empty result's qualification
/// even when later refinement proves the source height positive.
#[test]
fn empty_output_does_not_certify_an_approximate_normalization() {
    let height = support::terminally_unresolved_zero() + Real::from(2).powi_i64(-1024).unwrap();
    let path = CurvePath2::try_new(vec![
        Curve2::try_from(QuadraticBezier2::new(
            point(0, 0),
            Point2::new(Real::one(), height.clone()),
            point(2, 0),
        ))
        .unwrap(),
        Curve2::try_from(LineSeg2::try_new(point(2, 0), point(0, 0)).unwrap()).unwrap(),
    ])
    .unwrap();
    let construct = |policy: &PredicatePolicy| {
        crate::support::under(policy, || {
            CurveRegion2::try_from_boundary_paths_with_loop_semantics(
                std::slice::from_ref(&path),
                &[CurveRegionLoopRole::Material],
                &[FillRule::EvenOdd],
            )
        })
    };
    for _ in 0..2 {
        let normalized = construct(&PredicatePolicy::APPROXIMATE_512).unwrap();
        assert_eq!(normalized.certainty, CurveCertainty::Approximate512Consumed);
        assert!(normalized.value.is_empty());
        assert!(
            crate::support::under(&PredicatePolicy::STRICT, || normalized
                .value
                .regularized_region())
            .is_err()
        );
        let replay = crate::support::under(&PredicatePolicy::APPROXIMATE_512, || {
            normalized.value.regularized_region()
        })
        .unwrap();
        assert_eq!(replay.certainty, CurveCertainty::Approximate512Consumed);
        assert!(replay.value.is_empty());
    }
    assert!(construct(&PredicatePolicy::STRICT).is_err());
    assert_eq!(
        height.certified_sign_until(-2048).sign(),
        Some(hyperreal::RealSign::Positive)
    );
}

/// Strict replay and reflection remain available when normalization used
/// only certified decisions under the approximate policy.
#[test]
fn regularized_topology_retains_only_the_policy_actually_consumed() {
    for authored in [
        square(0, 0, 2, 2),
        symbolic_quadratic_cap(Real::from(2), &PredicatePolicy::STRICT),
    ] {
        let normalized = crate::support::under(&PredicatePolicy::APPROXIMATE_512, || {
            authored.regularized_region()
        })
        .unwrap();
        assert_eq!(normalized.certainty, CurveCertainty::Certified);
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            assert_eq!(
                crate::support::under(&policy, || normalized.value.regularized_region())
                    .unwrap()
                    .certainty,
                CurveCertainty::Certified
            );
        }
        let reflected = crate::support::under(&PredicatePolicy::APPROXIMATE_512, || {
            normalized.value.transform_affine(
                &Real::from(-1),
                &Real::zero(),
                &Real::zero(),
                &Real::one(),
                &Real::zero(),
                &Real::zero(),
            )
        })
        .unwrap();
        assert_eq!(reflected.certainty, CurveCertainty::Certified);
        assert_eq!(
            crate::support::under(&PredicatePolicy::STRICT, || reflected
                .value
                .regularized_region())
            .unwrap()
            .certainty,
            CurveCertainty::Certified
        );
    }
}

/// Join two segments with differently expressed equal abscissas. Strict
/// construction must block and terminal construction must record its decision.
#[test]
fn curve_path_construction_obeys_the_approximate_512_terminal() {
    let (first_end_x, second_start_x) = support::terminally_equal_pair(Real::pi() + Real::e());
    let first_end = Point2::new(first_end_x, Real::zero());
    let second_start = Point2::new(second_start_x, Real::zero());
    let curves = vec![
        Curve2::try_from(LineSeg2::try_new(point(0, 0), first_end).unwrap()).unwrap(),
        Curve2::try_from(LineSeg2::try_new(second_start, point(0, 1)).unwrap()).unwrap(),
    ];

    assert!(matches!(
        crate::support::under(&PredicatePolicy::STRICT, || CurvePath2::try_new(
            curves.clone()
        )),
        Err(hypercurve::ExactCurveError::Blocked(_))
    ));
    let path = crate::support::under(&PredicatePolicy::APPROXIMATE_512, || {
        CurvePath2::try_new(curves)
    })
    .expect("the authorized terminal should decide symbolic path connectivity");
    assert_eq!(path.certainty, CurveCertainty::Approximate512Consumed);
    assert_eq!(path.value.curves().len(), 2);
}

/// Batch two caps with equal symbolic control heights. Check qualified
/// readback and cancellation of the common material.
#[test]
fn general_curve_batch_obeys_the_approximate_512_terminal() {
    let (first_height, second_height) = support::terminally_equal_pair(Real::pi() + Real::e());
    let first = symbolic_quadratic_cap(-first_height, &PredicatePolicy::APPROXIMATE_512);
    let second = symbolic_quadratic_cap(-second_height, &PredicatePolicy::APPROXIMATE_512);

    assert!(matches!(
        crate::support::under(&PredicatePolicy::STRICT, || first.boolean_regions(&second)),
        Err(hypercurve::ExactCurveError::Blocked(_))
    ));
    let batch = crate::support::under(&PredicatePolicy::APPROXIMATE_512, || {
        first.boolean_regions(&second)
    })
    .expect("the authorized terminal should decide equivalent general curves");
    assert_eq!(batch.certainty, CurveCertainty::Approximate512Consumed);
    assert_eq!(batch.value.union().boundary_loops().len(), 1);
    assert_eq!(batch.value.intersection().boundary_loops().len(), 1);
    assert_qualified_location(
        batch.value.union(),
        point(0, 2),
        RegionPointLocation::Inside,
    );
    assert_qualified_location(
        batch.value.intersection(),
        point(0, 2),
        RegionPointLocation::Inside,
    );
    assert_qualified_location(
        batch.value.union(),
        point(0, -2),
        RegionPointLocation::Outside,
    );
    assert!(batch.value.difference().is_empty());
    assert!(batch.value.xor().is_empty());
}

/// Compare the square with a rational cubic line image whose control height
/// is a symbolic zero. The terminal identifies the same filled set.
#[test]
fn line_general_batch_obeys_the_approximate_512_terminal() {
    let first = square(0, 0, 4, 4);
    let symbolic_zero = support::terminally_unresolved_zero();
    let second = symbolic_general_line_region(symbolic_zero, &PredicatePolicy::APPROXIMATE_512);

    assert!(matches!(
        crate::support::under(&PredicatePolicy::STRICT, || first.boolean_regions(&second)),
        Err(hypercurve::ExactCurveError::Blocked(_))
    ));
    let batch = crate::support::under(&PredicatePolicy::APPROXIMATE_512, || {
        first.boolean_regions(&second)
    })
    .expect("the authorized terminal should decide the general line image");
    assert_eq!(batch.certainty, CurveCertainty::Approximate512Consumed);
    assert_qualified_location(
        batch.value.union(),
        point(2, 2),
        RegionPointLocation::Inside,
    );
    assert_qualified_location(
        batch.value.intersection(),
        point(2, 2),
        RegionPointLocation::Inside,
    );
    assert!(batch.value.difference().is_empty());
    assert!(batch.value.xor().is_empty());
}

/// Compare native and degree-elevated circle images at equal symbolic
/// centers. Both nonempty results retain the terminal decision.
#[test]
fn conic_general_batch_obeys_the_approximate_512_terminal() {
    let (first_center, second_center) = support::terminally_equal_pair(Real::pi() + Real::e());
    let first = circle_with_policy(first_center.clone(), &PredicatePolicy::APPROXIMATE_512);
    let second = symbolic_elevated_circle(second_center, &PredicatePolicy::APPROXIMATE_512);

    assert!(matches!(
        crate::support::under(&PredicatePolicy::STRICT, || first.boolean_regions(&second)),
        Err(hypercurve::ExactCurveError::Blocked(_))
    ));
    let batch = crate::support::under(&PredicatePolicy::APPROXIMATE_512, || {
        first.boolean_regions(&second)
    })
    .expect("the authorized terminal should decide the conic/general shared image");
    assert_eq!(batch.certainty, CurveCertainty::Approximate512Consumed);
    assert_qualified_location(
        batch.value.union(),
        Point2::new(first_center.clone(), Real::zero()),
        RegionPointLocation::Inside,
    );
    assert_qualified_location(
        batch.value.intersection(),
        Point2::new(first_center, Real::zero()),
        RegionPointLocation::Inside,
    );
    assert!(batch.value.difference().is_empty());
    assert!(batch.value.xor().is_empty());
}

/// Locate a symbolic right-edge point. The approximate boundary decision
/// must carry its receipt after the strict predicate blocks.
#[test]
fn point_query_reports_when_approximate_policy_decides_a_symbolic_boundary() {
    let (boundary_x, query_x) = support::terminally_equal_pair(Real::pi() + Real::e());
    let region = symbolic_rectangle(boundary_x);
    let point = Point2::new(query_x, r!(1 / 2));

    // STRICT cannot certify the symbolic boundary and must say so rather
    // than guess a location.
    assert!(matches!(
        region.classify_point(&point.clone().into()),
        Err(ExactCurveError::Blocked(_))
    ));

    let approximate = crate::support::under(&PredicatePolicy::APPROXIMATE_512, || {
        region.classify_point(&point.clone().into())
    })
    .expect("the authorized 512-bit terminal should identify the symbolic boundary");
    assert_eq!(
        approximate.certainty,
        CurveCertainty::Approximate512Consumed
    );
    assert_eq!(approximate.value, RegionPointLocation::Boundary);
}

/// A symbolic zero offset needs the terminal to select the identity.
/// The unchanged source still admits local strict location and area proofs.
/// Those queries do not prove the earlier distance decision.
#[test]
fn approximate_offset_reports_a_consumed_terminal_for_symbolic_zero_distance() {
    let source = square(0, 0, 4, 4);
    let distance = support::terminally_unresolved_zero();

    assert!(matches!(
        crate::support::under(&PredicatePolicy::STRICT, || source
            .offset(distance.clone(), &sharp_offset())),
        Err(hypercurve::ExactCurveError::Blocked(_))
    ));
    let outcome = crate::support::under(&PredicatePolicy::APPROXIMATE_512, || {
        source.offset(distance, &sharp_offset())
    })
    .expect("the authorized 512-bit terminal should decide symbolic zero offset");
    assert_eq!(outcome.certainty, CurveCertainty::Approximate512Consumed);
    assert_eq!(outcome.value.boundary_loops().len(), 1);
    assert_location(&outcome.value, point(2, 2), RegionPointLocation::Inside);
    assert_location(&outcome.value, point(-1, 2), RegionPointLocation::Outside);
    assert_eq!(
        crate::support::under(&PredicatePolicy::STRICT, || outcome.value.filled_area())
            .unwrap()
            .into_certified(),
        Some(Real::from(16)),
    );
}

/// Place a material island in the hole of an even-odd square ring.
/// Union restores the island and intersection has no material.
#[test]
fn curved_region_boolean_respects_nested_hole_roles() {
    let ring = CurveRegion2::try_from_boundary_paths(
        &[square_path(0, 0, 10, 10), square_path(2, 2, 8, 8)],
        hypercurve::FillRule::EvenOdd,
    )
    .unwrap();
    let island = square(4, 4, 6, 6);
    let policy = PredicatePolicy::STRICT;

    let union = crate::support::under(&policy, || ring.boolean_region(&island, BooleanOp::Union))
        .unwrap()
        .into_certified();
    assert_location(&union, point(1, 1), RegionPointLocation::Inside);
    assert_location(&union, point(3, 3), RegionPointLocation::Outside);
    assert_location(&union, point(5, 5), RegionPointLocation::Inside);

    let intersection = crate::support::under(&policy, || {
        ring.boolean_region(&island, BooleanOp::Intersection)
    })
    .unwrap()
    .into_certified();
    assert!(intersection.is_empty());
}

/// Trim the parabola y = x² at y = 2, then use the algebraic fragments
/// in disjoint, crossing and self Booleans without losing the retained cuts.
#[test]
fn algebraic_curved_region_output_can_feed_another_boolean() {
    let curved = CurvePath2::try_new(vec![
        Curve2::try_from(QuadraticBezier2::new(
            point(-2, 4),
            point(0, -4),
            point(2, 4),
        ))
        .unwrap(),
        Curve2::try_from(LineSeg2::try_new(point(2, 4), point(-2, 4)).unwrap()).unwrap(),
    ])
    .unwrap();
    let cutter_path = square_path(-3, 2, 3, 5);
    let policy = PredicatePolicy::STRICT;
    let algebraic = boolean_paths(&curved, &cutter_path, BooleanOp::Difference, &policy);
    assert!(algebraic.has_algebraic_fragments());

    let disjoint = square(10, 0, 12, 2);
    let chained = crate::support::under(&policy, || {
        algebraic.boolean_region(&disjoint, BooleanOp::Union)
    })
    .unwrap()
    .into_certified();
    assert!(chained.has_algebraic_fragments());
    assert_location(&chained, point(0, 1), RegionPointLocation::Inside);
    assert_location(&chained, point(11, 1), RegionPointLocation::Inside);

    let crossing = square(-2, -1, 2, 1);
    let results = crate::support::under(&policy, || algebraic.boolean_regions(&crossing))
        .unwrap()
        .into_certified();
    let crossed = results.union();
    assert!(results.topology_fragment_count() > 0);
    assert!(
        results.topology_point_classification_count() < results.topology_fragment_count(),
        "the immediate batch should share classified topology across operations"
    );
    assert!(crossed.has_algebraic_fragments());
    assert_location(crossed, point(0, 0), RegionPointLocation::Inside);
    assert_location(crossed, point(0, 1), RegionPointLocation::Inside);

    assert_eq!(
        crate::support::under(&policy, || algebraic
            .boolean_region(&algebraic, BooleanOp::Union))
        .unwrap()
        .into_certified(),
        algebraic
    );
    assert!(
        crate::support::under(&policy, || algebraic
            .boolean_region(&algebraic, BooleanOp::Xor))
        .unwrap()
        .into_certified()
        .is_empty()
    );
}

/// Clip the same parabolic source at heights two and three. The narrower
/// cap must subtract away, leaving the band between the two tops in XOR.
#[test]
fn retained_regions_clip_shared_source_components_to_carrier_ranges() {
    let curved = CurvePath2::try_new(vec![
        Curve2::try_from(QuadraticBezier2::new(
            point(-2, 4),
            point(0, -4),
            point(2, 4),
        ))
        .unwrap(),
        Curve2::try_from(LineSeg2::try_new(point(2, 4), point(-2, 4)).unwrap()).unwrap(),
    ])
    .unwrap();
    let policy = PredicatePolicy::STRICT;
    let narrow = boolean_paths(
        &curved,
        &square_path(-3, -1, 3, 2),
        BooleanOp::Intersection,
        &policy,
    );
    let wide = boolean_paths(
        &curved,
        &square_path(-3, -1, 3, 3),
        BooleanOp::Intersection,
        &policy,
    );
    assert!(narrow.has_algebraic_fragments());
    assert!(wide.has_algebraic_fragments());
    let results = crate::support::under(&policy, || narrow.boolean_regions(&wide))
        .unwrap()
        .into_certified();
    let union = results.union();
    assert_location(union, point(0, 1), RegionPointLocation::Inside);
    assert_location(union, point(0, 3), RegionPointLocation::Boundary);
    assert_location(union, point(0, 4), RegionPointLocation::Outside);

    let intersection = results.intersection();
    assert_location(intersection, point(0, 1), RegionPointLocation::Inside);
    assert_location(intersection, point(0, 3), RegionPointLocation::Outside);

    assert!(results.difference().is_empty());

    let xor = results.xor();
    let between_tops = Point2::new(Real::zero(), r!(5 / 2));
    assert_location(xor, point(0, 1), RegionPointLocation::Outside);
    assert_location(xor, between_tops, RegionPointLocation::Inside);
}

/// Compare clipped quadratic and degree-elevated cubic images in both
/// cubic traversals. The shared image ends at the narrower trim.
#[test]
fn retained_regions_clip_degree_equivalent_shared_images_to_carrier_ranges() {
    let quadratic_start = point(-2, 4);
    let quadratic_control = point(0, -4);
    let quadratic_end = point(2, 4);
    let quadratic = CurvePath2::try_new(vec![
        Curve2::try_from(QuadraticBezier2::new(
            quadratic_start.clone(),
            quadratic_control.clone(),
            quadratic_end.clone(),
        ))
        .unwrap(),
        Curve2::try_from(
            LineSeg2::try_new(quadratic_end.clone(), quadratic_start.clone()).unwrap(),
        )
        .unwrap(),
    ])
    .unwrap();
    let cubic_first_control = Point2::new(r!(-2 / 3), r!(-4 / 3));
    let cubic_second_control = Point2::new(r!(2 / 3), r!(-4 / 3));
    let cubic = CurvePath2::try_new(vec![
        Curve2::try_from(CubicBezier2::new(
            quadratic_start.clone(),
            cubic_first_control.clone(),
            cubic_second_control.clone(),
            quadratic_end.clone(),
        ))
        .unwrap(),
        Curve2::try_from(
            LineSeg2::try_new(quadratic_end.clone(), quadratic_start.clone()).unwrap(),
        )
        .unwrap(),
    ])
    .unwrap();
    let reversed_cubic = CurvePath2::try_new(vec![
        Curve2::try_from(CubicBezier2::new(
            quadratic_end.clone(),
            cubic_second_control,
            cubic_first_control,
            quadratic_start.clone(),
        ))
        .unwrap(),
        Curve2::try_from(LineSeg2::try_new(quadratic_start, quadratic_end).unwrap()).unwrap(),
    ])
    .unwrap();
    let policy = PredicatePolicy::STRICT;
    let narrow = boolean_paths(
        &quadratic,
        &square_path(-3, -1, 3, 2),
        BooleanOp::Intersection,
        &policy,
    );
    assert!(narrow.has_algebraic_fragments());
    for cubic in [&cubic, &reversed_cubic] {
        let wide = boolean_paths(
            cubic,
            &square_path(-3, -1, 3, 3),
            BooleanOp::Intersection,
            &policy,
        );
        assert!(wide.has_algebraic_fragments());

        let results = crate::support::under(&policy, || narrow.boolean_regions(&wide))
            .unwrap()
            .into_certified();
        assert_location(results.union(), point(0, 3), RegionPointLocation::Boundary);
        assert_location(
            results.intersection(),
            point(0, 3),
            RegionPointLocation::Outside,
        );
        assert!(results.difference().is_empty());
        let between_tops = Point2::new(Real::zero(), r!(5 / 2));
        assert_location(results.xor(), between_tops, RegionPointLocation::Inside);
    }
}

/// Scale homogeneous controls by powers of two and reverse traversal.
/// Check that projectively related conic parameters preserve the nested caps.
#[test]
fn retained_regions_clip_mobius_reparameterized_conics_to_carrier_ranges() {
    let start = point(-2, 4);
    let control = point(0, -4);
    let end = point(2, 4);
    let quadratic = CurvePath2::try_new(vec![
        Curve2::try_from(QuadraticBezier2::new(
            start.clone(),
            control.clone(),
            end.clone(),
        ))
        .unwrap(),
        Curve2::try_from(LineSeg2::try_new(end.clone(), start.clone()).unwrap()).unwrap(),
    ])
    .unwrap();
    // Scaling homogeneous Bernstein control i by lambda^i composes the
    // original quadratic with t = lambda*s / (1 - s + lambda*s). The image
    // and traversal are unchanged, but corresponding clipped parameters are
    // neither identical nor unit complements.
    let reparameterized = CurvePath2::try_new(vec![
        Curve2::try_from(
            RationalBezier2::try_new(
                vec![start.clone(), control.clone(), end.clone()],
                vec![Real::one(), Real::from(2_i8), Real::from(4_i8)],
            )
            .unwrap(),
        )
        .unwrap(),
        Curve2::try_from(LineSeg2::try_new(end.clone(), start.clone()).unwrap()).unwrap(),
    ])
    .unwrap();
    let reversed_reparameterized = CurvePath2::try_new(vec![
        Curve2::try_from(
            RationalBezier2::try_new(
                vec![end.clone(), control, start.clone()],
                vec![Real::from(4_i8), Real::from(2_i8), Real::one()],
            )
            .unwrap(),
        )
        .unwrap(),
        Curve2::try_from(LineSeg2::try_new(start.clone(), end.clone()).unwrap()).unwrap(),
    ])
    .unwrap();

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let narrow = boolean_paths(
            &quadratic,
            &square_path(-3, -1, 3, 2),
            BooleanOp::Intersection,
            &policy,
        );
        assert!(narrow.has_algebraic_fragments());
        for wide_path in [&reparameterized, &reversed_reparameterized] {
            let wide = boolean_paths(
                wide_path,
                &square_path(-3, -1, 3, 3),
                BooleanOp::Intersection,
                &policy,
            );
            assert!(wide.has_algebraic_fragments());

            let results = crate::support::under(&policy, || narrow.boolean_regions(&wide))
                .unwrap()
                .into_certified();
            assert_location(results.union(), point(0, 3), RegionPointLocation::Boundary);
            assert_location(
                results.intersection(),
                point(0, 3),
                RegionPointLocation::Outside,
            );
            assert!(results.difference().is_empty());
            let between_tops = Point2::new(Real::zero(), r!(5 / 2));
            assert_location(results.xor(), between_tops, RegionPointLocation::Inside);
        }
    }
}

/// Use a cubic whose x and y both turn but whose sum is strictly increasing.
/// Replay the shared image after a Möbius change of parameter and check
/// the remaining contacts and clipped material.
#[test]
fn retained_regions_clip_non_axis_monotone_mobius_cubic_components() {
    // In the affine frame u = (x + y) / 2 and v = (x - y) / 2, this cubic has
    // u(t) = 3t and v(t) = 18t(1-t). It is therefore image-injective, but both
    // authored x and y coordinates reverse direction in the open domain.
    let controls = [point(0, 0), point(7, -5), point(8, -4), point(3, 3)];
    let polynomial = CurvePath2::try_new(vec![
        Curve2::try_from(CubicBezier2::new(
            controls[0].clone(),
            controls[1].clone(),
            controls[2].clone(),
            controls[3].clone(),
        ))
        .unwrap(),
        Curve2::try_from(LineSeg2::try_new(controls[3].clone(), controls[0].clone()).unwrap())
            .unwrap(),
    ])
    .unwrap();
    // Scaling homogeneous Bernstein control i by 2^i composes t with the
    // projective map 2s / (1 + s) without changing the image or traversal.
    let reparameterized = CurvePath2::try_new(vec![
        Curve2::try_from(
            RationalBezier2::try_new(
                controls.to_vec(),
                vec![
                    Real::one(),
                    Real::from(2_i8),
                    Real::from(4_i8),
                    Real::from(8_i8),
                ],
            )
            .unwrap(),
        )
        .unwrap(),
        Curve2::try_from(LineSeg2::try_new(controls[3].clone(), controls[0].clone()).unwrap())
            .unwrap(),
    ])
    .unwrap();

    let polynomial_rational =
        RationalBezier2::try_new(controls.to_vec(), vec![Real::one(); 4]).unwrap();
    let projective_rational = RationalBezier2::try_new(
        controls.to_vec(),
        vec![
            Real::one(),
            Real::from(2_i8),
            Real::from(4_i8),
            Real::from(8_i8),
        ],
    )
    .unwrap();
    let shared = crate::support::under(&PredicatePolicy::STRICT, || {
        Curve2::try_from(polynomial_rational.clone())
            .unwrap()
            .intersect_curve(&Curve2::try_from(projective_rational.clone()).unwrap())
    })
    .unwrap()
    .into_certified();
    assert!(shared.is_complete() && shared.contacts().is_empty());
    assert_eq!(shared.overlaps().len(), 1);

    let narrow_clip = square_path(-20, -10, 20, -1);
    let wide_clip = square_path(-20, -10, 20, 0);
    let narrow_sample = point(4, -2);
    let wide_only_sample = Point2::new(Real::from(2_i8), r!(-1 / 2));

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let narrow = boolean_paths(&polynomial, &narrow_clip, BooleanOp::Intersection, &policy);
        let wide = boolean_paths(
            &reparameterized,
            &wide_clip,
            BooleanOp::Intersection,
            &policy,
        );
        assert!(narrow.has_algebraic_fragments());

        let evidence =
            crate::support::under(&policy, || narrow.intersect_boundaries(&wide)).unwrap();
        assert_eq!(evidence.certainty, CurveCertainty::Certified);
        assert!(evidence.value.is_complete());
        assert_eq!(evidence.value.contacts().len(), 2);
        assert_eq!(evidence.value.overlaps().len(), 1);
        assert_report_replays(&evidence.value, &policy);

        let results = crate::support::under(&policy, || narrow.boolean_regions(&wide))
            .unwrap()
            .into_certified();
        assert!(results.difference().is_empty());
        for sample in [&narrow_sample, &wide_only_sample] {
            assert_eq!(
                crate::support::under(&policy, || results
                    .union()
                    .classify_point(&sample.clone().into()))
                .unwrap()
                .into_certified(),
                RegionPointLocation::Inside
            );
        }
        assert_eq!(
            crate::support::under(&policy, || results
                .intersection()
                .classify_point(&narrow_sample.clone().into()))
            .unwrap()
            .into_certified(),
            RegionPointLocation::Inside
        );
        assert_eq!(
            crate::support::under(&policy, || results
                .intersection()
                .classify_point(&wide_only_sample.clone().into()))
            .unwrap()
            .into_certified(),
            RegionPointLocation::Outside
        );
        assert_eq!(
            crate::support::under(&policy, || results
                .xor()
                .classify_point(&narrow_sample.clone().into()))
            .unwrap()
            .into_certified(),
            RegionPointLocation::Outside
        );
        assert_eq!(
            crate::support::under(&policy, || results
                .xor()
                .classify_point(&wide_only_sample.clone().into()))
            .unwrap()
            .into_certified(),
            RegionPointLocation::Inside
        );
    }
}

/// Split different nonlinear parametrizations of a straight edge at x = 2
/// and x = 3. Verify endpoint identity, compact four-edge envelopes and
/// subsequent Boolean membership in both traversals.
#[test]
fn independent_nonlinear_line_parameters_compact_to_reusable_regions() {
    let first = CurvePath2::try_new(vec![
        Curve2::try_from(
            RationalBezier2::try_new(
                vec![point(0, 0), point(1, 0), point(4, 0)],
                vec![Real::one(); 3],
            )
            .unwrap(),
        )
        .unwrap(),
        Curve2::try_from(LineSeg2::try_new(point(4, 0), point(4, 4)).unwrap()).unwrap(),
        Curve2::try_from(LineSeg2::try_new(point(4, 4), point(0, 4)).unwrap()).unwrap(),
        Curve2::try_from(LineSeg2::try_new(point(0, 4), point(0, 0)).unwrap()).unwrap(),
    ])
    .unwrap();
    let second = CurvePath2::try_new(vec![
        Curve2::try_from(
            RationalBezier2::try_new(
                vec![point(0, 0), point(3, 0), point(4, 0)],
                vec![Real::one(); 3],
            )
            .unwrap(),
        )
        .unwrap(),
        Curve2::try_from(LineSeg2::try_new(point(4, 0), point(4, 4)).unwrap()).unwrap(),
        Curve2::try_from(LineSeg2::try_new(point(4, 4), point(0, 4)).unwrap()).unwrap(),
        Curve2::try_from(LineSeg2::try_new(point(0, 4), point(0, 0)).unwrap()).unwrap(),
    ])
    .unwrap();
    let second_reversed = CurvePath2::try_new(vec![
        Curve2::try_from(
            RationalBezier2::try_new(
                vec![point(4, 0), point(3, 0), point(0, 0)],
                vec![Real::one(); 3],
            )
            .unwrap(),
        )
        .unwrap(),
        Curve2::try_from(LineSeg2::try_new(point(0, 0), point(0, 4)).unwrap()).unwrap(),
        Curve2::try_from(LineSeg2::try_new(point(0, 4), point(4, 4)).unwrap()).unwrap(),
        Curve2::try_from(LineSeg2::try_new(point(4, 4), point(4, 0)).unwrap()).unwrap(),
    ])
    .unwrap();

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let narrow_clip = square_path(-1, -1, 2, 5);
        let narrow_topology =
            crate::support::under(&policy, || first.intersection_topology(&narrow_clip))
                .unwrap()
                .into_certified();
        let pieces = narrow_topology.first()[0].curves();
        assert_eq!(pieces.len(), 2);
        assert_eq!(
            crate::support::under_outcome_classification(&PredicatePolicy::STRICT, || pieces[0]
                .end()
                .coincides_with(&point(2, 0).into()))
            .value,
            Classification::Decided(true)
        );
        let narrow = boolean_paths(&first, &narrow_clip, BooleanOp::Intersection, &policy);
        assert!(!narrow.has_algebraic_fragments());
        assert_eq!(
            narrow
                .boundary_loops()
                .iter()
                .map(|boundary| boundary.len())
                .sum::<usize>(),
            4
        );
        for wide_path in [&second, &second_reversed] {
            let wide_clip = square_path(-1, -1, 3, 5);
            let wide_topology =
                crate::support::under(&policy, || wide_path.intersection_topology(&wide_clip))
                    .unwrap()
                    .into_certified();
            let pieces = wide_topology.first()[0].curves();
            assert_eq!(pieces.len(), 2);
            assert_eq!(
                crate::support::under_outcome_classification(&PredicatePolicy::STRICT, || pieces
                    [0]
                .end()
                .coincides_with(&point(3, 0).into()))
                .value,
                Classification::Decided(true)
            );
            let wide = boolean_paths(wide_path, &wide_clip, BooleanOp::Intersection, &policy);
            assert!(!wide.has_algebraic_fragments());

            let results = crate::support::under(&policy, || narrow.boolean_regions(&wide))
                .unwrap()
                .into_certified();
            assert_eq!(
                results
                    .union()
                    .boundary_loops()
                    .iter()
                    .map(|boundary| boundary.len())
                    .sum::<usize>(),
                4
            );
            assert_eq!(
                results
                    .intersection()
                    .boundary_loops()
                    .iter()
                    .map(|boundary| boundary.len())
                    .sum::<usize>(),
                4
            );
            assert_eq!(
                results
                    .xor()
                    .boundary_loops()
                    .iter()
                    .map(|boundary| boundary.len())
                    .sum::<usize>(),
                4
            );
            assert_location(results.union(), point(3, 0), RegionPointLocation::Boundary);
            assert_location(
                results.intersection(),
                point(2, 0),
                RegionPointLocation::Boundary,
            );
            assert!(results.difference().is_empty());
            assert_location(results.xor(), point(3, 2), RegionPointLocation::Boundary);
            assert_location(results.xor(), point(1, 2), RegionPointLocation::Outside);
        }
    }
}

/// Every boundary piece lies on one vertical support, so the
/// retraced loop encloses no area and its regularized fill is empty.
#[test]
fn collinear_retraced_quadratic_loop_regularizes_to_empty() {
    use hypercurve::{
        BezierAlgebraicParameter2, BezierParameter2, BezierParameterInterval,
        BezierParameterPolynomial,
    };
    let q = |n: i64, d: i64| (Real::from(n) / Real::from(d)).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let start = point(-128, -32);
        let end = point(-128, -128);
        let curve = Curve2::try_from(QuadraticBezier2::new(
            start.clone(),
            point(-128, 127),
            end.clone(),
        ))
        .unwrap();
        // Roots of 2t^2 - 1 and 8t^2 - 1 select irrational interior cuts.
        for (square, lower, upper) in [(2, q(2, 3), q(3, 4)), (8, q(1, 3), q(2, 5))] {
            let polynomial = decided(
                crate::support::under_classified_result(&policy, || {
                    BezierParameterPolynomial::try_new_power_basis(vec![
                        Real::from(-1),
                        Real::zero(),
                        Real::from(square),
                    ])
                })
                .unwrap(),
            );
            let interval = decided(
                crate::support::under_classified_result(&policy, || {
                    BezierParameterInterval::try_new(lower, upper)
                })
                .unwrap(),
            );
            let cut = BezierParameter2::Algebraic(decided(
                crate::support::under_classified_result(&policy, || {
                    BezierAlgebraicParameter2::try_isolate(polynomial, interval)
                })
                .unwrap(),
            ));
            let (head, tail) = crate::support::under(&policy, || curve.split_at(cut.into()))
                .unwrap()
                .into_certified();
            let closing = LineSeg2::try_new(end.clone(), start.clone()).unwrap();
            let path = CurvePath2::try_new(vec![head, tail, closing.try_into().unwrap()]).unwrap();
            let region = crate::support::under(&policy, || {
                CurveRegion2::try_from_boundary_paths(&[path], FillRule::EvenOdd)
            })
            .unwrap_or_else(|error| panic!("square={square}: {error:?}"))
            .into_certified();
            assert!(region.is_empty(), "square={square}: {region:?}");
        }
    }
}

/// Use the exact binary values of four overlapping PCB track pieces.
/// Twelve edges have slope ±1 and four are only nearly diagonal.
/// Shared collinear edges give co-directed rays. Regularization must
/// still produce one loop without snapping the other edges.
#[test]
fn overlapping_diagonal_track_pieces_regularize_to_one_loop() {
    let policy = PredicatePolicy::STRICT;
    let loops: [[[f64; 2]; 4]; 4] = [
        [
            [209.33765244648185, 66.40234855351814],
            [209.34765144648185, 66.41234755351813],
            [209.29376990975544, 66.46622909024454],
            [209.28377090975545, 66.45623009024455],
        ],
        [
            [209.34765144648185, 66.46622909024454],
            [209.20623009024456, 66.60765044648186],
            [209.15234855351815, 66.55376890975545],
            [209.29376990975544, 66.41234755351813],
        ],
        [
            [209.15234855351815, 66.60765044648186],
            [209.14234955351816, 66.59765144648186],
            [209.19623109024457, 66.54376990975545],
            [209.20623009024456, 66.55376890975545],
        ],
        [
            [209.14234955351816, 66.54376990975545],
            [209.28377090975545, 66.40234855351814],
            [209.33765244648185, 66.45623009024455],
            [209.19623109024457, 66.59765144648186],
        ],
    ];
    let point =
        |[x, y]: [f64; 2]| Point2::new(Real::try_from(x).unwrap(), Real::try_from(y).unwrap());
    let paths = loops
        .iter()
        .map(|points| {
            CurvePath2::try_new(
                (0..4)
                    .map(|i| {
                        Curve2::try_from(
                            LineSeg2::try_new(point(points[i]), point(points[(i + 1) % 4]))
                                .unwrap(),
                        )
                        .unwrap()
                    })
                    .collect(),
            )
            .unwrap()
        })
        .collect::<Vec<_>>();
    let region = crate::support::under(&policy, || {
        CurveRegion2::try_from_boundary_paths(&paths, FillRule::NonZero)
    })
    .unwrap()
    .into_certified();
    assert_eq!(region.boundary_loops().len(), 1);
    for (sample, expected) in [
        ([209.25, 66.51], RegionPointLocation::Inside),
        ([209.0, 66.0], RegionPointLocation::Outside),
        ([209.4, 66.7], RegionPointLocation::Outside),
    ] {
        assert_eq!(
            crate::support::under(&policy, || region.classify_point(&point(sample).into()))
                .unwrap()
                .into_certified(),
            expected,
            "{sample:?}"
        );
    }
}

/// Recreate the integer bounding boxes used by the former rectangle invariant suite.
fn rectangle_strategy() -> impl proptest::strategy::Strategy<Value = [i32; 4]> {
    use proptest::strategy::Strategy;
    (-64_i32..64, -64_i32..64, 2_i32..48, 2_i32..48).prop_map(|(x, y, w, h)| [x, y, x + w, y + h])
}

/// The four x and y cuts partition the plane into cells with constant
/// membership. Toggle each retained cell's edges to cancel internal seams.
/// Check all remaining intervals against the actual line boundaries, even
/// when the arrangement has merged consecutive collinear edges.
fn check_rectangle_boundaries(a: [i32; 4], b: [i32; 4]) {
    use std::collections::BTreeSet;
    let cuts = |i: usize| {
        let mut values = vec![a[i], a[i + 2], b[i], b[i + 2]];
        values.sort_unstable();
        values.dedup();
        values
    };
    let xs = cuts(0);
    let ys = cuts(1);
    let region = |[x, y, u, v]: [i32; 4]| square(x.into(), y.into(), u.into(), v.into());
    let (left, right) = (region(a), region(b));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let batch = certified(support::under(&policy, || left.boolean_regions(&right)).unwrap());
        for op in [
            BooleanOp::Union,
            BooleanOp::Intersection,
            BooleanOp::Difference,
            BooleanOp::Xor,
        ] {
            let result = batch.region(op);
            let mut expected = BTreeSet::new();
            for (i, x) in xs.windows(2).enumerate() {
                for (j, y) in ys.windows(2).enumerate() {
                    let inside =
                        |[l, d, r, u]: [i32; 4]| l <= x[0] && x[1] <= r && d <= y[0] && y[1] <= u;
                    let (p, q) = (inside(a), inside(b));
                    let retained = match op {
                        BooleanOp::Union => p || q,
                        BooleanOp::Intersection => p && q,
                        BooleanOp::Difference => p && !q,
                        BooleanOp::Xor => p != q,
                    };
                    let half =
                        |ends: &[i32]| (Real::from(ends[0] + ends[1]) / Real::from(2)).unwrap();
                    let center = Point2::new(half(x), half(y));
                    assert_location(
                        result,
                        center,
                        if retained {
                            RegionPointLocation::Inside
                        } else {
                            RegionPointLocation::Outside
                        },
                    );
                    if retained {
                        for edge in [
                            (true, i, j),
                            (true, i, j + 1),
                            (false, i, j),
                            (false, i + 1, j),
                        ] {
                            if !expected.insert(edge) {
                                assert!(expected.remove(&edge));
                            }
                        }
                    }
                }
            }
            assert_eq!(result.is_empty(), expected.is_empty());
            if result.is_empty() {
                assert!(result.boundary_loops().is_empty());
                continue;
            }
            let view =
                certified(support::under(&policy, || result.native_contours_fast_path()).unwrap())
                    .unwrap();
            let index = |cuts: &[i32], v: &Real| {
                cuts.iter()
                    .position(|&c| v == &Real::from(c))
                    .expect("edge endpoints must be input cuts")
            };
            let vertex = |point: &Point2| (index(&xs, point.x()), index(&ys, point.y()));
            let mut actual = BTreeSet::new();
            for segment in view
                .material_contours()
                .iter()
                .chain(view.hole_contours())
                .flat_map(Contour2::segments)
            {
                let Segment2::Line(line) = segment else {
                    panic!("rectangle Boolean introduced an arc")
                };
                let (x, y) = vertex(line.start());
                let (u, v) = vertex(line.end());
                assert_ne!(x == u, y == v, "expected a nonempty axis-aligned edge");
                for i in x.min(u)..x.max(u) {
                    assert!(actual.insert((true, i, y)));
                }
                for j in y.min(v)..y.max(v) {
                    assert!(actual.insert((false, x, j)));
                }
            }
            assert_eq!(actual, expected, "{op:?} on {a:?} and {b:?}");
        }
        // Reconsume the two complementary parts to reconstruct the union.
        let joined = certified(
            support::under(&policy, || {
                batch
                    .xor()
                    .boolean_region(batch.intersection(), BooleanOp::Union)
            })
            .unwrap(),
        );
        let difference = certified(
            support::under(&policy, || {
                joined.boolean_region(batch.union(), BooleanOp::Xor)
            })
            .unwrap(),
        );
        assert!(difference.is_empty());
    }
}

/// A complete common edge and a one-unit overlap are distinct regularization cases.
#[test]
fn saved_rectangle_pairs_cover_shared_and_crossing_edges() {
    for (a, b) in [
        ([47, -7, 60, -5], [47, -5, 60, -3]),
        ([43, 0, 45, 25], [3, 1, 44, 3]),
    ] {
        check_rectangle_boundaries(a, b);
        check_rectangle_boundaries(b, a);
    }
}

proptest::proptest! {
    #![proptest_config(proptest::test_runner::Config {
        failure_persistence: Some(Box::new(proptest::test_runner::FileFailurePersistence::Direct(
            concat!(env!("CARGO_MANIFEST_DIR"), "/tests/hypercurve_fuzz_invariants.proptest-regressions"),
        ))),
        ..proptest::test_runner::Config::with_cases(32)
    })]

    /// Replay the old bounding-box generator against the current region carrier.
    #[test]
    fn generated_rectangle_boundary_oracle(a_rect in rectangle_strategy(), b_rect in rectangle_strategy()) {
        check_rectangle_boundaries(a_rect,b_rect);
    }
}
