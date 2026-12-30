//! Exercise exact restriction on the original Bézier parameter chart, including
//! exterior intervals, reversed traversal and endpoints selected by an intersection.

/// Run geometric operations under each fixture's policy and inspect their receipts.
mod support;
use hypercurve::*;

/// Exact ratio for a control coordinate or parameter. Fixture denominators are nonzero.
fn q(n: i32, d: i32) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}

/// Cartesian point with exact integer coordinates.
fn p(x: i32, y: i32) -> Point2 {
    Point2::from_values(x, y)
}

/// Require a certified operation receipt before inspecting the returned geometry or decision.
fn certified<T>(outcome: impl support::IntoCertified<T>) -> T {
    outcome.into_certified()
}

use crate::support::decided;

/// Require certified endpoint ordering when constructing a directed parameter range.
fn range(
    start: CurveParameter2,
    end: CurveParameter2,
    policy: &PredicatePolicy,
) -> CurveParameterRange2 {
    certified(crate::support::under(policy, || CurveParameterRange2::try_new(start, end)).unwrap())
}

/// Require a certified decision that two exact points coincide, including when
/// one is represented by a selected intersection.
fn same(actual: &CurvePoint2, expected: &CurvePoint2, policy: &PredicatePolicy) {
    assert!(decided(certified(
        crate::support::under_outcome_classification(policy, || actual.coincides_with(expected))
    )));
}

/// Check the chart consumer's point against an independent exact expectation.
fn check_chart_point(
    chart: &CurveScalarChart2<'_>,
    parameter: &CurveParameter2,
    expected: &CurvePoint2,
    policy: &PredicatePolicy,
) {
    let actual = certified(
        crate::support::under(policy, || {
            chart.curve().point_at(&chart.parameter(parameter)?)
        })
        .unwrap(),
    );
    same(&actual, expected, policy);
}

/// Intersect Q(t) = (t − 2, (t − 2)²) on `[2, 3]` with y = 1/2 and compare the selected
/// parameter to 2 + √(1/2). Cut back the other end sixteen times in both
/// traversal directions and check endpoint identity after reversal.
#[test]
fn exterior_selected_bezier_ranges_retain_their_chart_through_repeated_cuts() {
    let source = CurveGeometry2::QuadraticBezier(QuadraticBezier2::new(
        p(-2, 4),
        Point2::new(q(-3, 2), Real::from(2)),
        p(-1, 1),
    ));
    let root = Real::from(2) + q(1, 2).sqrt().unwrap();
    let expected: CurvePoint2 = Point2::new(q(1, 2).sqrt().unwrap(), q(1, 2)).into();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let whole = certified(
            crate::support::under(&policy, || {
                Curve2::try_from_bezier_range(
                    source.clone(),
                    range(Real::from(2).into(), Real::from(3).into(), &policy),
                )
            })
            .unwrap(),
        );
        let horizontal = Curve2::try_from(
            LineSeg2::try_new(
                Point2::new(Real::from(-1), q(1, 2)),
                Point2::new(Real::from(2), q(1, 2)),
            )
            .unwrap(),
        )
        .unwrap();
        let intersections = certified(
            crate::support::under(&policy, || whole.intersect_curve(&horizontal)).unwrap(),
        );
        assert!(
            intersections.is_complete(),
            "{:?}",
            intersections.blockers()
        );
        assert_eq!(intersections.contacts().len(), 1);
        let selected = certified(
            crate::support::under(&policy, || intersections.contacts()[0].first().parameter())
                .unwrap(),
        );
        assert!(selected.scalar().is_none());
        assert_eq!(
            decided(certified(
                crate::support::under_outcome_classified(&policy, || selected
                    .compare(&root.clone().into()))
                .unwrap()
            )),
            std::cmp::Ordering::Equal
        );
        for reverse in [false, true] {
            let endpoints = if reverse {
                (selected.clone(), Real::from(2).into())
            } else {
                (Real::from(2).into(), selected.clone())
            };
            let mut curve = certified(
                crate::support::under(&policy, || {
                    Curve2::try_from_bezier_range(
                        source.clone(),
                        range(endpoints.0, endpoints.1, &policy),
                    )
                })
                .unwrap(),
            );
            for cut in 1..=16 {
                assert_eq!(curve.parameter_domain().end(), &selected);
                let chart =
                    certified(crate::support::under(&policy, || curve.scalar_chart()).unwrap());
                check_chart_point(&chart, &selected, &expected, &policy);
                same(
                    &certified(
                        crate::support::under(&policy, || curve.point_at(&selected)).unwrap(),
                    ),
                    &expected,
                    &policy,
                );
                same(
                    &if reverse { curve.start() } else { curve.end() },
                    &expected,
                    &policy,
                );
                let lower = Real::from(2) + q(cut, 32);
                curve = certified(
                    crate::support::under(&policy, || {
                        curve.subcurve(lower.clone().into(), selected.clone())
                    })
                    .unwrap(),
                );
                let offset = &lower - Real::from(2);
                let lower_point: CurvePoint2 =
                    Point2::new(offset.clone(), &offset * &offset).into();
                same(
                    &if reverse { curve.end() } else { curve.start() },
                    &lower_point,
                    &policy,
                );
            }
            let reversed = certified(crate::support::under(&policy, || curve.reversed()).unwrap());
            assert_eq!(reversed.parameter_domain(), curve.parameter_domain());
            same(&reversed.start(), &curve.end(), &policy);
            same(&reversed.end(), &curve.start(), &policy);
        }
    }
}

/// Transport both endpoint markers of ascending and descending point-ordered chords.
#[test]
fn chord_endpoint_parameters_agree_with_the_directed_scalar_chart() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (start, end) in [(p(0, 1), p(3, 4)), (p(3, 4), p(0, 1))] {
            let curve = certified(
                crate::support::under(&policy, || {
                    Curve2::try_line(start.clone().into(), end.clone().into())
                })
                .unwrap(),
            );
            let chart = certified(crate::support::under(&policy, || curve.scalar_chart()).unwrap());
            let (a, b) = curve.parameter_endpoints();
            for (parameter, expected) in [(a, start), (b, end)] {
                check_chart_point(&chart, parameter, &expected.into(), &policy);
            }
        }
    }
}

/// Reversing traversal of Q(t) = (2t, t²) must preserve the image of each
/// original parameter when a scalar consumer requests the whole unit chart.
#[test]
fn descending_full_bezier_chart_preserves_parameter_images() {
    let source = CurveGeometry2::QuadraticBezier(QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 1)));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let curve = certified(
            crate::support::under(&policy, || {
                Curve2::try_from_bezier_range(
                    source.clone(),
                    range(Real::one().into(), Real::zero().into(), &policy),
                )
            })
            .unwrap(),
        );
        let chart = certified(crate::support::under(&policy, || curve.scalar_chart()).unwrap());
        for t in [q(1, 4), Real::one(), Real::zero()] {
            let expected = Point2::new(Real::from(2) * &t, &t * &t).into();
            check_chart_point(&chart, &t.into(), &expected, &policy);
        }
        same(&chart.curve().start(), &p(2, 1).into(), &policy);
        same(&chart.curve().end(), &p(0, 0).into(), &policy);
    }
}

/// Test both traversal directions on three pole-free charts of a rational
/// quadratic with W(t) = 1 − 4t + 2t². Compare endpoint and midpoint values
/// with the homogeneous quotients and require a construction blocker on each
/// chart containing a root of W.
#[test]
fn rational_range_admission_checks_only_the_retained_interval() {
    let source = RationalBezier2::try_new(
        vec![p(0, 0), p(0, 1), p(1, 0)],
        vec![Real::one(), -Real::one(), -Real::one()],
    )
    .unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (start, end) in [
            (Real::zero(), q(1, 4)),
            (q(3, 4), Real::one()),
            (Real::from(2), q(5, 2)),
        ] {
            for reverse in [false, true] {
                let endpoints = if reverse {
                    (end.clone(), start.clone())
                } else {
                    (start.clone(), end.clone())
                };
                let curve = certified(
                    crate::support::under(&policy, || {
                        Curve2::try_from_bezier_range(
                            CurveGeometry2::RationalBezier(source.clone()),
                            range(endpoints.0.into(), endpoints.1.into(), &policy),
                        )
                    })
                    .unwrap(),
                );
                assert_eq!(
                    curve.parameter_domain().scalar_endpoints(),
                    Some((&start, &end))
                );
                let chart =
                    certified(crate::support::under(&policy, || curve.scalar_chart()).unwrap());
                for t in [start.clone(), (&start + &end) * q(1, 2), end.clone()] {
                    let weight = Real::one() - Real::from(4) * &t + Real::from(2) * &t * &t;
                    let expected = Point2::new(
                        (-(&t * &t) / &weight).unwrap(),
                        (-Real::from(2) * &t * (Real::one() - &t) / &weight).unwrap(),
                    );
                    check_chart_point(&chart, &t.clone().into(), &expected.clone().into(), &policy);
                    same(
                        &certified(
                            crate::support::under(&policy, || curve.point_at(&t.into())).unwrap(),
                        ),
                        &expected.into(),
                        &policy,
                    );
                }
            }
        }
        // A finite endpoint pair is insufficient when the interval crosses a pole.
        for (start, end) in [(0, 1), (1, 2), (2, 0)] {
            let error = crate::support::under(&policy, || {
                Curve2::try_from_bezier_range(
                    CurveGeometry2::RationalBezier(source.clone()),
                    range(Real::from(start).into(), Real::from(end).into(), &policy),
                )
            })
            .unwrap_err();
            assert_eq!(error.operation(), CurveOperation2::Construction);
            assert!(
                matches!(error, ExactCurveError::Blocked(blocker) if blocker.reason() == UncertaintyReason::Boundary)
            );
        }
    }
}

/// Negating every homogeneous control preserves the affine control hull after
/// restriction. The expected extrema come from the quartic blossom evaluated
/// at 4 − i copies of 3/8 and i copies of 1/2, for i = 0 through 4.
#[test]
fn quartic_control_hull_survives_restriction_with_either_weight_sign() {
    for sign in [1, -1] {
        let controls =
            [(0, 0, 1), (4, 8, 4), (2, -1, 1), (12, 8, 4), (4, 0, 1)].map(|(x, y, w)| {
                HomogeneousControl2::new(
                    Real::from(sign * x),
                    Real::from(sign * y),
                    Real::from(sign * w),
                )
            });
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let bounds = decided(certified(
                crate::support::under(&policy, || -> ExactCurveResult<_> {
                    let source = RationalBezier2::from_homogeneous_controls(controls.to_vec())?;
                    let (_, tail) = source.split_at_exact(&q(3, 8))?;
                    // The original 1/2 lies one fifth of the way along the tail.
                    let (piece, _) = tail.split_at_exact(&q(1, 5))?;
                    Ok(Aabb2::from_points(
                        piece
                            .affine_control_points()?
                            .expect("strictly signed weights"),
                    ))
                })
                .unwrap(),
            ));
            assert_eq!(bounds.min_x(), &q(1938, 1277));
            assert_eq!(bounds.max_x(), &Real::from(2));
            assert_eq!(bounds.min_y(), &q(29, 20));
            assert_eq!(bounds.max_y(), &q(7485, 5108));
        }
    }
}

/// Intersect the unit-setback chamfer from (−1, 0) to (u², 2u) with the
/// vertical quadratic at x = −1/2, where u is the positive root of u² = √5 − 2.
/// Check the ordinate u/(1 + u²), trim at the selected intersection parameter
/// and split both directed trims at 1/4.
#[test]
fn bezier_range_construction_reuses_selected_fiber_parameters() {
    let squared = Real::from(5).sqrt().unwrap() - Real::from(2);
    let y = (squared.clone().sqrt().unwrap() / (Real::one() + &squared)).unwrap();
    let expected: CurvePoint2 = Point2::new(q(-1, 2), y).into();
    let source = CurveGeometry2::QuadraticBezier(QuadraticBezier2::new(
        Point2::new(q(-1, 2), Real::from(-1)),
        Point2::new(q(-1, 2), q(1, 2)),
        Point2::new(q(-1, 2), Real::from(2)),
    ));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let path = CurvePath2::try_new(vec![
            LineSeg2::try_new(p(-4, 0), p(0, 0))
                .unwrap()
                .try_into()
                .unwrap(),
            QuadraticBezier2::new(p(0, 0), p(0, 1), p(1, 2))
                .try_into()
                .unwrap(),
        ])
        .unwrap();
        let CurveCornerSolutions2::Unique(path) = certified(
            crate::support::under(&policy, || {
                path.chamfer_vertex_by_setbacks(
                    1,
                    Real::one(),
                    Real::one(),
                    CurveCornerMode2::TrimOnly,
                )
            })
            .unwrap(),
        ) else {
            panic!("one selected chamfer")
        };
        let crossing = Curve2::try_from(source.clone()).unwrap();
        let intersections = certified(
            crate::support::under(&policy, || path.curves()[1].intersect_curve(&crossing)).unwrap(),
        );
        assert!(
            intersections.is_complete(),
            "{:?}",
            intersections.blockers()
        );
        assert_eq!(intersections.contacts().len(), 1);
        let selected = certified(
            crate::support::under(&policy, || intersections.contacts()[0].second().parameter())
                .unwrap(),
        );
        assert!(selected.as_bezier_parameter().is_none());
        same(intersections.contacts()[0].point(), &expected, &policy);
        for reverse in [false, true] {
            let endpoints = if reverse {
                (selected.clone(), Real::zero().into())
            } else {
                (Real::zero().into(), selected.clone())
            };
            let curve = certified(
                crate::support::under(&policy, || {
                    Curve2::try_from_bezier_range(
                        source.clone(),
                        range(endpoints.0, endpoints.1, &policy),
                    )
                })
                .unwrap(),
            );
            assert_eq!(curve.parameter_domain().end(), &selected);
            same(
                &certified(crate::support::under(&policy, || curve.point_at(&selected)).unwrap()),
                &expected,
                &policy,
            );
            same(
                &if reverse { curve.start() } else { curve.end() },
                &expected,
                &policy,
            );
            let split = certified(
                crate::support::under(&policy, || curve.split_at(q(1, 4).into())).unwrap(),
            );
            same(&split.0.end(), &split.1.start(), &policy);
            same(&split.0.start(), &curve.start(), &policy);
            same(&split.1.end(), &curve.end(), &policy);
        }
    }
}
