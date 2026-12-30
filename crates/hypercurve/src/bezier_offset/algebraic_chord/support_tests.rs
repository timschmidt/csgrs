//! Cold support recovery must distinguish a missing proof from resource refusal.

use super::*;
use crate::test_support::sqrt_half_parameter;

/// Select t = √(1/2) on a straight segment without expanding its
/// Bernstein coefficients. Distinct segments retain independent caches.
fn selected(start: Point2, end: Point2, policy: &CurveContext) -> CurvePoint2 {
    let curve = RationalBezier2::try_new(vec![start, end], vec![r!(1); 2]).unwrap();
    RationalBezierAlgebraicPointImage2::from_parametric_source(curve, sqrt_half_parameter(), policy)
        .unwrap()
        .into()
}

/// Retain two disjoint increasing parameter intervals on the same oblique support.
fn diagonal(policy: &CurveContext) -> BezierAlgebraicChord2 {
    BezierAlgebraicChord2::from_certified_monotone_axis_endpoints(
        selected(pt!(0, 0), pt!(4, 3), policy),
        selected(pt!(8, 6), pt!(12, 9), policy),
        Axis2::X,
        true,
        policy,
    )
    .unwrap()
}

/// Both independently translated segments lie on 3x−4y = 0.
/// Each endpoint requires three two-slot power rows. Retry must
/// recover the oriented support even when traversal is reversed.
#[test]
fn cold_support_rows() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for skip in 0..6 {
            let chord = diagonal(&policy);
            let query = || chord.strict_retained_support_line(&policy);
            let result = storage::interrupt_workspace_for::<Real, _>(2, skip, None, query);
            assert!(
                matches!(
                    result,
                    Err(CurveError::UncertainFiniteCurveProjection {
                        reason: UncertaintyReason::StorageUnavailable
                    }) | Err(CurveError::StorageUnavailable)
                ),
                "{result:?}"
            );
            for (candidate, forward) in [(&chord, true), (&chord.reversed().unwrap(), false)] {
                let line = candidate
                    .strict_retained_support_line(&policy)
                    .unwrap()
                    .unwrap();
                for point in [line.start(), line.end()] {
                    assert_eq!(r!(3) * point.x(), r!(4) * point.y());
                }
                assert_eq!(
                    compare_reals(line.start().x(), line.end().x(), &policy),
                    Some(if forward {
                        std::cmp::Ordering::Less
                    } else {
                        std::cmp::Ordering::Greater
                    })
                );
            }
        }
    }
}

/// A missing row at the first endpoint cannot be replaced by the
/// independently represented height of the second endpoint.
#[test]
fn cold_axis_coordinate() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for skip in 0..3 {
            let chord = BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
                selected(pt!(0, 7), pt!(4, 7), &policy),
                pt!(8, 7).into(),
                BezierAlgebraicChordAxisDirection2::PositiveX,
                &policy,
            )
            .unwrap();
            let query = || chord.constant_axis_coordinate(Axis2::Y, &policy);
            let result = storage::interrupt_workspace_for::<Real, _>(2, skip, None, query);
            assert!(
                matches!(
                    result,
                    Err(CurveError::UncertainFiniteCurveProjection {
                        reason: UncertaintyReason::StorageUnavailable
                    }) | Err(CurveError::StorageUnavailable)
                ),
                "{result:?}"
            );
            assert_eq!(query().unwrap(), Some(r!(7)));
        }
    }
}

/// Refusal during either endpoint proof must reach the public chart
/// operation. The original selected endpoints remain usable on retry.
#[test]
fn cold_scalar_chart() {
    let policy = CurveContext::STRICT;
    for skip in 0..6 {
        let chord = diagonal(&policy);
        let curve = crate::Curve2::from_retained_fragment(
            crate::BezierSplitFragment2::AlgebraicChord(chord),
        )
        .unwrap();
        let query = || curve.scalar_chart();
        crate::test_support::assert_storage_blocker(
            storage::interrupt_workspace_for::<Real, _>(2, skip, None, query),
            crate::CurveOperation2::NativeTopology,
        );
        let chart = query().unwrap();
        crate::test_support::assert_same_point(&chart.curve().start(), &curve.start(), &policy);
        crate::test_support::assert_same_point(&chart.curve().end(), &curve.end(), &policy);
    }
}

/// The initial axis probe is also fallible. A failed lookup must
/// not warm the cache and let a later proof return a tangent.
#[test]
fn cold_tangent() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let chord = diagonal(&policy);
        let query = || {
            strict_common_retained_line_tangent(
                chord.start(),
                chord.end(),
                chord.data.parameter_axis,
                &policy,
            )
        };
        let result = storage::refuse_workspace_for::<Real, _>(2, query);
        assert!(
            matches!(
                result,
                Err(CurveError::UncertainFiniteCurveProjection {
                    reason: UncertaintyReason::StorageUnavailable
                }) | Err(CurveError::StorageUnavailable)
            ),
            "{result:?}"
        );
        assert_eq!(
            query().unwrap().unwrap().unit(),
            Some((r!(4 / 5), r!(3 / 5)))
        );
    }
}

/// A represented support needs two owned points even when every
/// coefficient and enclosure has already been proved.
#[test]
fn cold_support_points() {
    let policy = CurveContext::STRICT;
    let chord = diagonal(&policy);
    let query = || chord.strict_provenance_support_line(&policy);
    assert!(query().unwrap().is_some());
    // The first 32 requests belong to the two endpoint bounds,
    // rational envelopes and their union. The last two are the line.
    for skip in 0..34 {
        let expected = if skip < 32 {
            CurveError::UncertainFiniteCurveProjection {
                reason: UncertaintyReason::StorageUnavailable,
            }
        } else {
            CurveError::StorageUnavailable
        };
        assert_eq!(Point2::refuse_storage(skip, query).unwrap_err(), expected);
        assert!(query().unwrap().is_some());
    }
}

/// A refused scalar projection on the cold first endpoint cannot
/// authorize a second attempt with a subcurve enclosure.
#[test]
fn cold_support_bounds() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for skip in 0..3 {
            let chord = diagonal(&policy);
            let query = || chord.conservative_bounds(&policy).unwrap();
            assert_eq!(
                storage::interrupt_workspace_for::<Real, _>(2, skip, None, query),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            let bounds = crate::test_support::decided(query());
            assert!(
                bounds
                    .contains_point(&Point2::new(
                        r!(2) * r!(2).sqrt().unwrap(),
                        r!(3 / 2) * r!(2).sqrt().unwrap()
                    ))
                    .unwrap()
            );
        }
    }
}

/// Two constant coordinates can project to a single point. The owner
/// for (1,2) is required before the singleton bound can be published.
#[test]
fn cold_scalar_point() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let point = selected(pt!(1, 2), pt!(1, 2), &policy);
        let query = || algebraic_chord_endpoint_bounds_refined(&point, 0, &policy);
        let bounds = crate::test_support::decided(query());
        assert_eq!(bounds.min(), &pt!(1, 2));
        assert_eq!(bounds.min(), bounds.max());
        assert_eq!(
            Point2::refuse_storage(0, query),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(crate::test_support::decided(query()), bounds);
    }
}

/// Cancellation during a power-basis reservation must stop the outer
/// chart operation even when the remaining arithmetic is rational.
#[test]
fn cold_chart_cancellation() {
    use crate::{CancellationToken, PredicatePolicy, WorkBudget, WorkKind};
    for skip in 0..6 {
        let curve = crate::Curve2::from_retained_fragment(
            crate::BezierSplitFragment2::AlgebraicChord(diagonal(&CurveContext::STRICT)),
        )
        .unwrap();
        let token = CancellationToken::new();
        let attempt = crate::evaluate_with_cancellable_budget(
            PredicatePolicy::STRICT,
            WorkBudget::UNLIMITED,
            &token,
            || {
                let result = storage::interrupt_workspace_for::<Real, _>(
                    2,
                    skip,
                    Some(token.clone()),
                    || curve.scalar_chart(),
                );
                let Err(crate::ExactCurveError::Blocked(blocker)) = result else {
                    panic!("cancelled chart was published")
                };
                assert_eq!(blocker.operation(), crate::CurveOperation2::NativeTopology);
                assert_eq!(blocker.reason(), UncertaintyReason::BudgetExhausted);
            },
        );
        assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
        assert!(curve.scalar_chart().is_ok());
    }
}

/// A cached diagonal and a represented chord both have usable lines.
/// Neither may bypass a denied scope. Distinct parallel equations
/// still decline the joint certificate on a live scope.
#[test]
fn cold_support_denial() {
    use crate::test_support::{after_denial, check_rational_dispatch, decided_ok};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let chord = diagonal(&policy);
        let native = decided_ok(BezierAlgebraicChord2::try_new(
            pt!(0, 0).into(),
            pt!(4, 3).into(),
            &policy,
        ));
        let support = || chord.support_line(&policy).unwrap().unwrap();
        let line = support();
        after_denial(|| {
            for candidate in [&native, &chord] {
                assert_eq!(
                    candidate.support_line(&policy).unwrap_err(),
                    CurveError::UncertainFiniteCurveProjection {
                        reason: UncertaintyReason::BudgetExhausted
                    }
                );
                assert_eq!(
                    candidate.collinearity_support(&policy).unwrap_err(),
                    CurveError::UncertainFiniteCurveProjection {
                        reason: UncertaintyReason::BudgetExhausted
                    }
                );
            }
        });
        assert_eq!(check_rational_dispatch((0, 4), support), line);
        let shifted = selected(pt!(8, 7), pt!(12, 10), &policy);
        assert!(
            strict_common_retained_line_coefficients(chord.start(), &shifted)
                .unwrap()
                .is_none()
        );
    }
}

/// A public chart must store the endpoints of its enclosing affine
/// interval even when both input equations and their bounds are warm.
#[test]
fn cold_chart_points() {
    let curve = crate::Curve2::from_retained_fragment(crate::BezierSplitFragment2::AlgebraicChord(
        diagonal(&CurveContext::STRICT),
    ))
    .unwrap();
    let query = || curve.scalar_chart();
    assert!(query().is_ok());
    // 34 points in support recovery, then 32 for the finite chord bounds.
    for skip in [32, 33, 66, 67] {
        crate::test_support::assert_storage_blocker(
            Point2::refuse_storage(skip, query),
            crate::CurveOperation2::NativeTopology,
        );
        assert!(query().is_ok());
    }
}

/// An unmarked horizontal chord needs a strict comparison of heights.
/// A refused power row must stop the side query before any fallback.
#[test]
fn cold_axis_side() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for skip in 0..3 {
            let chord = BezierAlgebraicChord2::from_certified_monotone_axis_endpoints(
                selected(pt!(0, 7), pt!(4, 7), &policy),
                pt!(8, 7).into(),
                Axis2::X,
                true,
                &policy,
            )
            .unwrap();
            let point = pt!(5, 8).into();
            let query = || chord.certified_tangent_side(&point, &policy);
            assert_eq!(
                storage::interrupt_workspace_for::<Real, _>(2, skip, None, query),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(
                query(),
                Classification::Decided(crate::classify::LineSide::Left)
            );
            let observed = crate::test_support::check_rational_dispatch((0, 4), || {
                crate::evaluate_under(policy.predicate_policy(), query)
            });
            assert_eq!(
                observed.certified().unwrap(),
                Classification::Decided(crate::classify::LineSide::Left)
            );
        }
    }
}

/// Native endpoint recovery needs an owned Cartesian pair even when
/// the source map is constant at an irrational parameter.
#[test]
fn cold_native_pair() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let start = selected(pt!(4, 7), pt!(4, 7), &policy);
        let query = || crate::bezier_region::retained_native_line_point(&start, &policy);
        let refused = crate::policy::classify_resource_errors(Point2::refuse_storage(0, query));
        assert_eq!(
            refused.unwrap(),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        let point = crate::test_support::decided_ok(query());
        assert_eq!(point.y(), &r!(7));
        let fillet =
            || crate::curve::represented_fillet_point(&start, crate::CurveFamily2::CircularArc);
        crate::test_support::assert_storage_blocker(
            Point2::refuse_storage(0, fillet),
            crate::CurveOperation2::Fillet,
        );
        assert_eq!(fillet().unwrap().as_ref(), Some(&point));
        assert_eq!(point.x(), &r!(4));
    }
}

/// The initial direction probe precedes support reconstruction. Refusing
/// it must not allow a fresh support proof to publish an interior point.
#[test]
fn cold_axis_representative() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let chord = diagonal(&policy);
        let query = || chord.representative_point(&policy);
        let refused = crate::policy::classify_resource_errors(storage::refuse_workspace_for::<
            Real,
            _,
        >(2, query));
        assert!(
            matches!(
                &refused,
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ),
            "{refused:?}"
        );
        let point = crate::test_support::decided_ok(query());
        let p = point.coordinates().unwrap();
        assert_eq!(r!(3) * p.x(), r!(4) * p.y());
        assert_eq!(
            compare_reals(p.x(), &r!(3), &policy),
            Some(std::cmp::Ordering::Greater)
        );
        assert_eq!(
            compare_reals(p.x(), &r!(10), &policy),
            Some(std::cmp::Ordering::Less)
        );
    }
}

/// The parent support is horizontal but carries no cached direction.
/// The child's rational endpoints must not mask refusal on the parent.
#[test]
fn cold_axis_parent() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let parent = BezierAlgebraicChord2::from_certified_monotone_axis_endpoints(
            selected(pt!(0, 7), pt!(4, 7), &policy),
            pt!(8, 7).into(),
            Axis2::X,
            true,
            &policy,
        )
        .unwrap();
        let child = parent
            .chord_between_certified_ordered_support_points(
                pt!(5, 7).into(),
                pt!(6, 7).into(),
                &policy,
            )
            .unwrap();
        let query = || child.axis_direction(&policy);
        let refused = crate::policy::classify_resource_errors(storage::refuse_workspace_for::<
            Real,
            _,
        >(2, query));
        assert!(
            matches!(
                refused,
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ),
            "{refused:?}"
        );
        assert_eq!(
            crate::test_support::decided_ok(query()),
            Some(BezierAlgebraicChordAxisDirection2::PositiveX)
        );
    }
}

mod interior;
