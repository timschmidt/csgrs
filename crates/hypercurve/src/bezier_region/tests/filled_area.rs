//! Direct area queries on authored loops before arrangement normalization.

use super::*;
use crate::storage::{interrupt_workspace_for, refuse_workspace_for};
use crate::test_support::{after_denial, assert_storage_blocker};

/// Traverse a 2 by 2 square the requested positive number of times.
/// Keep each copy structurally identical so the shortest period is four.
fn wound_square(count: usize, clockwise: bool, rule: FillRule) -> CurveRegion2 {
    let square = single_quadratic_loop_region(clockwise);
    let fragments = square.boundary_loops()[0].fragments();
    let boundary = CurveRegionBoundaryLoop2::new(
        fragments.iter().cycle().take(count * 4).cloned().collect(),
        &CurveContext::STRICT,
    )
    .unwrap();
    let side = if clockwise {
        CurveBoundaryInteriorSide2::Right
    } else {
        CurveBoundaryInteriorSide2::Left
    };
    CurveRegion2::try_new_with_loop_topology(
        vec![boundary],
        vec![CurveRegionLoopRole::Material],
        vec![rule],
        vec![side],
    )
    .unwrap()
}

/// Every lap contributes signed area, but a filled point contributes
/// once under nonzero winding and only on odd lap counts under parity.
#[test]
fn signed_and_filled_multiplicity() {
    for clockwise in [false, true] {
        for rule in [FillRule::NonZero, FillRule::EvenOdd] {
            for laps in [1, 2, 3, 4] {
                let region = wound_square(laps, clockwise, rule);
                let area = if rule == FillRule::EvenOdd && laps % 2 == 0 {
                    0
                } else {
                    4
                };
                let signed = if clockwise { -4 } else { 4 } * laps as i32;
                for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
                    crate::evaluate_under(policy.predicate_policy(), || {
                        assert_eq!(region.signed_area().unwrap(), Some(Real::from(signed)));
                        assert_eq!(region.filled_area().unwrap(), Some(Real::from(area)));
                        assert_eq!(
                            region.classify_point(&p(1, 1).into()).unwrap(),
                            if area == 0 {
                                RegionPointLocation::Outside
                            } else {
                                RegionPointLocation::Inside
                            }
                        );
                    })
                    .certified()
                    .unwrap();
                }
            }
        }
    }
}

/// Refuse one row or cancel while reserving it. Even parity must
/// establish simplicity before returning zero. Neither failed attempt
/// may poison a later query on this same region.
fn retry_row<T>(slots: usize, skip: usize) {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (rule, area) in [(FillRule::EvenOdd, 0), (FillRule::NonZero, 4)] {
            let region = wound_square(2, false, rule);
            let query = || region.filled_area();
            crate::evaluate_under(policy.predicate_policy(), || {
                assert_storage_blocker(
                    interrupt_workspace_for::<T, _>(slots, skip, None, query),
                    CurveOperation2::Classification,
                );
            })
            .certified()
            .unwrap();
            let token = crate::CancellationToken::new();
            let attempt = crate::evaluate_with_cancellable_budget(
                policy.predicate_policy(),
                crate::WorkBudget::UNLIMITED,
                &token,
                || {
                    let result =
                        interrupt_workspace_for::<T, _>(slots, skip, Some(token.clone()), query);
                    assert!(matches!(
                        result,
                        Err(ExactCurveError::Blocked(b))
                            if b.operation() == CurveOperation2::Classification
                                && b.reason() == UncertaintyReason::BudgetExhausted
                    ));
                },
            );
            assert_eq!(
                attempt.result.unwrap_err().kind(),
                crate::WorkKind::Cancellation
            );
            assert_eq!(
                crate::evaluate_under(policy.predicate_policy(), query)
                    .certified()
                    .unwrap()
                    .unwrap(),
                Some(Real::from(area))
            );
        }
    }
}

/// The per-loop magnitudes must be reserved before integrating the first edge.
#[test]
fn magnitude_storage() {
    retry_row::<Real>(1, 0);
}

/// Both the independent period copy and its canonicalized row must be fallible.
#[test]
fn period_storage() {
    retry_row::<BezierSplitFragment2>(4, 0);
    retry_row::<BezierSplitFragment2>(4, 1);
}

/// The path used to prove simplicity contains exactly one lap.
#[test]
fn simplicity_storage() {
    retry_row::<Curve2>(4, 0);
}

/// Projecting the bottom edge needs three affine controls. A refusal
/// here cannot disprove simplicity or invalidate the line representation.
#[test]
fn retained_projection_reason() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = RationalBezier2::from_homogeneous_controls(
            [0, 2, 4]
                .map(|x| crate::HomogeneousControl2::new(x.into(), Real::zero(), Real::one()))
                .into(),
        )
        .unwrap();
        let bottom = BezierSplitFragment2::RetainedBezier {
            source_curve: BezierSubcurve2::Rational(source),
            reversed: false,
            start: BezierParameter2::Exact(Real::zero()),
            end: BezierParameter2::Exact(q(1, 2)),
            start_image: None,
            end_image: None,
        };
        let square = single_quadratic_loop_region(false);
        let mut pieces = square.boundary_loops()[0].fragments().to_vec();
        pieces[0] = bottom;
        let boundary = CurveRegionBoundaryLoop2::new(pieces, &policy).unwrap();
        let query = || represented_boundary_loop_is_simple(&boundary, &policy).unwrap();
        assert_eq!(
            refuse_workspace_for::<Point2, _>(3, query),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        after_denial(|| {
            assert_eq!(
                query(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            )
        });
        assert_eq!(query(), Classification::Decided(true));
        let region = CurveRegion2::new(vec![boundary]).unwrap();
        assert_eq!(
            crate::evaluate_under(policy.predicate_policy(), || region.filled_area())
                .certified()
                .unwrap()
                .unwrap(),
            Some(4.into())
        );
    }
}

/// Each source edge overlaps itself in the simplicity report.
/// Losing its first evidence row must also block even parity.
#[test]
fn simplicity_overlap_storage() {
    retry_row::<crate::CurvePathIntersectionOverlap2>(1, 0);
}
