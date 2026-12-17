//! Retained Boolean line-run reconstruction under denied and renewed work.

use super::certified_successor_tests::square_region;
use super::*;
use crate::Point2;
use crate::test_support::{after_denial, decided_ok};

/// Represent a horizontal traversal as either a retained chord or an affine quadratic.
fn piece(a: i32, b: i32, retained: bool) -> BezierSplitFragment2 {
    let start = Point2::from_values(a, 0);
    let end = Point2::from_values(b, 0);
    if retained {
        BezierSplitFragment2::AlgebraicChord(decided_ok(crate::BezierAlgebraicChord2::try_new(
            start.into(),
            end.into(),
            &CurveContext::STRICT,
        )))
    } else {
        BezierSplitFragment2::Materialized {
            start: BezierParameter2::Exact(Real::zero()),
            end: BezierParameter2::Exact(Real::one()),
            curve: BezierSubcurve2::Quadratic(QuadraticBezier2::from_line_segment(
                crate::LineSeg2::try_new(start, end).unwrap(),
            )),
        }
    }
}

/// A denied attempt must report a Boolean blocker even for optional compaction.
#[track_caller]
fn expect_refusal<T>(query: impl FnOnce() -> ExactCurveResult<T>) {
    after_denial(|| {
        assert!(
            matches!(query(),Err(ExactCurveError::Blocked(blocker)) if blocker.operation()==CurveOperation2::Boolean && blocker.reason()==UncertaintyReason::BudgetExhausted)
        )
    });
}

/// The join is at x=1. Retry must emit the complete line from 0 to 3.
fn check_join(retained: bool) {
    let region = square_region(0, 0, 3, 3);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let context = CurveRegionBooleanContext::try_new_unary(&region, &policy).unwrap();
        let first = piece(0, 1, retained);
        let second = piece(1, 3, retained);
        let query = || context.merge_certified_boolean_line_fragments(&first, &second);
        expect_refusal(query);
        let merged = query().unwrap().unwrap();
        let line = decided_ok(crate::bezier_region::retained_line_fragment_segment(
            &merged, &policy,
        ));
        assert_eq!(line.start(), &pt!(0, 0));
        assert_eq!(line.end(), &pt!(3, 0));
        assert!(
            context
                .merge_certified_boolean_line_fragments(&first, &piece(1, 0, retained))
                .unwrap()
                .is_none()
        );
    }
}

/// A denied cross sign cannot certify a decision to keep separate chords.
#[test]
fn retained_join() {
    check_join(true);
}

/// Materialized line recognition must obey the same budget as retained joins.
#[test]
fn materialized_join() {
    check_join(false);
}

/// A square has no forward collinear neighbors. A refused pass cannot
/// publish the original square as if it had checked every junction.
#[test]
fn coalescing() {
    let region = square_region(0, 0, 3, 3);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let context = CurveRegionBooleanContext::try_new_unary(&region, &policy).unwrap();
        let query = || context.coalesce_certified_boolean_line_runs(region.clone());
        expect_refusal(query);
        let replay = query().unwrap();
        assert_eq!(replay.len(), 1);
        assert_eq!(replay.boundary_loops()[0].len(), 4);
    }
}

/// A resource blocker cannot authorize the optional line-image fallback.
/// The next pass still owns all four edges.
#[test]
fn image_compaction() {
    let region = square_region(0, 0, 3, 3);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let context = CurveRegionBooleanContext::try_new_unary(&region, &policy).unwrap();
        let query = || context.compact_line_image_result_or_retain(region.clone());
        expect_refusal(query);
        let replay = query().unwrap();
        assert_eq!(replay.len(), 1);
        assert_eq!(replay.boundary_loops()[0].len(), 4);
    }
}

/// Only an ordinary geometric decline can defer a line decision.
/// Preserve both resource reasons even outside a work scope.
#[test]
fn optional_line_evidence() {
    let decide = CurveRegionBooleanContext::optional_line_predicate::<bool>;
    assert_eq!(decide(Classification::Decided(false)).unwrap(), Some(false));
    assert_eq!(
        decide(Classification::Uncertain(UncertaintyReason::Unsupported)).unwrap(),
        None
    );
    for reason in [
        UncertaintyReason::BudgetExhausted,
        UncertaintyReason::StorageUnavailable,
    ] {
        assert!(
            matches!(decide(Classification::Uncertain(reason)),Err(ExactCurveError::Blocked(blocker)) if blocker.reason()==reason && blocker.operation()==CurveOperation2::Boolean)
        );
    }
    expect_refusal(|| decide(Classification::Decided(true)));
}
