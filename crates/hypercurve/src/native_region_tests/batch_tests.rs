//! Batch preparation and output belong to the whole call. Check both
//! paths on the same warmed square and retry without rebuilding the input.

use super::{p, rectangle, region};
use crate::bezier_offset::{matching_rows, refuse_matching_row};
use crate::storage::{interrupt_workspace_for, refuse_workspace_for};
use crate::test_support::{after_denial, assert_storage_blocker};
use crate::{
    Aabb2, CancellationToken, Classification, ContourPointLocation, CurveOperation2, CurvePoint2,
    ExactCurveError, ExactCurveResult, PredicatePolicy, RegionPointLocation, UncertaintyReason,
    WorkBudget, WorkKind,
};

/// The four edges need a shared box table. Deny that table and the
/// final row separately. Neither path should allocate a parallel list
/// of classifications, even to repeat a preparation error.
fn check_output<L, T: std::fmt::Debug + PartialEq>(
    query: impl Fn() -> ExactCurveResult<Vec<T>>,
    empty: impl Fn() -> ExactCurveResult<Vec<T>>,
    expected: Vec<T>,
) {
    let operation = CurveOperation2::Classification;
    let len = expected.len();
    assert_eq!(query().unwrap(), expected);
    let intermediate = matching_rows::<Classification<L>>(len, || {
        assert_eq!(query().unwrap(), expected);
        assert_storage_blocker(
            refuse_workspace_for::<Option<Aabb2>, _>(4, &query),
            operation,
        );
    });
    assert_eq!(intermediate, 0);
    assert_storage_blocker(refuse_matching_row::<T, _>(len, 0, &query), operation);
    let blocked =
        ExactCurveError::blocked_unattributed(operation, UncertaintyReason::BudgetExhausted);
    after_denial(|| {
        assert_eq!(query(), Err(blocked.clone()));
        assert_eq!(empty(), Err(blocked.clone()));
    });
    let token = CancellationToken::new();
    let run =
        hypersolve::work_budget::with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            assert_eq!(
                interrupt_workspace_for::<T, _>(len, 0, Some(token.clone()), &query),
                Err(blocked)
            );
        });
    assert_eq!(run.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert_eq!(query().unwrap(), expected);
    assert!(empty().unwrap().is_empty());
}

/// The center of the square belongs to its material. Use the original
/// 37 copies to distinguish output storage from four-edge index rows.
#[test]
fn batch_output_refusal_and_retry() {
    let contour = rectangle(0, 0, 2, 2);
    let filled = region(vec![contour.clone()], vec![]);
    let points = vec![p(1, 1); 37];
    let queries = vec![CurvePoint2::from(points[0].clone()); 37];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let locate = |points: &[_]| {
            crate::evaluate_under(policy, || contour.classify_points(points))
                .certified()
                .unwrap()
        };
        let classify = |points: &[_]| {
            crate::evaluate_under(policy, || filled.classify_points(points))
                .certified()
                .unwrap()
        };
        check_output::<ContourPointLocation, _>(
            || locate(&points),
            || locate(&[]),
            vec![Ok(ContourPointLocation::Inside); 37],
        );
        check_output::<RegionPointLocation, _>(
            || classify(&queries),
            || classify(&[]),
            vec![RegionPointLocation::Inside; 37],
        );
    }
}

/// Repeating center, right edge and exterior in that order exercises
/// winding, boundary and early rejection. Preserve the native scan and
/// the region's additional conservative box tests under both policies.
#[cfg(feature = "dispatch-trace")]
#[test]
fn batch_dispatch() {
    use hyperreal::dispatch_trace;
    let contour = rectangle(0, 0, 2, 2);
    let filled = region(vec![contour.clone()], vec![]);
    let points: Vec<_> = [p(1, 1), p(2, 1), p(3, 1)]
        .into_iter()
        .cycle()
        .take(37)
        .collect();
    let queries: Vec<_> = points.iter().cloned().map(CurvePoint2::from).collect();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (native, boxes) in [(true, 113), (false, 163)] {
            dispatch_trace::reset();
            dispatch_trace::with_recording(|| {
                crate::evaluate_under(policy, || {
                    if native {
                        use ContourPointLocation::*;
                        let expected: Vec<_> = [Inside, Boundary, Outside]
                            .into_iter()
                            .cycle()
                            .take(37)
                            .map(Ok)
                            .collect();
                        assert_eq!(contour.classify_points(&points).unwrap(), expected);
                    } else {
                        use RegionPointLocation::*;
                        let expected: Vec<_> = [Inside, Boundary, Outside]
                            .into_iter()
                            .cycle()
                            .take(37)
                            .collect();
                        assert_eq!(filled.classify_points(&queries).unwrap(), expected);
                    }
                })
            })
            .certified()
            .unwrap();
            let trace = dispatch_trace::take_trace();
            assert_eq!(
                trace.path_count(
                    "hyperlimit",
                    "line2_orientation",
                    "exact-word-homogeneous-det2"
                ),
                12
            );
            assert_eq!(
                trace.path_count(
                    "hyperlimit",
                    "point_in_ordered_aabb2_coordinates",
                    "exact-rational"
                ),
                boxes
            );
        }
    }
}
