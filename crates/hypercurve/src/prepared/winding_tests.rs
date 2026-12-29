//! Cancellation inside a prepared scan must stop candidate processing.
//! Retain the full repeated-edge case and check reuse of its prepared index.

use super::*;
use crate::bezier_offset::matching_rows;
use crate::events::tests::rectangle;
use crate::storage::{interrupt_growth, interrupt_workspace_for, refuse_workspace_for};
use crate::test_support::{after_denial, decided, point as p};
use crate::{CancellationToken, WorkBudget, WorkKind};

/// Trace the same counterclockwise square a positive whole number of
/// times. Every lap adds one winding at (1,1) under the nonzero rule.
fn repeated_square(edges: usize) -> Contour2 {
    assert!(edges > 0 && edges.is_multiple_of(4));
    let square = rectangle(0, 0, 2, 2);
    Contour2::try_new(
        square
            .segments()
            .iter()
            .cycle()
            .take(edges)
            .cloned()
            .collect(),
    )
    .unwrap()
}

/// Cancel as the first ordinal arrives. A run of box misses, a
/// max-x suffix and an unpruned winding scan must all stop there.
#[test]
fn interrupted_candidate_scans() {
    let contour = repeated_square(4096);
    let inside = p(1, 1);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let view = decided(ContourQuery2::from_contour(&contour, &policy));
        for scan in [None, Some(false), Some(true)] {
            let token = CancellationToken::new();
            let mut visited = 0;
            let attempt = hypersolve::work_budget::with_cancellable_budget(
                WorkBudget::UNLIMITED,
                &token,
                || {
                    let indices = (0..contour.len()).inspect(|_| {
                        visited += 1;
                        token.cancel();
                    });
                    let stop = match scan {
                        None => prepared_point_on_contour_boundary_candidates(
                            &view, indices, &inside, &policy,
                        )
                        .map(|_| ()),
                        Some(check_max_x) => accumulate_prepared_contour_winding(
                            &view,
                            indices,
                            check_max_x,
                            &inside,
                            &policy,
                        )
                        .map(|_| ()),
                    };
                    assert_eq!(
                        stop,
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                },
            );
            assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
            assert_eq!(visited, 1);
        }
        let index = view.line_winding_index.as_ref().unwrap();
        after_denial(|| {
            // No rank can pass the first cut. Poll even if no line qualifies.
            assert_eq!(
                accumulate_indexed_line_winding(
                    &view,
                    index,
                    (contour.len(), 0, 0),
                    &inside,
                    &policy
                ),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(
            prepared_contour_winding_number_unchecked(&view, &inside, &policy),
            Classification::Decided(1024)
        );
        assert_eq!(
            view.classify_point(&inside, &policy),
            Classification::Decided(ContourPointLocation::Inside)
        );
    }
}

/// A stop on the direction row must precede the three rank allocations.
/// Compare against the prefix ending in a refused direction row on the
/// same target, where coordinate previews can share the ordinal layout.
#[test]
fn cancelled_directions_skip_rank_storage() {
    let contour = repeated_square(128);
    let n = contour.len();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let build = || ContourQuery2::from_contour(&contour, &policy);
        let prefix = matching_rows::<usize>(n, || {
            assert_eq!(
                refuse_workspace_for::<i8, _>(n, build),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
        });
        let token = CancellationToken::new();
        let attempt =
            hypersolve::work_budget::with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
                let stopped = matching_rows::<usize>(n, || {
                    assert_eq!(
                        interrupt_workspace_for::<i8, _>(n, 0, Some(token.clone()), build),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                });
                assert_eq!(stopped, prefix);
            });
        assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
        let complete = matching_rows::<usize>(n, || {
            let view = decided(build());
            let line = view.line_winding_index.as_ref().unwrap();
            for (rank, &source) in view
                .winding_segment_indices_by_max_x
                .as_deref()
                .unwrap()
                .iter()
                .enumerate()
            {
                assert_eq!(line.max_x_ranks[source], rank);
            }
        });
        assert_eq!(complete, prefix + 3);
        // Three coordinate orders, the interval permutation and its
        // subtree maxima. Each of the four sorts also reserves f64 keys.
        assert_eq!(
            prefix,
            5 + 4 * usize::from(
                std::alloc::Layout::new::<f64>() == std::alloc::Layout::new::<usize>()
            )
        );
    }
}

/// Interrupt the first growth for the repeated vertex. The interval
/// traversal should test just the first surviving box. Reusing the
/// same index must still find the shared vertex on every lap's support.
#[test]
fn interrupted_interval_walk() {
    let vertex = p(0, 0);
    for n in [128, 4096] {
        let contour = repeated_square(n);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let view = decided(ContourQuery2::from_contour(&contour, &policy));
            let query = || view.classify_point(&vertex, &policy);
            let token = CancellationToken::new();
            let attempt = hypersolve::work_budget::with_cancellable_budget(
                WorkBudget::UNLIMITED,
                &token,
                || {
                    let stop = || interrupt_growth::<usize, _>(0, Some(token.clone()), query);
                    #[cfg(feature = "dispatch-trace")]
                    let result = {
                        use hyperreal::dispatch_trace;
                        dispatch_trace::reset();
                        let out = dispatch_trace::with_recording(stop);
                        let trace = dispatch_trace::take_trace();
                        assert_eq!(
                            trace.path_count(
                                "hyperlimit",
                                "ordered_aabb2s_intersect_coordinates",
                                "exact-rational"
                            ),
                            1
                        );
                        out
                    };
                    #[cfg(not(feature = "dispatch-trace"))]
                    let result = stop();
                    assert_eq!(
                        result,
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                },
            );
            assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
            assert_eq!(
                query(),
                Classification::Decided(ContourPointLocation::Boundary)
            );
        }
    }
}

/// Check dispatch on both sides of each index threshold. The square
/// center has positive winding, the origin is a repeated vertex and
/// x=3 lies beyond every edge.
#[test]
#[cfg(feature = "dispatch-trace")]
fn winding_dispatch() {
    use ContourPointLocation::*;
    use hyperreal::dispatch_trace;
    let points = [p(1, 1), p(0, 0), p(3, 1)];
    for (n, boxes, hits) in [(4, 0, 8), (8, 0, 12), (128, 178, 4), (4096, 5634, 4)] {
        let contour = repeated_square(n);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            dispatch_trace::reset();
            let result = dispatch_trace::with_recording(|| {
                crate::evaluate_under(policy.predicate_policy(), || {
                    contour.classify_points(&points)
                })
            });
            let trace = dispatch_trace::take_trace();
            assert_eq!(
                result.certified().unwrap().unwrap(),
                [Ok(Inside), Ok(Boundary), Ok(Outside)]
            );
            assert_eq!(
                trace.path_count(
                    "hyperlimit",
                    "ordered_aabb2s_intersect_coordinates",
                    "exact-rational"
                ),
                boxes
            );
            assert_eq!(
                trace.path_count(
                    "hyperlimit",
                    "point_in_ordered_aabb2_coordinates",
                    "exact-rational"
                ),
                hits
            );
            assert_eq!(
                trace.path_count(
                    "hyperlimit",
                    "line2_orientation",
                    "exact-word-homogeneous-det2"
                ),
                1
            );
        }
    }
}
