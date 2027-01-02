//! Native queries must discard partial index rows and retain the source for retry.

use super::tests::{rectangle, star};
use super::*;
use crate::storage::with_refused_workspace;
use crate::{ContourPointLocation, CurveOperation2, ExactCurveError};

/// An index or event buffer belongs to the operation as a whole.
fn refused(operation: CurveOperation2) -> ExactCurveError {
    ExactCurveError::blocked_unattributed(operation, UncertaintyReason::StorageUnavailable)
}

/// The vertex at (100,0) belongs to two closed edge boxes. The center
/// lies to the left of each directed edge. The exterior witness misses the ring.
#[test]
fn winding_tables_reject_refusal() {
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        // Segment boxes and predicates, three coordinate orders with previews,
        // three inverse ranks and directions. The interval tree adds three.
        for (edges, rows) in [(8, 12), (128, 15)] {
            let ring = star(edges, (0., 0.), (100., 100.), 0.);
            let points = [pt!(100, 0), pt!(0, 0), pt!(200, 0)];
            let batch = || ring.classify_points(&points);
            crate::evaluate_under(ctx.predicate_policy(), || {
                for skip in 0..rows {
                    assert_eq!(
                        with_refused_workspace(edges, skip, batch),
                        Err(refused(CurveOperation2::Classification))
                    );
                }
                assert_eq!(
                    batch().unwrap(),
                    [
                        Ok(ContourPointLocation::Boundary),
                        Ok(ContourPointLocation::Inside),
                        Ok(ContourPointLocation::Outside)
                    ]
                );
            })
            .certified()
            .unwrap();
        }
    }
}

/// No partial set of crossings may reach a caller or a later segment
/// sort. The bottom and right edges meet the left and top edges respectively.
#[test]
fn crossing_event_rows_reject_refusal() {
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let a = rectangle(0, 0, 4, 4);
        let b = rectangle(2, -1, 6, 2);
        let pair = || a.intersect_contour(&b);
        crate::evaluate_under(ctx.predicate_policy(), || {
            assert_eq!(
                with_refused_workspace(1, 0, pair).unwrap_err(),
                refused(CurveOperation2::Intersection)
            );
            let events = pair().unwrap();
            assert_eq!(events.len(), 2);
            for (i, j, point) in [(0, 3, pt!(2, 0)), (1, 2, pt!(4, 2))] {
                let select = || events.sorted_events_for_segment(ContourOperand::First, i);
                // Only the returned reference needs a row for a singleton.
                assert_eq!(
                    with_refused_workspace(1, 0, select).unwrap_err(),
                    refused(CurveOperation2::Arrangement)
                );
                assert_eq!(
                    crate::bezier_offset::matching_rows::<&ContourIntersection>(1, || {
                        std::hint::black_box(select().unwrap());
                    }),
                    1
                );
                let selected = select().unwrap();
                assert!(matches!(
                    &selected[..],
                    [ContourIntersection::Point(hit)]
                        if hit.b_segment_index == j && hit.point == point
                ));
            }
        })
        .certified()
        .unwrap();
    }
}

/// A narrow cutter intersects the same edge twice. Both the first
/// parameter row and the final two references must be fallible. Preserve
/// ascending local order even when the collector encounters x = 3 first.
#[test]
fn second_crossing_requires_sort_and_result_rows() {
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let a = rectangle(0, 0, 4, 4);
        let b = rectangle(1, -1, 3, 1);
        crate::evaluate_under(ctx.predicate_policy(), || {
            let events = a.intersect_contour(&b).unwrap();
            let select = || events.sorted_events_for_segment(ContourOperand::First, 0);
            for count in [1, 2] {
                assert_eq!(
                    with_refused_workspace(count, 0, select).unwrap_err(),
                    refused(CurveOperation2::Arrangement)
                );
            }
            let selected = select().unwrap();
            assert_eq!(selected.len(), 2);
            for (event, x) in selected.into_iter().zip([1, 3]) {
                assert!(matches!(
                    event,
                    ContourIntersection::Point(hit) if hit.point==Point2::from_values(x,0)
                ));
            }
        })
        .certified()
        .unwrap();
    }
}

/// On the retained binary path, reject the first candidate allocation
/// and the final exact event row independently after warming both caches.
#[test]
fn retained_crossing_rows_reject_refusal() {
    let a = star(64, (0., 0.), (100., 72.), 0.);
    let b = star(64, (18., 7.), (96., 68.), std::f64::consts::PI / 64.);
    let query = || a.intersect_contour(&b);
    let events = query().unwrap();
    assert!((1..64).contains(&events.len()));
    for count in [64, events.len()] {
        assert_eq!(
            with_refused_workspace(count, 0, query).unwrap_err(),
            refused(CurveOperation2::Intersection)
        );
    }
    assert_eq!(query().unwrap(), events);
}

/// The indexed boundary lookup needs its own candidate row. A refusal
/// affects that point, while a later point still has a valid prepared index.
#[test]
fn boundary_candidate_growth_preserves_position() {
    let a = star(128, (0., 0.), (100., 100.), 0.);
    let points = [pt!(100, 0), pt!(0, 0)];
    let batch = || a.classify_points(&points).unwrap();
    assert_eq!(
        with_refused_workspace(1, 0, batch),
        [
            Err(refused(CurveOperation2::Classification)),
            Ok(ContourPointLocation::Inside)
        ]
    );
    assert_eq!(
        batch(),
        [
            Ok(ContourPointLocation::Boundary),
            Ok(ContourPointLocation::Inside)
        ]
    );
}

/// A null allocation must drop the moved value exactly once. Exercise
/// actual allocator refusal independently of the reservation hook.
#[test]
fn standard_box_refusal_releases_owner() {
    use std::sync::Arc;
    let owner = Arc::new(7_u32);
    let attempt = || crate::storage::boxed(owner.clone());
    let result = crate::bezier_offset::refuse_matching_row::<Arc<u32>, _>(1, 0, attempt);
    assert_eq!(
        result,
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(Arc::strong_count(&owner), 1);
    let stored = crate::test_support::decided(attempt());
    assert!(Arc::ptr_eq(&stored, &owner));
    assert_eq!(Arc::strong_count(&owner), 2);
    drop(stored);
    assert_eq!(Arc::strong_count(&owner), 1);
    assert!(crate::test_support::decided(crate::storage::boxed([(); 0])).is_empty());
}

/// Four identical directed edges have four full overlaps and eight
/// point contacts. Refuse an overlap owner and later event growth after
/// part of the first operand has already contributed.
#[test]
fn coincident_edges_require_box_and_growth() {
    let square = rectangle(0, 0, 4, 4);
    let pair = || square.intersect_contour(&square);
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        crate::evaluate_under(ctx.predicate_policy(), || {
            for skip in 0..6 {
                assert_eq!(
                    with_refused_workspace(1, skip, pair).unwrap_err(),
                    refused(CurveOperation2::Intersection)
                );
            }
            let events = pair().unwrap();
            assert_eq!(events.len(), 12);
            assert_eq!(events.overlap_event_count(), 4);
            assert_eq!(events.point_event_count(), 8);
            for i in 0..4 {
                let row = events
                    .sorted_events_for_segment(ContourOperand::First, i)
                    .unwrap();
                assert_eq!(row.len(), 3);
                assert!(row.iter().any(|event| matches!(
                    event,
                    ContourIntersection::Overlap(hit)
                        if hit.b_segment_index == i && hit.segment == square.segments()[i]
                )));
            }
        })
        .certified()
        .unwrap();
    }
}

/// Two rows of closed boxes have one corner contact per source box.
/// Refuse each permutation, preview, cut, rank and candidate table
/// before the first visit. The sparse case instead needs a subtree row.
#[test]
fn sweep_tables_fail_before_visiting() {
    use super::tests::bbox;
    use crate::test_support::decided_ok;
    for (count, rows) in [(16, 3), (64, 9), (128, 4)] {
        let boxes: Vec<_> = (0..count as i32)
            .map(|i| Some(bbox(3 * i, 0, 3 * i + 1, 1)))
            .collect();
        let other: Vec<_> = (0..count as i32)
            .map(|i| Some(bbox(3 * i + 1, 1, 3 * i + 2, 2)))
            .collect();
        for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let scan = |seen: &mut Vec<_>| {
                visit_aabb_pair_candidates(
                    &boxes,
                    &other,
                    count,
                    count,
                    None,
                    &ctx,
                    |i, j, proved| {
                        seen.push((i, j, proved));
                        Ok::<_, CurveError>(())
                    },
                )
            };
            for skip in 0..rows {
                let mut seen = Vec::new();
                assert_eq!(
                    with_refused_workspace(count, skip, || scan(&mut seen)).unwrap(),
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                );
                assert!(seen.is_empty());
            }
            let mut seen = Vec::new();
            assert_eq!(decided_ok(scan(&mut seen)), PairVisit::Complete);
            assert_eq!(
                seen,
                (0..count).map(|i| (i, i, count == 64)).collect::<Vec<_>>()
            );
        }
    }
}

/// Cancel after the first visitor or on the final candidate reservation.
/// Neither interruption may visit a later row or return a scan request.
#[test]
fn sweep_cancellation_stops_the_visitor() {
    use crate::{CancellationToken, WorkBudget, WorkKind};
    let ctx = CurveContext::STRICT;
    let boxes = vec![Some(super::tests::bbox(0, 0, 1, 1)); 16];
    for during_visit in [false, true] {
        let token = CancellationToken::new();
        let mut seen = 0;
        let report = crate::evaluate_with_cancellable_budget(
            ctx.predicate_policy(),
            WorkBudget::UNLIMITED,
            &token,
            || {
                let mut scan = || {
                    visit_aabb_pair_candidates(&boxes, &boxes, 16, 16, None, &ctx, |_, _, _| {
                        seen += 1;
                        token.cancel();
                        Ok::<_, CurveError>(())
                    })
                };
                let stop = if during_visit {
                    scan()
                } else {
                    crate::storage::interrupt_workspace(16, 2, Some(token.clone()), scan)
                };
                assert_eq!(
                    stop.unwrap(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            },
        );
        assert_eq!(report.result.unwrap_err().kind(), WorkKind::Cancellation);
        assert_eq!(seen, usize::from(during_visit));
    }
}

/// An exhausted primitive cannot be retained as a geometric diagnostic.
#[test]
fn blocked_relation_discards_event() {
    let ring = rectangle(0, 0, 4, 4);
    let mut events = Vec::new();
    for reason in [
        UncertaintyReason::StorageUnavailable,
        UncertaintyReason::BudgetExhausted,
    ] {
        let result = append_segment_relation_events(
            &mut events,
            0,
            1,
            &ring.segments()[0],
            &ring.segments()[1],
            SegmentIntersection::LineLine(LineLineIntersection::Uncertain { reason }),
            &CurveContext::STRICT,
        );
        assert!(matches!(
            result,
            Err(CurveError::Blocked { reason: blocked })
                if blocked == reason
        ));
        assert!(events.is_empty());
    }
}

/// The indexed lookup prunes subtrees but must retain the same center,
/// vertex and exterior decisions on repeated calls in either policy.
#[test]
#[cfg(feature = "dispatch-trace")]
fn winding_index_preserves_dispatch() {
    use hyperreal::dispatch_trace;
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let ring = star(128, (0., 0.), (100., 100.), 0.);
        let points = [pt!(100, 0), pt!(0, 0), pt!(200, 0)];
        for _ in 0..2 {
            dispatch_trace::reset();
            let out = dispatch_trace::with_recording(|| {
                crate::evaluate_under(ctx.predicate_policy(), || ring.classify_points(&points))
            });
            let trace = dispatch_trace::take_trace();
            assert_eq!(
                out.certified().unwrap().unwrap(),
                [
                    Ok(ContourPointLocation::Boundary),
                    Ok(ContourPointLocation::Inside),
                    Ok(ContourPointLocation::Outside)
                ]
            );
            assert_eq!(
                trace.path_count(
                    "hyperlimit",
                    "point_in_ordered_aabb2_coordinates",
                    "exact-rational"
                ),
                4
            );
            assert_eq!(
                trace.path_count(
                    "hyperlimit",
                    "ordered_aabb2s_intersect_coordinates",
                    "exact-rational"
                ),
                14
            );
        }
    }
}

/// A bow tie crosses once away from the joins. The first temporary
/// event is a join, the second is the crossing, and the third reservation
/// retains it. Refusing any of those buffers must stop collection.
#[test]
fn self_events_need_temporary_and_retained_rows() {
    let ring = Contour2::from_bulge_vertices(
        &[(0, 0), (4, 4), (0, 4), (4, 0)]
            .map(|(x, y)| crate::BulgeVertex2::new(Point2::from_values(x, y), Real::zero())),
    )
    .unwrap();
    let query = || ring.intersect_self();
    for skip in 0..3 {
        assert_eq!(
            with_refused_workspace(1, skip, query).unwrap_err(),
            refused(CurveOperation2::Intersection)
        );
    }
    let events = query().unwrap();
    assert!(matches!(
        events.events(),
        [ContourIntersection::Point(hit)]
            if hit.a_segment_index == 0 && hit.b_segment_index == 2 && hit.point == pt!(2, 2)
    ));
}

/// An unaddressable index of unknown boxes must fail before iterating
/// the missing suffix. A short suffix remains eligible in source order.
#[test]
fn unknown_index_checks_layout_before_traversal() {
    let ctx = CurveContext::STRICT;
    assert_eq!(
        SegmentAabbXIndex::try_new(&[], usize::MAX, &ctx),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    let index = crate::test_support::decided(SegmentAabbXIndex::try_new(&[], 3, &ctx)).unwrap();
    let query = || index.collect_overlapping(&[], &super::tests::bbox(1, 2, 3, 4), &ctx);
    assert_eq!(
        with_refused_workspace(3, 0, query),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(query(), Classification::Decided(vec![0, 1, 2]));
}

/// Cancelling the dense cut table leaves no permission to allocate
/// ranks or visit a pair. Retrying the same boxes visits every pair once.
#[test]
fn dense_sweep_cancels_before_rank_rows() {
    use crate::storage::interrupt_workspace_for;
    use crate::{CancellationToken, WorkBudget, WorkKind};
    /// Above the rank threshold, below the interval-tree threshold.
    const COUNT: usize = 67;
    let boxes = vec![Some(super::tests::bbox(0, 0, 1, 1)); COUNT];
    let scan = |visits: &mut usize| {
        visit_aabb_pair_candidates(
            &boxes,
            &boxes,
            COUNT,
            COUNT,
            None,
            &CurveContext::STRICT,
            |i, j, proved| {
                assert!(proved);
                assert_eq!(*visits, i * COUNT + j);
                *visits += 1;
                Ok::<_, CurveError>(())
            },
        )
        .unwrap()
    };
    let token = CancellationToken::new();
    let mut visits = 0;
    let report = crate::evaluate_with_cancellable_budget(
        crate::PredicatePolicy::STRICT,
        WorkBudget::UNLIMITED,
        &token,
        || {
            let rows = crate::bezier_offset::matching_rows::<[u32; 3]>(COUNT, || {
                let result =
                    interrupt_workspace_for::<[u32; 4], _>(COUNT, 0, Some(token.clone()), || {
                        scan(&mut visits)
                    });
                assert_eq!(
                    result,
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            });
            assert_eq!(rows, 0);
        },
    );
    assert_eq!(report.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert_eq!(visits, 0);
    assert_eq!(
        scan(&mut visits),
        Classification::Decided(PairVisit::Complete)
    );
    assert_eq!(visits, COUNT * COUNT);
}
