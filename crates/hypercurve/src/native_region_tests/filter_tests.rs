//! A refused native enclosure must not become a successful point, pair or event decision.

use super::*;
use crate::bbox::tests::refuse_bound_point;
use crate::test_support::after_denial;
use crate::{ContourPointLocation, CurveOperation2, Point2};

/// Check both attribution and reason for a native query without an identified support family.
fn storage(operation: CurveOperation2) -> ExactCurveError {
    ExactCurveError::blocked_unattributed(operation, UncertaintyReason::StorageUnavailable)
}

/// Each open string has a single line. The two cutters isolate the
/// interior interval `[1,3]` on the horizontal source.
#[test]
fn native_string_filters_reject_refusal() {
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let string =
            |a, b, c, d| CurveString2::try_new(vec![Segment2::Line(line(a, b, c, d))]).unwrap();
        let source = string(0, 0, 4, 0);
        let left = string(1, -1, 1, 1);
        let right = string(3, -1, 3, 1);
        let pair = || source.intersect_curve_string(&left);
        let trim = || source.trim_between_curve_intersections(&left, &right);
        let contacts = || source.has_self_contacts();
        crate::evaluate_under(ctx.predicate_policy(), || {
            for skip in 0..4 {
                assert_eq!(
                    refuse_bound_point(skip, pair).unwrap_err(),
                    storage(CurveOperation2::Intersection)
                );
            }
            for skip in 0..6 {
                assert_eq!(
                    refuse_bound_point(skip, trim).unwrap_err(),
                    storage(CurveOperation2::Subdivision)
                );
            }
            assert_eq!(
                refuse_bound_point(0, contacts).unwrap_err(),
                storage(CurveOperation2::Classification)
            );
            assert!(!contacts().unwrap());
            let events = pair().unwrap();
            assert_eq!(events.len(), 1);
            assert_eq!(
                (events[0].a_segment_index(), events[0].b_segment_index()),
                (0, 0)
            );
            let kept = trim().unwrap();
            assert_eq!(kept.start(), Some(&p(1, 0)));
            assert_eq!(kept.end(), Some(&p(3, 0)));
        })
        .certified()
        .unwrap();
    }
}

/// All three point queries need a complete filter pass. Refuse the
/// whole contour and its first and last segment owners separately.
#[test]
fn native_contour_filters_reject_refusal() {
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let a = rectangle(0, 0, 4, 4);
        let inside = p(1, 1);
        let boundary = p(0, 1);
        let classify = || a.classify_point(&inside);
        let winding = || a.winding_number(&inside);
        let on_edge = || a.point_on_boundary(&boundary);
        crate::evaluate_under(ctx.predicate_policy(), || {
            for skip in [0, 2, 9] {
                let err = storage(CurveOperation2::Classification);
                assert_eq!(refuse_bound_point(skip, classify).unwrap_err(), err);
                assert_eq!(refuse_bound_point(skip, winding).unwrap_err(), err);
                assert_eq!(refuse_bound_point(skip, on_edge).unwrap_err(), err);
            }
            assert_eq!(classify().unwrap(), ContourPointLocation::Inside);
            assert_eq!(winding().unwrap(), 1);
            assert!(on_edge().unwrap());
        })
        .certified()
        .unwrap();
    }
}

/// Preparation precedes the point scan. A shared failure reaches every
/// entry, including an exterior point and a vertex. A retry is independent.
#[test]
fn native_batch_filters_reject_refusal() {
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let a = rectangle(0, 0, 4, 4);
        let points = [p(1, 1), p(6, 0), p(0, 0)];
        let batch = || a.classify_points(&points);
        let expected = [
            ContourPointLocation::Inside,
            ContourPointLocation::Outside,
            ContourPointLocation::Boundary,
        ];
        crate::evaluate_under(ctx.predicate_policy(), || {
            for skip in [0, 7, 8, 19] {
                let err = storage(CurveOperation2::Classification);
                assert_eq!(refuse_bound_point(skip, batch), vec![Err(err); 3]);
            }
            assert_eq!(batch(), expected.map(Ok));
        })
        .certified()
        .unwrap();
    }
}

/// A material square surrounds a smaller hole. Query both an interior
/// material point and the hole through the same prepared native view.
#[test]
fn native_region_filters_reject_refusal() {
    use crate::region::LineArcRegion2;
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let material = rectangle(0, 0, 8, 8);
        let hole = rectangle(2, 2, 6, 6);
        let raw = LineArcRegion2::new(vec![material.clone()], vec![hole.clone()]);
        let filled = region(vec![material], vec![hole]);
        let points = [p(1, 1), p(3, 3), p(6, 4)].map(crate::CurvePoint2::from);
        let batch = || filled.classify_points(&points);
        let direct = || raw.classify_point(&p(1, 1), &ctx);
        let expected = vec![
            RegionPointLocation::Inside,
            RegionPointLocation::Outside,
            RegionPointLocation::Boundary,
        ];
        assert_eq!(batch().unwrap(), expected);
        crate::evaluate_under(ctx.predicate_policy(), || {
            for skip in [0, 4, 8] {
                assert_eq!(
                    refuse_bound_point(skip, direct),
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                );
            }
            for skip in [0, 8, 20, 40] {
                assert_eq!(
                    refuse_bound_point(skip, batch).unwrap_err(),
                    storage(CurveOperation2::Classification)
                );
            }
            assert_eq!(
                direct(),
                Classification::Decided(RegionPointLocation::Inside)
            );
            assert_eq!(batch().unwrap(), expected);
        })
        .certified()
        .unwrap();
    }
}

/// A closed square has no non-junction self contact. An upper semicircle
/// and its diameter are disjoint from the square and force general bounds.
#[test]
fn native_event_filters_reject_refusal() {
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let a = rectangle(0, 0, 4, 4);
        let cap = Contour2::try_new(vec![
            Segment2::Arc(
                CircularArc2::try_from_center(pt!(10, 0), pt!(6, 0), pt!(8, 0), false).unwrap(),
            ),
            Segment2::Line(line(6, 0, 10, 0)),
        ])
        .unwrap();
        let pair = || a.intersect_contour(&cap);
        let scan = || a.intersect_self();
        let contacts = || a.has_self_contacts();
        crate::evaluate_under(ctx.predicate_policy(), || {
            for skip in [0, 2, 7] {
                assert_eq!(
                    refuse_bound_point(skip, pair).unwrap_err(),
                    storage(CurveOperation2::Intersection)
                );
                assert_eq!(
                    refuse_bound_point(skip, scan).unwrap_err(),
                    storage(CurveOperation2::Intersection)
                );
                assert_eq!(
                    refuse_bound_point(skip, contacts).unwrap_err(),
                    storage(CurveOperation2::Classification)
                );
            }
            assert!(pair().unwrap().is_empty());
            assert!(scan().unwrap().is_empty());
            assert!(!contacts().unwrap());
        })
        .certified()
        .unwrap();
    }
}

/// Even an empty view cannot publish a decision after work denial.
#[test]
fn native_empty_view_checks_work() {
    let empty = crate::region::LineArcRegion2::empty();
    let query = || empty.classify_point(&p(1, 1), &policy());
    after_denial(|| {
        assert_eq!(
            query(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        )
    });
    assert_eq!(
        query(),
        Classification::Decided(RegionPointLocation::Outside)
    );
}

/// The lower and right edges of the first square each meet the second
/// exactly once. Both crosses are strictly inside their source edges.
fn assert_crossings(events: &crate::ContourIntersectionSet) {
    assert_eq!(events.len(), 2);
    for (i, j, point) in [(0, 3, p(2, 0)), (1, 2, p(4, 2))] {
        assert!(events.events().iter().any(|event| matches!(event,
            crate::ContourIntersection::Point(hit) if
            (hit.a_segment_index,hit.b_segment_index)==(i,j) && hit.point == point)));
    }
}

/// Refuse the bounds, direction bits and packed order of each operand,
/// then the direct sweep order. A failed cache build must run again.
#[test]
fn native_dyadic_cache_retries_refused_rows() {
    use crate::storage::with_refused_workspace;
    for skip in 0..7 {
        let a = rectangle(0, 0, 4, 4);
        let b = rectangle(2, -1, 6, 2);
        let pair = || a.intersect_contour(&b);
        let error = storage(CurveOperation2::Intersection);
        assert_eq!(with_refused_workspace(4, skip, pair).unwrap_err(), error);
        // A warm first operand survives a failure preparing the second.
        assert_eq!(with_refused_workspace(4, 0, pair).unwrap_err(), error);
        assert_crossings(&pair().unwrap());
        assert_crossings(&pair().unwrap());
    }
}

/// Interrupt the last packed row before it enters the shared cache.
/// Refusal on the clone proves that a fresh reservation is still needed.
#[test]
fn native_dyadic_cancellation_discards_index() {
    use crate::{CancellationToken, WorkBudget, WorkKind};
    let a = rectangle(0, 0, 4, 4);
    let clone = a.clone();
    let ctx = CurveContext::STRICT;
    let token = CancellationToken::new();
    let report = crate::evaluate_with_cancellable_budget(
        ctx.predicate_policy(),
        WorkBudget::UNLIMITED,
        &token,
        || {
            let result = crate::storage::interrupt_workspace(4, 2, Some(token.clone()), || {
                a.exact_dyadic_line_aabbs(&ctx)
            });
            assert!(matches!(
                result,
                Err(CurveError::UncertainFiniteCurveProjection {
                    reason: UncertaintyReason::BudgetExhausted
                })
            ));
        },
    );
    assert_eq!(report.result.unwrap_err().kind(), WorkKind::Cancellation);
    let query = || clone.exact_dyadic_line_aabbs(&ctx);
    assert!(matches!(
        crate::storage::with_refused_workspace(4, 0, query),
        Err(CurveError::UncertainFiniteCurveProjection {
            reason: UncertaintyReason::StorageUnavailable
        })
    ));
    assert!(query().unwrap().is_some());
    after_denial(|| {
        assert!(matches!(
            query(),
            Err(CurveError::UncertainFiniteCurveProjection {
                reason: UncertaintyReason::BudgetExhausted
            })
        ))
    });
}

/// A four-edge traversal reserves its boxes, intervals, permutation,
/// inverse ranks and last-overlap indices. Batch queries need the boxes
/// and a predicate handle per edge.
#[test]
fn native_contact_and_batch_rows_are_required() {
    use crate::storage::with_refused_workspace;
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let a = rectangle(0, 0, 4, 4);
        let points = [p(0, 1), p(2, 2)];
        let batch = || a.classify_points(&points);
        let contacts = || a.has_self_contacts();
        crate::evaluate_under(ctx.predicate_policy(), || {
            for skip in 0..5 {
                assert_eq!(
                    with_refused_workspace(4, skip, contacts).unwrap_err(),
                    storage(CurveOperation2::Classification)
                );
            }
            for skip in 0..2 {
                assert_eq!(
                    with_refused_workspace(4, skip, batch),
                    vec![Err(storage(CurveOperation2::Classification)); 2]
                );
            }
            assert!(!contacts().unwrap());
            assert_eq!(
                batch(),
                [
                    Ok(ContourPointLocation::Boundary),
                    Ok(ContourPointLocation::Inside)
                ]
            );
        })
        .certified()
        .unwrap();
    }
}

/// Check the strict binary filter and the general whole-box plus
/// sixteen segment-pair comparisons on both cold and warm queries.
#[cfg(feature = "dispatch-trace")]
#[test]
fn native_pair_filters_preserve_dispatch() {
    use hyperreal::dispatch_trace;
    for (ctx, count) in [
        (CurveContext::STRICT, 0),
        (CurveContext::APPROXIMATE_512, 17),
    ] {
        let a = rectangle(0, 0, 4, 4);
        let b = rectangle(2, -1, 6, 2);
        for _ in 0..2 {
            dispatch_trace::reset();
            let events = dispatch_trace::with_recording(|| {
                crate::evaluate_under(ctx.predicate_policy(), || a.intersect_contour(&b))
            });
            let trace = dispatch_trace::take_trace();
            assert_crossings(&events.certified().unwrap().unwrap());
            assert_eq!(
                trace.path_count(
                    "hyperlimit",
                    "ordered_aabb2s_intersect_coordinates",
                    "exact-rational"
                ),
                count
            );
        }
    }
}
