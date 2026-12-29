//! Storage, work and coverage witnesses for line and arc summaries.

use super::*;
use crate::bbox::tests::refuse_bound_point;
use crate::storage::{interrupt_workspace_for, refuse_workspace_for};
use crate::test_support::{after_denial, assert_storage_blocker, decided, point};
use crate::{CurveOperation2, CurveRegion2, ExactCurveError, PredicatePolicy};

/// Four axis-aligned segments with integer coordinates in traversal order.
fn square(lo: i32, hi: i32) -> Contour2 {
    Contour2::from_real_ring(&[
        [lo.into(), lo.into()],
        [hi.into(), lo.into()],
        [hi.into(), hi.into()],
        [lo.into(), hi.into()],
    ])
    .unwrap()
}

/// Refuse the original four-slot row and every point owner in a square.
/// The four endpoint boxes require eight points. Each of the three
/// unions includes two corners and replaces two extrema per inclusion.
#[test]
fn square_summaries() {
    let contour = square(0, 2);
    let path = contour.curve_string();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        crate::evaluate_under(policy, || {
            let string_query = || path.structural_facts();
            let contour_query = || contour.structural_facts();
            let queries: [&dyn Fn() -> crate::ExactCurveResult<CurveStringFacts>; 2] =
                [&string_query, &contour_query];
            for query in queries {
                assert_storage_blocker(
                    refuse_workspace_for::<Option<Aabb2>, _>(4, query),
                    CurveOperation2::Classification,
                );
                for skip in 0..20 {
                    assert_storage_blocker(
                        refuse_bound_point(skip, query),
                        CurveOperation2::Classification,
                    );
                }
                after_denial(|| {
                    assert_eq!(
                        query(),
                        Err(ExactCurveError::blocked_unattributed(
                            CurveOperation2::Classification,
                            UncertaintyReason::BudgetExhausted,
                        )),
                    );
                });
                let facts = query().unwrap();
                assert_eq!(facts.segment_kinds.lines, 4);
                assert_eq!(facts.decided_segment_box_count, 4);
                assert!(facts.has_decided_curve_box);
                assert_eq!(facts.scalar_exact.len, 16);
                assert_eq!(facts.scalar_exact.known_zero_count, 8);
            }
        })
        .certified()
        .unwrap();
    }
}

/// Refuse one cardinal point while collecting the arc box. An ordinary
/// ordering decline in a different path must still count a later line.
#[test]
fn partial_geometry_only() {
    let arc = CircularArc2::from_bulge(point(0, 0), point(2, 0), crate::Real::one()).unwrap();
    let path = CurveString2::try_new(vec![Segment2::Arc(arc)]).unwrap();
    assert_storage_blocker(
        refuse_bound_point(2, || path.structural_facts()),
        CurveOperation2::Classification,
    );
    let facts = path.structural_facts().unwrap();
    assert_eq!(facts.segment_kinds.arcs, 1);
    assert_eq!(facts.decided_segment_box_count, 1);
    assert!(facts.has_decided_curve_box);

    let start = Point2::new(0.into(), crate::test_support::terminally_unresolved_zero());
    let join = point(1, 0);
    let path = CurveString2::try_new(vec![
        Segment2::Line(LineSeg2::try_new(start, join.clone()).unwrap()),
        Segment2::Line(LineSeg2::try_new(join, point(2, 1)).unwrap()),
    ])
    .unwrap();
    assert_eq!(
        Aabb2::from_segment(&path.segments()[0]).unwrap(),
        Classification::Uncertain(UncertaintyReason::Ordering)
    );
    // Only the second line reaches the corner allocator. An earlier
    // missing bound must not hide this later storage refusal.
    assert_storage_blocker(
        refuse_bound_point(0, || path.structural_facts()),
        CurveOperation2::Classification,
    );
    let facts = path.structural_facts().unwrap();
    assert_eq!(facts.segment_kinds.lines, 2);
    assert_eq!(facts.decided_segment_box_count, 1);
    assert!(!facts.has_decided_curve_box);
    assert_eq!(facts.scalar_exact.len, 8);
}

/// Each role contributes twenty point owners. The region union needs
/// four more. Neither a partial contour nor a failed final union can
/// publish a summary or leave a permanent failure on the warmed region.
#[test]
fn perforated_summary() {
    let region =
        CurveRegion2::try_from_native_contours(vec![square(0, 6)], vec![square(2, 4)]).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let query = || {
            crate::evaluate_under(policy, || region.structural_facts())
                .certified()
                .unwrap()
        };
        let expected = query().unwrap();
        assert_eq!(
            (expected.material_contour_count, expected.hole_contour_count),
            (1, 1)
        );
        assert_eq!(expected.segment_kinds.lines, 8);
        assert_eq!(expected.scalar_exact.len, 32);
        assert!(expected.has_decided_region_box);
        for skip in 0..44 {
            assert_storage_blocker(
                refuse_bound_point(skip, query),
                CurveOperation2::Classification,
            );
        }
        for (len, skip) in [(2, 0), (4, 0), (4, 1)] {
            let denied = interrupt_workspace_for::<Option<Aabb2>, _>(len, skip, None, query);
            assert_storage_blocker(denied, CurveOperation2::Classification);
            let token = crate::CancellationToken::new();
            let run = hypersolve::work_budget::with_cancellable_budget(
                crate::WorkBudget::UNLIMITED,
                &token,
                || {
                    let result = interrupt_workspace_for::<Option<Aabb2>, _>(
                        len,
                        skip,
                        Some(token.clone()),
                        query,
                    );
                    assert_eq!(
                        result,
                        Err(ExactCurveError::blocked_unattributed(
                            CurveOperation2::Classification,
                            UncertaintyReason::BudgetExhausted,
                        )),
                    );
                },
            );
            assert_eq!(
                run.result.unwrap_err().kind(),
                crate::WorkKind::Cancellation
            );
            assert_eq!(query().unwrap(), expected);
        }
    }
}

/// The four-edge fixture used to allocate one pointer per material
/// contour. Count matching requests on a warmed traversal.
/// Empty regions have no union and must still check prior work.
#[test]
fn borrowed_contours() {
    let region = LineArcRegion2::new(vec![square(0, 2)], vec![]);
    let query = || region.structural_facts();
    let expected = decided(query());
    assert_eq!(expected.material_contour_count, 1);
    assert!(expected.has_decided_region_box);
    assert_eq!(
        crate::bezier_offset::matching_rows::<&Contour2>(1, || {
            assert_eq!(decided(query()), expected);
        }),
        0
    );
    assert_eq!(
        refuse_workspace_for::<Option<Aabb2>, _>(1, query),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    let empty = LineArcRegion2::empty();
    after_denial(|| {
        for r in [&region, &empty] {
            assert_eq!(
                r.structural_facts(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        }
    });
    assert_eq!(decided(query()), expected);
    assert!(!decided(empty.structural_facts()).has_decided_region_box);
}

/// Pin the two passes over every scalar occurrence and the exact
/// containment work of the direct and prepared paths on the same
/// material square and hole. An empty dispatch trace on native bounds
/// reflects direct scalar ordering in this fixture.
#[cfg(feature = "dispatch-trace")]
#[test]
fn native_summary_dispatch() {
    use hyperreal::dispatch_trace as trace;

    let native = LineArcRegion2::new(vec![square(0, 6)], vec![square(2, 4)]);
    let outer = &native.material_contours()[0];
    let x = point(1, 1);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        trace::reset();
        trace::with_recording(|| {
            assert!(
                outer
                    .curve_string()
                    .structural_facts()
                    .unwrap()
                    .has_decided_curve_box
            );
            assert!(outer.structural_facts().unwrap().has_decided_curve_box);
            assert!(decided(native.structural_facts()).has_decided_region_box);
        });
        let log = trace::take_trace();
        assert_eq!(log.path_count("real", "exact_set_facts", "scan"), 3);
        assert_eq!(
            log.path_count("real", "detailed_facts", "exact-rational"),
            64
        );
        assert_eq!(
            log.path_count("real", "structural_facts", "exact-rational"),
            128
        );
        assert_eq!(log.dispatch.len(), 3);

        let bounds =
            trace::with_recording(|| crate::test_support::decided_ok(Aabb2::from_region(&native)));
        assert!(trace::take_trace().dispatch.is_empty());
        assert_eq!(bounds.min(), &point(0, 0));
        assert_eq!(bounds.max(), &point(6, 6));
        for prepared in [false, true] {
            let location = trace::with_recording(|| {
                if prepared {
                    decided(RegionQuery2::from_region(&native, &policy)).classify_point(&x, &policy)
                } else {
                    native.classify_point(&x, &policy)
                }
            });
            assert_eq!(decided(location), RegionPointLocation::Inside);
            let log = trace::take_trace();
            assert_eq!(
                log.path_count(
                    "hyperlimit",
                    "point_in_ordered_aabb2_coordinates",
                    "exact-rational"
                ),
                if prepared { 8 } else { 10 },
            );
            assert_eq!(log.correlation_summary().approximation_events, 0);
        }
    }
}
