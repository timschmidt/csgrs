//! Distinguish partial geometric order from a false claim about a contact.

use super::*;
use crate::LineSeg2;
use crate::test_support::terminally_unresolved_zero;

/// Three different rational coordinates round to one. The fourth is
/// mathematically one by angle addition but its order remains undecided.
#[test]
fn partial_order_declines_the_sweep() {
    let step = r!(2).powi_i64(-4096).unwrap();
    let keys = [
        r!(1),
        r!(1) + &step,
        r!(1) + &step + &step,
        r!(1) + terminally_unresolved_zero(),
    ];
    let policy = &CurveContext::STRICT;
    for key in &keys[..3] {
        assert_eq!(compare_box(key, &keys[3], policy), None);
    }
    let boxes = [
        1, 0, 0, 0, 1, 1, 2, 1, 3, 1, 3, 0, 1, 0, 1, 1, 0, 1, 3, 3, 2,
    ]
    .map(|i: usize| {
        let point = Point2::new(keys[i].clone(), r!(0));
        Some(Aabb2::from_point(point))
    });
    let mut visits = 0;
    let result = visit_aabb_pair_candidates(
        &boxes,
        &boxes,
        boxes.len(),
        boxes.len(),
        None,
        policy,
        |_, _, _| {
            visits += 1;
            Ok::<_, CurveError>(())
        },
    );
    assert_eq!(result, Ok(Classification::Decided(PairVisit::Scan)));
    assert_eq!(visits, 0);
}

/// Require the original decision blocker at the public admission boundary.
#[track_caller]
fn blocked(event: ContourIntersection, expected: UncertaintyReason) {
    assert_eq!(
        ContourIntersectionSet::new(vec![event]).unwrap_err(),
        CurveError::Blocked { reason: expected }
    );
}

/// A supplied endpoint may require a proof even when its other chart is exact.
#[test]
fn undecided_event_parameter() {
    let event = ContourPointIntersection {
        a_segment_index: 2,
        b_segment_index: 7,
        a_segment_kind: SegmentKind::Line,
        b_segment_kind: SegmentKind::Line,
        point: pt!(0, 0),
        a_param: r!(1 / 2),
        b_param: terminally_unresolved_zero(),
        kind: IntersectionKind::Endpoint,
    };
    blocked(
        ContourIntersection::Point(event),
        UncertaintyReason::Ordering,
    );
}

/// Build a line overlap with the second operand traversed backwards.
fn overlap(end: Real, first: ParamRange) -> ContourIntersection {
    ContourIntersection::Overlap(Box::new(ContourOverlapIntersection {
        a_segment_index: 2,
        b_segment_index: 7,
        a_segment_kind: SegmentKind::Line,
        b_segment_kind: SegmentKind::Line,
        segment: Segment2::Line(LineSeg2::new_unchecked(pt!(0, 0), Point2::new(end, r!(0)))),
        a_range: first,
        b_range: ParamRange::new(r!(1), r!(0)),
    }))
}

/// Both parameters lie strictly inside the chart but their difference
/// is a symbolic zero whose sign cannot be decided under STRICT.
#[test]
fn undecided_overlap_extent() {
    let half = r!(1 / 2);
    let other = &half + terminally_unresolved_zero();
    assert_eq!(
        in_closed_unit_interval(&other, &CurveContext::STRICT),
        Some(true)
    );
    blocked(
        overlap(r!(1), ParamRange::new(half, other)),
        UncertaintyReason::Ordering,
    );
}

/// A squared length with unknown zero status leaves nondegeneracy undecided.
#[test]
fn undecided_overlap_geometry() {
    blocked(
        overlap(terminally_unresolved_zero(), ParamRange::new(r!(0), r!(1))),
        UncertaintyReason::RealSign,
    );
}

/// Proved rationals admit the original total sort. When rounded keys
/// collide, the exact ranks and source tie breaks must still agree.
#[test]
fn rational_sweep_ranks() {
    let step = r!(1 / 2).powi_i64(100).unwrap();
    let keys: Vec<_> = (0..67).map(|i| (61 * i + 2) % 23).collect();
    let boxes: Vec<_> = keys
        .iter()
        .map(|&k| {
            Some(Aabb2::from_point(Point2::new(
                r!(1) + &step * Real::from(k),
                r!(0),
            )))
        })
        .collect();
    let mut expected: Vec<_> = (0..keys.len()).collect();
    expected.sort_by_key(|&i| keys[i]);
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for _ in 0..2 {
            let index = || {
                crate::test_support::decided(SegmentAabbXIndex::try_new(&boxes, boxes.len(), &ctx))
                    .unwrap()
            };
            #[cfg(feature = "dispatch-trace")]
            let index = {
                use hyperreal::dispatch_trace;
                dispatch_trace::reset();
                let index = dispatch_trace::with_recording(index);
                let trace = dispatch_trace::take_trace();
                assert_eq!(
                    trace.path_count("rational", "comparison", "dyadic-borrowed-digits"),
                    284
                );
                assert_eq!(
                    trace.path_count("rational", "retained-facts", "dyadic-prefilter-hit"),
                    942
                );
                index
            };
            #[cfg(not(feature = "dispatch-trace"))]
            let index = index();
            assert_eq!(index.ordered, expected);
        }
    }
}

/// Check extraction from incomplete binary trees against integer ranks.
/// All keys share a radical part. Only a certified tie permits index order.
#[test]
fn mixed_sweep_ranks() {
    let root = r!(2).sqrt().unwrap();
    let step = r!(1 / 2).powi_i64(100).unwrap();
    let keys: Vec<_> = (0..35).map(|i| (17 * i + 4) % 11).collect();
    let boxes: Vec<_> = keys
        .iter()
        .map(|&k| {
            Some(Aabb2::from_point(Point2::new(
                &root + &step * Real::from(k),
                r!(0),
            )))
        })
        .collect();
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for n in 0..=keys.len() {
            let mut expected: Vec<_> = (0..n).collect();
            expected.sort_by_key(|&i| keys[i]);
            let mut order: Vec<_> = (0..n).rev().collect();
            sort_segment_indices_by_exact_box_coordinate(&mut order, &boxes, &ctx, Aabb2::min_x)
                .unwrap();
            assert_eq!(order, expected);
        }
    }
}

/// Recover both source indices from point contacts, reversed overlaps
/// and undecided pairs without requiring a geometric witness.
#[test]
fn recorded_operand_indices() {
    let contact = ContourIntersection::Point(ContourPointIntersection {
        a_segment_index: 2,
        b_segment_index: 7,
        a_segment_kind: SegmentKind::Line,
        b_segment_kind: SegmentKind::Line,
        point: pt!(0, 0),
        a_param: r!(0),
        b_param: r!(1),
        kind: IntersectionKind::Endpoint,
    });
    let unknown = ContourIntersection::Uncertain(ContourUncertainIntersection {
        a_segment_index: 2,
        b_segment_index: 7,
        a_segment_kind: SegmentKind::Line,
        b_segment_kind: SegmentKind::Arc,
        reason: UncertaintyReason::Ordering,
    });
    for event in [
        contact,
        overlap(r!(1), ParamRange::new(r!(0), r!(1))),
        unknown,
    ] {
        for (operand, index) in [(ContourOperand::First, 2), (ContourOperand::Second, 7)] {
            assert_eq!(event.source_segment_index(operand), index);
        }
    }
}

/// Imported failures are local diagnostics. Replaying either affected
/// segment reports the recorded reason even with fresh work and storage.
#[test]
fn supplied_resource_diagnostic_blocks_only_its_segments() {
    for reason in [
        UncertaintyReason::StorageUnavailable,
        UncertaintyReason::BudgetExhausted,
    ] {
        let event = ContourIntersection::Uncertain(ContourUncertainIntersection {
            a_segment_index: 2,
            b_segment_index: 7,
            a_segment_kind: SegmentKind::Line,
            b_segment_kind: SegmentKind::Arc,
            reason,
        });
        let set = ContourIntersectionSet::new(vec![event]).unwrap();
        assert_eq!(set.uncertain_event_count(), 1);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (operand, index) in [(ContourOperand::First, 2), (ContourOperand::Second, 7)] {
                let replay = |i| set.sorted_events_for_segment_with_policy(operand, i, &policy);
                assert_eq!(replay(index), Classification::Uncertain(reason));
                assert_eq!(replay(0), Classification::Decided(Vec::new()));
            }
        }
    }
}
