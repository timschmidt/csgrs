//! Split parameters and marker provenance on directed line and circular contour segments.

/// Run contour predicates under the fixture's selected policy.
mod support;
use hypercurve::{
    BulgeVertex2, Classification, Contour2, ContourOperand, ContourSplitMap, ContourSplitMarkers,
    CurveError, PredicatePolicy, Real, SegmentSplitMarker,
};

/// Represent an integer coordinate or parameter exactly.
fn s(value: i32) -> Real {
    value.into()
}

/// Construct an exact split parameter with nonzero integer denominator.
fn q(numerator: i32, denominator: i32) -> Real {
    (s(numerator) / s(denominator)).unwrap()
}

/// Create a planar point with integer coordinates.
fn p(x: i32, y: i32) -> hypercurve::Point2 {
    hypercurve::Point2::new(s(x), s(y))
}

/// Attach an exact outgoing bulge to a contour vertex.
fn vertex(x: i32, y: i32, bulge: i32) -> BulgeVertex2 {
    BulgeVertex2::new(p(x, y), s(bulge))
}

/// Build a closed contour from valid bulge vertices in traversal order.
fn contour(vertices: &[BulgeVertex2]) -> Contour2 {
    Contour2::from_bulge_vertices(vertices).unwrap()
}

/// Trace a counterclockwise rectangle from its lower-left vertex.
fn rectangle(xmin: i32, ymin: i32, xmax: i32, ymax: i32) -> Contour2 {
    contour(&[
        vertex(xmin, ymin, 0),
        vertex(xmax, ymin, 0),
        vertex(xmax, ymax, 0),
        vertex(xmin, ymax, 0),
    ])
}

/// Require certified ordering and equality for all split operations.
fn policy() -> PredicatePolicy {
    PredicatePolicy::STRICT
}

/// Require a topology error for an invalid split map or marker group.
fn assert_topology_error<T>(result: Result<T, CurveError>) {
    assert!(matches!(result, Err(CurveError::Topology(_))));
}

/// Crossings at x = 1 and 3 divide the first four-unit edge at 1/4 and 3/4.
#[test]
fn split_map_includes_endpoints_and_sorted_point_events() {
    let a = rectangle(0, 0, 4, 4);
    let b = contour(&[
        vertex(3, -1, 0),
        vertex(3, 1, 0),
        vertex(1, 1, 0),
        vertex(1, -1, 0),
    ]);

    let events = crate::support::under_value(&policy(), || a.intersect_contour(&b)).unwrap();
    let split_map = crate::support::under_classified(&policy(), || {
        ContourSplitMap::from_intersections(a.len(), &events, ContourOperand::First)
    });
    let Classification::Decided(split_map) = split_map else {
        panic!("expected decided split map");
    };

    assert_eq!(split_map.segment_count(), 4);
    assert_eq!(
        split_map.params_for_segment(0).unwrap(),
        [s(0), q(1, 4), q(3, 4), s(1)].as_slice()
    );
    assert_eq!(
        split_map.params_for_segment(1).unwrap(),
        [s(0), s(1)].as_slice()
    );
}

/// The shared subsegment starts at the midpoint and ends at the original edge endpoint.
#[test]
fn split_map_deduplicates_overlap_endpoints() {
    let a = rectangle(0, 0, 4, 4);
    let b = contour(&[
        vertex(2, 0, 0),
        vertex(6, 0, 0),
        vertex(6, -2, 0),
        vertex(2, -2, 0),
    ]);

    let events = crate::support::under_value(&policy(), || a.intersect_contour(&b)).unwrap();
    let split_map = crate::support::under_classified(&policy(), || {
        ContourSplitMap::from_intersections(a.len(), &events, ContourOperand::First)
    });
    let Classification::Decided(split_map) = split_map else {
        panic!("expected decided split map");
    };

    assert_eq!(
        split_map.params_for_segment(0).unwrap(),
        [s(0), q(1, 2), s(1)].as_slice()
    );
}

/// The second operand traverses x = 5 to −1, meeting the first edge at parameters 1/6 and 5/6.
#[test]
fn split_map_sorts_reversed_overlap_parameters_for_second_operand() {
    let a = rectangle(0, 0, 4, 4);
    let b = contour(&[
        vertex(5, 0, 0),
        vertex(-1, 0, 0),
        vertex(-1, -1, 0),
        vertex(5, -1, 0),
    ]);

    let events = crate::support::under_value(&policy(), || a.intersect_contour(&b)).unwrap();
    let split_map = crate::support::under_classified(&policy(), || {
        ContourSplitMap::from_intersections(b.len(), &events, ContourOperand::Second)
    });
    let Classification::Decided(split_map) = split_map else {
        panic!("expected decided split map");
    };

    assert_eq!(
        split_map.params_for_segment(0).unwrap(),
        [s(0), q(1, 6), q(5, 6), s(1)].as_slice()
    );
}

/// Coincident two-semicircle contours retain both endpoints of each original arc.
#[test]
fn split_map_preserves_same_circle_arc_overlap_endpoints() {
    let a = contour(&[vertex(0, 0, 1), vertex(2, 0, 1)]);
    let b = contour(&[vertex(0, 0, 1), vertex(2, 0, 1)]);

    let events = crate::support::under_value(&policy(), || a.intersect_contour(&b)).unwrap();
    let Classification::Decided(split_map) = crate::support::under_classified(&policy(), || {
        ContourSplitMap::from_intersections(a.len(), &events, ContourOperand::First)
    }) else {
        panic!("expected decided split map");
    };

    assert_eq!(
        split_map.params_for_segment(0).unwrap(),
        [s(0), s(1)].as_slice()
    );
    assert_eq!(
        split_map.params_for_segment(1).unwrap(),
        [s(0), s(1)].as_slice()
    );
}

/// Check empty groups, incomplete endpoints, parameter order and the owning segment index.
#[test]
fn split_constructors_reject_unnormalized_evidence() {
    assert_topology_error(ContourSplitMap::new(Vec::new()));
    ContourSplitMap::new(vec![vec![s(0), q(1, 2), s(1)]]).unwrap();
    assert_topology_error(ContourSplitMap::new(vec![vec![s(0)]]));
    assert_topology_error(ContourSplitMap::new(vec![vec![
        s(0),
        q(3, 4),
        q(1, 2),
        s(1),
    ]]));
    assert_topology_error(ContourSplitMap::new(vec![vec![s(0), s(2), s(1)]]));

    assert_topology_error(ContourSplitMarkers::new(Vec::new()));
    ContourSplitMarkers::new(vec![vec![
        SegmentSplitMarker {
            segment_index: 0,
            param: s(0),
            point: p(0, 0),
        },
        SegmentSplitMarker {
            segment_index: 0,
            param: s(1),
            point: p(1, 0),
        },
    ]])
    .unwrap();
    assert_topology_error(ContourSplitMarkers::new(vec![vec![
        SegmentSplitMarker {
            segment_index: 1,
            param: s(0),
            point: p(0, 0),
        },
        SegmentSplitMarker {
            segment_index: 1,
            param: s(1),
            point: p(1, 0),
        },
    ]]));
}

/// Flatten each segment’s sorted parameters in contour order, including shared vertices on both edges.
#[test]
fn split_points_flatten_in_segment_order() {
    let a = rectangle(0, 0, 4, 4);
    let b = contour(&[
        vertex(3, -1, 0),
        vertex(3, 1, 0),
        vertex(1, 1, 0),
        vertex(1, -1, 0),
    ]);

    let events = crate::support::under_value(&policy(), || a.intersect_contour(&b)).unwrap();
    let Classification::Decided(split_map) = crate::support::under_classified(&policy(), || {
        ContourSplitMap::from_intersections(a.len(), &events, ContourOperand::First)
    }) else {
        panic!("expected decided split map");
    };

    let split_points = split_map.split_points();
    assert_eq!(split_points.len(), 10);
    assert_eq!(split_points[0].segment_index, 0);
    assert_eq!(split_points[0].param, s(0));
    assert_eq!(split_points[3].segment_index, 0);
    assert_eq!(split_points[3].param, s(1));
    assert_eq!(split_points[4].segment_index, 1);
    let expected = [
        (0, s(0)),
        (0, q(1, 4)),
        (0, q(3, 4)),
        (0, s(1)),
        (1, s(0)),
        (1, s(1)),
        (2, s(0)),
        (2, s(1)),
        (3, s(0)),
        (3, s(1)),
    ];
    for (point, (segment, parameter)) in split_points.iter().zip(expected) {
        assert_eq!((point.segment_index, &point.param), (segment, &parameter));
    }
}

/// An unresolved suffix rolls back every earlier insertion on either operand.
/// A later successful merge must still sort and retain the original crossings.
#[test]
fn split_merges_publish_only_completed_event_sets() {
    use hypercurve::{
        ContourIntersection, ContourIntersectionSet, ContourUncertainIntersection, SegmentKind,
        UncertaintyReason,
    };
    let a = rectangle(0, 0, 4, 4);
    let b = rectangle(2, -1, 3, 1);
    let events = a.intersect_contour(&b).unwrap();
    let mut mixed = events.events().to_vec();
    mixed.push(ContourIntersection::Uncertain(
        ContourUncertainIntersection {
            a_segment_index: 0,
            b_segment_index: 1,
            a_segment_kind: SegmentKind::Line,
            b_segment_kind: SegmentKind::Line,
            reason: UncertaintyReason::Ordering,
        },
    ));
    let mixed = ContourIntersectionSet::new(mixed).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut markers = ContourSplitMarkers::with_contour_endpoints(&a);
        let original = markers.clone();
        for operand in [ContourOperand::First, ContourOperand::Second] {
            assert_eq!(
                support::under_classified(&policy, || markers.merge_intersections(&mixed, operand)),
                Classification::Uncertain(UncertaintyReason::Ordering)
            );
            assert_eq!(markers, original);
            let mut map = ContourSplitMap::with_segment_count(a.len());
            let initial = map.clone();
            assert_eq!(
                support::under_classified(&policy, || map.merge_intersections(&mixed, operand)),
                Classification::Uncertain(UncertaintyReason::Ordering)
            );
            assert_eq!(map, initial);
            map.merge_intersections(&events, operand).unwrap();
            assert_eq!(map.split_points().len(), 10);
        }
        assert_eq!(
            support::under_classified(&policy, || markers.merge_self_intersections(&mixed)),
            Classification::Uncertain(UncertaintyReason::Ordering)
        );
        assert_eq!(markers, original);
        markers
            .merge_intersections(&events, ContourOperand::First)
            .unwrap();
        let bottom = markers.markers_for_segment(0).unwrap();
        assert_eq!(bottom.len(), 4);
        assert_eq!((&bottom[1].point, &bottom[2].point), (&p(2, 0), &p(3, 0)));
    }
}

/// A native marker at (2,0) is incident on the original rectangle and its clone.
/// An independently authored equal rectangle can replay it. A vertical translation
/// preserves the segment count but moves the corresponding source line to y = 2.
#[test]
fn fragment_replay_checks_the_source_of_events_and_markers() {
    use hypercurve::{ContourFragmentSet, ExactCurveError};
    let a = rectangle(0, 0, 4, 4);
    let cutter = rectangle(2, -1, 3, 1);
    let events = a.intersect_contour(&cutter).unwrap();
    let markers =
        ContourSplitMarkers::from_intersections(&a, &events, ContourOperand::First).unwrap();
    for same in [a.clone(), rectangle(0, 0, 4, 4)] {
        let fragments = ContourFragmentSet::from_split_markers(&same, &markers).unwrap();
        assert_eq!(fragments.len(), 6);
        assert_eq!(fragments.fragments()[0].segment.end(), &p(2, 0));
    }
    let shifted = rectangle(0, 2, 4, 6);
    for result in [
        shifted.split_at_intersections(&events, ContourOperand::First),
        ContourFragmentSet::from_split_markers(&shifted, &markers),
    ] {
        assert!(
            matches!(
                result,
                Err(ExactCurveError::Invalid {
                    cause: CurveError::Topology(_),
                    ..
                })
            ),
            "source replay must reject the off-line split"
        );
    }
}

/// An externally assembled point record can have admissible chart coordinates
/// while its point misses the source at that parameter.
#[test]
fn supplied_crossing_cannot_certify_its_own_source_incidence() {
    use hypercurve::{
        ContourIntersection, ContourIntersectionSet, ContourPointIntersection, ExactCurveError,
        IntersectionKind, SegmentKind,
    };
    let a = rectangle(0, 0, 4, 4);
    for (point, valid) in [(p(2, 0), true), (p(2, 1), false)] {
        let event = ContourIntersection::Point(ContourPointIntersection {
            a_segment_index: 0,
            b_segment_index: 1,
            a_segment_kind: SegmentKind::Line,
            b_segment_kind: SegmentKind::Line,
            point,
            a_param: q(1, 2),
            b_param: q(1, 2),
            kind: IntersectionKind::Crossing,
        });
        let records = ContourIntersectionSet::new(vec![event]).unwrap();
        let result = a.split_at_intersections(&records, ContourOperand::First);
        let native = a.intersect_contour(&rectangle(1, -1, 3, 1)).unwrap();
        let mut mixed =
            ContourSplitMarkers::from_intersections(&a, &native, ContourOperand::First).unwrap();
        mixed
            .merge_intersections(&records, ContourOperand::First)
            .unwrap();
        let mixed_result = hypercurve::ContourFragmentSet::from_split_markers(&a, &mixed);
        if valid {
            assert_eq!(mixed_result.unwrap().len(), 7);
            let fragments = result.unwrap();
            assert_eq!(fragments.len(), 5);
            assert_eq!(fragments.fragments()[0].segment.end(), &p(2, 0));
        } else {
            assert!(matches!(
                mixed_result,
                Err(ExactCurveError::Invalid {
                    cause: CurveError::Topology(_),
                    ..
                })
            ));
            assert!(matches!(
                result,
                Err(ExactCurveError::Invalid {
                    cause: CurveError::Topology(_),
                    ..
                })
            ));
        }
    }
}

/// The record's two operands have independent indices and primitive kinds.
/// An incident point and an admissible parameter do not prove its claimed family.
#[test]
fn contour_bound_marker_construction_checks_both_operand_kinds() {
    use hypercurve::{
        ContourIntersection, ContourIntersectionSet, ContourPointIntersection, ExactCurveError,
        IntersectionKind, SegmentKind,
    };
    let a = rectangle(0, 0, 4, 4);
    let record = ContourIntersection::Point(ContourPointIntersection {
        a_segment_index: 0,
        b_segment_index: 0,
        a_segment_kind: SegmentKind::Line,
        b_segment_kind: SegmentKind::Arc,
        point: p(2, 0),
        a_param: q(1, 2),
        b_param: q(1, 2),
        kind: IntersectionKind::Crossing,
    });
    let events = ContourIntersectionSet::new(vec![record]).unwrap();
    assert_eq!(
        ContourSplitMarkers::from_intersections(&a, &events, ContourOperand::First)
            .unwrap()
            .split_markers()
            .len(),
        9
    );
    for result in [
        ContourSplitMarkers::from_intersections(&a, &events, ContourOperand::Second),
        ContourSplitMarkers::from_self_intersections(&a, &events),
    ] {
        assert!(matches!(
            result,
            Err(ExactCurveError::Invalid {
                cause: CurveError::Topology(_),
                ..
            })
        ));
    }
}

/// An interrupted batch cannot publish even exact insertions into already
/// populated bins. Replaying the same crossings in a fresh budget succeeds.
#[test]
fn split_merges_preserve_state_on_cancellation() {
    use hypercurve::{
        CancellationToken, ExactCurveError, UncertaintyReason, WorkBudget, WorkKind,
        evaluate_with_cancellable_budget,
    };
    let a = rectangle(0, 0, 4, 4);
    let events = a.intersect_contour(&rectangle(1, -1, 3, 1)).unwrap();
    let mut markers = ContourSplitMarkers::with_contour_endpoints(&a);
    let mut map = ContourSplitMap::with_segment_count(a.len());
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let cancel = CancellationToken::new();
        let limited = evaluate_with_cancellable_budget(
            policy,
            WorkBudget::UNLIMITED,
            &cancel,
            || {
                cancel.cancel();
                for result in [
                    hypercurve::ContourFragmentSet::from_split_markers(&a, &markers).map(|_| ()),
                    markers.merge_intersections(&events, ContourOperand::First),
                    map.merge_intersections(&events, ContourOperand::First),
                ] {
                    assert!(
                        matches!(result,Err(ExactCurveError::Blocked(b)) if b.reason()==UncertaintyReason::BudgetExhausted)
                    );
                }
            },
        );
        assert_eq!(limited.result.unwrap_err().kind(), WorkKind::Cancellation);
        assert_eq!(markers.split_markers().len(), 8);
        assert_eq!(map.split_points().len(), 8);
    }
    map.merge_intersections(&events, ContourOperand::First)
        .unwrap();
    markers
        .merge_intersections(&events, ContourOperand::First)
        .unwrap();
    assert_eq!(markers.split_markers().len(), 10);
    assert_eq!(map.split_points().len(), 10);
}

/// Native preview evidence is reusable under its original tolerances. A
/// strict operation or a different preview threshold cannot claim those hits.
#[test]
fn split_evidence_replays_only_in_its_preview_scope() {
    use hypercurve::{ContourFragmentSet, CurvePreviewOptions, ExactCurveError, UncertaintyReason};
    let a = rectangle(0, 0, 4, 4);
    let b = rectangle(2, -1, 3, 1);
    let preview = CurvePreviewOptions::try_strict(1e-6, 0.0).unwrap();
    let other = CurvePreviewOptions::try_strict(1e-9, 0.0).unwrap();
    let events = preview.evaluate(|| a.intersect_contour(&b)).unwrap();
    let markers = preview
        .evaluate(|| ContourSplitMarkers::from_intersections(&a, &events, ContourOperand::First))
        .unwrap();
    let sorted = || events.sorted_events_for_segment(ContourOperand::First, 0);
    assert_eq!(preview.evaluate(sorted).unwrap().len(), 2);
    assert!(
        matches!(other.evaluate(sorted), Err(ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::Unsupported)
    );
    let split = || ContourFragmentSet::from_split_markers(&a, &markers);
    assert_eq!(preview.evaluate(split).unwrap().len(), 6);
    for result in [
        split(),
        other.evaluate(split),
        a.split_at_intersections(&events, ContourOperand::First),
    ] {
        assert!(
            matches!(result,Err(ExactCurveError::Blocked(b)) if b.reason()==UncertaintyReason::Unsupported)
        );
    }
}

/// A whole oriented circle retains its image and both visits to the seam when
/// its endpoints are replayed, including after rebuilding the marker bins.
#[test]
fn unsplit_full_circle_survives_marker_replay() {
    use hypercurve::{CircularArc2, ContourFragmentSet, ParamRange, Segment2};
    for clockwise in [false, true] {
        let arc = CircularArc2::try_from_center(p(1, 0), p(1, 0), p(0, 0), clockwise).unwrap();
        let circle = Contour2::try_new(vec![Segment2::Arc(arc)]).unwrap();
        let native = ContourSplitMarkers::with_contour_endpoints(&circle);
        let raw = ContourSplitMarkers::new(native.segments().to_vec()).unwrap();
        let mut bins = raw.segments().to_vec();
        bins[0].insert(
            1,
            SegmentSplitMarker {
                segment_index: 0,
                param: q(1, 2),
                point: p(-1, 0),
            },
        );
        let halves = ContourSplitMarkers::new(bins).unwrap();
        let pieces = ContourFragmentSet::from_split_markers(&circle, &halves).unwrap();
        assert_eq!(pieces.len(), 2);
        assert_eq!(pieces.fragments()[0].segment.end(), &p(-1, 0));
        assert_eq!(pieces.fragments()[1].segment.end(), &p(1, 0));
        for markers in [native, raw] {
            let result = ContourFragmentSet::from_split_markers(&circle, &markers).unwrap();
            assert_eq!(result.len(), 1);
            let fragment = &result.fragments()[0];
            assert_eq!(fragment.segment, circle.segments()[0]);
            assert_eq!(fragment.source_range, ParamRange::new(s(0), s(1)));
        }
    }
}

/// Shifted full-turn seams produce two native events. Both operand charts can
/// reconstruct and intersect their resulting semicircles, including clockwise replay.
#[test]
fn shifted_full_turn_seams_split_both_contours() {
    use hypercurve::{ArcArcIntersection, CircularArc2, ContourIntersection, Segment2};
    for clockwise in [false, true] {
        let circle = |seam: hypercurve::Point2, cw| {
            Contour2::try_new(vec![Segment2::Arc(
                CircularArc2::try_from_center(seam.clone(), seam, p(0, 0), cw).unwrap(),
            )])
            .unwrap()
        };
        let a = circle(p(1, 0), false);
        let b = circle(p(-1, 0), clockwise);
        let events = a.intersect_contour(&b).unwrap();
        assert_eq!(events.events().len(), 2);
        assert!(
            events
                .events()
                .iter()
                .all(|e| matches!(e, ContourIntersection::Overlap(_)))
        );
        for (contour, operand) in [(&a, ContourOperand::First), (&b, ContourOperand::Second)] {
            let fragments = contour.split_at_intersections(&events, operand).unwrap();
            assert_eq!(fragments.len(), 2);
            for (index, piece) in fragments.fragments().iter().enumerate() {
                assert_eq!(piece.source_range.start(), &q(index as i32, 2));
                assert_eq!(piece.source_range.end(), &q(index as i32 + 1, 2));
                let Segment2::Arc(arc) = &piece.segment else {
                    panic!("expected a semicircle")
                };
                let Segment2::Arc(source) = &contour.segments()[0] else {
                    unreachable!()
                };
                let ArcArcIntersection::Overlap {
                    segment, a_range, ..
                } = source.intersect_arc(arc).unwrap()
                else {
                    panic!("the reconstructed half must overlap its source");
                };
                assert_eq!(a_range, piece.source_range);
                assert_eq!(segment.start(), arc.start());
                assert_eq!(segment.end(), arc.end());
            }
        }
    }
}

/// Replaying a full overlap without the native evidence cache must preserve
/// each source's complete traversal, including the reversed second range.
#[test]
fn shared_full_turn_seam_survives_raw_overlap_replay() {
    use hypercurve::{
        CircularArc2, ContourIntersection, ContourIntersectionSet, ParamRange, Segment2,
    };
    let arc = CircularArc2::try_from_center(p(1, 0), p(1, 0), p(0, 0), false).unwrap();
    let a = Contour2::try_new(vec![Segment2::Arc(arc.clone())]).unwrap();
    for other in [arc.clone(), arc.reversed()] {
        let b = Contour2::try_new(vec![Segment2::Arc(other)]).unwrap();
        let events = a.intersect_contour(&b).unwrap();
        assert!(matches!(events.events(), [ContourIntersection::Overlap(_)]));
        let replay = ContourIntersectionSet::new(events.events().to_vec()).unwrap();
        for (source, operand) in [(&a, ContourOperand::First), (&b, ContourOperand::Second)] {
            let pieces = source.split_at_intersections(&replay, operand).unwrap();
            assert_eq!(pieces.len(), 1);
            let piece = &pieces.fragments()[0];
            assert_eq!(piece.segment, source.segments()[0]);
            assert_eq!(piece.source_range, ParamRange::new(s(0), s(1)));
        }
    }
}

/// Replay both components of a same-circle intersection from their public
/// events, then split each source at the corresponding interior quarter boundary.
#[test]
fn mixed_arc_overlap_and_endpoint_split_both_sources() {
    use hypercurve::{
        CircularArc2, ContourIntersection, ContourIntersectionSet, IntersectionKind, LineSeg2,
        Segment2,
    };
    let close_arc = |start: hypercurve::Point2, end: hypercurve::Point2| {
        let arc =
            CircularArc2::try_from_center(start.clone(), end.clone(), p(0, 0), false).unwrap();
        Contour2::try_new(vec![
            Segment2::Arc(arc),
            Segment2::Line(LineSeg2::try_new(end, start).unwrap()),
        ])
        .unwrap()
    };
    let a = close_arc(p(1, 0), p(0, -1));
    let b = close_arc(p(-1, 0), p(1, 0));
    let events = a.intersect_contour(&b).unwrap();
    let mut pair = Vec::new();
    for event in events.events() {
        if event.segment_index(ContourOperand::First) == Some(0)
            && event.segment_index(ContourOperand::Second) == Some(0)
        {
            pair.push(event.clone());
        }
    }
    assert_eq!(pair.len(), 2);
    assert!(pair.iter().any(|event| matches!(event,ContourIntersection::Point(hit)
        if hit.kind == IntersectionKind::Endpoint && hit.point == p(1,0) && hit.a_param == s(0) && hit.b_param == s(1))));
    assert!(
        pair.iter()
            .any(|event| matches!(event,ContourIntersection::Overlap(part)
        if part.segment.start() == &p(-1,0) && part.segment.end() == &p(0,-1)))
    );
    let replay = ContourIntersectionSet::new(pair).unwrap();
    for (source, operand, cut, point) in [
        (&a, ContourOperand::First, q(2, 3), p(-1, 0)),
        (&b, ContourOperand::Second, q(1, 2), p(0, -1)),
    ] {
        let fragments = source.split_at_intersections(&replay, operand).unwrap();
        let [before, after, chord] = fragments.fragments() else {
            panic!("expected two arcs and the closing chord");
        };
        assert_eq!(before.source_range.start(), &s(0));
        assert_eq!(before.source_range.end(), &cut);
        assert_eq!(before.segment.end(), &point);
        assert_eq!(after.source_range.start(), &cut);
        assert_eq!(after.source_range.end(), &s(1));
        assert_eq!(after.segment.start(), &point);
        assert_eq!(chord.segment, source.segments()[1]);
    }
}
