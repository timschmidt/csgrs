//! Contour event admission, local ordering, finite overlaps and self-contact filtering.

/// Run contour predicates under the selected fixture policy.
mod support;
use hypercurve::{
    BulgeVertex2, CircularArc2, Classification, Contour2, ContourIntersection,
    ContourIntersectionSet, ContourOperand, ContourOverlapIntersection, ContourPointIntersection,
    CurveError, IntersectionKind, LineSeg2, ParamRange, PredicatePolicy, Real, Segment2,
    SegmentKind,
};

/// Embed a signed fixture coordinate or integral chart parameter exactly.
fn s(value: i32) -> Real {
    value.into()
}

/// Construct a fixture ratio with a nonzero denominator.
fn q(numerator: i32, denominator: i32) -> Real {
    (Real::from(numerator) / Real::from(denominator)).unwrap()
}

/// Construct a Cartesian point on the integer grid used by the contours.
fn p(x: i32, y: i32) -> hypercurve::Point2 {
    hypercurve::Point2::new(s(x), s(y))
}

/// Attach a bulge to the outgoing edge. These fixtures use zero for lines
/// and one for counterclockwise semicircles.
fn vertex(x: i32, y: i32, bulge: i32) -> BulgeVertex2 {
    BulgeVertex2::new(p(x, y), s(bulge))
}

/// Close the bulge chain and fail the fixture if construction rejects it.
fn contour(vertices: &[BulgeVertex2]) -> Contour2 {
    Contour2::from_bulge_vertices(vertices).unwrap()
}

/// Start at the lower left of a positive-area box and traverse counterclockwise.
fn rectangle(xmin: i32, ymin: i32, xmax: i32, ymax: i32) -> Contour2 {
    contour(&[
        vertex(xmin, ymin, 0),
        vertex(xmax, ymin, 0),
        vertex(xmax, ymax, 0),
        vertex(xmin, ymax, 0),
    ])
}

/// Require strict decisions when querying or sorting the constructed events.
fn policy() -> PredicatePolicy {
    PredicatePolicy::STRICT
}

/// Extract the exact position for order assertions, failing on other event kinds.
fn point_event_point(event: &ContourIntersection) -> hypercurve::Point2 {
    let ContourIntersection::Point(point) = event else {
        panic!("expected point event");
    };
    point.point.clone()
}

/// Require an event invariant violation to reach the caller as a topology error.
fn assert_topology_error<T>(result: hypercurve::CurveResult<T>) {
    match result {
        Err(CurveError::Topology(_)) => {}
        Ok(_) => panic!("expected topology error"),
        Err(error) => panic!("expected topology error, got {error:?}"),
    }
}

/// Check the enum's inline size against the overlap payload on this target.
#[test]
fn point_event_storage_does_not_inline_overlap_geometry() {
    assert!(
        std::mem::size_of::<ContourIntersection>()
            < std::mem::size_of::<ContourOverlapIntersection>()
    );
}

/// Sort two crossings along the first rectangle's bottom edge from left to right.
#[test]
fn contour_events_sort_points_by_first_segment_parameter() {
    let a = rectangle(0, 0, 4, 4);
    let b = contour(&[
        vertex(3, -1, 0),
        vertex(3, 1, 0),
        vertex(1, 1, 0),
        vertex(1, -1, 0),
    ]);

    let events = crate::support::under_value(&policy(), || a.intersect_contour(&b)).unwrap();
    assert_eq!(events.len(), 2);

    let sorted = crate::support::under_classified(&policy(), || {
        events.sorted_events_for_segment(ContourOperand::First, 0)
    });
    let Classification::Decided(sorted) = sorted else {
        panic!("expected ordered events");
    };

    assert_eq!(sorted.len(), 2);
    assert_eq!(point_event_point(sorted[0]), p(1, 0));
    assert_eq!(point_event_point(sorted[1]), p(3, 0));
}

/// Replay an empty set and a computed pair, then reject two copies of one event.
#[test]
fn contour_intersection_set_constructor_rejects_duplicate_events() {
    ContourIntersectionSet::new(Vec::new()).unwrap();

    let a = rectangle(0, 0, 4, 4);
    let b = contour(&[
        vertex(3, -1, 0),
        vertex(3, 1, 0),
        vertex(1, 1, 0),
        vertex(1, -1, 0),
    ]);

    let events = crate::support::under_value(&policy(), || a.intersect_contour(&b)).unwrap();
    assert_eq!(events.len(), 2);
    ContourIntersectionSet::new(events.events().to_vec()).unwrap();

    let duplicate = events.events()[0].clone();
    assert_topology_error(ContourIntersectionSet::new(vec![
        duplicate.clone(),
        duplicate,
    ]));
}

/// Exercise unit bounds, endpoint classifications, reversed ranges and the
/// positive-dimensional geometry requirement on externally supplied events.
#[test]
fn contour_intersection_set_constructor_validates_event_parameters() {
    let point = ContourIntersection::Point(ContourPointIntersection {
        a_segment_index: 0,
        b_segment_index: 1,
        a_segment_kind: SegmentKind::Line,
        b_segment_kind: SegmentKind::Line,
        point: p(1, 0),
        a_param: q(1, 2),
        b_param: q(1, 2),
        kind: IntersectionKind::Crossing,
    });
    ContourIntersectionSet::new(vec![point.clone()]).unwrap();

    let mut outside_point = point.clone();
    let ContourIntersection::Point(outside) = &mut outside_point else {
        panic!("expected point event");
    };
    outside.a_param = s(-1);
    assert_topology_error(ContourIntersectionSet::new(vec![outside_point]));

    let mut endpoint_crossing = point.clone();
    let ContourIntersection::Point(endpoint) = &mut endpoint_crossing else {
        panic!("expected point event");
    };
    endpoint.a_param = s(0);
    assert_topology_error(ContourIntersectionSet::new(vec![endpoint_crossing]));

    let mut interior_endpoint = point.clone();
    let ContourIntersection::Point(interior) = &mut interior_endpoint else {
        panic!("expected point event");
    };
    interior.kind = IntersectionKind::Endpoint;
    assert_topology_error(ContourIntersectionSet::new(vec![interior_endpoint]));

    let mut overlap_kind = point;
    let ContourIntersection::Point(overlap) = &mut overlap_kind else {
        panic!("expected point event");
    };
    overlap.kind = IntersectionKind::Overlap;
    assert_topology_error(ContourIntersectionSet::new(vec![overlap_kind]));

    let overlap_segment = Segment2::Line(LineSeg2::try_new(p(0, 0), p(1, 0)).unwrap());
    let overlap = ContourIntersection::Overlap(Box::new(ContourOverlapIntersection {
        a_segment_index: 0,
        b_segment_index: 1,
        a_segment_kind: SegmentKind::Line,
        b_segment_kind: SegmentKind::Line,
        segment: overlap_segment,
        a_range: ParamRange::new(s(0), s(1)),
        b_range: ParamRange::new(s(1), s(0)),
    }));
    ContourIntersectionSet::new(vec![overlap.clone()]).unwrap();

    let mut zero_overlap = overlap.clone();
    let ContourIntersection::Overlap(zero) = &mut zero_overlap else {
        panic!("expected overlap event");
    };
    zero.a_range = ParamRange::new(s(1), s(1));
    assert_topology_error(ContourIntersectionSet::new(vec![zero_overlap]));

    let mut degenerate_geometry = overlap.clone();
    let ContourIntersection::Overlap(degenerate) = &mut degenerate_geometry else {
        panic!("expected overlap event");
    };
    degenerate.segment = Segment2::Line(LineSeg2::new_unchecked(p(0, 0), p(0, 0)));
    assert_topology_error(ContourIntersectionSet::new(vec![degenerate_geometry]));

    let mut outside_overlap = overlap;
    let ContourIntersection::Overlap(outside) = &mut outside_overlap else {
        panic!("expected overlap event");
    };
    outside.b_range = ParamRange::new(s(0), s(2));
    assert_topology_error(ContourIntersectionSet::new(vec![outside_overlap]));
}

/// A nondegenerate overlap has the same primitive family on both operands
/// and on its retained subsegment. Try all label pairs for each geometry.
#[test]
fn contour_overlap_admission_requires_matching_primitive_families() {
    let line = Segment2::Line(LineSeg2::try_new(p(0, 0), p(1, 0)).unwrap());
    let arc = arc_overlap_cutter().segments()[0].clone();
    for segment in [line, arc] {
        for first in [SegmentKind::Line, SegmentKind::Arc] {
            for second in [SegmentKind::Line, SegmentKind::Arc] {
                let event = ContourOverlapIntersection {
                    a_segment_index: 0,
                    b_segment_index: 1,
                    a_segment_kind: first,
                    b_segment_kind: second,
                    segment: segment.clone(),
                    a_range: ParamRange::new(s(0), s(1)),
                    b_range: ParamRange::new(s(1), s(0)),
                };
                let result = ContourIntersectionSet::new(vec![ContourIntersection::Overlap(
                    Box::new(event),
                )]);
                if (first, second) == (segment.kind(), segment.kind()) {
                    assert_eq!(result.unwrap().overlap_event_count(), 1);
                } else {
                    assert_topology_error(result);
                }
            }
        }
    }
}

/// The upward cutter sees the lower semicircle first and the upper one second.
#[test]
fn contour_events_sort_line_arc_hits_by_second_segment_parameter() {
    let circle = contour(&[vertex(0, 0, 1), vertex(2, 0, 1)]);
    let cutter = contour(&[
        vertex(1, -2, 0),
        vertex(1, 2, 0),
        vertex(3, 2, 0),
        vertex(3, -2, 0),
    ]);

    let events =
        crate::support::under_value(&policy(), || circle.intersect_contour(&cutter)).unwrap();
    assert_eq!(events.len(), 2);

    let sorted = crate::support::under_classified(&policy(), || {
        events.sorted_events_for_segment(ContourOperand::Second, 0)
    });
    let Classification::Decided(sorted) = sorted else {
        panic!("expected ordered line-arc events");
    };

    assert_eq!(sorted.len(), 2);
    assert_eq!(point_event_point(sorted[0]), p(1, -1));
    assert_eq!(point_event_point(sorted[1]), p(1, 1));
}

/// Identify the common horizontal subsegment from 2 to 4 on the x-axis.
#[test]
fn contour_events_preserve_line_overlap() {
    let a = rectangle(0, 0, 4, 4);
    let b = contour(&[
        vertex(2, 0, 0),
        vertex(6, 0, 0),
        vertex(6, -2, 0),
        vertex(2, -2, 0),
    ]);

    let events = crate::support::under_value(&policy(), || a.intersect_contour(&b)).unwrap();
    let overlap = events.events().iter().find_map(|event| match event {
        ContourIntersection::Overlap(overlap) => Some(overlap),
        _ => None,
    });
    let overlap = overlap.expect("expected shared line overlap");

    assert_eq!(overlap.a_segment_index, 0);
    assert_eq!(overlap.b_segment_index, 0);
    assert_eq!(overlap.a_segment_kind, SegmentKind::Line);
    assert_eq!(overlap.b_segment_kind, SegmentKind::Line);
    assert!(matches!(overlap.segment, Segment2::Line(_)));
    assert_eq!(overlap.a_range, ParamRange::new(q(1, 2), s(1)));
    assert_eq!(overlap.b_range, ParamRange::new(s(0), q(1, 2)));
}

/// Close a quarter of the unit circle centered at (1, 0) with two line edges.
fn arc_overlap_cutter() -> Contour2 {
    Contour2::try_new(vec![
        Segment2::Arc(CircularArc2::try_from_center(p(1, -1), p(2, 0), p(1, 0), false).unwrap()),
        Segment2::Line(LineSeg2::try_new(p(2, 0), p(2, -2)).unwrap()),
        Segment2::Line(LineSeg2::try_new(p(2, -2), p(1, -1)).unwrap()),
    ])
    .unwrap()
}

/// The quarter-circle cutter and the lower semicircle retain a common arc.
#[test]
fn contour_events_preserve_arc_overlap() {
    let a = contour(&[vertex(0, 0, 1), vertex(2, 0, 1)]);
    let b = arc_overlap_cutter();

    let events = crate::support::under_value(&policy(), || a.intersect_contour(&b)).unwrap();
    let overlap = events.events().iter().find_map(|event| match event {
        ContourIntersection::Overlap(overlap) if matches!(overlap.segment, Segment2::Arc(_)) => {
            Some(overlap)
        }
        _ => None,
    });
    let overlap = overlap.expect("expected shared arc overlap");

    assert_eq!(overlap.a_segment_index, 0);
    assert_eq!(overlap.b_segment_index, 0);
    assert_eq!(overlap.a_segment_kind, SegmentKind::Arc);
    assert_eq!(overlap.b_segment_kind, SegmentKind::Arc);
    assert_eq!(overlap.segment.start(), &p(1, -1));
    assert_eq!(overlap.segment.end(), &p(2, 0));
    for (source, range) in [
        (&a.segments()[0], &overlap.a_range),
        (&b.segments()[0], &overlap.b_range),
    ] {
        let Segment2::Arc(arc) = source else {
            panic!("both overlap operands are circular arcs");
        };
        assert_eq!(
            arc.point_at_sweep_fraction(range.start()).unwrap(),
            p(1, -1)
        );
        assert_eq!(arc.point_at_sweep_fraction(range.end()).unwrap(), p(2, 0));
    }
}

/// Identify the rectangular corner contact by coordinate, endpoint kind and both line labels.
#[test]
fn contour_event_kinds_are_carried_to_point_events() {
    let a = rectangle(0, 0, 4, 4);
    let b = contour(&[
        vertex(4, -1, 0),
        vertex(4, 1, 0),
        vertex(6, 1, 0),
        vertex(6, -1, 0),
    ]);

    let events = crate::support::under_value(&policy(), || a.intersect_contour(&b)).unwrap();
    assert!(events.events().iter().any(|event| {
        matches!(
            event,
            ContourIntersection::Point(point)
                if point.point == p(4, 0)
                    && point.kind == IntersectionKind::Endpoint
                    && point.a_segment_kind == SegmentKind::Line
                    && point.b_segment_kind == SegmentKind::Line
        )
    }));
}

/// Strictly separated rectangles produce an empty event collection.
#[test]
fn contour_event_broad_phase_skips_decided_disjoint_boxes() {
    let a = rectangle(0, 0, 4, 4);
    let b = rectangle(10, 10, 14, 14);

    let events = crate::support::under_value(&policy(), || a.intersect_contour(&b)).unwrap();

    assert!(events.is_empty());
}

/// Ordinary joins around one simple rectangle contribute no self-intersections.
#[test]
fn contour_self_events_ignore_ordinary_connectivity() {
    let rectangle = rectangle(0, 0, 4, 4);

    let events = crate::support::under_value(&policy(), || rectangle.intersect_self()).unwrap();

    assert!(events.is_empty());
}

/// Keep the interior crossing of the first arc and the fourth edge at (1, −1).
#[test]
fn contour_self_events_keep_nonadjacent_line_arc_crossing() {
    let contour = contour(&[
        vertex(0, 0, 1),
        vertex(2, 0, 0),
        vertex(3, 2, 0),
        vertex(1, 2, 0),
        vertex(1, -2, 0),
        vertex(3, -3, 0),
        vertex(-1, -3, 0),
    ]);

    let events = crate::support::under_value(&policy(), || contour.intersect_self()).unwrap();

    assert!(events.events().iter().any(|event| {
        matches!(
            event,
            ContourIntersection::Point(point)
                if point.a_segment_index == 0
                    && point.b_segment_index == 3
                    && point.point == p(1, -1)
                    && point.kind == IntersectionKind::Crossing
        )
    }));
}

/// Adjacent segments can cross again away from their common endpoint (2, 0).
#[test]
fn contour_self_events_keep_adjacent_line_arc_crossing_but_drop_shared_endpoint() {
    let contour = contour(&[
        vertex(0, 0, 1),
        vertex(2, 0, 0),
        vertex(0, -2, 0),
        vertex(-1, 0, 0),
    ]);

    let events = crate::support::under_value(&policy(), || contour.intersect_self()).unwrap();

    assert!(events.events().iter().any(|event| {
        matches!(
            event,
            ContourIntersection::Point(point)
                if point.a_segment_index == 0
                    && point.b_segment_index == 1
                    && point.point == p(1, -1)
        )
    }));
    assert!(!events.events().iter().any(|event| {
        matches!(
            event,
            ContourIntersection::Point(point)
                if point.a_segment_index == 0
                    && point.b_segment_index == 1
                    && point.point == p(2, 0)
        )
    }));
}

/// A shared vertical edge survives candidate filtering when the two boxes only touch.
#[test]
fn contour_event_broad_phase_keeps_edge_touching_boxes() {
    let a = rectangle(0, 0, 4, 4);
    let b = rectangle(4, 1, 6, 3);

    let events = crate::support::under_value(&policy(), || a.intersect_contour(&b)).unwrap();

    assert!(events.events().iter().any(|event| {
        matches!(
            event,
            ContourIntersection::Overlap(overlap)
                if overlap.a_segment_index == 1 && overlap.b_segment_index == 3
                    && overlap.a_range == ParamRange::new(q(1, 4), q(3, 4))
                    && overlap.b_range == ParamRange::new(s(1), s(0))
        )
    }));
}
