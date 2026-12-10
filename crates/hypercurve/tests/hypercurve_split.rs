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
