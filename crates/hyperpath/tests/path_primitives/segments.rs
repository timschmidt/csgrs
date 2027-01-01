//! Compare directed segment facts under both policies. Check construction
//! guards, exact overlap ownership and the face walks of straight edges.

use super::{p, r};
use hyperlimit::{Certainty, Point2, PredicateOutcome, PredicatePolicy, SegmentIntersection};
use hyperpath::{
    Axis, LineArrangementCellFaceClass, LineArrangementError, LineOffsetError, LinePathSegment,
    LinePathSegmentError, MeanderError, OffsetSide, PcbBoardOutline, PcbCircularBoardOutline,
    RationalQuadraticBezier, RationalQuadraticBezierError, RectangularPocket,
    RectangularPocketError, RouteCertificationError, SegmentParameterOrder, SweptLineSegment,
    arrange_line_segments, certify_constant_feed_time, offset_axis_aligned_segment,
    single_detour_meander,
};
use hyperreal::Real;

/// Check rational endpoint facts, axial length and squared norm for a nine-unit segment.
/// Both tangent vectors retain the full displacement.
#[test]
fn line_segment_caches_axis_and_exact_length_facts() {
    let segment = strict_segment!(p(0, 4), p(9, 4));

    assert_eq!(segment.facts().axis_aligned, Some(Axis::X));
    assert_eq!(segment.facts().known_degenerate, Some(false));
    assert!(segment.facts().endpoint_exact.all_exact_rational);
    assert_eq!(segment.axis_length(PredicatePolicy::STRICT), Some(r(9)));
    assert_eq!(segment.length_squared(), r(81));
    assert_eq!(segment.direction_vector(), p(9, 0));
    assert_eq!(segment.start_tangent(), p(9, 0));
    assert_eq!(segment.end_tangent(), p(9, 0));
}

/// Opposite coordinate orders put the box corners off the segment.
/// The box contains (6, 0), even though points on the segment satisfy
/// x + y = 7. The point (10, 0) lies beyond its right side.
#[test]
fn line_segment_exposes_bounds_for_immediate_predicates() {
    let segment = strict_segment!(p(9, -2), p(3, 4));

    assert_eq!(segment.bounds_min(), &p(3, -2));
    assert_eq!(segment.bounds_max(), &p(9, 4));
    assert!(
        hyperlimit::point_in_aabb2(
            segment.bounds_min(),
            segment.bounds_max(),
            &p(6, 0),
            PredicatePolicy::STRICT,
        )
        .value()
        .unwrap()
    );
    assert!(
        !hyperlimit::point_in_aabb2(
            segment.bounds_min(),
            segment.bounds_max(),
            &p(10, 0),
            PredicatePolicy::STRICT,
        )
        .value()
        .unwrap()
    );
}

/// The logarithm product identity defeats strict endpoint ordering here. A permissive
/// equality decision must retain approximate certainty on later comparison.
#[test]
fn line_segment_bounds_and_endpoint_identity_honor_predicate_policy() {
    // The product rule makes the two abscissas equal. Strict comparison
    // currently cannot prove that identity for these expressions.
    let left_x = (Real::pi() * Real::e()).ln().unwrap();
    let right_x = Real::pi().ln().unwrap() + Real::e().ln().unwrap();
    assert_eq!(
        strict_segment!(
            Point2::new(left_x.clone(), r(0)),
            Point2::new(right_x.clone(), r(0)),
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        LinePathSegmentError::PredicateUnresolved
    );

    let first = strict_segment!(Point2::new(left_x, r(0)), Point2::new(r(10), r(0)));
    let second = strict_segment!(Point2::new(right_x, r(0)), Point2::new(r(10), r(0)));
    assert!(matches!(
        first.same_endpoints(&second, PredicatePolicy::APPROXIMATE_512),
        PredicateOutcome::Decided {
            value: true,
            certainty: Certainty::Approximate,
            ..
        }
    ));
    assert!(matches!(
        first.same_endpoints(&second, PredicatePolicy::STRICT),
        PredicateOutcome::Unknown { .. }
    ));
}

/// Supply both segments’ cached facts at a symbolic endpoint. The
/// permissive touch consumes approximate equality. Repeating the
/// query under strict policy must still return an unknown outcome.
#[test]
fn compound_segment_predicates_honor_the_caller_policy() {
    let left = (Real::pi() * Real::e()).ln().unwrap();
    let right = Real::pi().ln().unwrap() + Real::e().ln().unwrap();
    let horizontal = strict_segment!(Point2::new(left.clone(), r(0)), Point2::new(r(10), r(0)));
    let vertical = strict_segment!(Point2::new(right.clone(), r(0)), Point2::new(right, r(10)));

    let touch = hyperlimit::classify_segment_intersection_with_facts(
        horizontal.start(),
        horizontal.end(),
        vertical.start(),
        vertical.end(),
        horizontal.facts().segment,
        vertical.facts().segment,
        PredicatePolicy::APPROXIMATE_512,
    );
    assert!(matches!(
        touch,
        PredicateOutcome::Decided {
            value: SegmentIntersection::EndpointTouch,
            certainty: Certainty::Approximate,
            ..
        }
    ));
    assert!(matches!(
        hyperlimit::classify_segment_intersection_with_facts(
            horizontal.start(),
            horizontal.end(),
            vertical.start(),
            vertical.end(),
            horizontal.facts().segment,
            vertical.facts().segment,
            PredicatePolicy::STRICT,
        ),
        PredicateOutcome::Unknown { .. }
    ));
}

/// An unresolved logarithmic zero cannot authorize a width, offset, weight, radius,
/// detour, time or ordered box. Check the specific diagnostic at each entry point.
#[test]
fn strict_policy_rejects_unresolved_scalar_construction_guards() {
    use hyperlimit::{Escalation, RefinementNeed};
    use hyperpath::BoardBoundsError;

    let undecidable_zero = ((Real::pi() * Real::e()).ln().unwrap())
        - (Real::pi().ln().unwrap() + Real::e().ln().unwrap());
    let segment = strict_segment!(p(0, 0), p(10, 0));

    assert_eq!(
        strict_new!(SweptLineSegment;
            segment.clone(),
            undecidable_zero.clone(),
        )
        .unwrap_err(),
        hyperpath::DimensionError::Unresolved {
            needed: hyperlimit::RefinementNeed::RealRefinement,
            stage: hyperlimit::Escalation::Undecided
        }
    );
    assert_eq!(
        offset_axis_aligned_segment(
            &segment,
            undecidable_zero.clone(),
            OffsetSide::Left,
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        LineOffsetError::PredicateUnresolved
    );
    assert_eq!(
        strict_new!(RationalQuadraticBezier;
            p(0, 0),
            p(1, 1),
            p(2, 0),
            undecidable_zero.clone(),
        )
        .unwrap_err(),
        RationalQuadraticBezierError::PredicateUnresolved
    );
    assert_eq!(
        strict_new!(PcbCircularBoardOutline; p(0, 0), undecidable_zero.clone()).unwrap_err(),
        hyperpath::DimensionError::Unresolved {
            needed: hyperlimit::RefinementNeed::RealRefinement,
            stage: hyperlimit::Escalation::Undecided
        }
    );
    assert_eq!(
        single_detour_meander(
            &segment,
            undecidable_zero.clone(),
            OffsetSide::Left,
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        MeanderError::PredicateUnresolved
    );
    assert_eq!(
        certify_constant_feed_time(&[segment], r(1), undecidable_zero, PredicatePolicy::STRICT,)
            .unwrap_err(),
        RouteCertificationError::PredicateUnresolved
    );

    let left = (Real::pi() * Real::e()).ln().unwrap();
    let right = Real::pi().ln().unwrap() + Real::e().ln().unwrap();
    assert_eq!(
        strict_new!(RectangularPocket;
            Point2::new(left.clone(), r(0)),
            Point2::new(right.clone(), r(1)),
        )
        .unwrap_err(),
        RectangularPocketError::PredicateUnresolved
    );
    assert_eq!(
        strict_new!(PcbBoardOutline;
            Point2::new(left, r(0)),
            Point2::new(right, r(1)),
        )
        .unwrap_err(),
        BoardBoundsError::Unresolved {
            axis: Axis::X,
            needed: RefinementNeed::RealRefinement,
            stage: Escalation::Undecided,
        }
    );
}

/// On a leftward segment the larger x coordinate comes first in parameter order.
#[test]
fn segment_parameter_order_respects_reversed_direction() {
    let segment = strict_segment!(p(10, 0), p(0, 0));

    assert_eq!(
        segment.compare_points_along(&p(8, 0), &p(2, 0), PredicatePolicy::STRICT),
        SegmentParameterOrder::Before
    );
    assert_eq!(
        segment.compare_points_along(&p(2, 0), &p(8, 0), PredicatePolicy::STRICT),
        SegmentParameterOrder::After
    );
}

/// Four segments yield six pair reports. The crossing divides the
/// common interval into two edges. Each must retain both horizontal
/// sources. The open graph has no face.
#[test]
fn line_arrangement_splits_crossings_touches_and_overlaps() {
    let horizontal = strict_segment!(p(0, 0), p(10, 0));
    let vertical = strict_segment!(p(5, -5), p(5, 5));
    let endpoint_touch = strict_segment!(p(10, 0), p(12, 2));
    let overlap = strict_segment!(p(3, 0), p(8, 0));

    let report = arrange_line_segments(
        &[horizontal, vertical, endpoint_touch, overlap],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.events.len(), 6);
    assert_eq!(report.events[0].class, SegmentIntersection::Proper);
    assert_eq!(report.events[0].point.as_ref().unwrap(), &p(5, 0));
    assert_eq!(report.events[1].class, SegmentIntersection::EndpointTouch);
    assert_eq!(report.events[1].point.as_ref().unwrap(), &p(10, 0));
    assert_eq!(
        report.events[2].class,
        SegmentIntersection::CollinearOverlap
    );
    assert_eq!(report.events[2].overlap.as_ref().unwrap().start(), &p(3, 0));
    assert_eq!(report.events[2].overlap.as_ref().unwrap().end(), &p(8, 0));

    assert_eq!(
        report.breakpoints[0]
            .iter()
            .map(|breakpoint| breakpoint.point.clone())
            .collect::<Vec<_>>(),
        vec![p(0, 0), p(3, 0), p(5, 0), p(8, 0), p(10, 0)]
    );
    assert!(report.fragments.iter().any(|fragment| {
        fragment.source_segment == 0
            && fragment.segment.start() == &p(3, 0)
            && fragment.segment.end() == &p(5, 0)
    }));
    assert!(report.fragments.iter().any(|fragment| {
        fragment.source_segment == 1
            && fragment.segment.start() == &p(5, -5)
            && fragment.segment.end() == &p(5, 0)
    }));
    assert_eq!(report.cell_graph.vertices.len(), 8);
    assert!(
        report
            .cell_graph
            .edges
            .iter()
            .any(|edge| edge.fragments.len() > 1)
    );
    let shared = report
        .cell_graph
        .edges
        .iter()
        .filter(|e| e.fragments.len() > 1);
    assert_eq!(shared.clone().count(), 2);
    for (a, b) in [(3, 5), (5, 8)] {
        let edge = shared
            .clone()
            .find(|e| {
                report.cell_graph.vertices[e.start].point == p(a, 0)
                    && report.cell_graph.vertices[e.end].point == p(b, 0)
            })
            .unwrap();
        let sources = edge
            .fragments
            .iter()
            .map(|&i| report.fragments[i].source_segment)
            .collect::<Vec<_>>();
        assert_eq!(sources, [0, 3]);
    }
    assert!(report.cell_graph.faces.is_empty());
}

/// Each corner of the side-four square has two departures. The opposite boundary walks have
/// signed doubled areas 32 and −32.
#[test]
fn line_arrangement_cell_graph_schedules_square_faces() {
    let bottom = strict_segment!(p(0, 0), p(4, 0));
    let right = strict_segment!(p(4, 0), p(4, 4));
    let top = strict_segment!(p(4, 4), p(0, 4));
    let left = strict_segment!(p(0, 4), p(0, 0));

    let report =
        arrange_line_segments(&[bottom, right, top, left], PredicatePolicy::STRICT).unwrap();

    assert_eq!(report.fragments.len(), 4);
    assert_eq!(report.cell_graph.vertices.len(), 4);
    assert_eq!(report.cell_graph.edges.len(), 4);
    assert_eq!(report.cell_graph.half_edges.len(), 8);
    assert_eq!(report.cell_graph.faces.len(), 2);
    assert!(
        report
            .cell_graph
            .vertices
            .iter()
            .all(|vertex| vertex.outgoing_half_edges.len() == 2)
    );
    assert!(report.cell_graph.faces.iter().any(|face| {
        face.class == LineArrangementCellFaceClass::Bounded && face.signed_area_twice == r(32)
    }));
    assert!(report.cell_graph.faces.iter().any(|face| {
        face.class == LineArrangementCellFaceClass::Exterior && face.signed_area_twice == r(-32)
    }));
}

/// A corner-to-corner diagonal introduces one edge and divides the bounded square into
/// equal triangles while preserving the exterior walk.
#[test]
fn line_arrangement_cell_graph_splits_square_by_diagonal() {
    let bottom = strict_segment!(p(0, 0), p(4, 0));
    let right = strict_segment!(p(4, 0), p(4, 4));
    let top = strict_segment!(p(4, 4), p(0, 4));
    let left = strict_segment!(p(0, 4), p(0, 0));
    let diagonal = strict_segment!(p(0, 0), p(4, 4));

    let report = arrange_line_segments(
        &[bottom, right, top, left, diagonal],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    let bounded_faces = report
        .cell_graph
        .faces
        .iter()
        .filter(|face| face.class == LineArrangementCellFaceClass::Bounded)
        .collect::<Vec<_>>();
    assert_eq!(report.cell_graph.vertices.len(), 4);
    assert_eq!(report.cell_graph.edges.len(), 5);
    assert_eq!(report.cell_graph.faces.len(), 3);
    assert_eq!(bounded_faces.len(), 2);
    assert!(
        bounded_faces
            .iter()
            .all(|face| face.signed_area_twice == r(16))
    );
    assert!(report.cell_graph.faces.iter().any(|face| {
        face.class == LineArrangementCellFaceClass::Exterior && face.signed_area_twice == r(-32)
    }));
}

/// A zero-length input must identify its source index before any face scheduling.
#[test]
fn line_arrangement_rejects_degenerate_segment() {
    assert_eq!(
        arrange_line_segments(
            &[strict_segment!(p(1, 1), p(1, 1))],
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        LineArrangementError::DegenerateSegment { segment: 0 }
    );
}

/// The diagonals meet halfway at (3,1). Preserve the first source’s unreduced projection
/// ratio 20/40 and both pairs of fragments.
#[test]
fn line_arrangement_handles_rational_proper_crossing() {
    #[cfg(feature = "dispatch-trace")]
    let _recording = {
        hyperreal::dispatch_trace::reset();
        hyperreal::dispatch_trace::recording_scope()
    };

    let shallow = strict_segment!(p(0, 0), p(6, 2));
    let steep = strict_segment!(p(0, 2), p(6, 0));

    let report = arrange_line_segments(&[shallow, steep], PredicatePolicy::STRICT).unwrap();

    assert_eq!(report.events[0].class, SegmentIntersection::Proper);
    assert_eq!(report.events[0].point.as_ref().unwrap(), &p(3, 1));
    assert_eq!(report.breakpoints[0][1].point, p(3, 1));
    assert_eq!(report.breakpoints[0][1].parameter_numerator, r(20));
    assert_eq!(report.breakpoints[0][1].parameter_denominator, r(40));
    assert_eq!(report.fragments.len(), 4);
    #[cfg(feature = "dispatch-trace")]
    {
        let trace = hyperreal::dispatch_trace::take_trace();
        assert_eq!(
            trace.path_count(
                "hyperlimit",
                "line-intersection-point",
                "exact-dyadic-stack"
            ),
            1
        );
        assert_eq!(trace.correlation_summary().approximation_events, 0);
    }
}
