//! Follow line contacts through rational quadratic restriction, the
//! three area integrals and the ordering of repeated inverse visits.
//! The line can have tied parameters even when the curve order is strict.

use super::{p, pq, r, represented_roots::assert_selects, rq};
use hyperlimit::{Point2, PredicatePolicy, compare_reals};
use hyperpath::{
    CurveArrangementCellEdgeKind, CurveArrangementCellFaceClass, LinePathSegment,
    LineRationalQuadraticBezierAlgebraicBreakpointDomain,
    LineRationalQuadraticBezierAlgebraicBreakpointOrderClass,
    LineRationalQuadraticBezierAlgebraicBreakpointSequenceBlocker,
    LineRationalQuadraticBezierAlgebraicBreakpointSequenceClass,
    LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource,
    LineRationalQuadraticBezierAlgebraicSourceSpanBoundary,
    LineRationalQuadraticBezierIntersectionClass, LineRationalQuadraticBezierInverseBoundarySource,
    LineRationalQuadraticBezierInverseRootDomain,
    LineRationalQuadraticBezierSupportOverlapMonotonicity, RationalQuadraticBezier,
    arrange_line_segments_with_rational_quadratic_beziers,
    intersect_axis_aligned_line_rational_quadratic_bezier,
    intersect_line_rational_quadratic_bezier,
};
use hyperreal::Real;

/// The unit-weight conic reaches height three at t=1/4 and t=3/4.
#[test]
fn line_rational_quadratic_bezier_intersection_finds_exact_conic_secants() {
    let conic = strict_new!(RationalQuadraticBezier; p(0, 0), p(4, 8), p(8, 0), r(1)).unwrap();
    let line = strict_segment!(p(0, 3), p(8, 3));

    let report = intersect_axis_aligned_line_rational_quadratic_bezier(
        &line,
        &conic,
        PredicatePolicy::STRICT,
    );

    assert_eq!(
        report.class,
        LineRationalQuadraticBezierIntersectionClass::TwoPoints
    );
    assert_eq!(report.intersections.len(), 2);
    assert_eq!(report.intersections[0].parameter, rq(1, 4));
    assert_eq!(report.intersections[0].point, p(2, 3));
    assert_eq!(report.intersections[1].parameter, rq(3, 4));
    assert_eq!(report.intersections[1].point, p(6, 3));
}

/// The unit-weight arch has nonzero horizontal velocity at its unique height-two
/// visit.
#[test]
fn line_rational_quadratic_bezier_intersection_classifies_tangent() {
    let conic = strict_new!(RationalQuadraticBezier; p(0, 0), p(4, 4), p(8, 0), r(1)).unwrap();
    let line = strict_segment!(p(0, 2), p(8, 2));

    let report = intersect_axis_aligned_line_rational_quadratic_bezier(
        &line,
        &conic,
        PredicatePolicy::STRICT,
    );

    assert_eq!(
        report.class,
        LineRationalQuadraticBezierIntersectionClass::Tangent
    );
    assert_eq!(report.intersections.len(), 1);
    assert_eq!(report.intersections[0].parameter, rq(1, 2));
    assert_eq!(report.intersections[0].point, p(4, 2));
}

/// Keep both projected diagonal contacts even when the axial predicate declines.
#[test]
fn line_rational_quadratic_bezier_intersection_solves_general_diagonal_secant() {
    let conic = strict_new!(RationalQuadraticBezier; p(0, 0), p(2, 4), p(4, 0), r(1)).unwrap();
    let line = strict_segment!(p(0, 1), p(8, 5));

    let axis_report = intersect_axis_aligned_line_rational_quadratic_bezier(
        &line,
        &conic,
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        axis_report.class,
        LineRationalQuadraticBezierIntersectionClass::Unknown
    );

    let report = intersect_line_rational_quadratic_bezier(&line, &conic, PredicatePolicy::STRICT);

    assert_eq!(
        report.class,
        LineRationalQuadraticBezierIntersectionClass::TwoPoints
    );
    assert_eq!(report.intersections.len(), 2);
    assert_eq!(report.intersections[0].parameter, rq(1, 4));
    assert_eq!(report.intersections[0].point, pq(1, 1, 3, 2));
    assert_eq!(report.intersections[1].parameter, rq(1, 2));
    assert_eq!(report.intersections[1].point, p(2, 2));
}

/// The conic touches the diagonal at t=1/4 with nonzero velocity.
#[test]
fn line_rational_quadratic_bezier_intersection_solves_general_diagonal_tangent() {
    let conic = strict_new!(RationalQuadraticBezier; p(0, 0), p(2, 4), p(4, 0), r(1)).unwrap();
    let line = strict_segment!(pq(0, 1, 1, 2), pq(3, 1, 7, 2));

    let report = intersect_line_rational_quadratic_bezier(&line, &conic, PredicatePolicy::STRICT);

    assert_eq!(
        report.class,
        LineRationalQuadraticBezierIntersectionClass::Tangent
    );
    assert_eq!(report.intersections.len(), 1);
    assert_eq!(report.intersections[0].parameter, rq(1, 4));
    assert_eq!(report.intersections[0].point, pq(1, 1, 3, 2));
}

/// Invert a clipped diagonal segment on an affine unit-weight conic.
#[test]
fn line_rational_quadratic_bezier_intersection_promotes_general_collinear_overlap() {
    let conic = strict_new!(RationalQuadraticBezier; p(0, 0), p(2, 2), p(4, 4), r(1)).unwrap();
    let line = strict_segment!(p(1, 1), p(3, 3));

    let report = intersect_line_rational_quadratic_bezier(&line, &conic, PredicatePolicy::STRICT);

    assert_eq!(
        report.class,
        LineRationalQuadraticBezierIntersectionClass::Overlap
    );
    assert_eq!(report.intersections.len(), 2);
    assert_eq!(report.intersections[0].parameter, rq(1, 4));
    assert_eq!(report.intersections[0].point, p(1, 1));
    assert_eq!(report.intersections[1].parameter, rq(3, 4));
    assert_eq!(report.intersections[1].point, p(3, 3));
    assert!(report.support_overlap.is_none());
}

/// Restrict the diagonal conic at the segment ends and keep the line whole.
#[test]
fn line_rational_quadratic_bezier_arrangement_splits_general_collinear_overlap() {
    let conic = strict_new!(RationalQuadraticBezier; p(0, 0), p(2, 2), p(4, 4), r(1)).unwrap();
    let line = strict_segment!(p(1, 1), p(3, 3));

    let report = arrange_line_segments_with_rational_quadratic_beziers(
        &[line],
        &[conic],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(
        report.events[0].class,
        LineRationalQuadraticBezierIntersectionClass::Overlap
    );
    assert_eq!(report.line_breakpoints[0].len(), 2);
    assert_eq!(report.conic_breakpoints[0].len(), 4);
    assert_eq!(report.conic_fragments.len(), 3);
    assert_eq!(report.conic_breakpoints[0][1].parameter, rq(1, 4));
    assert_eq!(report.conic_breakpoints[0][2].parameter, rq(3, 4));
}

/// A reversing diagonal conic cannot supply a unique overlap traversal.
#[test]
fn line_rational_quadratic_bezier_intersection_keeps_general_nonmonotone_overlap_unknown() {
    let conic = strict_new!(RationalQuadraticBezier; p(0, 0), p(4, 4), p(0, 0), r(1)).unwrap();
    let line = strict_segment!(p(1, 1), p(3, 3));

    let report = intersect_line_rational_quadratic_bezier(&line, &conic, PredicatePolicy::STRICT);

    assert_eq!(
        report.class,
        LineRationalQuadraticBezierIntersectionClass::Unknown
    );
    assert!(report.intersections.is_empty());
    assert!(report.support_overlap.is_none());
}

/// The horizontal secant cuts the unit-weight conic at (2, 3) and (6, 3). Check shared
/// endpoints, family attribution, twin links and both face walks.
#[test]
fn line_rational_quadratic_bezier_arrangement_emits_homogeneous_fragments() {
    let conic = strict_new!(RationalQuadraticBezier; p(0, 0), p(4, 8), p(8, 0), r(1)).unwrap();
    let line = strict_segment!(p(0, 3), p(8, 3));

    let report = arrange_line_segments_with_rational_quadratic_beziers(
        &[line],
        &[conic],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(
        report.events[0].class,
        LineRationalQuadraticBezierIntersectionClass::TwoPoints
    );
    assert_eq!(report.line_breakpoints[0].len(), 4);
    assert_eq!(report.conic_breakpoints[0].len(), 4);
    assert_eq!(report.line_fragments.len(), 3);
    assert_eq!(report.conic_fragments.len(), 3);
    assert_eq!(report.conic_breakpoints[0][1].parameter, rq(1, 4));
    assert_eq!(report.conic_breakpoints[0][2].parameter, rq(3, 4));
    assert_eq!(report.conic_fragments[0].end.point, p(2, 3));
    assert_eq!(report.conic_fragments[1].start.point, p(2, 3));
    assert_eq!(report.conic_fragments[1].end.point, p(6, 3));
    assert_eq!(report.conic_fragments[2].start.point, p(6, 3));
    assert_eq!(report.cell_graph.vertices.len(), 6);
    assert_eq!(report.cell_graph.edges.len(), 6);
    assert_eq!(report.cell_graph.half_edges.len(), 12);
    assert_eq!(report.cell_graph.faces.len(), 2);
    assert!(
        report
            .cell_graph
            .faces
            .iter()
            .any(|face| face.class == CurveArrangementCellFaceClass::Bounded)
    );
    assert!(
        report
            .cell_graph
            .faces
            .iter()
            .any(|face| face.class == CurveArrangementCellFaceClass::Exterior)
    );
    assert_eq!(
        report
            .cell_graph
            .edges
            .iter()
            .filter(|edge| edge.kind == CurveArrangementCellEdgeKind::Line)
            .count(),
        3
    );
    assert_eq!(
        report
            .cell_graph
            .edges
            .iter()
            .filter(|edge| edge.kind == CurveArrangementCellEdgeKind::RationalQuadraticBezier)
            .count(),
        3
    );
    for edge in &report.cell_graph.edges {
        assert_eq!(edge.fragments.len(), 1);
    }
    for (half_edge_index, half_edge) in report.cell_graph.half_edges.iter().enumerate() {
        assert_eq!(
            report.cell_graph.half_edges[half_edge.twin].twin,
            half_edge_index
        );
        assert!(half_edge.next.is_some());
    }
}

/// Intersect y = 1 + x/2 with the unit-weight arch. Each source splits into three pieces
/// at conic parameters 1/4 and 1/2.
#[test]
fn line_rational_quadratic_bezier_arrangement_splits_general_diagonal_secant() {
    let conic = strict_new!(RationalQuadraticBezier; p(0, 0), p(2, 4), p(4, 0), r(1)).unwrap();
    let line = strict_segment!(p(0, 1), p(8, 5));

    let report = arrange_line_segments_with_rational_quadratic_beziers(
        &[line],
        &[conic],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(
        report.events[0].class,
        LineRationalQuadraticBezierIntersectionClass::TwoPoints
    );
    assert_eq!(report.line_breakpoints[0].len(), 4);
    assert_eq!(report.conic_breakpoints[0].len(), 4);
    assert_eq!(report.conic_breakpoints[0][1].parameter, rq(1, 4));
    assert_eq!(report.conic_breakpoints[0][1].point, pq(1, 1, 3, 2));
    assert_eq!(report.conic_breakpoints[0][2].parameter, rq(1, 2));
    assert_eq!(report.conic_breakpoints[0][2].point, p(2, 2));
    assert_eq!(report.line_fragments.len(), 3);
    assert_eq!(report.conic_fragments.len(), 3);
    assert_eq!(
        report.cell_graph.half_edges.len(),
        report.cell_graph.edges.len() * 2
    );
}

/// The unit-weight conic has the same height 16t(1−t) and doubled area 128/3.
#[test]
fn line_rational_quadratic_bezier_cell_graph_integrates_polynomial_weight_conic_area() {
    let conic = strict_new!(RationalQuadraticBezier; p(0, 0), p(4, 8), p(8, 0), r(1)).unwrap();
    let chord = strict_segment!(p(0, 0), p(8, 0));

    let report = arrange_line_segments_with_rational_quadratic_beziers(
        &[chord],
        &[conic],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(
        report.events[0].class,
        LineRationalQuadraticBezierIntersectionClass::TwoPoints
    );
    assert_eq!(report.line_fragments.len(), 1);
    assert_eq!(report.conic_fragments.len(), 1);
    assert_eq!(report.cell_graph.vertices.len(), 2);
    assert_eq!(report.cell_graph.edges.len(), 2);
    assert_eq!(report.cell_graph.half_edges.len(), 4);
    assert_eq!(report.cell_graph.faces.len(), 2);
    assert_eq!(
        report.cell_graph.edges[1].kind,
        CurveArrangementCellEdgeKind::RationalQuadraticBezier
    );
    assert!(report.cell_graph.faces.iter().any(|face| {
        face.class == CurveArrangementCellFaceClass::Bounded && face.signed_area_twice == rq(128, 3)
    }));
    assert!(report.cell_graph.faces.iter().any(|face| {
        face.class == CurveArrangementCellFaceClass::Exterior
            && face.signed_area_twice == -rq(128, 3)
    }));
}

/// Weight one half produces a negative denominator discriminant. Check both walk signs.
#[test]
fn line_rational_quadratic_bezier_cell_graph_integrates_atan_branch_conic_area() {
    let conic = strict_new!(RationalQuadraticBezier; p(0, 0), p(4, 8), p(8, 0), rq(1, 2)).unwrap();
    let chord = strict_segment!(p(0, 0), p(8, 0));

    let report = arrange_line_segments_with_rational_quadratic_beziers(
        &[chord],
        &[conic],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(
        report.events[0].class,
        LineRationalQuadraticBezierIntersectionClass::TwoPoints
    );
    assert_eq!(report.line_fragments.len(), 1);
    assert_eq!(report.conic_fragments.len(), 1);
    assert_eq!(report.cell_graph.vertices.len(), 2);
    assert_eq!(report.cell_graph.edges.len(), 2);
    assert_eq!(report.cell_graph.half_edges.len(), 4);
    assert_eq!(report.cell_graph.faces.len(), 2);
    let bounded = report
        .cell_graph
        .faces
        .iter()
        .find(|face| face.class == CurveArrangementCellFaceClass::Bounded)
        .unwrap();
    let exterior = report
        .cell_graph
        .faces
        .iter()
        .find(|face| face.class == CurveArrangementCellFaceClass::Exterior)
        .unwrap();
    assert_eq!(
        compare_reals(
            &bounded.signed_area_twice,
            &Real::zero(),
            PredicatePolicy::STRICT
        )
        .value(),
        Some(std::cmp::Ordering::Greater)
    );
    assert_eq!(
        compare_reals(
            &exterior.signed_area_twice,
            &Real::zero(),
            PredicatePolicy::STRICT
        )
        .value(),
        Some(std::cmp::Ordering::Less)
    );
}

/// Weight two gives real denominator roots outside the interval. Both signed walks must survive.
#[test]
fn line_rational_quadratic_bezier_cell_graph_integrates_log_branch_conic_area() {
    let conic = strict_new!(RationalQuadraticBezier; p(0, 0), p(4, 8), p(8, 0), r(2)).unwrap();
    let chord = strict_segment!(p(0, 0), p(8, 0));

    let report = arrange_line_segments_with_rational_quadratic_beziers(
        &[chord],
        &[conic],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(
        report.events[0].class,
        LineRationalQuadraticBezierIntersectionClass::TwoPoints
    );
    assert_eq!(report.line_fragments.len(), 1);
    assert_eq!(report.conic_fragments.len(), 1);
    assert_eq!(report.cell_graph.vertices.len(), 2);
    assert_eq!(report.cell_graph.edges.len(), 2);
    assert_eq!(report.cell_graph.half_edges.len(), 4);
    assert_eq!(report.cell_graph.faces.len(), 2);
    let bounded = report
        .cell_graph
        .faces
        .iter()
        .find(|face| face.class == CurveArrangementCellFaceClass::Bounded)
        .unwrap();
    let exterior = report
        .cell_graph
        .faces
        .iter()
        .find(|face| face.class == CurveArrangementCellFaceClass::Exterior)
        .unwrap();
    assert_eq!(
        compare_reals(
            &bounded.signed_area_twice,
            &Real::zero(),
            PredicatePolicy::STRICT
        )
        .value(),
        Some(std::cmp::Ordering::Greater)
    );
    assert_eq!(
        compare_reals(
            &exterior.signed_area_twice,
            &Real::zero(),
            PredicatePolicy::STRICT
        )
        .value(),
        Some(std::cmp::Ordering::Less)
    );
}

/// A weight-two collinear conic inverts 28/11 and 60/11 directly at 1/4 and 3/4.
#[test]
fn line_rational_quadratic_bezier_arrangement_splits_monotone_support_overlap() {
    let conic = strict_new!(RationalQuadraticBezier; p(0, 0), p(4, 0), p(8, 0), r(2)).unwrap();
    let line = strict_segment!(Point2::new(rq(28, 11), r(0)), Point2::new(rq(60, 11), r(0)));

    let report = arrange_line_segments_with_rational_quadratic_beziers(
        &[line],
        &[conic],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(
        report.events[0].class,
        LineRationalQuadraticBezierIntersectionClass::Overlap
    );
    assert_eq!(
        report.events[0]
            .intersection
            .support_overlap
            .as_ref()
            .unwrap()
            .monotonicity,
        LineRationalQuadraticBezierSupportOverlapMonotonicity::Monotone
    );
    assert!(
        report.events[0]
            .intersection
            .support_overlap
            .as_ref()
            .unwrap()
            .inverse_boundary_roots
            .is_empty()
    );
    assert_eq!(report.support_overlaps.len(), 1);
    assert_eq!(report.line_breakpoints[0].len(), 2);
    assert_eq!(report.conic_breakpoints[0].len(), 4);
    assert_eq!(report.conic_breakpoints[0][1].parameter, rq(1, 4));
    assert_eq!(report.conic_breakpoints[0][2].parameter, rq(3, 4));
    assert_eq!(report.conic_fragments.len(), 3);
}

/// The returning conic x = 16t(1−t) visits x = 1 at (2 ± √3)/4
/// and x = 3 at the quarter points. Check all four selected roots
/// and the five resulting boxes. Two ties block a strict line order.
#[test]
fn line_rational_quadratic_bezier_arrangement_keeps_nonmonotone_support_overlap_unknown() {
    let conic = strict_new!(RationalQuadraticBezier; p(0, 0), p(8, 0), p(0, 0), r(1)).unwrap();
    let line = strict_segment!(p(1, 0), p(3, 0));

    let report = arrange_line_segments_with_rational_quadratic_beziers(
        &[line],
        &[conic],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(
        report.events[0].class,
        LineRationalQuadraticBezierIntersectionClass::Unknown
    );
    let support_overlap = report.events[0]
        .intersection
        .support_overlap
        .as_ref()
        .unwrap();
    assert_eq!(
        support_overlap.monotonicity,
        LineRationalQuadraticBezierSupportOverlapMonotonicity::NonMonotone
    );
    assert_eq!(
        support_overlap.hodograph_numerator_controls,
        [r(8), r(0), r(-8)]
    );
    assert_eq!(support_overlap.inverse_boundary_roots.len(), 2);
    assert_eq!(
        support_overlap.inverse_boundary_roots[0].source,
        LineRationalQuadraticBezierInverseBoundarySource::SegmentStart
    );
    assert_eq!(support_overlap.inverse_boundary_roots[0].value, r(1));
    assert_eq!(support_overlap.inverse_boundary_roots[0].roots.len(), 2);
    assert!(
        support_overlap.inverse_boundary_roots[0]
            .roots
            .iter()
            .all(|root| {
                root.parameter_domain
                    == LineRationalQuadraticBezierInverseRootDomain::InsideUnitInterval
            })
    );
    assert_eq!(
        support_overlap.inverse_boundary_roots[1].source,
        LineRationalQuadraticBezierInverseBoundarySource::SegmentEnd
    );
    assert_eq!(support_overlap.inverse_boundary_roots[1].value, r(3));
    assert_eq!(support_overlap.inverse_boundary_roots[1].roots.len(), 2);
    assert!(
        support_overlap.inverse_boundary_roots[1]
            .roots
            .iter()
            .all(|root| {
                root.parameter_domain
                    == LineRationalQuadraticBezierInverseRootDomain::InsideUnitInterval
            })
    );
    assert_eq!(report.support_overlaps.len(), 1);
    assert_eq!(
        report.support_overlaps[0].overlap.monotonicity,
        LineRationalQuadraticBezierSupportOverlapMonotonicity::NonMonotone
    );
    assert_eq!(
        report.support_overlaps[0]
            .overlap
            .inverse_boundary_roots
            .len(),
        2
    );
    assert_eq!(report.algebraic_breakpoints.len(), 4);
    assert!(
        report
            .algebraic_breakpoints
            .iter()
            .all(|breakpoint| breakpoint.domain
                == LineRationalQuadraticBezierAlgebraicBreakpointDomain::InsideLineAndCurve)
    );
    assert_eq!(
        report.algebraic_breakpoints[0].boundary_source,
        LineRationalQuadraticBezierInverseBoundarySource::SegmentStart
    );
    assert_eq!(report.algebraic_breakpoints[0].boundary_value, r(1));
    assert_eq!(report.algebraic_breakpoints[0].point, p(1, 0));
    assert_eq!(report.algebraic_breakpoints[0].line_parameter, r(0));
    assert_eq!(
        report.algebraic_breakpoints[2].boundary_source,
        LineRationalQuadraticBezierInverseBoundarySource::SegmentEnd
    );
    assert_eq!(report.algebraic_breakpoints[2].boundary_value, r(3));
    assert_eq!(report.algebraic_breakpoints[2].point, p(3, 0));
    assert_eq!(report.algebraic_breakpoints[2].line_parameter, r(1));
    assert_eq!(report.algebraic_breakpoint_orders.len(), 6);
    assert_eq!(
        report.algebraic_breakpoint_orders[0].order,
        LineRationalQuadraticBezierAlgebraicBreakpointOrderClass::Before
    );
    assert_eq!(
        report.algebraic_breakpoint_orders[1].order,
        LineRationalQuadraticBezierAlgebraicBreakpointOrderClass::Before
    );
    assert_eq!(
        report.algebraic_breakpoint_orders[2].order,
        LineRationalQuadraticBezierAlgebraicBreakpointOrderClass::Before
    );
    assert_eq!(
        report.algebraic_breakpoint_orders[3].order,
        LineRationalQuadraticBezierAlgebraicBreakpointOrderClass::After
    );
    assert_eq!(
        report.algebraic_breakpoint_orders[4].order,
        LineRationalQuadraticBezierAlgebraicBreakpointOrderClass::After
    );
    assert_eq!(
        report.algebraic_breakpoint_orders[5].order,
        LineRationalQuadraticBezierAlgebraicBreakpointOrderClass::Before
    );
    assert_eq!(report.algebraic_breakpoint_sequences.len(), 2);
    let curve_sequence = report
        .algebraic_breakpoint_sequences
        .iter()
        .find(|sequence| {
            sequence.source
                == LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource::Curve(0)
        })
        .unwrap();
    assert_eq!(
        curve_sequence.class,
        LineRationalQuadraticBezierAlgebraicBreakpointSequenceClass::Ordered
    );
    assert_eq!(curve_sequence.breakpoints, vec![0, 2, 3, 1]);
    let delta = r(3).sqrt().unwrap() * rq(1, 4);
    let visits = [
        rq(1, 2) - delta.clone(),
        rq(1, 4),
        rq(3, 4),
        rq(1, 2) + delta,
    ];
    for (&index, expected) in curve_sequence.breakpoints.iter().zip(visits) {
        assert_selects(
            &report.algebraic_breakpoints[index].conic_parameter,
            &expected,
        );
    }
    assert!(curve_sequence.blockers.is_empty());
    let line_sequence = report
        .algebraic_breakpoint_sequences
        .iter()
        .find(|sequence| {
            sequence.source == LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource::Line(0)
        })
        .unwrap();
    assert_eq!(
        line_sequence.class,
        LineRationalQuadraticBezierAlgebraicBreakpointSequenceClass::Ambiguous
    );
    assert_eq!(line_sequence.breakpoints, vec![0, 1, 2, 3]);
    assert_eq!(
        line_sequence.blockers,
        vec![
            LineRationalQuadraticBezierAlgebraicBreakpointSequenceBlocker::EqualOrder {
                left: 0,
                right: 1
            },
            LineRationalQuadraticBezierAlgebraicBreakpointSequenceBlocker::EqualOrder {
                left: 2,
                right: 3
            },
        ]
    );
    assert_eq!(report.algebraic_source_spans.len(), 5);
    let curve_spans: Vec<_> = report
        .algebraic_source_spans
        .iter()
        .filter(|span| {
            span.source == LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource::Curve(0)
        })
        .collect();
    assert_eq!(curve_spans.len(), 5);
    assert_eq!(
        curve_spans[0].left,
        LineRationalQuadraticBezierAlgebraicSourceSpanBoundary::SourceStart
    );
    assert_eq!(
        curve_spans[0].right,
        LineRationalQuadraticBezierAlgebraicSourceSpanBoundary::Breakpoint(0)
    );
    assert_eq!(
        curve_spans[4].left,
        LineRationalQuadraticBezierAlgebraicSourceSpanBoundary::Breakpoint(1)
    );
    assert_eq!(
        curve_spans[4].right,
        LineRationalQuadraticBezierAlgebraicSourceSpanBoundary::SourceEnd
    );
    assert!(
        report.algebraic_source_spans.iter().all(|span| span.source
            != LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource::Line(0))
    );
    assert_eq!(report.algebraic_endpoint_envelopes.len(), 5);
    for (envelope, (lo, hi)) in
        report
            .algebraic_endpoint_envelopes
            .iter()
            .zip([(0, 1), (1, 3), (3, 4), (1, 3), (0, 1)])
    {
        assert_eq!((&envelope.x_lower, &envelope.x_upper), (&r(lo), &r(hi)));
        assert_eq!((&envelope.y_lower, &envelope.y_upper), (&r(0), &r(0)));
    }
    assert!(
        report
            .algebraic_endpoint_envelopes
            .iter()
            .enumerate()
            .all(|(index, envelope)| envelope.span == index)
    );
    assert!(report.algebraic_endpoint_envelopes.iter().all(|envelope| {
        compare_reals(
            &envelope.x_lower,
            &envelope.x_upper,
            PredicatePolicy::STRICT,
        )
        .value()
        .is_some_and(std::cmp::Ordering::is_le)
            && compare_reals(
                &envelope.y_lower,
                &envelope.y_upper,
                PredicatePolicy::STRICT,
            )
            .value()
            .is_some_and(std::cmp::Ordering::is_le)
    }));
    assert!(
        report
            .algebraic_endpoint_envelopes
            .iter()
            .any(|envelope| envelope.x_upper == r(4)
                && envelope.y_lower == r(0)
                && envelope.y_upper == r(0))
    );
    assert!(
        report
            .algebraic_endpoint_envelopes
            .iter()
            .any(|envelope| envelope.x_lower == r(0)
                && envelope.x_upper == r(1)
                && envelope.y_lower == r(0)
                && envelope.y_upper == r(0))
    );
    assert!(
        report
            .algebraic_endpoint_envelopes
            .iter()
            .any(|envelope| envelope.x_lower == r(3)
                && envelope.x_upper == r(4)
                && envelope.y_lower == r(0)
                && envelope.y_upper == r(0))
    );
    assert_eq!(report.line_breakpoints[0].len(), 2);
    assert!(
        report
            .exact_algebraic_breakpoint_promotions
            .iter()
            .any(|promotion| promotion.parameter == rq(1, 4) && promotion.point == p(3, 0))
    );
    assert!(
        report
            .exact_algebraic_breakpoint_promotions
            .iter()
            .any(|promotion| promotion.parameter == rq(3, 4) && promotion.point == p(3, 0))
    );
    assert_eq!(report.conic_breakpoints[0].len(), 4);
    assert_eq!(report.conic_fragments.len(), 3);
}

/// Both boundaries lie beyond the peak. Preserve both attempted equations without
/// inventing spans.
#[test]
fn line_rational_quadratic_bezier_overlap_retains_empty_inverse_boundary_evidence() {
    let conic = strict_new!(RationalQuadraticBezier; p(0, 0), p(8, 0), p(0, 0), r(1)).unwrap();
    let line = strict_segment!(p(5, 0), p(6, 0));

    let report = arrange_line_segments_with_rational_quadratic_beziers(
        &[line],
        &[conic],
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let support_overlap = report.events[0]
        .intersection
        .support_overlap
        .as_ref()
        .unwrap();
    assert_eq!(
        support_overlap.monotonicity,
        LineRationalQuadraticBezierSupportOverlapMonotonicity::NonMonotone
    );
    assert_eq!(support_overlap.inverse_boundary_roots.len(), 2);
    assert_eq!(support_overlap.inverse_boundary_roots[0].value, r(5));
    assert!(support_overlap.inverse_boundary_roots[0].roots.is_empty());
    assert_eq!(support_overlap.inverse_boundary_roots[1].value, r(6));
    assert!(support_overlap.inverse_boundary_roots[1].roots.is_empty());
    assert!(report.algebraic_breakpoints.is_empty());
    assert!(report.algebraic_breakpoint_orders.is_empty());
    assert!(report.algebraic_breakpoint_sequences.is_empty());
    assert!(report.algebraic_source_spans.is_empty());
    assert!(report.algebraic_endpoint_envelopes.is_empty());
}

/// Check the provenance and native positions of both quarter-point promotions at x=3.
#[test]
fn line_rational_quadratic_bezier_arrangement_promotes_exact_algebraic_roots() {
    let conic = strict_new!(RationalQuadraticBezier; p(0, 0), p(8, 0), p(0, 0), r(1)).unwrap();
    let line = strict_segment!(p(0, 0), p(3, 0));

    let report = arrange_line_segments_with_rational_quadratic_beziers(
        &[line],
        &[conic],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(
        report.events[0].class,
        LineRationalQuadraticBezierIntersectionClass::Unknown
    );
    assert_eq!(report.support_overlaps.len(), 1);
    assert!(
        report
            .algebraic_breakpoints
            .iter()
            .all(|breakpoint| breakpoint.domain
                == LineRationalQuadraticBezierAlgebraicBreakpointDomain::InsideLineAndCurve)
    );
    assert!(
        report
            .exact_algebraic_breakpoint_promotions
            .iter()
            .any(|promotion| promotion.parameter == rq(1, 4) && promotion.point == p(3, 0))
    );
    assert!(
        report
            .exact_algebraic_breakpoint_promotions
            .iter()
            .any(|promotion| promotion.parameter == rq(3, 4) && promotion.point == p(3, 0))
    );
    assert!(
        report
            .exact_algebraic_breakpoint_promotions
            .iter()
            .all(|promotion| {
                report.algebraic_breakpoints[promotion.algebraic_breakpoint].curve
                    == promotion.curve
            })
    );
    assert_eq!(report.conic_breakpoints[0].len(), 4);
    assert_eq!(report.conic_breakpoints[0][1].parameter, rq(1, 4));
    assert_eq!(report.conic_breakpoints[0][1].point, p(3, 0));
    assert_eq!(report.conic_breakpoints[0][2].parameter, rq(3, 4));
    assert_eq!(report.conic_breakpoints[0][2].point, p(3, 0));
    assert_eq!(report.conic_fragments.len(), 3);
}
