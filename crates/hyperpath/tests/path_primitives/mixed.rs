//! Check how line fragments from different families share one chart.
//! Require separation or an admitted contact for each curve pair.
//! Keep source identity and root evidence through the merged schedule.

use super::{p, pq, r, rq};
use hyperlimit::PredicatePolicy;
use hyperpath::{
    ArcDirection, CubicBezier, CurveArrangementCellFaceClass, ExplicitArcPointClassification,
    ExplicitCircularArc, LineCubicBezierAlgebraicOverlapBreakpointDomain,
    LineCubicBezierAlgebraicOverlapBreakpointOrderClass,
    LineCubicBezierAlgebraicOverlapBreakpointSequenceClass,
    LineCubicBezierAlgebraicOverlapBreakpointSequenceSource, LineCubicBezierIntersectionClass,
    LineCubicBezierInverseBoundarySource, LineCubicBezierSupportOverlapMonotonicity,
    LineMixedBezierArrangementError, LinePathSegment,
    LineRationalQuadraticBezierAlgebraicBreakpointDomain,
    LineRationalQuadraticBezierAlgebraicBreakpointSequenceClass,
    LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource,
    LineRationalQuadraticBezierIntersectionClass, LineRationalQuadraticBezierInverseBoundarySource,
    LineRationalQuadraticBezierSupportOverlapMonotonicity, MixedCurveEndpointTangentClass,
    MixedCurveFragmentEndpoint, MixedCurveFragmentRef, MixedCurveFragmentSeparationClass,
    MixedCurveSourceRef, QuadraticBezier, RationalQuadraticBezier,
    arrange_line_segments_with_mixed_beziers, arrange_line_segments_with_mixed_curves,
};

/// Three separated arches on a common line induce five line fragments and three bounded
/// faces.
#[test]
fn line_mixed_bezier_arrangement_merges_line_breakpoints_across_curve_families() {
    let line = strict_segment!(p(0, 0), p(20, 0));
    let quadratic = QuadraticBezier::new(p(0, 0), p(2, 4), p(4, 0));
    let cubic = CubicBezier::new(p(8, 0), p(8, 3), p(12, 3), p(12, 0));
    let conic = strict_new!(RationalQuadraticBezier; p(16, 0), p(18, 4), p(20, 0), r(2)).unwrap();

    let report = arrange_line_segments_with_mixed_beziers(
        &[line],
        &[quadratic],
        &[cubic],
        &[conic],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.line_breakpoints[0].len(), 6);
    assert_eq!(report.line_fragments.len(), 5);
    assert_eq!(report.quadratic_fragments.len(), 1);
    assert_eq!(report.cubic_fragments.len(), 1);
    assert_eq!(report.rational_quadratic_fragments.len(), 1);
    assert_eq!(report.cell_graph.edges.len(), 8);
    assert_eq!(
        report.cell_graph.half_edges.len(),
        report.cell_graph.edges.len() * 2
    );
    assert_eq!(
        report
            .cell_graph
            .faces
            .iter()
            .filter(|face| face.class == CurveArrangementCellFaceClass::Bounded)
            .count(),
        3
    );
    assert_eq!(
        report.line_fragments[0].segment.start(),
        report.quadratic_fragments[0].curve.start()
    );
    assert_eq!(
        report.line_fragments[4].segment.end(),
        &report.rational_quadratic_fragments[0].end.point
    );
    assert_eq!(report.fragment_separations.len(), 3);
    assert!(
        report
            .fragment_separations
            .iter()
            .all(|separation| separation.class
                == MixedCurveFragmentSeparationClass::LeftBeforeRightX)
    );
    assert!(
        report
            .fragment_separations
            .iter()
            .any(
                |separation| separation.left_source == MixedCurveSourceRef::Quadratic(0)
                    && separation.right_source == MixedCurveSourceRef::Cubic(0)
            )
    );
}

/// Require both fragment identities when two arches share a chord and their boxes overlap.
#[test]
fn line_mixed_bezier_arrangement_rejects_uncertified_curve_curve_overlap() {
    let line = strict_segment!(p(0, 0), p(8, 0));
    let quadratic = QuadraticBezier::new(p(0, 0), p(4, 8), p(8, 0));
    let cubic = CubicBezier::new(p(0, 0), p(0, 4), p(8, 4), p(8, 0));

    let error = arrange_line_segments_with_mixed_beziers(
        &[line],
        &[quadratic],
        &[cubic],
        &[],
        PredicatePolicy::STRICT,
    )
    .unwrap_err();

    assert_eq!(
        error,
        LineMixedBezierArrangementError::UnsupportedCurveCurveInteraction {
            left: MixedCurveFragmentRef::Quadratic(0),
            right: MixedCurveFragmentRef::Cubic(0),
        }
    );
}

/// The quadratic reaches 1 while the cubic stays above it with minimum 13/8.
#[test]
fn line_mixed_bezier_arrangement_accepts_exact_bezier_extrema_box_separation() {
    let line = strict_segment!(p(0, 0), p(4, 0));
    let quadratic = QuadraticBezier::new(p(0, 0), p(2, 2), p(4, 0));
    let cubic = CubicBezier::new(p(0, 2), pq(1, 1, 3, 2), pq(3, 1, 3, 2), p(4, 2));

    let report = arrange_line_segments_with_mixed_beziers(
        &[line],
        &[quadratic],
        &[cubic],
        &[],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.quadratic_fragments.len(), 1);
    assert_eq!(report.cubic_fragments.len(), 1);
    assert_eq!(report.fragment_envelopes.len(), 2);
    let quadratic_envelope = report
        .fragment_envelopes
        .iter()
        .find(|envelope| envelope.fragment == MixedCurveFragmentRef::Quadratic(0))
        .unwrap();
    assert_eq!(quadratic_envelope.source, MixedCurveSourceRef::Quadratic(0));
    assert_eq!(quadratic_envelope.y_min, r(0));
    assert_eq!(quadratic_envelope.y_max, r(1));
    let cubic_envelope = report
        .fragment_envelopes
        .iter()
        .find(|envelope| envelope.fragment == MixedCurveFragmentRef::Cubic(0))
        .unwrap();
    assert_eq!(cubic_envelope.source, MixedCurveSourceRef::Cubic(0));
    assert_eq!(cubic_envelope.y_min, rq(13, 8));
    assert_eq!(cubic_envelope.y_max, r(2));
    assert!(report.fragment_separations.iter().any(|separation| {
        separation.left == MixedCurveFragmentRef::Quadratic(0)
            && separation.right == MixedCurveFragmentRef::Cubic(0)
            && separation.class == MixedCurveFragmentSeparationClass::LeftBelowRightY
    }));
}

/// A control at height zero still gives a conic minimum of 3/2 at weight 1/3, clearing the
/// quadratic peak at 1.
#[test]
fn line_mixed_bezier_arrangement_accepts_exact_conic_extrema_box_separation() {
    let line = strict_segment!(p(0, 0), p(4, 0));
    let quadratic = QuadraticBezier::new(p(0, 0), p(2, 2), p(4, 0));
    let conic = strict_new!(RationalQuadraticBezier; p(0, 2), p(2, 0), p(4, 2), rq(1, 3)).unwrap();

    let report = arrange_line_segments_with_mixed_beziers(
        &[line],
        &[quadratic],
        &[],
        &[conic],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.quadratic_fragments.len(), 1);
    assert_eq!(report.rational_quadratic_fragments.len(), 1);
    assert_eq!(report.fragment_envelopes.len(), 2);
    let quadratic_envelope = report
        .fragment_envelopes
        .iter()
        .find(|envelope| envelope.fragment == MixedCurveFragmentRef::Quadratic(0))
        .unwrap();
    assert_eq!(quadratic_envelope.source, MixedCurveSourceRef::Quadratic(0));
    assert_eq!(quadratic_envelope.y_min, r(0));
    assert_eq!(quadratic_envelope.y_max, r(1));
    let conic_envelope = report
        .fragment_envelopes
        .iter()
        .find(|envelope| envelope.fragment == MixedCurveFragmentRef::RationalQuadratic(0))
        .unwrap();
    assert_eq!(
        conic_envelope.source,
        MixedCurveSourceRef::RationalQuadratic(0)
    );
    assert_eq!(conic_envelope.y_min, rq(3, 2));
    assert_eq!(conic_envelope.y_max, r(2));
    assert!(report.fragment_separations.iter().any(|separation| {
        separation.left == MixedCurveFragmentRef::Quadratic(0)
            && separation.right == MixedCurveFragmentRef::RationalQuadratic(0)
            && separation.class == MixedCurveFragmentSeparationClass::LeftBelowRightY
    }));
}

/// Distinguish collinear and counterclockwise outgoing directions at the shared corner of
/// two opposing arches.
#[test]
fn line_mixed_bezier_arrangement_accepts_certified_endpoint_corner_contact() {
    let line = strict_segment!(p(0, 0), p(8, 0));
    let quadratic = QuadraticBezier::new(p(0, 0), p(2, 2), p(4, 0));
    let cubic = CubicBezier::new(p(4, 0), p(5, -1), p(7, -1), p(8, 0));

    let report = arrange_line_segments_with_mixed_beziers(
        &[line],
        &[quadratic],
        &[cubic],
        &[],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.quadratic_fragments.len(), 1);
    assert_eq!(report.cubic_fragments.len(), 1);
    assert!(report.fragment_separations.iter().any(|separation| {
        separation.class == MixedCurveFragmentSeparationClass::EndpointContact
            && separation.left == MixedCurveFragmentRef::Quadratic(0)
            && separation.right == MixedCurveFragmentRef::Cubic(0)
            && separation.left_endpoint == Some(MixedCurveFragmentEndpoint::End)
            && separation.right_endpoint == Some(MixedCurveFragmentEndpoint::Start)
            && separation.endpoint_tangent_class == Some(MixedCurveEndpointTangentClass::Collinear)
    }));
    assert!(
        report
            .cell_graph
            .vertices
            .iter()
            .any(|vertex| vertex.point == p(4, 0))
    );

    let noncollinear_quadratic = QuadraticBezier::new(p(0, 0), p(2, 1), p(4, 0));
    let noncollinear_cubic = CubicBezier::new(p(4, 0), p(5, -2), p(7, -2), p(8, 0));
    let noncollinear_report = arrange_line_segments_with_mixed_beziers(
        &[strict_segment!(p(0, 0), p(8, 0))],
        &[noncollinear_quadratic],
        &[noncollinear_cubic],
        &[],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert!(
        noncollinear_report
            .fragment_separations
            .iter()
            .any(|separation| separation.class
                == MixedCurveFragmentSeparationClass::EndpointContact
                && separation.endpoint_tangent_class
                    == Some(MixedCurveEndpointTangentClass::CounterClockwise))
    );
}

/// Two arches above a common axis share a box edge, exceeding the isolated corner
/// contract.
#[test]
fn line_mixed_bezier_arrangement_rejects_endpoint_edge_box_contact() {
    let line = strict_segment!(p(0, 0), p(8, 0));
    let quadratic = QuadraticBezier::new(p(0, 0), p(2, 2), p(4, 0));
    let cubic = CubicBezier::new(p(4, 0), p(5, 1), p(7, 1), p(8, 0));

    let error = arrange_line_segments_with_mixed_beziers(
        &[line],
        &[quadratic],
        &[cubic],
        &[],
        PredicatePolicy::STRICT,
    )
    .unwrap_err();

    assert_eq!(
        error,
        LineMixedBezierArrangementError::UnsupportedCurveCurveInteraction {
            left: MixedCurveFragmentRef::Quadratic(0),
            right: MixedCurveFragmentRef::Cubic(0),
        }
    );
}

/// Preserve all six inverse candidates and order the two in-domain roots without inserting
/// speculative cubic splits.
#[test]
fn line_mixed_bezier_arrangement_retains_cubic_algebraic_overlap_evidence() {
    let line = strict_segment!(p(2, 0), p(6, 0));
    let cubic = CubicBezier::new(p(0, 0), p(1, 0), p(7, 0), p(8, 0));

    let report = arrange_line_segments_with_mixed_beziers(
        &[line],
        &[],
        &[cubic],
        &[],
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let evidence = &report.cubic_algebraic_evidence;

    assert_eq!(
        report.cubic_events[0].class,
        LineCubicBezierIntersectionClass::Unknown
    );
    assert_eq!(evidence.support_overlaps.len(), 1);
    assert_eq!(
        evidence.support_overlaps[0].overlap.monotonicity,
        LineCubicBezierSupportOverlapMonotonicity::Monotone
    );
    assert_eq!(evidence.algebraic_overlap_breakpoints.len(), 6);
    assert!(
        evidence
            .algebraic_overlap_breakpoints
            .iter()
            .any(|breakpoint| breakpoint.boundary_source
                == LineCubicBezierInverseBoundarySource::SegmentStart
                && breakpoint.boundary_value == r(2)
                && breakpoint.point == p(2, 0)
                && breakpoint.domain
                    == LineCubicBezierAlgebraicOverlapBreakpointDomain::InsideLineAndCurve)
    );
    assert_eq!(evidence.algebraic_overlap_breakpoint_orders.len(), 1);
    assert_eq!(
        evidence.algebraic_overlap_breakpoint_orders[0].cubic_order,
        Some(LineCubicBezierAlgebraicOverlapBreakpointOrderClass::Before)
    );
    assert_eq!(
        evidence.algebraic_overlap_breakpoint_orders[0].line_order,
        Some(LineCubicBezierAlgebraicOverlapBreakpointOrderClass::Before)
    );
    assert_eq!(evidence.algebraic_overlap_breakpoint_sequences.len(), 2);
    assert!(
        evidence
            .algebraic_overlap_breakpoint_sequences
            .iter()
            .any(|sequence| sequence.source
                == LineCubicBezierAlgebraicOverlapBreakpointSequenceSource::Curve(0)
                && sequence.class
                    == LineCubicBezierAlgebraicOverlapBreakpointSequenceClass::Ordered
                && sequence.breakpoints.len() == 2)
    );
    assert_eq!(evidence.algebraic_overlap_source_spans.len(), 6);
    assert_eq!(evidence.algebraic_overlap_endpoint_envelopes.len(), 6);
    assert!(
        evidence
            .exact_algebraic_overlap_breakpoint_promotions
            .is_empty()
    );
    assert_eq!(report.line_breakpoints[0].len(), 2);
    assert_eq!(report.cubic_fragments.len(), 1);
}

/// The four unpromoted visits to two line boundaries partition the source evidence into
/// five spans.
#[test]
fn line_mixed_bezier_arrangement_retains_conic_algebraic_overlap_evidence() {
    let line = strict_segment!(p(1, 0), p(2, 0));
    let conic = strict_new!(RationalQuadraticBezier; p(0, 0), p(8, 0), p(0, 0), r(1)).unwrap();

    let report = arrange_line_segments_with_mixed_beziers(
        &[line],
        &[],
        &[],
        &[conic],
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let evidence = &report.rational_quadratic_algebraic_evidence;

    assert_eq!(
        report.rational_quadratic_events[0].class,
        LineRationalQuadraticBezierIntersectionClass::Unknown
    );
    assert_eq!(evidence.support_overlaps.len(), 1);
    assert_eq!(
        evidence.support_overlaps[0].overlap.monotonicity,
        LineRationalQuadraticBezierSupportOverlapMonotonicity::NonMonotone
    );
    assert_eq!(evidence.algebraic_breakpoints.len(), 4);
    assert!(
        evidence
            .algebraic_breakpoints
            .iter()
            .all(|breakpoint| breakpoint.domain
                == LineRationalQuadraticBezierAlgebraicBreakpointDomain::InsideLineAndCurve)
    );
    assert_eq!(
        evidence.algebraic_breakpoints[0].boundary_source,
        LineRationalQuadraticBezierInverseBoundarySource::SegmentStart
    );
    assert_eq!(evidence.algebraic_breakpoints[0].point, p(1, 0));
    assert_eq!(evidence.algebraic_breakpoint_orders.len(), 6);
    assert_eq!(evidence.algebraic_breakpoint_sequences.len(), 2);
    assert!(
        evidence
            .algebraic_breakpoint_sequences
            .iter()
            .any(|sequence| sequence.source
                == LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource::Curve(0)
                && sequence.class
                    == LineRationalQuadraticBezierAlgebraicBreakpointSequenceClass::Ordered
                && sequence.breakpoints == vec![0, 2, 3, 1])
    );
    assert_eq!(evidence.algebraic_source_spans.len(), 5);
    assert_eq!(evidence.algebraic_endpoint_envelopes.len(), 5);
    assert!(evidence.exact_algebraic_breakpoint_promotions.is_empty());
    assert_eq!(report.line_breakpoints[0].len(), 2);
    assert_eq!(report.rational_quadratic_fragments.len(), 1);
}

/// Two promoted visits produce three siblings and three provenance records even though
/// their boxes overlap.
#[test]
fn line_mixed_bezier_arrangement_accepts_same_source_promoted_conic_siblings() {
    let line = strict_segment!(p(1, 0), p(3, 0));
    let conic = strict_new!(RationalQuadraticBezier; p(0, 0), p(8, 0), p(0, 0), r(1)).unwrap();

    let report = arrange_line_segments_with_mixed_beziers(
        &[line],
        &[],
        &[],
        &[conic],
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let evidence = &report.rational_quadratic_algebraic_evidence;

    assert_eq!(
        report.rational_quadratic_events[0].class,
        LineRationalQuadraticBezierIntersectionClass::Unknown
    );
    assert_eq!(evidence.algebraic_breakpoints.len(), 4);
    assert!(
        evidence
            .exact_algebraic_breakpoint_promotions
            .iter()
            .any(|promotion| promotion.parameter == rq(1, 4) && promotion.point == p(3, 0))
    );
    assert!(
        evidence
            .exact_algebraic_breakpoint_promotions
            .iter()
            .any(|promotion| promotion.parameter == rq(3, 4) && promotion.point == p(3, 0))
    );
    assert_eq!(report.rational_quadratic_fragments.len(), 3);
    assert!(
        report
            .rational_quadratic_fragments
            .iter()
            .all(|fragment| fragment.source_curve == 0)
    );
    assert_eq!(report.cell_graph.edges.len(), 3);
    assert_eq!(
        report.cell_graph.half_edges.len(),
        report.cell_graph.edges.len() * 2
    );
    assert_eq!(report.fragment_separations.len(), 3);
    assert!(
        report
            .fragment_separations
            .iter()
            .all(|separation| separation.class
                == MixedCurveFragmentSeparationClass::SameSourceSibling
                && separation.left_source == MixedCurveSourceRef::RationalQuadratic(0)
                && separation.right_source == MixedCurveSourceRef::RationalQuadratic(0))
    );
}

/// Check the combined line chart and four bounded walks when a semicircle precedes the
/// three polynomial and rational arches.
#[test]
fn line_mixed_curve_arrangement_merges_arc_and_bezier_family_breakpoints() {
    let line = strict_segment!(p(0, 0), p(28, 0));
    let arc = strict_new!(ExplicitCircularArc; p(2, 0), r(2), p(0, 0), p(4, 0), ArcDirection::Cw)
        .unwrap();
    let quadratic = QuadraticBezier::new(p(8, 0), p(10, 4), p(12, 0));
    let cubic = CubicBezier::new(p(16, 0), p(16, 3), p(20, 3), p(20, 0));
    let conic = strict_new!(RationalQuadraticBezier; p(24, 0), p(26, 4), p(28, 0), r(2)).unwrap();

    let report = arrange_line_segments_with_mixed_curves(
        &[line],
        &[arc],
        &[quadratic],
        &[cubic],
        &[conic],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.line_breakpoints[0].len(), 8);
    assert_eq!(report.line_fragments.len(), 7);
    assert_eq!(report.arc_fragments.len(), 1);
    assert_eq!(report.quadratic_fragments.len(), 1);
    assert_eq!(report.cubic_fragments.len(), 1);
    assert_eq!(report.rational_quadratic_fragments.len(), 1);
    assert_eq!(report.cell_graph.edges.len(), 11);
    assert_eq!(
        report.cell_graph.half_edges.len(),
        report.cell_graph.edges.len() * 2
    );
    assert_eq!(
        report
            .cell_graph
            .faces
            .iter()
            .filter(|face| face.class == CurveArrangementCellFaceClass::Bounded)
            .count(),
        4
    );
}

/// Reject the arc and quadratic pair sharing the same chord and peak.
#[test]
fn line_mixed_curve_arrangement_rejects_uncertified_arc_curve_overlap() {
    let line = strict_segment!(p(0, 0), p(8, 0));
    let arc = strict_new!(ExplicitCircularArc; p(4, 0), r(4), p(0, 0), p(8, 0), ArcDirection::Cw)
        .unwrap();
    let quadratic = QuadraticBezier::new(p(0, 0), p(4, 8), p(8, 0));

    let error = arrange_line_segments_with_mixed_curves(
        &[line],
        &[arc],
        &[quadratic],
        &[],
        &[],
        PredicatePolicy::STRICT,
    )
    .unwrap_err();

    assert_eq!(
        error,
        LineMixedBezierArrangementError::UnsupportedCurveCurveInteraction {
            left: MixedCurveFragmentRef::ExplicitArc(0),
            right: MixedCurveFragmentRef::Quadratic(0),
        }
    );
}

/// The arc box includes the east and west endpoints and the north
/// pole. Excluding the south pole proves a strict vertical gap above
/// the quadratic, whose highest points are its endpoints at y = −1.
#[test]
fn line_mixed_curve_arrangement_uses_arc_sweep_box_not_full_circle_box() {
    let line = strict_segment!(p(0, 0), p(8, 0));
    let arc = strict_new!(ExplicitCircularArc; p(4, 0), r(4), p(0, 0), p(8, 0), ArcDirection::Cw)
        .unwrap();
    let quadratic = QuadraticBezier::new(p(2, -1), p(4, -3), p(6, -1));

    assert_eq!(
        arc.classify_point(&p(4, 4), PredicatePolicy::STRICT),
        ExplicitArcPointClassification::OnArc
    );
    assert_eq!(
        arc.classify_point(&p(4, -4), PredicatePolicy::STRICT),
        ExplicitArcPointClassification::OnCircleOutsideSweep
    );

    let report = arrange_line_segments_with_mixed_curves(
        &[line],
        &[arc],
        &[quadratic],
        &[],
        &[],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.arc_fragments.len(), 1);
    assert_eq!(report.quadratic_fragments.len(), 1);
    let arc_box = report
        .fragment_envelopes
        .iter()
        .find(|envelope| envelope.fragment == MixedCurveFragmentRef::ExplicitArc(0))
        .unwrap();
    assert_eq!(arc_box.source, MixedCurveSourceRef::ExplicitArc(0));
    assert_eq!((&arc_box.x_min, &arc_box.x_max), (&r(0), &r(8)));
    assert_eq!((&arc_box.y_min, &arc_box.y_max), (&r(0), &r(4)));
    assert_eq!(report.fragment_separations.len(), 1);
    let gap = &report.fragment_separations[0];
    assert_eq!(gap.left, MixedCurveFragmentRef::ExplicitArc(0));
    assert_eq!(gap.right, MixedCurveFragmentRef::Quadratic(0));
    assert_eq!(
        gap.class,
        MixedCurveFragmentSeparationClass::RightBelowLeftY
    );
    assert_eq!(
        report
            .cell_graph
            .faces
            .iter()
            .filter(|face| face.class == CurveArrangementCellFaceClass::Bounded)
            .count(),
        1
    );
}

/// Equal arc endpoints require the entire circle box, preventing a separation claim for
/// the interior quadratic.
#[test]
fn line_mixed_curve_arrangement_keeps_full_circle_arc_box_conservative() {
    let line = strict_segment!(p(0, 10), p(8, 10));
    let full_circle =
        strict_new!(ExplicitCircularArc; p(4, 0), r(4), p(8, 0), p(8, 0), ArcDirection::Ccw)
            .unwrap();
    let quadratic = QuadraticBezier::new(p(2, -1), p(4, -3), p(6, -1));

    let error = arrange_line_segments_with_mixed_curves(
        &[line],
        &[full_circle],
        &[quadratic],
        &[],
        &[],
        PredicatePolicy::STRICT,
    )
    .unwrap_err();

    assert_eq!(
        error,
        LineMixedBezierArrangementError::UnsupportedCurveCurveInteraction {
            left: MixedCurveFragmentRef::ExplicitArc(0),
            right: MixedCurveFragmentRef::Quadratic(0),
        }
    );
}
