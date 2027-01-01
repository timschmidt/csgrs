//! Public geometry, routing, PCB and interchange examples and generated
//! cases. Shared fixture constructors default to strict predicates.

/// Require a valid strict segment for two arguments. With an explicit policy,
/// return the constructor result so failure cases can inspect the error.
macro_rules! strict_segment {
    ($start:expr, $end:expr $(,)?) => {
        LinePathSegment::new($start, $end, hyperlimit::PredicatePolicy::STRICT)
            .expect("strict test segment bounds")
    };
    ($start:expr, $end:expr, $policy:expr $(,)?) => {
        LinePathSegment::new($start, $end, $policy)
    };
}

/// Append strict policy to a typed constructor while preserving its return type.
macro_rules! strict_new {
    ($type:ty; $($argument:expr),+ $(,)?) => {
        <$type>::new(
            $($argument,)*
            hyperlimit::PredicatePolicy::STRICT,
        )
    };
}

/// Forward the supplied drill geometry and span to the strict via constructor.
macro_rules! strict_drilled_via {
    ($($argument:expr),+ $(,)?) => {
        PcbViaStack::with_drill(
            $($argument,)*
            hyperlimit::PredicatePolicy::STRICT,
        )
    };
}

/// Pass explicit fabrication intent to the strict via constructor for validation.
macro_rules! strict_intent_via {
    ($($argument:expr),+ $(,)?) => {
        PcbViaStack::with_drill_intent(
            $($argument,)*
            hyperlimit::PredicatePolicy::STRICT,
        )
    };
}

#[path = "support/pad_spacing.rs"]
mod pad_spacing;

use hyperlimit::{
    Certainty, Point2, PredicateOutcome, PredicatePolicy, SegmentIntersection, compare_reals,
};
use hyperpath::{
    AccelerationLimitedFeedProfileClass, AffineSpanAxisProjection, ArcDirection, ArcOffsetError,
    Axis, AxisMotionLimits, BeadFillAxis, BezierOffsetError, BezierParameter, BezierParameterError,
    BoardContourError, BoardContourOrientation, CardinalPoint, CardinalRotation, CircularArc,
    CircularArcError, ClearanceStatus, CornerLookaheadJoinClass, CubicBezier,
    CubicPythagoreanHodograph, CurveArrangementCellEdgeKind, CurveArrangementCellFaceClass,
    CurveArrangementLoopRoleBlocker, CurveArrangementLoopRoleClass, DrillBoardClearanceReport,
    ExplicitArcArrangementClass, ExplicitArcIntersectionClass, ExplicitArcOverlapClass,
    ExplicitArcPointClassification, ExplicitArcSweepClass, ExplicitArcTangentClass,
    ExplicitCircleRelationClass, ExplicitCircularArc, FeedPathElement, HigherOrderBezier,
    HigherOrderBezierError, InfillGraphError, JerkLimitedFeedTimeReport, JerkRampPhaseProposal,
    JerkRampSpanProposal, LineArcArrangementEventClass, LineArrangementCellFaceClass,
    LineArrangementError, LineCubicAlgebraicPointDomain, LineCubicAlgebraicRootDomain,
    LineCubicBezierAlgebraicBreakpointDomain, LineCubicBezierAlgebraicBreakpointOrderClass,
    LineCubicBezierAlgebraicBreakpointSequenceBlocker,
    LineCubicBezierAlgebraicBreakpointSequenceClass,
    LineCubicBezierAlgebraicBreakpointSequenceSource,
    LineCubicBezierAlgebraicOverlapBreakpointDomain,
    LineCubicBezierAlgebraicOverlapBreakpointOrderClass,
    LineCubicBezierAlgebraicOverlapBreakpointSequenceClass,
    LineCubicBezierAlgebraicOverlapBreakpointSequenceSource,
    LineCubicBezierAlgebraicOverlapSourceSpanBoundary, LineCubicBezierAlgebraicSourceSpanBoundary,
    LineCubicBezierIntersectionClass, LineCubicBezierInverseBoundarySource,
    LineCubicBezierSupportOverlapMonotonicity, LineExplicitArcIntersectionClass,
    LineMixedBezierArrangementError, LineOffsetError, LinePathSegment, LinePathSegmentError,
    LineQuadraticBezierIntersectionClass, LineRationalQuadraticBezierAlgebraicBreakpointDomain,
    LineRationalQuadraticBezierAlgebraicBreakpointOrderClass,
    LineRationalQuadraticBezierAlgebraicBreakpointSequenceBlocker,
    LineRationalQuadraticBezierAlgebraicBreakpointSequenceClass,
    LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource,
    LineRationalQuadraticBezierAlgebraicSourceSpanBoundary,
    LineRationalQuadraticBezierIntersectionClass, LineRationalQuadraticBezierInverseBoundarySource,
    LineRationalQuadraticBezierInverseRootDomain,
    LineRationalQuadraticBezierSupportOverlapMonotonicity, LookaheadFeedPlanningLimits,
    LookaheadFeedSchedule, MeanderError, MeanderKeepout, MeanderObstacle,
    MeanderPlacementCandidate, MixedCurveEndpointTangentClass, MixedCurveFragmentEndpoint,
    MixedCurveFragmentRef, MixedCurveFragmentSeparationClass, MixedCurveSourceRef, NetId,
    OffsetSide, PcbBoardOutline, PcbCardinalRectPad, PcbCircularBoardOutline, PcbCircularPad,
    PcbConvexBoardOutline, PcbConvexPad, PcbObroundBoardOutline, PcbObroundPad, PcbOrientedRectPad,
    PcbOrthogonalBoardOutline, PcbOrthogonalPad, PcbRectPad, PcbRoundedRectPad, PcbTrace,
    PcbViaStack, PhCurveError, PocketLinkGraphError, PocketRingError, PocketRingSide,
    QuadraticBezier, QuinticPythagoreanHodograph, RationalQuadraticBezier,
    RationalQuadraticBezierError, RectPadCheck, RectPadError, RectangularBeadError,
    RectangularPocket, RectangularPocketError, RectangularRegionRelation,
    RectangularRestMaterialError, RectangularScheduleStop, RouteCertificationError,
    SegmentParameterOrder, SpecctraGridArcWireRecord, SpecctraGridKeepoutRecord,
    SpecctraGridKeepoutShape, SpecctraGridRouteRuleRecord, SpecctraGridTraceRecord,
    SpecctraGridViaRecord, SpecctraImportError, SpecctraLayerAlias, SpecctraNetAlias,
    SpecctraParseError, SpecctraRouteRuleAuditError, SpecctraRouteRuleItemKind,
    SpecctraRouteRuleScopeClass, SpecctraRouteRuleTraceClearanceStatus,
    SpecctraRouteRuleWidthStatus, SpecctraTraceRecord, SupportFootprintError,
    SupportFootprintStatus, SweptLineSegment, TangentAlignment, TangentJoinClass,
    TangentJoinReport, TangentSpan, TraceLayer, ViaAnnularRingReport, ViaAspectRatioReport,
    ViaDrillIntent, ViaDrillPolicyClass, ViaFabricationAcceptance, ViaFabricationError,
    ViaFabricationPolicy, ViaLayerSpanRelation, ViaLayerTransitionClass,
    alternating_detour_meander, arrange_cubic_beziers, arrange_explicit_arcs,
    arrange_line_segments, arrange_line_segments_with_cubic_beziers,
    arrange_line_segments_with_explicit_arcs, arrange_line_segments_with_mixed_beziers,
    arrange_line_segments_with_mixed_curves, arrange_line_segments_with_quadratic_beziers,
    arrange_line_segments_with_rational_quadratic_beziers, arrange_quadratic_beziers,
    arrange_rational_quadratic_beziers, audit_specctra_route_rule_widths,
    audit_specctra_trace_rule_clearances, certify_acceleration_limited_feed_time,
    certify_acceleration_limited_feed_time_for_path, certify_axis_projected_motion_limits,
    certify_constant_feed_time, certify_constant_feed_time_for_path,
    certify_corner_lookahead_limits, certify_cubic_ph_inverse_length,
    certify_differential_pair_skew, certify_g1_chain, certify_g1_join_candidate,
    certify_jerk_ramp_feed_schedule, certify_length_extension, certify_lookahead_feed_schedule,
    certify_multi_phase_jerk_ramp_feed_schedule, certify_quintic_ph_g1_smoothing,
    certify_quintic_ph_g1_smoothing_between, certify_quintic_ph_inverse_length,
    certify_symmetric_jerk_limited_feed_time, certify_symmetric_jerk_limited_feed_time_for_path,
    certify_tangent_alignment_candidate, certify_via_fabrication_policy,
    check_cardinal_rect_pad_board_clearance, check_circular_pad_board_clearance,
    check_circular_pad_circular_board_clearance, check_circular_pad_obround_board_clearance,
    check_convex_pad_board_clearance, check_obround_pad_board_clearance,
    check_oriented_rect_pad_board_clearance, check_orthogonal_pad_board_clearance,
    check_rect_pad_board_clearance, check_rounded_rect_pad_board_clearance,
    check_trace_board_clearance, check_trace_cardinal_rect_pad_clearance,
    check_trace_circular_board_clearance, check_trace_clearance,
    check_trace_convex_board_clearance, check_trace_convex_pad_clearance,
    check_trace_obround_board_clearance, check_trace_obround_pad_clearance,
    check_trace_oriented_rect_pad_clearance, check_trace_orthogonal_board_clearance,
    check_trace_orthogonal_pad_clearance, check_trace_pad_clearance,
    check_trace_rect_pad_clearance, check_trace_rounded_rect_pad_clearance,
    check_trace_via_clearance, check_trace_via_drill_clearance, check_via_drill_board_clearance,
    classify_meander_candidate_slots, classify_meander_candidate_slots_with_keepouts,
    classify_meander_placement_slots, classify_meander_placement_slots_with_keepouts,
    classify_tangent_alignment, classify_tangent_chain, classify_tangent_join,
    export_specctra_trace_record, g1_join_problem, import_specctra_arc_wire_record,
    import_specctra_keepout_record, import_specctra_text_route, import_specctra_trace_record,
    import_specctra_via_record, intersect_axis_aligned_line_cubic_bezier,
    intersect_axis_aligned_line_quadratic_bezier,
    intersect_axis_aligned_line_rational_quadratic_bezier, intersect_line_cubic_bezier,
    intersect_line_quadratic_bezier, intersect_line_rational_quadratic_bezier,
    intersect_rectangular_regions, keepout_aware_detour_meander, length_match_problem,
    multi_detour_meander, nonuniform_detour_meander, obstacle_aware_detour_meander,
    offset_axis_aligned_segment, offset_cardinal_arc, offset_cubic_bezier_sample,
    offset_explicit_arc, offset_higher_order_bezier_sample, offset_quadratic_bezier_sample,
    oriented_tangent_alignment_problem, parse_specctra_grid_route_records,
    parse_specctra_grid_trace_records, plan_axis_projected_motion_limits,
    plan_jerk_feasible_lookahead_schedule, plan_lookahead_feed_schedule,
    plan_monotonic_jerk_transition, rectangular_beads, rectangular_pocket_link_graph,
    rectangular_pocket_rings, rectangular_rest_material_graph, rectangular_serpentine_infill_graph,
    rectangular_support_footprint, serialize_specctra_grid_arc_wire_records,
    serialize_specctra_grid_keepout_records, serialize_specctra_grid_route_records,
    serialize_specctra_grid_route_rule_records, serialize_specctra_grid_trace_records,
    serialize_specctra_grid_via_records, single_detour_meander, specctra_grid_arc_wire_record,
    specctra_grid_keepout_record, specctra_grid_route_rule_record, specctra_grid_trace_record,
    specctra_grid_via_record, subtract_rectangular_region, tangent_alignment_problem,
    tangent_cross, tangent_dot, tangent_norm_squared,
};
use hyperreal::{Rational, Real};
use hypersolve::AlgebraicRootPolynomialImageStatus;
use proptest::prelude::*;

/// Embed an integer as an exact rational scalar.
fn r(value: i64) -> Real {
    Real::new(Rational::new(value))
}

/// Form a rational fixture value. Callers supply nonzero denominators.
fn rq(numerator: i64, denominator: i64) -> Real {
    Real::new(Rational::new(numerator) / Rational::new(denominator))
}

/// Pair two signed integer grid coordinates without rounding.
fn p(x: i64, y: i64) -> Point2 {
    Point2::new(r(x), r(y))
}

/// Allow independent rational denominators for fractional contact coordinates.
fn pq(x_num: i64, x_den: i64, y_num: i64, y_den: i64) -> Point2 {
    Point2::new(rq(x_num, x_den), rq(y_num, y_den))
}

/// Check both inclusive bounds under strict comparison. An unresolved order fails the assertion.
fn assert_interval_contains(value: Real, lower: &Real, upper: &Real) {
    assert!(
        matches!(
            compare_reals(lower, &value, PredicatePolicy::STRICT).value(),
            Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
        ),
        "lower bound should be <= expected value"
    );
    assert!(
        matches!(
            compare_reals(&value, upper, PredicatePolicy::STRICT).value(),
            Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
        ),
        "expected value should be <= upper bound"
    );
}

/// Build a trace with a strictly admitted swept centerline and integral width.
fn trace(net: u32, layer: u16, start: Point2, end: Point2, width: i64) -> PcbTrace {
    strict_new!(PcbTrace;
        NetId(net),
        TraceLayer(layer),
        strict_new!(SweptLineSegment; strict_segment!(start, end), r(width)).unwrap(),
    )
}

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

/// A decreasing x and increasing y put box corners off the diagonal. Use the cached
/// bounds to admit an interior point and exclude a point to the right.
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
    // ln(pi e) = ln(pi) + ln(e) is true but not certifiable under strict
    // policy; hyperreal canonicalizes simpler identities such as pi + e.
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

/// Reuse horizontal and vertical segment facts at a symbolic endpoint. Only the
/// permissive policy decides the touch.
#[test]
fn compound_segment_predicates_honor_the_caller_policy() {
    let left = (Real::pi() * Real::e()).ln().unwrap();
    let right = Real::pi().ln().unwrap() + Real::e().ln().unwrap();
    let horizontal = strict_segment!(Point2::new(left.clone(), r(0)), Point2::new(r(10), r(0)));
    let vertical = strict_segment!(Point2::new(right.clone(), r(0)), Point2::new(right, r(10)));

    assert_eq!(
        hyperlimit::classify_segment_intersection_with_facts(
            horizontal.start(),
            horizontal.end(),
            vertical.start(),
            vertical.end(),
            horizontal.facts().segment,
            vertical.facts().segment,
            PredicatePolicy::APPROXIMATE_512,
        )
        .value(),
        Some(SegmentIntersection::EndpointTouch)
    );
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

/// Four segments yield six pair reports. Keep the crossing inside the overlap, retain both
/// fragment owners on the common edge and leave the open graph without faces.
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

/// Split a full circle at the two diameter contacts and the north tangent. Check the three
/// arc spans in seam order and the doubled area of a half disk.
#[test]
fn line_arc_arrangement_splits_axis_lines_at_arc_events() {
    let line = strict_segment!(p(-6, 0), p(6, 0));
    let tangent = strict_segment!(p(-5, 5), p(5, 5));
    let arc = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(5, 0), ArcDirection::Ccw)
        .unwrap();

    let report =
        arrange_line_segments_with_explicit_arcs(&[line, tangent], &[arc], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(report.events.len(), 2);
    assert_eq!(report.events[0].class, LineArcArrangementEventClass::Secant);
    assert_eq!(report.events[0].points, vec![p(-5, 0), p(5, 0)]);
    assert_eq!(
        report.events[1].class,
        LineArcArrangementEventClass::Tangent
    );
    assert_eq!(report.events[1].points, vec![p(0, 5)]);
    assert_eq!(
        report.line_breakpoints[0]
            .iter()
            .map(|breakpoint| breakpoint.point.clone())
            .collect::<Vec<_>>(),
        vec![p(-6, 0), p(-5, 0), p(5, 0), p(6, 0)]
    );
    assert_eq!(
        report.line_breakpoints[1]
            .iter()
            .map(|breakpoint| breakpoint.point.clone())
            .collect::<Vec<_>>(),
        vec![p(-5, 5), p(0, 5), p(5, 5)]
    );
    assert_eq!(
        report.arc_breakpoints[0]
            .iter()
            .map(|breakpoint| breakpoint.point.clone())
            .collect::<Vec<_>>(),
        vec![p(5, 0), p(0, 5), p(-5, 0)]
    );
    assert_eq!(report.line_fragments.len(), 5);
    assert_eq!(report.arc_fragments.len(), 3);
    assert_eq!(report.cell_graph.vertices.len(), 7);
    assert_eq!(report.cell_graph.edges.len(), 8);
    assert_eq!(report.cell_graph.half_edges.len(), 16);
    assert!(report.cell_graph.faces.iter().any(|face| {
        face.class == CurveArrangementCellFaceClass::Bounded
            && face.signed_area_twice == r(25) * Real::pi()
    }));
    assert_eq!(report.arc_fragments[0].arc.start(), &p(5, 0));
    assert_eq!(report.arc_fragments[0].arc.end(), &p(0, 5));
    assert_eq!(report.arc_fragments[1].arc.start(), &p(0, 5));
    assert_eq!(report.arc_fragments[1].arc.end(), &p(-5, 0));
}

/// A diameter and upper semicircle bound two opposite walks. The chord through the origin
/// contributes zero to each signed integral.
#[test]
fn line_arc_cell_graph_schedules_semicircle_face_with_exact_green_area() {
    let diameter = strict_segment!(p(-5, 0), p(5, 0));
    let upper =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(-5, 0), ArcDirection::Ccw)
            .unwrap();

    let report =
        arrange_line_segments_with_explicit_arcs(&[diameter], &[upper], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(report.line_fragments.len(), 1);
    assert_eq!(report.arc_fragments.len(), 1);
    assert_eq!(report.cell_graph.vertices.len(), 2);
    assert_eq!(report.cell_graph.edges.len(), 2);
    assert_eq!(report.cell_graph.half_edges.len(), 4);
    assert_eq!(report.cell_graph.faces.len(), 2);
    assert!(report.cell_graph.faces.iter().any(|face| {
        face.class == CurveArrangementCellFaceClass::Bounded
            && face.signed_area_twice == r(25) * Real::pi()
    }));
    assert!(report.cell_graph.faces.iter().any(|face| {
        face.class == CurveArrangementCellFaceClass::Exterior
            && face.signed_area_twice == -r(25) * Real::pi()
    }));
}

/// With an empty line set, the mixed scheduler must keep one seam vertex and both walks of
/// the translated radius-four circle.
#[test]
fn line_arc_cell_graph_keeps_full_circle_branch_cut_faces() {
    let circle =
        strict_new!(ExplicitCircularArc; p(2, -3), r(4), p(6, -3), p(6, -3), ArcDirection::Ccw)
            .unwrap();

    let report =
        arrange_line_segments_with_explicit_arcs(&[], &[circle], PredicatePolicy::STRICT).unwrap();

    assert_eq!(report.line_fragments.len(), 0);
    assert_eq!(report.arc_fragments.len(), 1);
    assert_eq!(report.cell_graph.vertices.len(), 1);
    assert_eq!(report.cell_graph.edges.len(), 1);
    assert_eq!(report.cell_graph.half_edges.len(), 2);
    assert_eq!(report.cell_graph.faces.len(), 2);
    assert!(report.cell_graph.faces.iter().any(|face| {
        face.class == CurveArrangementCellFaceClass::Bounded
            && face.signed_area_twice == r(32) * Real::pi()
    }));
    assert!(report.cell_graph.faces.iter().any(|face| {
        face.class == CurveArrangementCellFaceClass::Exterior
            && face.signed_area_twice == -r(32) * Real::pi()
    }));
}

/// A 3–4–5 diameter crosses both diagonal poles. Retain each pole in source order and split
/// the returning sweep at its separate east seam.
#[test]
fn line_arc_arrangement_splits_general_lines_at_arc_events() {
    let diagonal = strict_segment!(p(-6, -8), p(6, 8));
    let arc = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(5, 0), ArcDirection::Ccw)
        .unwrap();

    let report =
        arrange_line_segments_with_explicit_arcs(&[diagonal], &[arc], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(report.events[0].class, LineArcArrangementEventClass::Secant);
    assert_eq!(report.events[0].points, vec![p(-3, -4), p(3, 4)]);
    assert_eq!(
        report.line_breakpoints[0]
            .iter()
            .map(|breakpoint| breakpoint.point.clone())
            .collect::<Vec<_>>(),
        vec![p(-6, -8), p(-3, -4), p(3, 4), p(6, 8)]
    );
    assert_eq!(report.arc_breakpoints[0].len(), 3);
    assert_eq!(report.line_fragments.len(), 3);
    assert_eq!(report.arc_fragments.len(), 3);
    assert_eq!(
        report.cell_graph.half_edges.len(),
        report.cell_graph.edges.len() * 2
    );
}

/// The two radius-five supports meet at (0,±4). Order the cuts from the first arc’s south
/// pole, independently of the order of the pair witnesses.
#[test]
fn explicit_arc_arrangement_splits_different_circle_secants() {
    let left =
        strict_new!(ExplicitCircularArc; p(-3, 0), r(5), p(-3, -5), p(-3, 5), ArcDirection::Ccw)
            .unwrap();
    let right =
        strict_new!(ExplicitCircularArc; p(3, 0), r(5), p(3, 5), p(3, -5), ArcDirection::Ccw)
            .unwrap();

    let report = arrange_explicit_arcs(&[left, right], PredicatePolicy::STRICT).unwrap();

    assert_eq!(
        report.events[0].class,
        ExplicitArcArrangementClass::DifferentCircleTwoPoints
    );
    assert_eq!(report.events[0].points, vec![p(0, 4), p(0, -4)]);
    assert_eq!(
        report.breakpoints[0]
            .iter()
            .map(|breakpoint| breakpoint.point.clone())
            .collect::<Vec<_>>(),
        vec![p(-3, -5), p(0, -4), p(0, 4), p(-3, 5)]
    );
    assert_eq!(report.breakpoints[1].len(), 4);
    assert_eq!(report.fragments.len(), 6);
    assert_eq!(report.cell_graph.vertices.len(), 6);
    assert_eq!(report.cell_graph.edges.len(), 6);
    assert_eq!(report.cell_graph.half_edges.len(), 12);
    assert_eq!(report.fragments[0].arc.start(), &p(-3, -5));
    assert_eq!(report.fragments[0].arc.end(), &p(0, -4));
}

/// A covered quadrant splits the enclosing half turn at the north pole. Three source spans
/// share two geometric edges.
#[test]
fn explicit_arc_arrangement_promotes_same_circle_overlap_boundaries() {
    let top_half =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(-5, 0), ArcDirection::Ccw)
            .unwrap();
    let top_left =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(0, 5), p(-5, 0), ArcDirection::Ccw)
            .unwrap();

    let report = arrange_explicit_arcs(&[top_half, top_left], PredicatePolicy::STRICT).unwrap();

    assert_eq!(
        report.events[0].class,
        ExplicitArcArrangementClass::SameCircleFirstCoversSecond
    );
    assert_eq!(
        report.breakpoints[0]
            .iter()
            .map(|breakpoint| breakpoint.point.clone())
            .collect::<Vec<_>>(),
        vec![p(5, 0), p(0, 5), p(-5, 0)]
    );
    assert_eq!(
        report.breakpoints[1]
            .iter()
            .map(|breakpoint| breakpoint.point.clone())
            .collect::<Vec<_>>(),
        vec![p(0, 5), p(-5, 0)]
    );
    assert_eq!(report.fragments.len(), 3);
    assert_eq!(report.cell_graph.vertices.len(), 3);
    assert_eq!(report.cell_graph.edges.len(), 2);
    assert_eq!(report.cell_graph.half_edges.len(), 4);
}

/// A full turn covering the upper semicircle must also emit its return from west to east
/// across the lower half.
#[test]
fn explicit_arc_arrangement_uses_full_circle_start_as_branch_cut() {
    let full = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(5, 0), ArcDirection::Ccw)
        .unwrap();
    let top_half =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(-5, 0), ArcDirection::Ccw)
            .unwrap();

    let report = arrange_explicit_arcs(&[full, top_half], PredicatePolicy::STRICT).unwrap();

    assert_eq!(
        report.events[0].class,
        ExplicitArcArrangementClass::SameCircleFirstCoversSecond
    );
    assert_eq!(
        report.breakpoints[0]
            .iter()
            .map(|breakpoint| breakpoint.point.clone())
            .collect::<Vec<_>>(),
        vec![p(5, 0), p(-5, 0)]
    );
    assert_eq!(report.fragments.len(), 3);
    assert_eq!(report.cell_graph.vertices.len(), 2);
    assert_eq!(report.cell_graph.edges.len(), 2);
    assert_eq!(report.cell_graph.half_edges.len(), 4);
    assert_eq!(report.fragments[1].arc.start(), &p(-5, 0));
    assert_eq!(report.fragments[1].arc.end(), &p(5, 0));
}

/// Complementary semicircles meet at both ends and share no open interval. The two walks
/// enclose signed doubled areas of ±50π.
#[test]
fn explicit_arc_cell_graph_schedules_two_semicircle_closed_curve() {
    let upper =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(-5, 0), ArcDirection::Ccw)
            .unwrap();
    let lower =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(-5, 0), p(5, 0), ArcDirection::Ccw)
            .unwrap();

    let report = arrange_explicit_arcs(&[upper, lower], PredicatePolicy::STRICT).unwrap();

    assert_eq!(
        report.events[0].class,
        ExplicitArcArrangementClass::SameCircleEndpointTouch
    );
    assert_eq!(report.fragments.len(), 2);
    assert_eq!(report.cell_graph.vertices.len(), 2);
    assert_eq!(report.cell_graph.edges.len(), 2);
    assert_eq!(report.cell_graph.half_edges.len(), 4);
    assert_eq!(report.cell_graph.faces.len(), 2);
    assert!(report.cell_graph.faces.iter().any(|face| {
        face.class == CurveArrangementCellFaceClass::Bounded
            && face.signed_area_twice == r(50) * Real::pi()
    }));
    assert!(report.cell_graph.faces.iter().any(|face| {
        face.class == CurveArrangementCellFaceClass::Exterior
            && face.signed_area_twice == -r(50) * Real::pi()
    }));
}

/// A single translated full turn is a loop at one vertex. Its positive walk integrates to
/// twice the radius-three disk area.
#[test]
fn explicit_arc_cell_graph_schedules_single_full_circle() {
    let full =
        strict_new!(ExplicitCircularArc; p(-7, 2), r(3), p(-4, 2), p(-4, 2), ArcDirection::Ccw)
            .unwrap();

    let report = arrange_explicit_arcs(&[full], PredicatePolicy::STRICT).unwrap();

    assert_eq!(report.fragments.len(), 1);
    assert_eq!(report.cell_graph.vertices.len(), 1);
    assert_eq!(report.cell_graph.edges.len(), 1);
    assert_eq!(report.cell_graph.half_edges.len(), 2);
    assert_eq!(report.cell_graph.faces.len(), 2);
    assert!(report.cell_graph.faces.iter().any(|face| {
        face.class == CurveArrangementCellFaceClass::Bounded
            && face.signed_area_twice == r(18) * Real::pi()
    }));
    assert!(report.cell_graph.faces.iter().any(|face| {
        face.class == CurveArrangementCellFaceClass::Exterior
            && face.signed_area_twice == -r(18) * Real::pi()
    }));
}

/// Order two secant cuts from the full turn’s south seam, then close across that seam
/// without adding a duplicate breakpoint.
#[test]
fn explicit_arc_arrangement_orders_full_circle_secant_points_from_branch() {
    let full_left =
        strict_new!(ExplicitCircularArc; p(-3, 0), r(5), p(-3, -5), p(-3, -5), ArcDirection::Ccw)
            .unwrap();
    let right =
        strict_new!(ExplicitCircularArc; p(3, 0), r(5), p(3, 5), p(3, -5), ArcDirection::Ccw)
            .unwrap();

    let report = arrange_explicit_arcs(&[full_left, right], PredicatePolicy::STRICT).unwrap();

    assert_eq!(
        report.events[0].class,
        ExplicitArcArrangementClass::DifferentCircleTwoPoints
    );
    assert_eq!(
        report.breakpoints[0]
            .iter()
            .map(|breakpoint| breakpoint.point.clone())
            .collect::<Vec<_>>(),
        vec![p(-3, -5), p(0, -4), p(0, 4)]
    );
    assert_eq!(report.fragments.len(), 6);
}

/// Bisect an arch at its apex. Check the first restricted control, the common point and
/// the two open edges with their own fragment references.
#[test]
fn quadratic_bezier_arrangement_splits_at_rational_events() {
    let curve = QuadraticBezier::new(p(0, 0), p(4, 8), p(8, 0));
    let half = BezierParameter::new(1, 2).unwrap();

    let report =
        arrange_quadratic_beziers(&[curve], &[vec![half]], PredicatePolicy::STRICT).unwrap();

    assert_eq!(
        report.breakpoints[0]
            .iter()
            .map(|breakpoint| breakpoint.parameter)
            .collect::<Vec<_>>(),
        vec![
            BezierParameter::new(0, 1).unwrap(),
            half,
            BezierParameter::new(1, 1).unwrap()
        ]
    );
    assert_eq!(report.fragments.len(), 2);
    assert_eq!(report.fragments[0].curve.start(), &p(0, 0));
    assert_eq!(report.fragments[0].curve.control(), &p(2, 4));
    assert_eq!(report.fragments[0].curve.end(), &p(4, 4));
    assert_eq!(report.fragments[1].curve.start(), &p(4, 4));
    assert_eq!(report.fragments[1].curve.end(), &p(8, 0));
    assert_eq!(report.cell_graph.vertices.len(), 3);
    assert_eq!(report.cell_graph.edges.len(), 2);
    assert_eq!(report.cell_graph.half_edges.len(), 4);
    assert_eq!(report.cell_graph.faces.len(), 0);
    assert!(report.cell_graph.edges.iter().all(|edge| {
        edge.kind == CurveArrangementCellEdgeKind::QuadraticBezier && edge.fragments.len() == 1
    }));
}

/// Out-of-order cuts with a repeated third must give three successive cubic spans, four
/// vertices and no face.
#[test]
fn cubic_bezier_arrangement_sorts_and_dedups_parameters() {
    let curve = CubicBezier::new(p(0, 0), p(3, 9), p(6, 9), p(9, 0));
    let one_third = BezierParameter::new(1, 3).unwrap();
    let two_thirds = BezierParameter::new(2, 3).unwrap();

    let report = arrange_cubic_beziers(
        std::slice::from_ref(&curve),
        &[vec![two_thirds, one_third, one_third]],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.breakpoints[0].len(), 4);
    assert_eq!(report.fragments.len(), 3);
    assert_eq!(report.fragments[0].curve.start(), curve.start());
    assert_eq!(report.fragments[0].curve.end(), &curve.eval(one_third));
    assert_eq!(report.fragments[1].curve.start(), &curve.eval(one_third));
    assert_eq!(report.fragments[1].curve.end(), &curve.eval(two_thirds));
    assert_eq!(report.fragments[2].curve.end(), curve.end());
    assert_eq!(report.cell_graph.vertices.len(), 4);
    assert_eq!(report.cell_graph.edges.len(), 3);
    assert_eq!(report.cell_graph.half_edges.len(), 6);
    assert_eq!(report.cell_graph.faces.len(), 0);
    assert!(report.cell_graph.edges.iter().all(|edge| {
        edge.kind == CurveArrangementCellEdgeKind::CubicBezier && edge.fragments.len() == 1
    }));
}

/// The two caps each contribute a doubled area of 128/3. Check both directed walks.
#[test]
fn quadratic_bezier_arrangement_cell_graph_schedules_closed_loop() {
    let upper = QuadraticBezier::new(p(0, 0), p(4, 8), p(8, 0));
    let lower = QuadraticBezier::new(p(8, 0), p(4, -8), p(0, 0));

    let report =
        arrange_quadratic_beziers(&[upper, lower], &[vec![], vec![]], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(report.fragments.len(), 2);
    assert_eq!(report.cell_graph.vertices.len(), 2);
    assert_eq!(report.cell_graph.edges.len(), 2);
    assert_eq!(report.cell_graph.half_edges.len(), 4);
    assert_eq!(report.cell_graph.faces.len(), 2);
    assert!(report.cell_graph.faces.iter().any(|face| {
        face.class == CurveArrangementCellFaceClass::Bounded
            && compare_reals(
                &face.signed_area_twice,
                &Real::new(Rational::new(256) / Rational::new(3)),
                PredicatePolicy::STRICT,
            )
            .value()
                == Some(std::cmp::Ordering::Equal)
    }));
    assert!(report.cell_graph.faces.iter().any(|face| {
        face.class == CurveArrangementCellFaceClass::Exterior
            && compare_reals(
                &face.signed_area_twice,
                &Real::new(-(Rational::new(256) / Rational::new(3))),
                PredicatePolicy::STRICT,
            )
            .value()
                == Some(std::cmp::Ordering::Equal)
    }));
    assert!(report.cell_graph.loop_roles.iter().any(|role| {
        role.class == CurveArrangementLoopRoleClass::Material
            && role.containment_depth == Some(0)
            && role.representative.is_some()
    }));
    assert!(
        report
            .cell_graph
            .loop_roles
            .iter()
            .any(|role| role.class == CurveArrangementLoopRoleClass::Exterior)
    );
}

/// Nesting depth distinguishes two lenses even when their authored windings agree.
#[test]
fn quadratic_bezier_arrangement_reports_nested_same_orientation_hole_role() {
    let outer_upper = QuadraticBezier::new(p(0, 0), p(4, 8), p(8, 0));
    let outer_lower = QuadraticBezier::new(p(8, 0), p(4, -8), p(0, 0));
    let inner_upper = QuadraticBezier::new(p(2, 0), p(4, 3), p(6, 0));
    let inner_lower = QuadraticBezier::new(p(6, 0), p(4, -3), p(2, 0));

    let report = arrange_quadratic_beziers(
        &[outer_upper, outer_lower, inner_upper, inner_lower],
        &[vec![], vec![], vec![], vec![]],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    let material_roles = report
        .cell_graph
        .loop_roles
        .iter()
        .filter(|role| role.class == CurveArrangementLoopRoleClass::Material)
        .count();
    let hole_roles = report
        .cell_graph
        .loop_roles
        .iter()
        .filter(|role| role.class == CurveArrangementLoopRoleClass::Hole)
        .count();
    assert_eq!(material_roles, 1);
    assert_eq!(hole_roles, 1);
    assert!(report.cell_graph.loop_roles.iter().any(|role| {
        role.class == CurveArrangementLoopRoleClass::Hole
            && role.containment_depth == Some(1)
            && role.containers.len() == 1
            && role.representative.is_some()
    }));
}

/// Integrating the two cubic caps gives doubled area 384/5. Reverse traversal must
/// negate it on the exterior walk.
#[test]
fn cubic_bezier_arrangement_cell_graph_schedules_closed_loop() {
    let upper = CubicBezier::new(p(0, 0), p(0, 4), p(8, 4), p(8, 0));
    let lower = CubicBezier::new(p(8, 0), p(8, -4), p(0, -4), p(0, 0));

    let report =
        arrange_cubic_beziers(&[upper, lower], &[vec![], vec![]], PredicatePolicy::STRICT).unwrap();

    assert_eq!(report.fragments.len(), 2);
    assert_eq!(report.cell_graph.vertices.len(), 2);
    assert_eq!(report.cell_graph.edges.len(), 2);
    assert_eq!(report.cell_graph.half_edges.len(), 4);
    assert_eq!(report.cell_graph.faces.len(), 2);
    assert!(report.cell_graph.faces.iter().any(|face| {
        face.class == CurveArrangementCellFaceClass::Bounded
            && compare_reals(
                &face.signed_area_twice,
                &Real::new(Rational::new(384) / Rational::new(5)),
                PredicatePolicy::STRICT,
            )
            .value()
                == Some(std::cmp::Ordering::Equal)
    }));
    assert!(report.cell_graph.faces.iter().any(|face| {
        face.class == CurveArrangementCellFaceClass::Exterior
            && compare_reals(
                &face.signed_area_twice,
                &Real::new(-(Rational::new(384) / Rational::new(5))),
                PredicatePolicy::STRICT,
            )
            .value()
                == Some(std::cmp::Ordering::Equal)
    }));
}

/// The two asymmetric cubic lenses have the same winding. Require a witness at depth
/// one inside the inner loop and a single container.
#[test]
fn cubic_bezier_arrangement_reports_nested_true_cubic_hole_role() {
    let outer_upper = CubicBezier::new(p(0, 0), p(0, 6), p(8, 2), p(8, 0));
    let outer_lower = CubicBezier::new(p(8, 0), p(8, -6), p(0, -2), p(0, 0));
    let inner_upper = CubicBezier::new(p(2, 0), p(2, 2), p(6, 1), p(6, 0));
    let inner_lower = CubicBezier::new(p(6, 0), p(6, -2), p(2, -1), p(2, 0));

    let report = arrange_cubic_beziers(
        &[outer_upper, outer_lower, inner_upper, inner_lower],
        &[vec![], vec![], vec![], vec![]],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert!(report.cell_graph.loop_roles.iter().any(|role| {
        role.class == CurveArrangementLoopRoleClass::Hole
            && role.containment_depth == Some(1)
            && role.containers.len() == 1
            && role.representative.is_some()
    }));
}

/// At half parameter the weight-two arch has homogeneous coordinates (3, 4, 3/2). Both
/// open edges retain this common control.
#[test]
fn rational_quadratic_bezier_arrangement_emits_homogeneous_fragments() {
    let curve = strict_new!(RationalQuadraticBezier; p(0, 0), p(2, 4), p(4, 0), r(2)).unwrap();
    let half = BezierParameter::new(1, 2).unwrap();

    let report =
        arrange_rational_quadratic_beziers(&[curve], &[vec![half]], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(report.breakpoints[0].len(), 3);
    assert_eq!(report.fragments.len(), 2);
    assert_eq!(report.fragments[0].start_control.x, r(0));
    assert_eq!(report.fragments[0].start_control.y, r(0));
    assert_eq!(report.fragments[0].start_control.w, r(1));
    assert_eq!(report.fragments[0].end_control.x, r(3));
    assert_eq!(report.fragments[0].end_control.y, r(4));
    assert_eq!(report.fragments[0].end_control.w, rq(3, 2));
    assert_eq!(
        report.fragments[1].start_control,
        report.fragments[0].end_control
    );
    assert_eq!(report.cell_graph.vertices.len(), 3);
    assert_eq!(report.cell_graph.edges.len(), 2);
    assert_eq!(report.cell_graph.half_edges.len(), 4);
    assert_eq!(report.cell_graph.faces.len(), 0);
    assert!(report.cell_graph.edges.iter().all(|edge| {
        edge.kind == CurveArrangementCellEdgeKind::RationalQuadraticBezier
            && edge.fragments.len() == 1
    }));
}

/// Cut an open conic into quarters. The four pairs of half-edges enclose no area.
#[test]
fn rational_quadratic_bezier_arrangement_open_split_chain_has_no_bridge_faces() {
    let curve = strict_new!(RationalQuadraticBezier; p(0, 0), p(5, 2), p(10, 0), r(2)).unwrap();

    let report = arrange_rational_quadratic_beziers(
        &[curve],
        &[vec![
            BezierParameter::new(1, 4).unwrap(),
            BezierParameter::new(1, 2).unwrap(),
            BezierParameter::new(3, 4).unwrap(),
        ]],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.fragments.len(), 4);
    assert_eq!(report.cell_graph.vertices.len(), 5);
    assert_eq!(report.cell_graph.edges.len(), 4);
    assert_eq!(report.cell_graph.half_edges.len(), 8);
    assert_eq!(report.cell_graph.faces.len(), 0);
}

/// The two weight-two caps give opposite area signs on the bounded and exterior walks.
/// Check the first edge’s fragment and a material witness at depth zero.
#[test]
fn rational_quadratic_bezier_arrangement_cell_graph_schedules_closed_conic_loop() {
    let upper = strict_new!(RationalQuadraticBezier; p(0, 0), p(4, 8), p(8, 0), r(2)).unwrap();
    let lower = strict_new!(RationalQuadraticBezier; p(8, 0), p(4, -8), p(0, 0), r(2)).unwrap();

    let report = arrange_rational_quadratic_beziers(
        &[upper, lower],
        &[vec![], vec![]],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert!(
        report
            .breakpoints
            .iter()
            .all(|breakpoints| breakpoints.len() == 2)
    );
    assert_eq!(report.fragments.len(), 2);
    assert_eq!(report.cell_graph.vertices.len(), 2);
    assert_eq!(report.cell_graph.edges.len(), 2);
    assert_eq!(report.cell_graph.half_edges.len(), 4);
    assert_eq!(
        report.cell_graph.edges[0].kind,
        CurveArrangementCellEdgeKind::RationalQuadraticBezier
    );
    assert_eq!(report.cell_graph.edges[0].fragments, vec![0]);
    assert_eq!(report.cell_graph.faces.len(), 2);
    assert!(report.cell_graph.faces.iter().any(|face| {
        face.class == CurveArrangementCellFaceClass::Bounded
            && compare_reals(
                &face.signed_area_twice,
                &Real::zero(),
                PredicatePolicy::STRICT,
            )
            .value()
                == Some(std::cmp::Ordering::Greater)
    }));
    assert!(report.cell_graph.faces.iter().any(|face| {
        face.class == CurveArrangementCellFaceClass::Exterior
            && compare_reals(
                &face.signed_area_twice,
                &Real::zero(),
                PredicatePolicy::STRICT,
            )
            .value()
                == Some(std::cmp::Ordering::Less)
    }));
    assert!(report.cell_graph.loop_roles.iter().any(|role| {
        role.class == CurveArrangementLoopRoleClass::Material
            && role.containment_depth == Some(0)
            && role.representative.is_some()
    }));
}

/// Two nested weight-two lenses with matching winding give a witnessed hole with a
/// single container.
#[test]
fn rational_quadratic_bezier_arrangement_reports_nested_same_orientation_hole_role() {
    let outer_upper =
        strict_new!(RationalQuadraticBezier; p(0, 0), p(4, 8), p(8, 0), r(2)).unwrap();
    let outer_lower =
        strict_new!(RationalQuadraticBezier; p(8, 0), p(4, -8), p(0, 0), r(2)).unwrap();
    let inner_upper =
        strict_new!(RationalQuadraticBezier; p(2, 0), p(4, 3), p(6, 0), r(2)).unwrap();
    let inner_lower =
        strict_new!(RationalQuadraticBezier; p(6, 0), p(4, -3), p(2, 0), r(2)).unwrap();

    let report = arrange_rational_quadratic_beziers(
        &[outer_upper, outer_lower, inner_upper, inner_lower],
        &[vec![], vec![], vec![], vec![]],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert!(report.cell_graph.loop_roles.iter().any(|role| {
        role.class == CurveArrangementLoopRoleClass::Hole
            && role.containment_depth == Some(1)
            && role.containers.len() == 1
            && role.representative.is_some()
    }));
}

/// Two clockwise semicircles bound a disk with a certified interior witness at depth zero.
#[test]
fn explicit_arc_loop_role_reports_isolated_material_role() {
    let upper = strict_new!(ExplicitCircularArc; p(4, 0), r(4), p(0, 0), p(8, 0), ArcDirection::Cw)
        .unwrap();
    let lower = strict_new!(ExplicitCircularArc; p(4, 0), r(4), p(8, 0), p(0, 0), ArcDirection::Cw)
        .unwrap();

    let report = arrange_explicit_arcs(&[upper, lower], PredicatePolicy::STRICT).unwrap();

    assert!(report.cell_graph.loop_roles.iter().any(|role| {
        role.class == CurveArrangementLoopRoleClass::Material
            && role.containment_depth == Some(0)
            && role.representative.is_some()
    }));
}

/// Equal source orientation still gives the smaller concentric disk a single container and
/// a depth-one hole role.
#[test]
fn explicit_arc_loop_role_reports_nested_same_orientation_hole_role() {
    let outer_upper =
        strict_new!(ExplicitCircularArc; p(4, 0), r(4), p(0, 0), p(8, 0), ArcDirection::Cw)
            .unwrap();
    let outer_lower =
        strict_new!(ExplicitCircularArc; p(4, 0), r(4), p(8, 0), p(0, 0), ArcDirection::Cw)
            .unwrap();
    let inner_upper =
        strict_new!(ExplicitCircularArc; p(4, 0), r(2), p(2, 0), p(6, 0), ArcDirection::Cw)
            .unwrap();
    let inner_lower =
        strict_new!(ExplicitCircularArc; p(4, 0), r(2), p(6, 0), p(2, 0), ArcDirection::Cw)
            .unwrap();

    let report = arrange_explicit_arcs(
        &[outer_upper, outer_lower, inner_upper, inner_lower],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert!(report.cell_graph.loop_roles.iter().any(|role| {
        role.class == CurveArrangementLoopRoleClass::Hole
            && role.containment_depth == Some(1)
            && role.containers.len() == 1
            && role.representative.is_some()
    }));
}

/// Quarter-turn subdivision of concentric circles must preserve the inner hole and its
/// interior witness.
#[test]
fn explicit_arc_loop_role_reports_non_cardinal_representative_hole_role() {
    let outer = [
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(0, 5), ArcDirection::Ccw)
            .unwrap(),
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(0, 5), p(-5, 0), ArcDirection::Ccw)
            .unwrap(),
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(-5, 0), p(0, -5), ArcDirection::Ccw)
            .unwrap(),
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(0, -5), p(5, 0), ArcDirection::Ccw)
            .unwrap(),
    ];
    let inner = [
        strict_new!(ExplicitCircularArc; p(0, 0), r(3), p(3, 0), p(0, 3), ArcDirection::Ccw)
            .unwrap(),
        strict_new!(ExplicitCircularArc; p(0, 0), r(3), p(0, 3), p(-3, 0), ArcDirection::Ccw)
            .unwrap(),
        strict_new!(ExplicitCircularArc; p(0, 0), r(3), p(-3, 0), p(0, -3), ArcDirection::Ccw)
            .unwrap(),
        strict_new!(ExplicitCircularArc; p(0, 0), r(3), p(0, -3), p(3, 0), ArcDirection::Ccw)
            .unwrap(),
    ];
    let arcs = [
        outer[0].clone(),
        outer[1].clone(),
        outer[2].clone(),
        outer[3].clone(),
        inner[0].clone(),
        inner[1].clone(),
        inner[2].clone(),
        inner[3].clone(),
    ];

    let report = arrange_explicit_arcs(&arcs, PredicatePolicy::STRICT).unwrap();

    assert!(report.cell_graph.loop_roles.iter().any(|role| {
        role.class == CurveArrangementLoopRoleClass::Hole
            && role.containment_depth == Some(1)
            && role.containers.len() == 1
            && role.representative.is_some()
    }));
}

/// A probe at height 1/2 can graze the smaller circle. Both disjoint disks must retain
/// decided depth-zero roles.
#[test]
fn explicit_arc_loop_role_ignores_disjoint_tangent_ray_contact() {
    let left_upper =
        strict_new!(ExplicitCircularArc; p(0, 0), r(1), p(-1, 0), p(1, 0), ArcDirection::Cw)
            .unwrap();
    let left_lower =
        strict_new!(ExplicitCircularArc; p(0, 0), r(1), p(1, 0), p(-1, 0), ArcDirection::Cw)
            .unwrap();
    let right_upper = strict_new!(ExplicitCircularArc;
        p(4, 1),
        rq(1, 2),
        pq(7, 2, 1, 1),
        pq(9, 2, 1, 1),
        ArcDirection::Cw,
    )
    .unwrap();
    let right_lower = strict_new!(ExplicitCircularArc;
        p(4, 1),
        rq(1, 2),
        pq(9, 2, 1, 1),
        pq(7, 2, 1, 1),
        ArcDirection::Cw,
    )
    .unwrap();

    let report = arrange_explicit_arcs(
        &[left_upper, left_lower, right_upper, right_lower],
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(
        report
            .cell_graph
            .loop_roles
            .iter()
            .filter(|role| role.class == CurveArrangementLoopRoleClass::Material
                && role.containment_depth == Some(0))
            .count(),
        2
    );
    assert!(
        !report
            .cell_graph
            .loop_roles
            .iter()
            .any(|role| role.class == CurveArrangementLoopRoleClass::Uncertain)
    );
}

/// Check two disjoint lenses for each family. The ray through the left witness cuts the
/// right lens twice or grazes its minimum at exactly half parameter. Both cases have
/// even parity.
#[test]
fn bezier_loop_roles_ignore_disjoint_tangent_ray_contacts() {
    let half = BezierParameter::new(1, 2).unwrap();
    for (tangent, quadratic_min_control, cubic_control_y, conic_min_control) in [
        (false, p(4, -1), rq(-1, 3), pq(4, 1, -1, 2)),
        (true, pq(4, 1, -1, 2), rq(1, 6), p(4, 0)),
    ] {
        let q_report = arrange_quadratic_beziers(
            &[
                QuadraticBezier::new(p(-1, 0), p(0, 1), p(1, 0)),
                QuadraticBezier::new(p(1, 0), p(0, -1), p(-1, 0)),
                QuadraticBezier::new(p(3, 1), p(4, 3), p(5, 1)),
                QuadraticBezier::new(p(5, 1), quadratic_min_control, p(3, 1)),
            ],
            &[vec![], vec![], vec![], vec![]],
            PredicatePolicy::STRICT,
        )
        .unwrap();
        assert_eq!(
            q_report
                .cell_graph
                .loop_roles
                .iter()
                .filter(|role| role.class == CurveArrangementLoopRoleClass::Material
                    && role.containment_depth == Some(0))
                .count(),
            2
        );

        let c_report = arrange_cubic_beziers(
            &[
                CubicBezier::new(p(-1, 0), p(-1, 1), p(1, 1), p(1, 0)),
                CubicBezier::new(p(1, 0), p(1, -1), p(-1, -1), p(-1, 0)),
                CubicBezier::new(p(3, 1), pq(11, 3, 7, 3), pq(13, 3, 7, 3), p(5, 1)),
                CubicBezier::new(
                    p(5, 1),
                    Point2::new(rq(13, 3), cubic_control_y.clone()),
                    Point2::new(rq(11, 3), cubic_control_y),
                    p(3, 1),
                ),
            ],
            &[vec![], vec![], vec![], vec![]],
            PredicatePolicy::STRICT,
        )
        .unwrap();
        assert_eq!(
            c_report
                .cell_graph
                .loop_roles
                .iter()
                .filter(|role| role.class == CurveArrangementLoopRoleClass::Material
                    && role.containment_depth == Some(0))
                .count(),
            2
        );

        let conic_report = arrange_rational_quadratic_beziers(
            &[
                strict_new!(RationalQuadraticBezier; p(-1, 0), p(0, 1), p(1, 0), r(2)).unwrap(),
                strict_new!(RationalQuadraticBezier; p(1, 0), p(0, -1), p(-1, 0), r(2)).unwrap(),
                strict_new!(RationalQuadraticBezier; p(3, 1), p(4, 3), p(5, 1), r(2)).unwrap(),
                strict_new!(RationalQuadraticBezier; p(5, 1), conic_min_control, p(3, 1), r(2))
                    .unwrap(),
            ],
            &[vec![], vec![], vec![], vec![]],
            PredicatePolicy::STRICT,
        )
        .unwrap();
        assert_eq!(
            conic_report
                .cell_graph
                .loop_roles
                .iter()
                .filter(|role| role.class == CurveArrangementLoopRoleClass::Material
                    && role.containment_depth == Some(0))
                .count(),
            2
        );
        for (graph, witness, minimum) in [
            (
                &q_report.cell_graph,
                pq(0, 1, 1, 4),
                q_report.curves[3].eval(half),
            ),
            (
                &c_report.cell_graph,
                pq(0, 1, 3, 8),
                c_report.curves[3].eval(half),
            ),
            (
                &conic_report.cell_graph,
                pq(0, 1, 1, 3),
                conic_report.curves[3].eval(half).unwrap(),
            ),
        ] {
            assert!(graph.loop_roles.iter().any(|role| {
                role.class == CurveArrangementLoopRoleClass::Material
                    && role.representative.as_ref() == Some(&witness)
            }));
            assert_eq!(
                minimum,
                Point2::new(r(4), if tangent { witness.y } else { r(0) })
            );
        }
    }
}

/// The right branch has height 3/8 + (2t − 1)³. Its stationary crossing of the left
/// witness ray must pair with the return crossing.
#[test]
fn cubic_loop_roles_count_triple_ray_roots_as_crossings() {
    let left_upper = CubicBezier::new(p(-1, 0), p(-1, 1), p(1, 1), p(1, 0));
    let left_lower = CubicBezier::new(p(1, 0), p(1, -1), p(-1, -1), p(-1, 0));
    let triple_crossing = CubicBezier::new(
        pq(3, 1, -5, 8),
        pq(11, 3, 11, 8),
        pq(13, 3, -5, 8),
        pq(5, 1, 11, 8),
    );
    let right_return = CubicBezier::new(
        pq(5, 1, 11, 8),
        pq(7, 1, 17, 24),
        pq(7, 1, 1, 24),
        pq(3, 1, -5, 8),
    );

    let report = arrange_cubic_beziers(
        &[left_upper, left_lower, triple_crossing, right_return],
        &[vec![], vec![], vec![], vec![]],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert!(report.cell_graph.loop_roles.iter().any(|role| {
        role.class == CurveArrangementLoopRoleClass::Material
            && role.representative == Some(pq(0, 1, 3, 8))
            && role.containment_depth == Some(0)
    }));
    assert!(report.cell_graph.loop_roles.iter().any(|role| {
        role.class == CurveArrangementLoopRoleClass::Material && role.containment_depth == Some(0)
    }));
    assert!(!report.cell_graph.loop_roles.iter().any(|role| {
        matches!(
            role.blocker,
            Some(
                CurveArrangementLoopRoleBlocker::TangentContact
                    | CurveArrangementLoopRoleBlocker::UnsupportedCubicRay
            )
        )
    }));
}

/// Oppositely directed copies of an arc, quadratic, cubic or weighted conic share one
/// edge while retaining both source fragments.
#[test]
fn curve_cell_graph_merges_exact_duplicate_curved_spans() {
    let arc_forward =
        strict_new!(ExplicitCircularArc; p(4, 0), r(4), p(0, 0), p(8, 0), ArcDirection::Ccw)
            .unwrap();
    let arc_reverse =
        strict_new!(ExplicitCircularArc; p(4, 0), r(4), p(8, 0), p(0, 0), ArcDirection::Cw)
            .unwrap();
    let arc_report =
        arrange_explicit_arcs(&[arc_forward, arc_reverse], PredicatePolicy::STRICT).unwrap();
    assert_eq!(arc_report.cell_graph.edges.len(), 1);
    assert_eq!(arc_report.cell_graph.edges[0].fragments.len(), 2);

    let quadratic_forward = QuadraticBezier::new(p(0, 0), p(4, 8), p(8, 0));
    let quadratic_reverse = QuadraticBezier::new(p(8, 0), p(4, 8), p(0, 0));
    let quadratic_report = arrange_quadratic_beziers(
        &[quadratic_forward, quadratic_reverse],
        &[vec![], vec![]],
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(quadratic_report.cell_graph.edges.len(), 1);
    assert_eq!(quadratic_report.cell_graph.edges[0].fragments.len(), 2);

    let cubic_forward = CubicBezier::new(p(0, 0), p(2, 8), p(6, 8), p(8, 0));
    let cubic_reverse = CubicBezier::new(p(8, 0), p(6, 8), p(2, 8), p(0, 0));
    let cubic_report = arrange_cubic_beziers(
        &[cubic_forward, cubic_reverse],
        &[vec![], vec![]],
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(cubic_report.cell_graph.edges.len(), 1);
    assert_eq!(cubic_report.cell_graph.edges[0].fragments.len(), 2);

    let conic_forward =
        strict_new!(RationalQuadraticBezier; p(0, 0), p(4, 8), p(8, 0), r(2)).unwrap();
    let conic_reverse =
        strict_new!(RationalQuadraticBezier; p(8, 0), p(4, 8), p(0, 0), r(2)).unwrap();
    let conic_report = arrange_rational_quadratic_beziers(
        &[conic_forward, conic_reverse],
        &[vec![], vec![]],
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(conic_report.cell_graph.edges.len(), 1);
    assert_eq!(conic_report.cell_graph.edges[0].fragments.len(), 2);
}

/// The closing chord meets the arch at both ends of the unit interval.
#[test]
fn line_quadratic_bezier_intersection_finds_endpoint_events() {
    let curve = QuadraticBezier::new(p(0, 0), p(4, 4), p(8, 0));
    let line = strict_segment!(p(0, 0), p(8, 0));

    let report =
        intersect_axis_aligned_line_quadratic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(
        report.class,
        LineQuadraticBezierIntersectionClass::TwoPoints
    );
    assert_eq!(report.intersections.len(), 2);
    assert_eq!(report.intersections[0].parameter, r(0));
    assert_eq!(report.intersections[0].point, p(0, 0));
    assert_eq!(report.intersections[1].parameter, r(1));
    assert_eq!(report.intersections[1].point, p(8, 0));
}

/// A horizontal at the arch maximum has one regular double root at t=1/2.
#[test]
fn line_quadratic_bezier_intersection_classifies_tangent_event() {
    let curve = QuadraticBezier::new(p(0, 0), p(4, 4), p(8, 0));
    let line = strict_segment!(p(0, 2), p(8, 2));

    let report =
        intersect_axis_aligned_line_quadratic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineQuadraticBezierIntersectionClass::Tangent);
    assert_eq!(report.intersections.len(), 1);
    assert_eq!(report.intersections[0].parameter, rq(1, 2));
    assert_eq!(report.intersections[0].point, p(4, 2));
}

/// Shortening the chord to the left endpoint excludes the other support root.
#[test]
fn line_quadratic_bezier_intersection_clips_to_segment_bounds() {
    let curve = QuadraticBezier::new(p(0, 0), p(4, 4), p(8, 0));
    let line = strict_segment!(p(-1, 0), p(1, 0));

    let report =
        intersect_axis_aligned_line_quadratic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineQuadraticBezierIntersectionClass::OnePoint);
    assert_eq!(report.intersections.len(), 1);
    assert_eq!(report.intersections[0].parameter, r(0));
    assert_eq!(report.intersections[0].point, p(0, 0));
}

/// The middle half of an affine quadratic lifts to parameters 1/4 and 3/4.
#[test]
fn line_quadratic_bezier_intersection_promotes_degree_elevated_overlap() {
    let curve = QuadraticBezier::new(p(0, 0), p(4, 0), p(8, 0));
    let line = strict_segment!(p(2, 0), p(6, 0));

    let report =
        intersect_axis_aligned_line_quadratic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineQuadraticBezierIntersectionClass::Overlap);
    assert_eq!(report.intersections.len(), 2);
    assert_eq!(report.intersections[0].parameter, rq(1, 4));
    assert_eq!(report.intersections[0].point, p(2, 0));
    assert_eq!(report.intersections[1].parameter, rq(3, 4));
    assert_eq!(report.intersections[1].point, p(6, 0));
}

/// Only the general predicate can clip the diagonal through the quarter and half
/// visits.
#[test]
fn line_quadratic_bezier_intersection_solves_general_diagonal_secant() {
    let curve = QuadraticBezier::new(p(0, 0), p(2, 4), p(4, 0));
    let line = strict_segment!(p(0, 1), p(8, 5));

    let legacy_report =
        intersect_axis_aligned_line_quadratic_bezier(&line, &curve, PredicatePolicy::STRICT);
    assert_eq!(
        legacy_report.class,
        LineQuadraticBezierIntersectionClass::Unknown
    );

    let report = intersect_line_quadratic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(
        report.class,
        LineQuadraticBezierIntersectionClass::TwoPoints
    );
    assert_eq!(report.intersections.len(), 2);
    assert_eq!(report.intersections[0].parameter, rq(1, 4));
    assert_eq!(report.intersections[0].point, pq(1, 1, 3, 2));
    assert_eq!(report.intersections[1].parameter, rq(1, 2));
    assert_eq!(report.intersections[1].point, p(2, 2));
}

/// The line y=x+1/2 touches the arch once at (1,3/2).
#[test]
fn line_quadratic_bezier_intersection_solves_general_diagonal_tangent() {
    let curve = QuadraticBezier::new(p(0, 0), p(2, 4), p(4, 0));
    let line = strict_segment!(pq(0, 1, 1, 2), pq(3, 1, 7, 2));

    let report = intersect_line_quadratic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineQuadraticBezierIntersectionClass::Tangent);
    assert_eq!(report.intersections.len(), 1);
    assert_eq!(report.intersections[0].parameter, rq(1, 4));
    assert_eq!(report.intersections[0].point, pq(1, 1, 3, 2));
}

/// Invert both endpoints on the diagonal image x=y=2t+t².
#[test]
fn line_quadratic_bezier_intersection_promotes_general_nonlinear_overlap() {
    let curve = QuadraticBezier::new(p(0, 0), p(1, 1), p(3, 3));
    let line = strict_segment!(pq(9, 16, 9, 16), pq(33, 16, 33, 16));

    let report = intersect_line_quadratic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineQuadraticBezierIntersectionClass::Overlap);
    assert_eq!(report.intersections.len(), 2);
    assert_eq!(report.intersections[0].parameter, rq(1, 4));
    assert_eq!(report.intersections[0].point, pq(9, 16, 9, 16));
    assert_eq!(report.intersections[1].parameter, rq(3, 4));
    assert_eq!(report.intersections[1].point, pq(33, 16, 33, 16));
}

/// The horizontal at height three meets both quarter visits. Check source intervals and graph counts.
#[test]
fn line_quadratic_bezier_arrangement_splits_certified_secant_roots() {
    let curve = QuadraticBezier::new(p(0, 0), p(4, 8), p(8, 0));
    let line = strict_segment!(p(0, 3), p(8, 3));

    let report =
        arrange_line_segments_with_quadratic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineQuadraticBezierIntersectionClass::TwoPoints
    );
    assert_eq!(report.line_breakpoints[0].len(), 4);
    assert_eq!(report.bezier_breakpoints[0].len(), 4);
    assert_eq!(report.line_fragments.len(), 3);
    assert_eq!(report.bezier_fragments.len(), 3);
    assert_eq!(report.line_breakpoints[0][0].point, p(0, 3));
    assert_eq!(report.line_breakpoints[0][1].point, p(2, 3));
    assert_eq!(report.line_breakpoints[0][2].point, p(6, 3));
    assert_eq!(report.line_breakpoints[0][3].point, p(8, 3));
    assert_eq!(report.bezier_breakpoints[0][0].parameter, r(0));
    assert_eq!(report.bezier_breakpoints[0][1].parameter, rq(1, 4));
    assert_eq!(report.bezier_breakpoints[0][2].parameter, rq(3, 4));
    assert_eq!(report.bezier_breakpoints[0][3].parameter, r(1));
    assert_eq!(report.bezier_fragments[0].curve.end(), &p(2, 3));
    assert_eq!(report.bezier_fragments[1].curve.start(), &p(2, 3));
    assert_eq!(report.bezier_fragments[1].curve.end(), &p(6, 3));
    assert_eq!(report.bezier_fragments[2].curve.start(), &p(6, 3));
    assert_eq!(report.cell_graph.vertices.len(), 6);
    assert_eq!(report.cell_graph.edges.len(), 6);
    assert_eq!(report.cell_graph.half_edges.len(), 12);
}

/// Check the diagonal meets at one quarter and one half and splits each operand into three.
#[test]
fn line_quadratic_bezier_arrangement_splits_general_diagonal_secant_roots() {
    let curve = QuadraticBezier::new(p(0, 0), p(2, 4), p(4, 0));
    let line = strict_segment!(p(0, 1), p(8, 5));

    let report =
        arrange_line_segments_with_quadratic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineQuadraticBezierIntersectionClass::TwoPoints
    );
    assert_eq!(report.line_breakpoints[0].len(), 4);
    assert_eq!(report.bezier_breakpoints[0].len(), 4);
    assert_eq!(report.bezier_breakpoints[0][1].parameter, rq(1, 4));
    assert_eq!(report.bezier_breakpoints[0][1].point, pq(1, 1, 3, 2));
    assert_eq!(report.bezier_breakpoints[0][2].parameter, rq(1, 2));
    assert_eq!(report.bezier_breakpoints[0][2].point, p(2, 2));
    assert_eq!(report.line_fragments.len(), 3);
    assert_eq!(report.bezier_fragments.len(), 3);
    assert_eq!(
        report.cell_graph.half_edges.len(),
        report.cell_graph.edges.len() * 2
    );
}

/// The parabolic cap has height 16t(1−t) over x = 8t. Its doubled area is 128/3.
#[test]
fn line_quadratic_bezier_cell_graph_schedules_parabolic_face() {
    let curve = QuadraticBezier::new(p(0, 0), p(4, 8), p(8, 0));
    let chord = strict_segment!(p(0, 0), p(8, 0));

    let report =
        arrange_line_segments_with_quadratic_beziers(&[chord], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineQuadraticBezierIntersectionClass::TwoPoints
    );
    assert_eq!(report.line_fragments.len(), 1);
    assert_eq!(report.bezier_fragments.len(), 1);
    assert_eq!(report.cell_graph.vertices.len(), 2);
    assert_eq!(report.cell_graph.edges.len(), 2);
    assert_eq!(report.cell_graph.half_edges.len(), 4);
    assert_eq!(report.cell_graph.faces.len(), 2);
    assert!(report.cell_graph.faces.iter().any(|face| {
        face.class == CurveArrangementCellFaceClass::Bounded && face.signed_area_twice == rq(128, 3)
    }));
    assert!(report.cell_graph.faces.iter().any(|face| {
        face.class == CurveArrangementCellFaceClass::Exterior
            && face.signed_area_twice == -rq(128, 3)
    }));
}

/// The two irrational solutions of 8t(1−t) = 1 split both the arch and the horizontal
/// secant into three pieces.
#[test]
fn line_quadratic_bezier_arrangement_splits_exact_algebraic_secant_roots() {
    let curve = QuadraticBezier::new(p(0, 0), p(4, 4), p(8, 0));
    let line = strict_segment!(p(0, 1), p(8, 1));

    let report =
        arrange_line_segments_with_quadratic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineQuadraticBezierIntersectionClass::TwoPoints
    );
    assert_eq!(report.events[0].intersection.intersections.len(), 2);
    assert_eq!(report.line_breakpoints[0].len(), 4);
    assert_eq!(report.bezier_breakpoints[0].len(), 4);
    assert_eq!(report.line_fragments.len(), 3);
    assert_eq!(report.bezier_fragments.len(), 3);
}

/// The double root at the apex gives one interior cut per source and a common endpoint
/// at (4, 2).
#[test]
fn line_quadratic_bezier_arrangement_splits_tangent_curve_once() {
    let curve = QuadraticBezier::new(p(0, 0), p(4, 4), p(8, 0));
    let line = strict_segment!(p(0, 2), p(8, 2));

    let report =
        arrange_line_segments_with_quadratic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineQuadraticBezierIntersectionClass::Tangent
    );
    assert_eq!(report.line_breakpoints[0].len(), 3);
    assert_eq!(report.bezier_breakpoints[0].len(), 3);
    assert_eq!(report.bezier_breakpoints[0][1].parameter, rq(1, 2));
    assert_eq!(report.bezier_fragments.len(), 2);
    assert_eq!(report.bezier_fragments[0].curve.end(), &p(4, 2));
    assert_eq!(report.bezier_fragments[1].curve.start(), &p(4, 2));
}

/// Clipping the degree-elevated line x = 8t to [2, 6] cuts only the quadratic, at the
/// quarter and three-quarter parameters.
#[test]
fn line_quadratic_bezier_arrangement_splits_degree_elevated_overlap() {
    let curve = QuadraticBezier::new(p(0, 0), p(4, 0), p(8, 0));
    let line = strict_segment!(p(2, 0), p(6, 0));

    let report =
        arrange_line_segments_with_quadratic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineQuadraticBezierIntersectionClass::Overlap
    );
    assert_eq!(report.line_breakpoints[0].len(), 2);
    assert_eq!(report.bezier_breakpoints[0].len(), 4);
    assert_eq!(report.line_fragments.len(), 1);
    assert_eq!(report.bezier_fragments.len(), 3);
    assert_eq!(report.bezier_breakpoints[0][1].parameter, rq(1, 4));
    assert_eq!(report.bezier_breakpoints[0][2].parameter, rq(3, 4));
}

/// Invert x = 2t + t² at 9/16 and 33/16. The two exact boundaries split only the
/// quadratic.
#[test]
fn line_quadratic_bezier_arrangement_promotes_monotone_nonlinear_overlap() {
    let curve = QuadraticBezier::new(p(0, 0), p(1, 0), p(3, 0));
    let line = strict_segment!(pq(9, 16, 0, 1), pq(33, 16, 0, 1));

    let report =
        arrange_line_segments_with_quadratic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineQuadraticBezierIntersectionClass::Overlap
    );
    assert_eq!(report.events[0].intersection.intersections.len(), 2);
    assert_eq!(
        report.events[0].intersection.intersections[0].parameter,
        rq(1, 4)
    );
    assert_eq!(
        report.events[0].intersection.intersections[1].parameter,
        rq(3, 4)
    );
    assert_eq!(report.line_breakpoints[0].len(), 2);
    assert_eq!(report.bezier_breakpoints[0].len(), 4);
    assert_eq!(report.line_fragments.len(), 1);
    assert_eq!(report.bezier_fragments.len(), 3);
}

/// The same nonlinear chart on the diagonal gives two rational cuts. The graph keeps one
/// line and three quadratic edges.
#[test]
fn line_quadratic_bezier_arrangement_promotes_general_nonlinear_overlap() {
    let curve = QuadraticBezier::new(p(0, 0), p(1, 1), p(3, 3));
    let line = strict_segment!(pq(9, 16, 9, 16), pq(33, 16, 33, 16));

    let report =
        arrange_line_segments_with_quadratic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineQuadraticBezierIntersectionClass::Overlap
    );
    assert_eq!(report.events[0].intersection.intersections.len(), 2);
    assert_eq!(
        report.events[0].intersection.intersections[0].parameter,
        rq(1, 4)
    );
    assert_eq!(
        report.events[0].intersection.intersections[1].parameter,
        rq(3, 4)
    );
    assert_eq!(report.line_breakpoints[0].len(), 2);
    assert_eq!(report.bezier_breakpoints[0].len(), 4);
    assert_eq!(report.line_fragments.len(), 1);
    assert_eq!(report.bezier_fragments.len(), 3);
    assert_eq!(report.cell_graph.edges.len(), 4);
    assert_eq!(report.cell_graph.half_edges.len(), 8);
}

/// The two positive inverse roots of x = 4t + 4t² at 2 and 6 are irrational.
/// Both must split the quadratic, giving three spans.
#[test]
fn line_quadratic_bezier_arrangement_promotes_ordered_algebraic_overlap() {
    let curve = QuadraticBezier::new(p(0, 0), p(2, 0), p(8, 0));
    let line = strict_segment!(p(2, 0), p(6, 0));

    let report =
        arrange_line_segments_with_quadratic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineQuadraticBezierIntersectionClass::Overlap
    );
    assert_eq!(report.events[0].intersection.intersections.len(), 2);
    assert_eq!(report.line_breakpoints[0].len(), 2);
    assert_eq!(report.bezier_breakpoints[0].len(), 4);
    assert_eq!(report.line_fragments.len(), 1);
    assert_eq!(report.bezier_fragments.len(), 3);
}

/// A collinear return through x = 2 makes the overlap unresolved. Neither source
/// receives an interior cut.
#[test]
fn line_quadratic_bezier_arrangement_keeps_nonmonotone_line_image_overlap_unknown() {
    let curve = QuadraticBezier::new(p(0, 0), p(8, 0), p(0, 0));
    let line = strict_segment!(p(2, 0), p(6, 0));

    let report =
        arrange_line_segments_with_quadratic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineQuadraticBezierIntersectionClass::Unknown
    );
    assert_eq!(report.line_breakpoints[0].len(), 2);
    assert_eq!(report.bezier_breakpoints[0].len(), 2);
}

/// On the diagonal the returning quadratic visits (1, 1) twice. Leave the event
/// unresolved with no isolated hits or interior cuts.
#[test]
fn line_quadratic_bezier_arrangement_keeps_general_nonmonotone_overlap_unknown() {
    let curve = QuadraticBezier::new(p(0, 0), p(4, 4), p(0, 0));
    let line = strict_segment!(p(1, 1), p(3, 3));

    let report =
        arrange_line_segments_with_quadratic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineQuadraticBezierIntersectionClass::Unknown
    );
    assert!(report.events[0].intersection.intersections.is_empty());
    assert_eq!(report.line_breakpoints[0].len(), 2);
    assert_eq!(report.bezier_breakpoints[0].len(), 2);
}

/// A point segment supplies no parameter direction. Identify the offending line before
/// scheduling quadratic events.
#[test]
fn line_quadratic_bezier_arrangement_rejects_degenerate_line_order() {
    let curve = QuadraticBezier::new(p(0, 0), p(4, 8), p(8, 0));
    let line = strict_segment!(p(2, 3), p(2, 3));

    let err =
        arrange_line_segments_with_quadratic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap_err();

    assert_eq!(
        err,
        hyperpath::LineQuadraticBezierArrangementError::DegenerateLine { line: 0 }
    );
}

/// The degree-elevated arch reaches height 9/4 at both quarter points.
#[test]
fn line_cubic_bezier_intersection_finds_quadratic_secant_events() {
    let curve = CubicBezier::new(p(0, 0), pq(8, 3, 4, 1), pq(16, 3, 4, 1), p(8, 0));
    let line = strict_segment!(pq(0, 1, 9, 4), pq(8, 1, 9, 4));

    let report = intersect_axis_aligned_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineCubicBezierIntersectionClass::TwoPoints);
    assert_eq!(report.intersections.len(), 2);
    assert_eq!(report.intersections[0].parameter, rq(1, 4));
    assert_eq!(report.intersections[0].point, pq(2, 1, 9, 4));
    assert_eq!(report.intersections[1].parameter, rq(3, 4));
    assert_eq!(report.intersections[1].point, pq(6, 1, 9, 4));
}

/// Retain one visit at the regular maximum of the degree-elevated arch.
#[test]
fn line_cubic_bezier_intersection_classifies_quadratic_tangent() {
    let tangent_curve = CubicBezier::new(p(0, 0), pq(8, 3, 4, 1), pq(16, 3, 4, 1), p(8, 0));
    let tangent_line = strict_segment!(p(0, 3), p(8, 3));

    let report = intersect_axis_aligned_line_cubic_bezier(
        &tangent_line,
        &tangent_curve,
        PredicatePolicy::STRICT,
    );

    assert_eq!(report.class, LineCubicBezierIntersectionClass::Tangent);
    assert_eq!(report.intersections.len(), 1);
    assert_eq!(report.intersections[0].parameter, rq(1, 2));
    assert_eq!(report.intersections[0].point, p(4, 3));
}

/// Substitution of the diagonal lowers the cubic to a quadratic with roots 1/6 and
/// 1/2.
#[test]
fn line_cubic_bezier_intersection_solves_general_diagonal_quadratic_secant() {
    let curve = CubicBezier::new(p(0, 0), pq(8, 3, 4, 1), pq(16, 3, 4, 1), p(8, 0));
    let line = strict_segment!(p(0, 1), p(8, 5));

    let legacy_report =
        intersect_axis_aligned_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);
    assert_eq!(
        legacy_report.class,
        LineCubicBezierIntersectionClass::Unknown
    );

    let report = intersect_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineCubicBezierIntersectionClass::TwoPoints);
    assert_eq!(report.intersections.len(), 2);
    assert_eq!(report.intersections[0].parameter, rq(1, 6));
    assert_eq!(report.intersections[0].point, pq(4, 3, 5, 3));
    assert_eq!(report.intersections[1].parameter, rq(1, 2));
    assert_eq!(report.intersections[1].point, p(4, 3));
}

/// The diagonal y=x+1/3 touches the elevated arch at t=1/6.
#[test]
fn line_cubic_bezier_intersection_solves_general_diagonal_quadratic_tangent() {
    let curve = CubicBezier::new(p(0, 0), pq(8, 3, 4, 1), pq(16, 3, 4, 1), p(8, 0));
    let line = strict_segment!(pq(0, 1, 1, 3), pq(3, 1, 10, 3));

    let report = intersect_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineCubicBezierIntersectionClass::Tangent);
    assert_eq!(report.intersections.len(), 1);
    assert_eq!(report.intersections[0].parameter, rq(1, 6));
    assert_eq!(report.intersections[0].point, pq(4, 3, 5, 3));
}

/// Interior inverse values on a genuine diagonal cubic lack direct split witnesses.
#[test]
fn line_cubic_bezier_intersection_keeps_general_collinear_overlap_unknown() {
    let curve = CubicBezier::new(p(0, 0), p(1, 1), p(7, 7), p(8, 8));
    let line = strict_segment!(p(2, 2), p(6, 6));

    let report = intersect_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineCubicBezierIntersectionClass::Unknown);
    assert!(report.intersections.is_empty());
    assert!(report.support_overlap.is_none());
    assert!(report.algebraic_support_roots.is_empty());
}

/// The trisection controls make projected position affine on the diagonal.
#[test]
fn line_cubic_bezier_intersection_promotes_general_degree_elevated_overlap() {
    let curve = CubicBezier::new(p(0, 0), pq(8, 3, 8, 3), pq(16, 3, 16, 3), p(8, 8));
    let line = strict_segment!(p(2, 2), p(6, 6));

    let report = intersect_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineCubicBezierIntersectionClass::Overlap);
    assert_eq!(report.intersections.len(), 2);
    assert_eq!(report.intersections[0].parameter, rq(1, 4));
    assert_eq!(report.intersections[0].point, p(2, 2));
    assert_eq!(report.intersections[1].parameter, rq(3, 4));
    assert_eq!(report.intersections[1].point, p(6, 6));
    assert!(report.support_overlap.is_none());
    assert!(report.algebraic_support_roots.is_empty());
}

/// A segment covering the whole monotone cubic uses its original parameter endpoints.
#[test]
fn line_cubic_bezier_intersection_promotes_general_nonlinear_endpoint_overlap() {
    let curve = CubicBezier::new(p(0, 0), p(1, 1), p(7, 7), p(8, 8));
    let line = strict_segment!(p(-1, -1), p(9, 9));

    let report = intersect_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineCubicBezierIntersectionClass::Overlap);
    assert_eq!(report.intersections.len(), 2);
    assert_eq!(report.intersections[0].parameter, r(0));
    assert_eq!(report.intersections[0].point, p(0, 0));
    assert_eq!(report.intersections[1].parameter, r(1));
    assert_eq!(report.intersections[1].point, p(8, 8));
    assert!(report.support_overlap.is_none());
    assert!(report.algebraic_support_roots.is_empty());
}

/// The returning diagonal cubic covers the segment twice. The direct predicate leaves
/// the class unknown and supplies no isolated roots or overlap record.
#[test]
fn line_cubic_bezier_intersection_keeps_general_nonmonotone_overlap_unknown() {
    let curve = CubicBezier::new(p(0, 0), p(8, 8), p(0, 0), p(0, 0));
    let line = strict_segment!(p(1, 1), p(3, 3));

    let report = intersect_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineCubicBezierIntersectionClass::Unknown);
    assert!(report.intersections.is_empty());
    assert!(report.support_overlap.is_none());
    assert!(report.algebraic_support_roots.is_empty());
}

/// Invert the affine chart at quarter and three-quarter distance along the cubic.
#[test]
fn line_cubic_bezier_intersection_promotes_degree_elevated_overlap() {
    let curve = CubicBezier::new(p(0, 0), pq(8, 3, 0, 1), pq(16, 3, 0, 1), p(8, 0));
    let line = strict_segment!(p(2, 0), p(6, 0));

    let report = intersect_axis_aligned_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineCubicBezierIntersectionClass::Overlap);
    assert_eq!(report.intersections.len(), 2);
    assert_eq!(report.intersections[0].parameter, rq(1, 4));
    assert_eq!(report.intersections[0].point, p(2, 0));
    assert_eq!(report.intersections[1].parameter, rq(3, 4));
    assert_eq!(report.intersections[1].point, p(6, 0));
}

/// Containing the full monotone image permits the two native endpoints. The larger line's
/// inverse boundaries lie outside the cubic.
#[test]
fn line_cubic_bezier_intersection_promotes_nonlinear_same_support_endpoint_overlap() {
    let curve = CubicBezier::new(p(0, 0), p(1, 0), p(7, 0), p(8, 0));
    let line = strict_segment!(p(-1, 0), p(9, 0));

    let report = intersect_axis_aligned_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineCubicBezierIntersectionClass::Overlap);
    assert_eq!(report.intersections.len(), 2);
    assert_eq!(report.intersections[0].parameter, r(0));
    assert_eq!(report.intersections[0].point, p(0, 0));
    assert_eq!(report.intersections[1].parameter, r(1));
    assert_eq!(report.intersections[1].point, p(8, 0));
    let overlap = report.support_overlap.as_ref().unwrap();
    assert_eq!(
        overlap.monotonicity,
        LineCubicBezierSupportOverlapMonotonicity::Monotone
    );
    assert_eq!(overlap.hodograph_controls, [r(3), r(18), r(3)]);
    assert_eq!(overlap.inverse_boundary_roots.len(), 2);
    assert!(overlap.inverse_boundary_roots.iter().all(|boundary| {
        boundary
            .roots
            .iter()
            .all(|root| root.parameter_domain == LineCubicAlgebraicRootDomain::OutsideUnitInterval)
    }));
}

/// For (3t², 2t³), y=1 selects t=2^(-1/3) and line parameter t².
/// Inspect the schedule inside the scope so its own failure cannot be
/// masked by the outer solver receipt.
#[test]
fn cubic_contact_budget_and_retry() {
    use hyperpath::{
        BezierContactFailure::WorkDenied, LineCubicBezierArrangementError::ContactFailure,
    };
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_budget, with_cancellable_budget,
    };

    let curves = [CubicBezier::new(p(0, 0), p(0, 0), p(1, 0), p(3, 2))];
    let lines = [strict_segment!(p(0, 1), p(3, 1))];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let schedule = || arrange_line_segments_with_cubic_beziers(&lines, &curves, policy);
        let denied = || assert_eq!(schedule().unwrap_err(), ContactFailure(WorkDenied));
        for (refinements, promotions, kind) in [
            (0, 16, WorkKind::RootRefinement),
            (4096, 0, WorkKind::AlgebraicPromotion),
            (4096, 1, WorkKind::AlgebraicPromotion),
        ] {
            let attempt = with_budget(
                WorkBudget {
                    refinements,
                    promotions,
                },
                denied,
            );
            assert_eq!(attempt.result.unwrap_err().kind(), kind);
        }
        let image = with_budget(
            WorkBudget {
                refinements: 4096,
                promotions: 0,
            },
            || {
                let raw = intersect_line_cubic_bezier(&lines[0], &curves[0], policy);
                assert_eq!(
                    raw.class,
                    LineCubicBezierIntersectionClass::ContactFailure(WorkDenied)
                );
                let [root] = raw.algebraic_support_roots.as_slice() else {
                    panic!("expected diagnostic evidence for the selected root")
                };
                assert_eq!(
                    root.point_image.x.status,
                    hypersolve::AlgebraicRootPolynomialImageStatus::BudgetExhausted
                );
            },
        );
        assert_eq!(
            image.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        let limited = with_budget(
            WorkBudget {
                refinements: 4096,
                promotions: 1,
            },
            || {
                let mixed =
                    arrange_line_segments_with_mixed_beziers(&lines, &[], &curves, &[], policy);
                assert_eq!(
                    mixed.unwrap_err(),
                    LineMixedBezierArrangementError::Cubic(ContactFailure(WorkDenied))
                );
            },
        );
        assert_eq!(
            limited.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        let budget = WorkBudget {
            refinements: 4096,
            promotions: 16,
        };
        let token = CancellationToken::new();
        token.cancel();
        let cancelled = with_cancellable_budget(budget, &token, denied);
        assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);

        let report = with_budget(budget, schedule).result.unwrap().unwrap();
        let [visit] = report.algebraic_breakpoints.as_slice() else {
            panic!("expected one crossing")
        };
        assert_eq!(
            visit.cubic_parameter.polynomial_coefficients,
            [r(-1), r(0), r(0), r(2)]
        );
        assert_eq!(
            visit.domain,
            LineCubicBezierAlgebraicBreakpointDomain::InsideLineAndCurve
        );
        let projected = visit.line_parameter.representation.as_ref().unwrap();
        assert!(projected.is_valid());
        assert_eq!(visit.line_parameter.image_coefficients, [r(0), r(0), r(1)]);
        assert_eq!(
            compare_reals(&projected.interval.lower, &rq(1, 2), policy).value(),
            Some(std::cmp::Ordering::Greater)
        );
        assert_eq!(
            compare_reals(&projected.interval.upper, &rq(3, 4), policy).value(),
            Some(std::cmp::Ordering::Less)
        );
    }
}

/// Nearby horizontal cuts meet the same increasing cubic in height order.
/// Spend only the work for both isolated visits, leaving their overlapping
/// brackets to trigger a separate comparison denial.
#[test]
fn cubic_contact_order_budget_and_retry() {
    use hyperpath::{
        BezierContactFailure::WorkDenied, LineCubicBezierArrangementError::ContactFailure,
    };
    use hypersolve::work_budget::{WorkBudget, WorkKind, with_budget};
    let curves = [CubicBezier::new(p(0, 0), p(0, 0), p(1, 0), p(3, 2))];
    let height = rq(100001, 100000);
    let lines = [
        strict_segment!(p(0, 1), p(3, 1)),
        strict_segment!(Point2::new(r(0), height.clone()), Point2::new(r(3), height)),
    ];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let budget = WorkBudget {
            refinements: 4096,
            promotions: 16,
        };
        let schedule = |slice: &[LinePathSegment]| {
            arrange_line_segments_with_cubic_beziers(slice, &curves, policy)
        };
        let refinements = lines
            .iter()
            .map(|line| {
                let single = with_budget(budget, || schedule(std::slice::from_ref(line)));
                assert_eq!(
                    single.result.unwrap().unwrap().algebraic_breakpoints.len(),
                    1
                );
                single.usage.refinements
            })
            .sum();
        let limited = with_budget(
            WorkBudget {
                refinements,
                ..budget
            },
            || {
                assert_eq!(schedule(&lines).unwrap_err(), ContactFailure(WorkDenied));
            },
        );
        assert_eq!(limited.result.unwrap_err().kind(), WorkKind::RootRefinement);
        let report = with_budget(budget, || schedule(&lines))
            .result
            .unwrap()
            .unwrap();
        assert_eq!(report.algebraic_breakpoints.len(), 2);
        let [order] = report.algebraic_breakpoint_orders.as_slice() else {
            panic!("expected one comparison")
        };
        assert_eq!((order.left, order.right), (0, 1));
        assert_eq!(
            order.cubic_order,
            Some(LineCubicBezierAlgebraicBreakpointOrderClass::Before)
        );
    }
}

/// Axial inverses are required evidence even when the overlap itinerary
/// remains unresolved. Each cubic boundary has one visit, each conic
/// boundary has two because 16t(1−t) turns back at its maximum.
#[test]
fn inverse_contact_budget_and_retry() {
    use hyperpath::{
        BezierContactFailure::WorkDenied, LineCubicBezierArrangementError,
        LineRationalQuadraticBezierArrangementError,
    };
    use hypersolve::work_budget::{WorkBudget, WorkKind, with_budget};
    let cubics = [CubicBezier::new(p(0, 0), p(1, 0), p(7, 0), p(8, 0))];
    let conics = [strict_new!(RationalQuadraticBezier; p(0,0),p(8,0),p(0,0),r(1)).unwrap()];
    let lines = [strict_segment!(p(1, 0), p(3, 0))];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let cubic = || arrange_line_segments_with_cubic_beziers(&lines, &cubics, policy);
        let conic =
            || arrange_line_segments_with_rational_quadratic_beziers(&lines, &conics, policy);
        let budget = WorkBudget {
            refinements: 0,
            promotions: 16,
        };
        let first = with_budget(budget, || {
            assert_eq!(
                cubic().unwrap_err(),
                LineCubicBezierArrangementError::ContactFailure(WorkDenied)
            )
        });
        let second = with_budget(budget, || {
            assert_eq!(
                conic().unwrap_err(),
                LineRationalQuadraticBezierArrangementError::ContactFailure(WorkDenied)
            )
        });
        for attempt in [first, second] {
            assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::RootRefinement);
        }
        let report = cubic().unwrap();
        assert_eq!(
            report.events[0].class,
            LineCubicBezierIntersectionClass::Unknown
        );
        assert_eq!(
            report
                .algebraic_overlap_breakpoints
                .iter()
                .filter(|b| b.domain
                    == LineCubicBezierAlgebraicOverlapBreakpointDomain::InsideLineAndCurve)
                .count(),
            2
        );
        let report = conic().unwrap();
        assert_eq!(
            report.events[0].class,
            LineRationalQuadraticBezierIntersectionClass::Unknown
        );
        assert_eq!(report.algebraic_breakpoints.len(), 4);
        assert_eq!(report.algebraic_breakpoint_orders.len(), 6);
    }
}

/// Each interior segment endpoint selects one in-domain inverse, even while direct
/// topology remains unresolved.
#[test]
fn line_cubic_bezier_intersection_retains_nonlinear_same_support_inverse_roots() {
    let curve = CubicBezier::new(p(0, 0), p(1, 0), p(7, 0), p(8, 0));
    let line = strict_segment!(p(2, 0), p(6, 0));

    let report = intersect_axis_aligned_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineCubicBezierIntersectionClass::Unknown);
    assert!(report.intersections.is_empty());
    let overlap = report.support_overlap.as_ref().unwrap();
    assert_eq!(
        overlap.monotonicity,
        LineCubicBezierSupportOverlapMonotonicity::Monotone
    );
    assert_eq!(overlap.inverse_boundary_roots.len(), 2);
    assert_eq!(
        overlap.inverse_boundary_roots[0].source,
        LineCubicBezierInverseBoundarySource::SegmentStart
    );
    assert_eq!(overlap.inverse_boundary_roots[0].value, r(2));
    assert_eq!(
        overlap.inverse_boundary_roots[0]
            .roots
            .iter()
            .filter(|root| root.parameter_domain == LineCubicAlgebraicRootDomain::InsideUnitInterval)
            .count(),
        1
    );
    assert_eq!(
        overlap.inverse_boundary_roots[1].source,
        LineCubicBezierInverseBoundarySource::SegmentEnd
    );
    assert_eq!(overlap.inverse_boundary_roots[1].value, r(6));
    assert_eq!(
        overlap.inverse_boundary_roots[1]
            .roots
            .iter()
            .filter(|root| root.parameter_domain == LineCubicAlgebraicRootDomain::InsideUnitInterval)
            .count(),
        1
    );
}

/// For the monotone cubic from zero to eight, retain six inverse candidates. Order the
/// two in-domain visits on both sources and bound their spans even though no native cut
/// is promoted.
#[test]
fn line_cubic_bezier_arrangement_retains_same_support_overlap_boundaries() {
    let curve = CubicBezier::new(p(0, 0), p(1, 0), p(7, 0), p(8, 0));
    let line = strict_segment!(p(2, 0), p(6, 0));

    let report =
        arrange_line_segments_with_cubic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineCubicBezierIntersectionClass::Unknown
    );
    assert_eq!(report.support_overlaps.len(), 1);
    assert_eq!(report.support_overlaps[0].line, 0);
    assert_eq!(report.support_overlaps[0].curve, 0);
    assert_eq!(
        report.support_overlaps[0].overlap.monotonicity,
        LineCubicBezierSupportOverlapMonotonicity::Monotone
    );
    assert_eq!(report.algebraic_overlap_breakpoints.len(), 6);
    assert!(
        report
            .algebraic_overlap_breakpoints
            .iter()
            .any(|breakpoint| {
                breakpoint.boundary_source == LineCubicBezierInverseBoundarySource::SegmentStart
                    && breakpoint.boundary_value == r(2)
                    && breakpoint.point == p(2, 0)
                    && breakpoint.line_parameter == r(0)
                    && breakpoint.domain
                        == LineCubicBezierAlgebraicOverlapBreakpointDomain::InsideLineAndCurve
            })
    );
    assert!(
        report
            .algebraic_overlap_breakpoints
            .iter()
            .any(|breakpoint| {
                breakpoint.boundary_source == LineCubicBezierInverseBoundarySource::SegmentEnd
                    && breakpoint.boundary_value == r(6)
                    && breakpoint.point == p(6, 0)
                    && breakpoint.line_parameter == r(1)
                    && breakpoint.domain
                        == LineCubicBezierAlgebraicOverlapBreakpointDomain::InsideLineAndCurve
            })
    );
    assert_eq!(report.algebraic_overlap_breakpoint_orders.len(), 1);
    assert_eq!(
        report.algebraic_overlap_breakpoint_orders[0].cubic_order,
        Some(LineCubicBezierAlgebraicOverlapBreakpointOrderClass::Before)
    );
    assert_eq!(
        report.algebraic_overlap_breakpoint_orders[0].line_order,
        Some(LineCubicBezierAlgebraicOverlapBreakpointOrderClass::Before)
    );
    assert_eq!(report.algebraic_overlap_breakpoint_sequences.len(), 2);
    let curve_sequence = report
        .algebraic_overlap_breakpoint_sequences
        .iter()
        .find(|sequence| {
            sequence.source == LineCubicBezierAlgebraicOverlapBreakpointSequenceSource::Curve(0)
        })
        .unwrap();
    assert_eq!(
        curve_sequence.class,
        LineCubicBezierAlgebraicOverlapBreakpointSequenceClass::Ordered
    );
    assert_eq!(curve_sequence.breakpoints.len(), 2);
    let line_sequence = report
        .algebraic_overlap_breakpoint_sequences
        .iter()
        .find(|sequence| {
            sequence.source == LineCubicBezierAlgebraicOverlapBreakpointSequenceSource::Line(0)
        })
        .unwrap();
    assert_eq!(
        line_sequence.class,
        LineCubicBezierAlgebraicOverlapBreakpointSequenceClass::Ordered
    );
    assert_eq!(line_sequence.breakpoints, curve_sequence.breakpoints);
    let curve_spans: Vec<_> = report
        .algebraic_overlap_source_spans
        .iter()
        .filter(|span| {
            span.source == LineCubicBezierAlgebraicOverlapBreakpointSequenceSource::Curve(0)
        })
        .collect();
    assert_eq!(curve_spans.len(), 3);
    assert_eq!(
        curve_spans[0].left,
        LineCubicBezierAlgebraicOverlapSourceSpanBoundary::SourceStart
    );
    assert_eq!(
        curve_spans[0].right,
        LineCubicBezierAlgebraicOverlapSourceSpanBoundary::Breakpoint(
            curve_sequence.breakpoints[0]
        )
    );
    assert_eq!(
        curve_spans[2].left,
        LineCubicBezierAlgebraicOverlapSourceSpanBoundary::Breakpoint(
            curve_sequence.breakpoints[1]
        )
    );
    assert_eq!(
        curve_spans[2].right,
        LineCubicBezierAlgebraicOverlapSourceSpanBoundary::SourceEnd
    );
    assert_eq!(report.algebraic_overlap_endpoint_envelopes.len(), 6);
    assert!(
        report
            .exact_algebraic_overlap_breakpoint_promotions
            .is_empty()
    );
    assert!(
        report
            .algebraic_overlap_endpoint_envelopes
            .iter()
            .enumerate()
            .all(|(index, envelope)| envelope.span == index)
    );
    assert!(
        report
            .algebraic_overlap_endpoint_envelopes
            .iter()
            .all(|envelope| {
                compare_reals(
                    &envelope.x_lower,
                    &envelope.x_upper,
                    PredicatePolicy::STRICT,
                )
                .value()
                .is_some()
                    && compare_reals(
                        &envelope.y_lower,
                        &envelope.y_upper,
                        PredicatePolicy::STRICT,
                    )
                    .value()
                    .is_some()
            })
    );
    assert!(
        report
            .algebraic_overlap_endpoint_envelopes
            .iter()
            .any(|envelope| envelope.x_lower == r(0)
                && envelope.x_upper == r(2)
                && envelope.y_lower == r(0)
                && envelope.y_upper == r(0))
    );
    assert!(
        report
            .algebraic_overlap_endpoint_envelopes
            .iter()
            .any(|envelope| envelope.x_lower == r(6)
                && envelope.x_upper == r(8)
                && envelope.y_lower == r(0)
                && envelope.y_upper == r(0))
    );
    assert_eq!(report.line_breakpoints[0].len(), 2);
    assert_eq!(report.cubic_breakpoints[0].len(), 2);
}

/// Degree elevation of the diagonal preserves affine parameters. Split at 1/4 and 3/4
/// without additional algebraic overlap records.
#[test]
fn line_cubic_bezier_arrangement_splits_general_degree_elevated_overlap() {
    let curve = CubicBezier::new(p(0, 0), pq(8, 3, 8, 3), pq(16, 3, 16, 3), p(8, 8));
    let line = strict_segment!(p(2, 2), p(6, 6));

    let report =
        arrange_line_segments_with_cubic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineCubicBezierIntersectionClass::Overlap
    );
    assert_eq!(report.line_breakpoints[0].len(), 2);
    assert_eq!(report.cubic_breakpoints[0].len(), 4);
    assert_eq!(report.cubic_breakpoints[0][1].parameter, rq(1, 4));
    assert_eq!(report.cubic_breakpoints[0][2].parameter, rq(3, 4));
    assert_eq!(report.line_fragments.len(), 1);
    assert_eq!(report.cubic_fragments.len(), 3);
    assert_eq!(report.support_overlaps.len(), 0);
    assert_eq!(report.algebraic_overlap_breakpoints.len(), 0);
}

/// Replay the two visits at 9/2 and the intervening maximum of 6, preserving the returning
/// fragment with equal endpoints.
#[test]
fn line_cubic_bezier_arrangement_promotes_exact_overlap_roots() {
    let curve = CubicBezier::new(p(0, 0), p(8, 0), p(8, 0), p(0, 0));
    let line = strict_segment!(p(0, 0), pq(9, 2, 0, 1));

    let report =
        arrange_line_segments_with_cubic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(report.support_overlaps.len(), 1);
    assert!(
        report
            .algebraic_overlap_breakpoints
            .iter()
            .any(|breakpoint| breakpoint.domain
                == LineCubicBezierAlgebraicOverlapBreakpointDomain::InsideLineAndCurve
                && breakpoint.cubic_parameter.interval.exact_root == Some(rq(1, 4)))
    );
    assert!(
        report
            .algebraic_overlap_breakpoints
            .iter()
            .any(|breakpoint| breakpoint.domain
                == LineCubicBezierAlgebraicOverlapBreakpointDomain::InsideLineAndCurve
                && breakpoint.cubic_parameter.interval.exact_root == Some(rq(3, 4)))
    );
    assert!(
        report
            .exact_algebraic_overlap_breakpoint_promotions
            .iter()
            .any(|promotion| promotion.parameter == rq(1, 4) && promotion.point == pq(9, 2, 0, 1))
    );
    assert!(
        report
            .exact_algebraic_overlap_breakpoint_promotions
            .iter()
            .any(|promotion| promotion.parameter == rq(3, 4) && promotion.point == pq(9, 2, 0, 1))
    );
    assert_eq!(report.cubic_breakpoints[0].len(), 4);
    assert_eq!(report.cubic_fragments.len(), 3);
    assert_eq!(report.cubic_breakpoints[0][1].parameter, rq(1, 4));
    assert_eq!(report.cubic_breakpoints[0][2].parameter, rq(3, 4));
    assert!(
        report
            .algebraic_overlap_endpoint_envelopes
            .iter()
            .any(|envelope| {
                let span = &report.algebraic_overlap_source_spans[envelope.span];
                span.source == LineCubicBezierAlgebraicOverlapBreakpointSequenceSource::Curve(0)
                    && span.parameter_lower == rq(1, 4)
                    && span.parameter_upper == rq(3, 4)
                    && envelope.x_lower == rq(9, 2)
                    && envelope.x_upper == r(6)
                    && envelope.y_lower == r(0)
                    && envelope.y_upper == r(0)
            })
    );
    assert_eq!(report.cubic_fragments[0].curve.end(), &pq(9, 2, 0, 1));
    assert_eq!(report.cubic_fragments[1].curve.start(), &pq(9, 2, 0, 1));
    assert_eq!(report.cubic_fragments[1].curve.end(), &pq(9, 2, 0, 1));
    assert_eq!(report.cubic_fragments[2].curve.start(), &pq(9, 2, 0, 1));
}

/// For y=12t(1−t), crossing 9/4 splits both charts twice and retains six edges.
#[test]
fn line_cubic_bezier_arrangement_splits_certified_quadratic_events() {
    let curve = CubicBezier::new(p(0, 0), pq(8, 3, 4, 1), pq(16, 3, 4, 1), p(8, 0));
    let line = strict_segment!(pq(0, 1, 9, 4), pq(8, 1, 9, 4));

    let report =
        arrange_line_segments_with_cubic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineCubicBezierIntersectionClass::TwoPoints
    );
    assert_eq!(report.line_breakpoints[0].len(), 4);
    assert_eq!(report.cubic_breakpoints[0].len(), 4);
    assert_eq!(report.line_fragments.len(), 3);
    assert_eq!(report.cubic_fragments.len(), 3);
    assert_eq!(report.cubic_breakpoints[0][1].parameter, rq(1, 4));
    assert_eq!(report.cubic_breakpoints[0][2].parameter, rq(3, 4));
    assert_eq!(report.cubic_fragments[0].curve.end(), &pq(2, 1, 9, 4));
    assert_eq!(report.cubic_fragments[1].curve.start(), &pq(2, 1, 9, 4));
    assert_eq!(report.cubic_fragments[1].curve.end(), &pq(6, 1, 9, 4));
    assert_eq!(report.cell_graph.vertices.len(), 6);
    assert_eq!(report.cell_graph.edges.len(), 6);
    assert_eq!(report.cell_graph.half_edges.len(), 12);
}

/// Verify the oblique secant's two exact parameter and point witnesses on the restricted
/// cubic.
#[test]
fn line_cubic_bezier_arrangement_splits_general_diagonal_quadratic_events() {
    let curve = CubicBezier::new(p(0, 0), pq(8, 3, 4, 1), pq(16, 3, 4, 1), p(8, 0));
    let line = strict_segment!(p(0, 1), p(8, 5));

    let report =
        arrange_line_segments_with_cubic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineCubicBezierIntersectionClass::TwoPoints
    );
    assert_eq!(report.line_breakpoints[0].len(), 4);
    assert_eq!(report.cubic_breakpoints[0].len(), 4);
    assert_eq!(report.cubic_breakpoints[0][1].parameter, rq(1, 6));
    assert_eq!(report.cubic_breakpoints[0][1].point, pq(4, 3, 5, 3));
    assert_eq!(report.cubic_breakpoints[0][2].parameter, rq(1, 2));
    assert_eq!(report.cubic_breakpoints[0][2].point, p(4, 3));
    assert_eq!(report.line_fragments.len(), 3);
    assert_eq!(report.cubic_fragments.len(), 3);
    assert_eq!(
        report.cell_graph.half_edges.len(),
        report.cell_graph.edges.len() * 2
    );
}

/// Replay the two opposite arch walks with signed double areas ±192/5.
#[test]
fn line_cubic_bezier_cell_graph_schedules_cubic_arch_face() {
    let curve = CubicBezier::new(p(0, 0), p(0, 4), p(8, 4), p(8, 0));
    let chord = strict_segment!(p(0, 0), p(8, 0));

    let report =
        arrange_line_segments_with_cubic_beziers(&[chord], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineCubicBezierIntersectionClass::TwoPoints
    );
    assert_eq!(report.line_fragments.len(), 1);
    assert_eq!(report.cubic_fragments.len(), 1);
    assert_eq!(report.cell_graph.vertices.len(), 2);
    assert_eq!(report.cell_graph.edges.len(), 2);
    assert_eq!(report.cell_graph.half_edges.len(), 4);
    assert_eq!(report.cell_graph.faces.len(), 2);
    assert!(report.cell_graph.faces.iter().any(|face| {
        face.class == CurveArrangementCellFaceClass::Bounded && face.signed_area_twice == rq(192, 5)
    }));
    assert!(report.cell_graph.faces.iter().any(|face| {
        face.class == CurveArrangementCellFaceClass::Exterior
            && face.signed_area_twice == -rq(192, 5)
    }));
}

/// For y=t³ at height 1/8, verify the selected root, both parameter charts and all four
/// resulting native fragments.
#[test]
fn line_cubic_bezier_arrangement_promotes_exact_true_cubic_roots() {
    let curve = CubicBezier::new(p(0, 0), pq(1, 3, 0, 1), pq(2, 3, 0, 1), p(1, 1));
    let line = strict_segment!(pq(0, 1, 1, 8), pq(1, 1, 1, 8));

    let report =
        arrange_line_segments_with_cubic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineCubicBezierIntersectionClass::Unknown
    );
    assert_eq!(report.algebraic_breakpoints.len(), 1);
    assert_eq!(
        report.algebraic_breakpoints[0].domain,
        LineCubicBezierAlgebraicBreakpointDomain::InsideLineAndCurve
    );
    assert_eq!(
        &report.algebraic_breakpoints[0].line_parameter.status,
        &AlgebraicRootPolynomialImageStatus::Transformed
    );
    let line_parameter = report.algebraic_breakpoints[0]
        .line_parameter
        .representation
        .as_ref()
        .unwrap();
    assert_interval_contains(
        rq(1, 2),
        &line_parameter.interval.lower,
        &line_parameter.interval.upper,
    );
    assert!(report.algebraic_breakpoint_orders.is_empty());
    assert_eq!(report.algebraic_breakpoint_sequences.len(), 2);
    assert!(
        report
            .algebraic_breakpoint_sequences
            .iter()
            .all(|sequence| sequence.class
                == LineCubicBezierAlgebraicBreakpointSequenceClass::Ordered
                && sequence.breakpoints == vec![0]
                && sequence.blockers.is_empty())
    );
    assert_eq!(report.algebraic_source_spans.len(), 4);
    assert!(
        report
            .algebraic_source_spans
            .iter()
            .all(|span| span.parameter_lower == r(0) || span.parameter_upper == r(1))
    );
    assert_eq!(report.algebraic_endpoint_envelopes.len(), 4);
    assert_eq!(report.algebraic_endpoint_envelopes[0].span, 0);
    assert_eq!(report.algebraic_endpoint_envelopes[3].span, 3);
    assert_eq!(report.exact_algebraic_breakpoint_promotions.len(), 1);
    assert_eq!(
        report.exact_algebraic_breakpoint_promotions[0].algebraic_breakpoint,
        0
    );
    assert_eq!(
        report.exact_algebraic_breakpoint_promotions[0].cubic_parameter,
        rq(1, 2)
    );
    assert_eq!(
        report.exact_algebraic_breakpoint_promotions[0].line_parameter,
        rq(1, 2)
    );
    assert_eq!(
        report.exact_algebraic_breakpoint_promotions[0].point,
        pq(1, 2, 1, 8)
    );
    assert_eq!(report.line_breakpoints[0].len(), 3);
    assert_eq!(report.cubic_breakpoints[0].len(), 3);
    assert_eq!(report.line_fragments.len(), 2);
    assert_eq!(report.cubic_fragments.len(), 2);
    assert_eq!(report.cubic_breakpoints[0][1].parameter, rq(1, 2));
    assert_eq!(report.cubic_fragments[0].curve.end(), &pq(1, 2, 1, 8));
    assert_eq!(report.cubic_fragments[1].curve.start(), &pq(1, 2, 1, 8));
}

/// The cubic crosses at 1/5, 1/2 and 4/5. Check all pair orders on both sources, the
/// opposite interior extrema, and all three promotions despite an unresolved direct
/// class.
#[test]
fn line_cubic_bezier_arrangement_orders_multiple_algebraic_breakpoints() {
    let curve = CubicBezier::new(
        Point2::new(r(0), rq(-2, 25)),
        Point2::new(rq(1, 3), rq(7, 50)),
        Point2::new(rq(2, 3), rq(-7, 50)),
        Point2::new(r(1), rq(2, 25)),
    );
    let line = strict_segment!(p(0, 0), p(1, 0));

    let report =
        arrange_line_segments_with_cubic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineCubicBezierIntersectionClass::Unknown
    );
    assert_eq!(report.algebraic_breakpoints.len(), 3);
    assert!(
        report
            .algebraic_breakpoints
            .iter()
            .all(|breakpoint| breakpoint.domain
                == LineCubicBezierAlgebraicBreakpointDomain::InsideLineAndCurve)
    );
    assert_eq!(report.algebraic_breakpoint_orders.len(), 3);
    for order in &report.algebraic_breakpoint_orders {
        assert_eq!(
            order.cubic_order,
            Some(LineCubicBezierAlgebraicBreakpointOrderClass::Before)
        );
        assert_eq!(
            order.line_order,
            Some(LineCubicBezierAlgebraicBreakpointOrderClass::Before)
        );
    }
    assert_eq!(report.algebraic_breakpoint_sequences.len(), 2);
    let curve_sequence = report
        .algebraic_breakpoint_sequences
        .iter()
        .find(|sequence| {
            sequence.source == LineCubicBezierAlgebraicBreakpointSequenceSource::Curve(0)
        })
        .unwrap();
    assert_eq!(
        curve_sequence.class,
        LineCubicBezierAlgebraicBreakpointSequenceClass::Ordered
    );
    assert_eq!(curve_sequence.breakpoints, vec![0, 1, 2]);
    assert!(curve_sequence.blockers.is_empty());
    let line_sequence = report
        .algebraic_breakpoint_sequences
        .iter()
        .find(|sequence| {
            sequence.source == LineCubicBezierAlgebraicBreakpointSequenceSource::Line(0)
        })
        .unwrap();
    assert_eq!(
        line_sequence.class,
        LineCubicBezierAlgebraicBreakpointSequenceClass::Ordered
    );
    assert_eq!(line_sequence.breakpoints, vec![0, 1, 2]);
    assert!(line_sequence.blockers.is_empty());
    assert_eq!(report.algebraic_source_spans.len(), 8);
    let curve_spans: Vec<_> = report
        .algebraic_source_spans
        .iter()
        .filter(|span| span.source == LineCubicBezierAlgebraicBreakpointSequenceSource::Curve(0))
        .collect();
    assert_eq!(curve_spans.len(), 4);
    assert_eq!(
        curve_spans[0].left,
        LineCubicBezierAlgebraicSourceSpanBoundary::SourceStart
    );
    assert_eq!(
        curve_spans[0].right,
        LineCubicBezierAlgebraicSourceSpanBoundary::Breakpoint(0)
    );
    assert_eq!(
        curve_spans[3].left,
        LineCubicBezierAlgebraicSourceSpanBoundary::Breakpoint(2)
    );
    assert_eq!(
        curve_spans[3].right,
        LineCubicBezierAlgebraicSourceSpanBoundary::SourceEnd
    );
    for span in curve_spans.windows(2) {
        assert!(
            compare_reals(
                &span[0].parameter_upper,
                &span[1].parameter_lower,
                PredicatePolicy::STRICT
            )
            .value()
            .is_some()
        );
    }
    assert_eq!(report.algebraic_endpoint_envelopes.len(), 8);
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
        .is_some()
            && compare_reals(
                &envelope.y_lower,
                &envelope.y_upper,
                PredicatePolicy::STRICT,
            )
            .value()
            .is_some()
    }));
    let positive_arch_span = report
        .algebraic_source_spans
        .iter()
        .position(|span| {
            span.source == LineCubicBezierAlgebraicBreakpointSequenceSource::Curve(0)
                && span.left == LineCubicBezierAlgebraicSourceSpanBoundary::Breakpoint(0)
                && span.right == LineCubicBezierAlgebraicSourceSpanBoundary::Breakpoint(1)
        })
        .unwrap();
    let positive_arch_envelope = report
        .algebraic_endpoint_envelopes
        .iter()
        .find(|envelope| envelope.span == positive_arch_span)
        .unwrap();
    assert_eq!(
        compare_reals(
            &positive_arch_envelope.y_upper,
            &rq(1, 200),
            PredicatePolicy::STRICT
        )
        .value(),
        Some(std::cmp::Ordering::Greater)
    );
    let negative_arch_span = report
        .algebraic_source_spans
        .iter()
        .position(|span| {
            span.source == LineCubicBezierAlgebraicBreakpointSequenceSource::Curve(0)
                && span.left == LineCubicBezierAlgebraicSourceSpanBoundary::Breakpoint(1)
                && span.right == LineCubicBezierAlgebraicSourceSpanBoundary::Breakpoint(2)
        })
        .unwrap();
    let negative_arch_envelope = report
        .algebraic_endpoint_envelopes
        .iter()
        .find(|envelope| envelope.span == negative_arch_span)
        .unwrap();
    assert_eq!(
        compare_reals(
            &negative_arch_envelope.y_lower,
            &rq(-1, 200),
            PredicatePolicy::STRICT
        )
        .value(),
        Some(std::cmp::Ordering::Less)
    );
    assert_eq!(report.exact_algebraic_breakpoint_promotions.len(), 3);
    assert!(
        report
            .exact_algebraic_breakpoint_promotions
            .iter()
            .any(|promotion| promotion.cubic_parameter == rq(1, 5))
    );
    assert!(
        report
            .exact_algebraic_breakpoint_promotions
            .iter()
            .any(|promotion| promotion.cubic_parameter == rq(1, 2))
    );
    assert!(
        report
            .exact_algebraic_breakpoint_promotions
            .iter()
            .any(|promotion| promotion.cubic_parameter == rq(4, 5))
    );
    assert_eq!(report.line_breakpoints[0].len(), 5);
    assert_eq!(report.cubic_breakpoints[0].len(), 5);
    assert_eq!(report.line_fragments.len(), 4);
    assert_eq!(report.cubic_fragments.len(), 4);
}

/// Two identical lines tie on the cubic but retain independent line spans and boxes.
#[test]
fn line_cubic_bezier_arrangement_blocks_duplicate_algebraic_curve_sequence() {
    let curve = CubicBezier::new(p(0, 0), pq(1, 3, 0, 1), pq(2, 3, 0, 1), p(1, 1));
    let line0 = strict_segment!(pq(0, 1, 1, 8), pq(1, 1, 1, 8));
    let line1 = strict_segment!(pq(0, 1, 1, 8), pq(1, 1, 1, 8));

    let report = arrange_line_segments_with_cubic_beziers(
        &[line0, line1],
        &[curve],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.algebraic_breakpoints.len(), 2);
    assert_eq!(report.algebraic_breakpoint_orders.len(), 1);
    assert_eq!(
        report.algebraic_breakpoint_orders[0].cubic_order,
        Some(LineCubicBezierAlgebraicBreakpointOrderClass::Equal)
    );
    assert_eq!(report.algebraic_breakpoint_orders[0].line_order, None);
    let curve_sequence = report
        .algebraic_breakpoint_sequences
        .iter()
        .find(|sequence| {
            sequence.source == LineCubicBezierAlgebraicBreakpointSequenceSource::Curve(0)
        })
        .unwrap();
    assert_eq!(
        curve_sequence.class,
        LineCubicBezierAlgebraicBreakpointSequenceClass::Ambiguous
    );
    assert_eq!(curve_sequence.breakpoints, vec![0, 1]);
    assert_eq!(
        curve_sequence.blockers,
        vec![LineCubicBezierAlgebraicBreakpointSequenceBlocker::EqualOrder { left: 0, right: 1 }]
    );
    let line_spans: Vec<_> = report
        .algebraic_source_spans
        .iter()
        .filter(|span| span.source == LineCubicBezierAlgebraicBreakpointSequenceSource::Line(0))
        .collect();
    assert_eq!(line_spans.len(), 2);
    assert!(
        report
            .algebraic_source_spans
            .iter()
            .all(|span| span.source != LineCubicBezierAlgebraicBreakpointSequenceSource::Curve(0))
    );
    assert_eq!(report.algebraic_endpoint_envelopes.len(), 4);
    assert!(report.algebraic_endpoint_envelopes.iter().all(|envelope| {
        compare_reals(
            &envelope.x_lower,
            &envelope.x_upper,
            PredicatePolicy::STRICT,
        )
        .value()
        .is_some()
    }));
    assert!(report.algebraic_endpoint_envelopes.iter().all(|envelope| {
        report
            .algebraic_source_spans
            .get(envelope.span)
            .is_some_and(|span| {
                matches!(
                    span.source,
                    LineCubicBezierAlgebraicBreakpointSequenceSource::Line(_)
                )
            })
    }));
}

/// The root at one half precedes the segment beginning at three quarters.
#[test]
fn line_cubic_bezier_arrangement_rejects_algebraic_breakpoint_outside_line_span() {
    let curve = CubicBezier::new(p(0, 0), pq(1, 3, 0, 1), pq(2, 3, 0, 1), p(1, 1));
    let line = strict_segment!(pq(3, 4, 1, 8), pq(1, 1, 1, 8));

    let report =
        arrange_line_segments_with_cubic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineCubicBezierIntersectionClass::Unknown
    );
    assert_eq!(
        report.events[0].intersection.algebraic_support_roots[0]
            .point_image
            .segment_domain,
        LineCubicAlgebraicPointDomain::OutsideSegmentBounds
    );
    assert!(report.algebraic_breakpoints.is_empty());
    assert!(report.algebraic_breakpoint_sequences.is_empty());
    assert!(report.algebraic_source_spans.is_empty());
    assert!(report.algebraic_endpoint_envelopes.is_empty());
    assert_eq!(report.line_breakpoints[0].len(), 2);
    assert_eq!(report.cubic_breakpoints[0].len(), 2);
}

/// Check both coordinate images of the selected contact at (1/2, 1/8).
#[test]
fn line_cubic_bezier_intersection_retains_true_cubic_algebraic_support_roots() {
    let curve = CubicBezier::new(p(0, 0), pq(1, 3, 0, 1), pq(2, 3, 0, 1), p(1, 1));
    let line = strict_segment!(pq(0, 1, 1, 8), pq(1, 1, 1, 8));

    let report = intersect_axis_aligned_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineCubicBezierIntersectionClass::Unknown);
    assert!(report.intersections.is_empty());
    assert_eq!(report.algebraic_support_roots.len(), 1);
    assert_eq!(
        report.algebraic_support_roots[0].parameter_domain,
        LineCubicAlgebraicRootDomain::InsideUnitInterval
    );
    assert_eq!(
        report.algebraic_support_roots[0]
            .parameter
            .interval
            .distinct_root_count,
        1
    );
    let point_image = &report.algebraic_support_roots[0].point_image;
    assert_eq!(
        &point_image.x.status,
        &AlgebraicRootPolynomialImageStatus::Transformed
    );
    assert_eq!(
        &point_image.y.status,
        &AlgebraicRootPolynomialImageStatus::Transformed
    );
    assert_eq!(
        point_image.segment_domain,
        LineCubicAlgebraicPointDomain::InsideSegmentBounds
    );
    let x_image = &point_image.x.representation.as_ref().unwrap().interval;
    let y_image = &point_image.y.representation.as_ref().unwrap().interval;
    assert_interval_contains(rq(1, 2), &x_image.lower, &x_image.upper);
    assert_interval_contains(rq(1, 8), &y_image.lower, &y_image.upper);
}

/// The support root t=2 lies outside both the cubic and the retained horizontal line.
#[test]
fn line_cubic_bezier_intersection_marks_outside_algebraic_support_roots() {
    let curve = CubicBezier::new(p(0, 0), pq(1, 3, 0, 1), pq(2, 3, 0, 1), p(1, 1));
    let line = strict_segment!(p(0, 8), p(1, 8));

    let report = intersect_axis_aligned_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineCubicBezierIntersectionClass::Unknown);
    assert!(report.intersections.is_empty());
    assert_eq!(report.algebraic_support_roots.len(), 1);
    assert_eq!(
        report.algebraic_support_roots[0].parameter_domain,
        LineCubicAlgebraicRootDomain::OutsideUnitInterval
    );
    assert_eq!(
        report.algebraic_support_roots[0].point_image.segment_domain,
        LineCubicAlgebraicPointDomain::OutsideSegmentBounds
    );
}

/// Preserve the image of the irrational cube root of one half as predicate evidence.
#[test]
fn line_cubic_bezier_intersection_keeps_algebraic_point_image_without_topology_promotion() {
    let curve = CubicBezier::new(p(0, 0), pq(1, 3, 0, 1), pq(2, 3, 0, 1), p(1, 1));
    let line = strict_segment!(pq(0, 1, 1, 2), pq(1, 1, 1, 2));

    let report = intersect_axis_aligned_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineCubicBezierIntersectionClass::Unknown);
    assert!(report.intersections.is_empty());
    assert_eq!(report.algebraic_support_roots.len(), 1);
    let root = &report.algebraic_support_roots[0];
    assert_eq!(
        root.parameter_domain,
        LineCubicAlgebraicRootDomain::InsideUnitInterval
    );
    assert_eq!(
        &root.point_image.x.status,
        &AlgebraicRootPolynomialImageStatus::Transformed
    );
    assert_eq!(
        &root.point_image.y.status,
        &AlgebraicRootPolynomialImageStatus::Transformed
    );
    assert_eq!(
        root.point_image.segment_domain,
        LineCubicAlgebraicPointDomain::InsideSegmentBounds
    );
    assert!(root.point_image.x.representation.as_ref().is_some());
    let y_image = &root.point_image.y.representation.as_ref().unwrap().interval;
    assert_interval_contains(rq(1, 2), &y_image.lower, &y_image.upper);
}

/// The diagonal support has three real roots and requires the general line predicate.
#[test]
fn line_cubic_bezier_intersection_retains_general_true_cubic_algebraic_support_roots() {
    let curve = CubicBezier::new(p(0, 0), pq(1, 3, 0, 1), pq(2, 3, 0, 1), p(1, 1));
    let line = strict_segment!(pq(0, 1, -3, 8), pq(1, 1, 5, 8));

    let axis_report =
        intersect_axis_aligned_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);
    let report = intersect_line_cubic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(axis_report.class, LineCubicBezierIntersectionClass::Unknown);
    assert!(axis_report.algebraic_support_roots.is_empty());
    assert_eq!(report.class, LineCubicBezierIntersectionClass::Unknown);
    assert!(report.intersections.is_empty());
    assert_eq!(report.algebraic_support_roots.len(), 3);
    assert!(report.algebraic_support_roots.iter().any(|root| {
        root.parameter_domain == LineCubicAlgebraicRootDomain::InsideUnitInterval
            && root.point_image.segment_domain == LineCubicAlgebraicPointDomain::InsideSegmentBounds
            && root.point_image.x.status == AlgebraicRootPolynomialImageStatus::Transformed
            && root.point_image.y.status == AlgebraicRootPolynomialImageStatus::Transformed
    }));
    assert!(report.algebraic_support_roots.iter().any(|root| {
        root.parameter_domain == LineCubicAlgebraicRootDomain::OutsideUnitInterval
            && root.point_image.segment_domain
                == LineCubicAlgebraicPointDomain::OutsideSegmentBounds
    }));
}

/// Two diagonal contacts lie in the source domains. Only one supplies a native split.
#[test]
fn line_cubic_bezier_arrangement_retains_general_algebraic_breakpoints() {
    let curve = CubicBezier::new(p(0, 0), pq(1, 3, 0, 1), pq(2, 3, 0, 1), p(1, 1));
    let line = strict_segment!(pq(0, 1, -3, 8), pq(1, 1, 5, 8));

    let report =
        arrange_line_segments_with_cubic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineCubicBezierIntersectionClass::Unknown
    );
    assert_eq!(report.algebraic_breakpoints.len(), 2);
    assert!(report.algebraic_breakpoints.iter().all(|breakpoint| {
        breakpoint.domain == LineCubicBezierAlgebraicBreakpointDomain::InsideLineAndCurve
            && breakpoint.line_parameter.status == AlgebraicRootPolynomialImageStatus::Transformed
            && breakpoint.point_image.segment_domain
                == LineCubicAlgebraicPointDomain::InsideSegmentBounds
    }));
    assert_eq!(report.algebraic_breakpoint_sequences.len(), 2);
    assert!(report.algebraic_source_spans.len() >= 2);
    assert!(report.algebraic_endpoint_envelopes.len() >= 2);
    assert_eq!(report.exact_algebraic_breakpoint_promotions.len(), 1);
    assert_eq!(report.line_breakpoints[0].len(), 3);
    assert_eq!(report.cubic_breakpoints[0].len(), 3);
}

/// The axial segment cuts an affine cubic at one quarter and three quarters.
#[test]
fn line_cubic_bezier_arrangement_splits_degree_elevated_overlap() {
    let curve = CubicBezier::new(p(0, 0), pq(8, 3, 0, 1), pq(16, 3, 0, 1), p(8, 0));
    let line = strict_segment!(p(2, 0), p(6, 0));

    let report =
        arrange_line_segments_with_cubic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineCubicBezierIntersectionClass::Overlap
    );
    assert_eq!(report.line_fragments.len(), 1);
    assert_eq!(report.cubic_fragments.len(), 3);
    assert_eq!(report.cubic_breakpoints[0][1].parameter, rq(1, 4));
    assert_eq!(report.cubic_breakpoints[0][2].parameter, rq(3, 4));
}

/// A point segment cannot order cubic events. The arrangement error must identify the
/// line index.
#[test]
fn line_cubic_bezier_arrangement_rejects_degenerate_line_order() {
    let curve = CubicBezier::new(p(0, 0), p(2, 4), p(6, 4), p(8, 0));
    let line = strict_segment!(p(2, 3), p(2, 3));

    let err = arrange_line_segments_with_cubic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
        .unwrap_err();

    assert_eq!(
        err,
        hyperpath::LineCubicBezierArrangementError::DegenerateLine { line: 0 }
    );
}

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

    let legacy_report = intersect_axis_aligned_line_rational_quadratic_bezier(
        &line,
        &conic,
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        legacy_report.class,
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

/// Include the northern cardinal point only, leaving room for a separate quadratic below
/// the chord.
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

/// Order all four conic visits, retain both duplicate line-parameter blockers and verify
/// the peak and promoted quarter points.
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
        .is_some()
            && compare_reals(
                &envelope.y_lower,
                &envelope.y_upper,
                PredicatePolicy::STRICT,
            )
            .value()
            .is_some()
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

/// Use axial vectors to check cross product, dot product and squared norm before
/// classifying scale, reversal, a right angle and a zero vector.
#[test]
fn tangent_alignment_classifies_exact_vector_relations() {
    let east = p(4, 0);
    let east_scaled = p(8, 0);
    let west = p(-2, 0);
    let north = p(0, 3);
    let zero = p(0, 0);

    assert_eq!(tangent_cross(&east, &north), r(12));
    assert_eq!(tangent_dot(&east, &west), r(-8));
    assert_eq!(tangent_norm_squared(&north), r(9));
    assert_eq!(
        classify_tangent_alignment(&east, &east_scaled, PredicatePolicy::STRICT),
        TangentAlignment::SameDirection
    );
    assert_eq!(
        classify_tangent_alignment(&east, &west, PredicatePolicy::STRICT),
        TangentAlignment::OppositeDirection
    );
    assert_eq!(
        classify_tangent_alignment(&east, &north, PredicatePolicy::STRICT),
        TangentAlignment::NotParallel
    );
    assert_eq!(
        classify_tangent_alignment(&east, &zero, PredicatePolicy::STRICT),
        TangentAlignment::Degenerate
    );
}

/// At both ends of the arc the cubic derivative is three times the counterclockwise
/// tangent. Alignment must ignore this positive scale.
#[test]
fn tangent_alignment_accepts_arc_and_bezier_hodographs() {
    let arc = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Ccw)
        .unwrap();
    let bezier = CubicBezier::new(p(3, 4), p(-1, 7), p(1, 7), p(-3, 4));

    assert_eq!(
        classify_tangent_alignment(
            &arc.start_tangent(),
            &bezier.derivative(BezierParameter::new(0, 1).unwrap()),
            PredicatePolicy::STRICT,
        ),
        TangentAlignment::SameDirection
    );
    assert_eq!(
        classify_tangent_alignment(
            &arc.end_tangent(),
            &bezier.derivative(BezierParameter::new(1, 1).unwrap()),
            PredicatePolicy::STRICT,
        ),
        TangentAlignment::SameDirection
    );
}

/// At (−3, 4) the outgoing cubic follows the incoming arc. Require both endpoint and
/// orientation evidence in the G1 report.
#[test]
fn tangent_join_classifies_endpoint_and_g1_continuity() {
    let arc = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Ccw)
        .unwrap();
    let bezier = CubicBezier::new(p(-3, 4), p(-7, 1), p(-9, 1), p(-13, 4));

    assert_eq!(
        classify_tangent_join(
            arc.end(),
            &arc.end_tangent(),
            bezier.start(),
            &bezier.derivative(BezierParameter::new(0, 1).unwrap()),
            PredicatePolicy::STRICT,
        ),
        TangentJoinReport {
            class: TangentJoinClass::G1Continuous,
            endpoints_equal: Some(true),
            alignment: Some(TangentAlignment::SameDirection),
        }
    );
}

/// The segment displacement (−4, 3) matches the arc's counterclockwise tangent at (3,
/// 4), giving a continuous join.
#[test]
fn tangent_join_accepts_line_to_arc_continuity() {
    let line = strict_segment!(p(7, 1), p(3, 4));
    let arc = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Ccw)
        .unwrap();

    assert_eq!(
        classify_tangent_join(
            line.end(),
            &line.end_tangent(),
            arc.start(),
            &arc.start_tangent(),
            PredicatePolicy::STRICT,
        ),
        TangentJoinReport {
            class: TangentJoinClass::G1Continuous,
            endpoints_equal: Some(true),
            alignment: Some(TangentAlignment::SameDirection),
        }
    );
}

/// Distinguish separated endpoints, perpendicular directions at a common point and a
/// vanishing incoming tangent.
#[test]
fn tangent_join_reports_mismatch_corner_and_degenerate_cases() {
    assert_eq!(
        classify_tangent_join(
            &p(0, 0),
            &p(1, 0),
            &p(1, 0),
            &p(1, 0),
            PredicatePolicy::STRICT,
        )
        .class,
        TangentJoinClass::EndpointMismatch
    );
    assert_eq!(
        classify_tangent_join(
            &p(0, 0),
            &p(1, 0),
            &p(0, 0),
            &p(0, 1),
            PredicatePolicy::STRICT,
        )
        .class,
        TangentJoinClass::Corner
    );
    assert_eq!(
        classify_tangent_join(
            &p(0, 0),
            &p(0, 0),
            &p(0, 0),
            &p(1, 0),
            PredicatePolicy::STRICT,
        )
        .class,
        TangentJoinClass::DegenerateTangent
    );
}

/// Replay the cross-product constraint for a multiple of (3, 4) and a vertical target
/// giving residual 15.
#[test]
fn tangent_alignment_problem_certifies_exact_cross_residual() {
    let satisfied = tangent_alignment_problem(p(3, 4), p(6, 8));
    let violated = tangent_alignment_problem(p(3, 4), p(0, 5));

    assert!(
        certify_tangent_alignment_candidate(&satisfied).all_satisfied(),
        "parallel tangent residual should certify"
    );
    assert!(
        certify_tangent_alignment_candidate(&violated).has_certified_violation(),
        "nonparallel tangent residual should violate"
    );
}

/// Both targets have zero cross product. The strict dot constraint accepts only the
/// positive multiple.
#[test]
fn oriented_tangent_alignment_problem_rejects_opposite_direction() {
    let same = oriented_tangent_alignment_problem(p(3, 4), p(6, 8));
    let opposite = oriented_tangent_alignment_problem(p(3, 4), p(-6, -8));

    assert!(certify_tangent_alignment_candidate(&same).all_satisfied());
    assert!(certify_tangent_alignment_candidate(&opposite).has_certified_violation());
}

/// Perturb the endpoint and reverse the tangent independently. Either change must
/// violate the previously satisfied G1 constraints.
#[test]
fn g1_join_problem_certifies_endpoint_and_oriented_tangent() {
    let satisfied = g1_join_problem(p(3, 4), p(-4, 3), p(3, 4), p(-8, 6));
    let endpoint_mismatch = g1_join_problem(p(3, 4), p(-4, 3), p(3, 5), p(-8, 6));
    let tangent_reversed = g1_join_problem(p(3, 4), p(-4, 3), p(3, 4), p(8, -6));

    assert!(certify_g1_join_candidate(&satisfied).all_satisfied());
    assert!(certify_g1_join_candidate(&endpoint_mismatch).has_certified_violation());
    assert!(certify_g1_join_candidate(&tangent_reversed).has_certified_violation());
}

/// Check both joins in a line, arc and cubic chain. Changing only the cubic's start
/// tangent puts the first corner at the second join.
#[test]
fn tangent_chain_reports_all_g1_and_first_bad_join() {
    let line = strict_segment!(p(7, 1), p(3, 4));
    let arc = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Ccw)
        .unwrap();
    let cubic = CubicBezier::new(p(-3, 4), p(-7, 1), p(-9, 1), p(-13, 4));
    let spans = vec![
        TangentSpan::from_line_segment(&line),
        TangentSpan::from_explicit_arc(&arc),
        TangentSpan::from_cubic_bezier(&cubic),
    ];

    let report = classify_tangent_chain(&spans, PredicatePolicy::STRICT);
    assert_eq!(report.joins.len(), 2);
    assert!(report.all_g1_continuous());
    assert_eq!(report.first_non_g1_join(), None);

    let mut broken = spans;
    broken[2].start_tangent = p(0, 1);
    let broken_report = classify_tangent_chain(&broken, PredicatePolicy::STRICT);
    assert!(!broken_report.all_g1_continuous());
    assert_eq!(broken_report.first_non_g1_join(), Some(1));
    assert_eq!(broken_report.joins[1].class, TangentJoinClass::Corner);
}

/// Replay both joins through the solver. Moving only the final span's start must certify
/// an endpoint violation at the second join.
#[test]
fn g1_chain_certification_replays_every_adjacent_join() {
    let line = strict_segment!(p(7, 1), p(3, 4));
    let arc = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Ccw)
        .unwrap();
    let cubic = CubicBezier::new(p(-3, 4), p(-7, 1), p(-9, 1), p(-13, 4));
    let spans = vec![
        TangentSpan::from_line_segment(&line),
        TangentSpan::from_explicit_arc(&arc),
        TangentSpan::from_cubic_bezier(&cubic),
    ];

    let report = certify_g1_chain(&spans);
    assert_eq!(report.joins.len(), 2);
    assert!(report.all_certified());
    assert_eq!(report.first_uncertified_join(), None);

    let mut broken = spans;
    broken[2].start = p(-3, 5);
    let broken_report = certify_g1_chain(&broken);
    assert!(!broken_report.all_certified());
    assert_eq!(broken_report.first_uncertified_join(), Some(1));
    assert!(broken_report.joins[1].has_certified_violation());
}

/// Check both endpoints and unnormalized tangents for a line, a quarter turn, polynomial
/// spans of degree two and three and a weight-two conic.
#[test]
fn tangent_span_constructors_retain_primitive_endpoint_hodographs() {
    let line = strict_segment!(p(0, 0), p(3, 4));
    let line_span = TangentSpan::from_line_segment(&line);
    assert_eq!(line_span.start, p(0, 0));
    assert_eq!(line_span.start_tangent, p(3, 4));
    assert_eq!(line_span.end, p(3, 4));
    assert_eq!(line_span.end_tangent, p(3, 4));

    let cardinal = CircularArc::cardinal(
        p(0, 0),
        r(5),
        CardinalPoint::East,
        CardinalPoint::North,
        ArcDirection::Ccw,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let cardinal_span = TangentSpan::from_cardinal_arc(&cardinal);
    assert_eq!(cardinal_span.start, p(5, 0));
    assert_eq!(cardinal_span.start_tangent, p(0, 5));
    assert_eq!(cardinal_span.end, p(0, 5));
    assert_eq!(cardinal_span.end_tangent, p(-5, 0));

    let quadratic = QuadraticBezier::new(p(0, 0), p(2, 4), p(4, 0));
    let quadratic_span = TangentSpan::from_quadratic_bezier(&quadratic);
    assert_eq!(quadratic_span.start, p(0, 0));
    assert_eq!(quadratic_span.start_tangent, p(4, 8));
    assert_eq!(quadratic_span.end, p(4, 0));
    assert_eq!(quadratic_span.end_tangent, p(4, -8));

    let cubic = CubicBezier::new(p(0, 0), p(2, 4), p(6, 4), p(8, 0));
    let cubic_span = TangentSpan::from_cubic_bezier(&cubic);
    assert_eq!(cubic_span.start, p(0, 0));
    assert_eq!(cubic_span.start_tangent, p(6, 12));
    assert_eq!(cubic_span.end, p(8, 0));
    assert_eq!(cubic_span.end_tangent, p(6, -12));

    let conic = strict_new!(RationalQuadraticBezier; p(0, 0), p(2, 4), p(4, 0), r(2)).unwrap();
    let conic_span = TangentSpan::from_rational_quadratic_bezier(&conic).unwrap();
    assert_eq!(conic_span.start, p(0, 0));
    assert_eq!(conic_span.start_tangent, p(8, 16));
    assert_eq!(conic_span.end, p(4, 0));
    assert_eq!(conic_span.end_tangent, p(8, -16));
}

/// A symmetric arch interpolates its endpoints and passes through (2, 2) at half time.
/// Check the squared chord and rational control facts separately.
#[test]
fn quadratic_bezier_evaluates_exact_rational_parameters() {
    let curve = QuadraticBezier::new(p(0, 0), p(2, 4), p(4, 0));

    assert_eq!(curve.eval(BezierParameter::new(0, 1).unwrap()), p(0, 0));
    assert_eq!(curve.eval(BezierParameter::new(1, 1).unwrap()), p(4, 0));
    assert_eq!(curve.eval(BezierParameter::new(1, 2).unwrap()), p(2, 2));
    assert_eq!(curve.facts().chord_length_squared, r(16));
    assert!(curve.facts().control_exact.all_exact_rational);
    assert!(!curve.facts().known_degenerate);
}

/// For x = 4t and y = 8t(1 − t), the vertical derivative changes sign at the midpoint. The
/// horizontal derivative stays four.
#[test]
fn quadratic_bezier_evaluates_exact_hodograph() {
    let curve = QuadraticBezier::new(p(0, 0), p(2, 4), p(4, 0));

    assert_eq!(
        curve.derivative(BezierParameter::new(0, 1).unwrap()),
        p(4, 8)
    );
    assert_eq!(
        curve.derivative(BezierParameter::new(1, 2).unwrap()),
        p(4, 0)
    );
    assert_eq!(
        curve.derivative(BezierParameter::new(1, 1).unwrap()),
        p(4, -8)
    );
    assert_eq!(
        curve.speed_squared(BezierParameter::new(1, 2).unwrap()),
        r(16)
    );
}

/// Coincident controls identify a constant curve. Distinguish a zero parameter denominator
/// from a fraction outside the closed unit interval.
#[test]
fn quadratic_bezier_rejects_invalid_parameters_and_detects_degenerate_curve() {
    let curve = QuadraticBezier::new(p(1, 1), p(1, 1), p(1, 1));

    assert!(curve.facts().known_degenerate);
    assert_eq!(
        BezierParameter::new(1, 0).unwrap_err(),
        BezierParameterError::ZeroDenominator
    );
    assert_eq!(
        BezierParameter::new(-1, 2).unwrap_err(),
        BezierParameterError::OutOfRange
    );
    assert_eq!(
        BezierParameter::new(3, 2).unwrap_err(),
        BezierParameterError::OutOfRange
    );
}

/// Weight two retains the two endpoints and lifts the midpoint ordinate from two to 8/3
/// without changing the chord.
#[test]
fn rational_quadratic_bezier_evaluates_exact_conic_parameters() {
    let curve = strict_new!(RationalQuadraticBezier; p(0, 0), p(2, 4), p(4, 0), r(2)).unwrap();

    assert_eq!(
        curve.eval(BezierParameter::new(0, 1).unwrap()).unwrap(),
        p(0, 0)
    );
    assert_eq!(
        curve.eval(BezierParameter::new(1, 1).unwrap()).unwrap(),
        p(4, 0)
    );
    assert_eq!(
        curve.eval(BezierParameter::new(1, 2).unwrap()).unwrap(),
        Point2::new(r(2), Real::new(Rational::fraction(8, 3).unwrap()))
    );
    assert_eq!(curve.facts().chord_length_squared, r(16));
    assert!(curve.facts().exact.all_exact_rational);
}

/// The rational quotient rule doubles both endpoint derivatives at weight two. At the
/// middle it gives horizontal speed 8/3.
#[test]
fn rational_quadratic_bezier_evaluates_exact_hodograph() {
    let curve = strict_new!(RationalQuadraticBezier; p(0, 0), p(2, 4), p(4, 0), r(2)).unwrap();

    assert_eq!(
        curve
            .derivative(BezierParameter::new(0, 1).unwrap())
            .unwrap(),
        p(8, 16)
    );
    assert_eq!(
        curve
            .derivative(BezierParameter::new(1, 2).unwrap())
            .unwrap(),
        Point2::new(Real::new(Rational::fraction(8, 3).unwrap()), Real::zero())
    );
    assert_eq!(
        curve
            .derivative(BezierParameter::new(1, 1).unwrap())
            .unwrap(),
        p(8, -16)
    );
    assert_eq!(
        curve
            .speed_squared(BezierParameter::new(1, 2).unwrap())
            .unwrap(),
        Real::new(Rational::fraction(64, 9).unwrap())
    );
}

/// Reject a negative middle weight at construction under the strict policy.
#[test]
fn rational_quadratic_bezier_rejects_negative_weight() {
    let error = strict_new!(RationalQuadraticBezier; p(0, 0), p(1, 1), p(2, 0), r(-1))
        .expect_err("negative rational Bezier weight must be rejected");

    assert_eq!(error, RationalQuadraticBezierError::NegativeWeight);
}

/// Symmetric ordinates and evenly spaced abscissas give (9/2, 9/2) at the midpoint. Check
/// the endpoints and squared chord independently.
#[test]
fn cubic_bezier_evaluates_exact_rational_parameters() {
    let curve = CubicBezier::new(p(0, 0), p(3, 6), p(6, 6), p(9, 0));

    assert_eq!(curve.eval(BezierParameter::new(0, 1).unwrap()), p(0, 0));
    assert_eq!(curve.eval(BezierParameter::new(1, 1).unwrap()), p(9, 0));
    assert_eq!(
        curve.eval(BezierParameter::new(1, 2).unwrap()),
        Point2::new(
            Real::new(Rational::fraction(9, 2).unwrap()),
            Real::new(Rational::fraction(9, 2).unwrap())
        )
    );
    assert_eq!(curve.facts().chord_length_squared, r(81));
    assert!(curve.facts().control_exact.all_exact_rational);
    assert!(!curve.facts().known_degenerate);
}

/// Three times each outer control difference gives the endpoint derivative. The horizontal
/// midpoint derivative has squared length 81.
#[test]
fn cubic_bezier_evaluates_exact_hodograph() {
    let curve = CubicBezier::new(p(0, 0), p(3, 6), p(6, 6), p(9, 0));

    assert_eq!(
        curve.derivative(BezierParameter::new(0, 1).unwrap()),
        p(9, 18)
    );
    assert_eq!(
        curve.derivative(BezierParameter::new(1, 2).unwrap()),
        p(9, 0)
    );
    assert_eq!(
        curve.derivative(BezierParameter::new(1, 1).unwrap()),
        p(9, -18)
    );
    assert_eq!(
        curve.speed_squared(BezierParameter::new(1, 2).unwrap()),
        r(81)
    );
}

/// Four coincident controls make the cubic constant across the whole parameter domain.
#[test]
fn cubic_bezier_detects_degenerate_curve() {
    let curve = CubicBezier::new(p(1, 1), p(1, 1), p(1, 1), p(1, 1));

    assert!(curve.facts().known_degenerate);
}

/// Uniform horizontal control spacing reproduces linear motion. Check the degree, midpoint
/// and derivative on both supported higher degrees.
#[test]
fn higher_order_bezier_evaluates_quartic_and_quintic_exactly() {
    let quartic = HigherOrderBezier::quartic(p(0, 0), p(4, 0), p(8, 0), p(12, 0), p(16, 0));
    assert_eq!(quartic.facts().degree, 4);
    assert_eq!(quartic.eval(BezierParameter::new(1, 2).unwrap()), p(8, 0));
    assert_eq!(
        quartic.derivative(BezierParameter::new(1, 2).unwrap()),
        p(16, 0)
    );
    assert_eq!(
        quartic.speed_squared(BezierParameter::new(1, 2).unwrap()),
        r(256)
    );

    let quintic = HigherOrderBezier::quintic(p(0, 0), p(2, 0), p(4, 0), p(6, 0), p(8, 0), p(10, 0));
    assert_eq!(quintic.facts().degree, 5);
    assert_eq!(quintic.eval(BezierParameter::new(1, 2).unwrap()), p(5, 0));
    assert_eq!(
        quintic.derivative(BezierParameter::new(1, 2).unwrap()),
        p(10, 0)
    );
}

/// Integrate the square of (1 − t) + it. The cubic ends at (0, 1/3) with total length 2/3.
/// At t = 1/2 certify length 1/3 and disprove 1/2.
#[test]
fn cubic_ph_retains_exact_length_endpoint_and_inverse_length() {
    let curve =
        strict_new!(CubicPythagoreanHodograph; p(0, 0), r(1), Real::zero(), Real::zero(), r(1))
            .unwrap();

    assert_eq!(curve.start(), &p(0, 0));
    assert_eq!(curve.end(), &Point2::new(Real::zero(), rq(1, 3)));
    assert_eq!(curve.exact_length(), rq(2, 3));
    assert_eq!(
        curve
            .partial_length(BezierParameter::new(1, 2).unwrap())
            .unwrap(),
        rq(1, 3)
    );

    let inverse = certify_cubic_ph_inverse_length(
        &curve,
        rq(1, 3),
        BezierParameter::new(1, 2).unwrap(),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(inverse.all_satisfied());
    assert_eq!(inverse.parameter, BezierParameter::new(1, 2).unwrap());

    let wrong = certify_cubic_ph_inverse_length(
        &curve,
        rq(1, 2),
        BezierParameter::new(1, 2).unwrap(),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(wrong.certification.has_certified_violation());
}

/// Reject an identically zero hodograph. On a valid constant-speed curve reject a negative
/// length before certifying the proposed parameter.
#[test]
fn cubic_ph_rejects_degenerate_and_negative_inverse_length_inputs() {
    assert_eq!(
        strict_new!(CubicPythagoreanHodograph;
            p(0, 0),
            Real::zero(),
            Real::zero(),
            Real::zero(),
            Real::zero(),
        )
        .unwrap_err(),
        PhCurveError::DegenerateHodograph
    );

    let curve =
        strict_new!(CubicPythagoreanHodograph; p(0, 0), r(2), Real::zero(), r(2), Real::zero())
            .unwrap();
    assert_eq!(curve.exact_length(), r(4));
    assert_eq!(
        certify_cubic_ph_inverse_length(
            &curve,
            r(-1),
            BezierParameter::new(0, 1).unwrap(),
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        PhCurveError::NegativeLength
    );
}

/// Append a vertical segment of length 1/3 at the native cubic endpoint. The two exact
/// lengths yield one time unit at unit feed.
#[test]
fn mixed_path_feed_replay_accepts_native_cubic_ph_length() {
    let ph =
        strict_new!(CubicPythagoreanHodograph; p(0, 0), r(1), Real::zero(), Real::zero(), r(1))
            .unwrap();
    let route = vec![
        FeedPathElement::CubicPh(ph),
        FeedPathElement::Line(strict_segment!(
            Point2::new(Real::zero(), rq(1, 3)),
            Point2::new(Real::zero(), rq(2, 3)),
        )),
    ];

    let report =
        certify_constant_feed_time_for_path(&route, r(1), r(1), PredicatePolicy::STRICT).unwrap();
    assert_eq!(report.path_length, r(1));
    assert!(report.certification.all_satisfied());
}

/// The generator 1 + t has speed (1 + t)². Check the endpoint and integral 7/3, then
/// accept 19/24 and reject one as the half-parameter length.
#[test]
fn quintic_ph_retains_exact_length_endpoint_and_inverse_length() {
    let curve = strict_new!(QuinticPythagoreanHodograph;
        p(0, 0),
        r(1),
        r(1),
        Real::zero(),
        Real::zero(),
        Real::zero(),
        Real::zero(),
    )
    .unwrap();

    assert_eq!(curve.start(), &p(0, 0));
    assert_eq!(curve.end(), &Point2::new(rq(7, 3), Real::zero()));
    assert_eq!(curve.exact_length(), rq(7, 3));
    assert_eq!(
        curve
            .partial_length(BezierParameter::new(1, 2).unwrap())
            .unwrap(),
        rq(19, 24)
    );

    let inverse = certify_quintic_ph_inverse_length(
        &curve,
        rq(19, 24),
        BezierParameter::new(1, 2).unwrap(),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(inverse.all_satisfied());

    let wrong = certify_quintic_ph_inverse_length(
        &curve,
        r(1),
        BezierParameter::new(1, 2).unwrap(),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(wrong.certification.has_certified_violation());
}

/// A constant unit generator ends at (1, 0). Positive multiples of its two endpoint
/// derivatives preserve the selected tangent directions.
#[test]
fn quintic_ph_g1_smoothing_certifies_endpoint_and_tangent_branch() {
    let curve = strict_new!(QuinticPythagoreanHodograph;
        p(0, 0),
        r(1),
        Real::zero(),
        Real::zero(),
        Real::zero(),
        Real::zero(),
        Real::zero(),
    )
    .unwrap();

    assert_eq!(curve.start_derivative(), p(1, 0));
    assert_eq!(curve.end_derivative(), p(1, 0));

    let report = certify_quintic_ph_g1_smoothing(
        &curve,
        p(0, 0),
        p(3, 0),
        p(1, 0),
        p(5, 0),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(report.all_satisfied());
    assert_eq!(report.curve_start_derivative, p(1, 0));
    assert_eq!(report.curve_end_derivative, p(1, 0));
}

/// Bridge two horizontal spans using the incoming end and outgoing start as the smoothing
/// constraints. Check both retained points.
#[test]
fn quintic_ph_g1_smoothing_between_spans_uses_retained_join_endpoints() {
    let incoming = TangentSpan::from_line_segment(&strict_segment!(p(-2, 0), p(0, 0)));
    let outgoing = TangentSpan::from_line_segment(&strict_segment!(p(1, 0), p(3, 0)));
    let curve = strict_new!(QuinticPythagoreanHodograph;
        p(0, 0),
        r(1),
        Real::zero(),
        Real::zero(),
        Real::zero(),
        Real::zero(),
        Real::zero(),
    )
    .unwrap();

    let report = certify_quintic_ph_g1_smoothing_between(
        &curve,
        &incoming,
        &outgoing,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert!(report.all_satisfied());
    assert_eq!(report.start, p(0, 0));
    assert_eq!(report.end, p(1, 0));
}

/// Endpoint mismatch and reversed direction each produce a proved violation. A zero
/// tangent prevents construction of the replay problem.
#[test]
fn quintic_ph_g1_smoothing_rejects_wrong_endpoint_or_reversed_branch() {
    let curve = strict_new!(QuinticPythagoreanHodograph;
        p(0, 0),
        r(1),
        Real::zero(),
        Real::zero(),
        Real::zero(),
        Real::zero(),
        Real::zero(),
    )
    .unwrap();

    let endpoint_mismatch = certify_quintic_ph_g1_smoothing(
        &curve,
        p(0, 0),
        p(1, 0),
        p(2, 0),
        p(1, 0),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(endpoint_mismatch.certification.has_certified_violation());

    let reversed = certify_quintic_ph_g1_smoothing(
        &curve,
        p(0, 0),
        p(1, 0),
        p(1, 0),
        p(-1, 0),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(reversed.certification.has_certified_violation());

    assert_eq!(
        certify_quintic_ph_g1_smoothing(
            &curve,
            p(0, 0),
            p(0, 0),
            p(1, 0),
            p(1, 0),
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        PhCurveError::DegenerateTangent
    );
}

/// Continue the length-7/3 PH span to x = 3 with a straight segment. Check the summed
/// length and unit-feed time certificate.
#[test]
fn mixed_path_feed_replay_accepts_native_quintic_ph_length() {
    let ph = strict_new!(QuinticPythagoreanHodograph;
        p(0, 0),
        r(1),
        r(1),
        Real::zero(),
        Real::zero(),
        Real::zero(),
        Real::zero(),
    )
    .unwrap();
    let route = vec![
        FeedPathElement::QuinticPh(ph),
        FeedPathElement::Line(strict_segment!(
            Point2::new(rq(7, 3), Real::zero()),
            Point2::new(r(3), Real::zero()),
        )),
    ];

    let report =
        certify_constant_feed_time_for_path(&route, r(1), r(3), PredicatePolicy::STRICT).unwrap();
    assert_eq!(report.path_length, r(3));
    assert!(report.certification.all_satisfied());
}

/// Reject quadratic control count in the higher-order carrier. A constant quartic still
/// has a complete set of exact rational control facts.
#[test]
fn higher_order_bezier_rejects_unsupported_degrees_and_detects_degenerate_curve() {
    assert_eq!(
        HigherOrderBezier::new(vec![p(0, 0), p(1, 1), p(2, 0)]).unwrap_err(),
        HigherOrderBezierError::UnsupportedDegree
    );
    let degenerate = HigherOrderBezier::quartic(p(1, 1), p(1, 1), p(1, 1), p(1, 1), p(1, 1));
    assert!(degenerate.facts().known_degenerate);
    assert!(degenerate.facts().control_exact.all_exact_rational);
}

/// Translation shifts the east and north endpoints together. Keep the radius-scaled
/// tangents, squared chord and exact quarter circumference.
#[test]
fn cardinal_arc_preserves_exact_radius_endpoints_and_length() {
    let arc = CircularArc::cardinal(
        p(2, 3),
        r(5),
        CardinalPoint::East,
        CardinalPoint::North,
        ArcDirection::Ccw,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(arc.start(), p(7, 3));
    assert_eq!(arc.end(), p(2, 8));
    assert_eq!(arc.facts().radius_squared, r(25));
    assert_eq!(arc.facts().quarter_turns, 1);
    assert_eq!(arc.chord_length_squared(), r(50));
    assert_eq!(
        arc.exact_length(),
        r(5) * Real::pi() * Real::new(Rational::fraction(1, 2).unwrap())
    );
    assert_eq!(arc.start_tangent(), p(0, 5));
    assert_eq!(arc.end_tangent(), p(-5, 0));
}

/// Clockwise travel from east to south rotates each radius to the right without normalizing
/// its magnitude.
#[test]
fn cardinal_arc_tangents_respect_clockwise_direction() {
    let arc = CircularArc::cardinal(
        p(2, 3),
        r(5),
        CardinalPoint::East,
        CardinalPoint::South,
        ArcDirection::Cw,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(arc.start_tangent(), p(0, -5));
    assert_eq!(arc.end_tangent(), p(-5, 0));
}

/// Distinguish a collapsed radius from a negative one at cardinal construction.
#[test]
fn cardinal_arc_rejects_invalid_radius() {
    assert_eq!(
        CircularArc::cardinal(
            p(0, 0),
            r(0),
            CardinalPoint::East,
            CardinalPoint::North,
            ArcDirection::Ccw,
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        CircularArcError::DegenerateRadius
    );
    assert_eq!(
        CircularArc::cardinal(
            p(0, 0),
            r(-1),
            CardinalPoint::East,
            CardinalPoint::North,
            ArcDirection::Ccw,
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        CircularArcError::NegativeRadius
    );
}

/// The reflected 3–4–5 radii have dot product 7 and determinant 24. Retain both endpoints,
/// the short sweep and the two oriented tangents.
#[test]
fn explicit_circular_arc_preserves_non_cardinal_endpoints_exactly() {
    let arc = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Ccw)
        .unwrap();

    assert_eq!(arc.center(), &p(0, 0));
    assert_eq!(arc.radius(), &r(5));
    assert_eq!(arc.start(), &p(3, 4));
    assert_eq!(arc.end(), &p(-3, 4));
    assert_eq!(arc.direction(), ArcDirection::Ccw);
    assert_eq!(arc.facts().radius_squared, r(25));
    assert_eq!(arc.chord_length_squared(), r(36));
    assert_eq!(arc.facts().radial_dot, r(7));
    assert_eq!(arc.facts().radial_cross, r(24));
    assert_eq!(
        arc.facts().sweep_class,
        ExplicitArcSweepClass::LessThanHalfTurn
    );
    assert!(!arc.facts().known_full_circle);
    assert!(arc.facts().exact.all_exact_rational);
    assert_eq!(arc.start_tangent(), p(-4, 3));
    assert_eq!(arc.end_tangent(), p(-4, -3));
}

/// The clockwise sweep between reflected radii uses the right normal at both ends.
#[test]
fn explicit_circular_arc_tangents_respect_clockwise_direction() {
    let arc = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Cw)
        .unwrap();

    assert_eq!(arc.start_tangent(), p(4, -3));
    assert_eq!(arc.end_tangent(), p(4, 3));
}

/// Antipodal and coincident radii select different turns despite zero determinant. Check
/// the exact standard lengths and availability of the major sweep length.
#[test]
fn explicit_circular_arc_classifies_half_full_and_major_sweeps_exactly() {
    let half =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, -4), ArcDirection::Ccw)
            .unwrap();
    let quarter =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(0, 5), ArcDirection::Ccw)
            .unwrap();
    let major =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Cw)
            .unwrap();
    let full = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(3, 4), ArcDirection::Cw)
        .unwrap();

    assert_eq!(half.facts().radial_cross, Real::zero());
    assert_eq!(half.facts().sweep_class, ExplicitArcSweepClass::HalfTurn);
    assert_eq!(half.certified_sweep_length(), Some(r(5) * Real::pi()));
    assert_eq!(
        quarter.certified_sweep_length(),
        Some(r(5) * Real::pi() * Real::new(Rational::fraction(1, 2).unwrap()))
    );
    assert_eq!(
        major.facts().sweep_class,
        ExplicitArcSweepClass::GreaterThanHalfTurn
    );
    assert!(major.certified_sweep_length().is_some());
    assert_eq!(full.facts().sweep_class, ExplicitArcSweepClass::FullCircle);
    assert_eq!(full.certified_sweep_length(), Some(r(10) * Real::pi()));
}

/// Reflected 3–4–5 radii select opposite bisectors on the two directed
/// sweeps. Reversing both traversal and endpoints preserves the midpoint.
/// Exercise the result as the join of two strictly admitted subarcs.
#[test]
fn explicit_circular_arc_midpoint_preserves_directed_selection() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (end, direction, expected) in [
            (p(4, 2), ArcDirection::Ccw, p(7, 3)),
            (p(4, 2), ArcDirection::Cw, p(7, -7)),
            (p(4, -6), ArcDirection::Ccw, p(3, 1)),
            (p(4, -6), ArcDirection::Cw, p(11, -5)),
            (p(10, 2), ArcDirection::Cw, p(4, -6)),
            (p(10, 2), ArcDirection::Ccw, p(4, -6)),
        ] {
            let center = p(7, -2);
            let start = p(10, 2);
            let arc = ExplicitCircularArc::new(
                center.clone(),
                r(5),
                start.clone(),
                end.clone(),
                direction,
                policy,
            )
            .unwrap();
            let mid = arc.midpoint().unwrap();
            assert_eq!(mid, expected);
            let reverse = match direction {
                ArcDirection::Cw => ArcDirection::Ccw,
                ArcDirection::Ccw => ArcDirection::Cw,
            };
            let reversed = ExplicitCircularArc::new(
                center.clone(),
                r(5),
                end.clone(),
                start.clone(),
                reverse,
                policy,
            )
            .unwrap();
            assert_eq!(reversed.midpoint().unwrap(), mid);
            for (a, b) in [(start, mid.clone()), (mid, end)] {
                let part =
                    strict_new!(ExplicitCircularArc; center.clone(),r(5),a,b,direction).unwrap();
                assert!(part.facts().has_certified_endpoints());
                assert!(matches!(
                    part.facts().sweep_class,
                    ExplicitArcSweepClass::LessThanHalfTurn | ExplicitArcSweepClass::HalfTurn
                ));
            }
        }
    }
}

/// Separate support incidence from membership in the directed sweep, including both closed
/// endpoints and complementary arcs.
#[test]
fn explicit_circular_arc_classifies_point_membership_without_angles() {
    let minor =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Ccw)
            .unwrap();
    assert_eq!(
        minor.classify_point(&p(0, 5), PredicatePolicy::STRICT),
        ExplicitArcPointClassification::OnArc
    );
    assert_eq!(
        minor.classify_point(&p(0, -5), PredicatePolicy::STRICT),
        ExplicitArcPointClassification::OnCircleOutsideSweep
    );
    assert_eq!(
        minor.classify_point(&p(5, 0), PredicatePolicy::STRICT),
        ExplicitArcPointClassification::OnCircleOutsideSweep
    );
    assert_eq!(
        minor.classify_point(&p(2, 2), PredicatePolicy::STRICT),
        ExplicitArcPointClassification::OffCircle
    );
    assert_eq!(
        minor.classify_point(minor.start(), PredicatePolicy::STRICT),
        ExplicitArcPointClassification::OnArc
    );
    assert_eq!(
        minor.classify_point(minor.end(), PredicatePolicy::STRICT),
        ExplicitArcPointClassification::OnArc
    );

    let half =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(-5, 0), ArcDirection::Ccw)
            .unwrap();
    assert_eq!(
        half.classify_point(&p(0, 5), PredicatePolicy::STRICT),
        ExplicitArcPointClassification::OnArc
    );
    assert_eq!(
        half.classify_point(&p(0, -5), PredicatePolicy::STRICT),
        ExplicitArcPointClassification::OnCircleOutsideSweep
    );

    let major =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Cw)
            .unwrap();
    assert_eq!(
        major.classify_point(&p(0, 5), PredicatePolicy::STRICT),
        ExplicitArcPointClassification::OnCircleOutsideSweep
    );
    assert_eq!(
        major.classify_point(&p(0, -5), PredicatePolicy::STRICT),
        ExplicitArcPointClassification::OnArc
    );
    assert_eq!(
        major.classify_point(major.start(), PredicatePolicy::STRICT),
        ExplicitArcPointClassification::OnArc
    );
    assert_eq!(
        major.classify_point(major.end(), PredicatePolicy::STRICT),
        ExplicitArcPointClassification::OnArc
    );

    let full = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(3, 4), ArcDirection::Cw)
        .unwrap();
    assert_eq!(
        full.classify_point(&p(0, 5), PredicatePolicy::STRICT),
        ExplicitArcPointClassification::OnArc
    );
}

/// Clip support roots to both operands. Check axial tangent, secant and miss witnesses, the
/// axis-only rejection of a diagonal and the general diagonal contacts.
#[test]
fn explicit_circular_arc_intersects_axis_aligned_segments_exactly() {
    let minor =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Ccw)
            .unwrap();

    let chord = strict_segment!(p(-10, 4), p(10, 4));
    let chord_report = minor.intersect_axis_aligned_segment(&chord, PredicatePolicy::STRICT);
    assert_eq!(chord_report.class, LineExplicitArcIntersectionClass::Secant);
    assert_eq!(chord_report.points, vec![p(3, 4), p(-3, 4)]);

    let tangent = strict_segment!(p(-10, 5), p(10, 5));
    let tangent_report = minor.intersect_axis_aligned_segment(&tangent, PredicatePolicy::STRICT);
    assert_eq!(
        tangent_report.class,
        LineExplicitArcIntersectionClass::Tangent
    );
    assert_eq!(tangent_report.points, vec![p(0, 5)]);

    let off_sweep = strict_segment!(p(-10, -5), p(10, -5));
    let off_sweep_report =
        minor.intersect_axis_aligned_segment(&off_sweep, PredicatePolicy::STRICT);
    assert_eq!(
        off_sweep_report.class,
        LineExplicitArcIntersectionClass::Disjoint
    );
    assert!(off_sweep_report.points.is_empty());

    let outside_circle = strict_segment!(p(-10, 6), p(10, 6));
    let outside_report =
        minor.intersect_axis_aligned_segment(&outside_circle, PredicatePolicy::STRICT);
    assert_eq!(
        outside_report.class,
        LineExplicitArcIntersectionClass::Disjoint
    );
    assert!(outside_report.points.is_empty());

    let clipped = strict_segment!(p(2, 4), p(10, 4));
    let clipped_report = minor.intersect_axis_aligned_segment(&clipped, PredicatePolicy::STRICT);
    assert_eq!(
        clipped_report.class,
        LineExplicitArcIntersectionClass::OneTransversePoint
    );
    assert_eq!(clipped_report.points, vec![p(3, 4)]);

    let diagonal = strict_segment!(p(-10, -10), p(10, 10));
    let diagonal_report = minor.intersect_axis_aligned_segment(&diagonal, PredicatePolicy::STRICT);
    assert_eq!(
        diagonal_report.class,
        LineExplicitArcIntersectionClass::Unknown
    );
    let general_diagonal = strict_segment!(p(-6, -8), p(6, 8));
    let general_report = minor.intersect_segment(&general_diagonal, PredicatePolicy::STRICT);
    assert_eq!(
        general_report.class,
        LineExplicitArcIntersectionClass::OneTransversePoint
    );
    assert_eq!(general_report.points, vec![p(3, 4)]);

    let full_circle =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(5, 0), ArcDirection::Ccw)
            .unwrap();
    let full_report = full_circle.intersect_segment(&general_diagonal, PredicatePolicy::STRICT);
    assert_eq!(full_report.class, LineExplicitArcIntersectionClass::Secant);
    assert_eq!(full_report.points, vec![p(-3, -4), p(3, 4)]);

    let general_tangent = strict_segment!(p(-1, 7), p(7, 1));
    let tangent_report = minor.intersect_segment(&general_tangent, PredicatePolicy::STRICT);
    assert_eq!(
        tangent_report.class,
        LineExplicitArcIntersectionClass::Tangent
    );
    assert_eq!(tangent_report.points, vec![p(3, 4)]);
}

/// Check equality, directed coverage, partial overlap, isolated shared endpoints and
/// disjoint sweeps. A changed center leaves the common-support classifier.
#[test]
fn explicit_circular_arc_classifies_same_circle_overlap() {
    let top_half =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(-5, 0), ArcDirection::Ccw)
            .unwrap();
    let same =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(-5, 0), ArcDirection::Ccw)
            .unwrap();
    let subset =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Ccw)
            .unwrap();
    let left_half =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(0, 5), p(0, -5), ArcDirection::Ccw)
            .unwrap();
    let lower_left =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(-5, 0), p(0, -5), ArcDirection::Ccw)
            .unwrap();
    let lower_right =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(0, -5), p(5, 0), ArcDirection::Ccw)
            .unwrap();
    let bottom_minor =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(-3, -4), p(3, -4), ArcDirection::Ccw)
            .unwrap();
    let full = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(3, 4), ArcDirection::Ccw)
        .unwrap();
    let other_circle =
        strict_new!(ExplicitCircularArc; p(10, 0), r(5), p(13, 4), p(7, 4), ArcDirection::Ccw)
            .unwrap();

    let equal = top_half.classify_same_circle_overlap(&same, PredicatePolicy::STRICT);
    assert_eq!(equal.class, ExplicitArcOverlapClass::Equal);
    assert_eq!(equal.shared_endpoints, vec![p(5, 0), p(-5, 0)]);

    let covers = top_half.classify_same_circle_overlap(&subset, PredicatePolicy::STRICT);
    assert_eq!(covers.class, ExplicitArcOverlapClass::FirstCoversSecond);
    assert!(covers.shared_endpoints.is_empty());

    let covered = subset.classify_same_circle_overlap(&top_half, PredicatePolicy::STRICT);
    assert_eq!(covered.class, ExplicitArcOverlapClass::SecondCoversFirst);

    let overlap = top_half.classify_same_circle_overlap(&left_half, PredicatePolicy::STRICT);
    assert_eq!(overlap.class, ExplicitArcOverlapClass::Overlap);
    assert!(overlap.shared_endpoints.is_empty());

    let touch = top_half.classify_same_circle_overlap(&lower_left, PredicatePolicy::STRICT);
    assert_eq!(touch.class, ExplicitArcOverlapClass::EndpointTouch);
    assert_eq!(touch.shared_endpoints, vec![p(-5, 0)]);

    let disjoint = top_half.classify_same_circle_overlap(&lower_right, PredicatePolicy::STRICT);
    assert_eq!(disjoint.class, ExplicitArcOverlapClass::EndpointTouch);
    assert_eq!(disjoint.shared_endpoints, vec![p(5, 0)]);

    let disjoint = top_half.classify_same_circle_overlap(&bottom_minor, PredicatePolicy::STRICT);
    assert_eq!(disjoint.class, ExplicitArcOverlapClass::Disjoint);
    assert!(disjoint.shared_endpoints.is_empty());

    let full_cover = full.classify_same_circle_overlap(&top_half, PredicatePolicy::STRICT);
    assert_eq!(full_cover.class, ExplicitArcOverlapClass::FirstCoversSecond);

    let different = top_half.classify_same_circle_overlap(&other_circle, PredicatePolicy::STRICT);
    assert_eq!(different.class, ExplicitArcOverlapClass::DifferentCircle);
}

/// Compare squared center distance with squared radius sum and difference. Both internal
/// and external tangency here give the same east-pole witness.
#[test]
fn explicit_circular_arc_classifies_retained_circle_relation() {
    let base = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(0, 5), ArcDirection::Ccw)
        .unwrap();
    let same =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(0, 5), p(-5, 0), ArcDirection::Ccw)
            .unwrap();
    let separate =
        strict_new!(ExplicitCircularArc; p(20, 0), r(5), p(25, 0), p(20, 5), ArcDirection::Ccw)
            .unwrap();
    let external =
        strict_new!(ExplicitCircularArc; p(10, 0), r(5), p(15, 0), p(10, 5), ArcDirection::Ccw)
            .unwrap();
    let secant =
        strict_new!(ExplicitCircularArc; p(6, 0), r(5), p(11, 0), p(6, 5), ArcDirection::Ccw)
            .unwrap();
    let internal =
        strict_new!(ExplicitCircularArc; p(3, 0), r(2), p(5, 0), p(3, 2), ArcDirection::Ccw)
            .unwrap();
    let contained =
        strict_new!(ExplicitCircularArc; p(1, 0), r(2), p(3, 0), p(1, 2), ArcDirection::Ccw)
            .unwrap();

    let same_report = base.classify_circle_relation(&same, PredicatePolicy::STRICT);
    assert_eq!(same_report.class, ExplicitCircleRelationClass::SameCircle);
    assert_eq!(same_report.center_distance_squared, r(0));
    assert_eq!(same_report.radius_sum_squared, r(100));
    assert_eq!(same_report.radius_difference_squared, r(0));

    assert_eq!(
        base.classify_circle_relation(&separate, PredicatePolicy::STRICT)
            .class,
        ExplicitCircleRelationClass::Separate
    );
    let external_report = base.classify_circle_relation(&external, PredicatePolicy::STRICT);
    assert_eq!(
        external_report.class,
        ExplicitCircleRelationClass::ExternallyTangent
    );
    assert_eq!(external_report.tangent_point, Some(p(5, 0)));
    assert_eq!(
        base.classify_circle_relation(&secant, PredicatePolicy::STRICT)
            .class,
        ExplicitCircleRelationClass::Secant
    );
    let internal_report = base.classify_circle_relation(&internal, PredicatePolicy::STRICT);
    assert_eq!(
        internal_report.class,
        ExplicitCircleRelationClass::InternallyTangent
    );
    assert_eq!(internal_report.tangent_point, Some(p(5, 0)));
    assert_eq!(
        base.classify_circle_relation(&contained, PredicatePolicy::STRICT)
            .class,
        ExplicitCircleRelationClass::Contained
    );
}

/// Changing the second sweep can exclude the common tangent point. Keep the circle witness
/// even when arc contact is absent.
#[test]
fn explicit_circular_arc_classifies_tangent_intersections_by_sweep_membership() {
    let base = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(0, 5), ArcDirection::Ccw)
        .unwrap();
    let tangent_on_both =
        strict_new!(ExplicitCircularArc; p(10, 0), r(5), p(5, 0), p(10, 5), ArcDirection::Ccw)
            .unwrap();
    let tangent_outside_sweep =
        strict_new!(ExplicitCircularArc; p(10, 0), r(5), p(15, 0), p(10, 5), ArcDirection::Ccw)
            .unwrap();
    let secant =
        strict_new!(ExplicitCircularArc; p(6, 0), r(5), p(11, 0), p(6, 5), ArcDirection::Ccw)
            .unwrap();
    let same = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(0, 5), ArcDirection::Ccw)
        .unwrap();

    let on_both = base.classify_tangent_intersection(&tangent_on_both, PredicatePolicy::STRICT);
    assert_eq!(on_both.class, ExplicitArcTangentClass::TangentOnBoth);
    assert_eq!(
        on_both.circle_relation,
        ExplicitCircleRelationClass::ExternallyTangent
    );
    assert_eq!(on_both.tangent_point, Some(p(5, 0)));

    let outside =
        base.classify_tangent_intersection(&tangent_outside_sweep, PredicatePolicy::STRICT);
    assert_eq!(
        outside.class,
        ExplicitArcTangentClass::CircleTangentOutsideArcSweep
    );
    assert_eq!(outside.tangent_point, Some(p(5, 0)));

    let secant_report = base.classify_tangent_intersection(&secant, PredicatePolicy::STRICT);
    assert_eq!(
        secant_report.class,
        ExplicitArcTangentClass::NotCircleTangent
    );
    assert_eq!(
        secant_report.circle_relation,
        ExplicitCircleRelationClass::Secant
    );

    let same_report = base.classify_tangent_intersection(&same, PredicatePolicy::STRICT);
    assert_eq!(same_report.class, ExplicitArcTangentClass::NotCircleTangent);
    assert_eq!(
        same_report.circle_relation,
        ExplicitCircleRelationClass::SameCircle
    );
}

/// Clip the two 3–4–5 intersection points to a quadrant. Distinguish a retained tangent, an
/// excluded circle contact, separate circles and a shared support.
#[test]
fn explicit_circular_arc_intersects_different_circle_arcs_exactly() {
    let full_left =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(5, 0), ArcDirection::Ccw)
            .unwrap();
    let full_right =
        strict_new!(ExplicitCircularArc; p(6, 0), r(5), p(11, 0), p(11, 0), ArcDirection::Ccw)
            .unwrap();
    let two_points = full_left.intersect_arc(&full_right, PredicatePolicy::STRICT);
    assert_eq!(two_points.class, ExplicitArcIntersectionClass::TwoPoints);
    assert_eq!(
        two_points.circle_relation,
        ExplicitCircleRelationClass::Secant
    );
    assert_eq!(two_points.points, vec![p(3, 4), p(3, -4)]);

    let top_quarter =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(0, 5), ArcDirection::Ccw)
            .unwrap();
    let one_point = top_quarter.intersect_arc(&full_right, PredicatePolicy::STRICT);
    assert_eq!(one_point.class, ExplicitArcIntersectionClass::OnePoint);
    assert_eq!(one_point.points, vec![p(3, 4)]);

    let external_tangent =
        strict_new!(ExplicitCircularArc; p(10, 0), r(5), p(5, 0), p(10, 5), ArcDirection::Ccw)
            .unwrap();
    let tangent = top_quarter.intersect_arc(&external_tangent, PredicatePolicy::STRICT);
    assert_eq!(tangent.class, ExplicitArcIntersectionClass::OnePoint);
    assert_eq!(
        tangent.circle_relation,
        ExplicitCircleRelationClass::ExternallyTangent
    );
    assert_eq!(tangent.points, vec![p(5, 0)]);

    let tangent_outside =
        strict_new!(ExplicitCircularArc; p(10, 0), r(5), p(15, 0), p(10, 5), ArcDirection::Ccw)
            .unwrap();
    let outside = top_quarter.intersect_arc(&tangent_outside, PredicatePolicy::STRICT);
    assert_eq!(
        outside.class,
        ExplicitArcIntersectionClass::CircleIntersectionsOutsideArcSweeps
    );
    assert!(outside.points.is_empty());

    let separate =
        strict_new!(ExplicitCircularArc; p(20, 0), r(5), p(25, 0), p(25, 0), ArcDirection::Ccw)
            .unwrap();
    let disjoint = full_left.intersect_arc(&separate, PredicatePolicy::STRICT);
    assert_eq!(disjoint.class, ExplicitArcIntersectionClass::Disjoint);

    let same = full_left.intersect_arc(&top_quarter, PredicatePolicy::STRICT);
    assert_eq!(same.class, ExplicitArcIntersectionClass::SameCircle);
}

/// Check which evidence the scheduler retains for coincident supports, secant circles and a
/// tangent outside the selected sweep.
#[test]
fn explicit_circular_arc_schedules_arrangement_predicates() {
    let full_left =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(5, 0), ArcDirection::Ccw)
            .unwrap();
    let full_right =
        strict_new!(ExplicitCircularArc; p(6, 0), r(5), p(11, 0), p(11, 0), ArcDirection::Ccw)
            .unwrap();
    let two_points = full_left.arrange_with(&full_right, PredicatePolicy::STRICT);
    assert_eq!(
        two_points.class,
        ExplicitArcArrangementClass::DifferentCircleTwoPoints
    );
    assert!(two_points.overlap.is_none());
    assert_eq!(
        two_points.intersection.unwrap().class,
        ExplicitArcIntersectionClass::TwoPoints
    );

    let top_quarter =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(0, 5), ArcDirection::Ccw)
            .unwrap();
    let same_circle = full_left.arrange_with(&top_quarter, PredicatePolicy::STRICT);
    assert_eq!(
        same_circle.class,
        ExplicitArcArrangementClass::SameCircleFirstCoversSecond
    );
    assert!(same_circle.intersection.is_none());
    assert_eq!(
        same_circle.overlap.unwrap().class,
        ExplicitArcOverlapClass::FirstCoversSecond
    );

    let disjoint_same_circle =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(0, -5), p(-5, 0), ArcDirection::Cw)
            .unwrap();
    let disjoint = top_quarter.arrange_with(&disjoint_same_circle, PredicatePolicy::STRICT);
    assert_eq!(
        disjoint.class,
        ExplicitArcArrangementClass::SameCircleDisjoint
    );

    let tangent_outside =
        strict_new!(ExplicitCircularArc; p(10, 0), r(5), p(15, 0), p(10, 5), ArcDirection::Ccw)
            .unwrap();
    let outside = top_quarter.arrange_with(&tangent_outside, PredicatePolicy::STRICT);
    assert_eq!(
        outside.class,
        ExplicitArcArrangementClass::DifferentCircleOutsideArcSweeps
    );
}

/// Identify the offending endpoint of an invalid sweep. Two equal valid endpoints select a
/// full turn with a zero chord.
#[test]
fn explicit_circular_arc_rejects_off_circle_endpoints_and_marks_full_circle() {
    assert_eq!(
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(4, 4), ArcDirection::Cw)
            .unwrap_err(),
        CircularArcError::EndPointOffCircle
    );
    assert_eq!(
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(4, 4), p(3, 4), ArcDirection::Cw)
            .unwrap_err(),
        CircularArcError::StartPointOffCircle
    );

    let full = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(3, 4), ArcDirection::Cw)
        .unwrap();
    assert!(full.facts().known_full_circle);
    assert_eq!(full.chord_length_squared(), Real::zero());
}

/// A logarithmic identity hides endpoint equality from strict comparison. The approximate
/// policy admits a qualified full turn without certifying its incidence.
#[test]
fn explicit_circular_arc_uses_the_selected_policy_for_incidence() {
    let undecidable_zero = ((Real::pi() * Real::e()).ln().unwrap())
        - (Real::pi().ln().unwrap() + Real::e().ln().unwrap());
    let equivalent_end = Point2::new(r(3) + undecidable_zero, r(4));

    let full = ExplicitCircularArc::new(
        p(0, 0),
        r(5),
        p(3, 4),
        equivalent_end.clone(),
        ArcDirection::Cw,
        PredicatePolicy::APPROXIMATE_512,
    )
    .unwrap();
    assert!(full.facts().known_full_circle);
    let facts = full.facts();
    assert_eq!(
        full.midpoint(),
        Err(hyperpath::ArcMidpointError::Uncertified(Box::new([
            facts.start_incidence,
            facts.end_incidence,
            facts.chord_order
        ])))
    );
    assert!(!full.facts().has_certified_endpoints());
    assert!(full.certified_sweep_length().is_none());

    assert_eq!(
        strict_new!(ExplicitCircularArc;
            p(0, 0),
            r(5),
            p(3, 4),
            equivalent_end,
            ArcDirection::Cw,
        )
        .unwrap_err(),
        CircularArcError::PredicateUnresolved
    );
}

/// A vertical line and both arc carriers share the tangent at the east pole.
#[test]
fn offset_side_follows_traversal_across_path_families() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (direction, dy) in [(ArcDirection::Ccw, 1), (ArcDirection::Cw, -1)] {
            let cardinal = CircularArc::cardinal(
                p(2, -3),
                r(5),
                CardinalPoint::East,
                CardinalPoint::North,
                direction,
                policy,
            )
            .unwrap();
            let explicit =
                ExplicitCircularArc::new(p(2, -3), r(5), p(7, -3), p(2, 2), direction, policy)
                    .unwrap();
            let line = LinePathSegment::new(p(7, -3), p(7, -3 + dy), policy).unwrap();
            let bezier = QuadraticBezier::new(p(7, -3), p(7, -3 + dy), p(7, -3 + 2 * dy));
            for (side, dx) in [(OffsetSide::Left, -dy), (OffsetSide::Right, dy)] {
                let expected = p(7 + dx, -3);
                assert_eq!(
                    offset_axis_aligned_segment(&line, r(1), side, policy)
                        .unwrap()
                        .segment
                        .start(),
                    &expected
                );
                assert_eq!(
                    offset_quadratic_bezier_sample(
                        &bezier,
                        BezierParameter::new(0, 1).unwrap(),
                        r(1),
                        side,
                        policy
                    )
                    .unwrap()
                    .offset_point,
                    Ok(expected.clone())
                );
                assert_eq!(
                    offset_cardinal_arc(&cardinal, r(1), side, policy)
                        .unwrap()
                        .arc
                        .start(),
                    expected
                );
                assert_eq!(
                    offset_explicit_arc(&explicit, r(1), side, policy)
                        .unwrap()
                        .arc
                        .start(),
                    &expected
                );
            }
        }
    }
}

/// Subtracting a positive distance can leave a radius of undecided sign.
#[test]
fn arc_offset_requires_evidence_of_collapse() {
    let policy = PredicatePolicy::STRICT;
    let unknown_zero = (Real::pi() * Real::e()).ln().unwrap()
        - (Real::pi().ln().unwrap() + Real::e().ln().unwrap());
    let distance = r(5) + unknown_zero;
    let cardinal = CircularArc::cardinal(
        p(0, 0),
        r(5),
        CardinalPoint::East,
        CardinalPoint::North,
        ArcDirection::Ccw,
        policy,
    )
    .unwrap();
    let explicit =
        ExplicitCircularArc::new(p(0, 0), r(5), p(5, 0), p(0, 5), ArcDirection::Ccw, policy)
            .unwrap();
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        assert_eq!(
            offset_cardinal_arc(&cardinal, distance.clone(), OffsetSide::Left, policy).unwrap_err(),
            ArcOffsetError::PredicateUnresolved
        );
        assert_eq!(
            offset_explicit_arc(&explicit, distance.clone(), OffsetSide::Left, policy).unwrap_err(),
            ArcOffsetError::PredicateUnresolved
        );
    }
}

/// Failure to separate a symbolic tangent from zero leaves the sample undecided.
#[test]
fn bezier_offset_distinguishes_undecided_speed() {
    let unknown_zero = (Real::pi() * Real::e()).ln().unwrap()
        - (Real::pi().ln().unwrap() + Real::e().ln().unwrap());
    let source = QuadraticBezier::new(p(0, 0), Point2::new(unknown_zero, r(0)), p(1, 0));
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        assert_eq!(
            offset_quadratic_bezier_sample(
                &source,
                BezierParameter::new(0, 1).unwrap(),
                r(1),
                OffsetSide::Left,
                policy
            )
            .unwrap_err(),
            BezierOffsetError::PredicateUnresolved
        );
    }
}

/// At a stationary sample the zero-distance point still equals the source.
#[test]
fn bezier_offset_stationary_identity() {
    let source = QuadraticBezier::new(p(1, 2), p(1, 2), p(1, 2));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for side in [OffsetSide::Left, OffsetSide::Right] {
            let sample = offset_quadratic_bezier_sample(
                &source,
                BezierParameter::new(1, 2).unwrap(),
                Real::zero(),
                side,
                policy,
            )
            .unwrap();
            assert_eq!(sample.offset_point, Ok(p(1, 2)));
            assert_eq!(sample.speed_squared, Real::zero());
            assert_eq!(sample.normal, p(0, 0));
        }
    }
}

/// Move a counterclockwise quarter circle three units in each direction. The east and north
/// poles follow the respective radii 13 and 7.
#[test]
fn cardinal_arc_offset_updates_radius_exactly() {
    let arc = CircularArc::cardinal(
        p(0, 0),
        r(10),
        CardinalPoint::East,
        CardinalPoint::North,
        ArcDirection::Ccw,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    let outward =
        offset_cardinal_arc(&arc, r(3), OffsetSide::Right, PredicatePolicy::STRICT).unwrap();
    let inward =
        offset_cardinal_arc(&arc, r(3), OffsetSide::Left, PredicatePolicy::STRICT).unwrap();

    assert_eq!(outward.arc.radius(), &r(13));
    assert_eq!(outward.arc.start(), p(13, 0));
    assert_eq!(inward.arc.radius(), &r(7));
    assert_eq!(inward.arc.end(), p(0, 7));
}

/// The saved unit quarter turn distinguishes outward doubling from inward
/// collapse. Reconsume the expanded arc at the same distance to recover the
/// exact endpoints, center and direction.
#[test]
fn saved_unit_arc_offset_distinguishes_direction_and_collapse() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let arc = CircularArc::cardinal(
            p(0, 0),
            r(1),
            CardinalPoint::East,
            CardinalPoint::North,
            ArcDirection::Ccw,
            policy,
        )
        .unwrap();
        assert_eq!(
            offset_cardinal_arc(&arc, r(1), OffsetSide::Left, policy).unwrap_err(),
            ArcOffsetError::RadiusWouldCollapse
        );
        let outer = offset_cardinal_arc(&arc, r(1), OffsetSide::Right, policy).unwrap();
        assert_eq!(outer.side, OffsetSide::Right);
        assert_eq!(outer.distance, r(1));
        assert_eq!(outer.arc.radius(), &r(2));
        assert_eq!(outer.arc.start(), p(2, 0));
        assert_eq!(outer.arc.end(), p(0, 2));
        let inner = offset_cardinal_arc(&outer.arc, r(1), OffsetSide::Left, policy).unwrap();
        assert_eq!(inner.arc.center(), arc.center());
        assert_eq!(inner.arc.radius(), arc.radius());
        assert_eq!(inner.arc.start(), arc.start());
        assert_eq!(inner.arc.end(), arc.end());
        assert_eq!(inner.arc.direction(), arc.direction());
        assert_eq!(inner.arc.facts().quarter_turns, arc.facts().quarter_turns);
    }
}

/// Doubling the radius doubles both radial vectors. Shrinking it to three preserves the
/// fractional endpoints exactly.
#[test]
fn explicit_circular_arc_offset_scales_endpoints_exactly() {
    let arc = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Ccw)
        .unwrap();

    let outward =
        offset_explicit_arc(&arc, r(5), OffsetSide::Right, PredicatePolicy::STRICT).unwrap();
    let inward =
        offset_explicit_arc(&arc, r(2), OffsetSide::Left, PredicatePolicy::STRICT).unwrap();

    assert_eq!(outward.arc.radius(), &r(10));
    assert_eq!(outward.arc.start(), &p(6, 8));
    assert_eq!(outward.arc.end(), &p(-6, 8));
    assert_eq!(outward.arc.facts().radius_squared, r(100));
    assert_eq!(inward.arc.radius(), &r(3));
    assert_eq!(
        inward.arc.start(),
        &Point2::new(
            Real::new(Rational::fraction(9, 5).unwrap()),
            Real::new(Rational::fraction(12, 5).unwrap())
        )
    );
    assert_eq!(inward.arc.end(), &pq(-9, 5, 12, 5));
}

/// The side supplies the offset direction. Reject negative distance and inward motion
/// reaching or passing the center.
#[test]
fn cardinal_arc_offset_rejects_negative_distance_and_radius_collapse() {
    let arc = CircularArc::cardinal(
        p(0, 0),
        r(5),
        CardinalPoint::East,
        CardinalPoint::North,
        ArcDirection::Ccw,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(
        offset_cardinal_arc(&arc, r(-1), OffsetSide::Right, PredicatePolicy::STRICT).unwrap_err(),
        ArcOffsetError::NegativeDistance
    );
    assert_eq!(
        offset_cardinal_arc(&arc, r(5), OffsetSide::Left, PredicatePolicy::STRICT).unwrap_err(),
        ArcOffsetError::RadiusWouldCollapse
    );
    assert_eq!(
        offset_cardinal_arc(&arc, r(6), OffsetSide::Left, PredicatePolicy::STRICT).unwrap_err(),
        ArcOffsetError::RadiusWouldCollapse
    );
}

/// The explicit radial construction also rejects a signed input distance and any inward
/// request that consumes the radius.
#[test]
fn explicit_circular_arc_offset_rejects_negative_distance_and_radius_collapse() {
    let arc = strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Ccw)
        .unwrap();

    assert_eq!(
        offset_explicit_arc(&arc, r(-1), OffsetSide::Right, PredicatePolicy::STRICT).unwrap_err(),
        ArcOffsetError::NegativeDistance
    );
    assert_eq!(
        offset_explicit_arc(&arc, r(5), OffsetSide::Left, PredicatePolicy::STRICT).unwrap_err(),
        ArcOffsetError::RadiusWouldCollapse
    );
    assert_eq!(
        offset_explicit_arc(&arc, r(6), OffsetSide::Left, PredicatePolicy::STRICT).unwrap_err(),
        ArcOffsetError::RadiusWouldCollapse
    );
}

/// A centerline gap of five between width-two traces leaves three units of clearance.
/// Require equality to pass and four to fail.
#[test]
fn pcb_clearance_certifies_same_layer_parallel_gap() {
    let first = trace(1, 0, p(0, 0), p(10, 0), 2);
    let second = trace(2, 0, p(0, 5), p(10, 5), 2);

    let clear = check_trace_clearance(&first, &second, &r(3), PredicatePolicy::STRICT);
    assert_eq!(clear.status, ClearanceStatus::CertifiedClear);
    assert_eq!(clear.axis_gap, Some(r(5)));

    let violation = check_trace_clearance(&first, &second, &r(4), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
}

/// A crossing between different nets on the same layer must report a short before
/// testing the requested spacing.
#[test]
fn pcb_clearance_reports_no_short_before_spacing() {
    let first = trace(1, 0, p(0, 0), p(10, 0), 1);
    let second = trace(2, 0, p(5, -5), p(5, 5), 1);

    let report = check_trace_clearance(&first, &second, &r(1), PredicatePolicy::STRICT);
    assert_eq!(report.status, ClearanceStatus::NoShortViolation);
}

/// Identical crossing geometry is exempt when the nets agree or the layers differ.
#[test]
fn pcb_clearance_ignores_same_net_and_different_layer_pairs() {
    let first = trace(1, 0, p(0, 0), p(10, 0), 1);
    let same_net = trace(1, 0, p(5, -5), p(5, 5), 1);
    let other_layer = trace(2, 1, p(5, -5), p(5, 5), 1);

    assert_eq!(
        check_trace_clearance(&first, &same_net, &r(1), PredicatePolicy::STRICT).status,
        ClearanceStatus::NotApplicable
    );
    assert_eq!(
        check_trace_clearance(&first, &other_layer, &r(1), PredicatePolicy::STRICT).status,
        ClearanceStatus::NotApplicable
    );
}

/// A round pad and trace with unit radii leave three units of free space at center
/// distance five.
#[test]
fn pcb_trace_pad_clearance_certifies_round_pad_gap() {
    let trace = trace(1, 0, p(0, 0), p(10, 0), 2);
    let pad = strict_new!(PcbCircularPad; NetId(2), TraceLayer(0), p(5, 5), r(2)).unwrap();

    let clear = check_trace_pad_clearance(&trace, &pad, &r(3), PredicatePolicy::STRICT);
    assert_eq!(clear.status, ClearanceStatus::CertifiedClear);

    let violation = check_trace_pad_clearance(&trace, &pad, &r(4), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
}

/// Copper overlap is a short even when the spacing requirement is zero.
#[test]
fn pcb_trace_pad_clearance_reports_copper_overlap() {
    let trace = trace(1, 0, p(0, 0), p(10, 0), 2);
    let pad = strict_new!(PcbCircularPad; NetId(2), TraceLayer(0), p(5, 1), r(2)).unwrap();

    let report = check_trace_pad_clearance(&trace, &pad, &r(0), PredicatePolicy::STRICT);
    assert_eq!(report.status, ClearanceStatus::NoShortViolation);
}

/// Reject a negative circular pad diameter and preserve the constructor diagnostic.
#[test]
fn pcb_pad_rejects_negative_diameter() {
    let error = strict_new!(PcbCircularPad; NetId(1), TraceLayer(0), p(0, 0), r(-1))
        .expect_err("negative pad diameter must be rejected");
    assert_eq!(error, hyperpath::DimensionError::Negative);
}

/// Apply the via land gap only when the trace layer belongs to the inclusive span.
#[test]
fn pcb_trace_via_clearance_respects_layer_span() {
    let trace = trace(1, 1, p(0, 0), p(10, 0), 2);
    let via =
        strict_new!(PcbViaStack; NetId(2), TraceLayer(0), TraceLayer(2), p(5, 5), r(2)).unwrap();
    let off_layer =
        strict_new!(PcbViaStack; NetId(2), TraceLayer(2), TraceLayer(3), p(5, 5), r(2)).unwrap();

    assert_eq!(
        check_trace_via_clearance(&trace, &via, &r(3), PredicatePolicy::STRICT).status,
        ClearanceStatus::CertifiedClear
    );
    assert_eq!(
        check_trace_via_clearance(&trace, &off_layer, &r(3), PredicatePolicy::STRICT).status,
        ClearanceStatus::NotApplicable
    );
}

/// Measure clearance to the two-unit drill inside a ten-unit land. Distinguish a missing
/// diameter from an unrelated layer.
#[test]
fn pcb_trace_via_drill_clearance_uses_exact_hole_keepout() {
    let trace = trace(1, 0, p(0, 0), p(10, 0), 2);
    let via =
        strict_drilled_via!(NetId(2), TraceLayer(0), TraceLayer(2), p(5, 6), r(10), r(2)).unwrap();
    let no_drill =
        strict_new!(PcbViaStack; NetId(2), TraceLayer(0), TraceLayer(2), p(5, 6), r(10)).unwrap();
    let off_layer =
        strict_drilled_via!(NetId(2), TraceLayer(1), TraceLayer(2), p(5, 6), r(10), r(2)).unwrap();

    assert_eq!(
        check_trace_via_drill_clearance(&trace, &via, &r(4), PredicatePolicy::STRICT).status,
        ClearanceStatus::CertifiedClear
    );
    assert_eq!(
        check_trace_via_drill_clearance(&trace, &via, &r(5), PredicatePolicy::STRICT).status,
        ClearanceStatus::ClearanceViolation
    );
    assert_eq!(
        check_trace_via_drill_clearance(&trace, &no_drill, &r(1), PredicatePolicy::STRICT).status,
        ClearanceStatus::Unknown
    );
    assert_eq!(
        check_trace_via_drill_clearance(&trace, &off_layer, &r(1), PredicatePolicy::STRICT).status,
        ClearanceStatus::NotApplicable
    );
}

/// A drill cutting into the trace is a short even at zero requested clearance.
#[test]
fn pcb_trace_via_drill_clearance_reports_drill_cutting_copper() {
    let trace = trace(1, 0, p(0, 0), p(10, 0), 2);
    let via =
        strict_drilled_via!(NetId(2), TraceLayer(0), TraceLayer(2), p(5, 1), r(10), r(2)).unwrap();

    assert_eq!(
        check_trace_via_drill_clearance(&trace, &via, &r(0), PredicatePolicy::STRICT).status,
        ClearanceStatus::NoShortViolation
    );
}

/// Reject a descending layer span before a board layer count is supplied.
#[test]
fn pcb_via_rejects_reversed_layer_span() {
    let error = strict_new!(PcbViaStack; NetId(1), TraceLayer(3), TraceLayer(2), p(0, 0), r(1))
        .expect_err("reversed via layer span must be rejected");
    assert_eq!(error, hyperpath::ViaError::ReversedLayerSpan);
}

/// Classify through, blind, buried and single-layer spans on a four-layer board. Reject
/// zero layers and an out-of-range endpoint.
#[test]
fn pcb_via_classifies_layer_transitions_against_board_stackup() {
    let through =
        strict_new!(PcbViaStack; NetId(1), TraceLayer(0), TraceLayer(3), p(0, 0), r(10)).unwrap();
    let blind =
        strict_new!(PcbViaStack; NetId(1), TraceLayer(0), TraceLayer(1), p(0, 0), r(10)).unwrap();
    let buried =
        strict_new!(PcbViaStack; NetId(1), TraceLayer(1), TraceLayer(2), p(0, 0), r(10)).unwrap();
    let land =
        strict_new!(PcbViaStack; NetId(1), TraceLayer(2), TraceLayer(2), p(0, 0), r(10)).unwrap();
    let outside =
        strict_new!(PcbViaStack; NetId(1), TraceLayer(2), TraceLayer(4), p(0, 0), r(10)).unwrap();

    let through_report = through.classify_layer_transition(4).unwrap();
    assert_eq!(through_report.class, ViaLayerTransitionClass::ThroughVia);
    assert_eq!(through_report.spanned_layers, 4);
    assert_eq!(through_report.start_layer, TraceLayer(0));
    assert_eq!(through_report.end_layer, TraceLayer(3));

    assert_eq!(
        blind.classify_layer_transition(4).unwrap().class,
        ViaLayerTransitionClass::BlindVia
    );
    assert_eq!(
        buried.classify_layer_transition(4).unwrap().class,
        ViaLayerTransitionClass::BuriedVia
    );
    assert_eq!(
        land.classify_layer_transition(4).unwrap().class,
        ViaLayerTransitionClass::SingleLayerLand
    );
    assert_eq!(
        through.classify_layer_transition(0).unwrap_err(),
        hyperpath::ViaLayerError::EmptyBoard
    );
    assert_eq!(
        outside.classify_layer_transition(4).unwrap_err(),
        hyperpath::ViaLayerError::OutsideBoard
    );
}

/// Count shared layers inclusively. Distinguish a single common layer from adjacency and
/// check relative order on separated spans in both directions.
#[test]
fn pcb_via_classifies_layer_span_relations_exactly() {
    let first =
        strict_new!(PcbViaStack; NetId(1), TraceLayer(1), TraceLayer(3), p(0, 0), r(10)).unwrap();
    let overlap =
        strict_new!(PcbViaStack; NetId(2), TraceLayer(2), TraceLayer(4), p(1, 0), r(10)).unwrap();
    let touching =
        strict_new!(PcbViaStack; NetId(2), TraceLayer(3), TraceLayer(5), p(1, 0), r(10)).unwrap();
    let adjacent =
        strict_new!(PcbViaStack; NetId(2), TraceLayer(4), TraceLayer(6), p(1, 0), r(10)).unwrap();
    let disjoint =
        strict_new!(PcbViaStack; NetId(2), TraceLayer(5), TraceLayer(6), p(1, 0), r(10)).unwrap();

    let overlap_report = first.classify_layer_span_with(&overlap);
    assert_eq!(
        overlap_report.relation,
        ViaLayerSpanRelation::OverlappingLayers
    );
    assert_eq!(overlap_report.overlap_start, Some(TraceLayer(2)));
    assert_eq!(overlap_report.overlap_end, Some(TraceLayer(3)));
    assert_eq!(overlap_report.shared_layers, 2);

    let touching_report = first.classify_layer_span_with(&touching);
    assert_eq!(
        touching_report.relation,
        ViaLayerSpanRelation::TouchingLayer
    );
    assert_eq!(touching_report.overlap_start, Some(TraceLayer(3)));
    assert_eq!(touching_report.overlap_end, Some(TraceLayer(3)));
    assert_eq!(touching_report.shared_layers, 1);

    let adjacent_report = first.classify_layer_span_with(&adjacent);
    assert_eq!(
        adjacent_report.relation,
        ViaLayerSpanRelation::AdjacentBelow
    );
    assert_eq!(adjacent_report.shared_layers, 0);
    assert_eq!(
        adjacent.classify_layer_span_with(&first).relation,
        ViaLayerSpanRelation::AdjacentAbove
    );
    assert_eq!(
        first.classify_layer_span_with(&disjoint).relation,
        ViaLayerSpanRelation::DisjointBelow
    );
    assert_eq!(
        disjoint.classify_layer_span_with(&first).relation,
        ViaLayerSpanRelation::DisjointAbove
    );
}

/// Every u16 layer identifier belongs to the maximal inclusive span and its self-overlap.
#[test]
fn via_layer_span_counts_all_representable_layer_ids() {
    let span = |first, last| {
        strict_new!(PcbViaStack;
            NetId(1), TraceLayer(first), TraceLayer(last), p(0, 0), r(10)
        )
        .unwrap()
    };
    let full = span(0, u16::MAX);
    let top = span(u16::MAX, u16::MAX);
    let overlap = full.classify_layer_span_with(&full);
    assert_eq!(overlap.relation, ViaLayerSpanRelation::OverlappingLayers);
    assert_eq!(overlap.overlap_start, Some(TraceLayer(0)));
    assert_eq!(overlap.overlap_end, Some(TraceLayer(u16::MAX)));
    assert_eq!(u64::from(overlap.shared_layers), 65_536);
    assert_eq!(u64::from(full.spanned_layer_count()), 65_536);
    for overlap in [
        full.classify_layer_span_with(&top),
        top.classify_layer_span_with(&full),
    ] {
        assert_eq!(overlap.relation, ViaLayerSpanRelation::TouchingLayer);
        assert_eq!(overlap.shared_layers, 1);
    }
    let legal_board = span(0, u16::MAX - 1);
    assert_eq!(
        legal_board
            .classify_layer_transition(u16::MAX)
            .unwrap()
            .spanned_layers,
        u16::MAX
    );
    assert!(full.classify_layer_transition(u16::MAX).is_err());
}

/// The radius difference between a ten-unit land and four-unit drill meets a minimum of
/// three exactly and fails four.
#[test]
fn pcb_via_annular_ring_certifies_fabrication_requirement() {
    let via =
        strict_drilled_via!(NetId(1), TraceLayer(0), TraceLayer(2), p(0, 0), r(10), r(4)).unwrap();

    assert_eq!(
        via.certify_annular_ring(&r(3), PredicatePolicy::STRICT),
        ViaAnnularRingReport::Certified
    );
    assert_eq!(
        via.certify_annular_ring(&r(4), PredicatePolicy::STRICT),
        ViaAnnularRingReport::Violation
    );
}

/// Missing drill data takes precedence even over a negative minimum. Constructing a via
/// with a negative diameter fails separately.
#[test]
fn pcb_via_annular_ring_reports_missing_and_invalid_inputs() {
    let without_drill =
        strict_new!(PcbViaStack; NetId(1), TraceLayer(0), TraceLayer(1), p(0, 0), r(10)).unwrap();
    let negative_drill = strict_drilled_via!(
        NetId(1),
        TraceLayer(0),
        TraceLayer(1),
        p(0, 0),
        r(10),
        r(-1),
    )
    .expect_err("negative drill diameter must be rejected");

    assert_eq!(
        without_drill.certify_annular_ring(&r(1), PredicatePolicy::STRICT),
        ViaAnnularRingReport::UnknownNoDrill
    );
    assert_eq!(
        without_drill.certify_annular_ring(&r(-1), PredicatePolicy::STRICT),
        ViaAnnularRingReport::UnknownNoDrill
    );
    assert_eq!(
        negative_drill,
        hyperpath::ViaError::Drill(hyperpath::DimensionError::Negative)
    );
}

/// Only the plated hole gets a ring verdict. Preserve distinct reports for a missing
/// drill, mechanical hole and unspecified plating.
#[test]
fn pcb_via_drill_policy_separates_plated_nonplated_and_missing_intent() {
    let missing =
        strict_new!(PcbViaStack; NetId(1), TraceLayer(0), TraceLayer(1), p(0, 0), r(10)).unwrap();
    let plated =
        strict_drilled_via!(NetId(1), TraceLayer(0), TraceLayer(1), p(0, 0), r(10), r(4)).unwrap();
    let non_plated = strict_intent_via!(
        NetId(1),
        TraceLayer(0),
        TraceLayer(0),
        p(0, 0),
        r(10),
        r(4),
        ViaDrillIntent::NonPlated,
    )
    .unwrap();
    let unspecified = strict_intent_via!(
        NetId(1),
        TraceLayer(0),
        TraceLayer(0),
        p(0, 0),
        r(10),
        r(4),
        ViaDrillIntent::Unspecified,
    )
    .unwrap();

    let missing_report = missing.classify_drill_policy(&r(3), PredicatePolicy::STRICT);
    assert_eq!(missing_report.class, ViaDrillPolicyClass::MissingDrill);
    assert_eq!(missing_report.drill_diameter, None);
    assert_eq!(missing_report.annular_ring, None);

    let plated_report = plated.classify_drill_policy(&r(3), PredicatePolicy::STRICT);
    assert_eq!(plated_report.class, ViaDrillPolicyClass::PlatedCopperVia);
    assert_eq!(plated_report.intent, ViaDrillIntent::Plated);
    assert_eq!(plated_report.drill_diameter, Some(r(4)));
    assert_eq!(
        plated_report.annular_ring,
        Some(ViaAnnularRingReport::Certified)
    );

    let non_plated_report = non_plated.classify_drill_policy(&r(3), PredicatePolicy::STRICT);
    assert_eq!(
        non_plated_report.class,
        ViaDrillPolicyClass::NonPlatedMechanicalHole
    );
    assert_eq!(non_plated_report.intent, ViaDrillIntent::NonPlated);
    assert_eq!(non_plated_report.annular_ring, None);

    let unspecified_report = unspecified.classify_drill_policy(&r(3), PredicatePolicy::STRICT);
    assert_eq!(
        unspecified_report.class,
        ViaDrillPolicyClass::UnspecifiedDrilledHole
    );
    assert_eq!(unspecified_report.intent, ViaDrillIntent::Unspecified);
    assert_eq!(unspecified_report.annular_ring, None);
}

/// A plated four-layer through via meets the ring minimum and saturates the aspect ratio
/// limit of six.
#[test]
fn pcb_via_fabrication_policy_accepts_certified_plated_through_via() {
    let via =
        strict_drilled_via!(NetId(1), TraceLayer(0), TraceLayer(3), p(0, 0), r(20), r(4)).unwrap();
    let policy = ViaFabricationPolicy::through_only(4, r(24), r(3), r(6));
    let report = certify_via_fabrication_policy(&via, &policy, PredicatePolicy::STRICT).unwrap();

    assert_eq!(
        report.transition_policy.transition.class,
        ViaLayerTransitionClass::ThroughVia
    );
    assert!(report.transition_policy.allowed);
    assert_eq!(
        report.drill_policy.class,
        ViaDrillPolicyClass::PlatedCopperVia
    );
    assert_eq!(
        report.drill_policy.annular_ring,
        Some(ViaAnnularRingReport::Certified)
    );
    assert_eq!(report.aspect_ratio, ViaAspectRatioReport::Certified);
    assert_eq!(report.acceptance, ViaFabricationAcceptance::Accepted);
}

/// Isolate four independent rejection reasons under a through-only policy, covering a
/// blind span, thin ring, excessive aspect ratio and nonplated intent.
#[test]
fn pcb_via_fabrication_policy_reports_transition_annular_aspect_and_intent_failures() {
    let blind =
        strict_drilled_via!(NetId(1), TraceLayer(0), TraceLayer(1), p(0, 0), r(20), r(4)).unwrap();
    let through_only = ViaFabricationPolicy::through_only(4, r(24), r(3), r(6));
    let blind_report =
        certify_via_fabrication_policy(&blind, &through_only, PredicatePolicy::STRICT).unwrap();
    assert_eq!(
        blind_report.transition_policy.transition.class,
        ViaLayerTransitionClass::BlindVia
    );
    assert!(!blind_report.transition_policy.allowed);
    assert_eq!(blind_report.acceptance, ViaFabricationAcceptance::Rejected);

    let poor_ring =
        strict_drilled_via!(NetId(1), TraceLayer(0), TraceLayer(3), p(0, 0), r(8), r(4)).unwrap();
    let poor_ring_report =
        certify_via_fabrication_policy(&poor_ring, &through_only, PredicatePolicy::STRICT).unwrap();
    assert_eq!(
        poor_ring_report.drill_policy.annular_ring,
        Some(ViaAnnularRingReport::Violation)
    );
    assert_eq!(
        poor_ring_report.acceptance,
        ViaFabricationAcceptance::Rejected
    );

    let poor_aspect =
        strict_drilled_via!(NetId(1), TraceLayer(0), TraceLayer(3), p(0, 0), r(20), r(3)).unwrap();
    let poor_aspect_report =
        certify_via_fabrication_policy(&poor_aspect, &through_only, PredicatePolicy::STRICT)
            .unwrap();
    assert_eq!(
        poor_aspect_report.aspect_ratio,
        ViaAspectRatioReport::Violation
    );
    assert_eq!(
        poor_aspect_report.acceptance,
        ViaFabricationAcceptance::Rejected
    );

    let non_plated = strict_intent_via!(
        NetId(1),
        TraceLayer(0),
        TraceLayer(3),
        p(0, 0),
        r(20),
        r(4),
        ViaDrillIntent::NonPlated,
    )
    .unwrap();
    let non_plated_report =
        certify_via_fabrication_policy(&non_plated, &through_only, PredicatePolicy::STRICT)
            .unwrap();
    assert_eq!(
        non_plated_report.drill_policy.class,
        ViaDrillPolicyClass::NonPlatedMechanicalHole
    );
    assert_eq!(
        non_plated_report.acceptance,
        ViaFabricationAcceptance::Rejected
    );
}

/// Missing drill evidence leaves acceptance unknown. Reject a span outside the stack and
/// invalid layer count, thickness, aspect limit and ring minimum.
#[test]
fn pcb_via_fabrication_policy_reports_unknown_and_invalid_inputs() {
    let missing =
        strict_new!(PcbViaStack; NetId(1), TraceLayer(0), TraceLayer(3), p(0, 0), r(20)).unwrap();
    let policy = ViaFabricationPolicy::through_only(4, r(24), r(3), r(6));
    let missing_report =
        certify_via_fabrication_policy(&missing, &policy, PredicatePolicy::STRICT).unwrap();
    assert_eq!(
        missing_report.aspect_ratio,
        ViaAspectRatioReport::UnknownNoDrill
    );
    assert_eq!(missing_report.acceptance, ViaFabricationAcceptance::Unknown);

    let outside =
        strict_drilled_via!(NetId(1), TraceLayer(0), TraceLayer(4), p(0, 0), r(20), r(4)).unwrap();
    assert_eq!(
        certify_via_fabrication_policy(&outside, &policy, PredicatePolicy::STRICT).unwrap_err(),
        ViaFabricationError::Layer(hyperpath::ViaLayerError::OutsideBoard)
    );
    assert_eq!(
        certify_via_fabrication_policy(
            &missing,
            &ViaFabricationPolicy::through_only(0, r(24), r(3), r(6)),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        ViaFabricationError::Layer(hyperpath::ViaLayerError::EmptyBoard)
    );
    assert_eq!(
        certify_via_fabrication_policy(
            &missing,
            &ViaFabricationPolicy::through_only(4, r(0), r(3), r(6)),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        ViaFabricationError::NonPositiveBoardThickness
    );
    assert_eq!(
        certify_via_fabrication_policy(
            &missing,
            &ViaFabricationPolicy::through_only(4, r(24), r(3), r(0)),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        ViaFabricationError::NonPositiveAspectRatio
    );
    assert_eq!(
        certify_via_fabrication_policy(
            &missing,
            &ViaFabricationPolicy::through_only(4, r(24), r(-1), r(6)),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        ViaFabricationError::NegativeAnnularRing
    );
}

/// The lower pad edge lies five units above the centerline. After accounting for trace
/// width the largest admissible gap is four.
#[test]
fn pcb_trace_rect_pad_clearance_certifies_non_circular_pad_gap() {
    let trace = trace(1, 0, p(0, 0), p(10, 0), 2);
    let pad = strict_new!(PcbRectPad; NetId(2), TraceLayer(0), p(5, 6), r(4), r(2)).unwrap();

    let clear = check_trace_rect_pad_clearance(&trace, &pad, &r(4), PredicatePolicy::STRICT);
    assert_eq!(clear.status, ClearanceStatus::CertifiedClear);

    let violation = check_trace_rect_pad_clearance(&trace, &pad, &r(5), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
}

/// A rectangular pad reaching the trace centerline violates the no-short rule even at
/// zero clearance.
#[test]
fn pcb_trace_rect_pad_clearance_reports_overlap() {
    let trace = trace(1, 0, p(0, 0), p(10, 0), 2);
    let pad = strict_new!(PcbRectPad; NetId(2), TraceLayer(0), p(5, 1), r(4), r(2)).unwrap();

    let report = check_trace_rect_pad_clearance(&trace, &pad, &r(0), PredicatePolicy::STRICT);
    assert_eq!(report.status, ClearanceStatus::NoShortViolation);
}

/// Compare the five-unit gap along the flat side with a three-unit gap at the rounded
/// corner, where the nearest centerline point is a trace endpoint.
#[test]
fn pcb_trace_rounded_rect_pad_clearance_certifies_corner_radius_gap() {
    let trace = trace(1, 0, p(0, 0), p(10, 0), 2);
    let pad =
        strict_new!(PcbRoundedRectPad; NetId(2), TraceLayer(0), p(5, 8), r(6), r(4), r(1)).unwrap();

    let tangent =
        check_trace_rounded_rect_pad_clearance(&trace, &pad, &r(5), PredicatePolicy::STRICT);
    assert_eq!(tangent.status, ClearanceStatus::CertifiedClear);

    let violation =
        check_trace_rounded_rect_pad_clearance(&trace, &pad, &r(6), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);

    // The nearest point on the inner rectangle is (3, 7). The endpoint
    // distance is five, leaving three after subtracting both unit radii.
    let corner = self::trace(1, 0, p(-5, 3), p(0, 3), 2);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let gap = |d| check_trace_rounded_rect_pad_clearance(&corner, &pad, &r(d), policy).status;
        assert_eq!(gap(3), ClearanceStatus::CertifiedClear);
        assert_eq!(gap(4), ClearanceStatus::ClearanceViolation);
    }
}

/// Check copper overlap both under the flat edge and diagonally across the lower-left
/// corner of the rounded pad.
#[test]
fn pcb_trace_rounded_rect_pad_clearance_reports_corner_overlap() {
    let trace = trace(1, 0, p(0, 0), p(10, 0), 2);
    let pad =
        strict_new!(PcbRoundedRectPad; NetId(2), TraceLayer(0), p(5, 2), r(6), r(4), r(1)).unwrap();

    let report =
        check_trace_rounded_rect_pad_clearance(&trace, &pad, &r(0), PredicatePolicy::STRICT);
    assert_eq!(report.status, ClearanceStatus::NoShortViolation);

    // The endpoint (2, 0) is √2 from the corner center (3, 1).
    let corner = self::trace(1, 0, p(-5, 0), p(2, 0), 2);
    assert_eq!(
        check_trace_rounded_rect_pad_clearance(&corner, &pad, &r(0), PredicatePolicy::STRICT)
            .status,
        ClearanceStatus::NoShortViolation
    );
}

/// With zero corner radius the rounded and sharp rectangles give the same status at
/// their exact spacing threshold.
#[test]
fn pcb_rounded_rect_pad_zero_radius_matches_rect_pad_predicate() {
    let trace = trace(1, 0, p(0, 0), p(10, 0), 2);
    let rect = strict_new!(PcbRectPad; NetId(2), TraceLayer(0), p(5, 6), r(4), r(2)).unwrap();
    let rounded =
        strict_new!(PcbRoundedRectPad; NetId(2), TraceLayer(0), p(5, 6), r(4), r(2), r(0)).unwrap();

    let rect_report = check_trace_rect_pad_clearance(&trace, &rect, &r(4), PredicatePolicy::STRICT);
    let rounded_report =
        check_trace_rounded_rect_pad_clearance(&trace, &rounded, &r(4), PredicatePolicy::STRICT);
    assert_eq!(rounded_report.status, rect_report.status);
}

/// A four-unit square with radius-two corners gives the same clearance status as a disk
/// of diameter four.
#[test]
fn pcb_rounded_square_with_half_radius_matches_circular_pad_predicate() {
    let trace = trace(1, 0, p(0, 0), p(10, 0), 2);
    let circular = strict_new!(PcbCircularPad; NetId(2), TraceLayer(0), p(5, 6), r(4)).unwrap();
    let rounded =
        strict_new!(PcbRoundedRectPad; NetId(2), TraceLayer(0), p(5, 6), r(4), r(4), r(2)).unwrap();

    let circular_report =
        check_trace_pad_clearance(&trace, &circular, &r(3), PredicatePolicy::STRICT);
    let rounded_report =
        check_trace_rounded_rect_pad_clearance(&trace, &rounded, &r(3), PredicatePolicy::STRICT);
    assert_eq!(rounded_report.status, circular_report.status);
}

/// Reject both a negative corner radius and a radius exceeding half the shorter side.
#[test]
fn pcb_rounded_rect_pad_rejects_invalid_radius() {
    let negative =
        strict_new!(PcbRoundedRectPad; NetId(1), TraceLayer(0), p(0, 0), r(4), r(2), r(-1))
            .expect_err("negative rounded rectangular pad radius must be rejected");
    assert_eq!(negative, RectPadError::Invalid(RectPadCheck::CornerRadius));

    let too_large =
        strict_new!(PcbRoundedRectPad; NetId(1), TraceLayer(0), p(0, 0), r(4), r(2), r(2))
            .expect_err("radius larger than half of a pad extent must be rejected");
    assert_eq!(
        too_large,
        RectPadError::Invalid(RectPadCheck::CornerFitsHeight)
    );
}

/// Two parallel spines eight units apart leave six units after subtracting both radii.
/// Check the threshold and a stricter rule.
#[test]
fn pcb_trace_obround_pad_clearance_certifies_general_spine_gap() {
    let trace = trace(1, 0, p(0, 8), p(10, 8), 2);
    let pad = strict_new!(PcbObroundPad;
        NetId(2),
        TraceLayer(0),
        strict_segment!(p(0, 0), p(10, 0)),
        r(2),
    )
    .unwrap();

    let tangent = check_trace_obround_pad_clearance(&trace, &pad, &r(6), PredicatePolicy::STRICT);
    assert_eq!(tangent.status, ClearanceStatus::CertifiedClear);

    let violation = check_trace_obround_pad_clearance(&trace, &pad, &r(7), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
}

/// A vertical spine and a diagonal spine each cross the horizontal trace. Both must
/// report a short.
#[test]
fn pcb_trace_obround_pad_clearance_reports_diagonal_spine_overlap() {
    let trace = trace(1, 0, p(0, 0), p(10, 0), 2);
    let pad = strict_new!(PcbObroundPad;
        NetId(2),
        TraceLayer(0),
        strict_segment!(p(5, -5), p(5, 5)),
        r(2),
    )
    .unwrap();

    let report = check_trace_obround_pad_clearance(&trace, &pad, &r(0), PredicatePolicy::STRICT);
    assert_eq!(report.status, ClearanceStatus::NoShortViolation);

    let diagonal = strict_new!(PcbObroundPad;
        NetId(2), TraceLayer(0), strict_segment!(p(0, -5), p(10, 5)), r(2)
    )
    .unwrap();
    assert_eq!(
        check_trace_obround_pad_clearance(&trace, &diagonal, &r(0), PredicatePolicy::STRICT).status,
        ClearanceStatus::NoShortViolation
    );
}

/// A point spine yields a circular footprint. Verify the degeneracy fact and compare
/// clearance at the three-unit boundary.
#[test]
fn pcb_degenerate_obround_pad_matches_circular_pad_predicate() {
    let trace = trace(1, 0, p(0, 6), p(10, 6), 2);
    let circular = strict_new!(PcbCircularPad; NetId(2), TraceLayer(0), p(5, 0), r(4)).unwrap();
    let obround = strict_new!(PcbObroundPad;
        NetId(2),
        TraceLayer(0),
        strict_segment!(p(5, 0), p(5, 0)),
        r(4),
    )
    .unwrap();

    assert_eq!(obround.facts().degenerate_spine, Some(true));
    assert_eq!(
        check_trace_obround_pad_clearance(&trace, &obround, &r(3), PredicatePolicy::STRICT).status,
        check_trace_pad_clearance(&trace, &circular, &r(3), PredicatePolicy::STRICT).status
    );
}

/// Even a valid spine cannot admit a negative sweep diameter.
#[test]
fn pcb_obround_pad_rejects_negative_diameter() {
    let error = strict_new!(PcbObroundPad;
        NetId(2),
        TraceLayer(0),
        strict_segment!(p(0, 0), p(1, 0)),
        r(-1),
    )
    .expect_err("negative obround pad diameter must be rejected");
    assert_eq!(error, hyperpath::DimensionError::Negative);
}

/// Preserve a clockwise diamond. Distinguish insufficient vertices, collinearity and a
/// concave turn.
#[test]
fn pcb_convex_pad_validates_strict_convexity() {
    let diamond = strict_new!(PcbConvexPad;
        NetId(2),
        TraceLayer(0),
        vec![p(0, 5), p(5, 0), p(0, -5), p(-5, 0)],
    )
    .unwrap();
    assert_eq!(diamond.orientation(), BoardContourOrientation::Clockwise);
    assert_eq!(diamond.vertices().len(), 4);

    let too_few = strict_new!(PcbConvexPad; NetId(2), TraceLayer(0), vec![p(0, 0), p(1, 0)])
        .expect_err("two vertices cannot define a convex pad");
    assert_eq!(too_few, BoardContourError::TooFewVertices);

    let collinear =
        strict_new!(PcbConvexPad; NetId(2), TraceLayer(0), vec![p(0, 0), p(1, 0), p(2, 0)])
            .expect_err("zero-area pad must be rejected");
    assert_eq!(collinear, BoardContourError::DegenerateArea);

    let nonconvex = strict_new!(PcbConvexPad;
        NetId(2),
        TraceLayer(0),
        vec![p(0, 0), p(4, 0), p(1, 1), p(0, 4)],
    )
    .expect_err("concave pad must be rejected");
    assert_eq!(nonconvex, BoardContourError::NonConvex);
}

/// The top vertex of the diamond is five units from the trace axis. Its clearance after
/// the sweep is four.
#[test]
fn pcb_trace_convex_pad_clearance_certifies_polygon_gap() {
    let trace = trace(1, 0, p(-2, 10), p(2, 10), 2);
    let pad = strict_new!(PcbConvexPad;
        NetId(2),
        TraceLayer(0),
        vec![p(0, 5), p(5, 0), p(0, -5), p(-5, 0)],
    )
    .unwrap();

    let tangent = check_trace_convex_pad_clearance(&trace, &pad, &r(4), PredicatePolicy::STRICT);
    assert_eq!(tangent.status, ClearanceStatus::CertifiedClear);

    let violation = check_trace_convex_pad_clearance(&trace, &pad, &r(5), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
}

/// A trace through the diamond shorts across nets. The same crossing on the pad's own
/// net is exempt.
#[test]
fn pcb_trace_convex_pad_clearance_reports_overlap_and_not_applicable() {
    let crossing_trace = trace(1, 0, p(-10, 0), p(10, 0), 2);
    let same_net = trace(2, 0, p(-10, 0), p(10, 0), 2);
    let pad = strict_new!(PcbConvexPad;
        NetId(2),
        TraceLayer(0),
        vec![p(0, 5), p(5, 0), p(0, -5), p(-5, 0)],
    )
    .unwrap();

    let report =
        check_trace_convex_pad_clearance(&crossing_trace, &pad, &r(0), PredicatePolicy::STRICT);
    assert_eq!(report.status, ClearanceStatus::NoShortViolation);

    let skipped = check_trace_convex_pad_clearance(&same_net, &pad, &r(0), PredicatePolicy::STRICT);
    assert_eq!(skipped.status, ClearanceStatus::NotApplicable);
}

/// Retain the six rational corners and counterclockwise winding of an L-shaped pad.
/// Reject diagonal and self-crossing edges separately.
#[test]
fn pcb_orthogonal_pad_validates_nonconvex_simple_footprints() {
    let pad = strict_new!(PcbOrthogonalPad;
        NetId(2),
        TraceLayer(0),
        vec![p(0, 0), p(6, 0), p(6, 2), p(2, 2), p(2, 6), p(0, 6)],
    )
    .unwrap();
    assert_eq!(pad.vertices().len(), 6);
    assert_eq!(pad.orientation(), BoardContourOrientation::CounterClockwise);
    assert!(pad.facts().exact.all_exact_rational);

    let diagonal = strict_new!(PcbOrthogonalPad;
        NetId(2),
        TraceLayer(0),
        vec![p(0, 0), p(4, 2), p(4, 4), p(0, 4)],
    )
    .expect_err("diagonal orthogonal pad edge must be rejected");
    assert_eq!(diagonal, BoardContourError::NonOrthogonal);

    let bowtie = strict_new!(PcbOrthogonalPad;
        NetId(2),
        TraceLayer(0),
        vec![
            p(0, 0),
            p(4, 0),
            p(4, 4),
            p(2, 4),
            p(2, -1),
            p(1, -1),
            p(1, 4),
            p(0, 4),
        ],
    )
    .expect_err("self-intersecting orthogonal pad must be rejected");
    assert_eq!(bowtie, BoardContourError::SelfIntersecting);
}

/// Distinguish copper in the lower leg from free space in the notch, insufficient
/// spacing to its wall and a same-net exemption.
#[test]
fn pcb_trace_orthogonal_pad_clearance_handles_nonconvex_notches_exactly() {
    let pad = strict_new!(PcbOrthogonalPad;
        NetId(2),
        TraceLayer(0),
        vec![p(0, 0), p(6, 0), p(6, 2), p(2, 2), p(2, 6), p(0, 6)],
    )
    .unwrap();
    let through_copper = trace(1, 0, p(1, 1), p(5, 1), 1);
    let through_notch = trace(1, 0, p(3, 4), p(6, 4), 1);
    let near_notch_wall = trace(1, 0, p(3, 3), p(6, 3), 1);

    assert_eq!(
        check_trace_orthogonal_pad_clearance(&through_copper, &pad, &r(0), PredicatePolicy::STRICT)
            .status,
        ClearanceStatus::NoShortViolation
    );
    assert_eq!(
        check_trace_orthogonal_pad_clearance(&through_notch, &pad, &r(0), PredicatePolicy::STRICT)
            .status,
        ClearanceStatus::CertifiedClear
    );
    assert_eq!(
        check_trace_orthogonal_pad_clearance(
            &near_notch_wall,
            &pad,
            &r(2),
            PredicatePolicy::STRICT
        )
        .status,
        ClearanceStatus::ClearanceViolation
    );

    let same_net = trace(2, 0, p(1, 1), p(5, 1), 1);
    assert_eq!(
        check_trace_orthogonal_pad_clearance(&same_net, &pad, &r(0), PredicatePolicy::STRICT)
            .status,
        ClearanceStatus::NotApplicable
    );
}

/// Reject negative width before deriving the rectangular copper bounds.
#[test]
fn pcb_rect_pad_rejects_negative_extent() {
    let error = strict_new!(PcbRectPad; NetId(1), TraceLayer(0), p(0, 0), r(-1), r(1))
        .expect_err("negative rectangular pad width must be rejected");
    assert_eq!(error, RectPadError::Invalid(RectPadCheck::Width));
}

/// A quarter turn swaps the effective dimensions of an eight-by-two pad while retaining
/// the supplied rotation.
#[test]
fn pcb_cardinal_rect_pad_swaps_effective_extents_exactly() {
    let pad = strict_new!(PcbCardinalRectPad;
        NetId(2),
        TraceLayer(0),
        p(5, 6),
        r(8),
        r(2),
        CardinalRotation::Deg90,
    )
    .unwrap();
    let effective = pad.effective_rect(PredicatePolicy::STRICT).unwrap();

    assert_eq!(effective.width(), &r(2));
    assert_eq!(effective.height(), &r(8));
    assert_eq!(pad.rotation(), CardinalRotation::Deg90);
}

/// Turning the long side toward the trace reduces the available gap from six to three,
/// crossing the required four-unit threshold. Check a diagonal trace against the rotated
/// corner too.
#[test]
fn pcb_trace_cardinal_rect_pad_clearance_uses_rotated_extents() {
    let trace = trace(1, 0, p(0, 0), p(10, 0), 2);
    let wide_horizontal = strict_new!(PcbCardinalRectPad;
        NetId(2),
        TraceLayer(0),
        p(5, 8),
        r(8),
        r(2),
        CardinalRotation::Deg0,
    )
    .unwrap();
    let wide_vertical = strict_new!(PcbCardinalRectPad;
        NetId(2),
        TraceLayer(0),
        p(5, 8),
        r(8),
        r(2),
        CardinalRotation::Deg90,
    )
    .unwrap();

    assert_eq!(
        check_trace_cardinal_rect_pad_clearance(
            &trace,
            &wide_horizontal,
            &r(4),
            PredicatePolicy::STRICT
        )
        .status,
        ClearanceStatus::CertifiedClear
    );
    assert_eq!(
        check_trace_cardinal_rect_pad_clearance(
            &trace,
            &wide_vertical,
            &r(4),
            PredicatePolicy::STRICT
        )
        .status,
        ClearanceStatus::ClearanceViolation
    );

    // The closest rotated corner (3, 7) has squared distance eight
    // from y = x. A width-two trace leaves between one and two units.
    let diagonal = self::trace(1, 0, p(0, 0), p(10, 10), 2);
    let turned = strict_new!(PcbCardinalRectPad;
        NetId(2), TraceLayer(0), p(2, 9), r(4), r(2), CardinalRotation::Deg90
    )
    .unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let gap =
            |d| check_trace_cardinal_rect_pad_clearance(&diagonal, &turned, &r(d), policy).status;
        assert_eq!(gap(1), ClearanceStatus::CertifiedClear);
        assert_eq!(gap(2), ClearanceStatus::ClearanceViolation);
    }
}

/// A negative height is invalid even with the identity rotation.
#[test]
fn pcb_cardinal_rect_pad_rejects_negative_extent() {
    let error = strict_new!(PcbCardinalRectPad;
        NetId(1),
        TraceLayer(0),
        p(0, 0),
        r(1),
        r(-1),
        CardinalRotation::Deg0,
    )
    .expect_err("negative cardinal rectangular pad height must be rejected");

    assert_eq!(error, RectPadError::Invalid(RectPadCheck::Height));
}

/// The local x axis (3/5, 4/5) has unit squared length and determines a counterclockwise
/// perpendicular local y axis.
#[test]
fn pcb_oriented_rect_pad_accepts_exact_pythagorean_axis() {
    let pad = PcbOrientedRectPad::new(
        NetId(2),
        TraceLayer(0),
        p(0, 0),
        r(10),
        r(4),
        Point2::new(rq(3, 5), rq(4, 5)),
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(pad.local_x(), &Point2::new(rq(3, 5), rq(4, 5)));
    assert_eq!(pad.local_y(), Point2::new(rq(-4, 5), rq(3, 5)));
    assert_eq!(pad.facts().local_x_length_squared, r(1));
}

/// Reject an unnormalized diagonal direction separately from a negative width in an
/// otherwise valid frame.
#[test]
fn pcb_oriented_rect_pad_rejects_non_unit_axis_and_negative_extent() {
    let non_unit = PcbOrientedRectPad::new(
        NetId(2),
        TraceLayer(0),
        p(0, 0),
        r(10),
        r(4),
        Point2::new(r(1), r(1)),
        PredicatePolicy::STRICT,
    )
    .expect_err("non-unit orientation must not be normalized silently");
    assert_eq!(non_unit, RectPadError::Invalid(RectPadCheck::UnitAxis));

    let negative = PcbOrientedRectPad::new(
        NetId(2),
        TraceLayer(0),
        p(0, 0),
        r(-10),
        r(4),
        Point2::new(r(1), r(0)),
        PredicatePolicy::STRICT,
    )
    .expect_err("negative oriented pad width must be rejected");
    assert_eq!(negative, RectPadError::Invalid(RectPadCheck::Width));
}

/// In the pad frame the trace lies at y = 7. Subtracting half the pad height and half
/// the trace width leaves clearance four.
#[test]
fn pcb_trace_oriented_rect_pad_clearance_certifies_rotated_gap() {
    let pad = PcbOrientedRectPad::new(
        NetId(2),
        TraceLayer(0),
        p(0, 0),
        r(10),
        r(4),
        Point2::new(rq(3, 5), rq(4, 5)),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let trace = strict_new!(PcbTrace;
        NetId(1),
        TraceLayer(0),
        strict_new!(SweptLineSegment;
            strict_segment!(pq(-58, 5, -19, 5), pq(2, 5, 61, 5)),
            r(2),
        )
        .unwrap(),
    );

    let tangent =
        check_trace_oriented_rect_pad_clearance(&trace, &pad, &r(4), PredicatePolicy::STRICT);
    assert_eq!(tangent.status, ClearanceStatus::CertifiedClear);

    let violation =
        check_trace_oriented_rect_pad_clearance(&trace, &pad, &r(5), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
}

/// A centerline on the rotated pad edge produces copper overlap despite zero requested
/// spacing.
#[test]
fn pcb_trace_oriented_rect_pad_clearance_reports_rotated_overlap() {
    let pad = PcbOrientedRectPad::new(
        NetId(2),
        TraceLayer(0),
        p(0, 0),
        r(10),
        r(4),
        Point2::new(rq(3, 5), rq(4, 5)),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let trace = strict_new!(PcbTrace;
        NetId(1),
        TraceLayer(0),
        strict_new!(SweptLineSegment;
            strict_segment!(pq(-38, 5, -34, 5), pq(22, 5, 46, 5)),
            r(2),
        )
        .unwrap(),
    );

    let report =
        check_trace_oriented_rect_pad_clearance(&trace, &pad, &r(0), PredicatePolicy::STRICT);
    assert_eq!(report.status, ClearanceStatus::NoShortViolation);
}

/// Retain rational opposite corners and distinguish reversed horizontal and vertical
/// bounds.
#[test]
fn pcb_board_outline_rejects_reversed_bounds() {
    use hyperpath::BoardBoundsError;

    let board = strict_new!(PcbBoardOutline; p(0, 0), p(20, 10)).unwrap();

    assert_eq!(board.min(), &p(0, 0));
    assert_eq!(board.max(), &p(20, 10));
    assert!(board.exact_facts().all_exact_rational);
    assert_eq!(
        strict_new!(PcbBoardOutline; p(10, 0), p(0, 10)).unwrap_err(),
        BoardBoundsError::Reversed(Axis::X)
    );
    assert_eq!(
        strict_new!(PcbBoardOutline; p(0, 10), p(10, 0)).unwrap_err(),
        BoardBoundsError::Reversed(Axis::Y)
    );
}

/// The slanted board has four rational vertices and counterclockwise orientation. Reject
/// short, flat and concave contours.
#[test]
fn pcb_convex_board_outline_validates_orientation_and_convexity() {
    let board =
        strict_new!(PcbConvexBoardOutline; vec![p(0, 0), p(20, 0), p(25, 10), p(0, 10)]).unwrap();

    assert_eq!(board.vertices().len(), 4);
    assert_eq!(
        board.orientation(),
        BoardContourOrientation::CounterClockwise
    );
    assert!(board.exact_facts().all_exact_rational);
    assert_eq!(
        strict_new!(PcbConvexBoardOutline; vec![p(0, 0), p(1, 0)]).unwrap_err(),
        BoardContourError::TooFewVertices
    );
    assert_eq!(
        strict_new!(PcbConvexBoardOutline; vec![p(0, 0), p(1, 0), p(2, 0)]).unwrap_err(),
        BoardContourError::DegenerateArea
    );
    assert_eq!(
        strict_new!(PcbConvexBoardOutline; vec![p(0, 0), p(2, 0), p(1, 1), p(2, 2), p(0, 2)])
            .unwrap_err(),
        BoardContourError::NonConvex
    );
}

/// Retain an eight-vertex notched board with rational coordinates. Reject a diagonal and
/// a crossing with distinct contour errors.
#[test]
fn pcb_orthogonal_board_outline_validates_nonconvex_simple_contours() {
    let board = strict_new!(PcbOrthogonalBoardOutline; vec![
        p(0, 0),
        p(20, 0),
        p(20, 10),
        p(12, 10),
        p(12, 4),
        p(8, 4),
        p(8, 10),
        p(0, 10),
    ])
    .unwrap();

    assert_eq!(board.vertices().len(), 8);
    assert_eq!(
        board.orientation(),
        BoardContourOrientation::CounterClockwise
    );
    assert!(board.exact_facts().all_exact_rational);
    assert_eq!(
        strict_new!(PcbOrthogonalBoardOutline; vec![p(0, 0), p(2, 0), p(3, 1), p(0, 1)])
            .unwrap_err(),
        BoardContourError::NonOrthogonal
    );
    assert_eq!(
        strict_new!(PcbOrthogonalBoardOutline; vec![
            p(0, 0),
            p(4, 0),
            p(4, 4),
            p(2, 4),
            p(2, -1),
            p(0, -1),
        ])
        .unwrap_err(),
        BoardContourError::SelfIntersecting
    );
}

/// A central trace fits the slanted board. Reject insufficient bottom clearance and a
/// zero-width segment extending past the sloping boundary.
#[test]
fn pcb_trace_convex_board_clearance_certifies_slanted_edge_gap() {
    let board =
        strict_new!(PcbConvexBoardOutline; vec![p(0, 0), p(20, 0), p(25, 10), p(0, 10)]).unwrap();
    let centered = trace(1, 0, p(5, 5), p(10, 5), 2);
    let near_bottom = trace(1, 0, p(5, 1), p(10, 1), 2);
    let outside_slant = trace(1, 0, p(24, 9), p(25, 9), 0);

    assert_eq!(
        check_trace_convex_board_clearance(&centered, &board, &r(1), PredicatePolicy::STRICT)
            .status,
        ClearanceStatus::CertifiedClear
    );
    assert_eq!(
        check_trace_convex_board_clearance(&near_bottom, &board, &r(1), PredicatePolicy::STRICT)
            .status,
        ClearanceStatus::ClearanceViolation
    );
    assert_eq!(
        check_trace_convex_board_clearance(&outside_slant, &board, &r(0), PredicatePolicy::STRICT)
            .status,
        ClearanceStatus::ClearanceViolation
    );
}

/// Check clearance below a notch. Reject a nearby wide trace, a crossing with both ends
/// inside and a segment entirely in the cutout.
#[test]
fn pcb_trace_orthogonal_board_clearance_handles_nonconvex_notches_exactly() {
    let board = strict_new!(PcbOrthogonalBoardOutline; vec![
        p(0, 0),
        p(20, 0),
        p(20, 10),
        p(12, 10),
        p(12, 4),
        p(8, 4),
        p(8, 10),
        p(0, 10),
    ])
    .unwrap();
    let clear = trace(1, 0, p(2, 2), p(18, 2), 2);
    let near_notch = trace(1, 0, p(6, 5), p(7, 5), 2);
    let crossing_notch = trace(1, 0, p(6, 5), p(14, 5), 0);
    let outside_notch = trace(1, 0, p(9, 6), p(11, 6), 0);

    assert_eq!(
        check_trace_orthogonal_board_clearance(&clear, &board, &r(1), PredicatePolicy::STRICT)
            .status,
        ClearanceStatus::CertifiedClear
    );
    assert_eq!(
        check_trace_orthogonal_board_clearance(&near_notch, &board, &r(1), PredicatePolicy::STRICT)
            .status,
        ClearanceStatus::ClearanceViolation
    );
    assert_eq!(
        check_trace_orthogonal_board_clearance(
            &crossing_notch,
            &board,
            &r(0),
            PredicatePolicy::STRICT
        )
        .status,
        ClearanceStatus::ClearanceViolation
    );
    assert_eq!(
        check_trace_orthogonal_board_clearance(
            &outside_notch,
            &board,
            &r(0),
            PredicatePolicy::STRICT
        )
        .status,
        ClearanceStatus::ClearanceViolation
    );
}

/// Retain signed axis gaps of three, one and minus one while distinguishing sufficient
/// space, copper at the edge and a centerline outside.
#[test]
fn pcb_trace_board_clearance_certifies_inside_gap_and_edge_violation() {
    let board = strict_new!(PcbBoardOutline; p(0, 0), p(20, 10)).unwrap();
    let centered = trace(1, 0, p(3, 5), p(17, 5), 2);
    let near_edge = trace(1, 0, p(1, 5), p(17, 5), 2);
    let outside = trace(1, 0, p(-1, 5), p(17, 5), 2);

    let clear = check_trace_board_clearance(&centered, &board, &r(2), PredicatePolicy::STRICT);
    assert_eq!(clear.status, ClearanceStatus::CertifiedClear);
    assert_eq!(clear.axis_gap, Some(r(3)));

    let violation = check_trace_board_clearance(&near_edge, &board, &r(1), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
    assert_eq!(violation.axis_gap, Some(r(1)));

    let outside_report =
        check_trace_board_clearance(&outside, &board, &r(0), PredicatePolicy::STRICT);
    assert_eq!(outside_report.status, ClearanceStatus::ClearanceViolation);
    assert_eq!(outside_report.axis_gap, Some(r(-1)));
}

/// Reject a negative board radius before testing trace or pad containment.
#[test]
fn pcb_circular_board_outline_rejects_negative_radius() {
    let error = strict_new!(PcbCircularBoardOutline; p(0, 0), r(-1))
        .expect_err("negative circular board radius must be rejected");
    assert_eq!(error, hyperpath::DimensionError::Negative);
}

/// Both diagonal endpoints lie at radius five. A width-two trace inside radius ten
/// leaves exactly four units of clearance.
#[test]
fn pcb_trace_circular_board_clearance_certifies_diagonal_endpoint_radius() {
    let board = strict_new!(PcbCircularBoardOutline; p(0, 0), r(10)).unwrap();
    let trace = trace(1, 0, p(-3, -4), p(3, 4), 2);

    let tangent =
        check_trace_circular_board_clearance(&trace, &board, &r(4), PredicatePolicy::STRICT);
    assert_eq!(tangent.status, ClearanceStatus::CertifiedClear);

    let violation =
        check_trace_circular_board_clearance(&trace, &board, &r(5), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
}

/// A point trace of radius four exceeds a radius-three board. Squaring the negative
/// allowance must never admit it.
#[test]
fn pcb_trace_circular_board_clearance_rejects_impossible_allowance_before_squaring() {
    let board = strict_new!(PcbCircularBoardOutline; p(0, 0), r(3)).unwrap();
    let trace = trace(1, 0, p(0, 0), p(0, 0), 8);

    let report =
        check_trace_circular_board_clearance(&trace, &board, &r(0), PredicatePolicy::STRICT);
    assert_eq!(report.status, ClearanceStatus::ClearanceViolation);
}

/// A pad centered five units from the disk center leaves clearance three after
/// subtracting its radius. The predicate omits a numeric gap.
#[test]
fn pcb_circular_pad_circular_board_clearance_uses_exact_center_radius_sum() {
    let board = strict_new!(PcbCircularBoardOutline; p(0, 0), r(10)).unwrap();
    let pad = strict_new!(PcbCircularPad; NetId(1), TraceLayer(0), p(3, 4), r(4)).unwrap();

    let tangent =
        check_circular_pad_circular_board_clearance(&pad, &board, &r(3), PredicatePolicy::STRICT);
    assert_eq!(tangent.status, ClearanceStatus::CertifiedClear);
    assert_eq!(tangent.copper_gap, None);

    let violation =
        check_circular_pad_circular_board_clearance(&pad, &board, &r(4), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
}

/// Reject a negative diameter. A positive capsule retains both spine endpoints, its
/// diameter and rational nondegeneracy facts.
#[test]
fn pcb_obround_board_outline_rejects_negative_diameter_and_retains_facts() {
    let spine = strict_segment!(p(0, 0), p(20, 0));
    let error = strict_new!(PcbObroundBoardOutline; spine.clone(), r(-1))
        .expect_err("negative obround board diameter must be rejected");
    assert_eq!(error, hyperpath::DimensionError::Negative);

    let board = strict_new!(PcbObroundBoardOutline; spine, r(10)).unwrap();
    assert_eq!(board.spine().start(), &p(0, 0));
    assert_eq!(board.spine().end(), &p(20, 0));
    assert_eq!(board.diameter(), &r(10));
    assert!(board.facts().exact.all_exact_rational);
    assert_eq!(board.facts().degenerate_spine, Some(false));
}

/// Erode the capsule by the required gap and trace radius. Check equality along the side
/// and at both caps, then exceed the side allowance.
#[test]
fn pcb_trace_obround_board_clearance_uses_exact_capsule_erosion() {
    let board =
        strict_new!(PcbObroundBoardOutline; strict_segment!(p(0, 0), p(20, 0)), r(10)).unwrap();
    let centered = trace(1, 0, p(2, 1), p(18, 1), 2);
    let cap_inside = trace(1, 0, p(-2, 0), p(22, 0), 0);
    let outside_side = trace(1, 0, p(2, 2), p(18, 2), 2);

    let tangent =
        check_trace_obround_board_clearance(&centered, &board, &r(3), PredicatePolicy::STRICT);
    assert_eq!(tangent.status, ClearanceStatus::CertifiedClear);
    assert_eq!(tangent.axis_gap, None);

    let cap_tangent =
        check_trace_obround_board_clearance(&cap_inside, &board, &r(3), PredicatePolicy::STRICT);
    assert_eq!(cap_tangent.status, ClearanceStatus::CertifiedClear);

    let violation =
        check_trace_obround_board_clearance(&outside_side, &board, &r(3), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
}

/// A point trace wider than the capsule fails even on the spine. The available radius is
/// negative before squaring.
#[test]
fn pcb_obround_board_rejects_impossible_allowance_before_squaring() {
    let board =
        strict_new!(PcbObroundBoardOutline; strict_segment!(p(0, 0), p(20, 0)), r(4)).unwrap();
    let trace = trace(1, 0, p(10, 0), p(10, 0), 6);

    let report =
        check_trace_obround_board_clearance(&trace, &board, &r(0), PredicatePolicy::STRICT);
    assert_eq!(report.status, ClearanceStatus::ClearanceViolation);
}

/// A pad one unit in radius touches the capsule side four units from the spine. Only
/// zero clearance passes and the gap remains absent.
#[test]
fn pcb_circular_pad_obround_board_clearance_uses_exact_center_to_spine_distance() {
    let board =
        strict_new!(PcbObroundBoardOutline; strict_segment!(p(0, 0), p(20, 0)), r(10)).unwrap();
    let pad = strict_new!(PcbCircularPad; NetId(1), TraceLayer(0), p(10, 4), r(2)).unwrap();

    let tangent =
        check_circular_pad_obround_board_clearance(&pad, &board, &r(0), PredicatePolicy::STRICT);
    assert_eq!(tangent.status, ClearanceStatus::CertifiedClear);
    assert_eq!(tangent.copper_gap, None);

    let violation =
        check_circular_pad_obround_board_clearance(&pad, &board, &r(1), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
}

/// Collapsing a capsule spine to a point must agree with a disk at the exact pad
/// clearance and one unit beyond it.
#[test]
fn degenerate_obround_board_matches_circular_board_for_exact_pad_clearance() {
    let obround =
        strict_new!(PcbObroundBoardOutline; strict_segment!(p(0, 0), p(0, 0)), r(20)).unwrap();
    let circular = strict_new!(PcbCircularBoardOutline; p(0, 0), r(10)).unwrap();
    let pad = strict_new!(PcbCircularPad; NetId(1), TraceLayer(0), p(3, 4), r(4)).unwrap();

    assert_eq!(obround.facts().degenerate_spine, Some(true));
    assert_eq!(
        check_circular_pad_obround_board_clearance(&pad, &obround, &r(3), PredicatePolicy::STRICT,)
            .status,
        check_circular_pad_circular_board_clearance(
            &pad,
            &circular,
            &r(3),
            PredicatePolicy::STRICT,
        )
        .status
    );
    assert_eq!(
        check_circular_pad_obround_board_clearance(&pad, &obround, &r(4), PredicatePolicy::STRICT,)
            .status,
        check_circular_pad_circular_board_clearance(
            &pad,
            &circular,
            &r(4),
            PredicatePolicy::STRICT,
        )
        .status
    );
}

/// Compare the drill radius against the center's signed edge gap. A missing drill leaves
/// the gap absent and sets the missing-data flag.
#[test]
fn pcb_via_drill_board_clearance_certifies_edge_gap_and_missing_drill() {
    let board = strict_new!(PcbBoardOutline; p(0, 0), p(20, 10)).unwrap();
    let centered =
        strict_drilled_via!(NetId(1), TraceLayer(0), TraceLayer(2), p(10, 5), r(8), r(2)).unwrap();
    let near_edge =
        strict_drilled_via!(NetId(1), TraceLayer(0), TraceLayer(2), p(2, 5), r(8), r(2)).unwrap();
    let no_drill =
        strict_new!(PcbViaStack; NetId(1), TraceLayer(0), TraceLayer(2), p(10, 5), r(8)).unwrap();

    assert_eq!(
        check_via_drill_board_clearance(&centered, &board, &r(3), PredicatePolicy::STRICT),
        DrillBoardClearanceReport {
            status: ClearanceStatus::CertifiedClear,
            axis_gap: Some(r(5)),
            missing_drill: false,
        }
    );
    assert_eq!(
        check_via_drill_board_clearance(&near_edge, &board, &r(2), PredicatePolicy::STRICT),
        DrillBoardClearanceReport {
            status: ClearanceStatus::ClearanceViolation,
            axis_gap: Some(r(2)),
            missing_drill: false,
        }
    );
    assert_eq!(
        check_via_drill_board_clearance(&no_drill, &board, &r(1), PredicatePolicy::STRICT),
        DrillBoardClearanceReport {
            status: ClearanceStatus::Unknown,
            axis_gap: None,
            missing_drill: true,
        }
    );
}

/// An exterior drill center reports a negative gap and a violation while retaining
/// evidence that the drill exists.
#[test]
fn pcb_via_drill_board_clearance_reports_outside_board() {
    let board = strict_new!(PcbBoardOutline; p(0, 0), p(20, 10)).unwrap();
    let outside =
        strict_drilled_via!(NetId(1), TraceLayer(0), TraceLayer(2), p(-1, 5), r(8), r(2)).unwrap();

    let report = check_via_drill_board_clearance(&outside, &board, &r(0), PredicatePolicy::STRICT);
    assert_eq!(report.status, ClearanceStatus::ClearanceViolation);
    assert_eq!(report.axis_gap, Some(r(-1)));
    assert!(!report.missing_drill);
}

/// Subtract the pad radius from the center gap to distinguish a three-unit fit, a
/// one-unit shortfall against two and overhanging copper.
#[test]
fn pcb_circular_pad_board_clearance_certifies_edge_gap() {
    let board = strict_new!(PcbBoardOutline; p(0, 0), p(20, 10)).unwrap();
    let centered = strict_new!(PcbCircularPad; NetId(1), TraceLayer(0), p(10, 5), r(4)).unwrap();
    let near_edge = strict_new!(PcbCircularPad; NetId(1), TraceLayer(0), p(3, 5), r(4)).unwrap();
    let outside = strict_new!(PcbCircularPad; NetId(1), TraceLayer(0), p(1, 5), r(4)).unwrap();

    let clear =
        check_circular_pad_board_clearance(&centered, &board, &r(3), PredicatePolicy::STRICT);
    assert_eq!(clear.status, ClearanceStatus::CertifiedClear);
    assert_eq!(clear.copper_gap, Some(r(3)));

    let violation =
        check_circular_pad_board_clearance(&near_edge, &board, &r(2), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
    assert_eq!(violation.copper_gap, Some(r(1)));

    let outside_report =
        check_circular_pad_board_clearance(&outside, &board, &r(0), PredicatePolicy::STRICT);
    assert_eq!(outside_report.status, ClearanceStatus::ClearanceViolation);
    assert_eq!(outside_report.copper_gap, Some(r(-1)));
}

/// Use both half-extents. The centered rectangle has gap four and the translated one has
/// gap one.
#[test]
fn pcb_rect_pad_board_clearance_uses_copper_edges() {
    let board = strict_new!(PcbBoardOutline; p(0, 0), p(20, 10)).unwrap();
    let centered = strict_new!(PcbRectPad; NetId(1), TraceLayer(0), p(10, 5), r(4), r(2)).unwrap();
    let near_edge = strict_new!(PcbRectPad; NetId(1), TraceLayer(0), p(3, 5), r(4), r(2)).unwrap();

    let clear = check_rect_pad_board_clearance(&centered, &board, &r(4), PredicatePolicy::STRICT);
    assert_eq!(clear.status, ClearanceStatus::CertifiedClear);
    assert_eq!(clear.copper_gap, Some(r(4)));

    let violation =
        check_rect_pad_board_clearance(&near_edge, &board, &r(2), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
    assert_eq!(violation.copper_gap, Some(r(1)));
}

/// Rounding the corners preserves the outer extrema. Check the four-unit and one-unit
/// gaps on a rectangular board.
#[test]
fn pcb_rounded_rect_pad_board_clearance_uses_outer_copper_bounds() {
    let board = strict_new!(PcbBoardOutline; p(0, 0), p(20, 10)).unwrap();
    let centered =
        strict_new!(PcbRoundedRectPad; NetId(1), TraceLayer(0), p(10, 5), r(4), r(2), r(1))
            .unwrap();
    let near_edge =
        strict_new!(PcbRoundedRectPad; NetId(1), TraceLayer(0), p(3, 5), r(4), r(2), r(1)).unwrap();

    let clear =
        check_rounded_rect_pad_board_clearance(&centered, &board, &r(4), PredicatePolicy::STRICT);
    assert_eq!(clear.status, ClearanceStatus::CertifiedClear);
    assert_eq!(clear.copper_gap, Some(r(4)));

    let violation =
        check_rounded_rect_pad_board_clearance(&near_edge, &board, &r(2), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
    assert_eq!(violation.copper_gap, Some(r(1)));
}

/// The end caps extend two units beyond the spine, leaving a two-unit minimum gap at the
/// vertical edges.
#[test]
fn pcb_obround_pad_board_clearance_uses_spine_extrema_plus_radius() {
    let board = strict_new!(PcbBoardOutline; p(0, 0), p(20, 10)).unwrap();
    let pad = strict_new!(PcbObroundPad;
        NetId(1),
        TraceLayer(0),
        strict_segment!(p(4, 5), p(16, 5)),
        r(4),
    )
    .unwrap();

    let clear = check_obround_pad_board_clearance(&pad, &board, &r(2), PredicatePolicy::STRICT);
    assert_eq!(clear.status, ClearanceStatus::CertifiedClear);
    assert_eq!(clear.copper_gap, Some(r(2)));

    let violation = check_obround_pad_board_clearance(&pad, &board, &r(3), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
    assert_eq!(violation.copper_gap, Some(r(2)));
}

/// All four extreme vertices of a centered diamond lie five units from their nearest
/// board edges.
#[test]
fn pcb_convex_pad_board_clearance_uses_vertex_extrema() {
    let board = strict_new!(PcbBoardOutline; p(-10, -10), p(10, 10)).unwrap();
    let pad = strict_new!(PcbConvexPad;
        NetId(1),
        TraceLayer(0),
        vec![p(0, 5), p(5, 0), p(0, -5), p(-5, 0)],
    )
    .unwrap();

    let clear = check_convex_pad_board_clearance(&pad, &board, &r(5), PredicatePolicy::STRICT);
    assert_eq!(clear.status, ClearanceStatus::CertifiedClear);
    assert_eq!(clear.copper_gap, Some(r(5)));

    let violation = check_convex_pad_board_clearance(&pad, &board, &r(6), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
    assert_eq!(violation.copper_gap, Some(r(5)));
}

/// The lower and left extremes of the concave pad determine a one-unit gap to the board.
#[test]
fn pcb_orthogonal_pad_board_clearance_uses_vertex_extrema() {
    let board = strict_new!(PcbBoardOutline; p(-1, -1), p(10, 10)).unwrap();
    let pad = strict_new!(PcbOrthogonalPad;
        NetId(1),
        TraceLayer(0),
        vec![p(0, 0), p(6, 0), p(6, 2), p(2, 2), p(2, 6), p(0, 6)],
    )
    .unwrap();

    let clear = check_orthogonal_pad_board_clearance(&pad, &board, &r(1), PredicatePolicy::STRICT);
    assert_eq!(clear.status, ClearanceStatus::CertifiedClear);
    assert_eq!(clear.copper_gap, Some(r(1)));

    let violation =
        check_orthogonal_pad_board_clearance(&pad, &board, &r(2), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
    assert_eq!(violation.copper_gap, Some(r(1)));
}

/// The horizontal pad fits with two units to spare. A quarter turn puts its lower edge
/// outside the board.
#[test]
fn pcb_cardinal_rect_pad_board_clearance_uses_rotated_extents() {
    let board = strict_new!(PcbBoardOutline; p(0, 0), p(20, 10)).unwrap();
    let horizontal = strict_new!(PcbCardinalRectPad;
        NetId(1),
        TraceLayer(0),
        p(10, 3),
        r(8),
        r(2),
        CardinalRotation::Deg0,
    )
    .unwrap();
    let vertical = strict_new!(PcbCardinalRectPad;
        NetId(1),
        TraceLayer(0),
        p(10, 3),
        r(8),
        r(2),
        CardinalRotation::Deg90,
    )
    .unwrap();

    assert_eq!(
        check_cardinal_rect_pad_board_clearance(
            &horizontal,
            &board,
            &r(2),
            PredicatePolicy::STRICT
        )
        .status,
        ClearanceStatus::CertifiedClear
    );
    assert_eq!(
        check_cardinal_rect_pad_board_clearance(&vertical, &board, &r(0), PredicatePolicy::STRICT)
            .status,
        ClearanceStatus::ClearanceViolation
    );
}

/// The rotated height reaches 26/5 above the center. Check the exact remaining gap 24/5
/// on both sides of the acceptance threshold.
#[test]
fn pcb_oriented_rect_pad_board_clearance_uses_rotated_corner_extrema() {
    let board = strict_new!(PcbBoardOutline; p(-10, -10), p(10, 10)).unwrap();
    let pad = PcbOrientedRectPad::new(
        NetId(1),
        TraceLayer(0),
        p(0, 0),
        r(10),
        r(4),
        Point2::new(rq(3, 5), rq(4, 5)),
        PredicatePolicy::STRICT,
    )
    .unwrap();

    let clear =
        check_oriented_rect_pad_board_clearance(&pad, &board, &r(4), PredicatePolicy::STRICT);
    assert_eq!(clear.status, ClearanceStatus::CertifiedClear);
    assert_eq!(clear.copper_gap, Some(rq(24, 5)));

    let violation =
        check_oriented_rect_pad_board_clearance(&pad, &board, &r(5), PredicatePolicy::STRICT);
    assert_eq!(violation.status, ClearanceStatus::ClearanceViolation);
    assert_eq!(violation.copper_gap, Some(rq(24, 5)));
}

/// Reject a negative sweep width even on a valid unit segment and retain the
/// constructor's diagnostic.
#[test]
fn swept_segment_rejects_negative_width() {
    let error = strict_new!(SweptLineSegment; strict_segment!(p(0, 0), p(1, 0)), r(-1))
        .expect_err("negative trace/cutter width must be rejected");
    assert_eq!(error, hyperpath::DimensionError::Negative);
}

/// A distance of three moves the eastward segment to y = 3 on the left and y = −3 on the
/// right, preserving endpoint order.
#[test]
fn axis_aligned_line_offset_preserves_exact_distance() {
    let segment = strict_segment!(p(0, 0), p(10, 0));

    let left =
        offset_axis_aligned_segment(&segment, r(3), OffsetSide::Left, PredicatePolicy::STRICT)
            .unwrap();
    let right =
        offset_axis_aligned_segment(&segment, r(3), OffsetSide::Right, PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(left.segment.start(), &p(0, 3));
    assert_eq!(left.segment.end(), &p(10, 3));
    assert_eq!(right.segment.start(), &p(0, -3));
    assert_eq!(right.segment.end(), &p(10, -3));
    assert_eq!(left.distance, r(3));
}

/// A left offset moves a westward segment south and a northward segment west. Check both
/// translated endpoints.
#[test]
fn axis_aligned_line_offset_respects_reversed_and_vertical_direction() {
    let reversed = strict_segment!(p(10, 0), p(0, 0));
    let vertical = strict_segment!(p(0, 0), p(0, 10));

    let reversed_left =
        offset_axis_aligned_segment(&reversed, r(2), OffsetSide::Left, PredicatePolicy::STRICT)
            .unwrap();
    let vertical_left =
        offset_axis_aligned_segment(&vertical, r(2), OffsetSide::Left, PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(reversed_left.segment.start(), &p(10, -2));
    assert_eq!(reversed_left.segment.end(), &p(0, -2));
    assert_eq!(vertical_left.segment.start(), &p(-2, 0));
    assert_eq!(vertical_left.segment.end(), &p(-2, 10));
}

/// A diagonal falls outside the axial domain, a point has no direction for nonzero
/// offset, and a negative distance fails validation.
#[test]
fn line_offset_rejects_invalid_candidates() {
    let diagonal = strict_segment!(p(0, 0), p(1, 1));
    let degenerate = strict_segment!(p(0, 0), p(0, 0));
    let horizontal = strict_segment!(p(0, 0), p(1, 0));

    assert_eq!(
        offset_axis_aligned_segment(&diagonal, r(1), OffsetSide::Left, PredicatePolicy::STRICT)
            .unwrap_err(),
        LineOffsetError::NotAxisAligned
    );
    assert_eq!(
        offset_axis_aligned_segment(&degenerate, r(1), OffsetSide::Left, PredicatePolicy::STRICT)
            .unwrap_err(),
        LineOffsetError::DegenerateSegment
    );
    assert_eq!(
        offset_axis_aligned_segment(
            &horizontal,
            r(-1),
            OffsetSide::Left,
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        LineOffsetError::NegativeDistance
    );
}

/// At the midpoint of two elevated lines check the signed, unnormalized normals and the
/// exact left and right offset points.
#[test]
fn bezier_offset_samples_retain_exact_normal_facts() {
    let quadratic = QuadraticBezier::new(p(0, 0), p(5, 0), p(10, 0));
    let sample = offset_quadratic_bezier_sample(
        &quadratic,
        BezierParameter::new(1, 2).unwrap(),
        r(3),
        OffsetSide::Left,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(sample.point, p(5, 0));
    assert_eq!(sample.tangent, p(10, 0));
    assert_eq!(sample.normal, p(0, 10));
    assert_eq!(sample.speed_squared, r(100));
    assert_eq!(sample.offset_distance_squared, r(9));
    assert_eq!(sample.offset_point, Ok(p(5, 3)));

    let cubic = CubicBezier::new(p(0, 0), p(3, 0), p(6, 0), p(9, 0));
    let cubic_sample = offset_cubic_bezier_sample(
        &cubic,
        BezierParameter::new(1, 2).unwrap(),
        r(2),
        OffsetSide::Right,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let nine_halves = Real::new(Rational::fraction(9, 2).unwrap());
    assert_eq!(cubic_sample.point, Point2::new(nine_halves.clone(), r(0)));
    assert_eq!(cubic_sample.normal, p(0, -9));
    assert_eq!(
        cubic_sample.offset_point,
        Ok(Point2::new(nine_halves, r(-2)))
    );
}

/// A constant quadratic has no tangent for a positive offset. A regular quartic still
/// rejects a negative distance.
#[test]
fn bezier_offset_samples_reject_invalid_inputs() {
    let degenerate = QuadraticBezier::new(p(1, 1), p(1, 1), p(1, 1));
    assert_eq!(
        offset_quadratic_bezier_sample(
            &degenerate,
            BezierParameter::new(1, 2).unwrap(),
            r(1),
            OffsetSide::Left,
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        BezierOffsetError::DegenerateTangent
    );

    let line = HigherOrderBezier::quartic(p(0, 0), p(1, 0), p(2, 0), p(3, 0), p(4, 0));
    assert_eq!(
        offset_higher_order_bezier_sample(
            &line,
            BezierParameter::new(1, 2).unwrap(),
            r(-1),
            OffsetSide::Left,
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        BezierOffsetError::NegativeDistance
    );
}

/// A 20 by 12 pocket fits insets two and five. Verify both corner pairs and the
/// geometric stop before the next step of three.
#[test]
fn rectangular_pocket_rings_returns_exact_insets() {
    let pocket = strict_new!(RectangularPocket; p(0, 0), p(20, 12)).unwrap();
    let report = rectangular_pocket_rings(&pocket, r(2), r(3), 8, PredicatePolicy::STRICT).unwrap();

    assert_eq!(report.rings.len(), 2);
    assert_eq!(report.stop, RectangularScheduleStop::GeometryExhausted);
    assert_eq!(report.rings[0].index, 0);
    assert_eq!(report.rings[0].inset, r(2));
    assert_eq!(report.rings[0].min, p(2, 2));
    assert_eq!(report.rings[0].max, p(18, 10));
    assert_eq!(report.rings[1].index, 1);
    assert_eq!(report.rings[1].inset, r(5));
    assert_eq!(report.rings[1].min, p(5, 5));
    assert_eq!(report.rings[1].max, p(15, 7));
    assert_eq!(pocket.width(), r(20));
    assert_eq!(pocket.height(), r(12));
    assert!(pocket.exact_facts().all_exact_rational);
}

/// Separate reversed bounds and invalid tool, step and count inputs from a valid
/// schedule truncated after two rings.
#[test]
fn rectangular_pocket_rings_rejects_invalid_inputs_and_respects_limit() {
    assert_eq!(
        strict_new!(RectangularPocket; p(10, 0), p(0, 10)).unwrap_err(),
        RectangularPocketError::UnorderedBounds
    );
    let pocket = strict_new!(RectangularPocket; p(0, 0), p(100, 100)).unwrap();
    assert_eq!(
        rectangular_pocket_rings(&pocket, r(-1), r(1), 1, PredicatePolicy::STRICT).unwrap_err(),
        PocketRingError::NegativeToolRadius
    );
    assert_eq!(
        rectangular_pocket_rings(&pocket, r(1), r(0), 1, PredicatePolicy::STRICT).unwrap_err(),
        PocketRingError::NonPositiveStepover
    );
    assert_eq!(
        rectangular_pocket_rings(&pocket, r(1), r(1), 0, PredicatePolicy::STRICT).unwrap_err(),
        PocketRingError::ZeroMaxRings
    );
    let limited =
        rectangular_pocket_rings(&pocket, r(1), r(1), 2, PredicatePolicy::STRICT).unwrap();
    assert_eq!(limited.rings.len(), 2);
    assert_eq!(limited.stop, RectangularScheduleStop::LimitReached);
}

/// Trace all four directed sides of the first square and both legs of the
/// horizontal-then-vertical link to the next minimum corner.
#[test]
fn rectangular_pocket_link_graph_emits_retained_ring_segments_and_doglegs() {
    let pocket = strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap();
    let graph =
        rectangular_pocket_link_graph(pocket.clone(), r(1), r(2), 2, PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(graph.pocket, pocket);
    assert_eq!(graph.rings.len(), 2);
    assert_eq!(graph.stop, RectangularScheduleStop::LimitReached);
    assert_eq!(graph.ring_segments.len(), 8);
    assert_eq!(graph.links.len(), 2);
    assert_eq!(graph.ring_segments[0].ring_index, 0);
    assert_eq!(graph.ring_segments[0].side, PocketRingSide::MinY);
    assert_eq!(graph.ring_segments[0].segment.start(), &p(1, 1));
    assert_eq!(graph.ring_segments[0].segment.end(), &p(9, 1));
    assert_eq!(graph.ring_segments[1].side, PocketRingSide::MaxX);
    assert_eq!(graph.ring_segments[1].segment.start(), &p(9, 1));
    assert_eq!(graph.ring_segments[1].segment.end(), &p(9, 9));
    assert_eq!(graph.ring_segments[2].side, PocketRingSide::MaxY);
    assert_eq!(graph.ring_segments[2].segment.start(), &p(9, 9));
    assert_eq!(graph.ring_segments[2].segment.end(), &p(1, 9));
    assert_eq!(graph.ring_segments[3].side, PocketRingSide::MinX);
    assert_eq!(graph.ring_segments[3].segment.start(), &p(1, 9));
    assert_eq!(graph.ring_segments[3].segment.end(), &p(1, 1));

    assert_eq!(graph.links[0].from_ring, 0);
    assert_eq!(graph.links[0].to_ring, 1);
    assert_eq!(graph.links[0].leg_index, 0);
    assert_eq!(graph.links[0].segment.start(), &p(1, 1));
    assert_eq!(graph.links[0].segment.end(), &p(3, 1));
    assert_eq!(graph.links[1].leg_index, 1);
    assert_eq!(graph.links[1].segment.start(), &p(3, 1));
    assert_eq!(graph.links[1].segment.end(), &p(3, 3));
}

/// An oversized tool yields no rings. An exactly fitting tool yields a collapsed ring
/// that the link builder rejects separately.
#[test]
fn rectangular_pocket_link_graph_rejects_empty_and_collapsed_rings() {
    assert_eq!(
        rectangular_pocket_link_graph(
            strict_new!(RectangularPocket; p(0, 0), p(2, 2)).unwrap(),
            r(2),
            r(1),
            4,
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        PocketLinkGraphError::EmptyRings
    );

    assert_eq!(
        rectangular_pocket_link_graph(
            strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap(),
            r(5),
            r(1),
            1,
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        PocketLinkGraphError::DegenerateRing
    );
}

/// The graph error must preserve the underlying ring scheduler's negative-radius
/// diagnosis.
#[test]
fn rectangular_pocket_link_graph_reports_ring_input_errors() {
    assert_eq!(
        rectangular_pocket_link_graph(
            strict_new!(RectangularPocket; p(0, 0), p(2, 2)).unwrap(),
            r(-1),
            r(1),
            4,
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        PocketLinkGraphError::Rings(PocketRingError::NegativeToolRadius)
    );
}

/// A bead width of two places the first centerline one unit inward. Check horizontal
/// pitches at 1, 3 and 5 and the first vertical span.
#[test]
fn rectangular_beads_returns_exact_centerlines() {
    let region = strict_new!(RectangularPocket; p(0, 0), p(10, 6)).unwrap();
    let report = rectangular_beads(
        &region,
        BeadFillAxis::Horizontal,
        r(2),
        r(2),
        8,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.beads.len(), 3);
    assert_eq!(report.stop, RectangularScheduleStop::GeometryExhausted);
    assert_eq!(report.beads[0].index, 0);
    assert_eq!(report.beads[0].pitch_position, r(1));
    assert_eq!(report.beads[0].segment.start(), &p(0, 1));
    assert_eq!(report.beads[0].segment.end(), &p(10, 1));
    assert_eq!(report.beads[1].pitch_position, r(3));
    assert_eq!(report.beads[2].pitch_position, r(5));

    let vertical_region = strict_new!(RectangularPocket; p(0, 0), p(10, 6)).unwrap();
    let vertical = rectangular_beads(
        &vertical_region,
        BeadFillAxis::Vertical,
        r(2),
        r(4),
        8,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(vertical.beads.len(), 3);
    assert_eq!(vertical.beads[0].segment.start(), &p(1, 0));
    assert_eq!(vertical.beads[0].segment.end(), &p(1, 6));
}

/// Zero width, spacing and count have distinct diagnostics. A positive count cap returns
/// the retained prefix with its limit flag.
#[test]
fn rectangular_beads_rejects_invalid_inputs_and_respects_limit() {
    let region = strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap();
    assert_eq!(
        rectangular_beads(
            &region,
            BeadFillAxis::Horizontal,
            r(0),
            r(1),
            1,
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RectangularBeadError::NonPositiveBeadWidth
    );
    assert_eq!(
        rectangular_beads(
            &region,
            BeadFillAxis::Horizontal,
            r(1),
            r(0),
            1,
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RectangularBeadError::NonPositiveSpacing
    );
    assert_eq!(
        rectangular_beads(
            &region,
            BeadFillAxis::Horizontal,
            r(1),
            r(1),
            0,
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RectangularBeadError::ZeroMaxBeads
    );
    let limited = rectangular_beads(
        &region,
        BeadFillAxis::Horizontal,
        r(2),
        r(1),
        2,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(limited.beads.len(), 2);
    assert_eq!(limited.stop, RectangularScheduleStop::LimitReached);
}

/// Alternate the direction of three horizontal deposition spans and connect them first
/// on the right boundary and then on the left.
#[test]
fn rectangular_serpentine_infill_graph_links_exact_bead_endpoints() {
    let region = strict_new!(RectangularPocket; p(0, 0), p(10, 6)).unwrap();
    let graph = rectangular_serpentine_infill_graph(
        region.clone(),
        BeadFillAxis::Horizontal,
        r(2),
        r(2),
        8,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(graph.region, region);
    assert_eq!(graph.beads.len(), 3);
    assert_eq!(graph.stop, RectangularScheduleStop::GeometryExhausted);
    assert_eq!(graph.deposition_segments.len(), 3);
    assert_eq!(graph.links.len(), 2);
    assert_eq!(graph.deposition_segments[0].start(), &p(0, 1));
    assert_eq!(graph.deposition_segments[0].end(), &p(10, 1));
    assert_eq!(graph.deposition_segments[1].start(), &p(10, 3));
    assert_eq!(graph.deposition_segments[1].end(), &p(0, 3));
    assert_eq!(graph.deposition_segments[2].start(), &p(0, 5));
    assert_eq!(graph.deposition_segments[2].end(), &p(10, 5));
    assert_eq!(graph.links[0].from_bead, 0);
    assert_eq!(graph.links[0].to_bead, 1);
    assert_eq!(graph.links[0].connector.start(), &p(10, 1));
    assert_eq!(graph.links[0].connector.end(), &p(10, 3));
    assert_eq!(graph.links[1].connector.start(), &p(0, 3));
    assert_eq!(graph.links[1].connector.end(), &p(0, 5));
}

/// A bead wider than the available pitch extent leaves the infill builder without a path
/// to link.
#[test]
fn rectangular_serpentine_infill_graph_rejects_empty_beads() {
    assert_eq!(
        rectangular_serpentine_infill_graph(
            strict_new!(RectangularPocket; p(0, 0), p(10, 1)).unwrap(),
            BeadFillAxis::Horizontal,
            r(2),
            r(2),
            8,
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        InfillGraphError::EmptyBeads
    );
}

/// Expand both corners by the specified margin. A near-edge footprint can cross the base
/// even when the original overhang fits.
#[test]
fn rectangular_support_footprint_expands_and_classifies_exactly() {
    let overhang = strict_new!(RectangularPocket; p(4, 4), p(6, 6)).unwrap();
    let base = strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap();
    let report = rectangular_support_footprint(
        overhang.clone(),
        base.clone(),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.overhang, overhang);
    assert_eq!(report.base, base);
    assert_eq!(report.xy_margin, r(1));
    assert_eq!(report.footprint.min(), &p(3, 3));
    assert_eq!(report.footprint.max(), &p(7, 7));
    assert_eq!(report.status, SupportFootprintStatus::ContainedInBase);

    let outside = rectangular_support_footprint(
        strict_new!(RectangularPocket; p(1, 1), p(3, 3)).unwrap(),
        strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap(),
        r(2),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(outside.footprint.min(), &p(-1, -1));
    assert_eq!(outside.status, SupportFootprintStatus::OutsideBase);
}

/// Reject a negative support margin before constructing a footprint.
#[test]
fn rectangular_support_footprint_rejects_negative_margin() {
    assert_eq!(
        rectangular_support_footprint(
            strict_new!(RectangularPocket; p(4, 4), p(6, 6)).unwrap(),
            strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap(),
            r(-1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        SupportFootprintError::NegativeMargin
    );
}

/// A positive overlap retains its rectangle and edge contact retains its segment. Only
/// the separated pair has no intersection.
#[test]
fn rectangular_region_intersection_classifies_disjoint_touching_and_overlap() {
    let overlap = intersect_rectangular_regions(
        strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap(),
        strict_new!(RectangularPocket; p(4, 3), p(12, 8)).unwrap(),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(overlap.relation, RectangularRegionRelation::AreaOverlap);
    assert_eq!(overlap.intersection.as_ref().unwrap().min(), &p(4, 3));
    assert_eq!(overlap.intersection.as_ref().unwrap().max(), &p(10, 8));

    let touching = intersect_rectangular_regions(
        strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap(),
        strict_new!(RectangularPocket; p(10, 2), p(12, 8)).unwrap(),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(touching.relation, RectangularRegionRelation::Touching);
    assert_eq!(touching.intersection.as_ref().unwrap().min(), &p(10, 2));
    assert_eq!(touching.intersection.as_ref().unwrap().max(), &p(10, 8));

    let disjoint = intersect_rectangular_regions(
        strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap(),
        strict_new!(RectangularPocket; p(11, 2), p(12, 8)).unwrap(),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(disjoint.relation, RectangularRegionRelation::Disjoint);
    assert!(disjoint.intersection.is_none());
}

/// Check all four remainder strips around an interior cut. Full coverage leaves none and
/// edge-only contact preserves the entire subject.
#[test]
fn rectangular_region_difference_emits_positive_area_remainder_pieces() {
    let difference = subtract_rectangular_region(
        strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap(),
        strict_new!(RectangularPocket; p(3, 4), p(7, 8)).unwrap(),
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(difference.relation, RectangularRegionRelation::AreaOverlap);
    assert_eq!(difference.intersection.as_ref().unwrap().min(), &p(3, 4));
    assert_eq!(difference.intersection.as_ref().unwrap().max(), &p(7, 8));
    assert_eq!(difference.remainder.len(), 4);
    assert_eq!(difference.remainder[0].min(), &p(0, 0));
    assert_eq!(difference.remainder[0].max(), &p(3, 10));
    assert_eq!(difference.remainder[1].min(), &p(7, 0));
    assert_eq!(difference.remainder[1].max(), &p(10, 10));
    assert_eq!(difference.remainder[2].min(), &p(3, 0));
    assert_eq!(difference.remainder[2].max(), &p(7, 4));
    assert_eq!(difference.remainder[3].min(), &p(3, 8));
    assert_eq!(difference.remainder[3].max(), &p(7, 10));

    let covered = subtract_rectangular_region(
        strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap(),
        strict_new!(RectangularPocket; p(-1, -1), p(11, 11)).unwrap(),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(covered.relation, RectangularRegionRelation::AreaOverlap);
    assert!(covered.remainder.is_empty());

    let touching = subtract_rectangular_region(
        strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap(),
        strict_new!(RectangularPocket; p(10, 0), p(12, 10)).unwrap(),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(touching.relation, RectangularRegionRelation::Touching);
    assert_eq!(touching.remainder.len(), 1);
    assert_eq!(touching.remainder[0].min(), &p(0, 0));
    assert_eq!(touching.remainder[0].max(), &p(10, 10));
}

/// Three cuts remove 36, 4 and 20 square units from the stock. Check stage and total
/// certificates, cut indices and positive remaining dimensions.
#[test]
fn rectangular_rest_material_graph_replays_multi_cut_area_exactly() {
    let stock = strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap();
    let cutters = vec![
        strict_new!(RectangularPocket; p(2, 2), p(8, 8)).unwrap(),
        strict_new!(RectangularPocket; p(-1, 4), p(4, 6)).unwrap(),
        strict_new!(RectangularPocket; p(8, 0), p(12, 10)).unwrap(),
    ];
    let graph =
        rectangular_rest_material_graph(stock.clone(), cutters.clone(), PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(graph.stock(), &stock);
    assert_eq!(graph.cutters(), cutters);
    assert_eq!(graph.stages().len(), 3);
    assert!(graph.all_area_certified());
    assert!(graph.total_area_certification().all_satisfied());
    assert_eq!(graph.removed_area(), r(60));
    assert_eq!(graph.remaining_area(), r(40));

    assert_eq!(graph.stages()[0].cutter_index(), 0);
    assert_eq!(graph.stages()[0].before().len(), 1);
    assert_eq!(graph.stages()[0].cuts().len(), 1);
    assert_eq!(graph.stages()[0].cuts()[0].subject_index, 0);
    assert_eq!(
        graph.stages()[0].cuts()[0].removed.as_ref().unwrap().min(),
        &p(2, 2)
    );
    assert_eq!(
        graph.stages()[0].cuts()[0].removed.as_ref().unwrap().max(),
        &p(8, 8)
    );
    assert_eq!(graph.stages()[0].after().len(), 4);

    assert_eq!(graph.stages()[1].before().len(), 4);
    assert_eq!(
        graph.stages()[1]
            .cuts()
            .iter()
            .filter(|cut| cut.removed.is_some())
            .count(),
        1
    );
    assert_eq!(graph.stages()[2].after(), graph.remaining());
    for stage in graph.stages() {
        assert!(stage.area_certification().all_satisfied());
        assert_eq!(stage.cuts().len(), stage.before().len());
        for (expected, cut) in stage.cuts().iter().enumerate() {
            assert_eq!(cut.subject_index, expected);
            for piece in &cut.difference.remainder {
                assert_ne!(piece.min().x, piece.max().x);
                assert_ne!(piece.min().y, piece.max().y);
            }
        }
    }
}

/// Reject an empty cutter list. Disjoint and touching cuts preserve all material. After
/// full removal the next stage certifies an empty input.
#[test]
fn rectangular_rest_material_graph_handles_disjoint_touching_and_full_cover() {
    assert_eq!(
        rectangular_rest_material_graph(
            strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap(),
            Vec::<RectangularPocket>::new(),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RectangularRestMaterialError::EmptyCutterSet
    );

    let disjoint_and_touching = rectangular_rest_material_graph(
        strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap(),
        vec![
            strict_new!(RectangularPocket; p(11, 0), p(12, 10)).unwrap(),
            strict_new!(RectangularPocket; p(10, 0), p(11, 10)).unwrap(),
        ],
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(disjoint_and_touching.all_area_certified());
    assert_eq!(disjoint_and_touching.removed_area(), r(0));
    assert_eq!(disjoint_and_touching.remaining_area(), r(100));
    assert_eq!(disjoint_and_touching.remaining().len(), 1);
    assert_eq!(
        disjoint_and_touching.stages()[0].cuts()[0]
            .difference
            .relation,
        RectangularRegionRelation::Disjoint
    );
    assert_eq!(
        disjoint_and_touching.stages()[1].cuts()[0]
            .difference
            .relation,
        RectangularRegionRelation::Touching
    );

    let covered = rectangular_rest_material_graph(
        strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap(),
        vec![
            strict_new!(RectangularPocket; p(-1, -1), p(11, 11)).unwrap(),
            strict_new!(RectangularPocket; p(2, 2), p(4, 4)).unwrap(),
        ],
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(covered.all_area_certified());
    assert_eq!(covered.removed_area(), r(100));
    assert_eq!(covered.remaining_area(), r(0));
    assert!(covered.remaining().is_empty());
    assert!(covered.stages()[1].before().is_empty());
    assert!(covered.stages()[1].cuts().is_empty());
    assert!(covered.stages()[1].area_certification().all_satisfied());
}

/// Bind the first solver symbol to a 25-unit extension and replay 100 + 25 = 125.
#[test]
fn length_match_problem_certifies_exact_extension_candidate() {
    let model = length_match_problem(r(100), r(125), r(25));
    let report = certify_length_extension(&model);

    assert!(report.all_satisfied());
    assert_eq!(model.extra_length_symbol.0, 0);
}

/// A proposed extension of 20 falls five units short of the target. Require a certified
/// violation.
#[test]
fn length_match_problem_reports_wrong_extension_as_violation() {
    let model = length_match_problem(r(100), r(125), r(20));
    let report = certify_length_extension(&model);

    assert!(report.has_certified_violation());
}

/// Sum the two axial legs before subtracting the other route's length. The signed skew
/// is three and a target of four fails replay.
#[test]
fn differential_pair_skew_replays_exact_axis_lengths() {
    let first = vec![
        strict_segment!(p(0, 0), p(10, 0)),
        strict_segment!(p(10, 0), p(10, 5)),
    ];
    let second = vec![strict_segment!(p(0, 2), p(12, 2))];
    let report =
        certify_differential_pair_skew(&first, &second, r(3), PredicatePolicy::STRICT).unwrap();

    assert_eq!(report.first_length, r(15));
    assert_eq!(report.second_length, r(12));
    assert_eq!(report.actual_skew, r(3));
    assert_eq!(report.target_skew, r(3));
    assert!(report.certification.all_satisfied());

    let wrong =
        certify_differential_pair_skew(&first, &second, r(4), PredicatePolicy::STRICT).unwrap();
    assert!(wrong.certification.has_certified_violation());
}

/// Distinguish a missing route from a diagonal segment outside the axial skew model.
#[test]
fn differential_pair_skew_rejects_empty_and_unsupported_routes() {
    let axis = vec![strict_segment!(p(0, 0), p(10, 0))];
    let diagonal = vec![strict_segment!(p(0, 0), p(3, 4))];

    assert_eq!(
        certify_differential_pair_skew(&[], &axis, Real::zero(), PredicatePolicy::STRICT)
            .unwrap_err(),
        RouteCertificationError::EmptyRoute
    );
    assert_eq!(
        certify_differential_pair_skew(&axis, &diagonal, Real::zero(), PredicatePolicy::STRICT)
            .unwrap_err(),
        RouteCertificationError::UnsupportedRouteGeometry
    );
}

/// The two legs total 15. At feed five, time three satisfies the distance equation and
/// time four violates it.
#[test]
fn constant_feed_time_replays_exact_axis_length() {
    let route = vec![
        strict_segment!(p(0, 0), p(10, 0)),
        strict_segment!(p(10, 0), p(10, 5)),
    ];
    let report = certify_constant_feed_time(&route, r(5), r(3), PredicatePolicy::STRICT).unwrap();

    assert_eq!(report.path_length, r(15));
    assert_eq!(report.feed_rate, r(5));
    assert_eq!(report.target_time, r(3));
    assert!(report.certification.all_satisfied());

    let wrong = certify_constant_feed_time(&route, r(5), r(4), PredicatePolicy::STRICT).unwrap();
    assert!(wrong.certification.has_certified_violation());
}

/// A semicircle of radius 10/π contributes ten units to a five-unit line. Check the time
/// for their combined lengths independently of connectivity.
#[test]
fn mixed_path_constant_feed_replays_exact_arc_length() {
    let radius = (r(10) / Real::pi()).unwrap();
    let arc = strict_new!(ExplicitCircularArc;
        p(0, 0),
        radius.clone(),
        Point2::new(radius.clone(), r(0)),
        Point2::new(-radius, r(0)),
        ArcDirection::Ccw,
    )
    .unwrap();
    let route = vec![
        FeedPathElement::Line(strict_segment!(p(0, 0), p(5, 0))),
        FeedPathElement::ExplicitArc(arc),
    ];
    let report =
        certify_constant_feed_time_for_path(&route, r(5), r(3), PredicatePolicy::STRICT).unwrap();

    assert_eq!(report.path_length, r(15));
    assert_eq!(report.feed_rate, r(5));
    assert!(report.certification.all_satisfied());
}

/// The axial model distinguishes an empty route, negative and zero feed, negative time
/// and unsupported diagonal geometry.
#[test]
fn constant_feed_time_rejects_invalid_inputs() {
    let route = vec![strict_segment!(p(0, 0), p(10, 0))];
    let diagonal = vec![strict_segment!(p(0, 0), p(3, 4))];

    assert_eq!(
        certify_constant_feed_time(&[], r(1), r(1), PredicatePolicy::STRICT).unwrap_err(),
        RouteCertificationError::EmptyRoute
    );
    assert_eq!(
        certify_constant_feed_time(&route, r(-1), r(1), PredicatePolicy::STRICT).unwrap_err(),
        RouteCertificationError::NegativeFeedRate
    );
    assert_eq!(
        certify_constant_feed_time(&route, Real::zero(), r(1), PredicatePolicy::STRICT)
            .unwrap_err(),
        RouteCertificationError::ZeroFeedRate
    );
    assert_eq!(
        certify_constant_feed_time(&route, r(1), r(-1), PredicatePolicy::STRICT).unwrap_err(),
        RouteCertificationError::NegativeTime
    );
    assert_eq!(
        certify_constant_feed_time(&diagonal, r(1), r(5), PredicatePolicy::STRICT).unwrap_err(),
        RouteCertificationError::UnsupportedRouteGeometry
    );
}

/// The mixed path model measures a (3, 4) displacement as five and certifies five time
/// units at unit feed.
#[test]
fn mixed_path_feed_replay_accepts_exact_diagonal_line_elements() {
    let diagonal = vec![FeedPathElement::Line(strict_segment!(p(0, 0), p(3, 4),))];
    let report =
        certify_constant_feed_time_for_path(&diagonal, r(1), r(5), PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(report.path_length, r(5));
    assert!(report.certification.all_satisfied());
}

/// Check triangular timing for distance nine and trapezoidal timing for distance 100.
/// Shortening the latter by one time unit violates replay.
#[test]
fn acceleration_limited_feed_time_replays_triangular_and_trapezoidal_profiles() {
    let triangular_route = vec![strict_segment!(p(0, 0), p(9, 0))];
    let triangular = certify_acceleration_limited_feed_time(
        &triangular_route,
        r(10),
        r(4),
        r(3),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(triangular.path_length, r(9));
    assert_eq!(triangular.max_feed_rate, r(10));
    assert_eq!(triangular.acceleration, r(4));
    assert_eq!(triangular.target_time, r(3));
    assert_eq!(
        triangular.profile,
        AccelerationLimitedFeedProfileClass::Triangular
    );
    assert!(triangular.certification.all_satisfied());

    let trapezoid_route = vec![
        strict_segment!(p(0, 0), p(75, 0)),
        strict_segment!(p(75, 0), p(75, 25)),
    ];
    let trapezoid = certify_acceleration_limited_feed_time(
        &trapezoid_route,
        r(10),
        r(5),
        r(12),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(trapezoid.path_length, r(100));
    assert_eq!(
        trapezoid.profile,
        AccelerationLimitedFeedProfileClass::Trapezoidal
    );
    assert!(trapezoid.certification.all_satisfied());

    let wrong = certify_acceleration_limited_feed_time(
        &trapezoid_route,
        r(10),
        r(5),
        r(11),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(wrong.certification.has_certified_violation());
}

/// Exact half turns add four and ten units respectively to the linear contributions.
/// Check the triangular time and the jerk profile's two peaks.
#[test]
fn mixed_path_acceleration_and_jerk_feed_replay_accept_curves() {
    let radius = (r(4) / Real::pi()).unwrap();
    let half_arc = strict_new!(ExplicitCircularArc;
        p(0, 0),
        radius.clone(),
        Point2::new(radius.clone(), r(0)),
        Point2::new(-radius, r(0)),
        ArcDirection::Ccw,
    )
    .unwrap();
    let acceleration_route = vec![
        FeedPathElement::Line(strict_segment!(p(0, 0), p(5, 0))),
        FeedPathElement::ExplicitArc(half_arc),
    ];
    let triangular = certify_acceleration_limited_feed_time_for_path(
        &acceleration_route,
        r(10),
        r(4),
        r(3),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(triangular.path_length, r(9));
    assert_eq!(
        triangular.profile,
        AccelerationLimitedFeedProfileClass::Triangular
    );
    assert!(triangular.certification.all_satisfied());

    let jerk_radius = (r(10) / Real::pi()).unwrap();
    let jerk_arc = strict_new!(ExplicitCircularArc;
        p(0, 0),
        jerk_radius.clone(),
        Point2::new(jerk_radius.clone(), r(0)),
        Point2::new(-jerk_radius, r(0)),
        ArcDirection::Ccw,
    )
    .unwrap();
    let jerk_route = vec![
        FeedPathElement::Line(strict_segment!(p(0, 0), p(98, 0))),
        FeedPathElement::ExplicitArc(jerk_arc),
    ];
    let jerk = certify_symmetric_jerk_limited_feed_time_for_path(
        &jerk_route,
        r(18),
        r(6),
        r(2),
        r(12),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(jerk.path_length, r(108));
    assert_eq!(jerk.peak_feed_rate, r(18));
    assert_eq!(jerk.peak_acceleration, r(6));
    assert!(jerk.certification.all_satisfied());
}

/// At distance 25 and acceleration four the peak just reaches ten. Check the boundary
/// class and the separate input and geometry errors.
#[test]
fn acceleration_limited_feed_time_handles_boundary_and_rejects_invalid_inputs() {
    let route = vec![strict_segment!(p(0, 0), p(25, 0))];
    let boundary =
        certify_acceleration_limited_feed_time(&route, r(10), r(4), r(5), PredicatePolicy::STRICT)
            .unwrap();
    assert_eq!(
        boundary.profile,
        AccelerationLimitedFeedProfileClass::Boundary
    );
    assert!(boundary.certification.all_satisfied());

    let diagonal = vec![strict_segment!(p(0, 0), p(3, 4))];
    assert_eq!(
        certify_acceleration_limited_feed_time(&[], r(1), r(1), r(1), PredicatePolicy::STRICT)
            .unwrap_err(),
        RouteCertificationError::EmptyRoute
    );
    assert_eq!(
        certify_acceleration_limited_feed_time(&route, r(-1), r(1), r(1), PredicatePolicy::STRICT)
            .unwrap_err(),
        RouteCertificationError::NegativeFeedRate
    );
    assert_eq!(
        certify_acceleration_limited_feed_time(
            &route,
            r(1),
            Real::zero(),
            r(1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::ZeroAcceleration
    );
    assert_eq!(
        certify_acceleration_limited_feed_time(&route, r(1), r(-1), r(1), PredicatePolicy::STRICT)
            .unwrap_err(),
        RouteCertificationError::NegativeAcceleration
    );
    assert_eq!(
        certify_acceleration_limited_feed_time(&route, r(1), r(1), r(-1), PredicatePolicy::STRICT)
            .unwrap_err(),
        RouteCertificationError::NegativeTime
    );
    assert_eq!(
        certify_acceleration_limited_feed_time(
            &diagonal,
            r(1),
            r(1),
            r(1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::UnsupportedRouteGeometry
    );
}

/// With unit jerk and four equal intervals of length two, peak feed is four and peak
/// acceleration is two. Reject a shorter duration and tighter peak limits.
#[test]
fn symmetric_jerk_limited_feed_time_replays_cubic_s_curve_profile() {
    let route = vec![strict_segment!(p(0, 0), p(16, 0))];
    let report: JerkLimitedFeedTimeReport = certify_symmetric_jerk_limited_feed_time(
        &route,
        r(16),
        r(4),
        r(1),
        r(8),
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.path_length, r(16));
    assert_eq!(report.max_feed_rate, r(16));
    assert_eq!(report.max_acceleration, r(4));
    assert_eq!(report.jerk, r(1));
    assert_eq!(report.target_time, r(8));
    assert_eq!(report.peak_feed_rate, r(4));
    assert_eq!(report.peak_acceleration, r(2));
    assert!(report.certification.all_satisfied());

    let wrong_time = certify_symmetric_jerk_limited_feed_time(
        &route,
        r(16),
        r(4),
        r(1),
        r(7),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(wrong_time.certification.has_certified_violation());

    let too_slow_for_limits = certify_symmetric_jerk_limited_feed_time(
        &route,
        r(3),
        r(1),
        r(1),
        r(8),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(too_slow_for_limits.peak_feed_rate, r(4));
    assert_eq!(too_slow_for_limits.peak_acceleration, r(2));
    assert!(too_slow_for_limits.certification.has_certified_violation());
}

/// Check the axial jerk model's diagnostics for an empty route, nonpositive limits,
/// negative duration and a diagonal span.
#[test]
fn symmetric_jerk_limited_feed_time_rejects_invalid_inputs() {
    let route = vec![strict_segment!(p(0, 0), p(32, 0))];
    let diagonal = vec![strict_segment!(p(0, 0), p(3, 4))];

    assert_eq!(
        certify_symmetric_jerk_limited_feed_time(
            &[],
            r(16),
            r(4),
            r(1),
            r(8),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::EmptyRoute
    );
    assert_eq!(
        certify_symmetric_jerk_limited_feed_time(
            &route,
            r(-1),
            r(4),
            r(1),
            r(8),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::NegativeFeedRate
    );
    assert_eq!(
        certify_symmetric_jerk_limited_feed_time(
            &route,
            Real::zero(),
            r(4),
            r(1),
            r(8),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::ZeroFeedRate
    );
    assert_eq!(
        certify_symmetric_jerk_limited_feed_time(
            &route,
            r(16),
            r(-1),
            r(1),
            r(8),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::NegativeAcceleration
    );
    assert_eq!(
        certify_symmetric_jerk_limited_feed_time(
            &route,
            r(16),
            Real::zero(),
            r(1),
            r(8),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::ZeroAcceleration
    );
    assert_eq!(
        certify_symmetric_jerk_limited_feed_time(
            &route,
            r(16),
            r(4),
            r(-1),
            r(8),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::NegativeJerk
    );
    assert_eq!(
        certify_symmetric_jerk_limited_feed_time(
            &route,
            r(16),
            r(4),
            Real::zero(),
            r(8),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::ZeroJerk
    );
    assert_eq!(
        certify_symmetric_jerk_limited_feed_time(
            &route,
            r(16),
            r(4),
            r(1),
            r(-1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::NegativeTime
    );
    assert_eq!(
        certify_symmetric_jerk_limited_feed_time(
            &diagonal,
            r(16),
            r(4),
            r(1),
            r(8),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::UnsupportedRouteGeometry
    );
}

/// A radius-two turn at acceleration two permits speed two. Straight travel can reach
/// the feed cap while reversal requires a stop.
#[test]
fn corner_lookahead_limits_certify_corners_g1_and_reversals() {
    let corner_spans = vec![
        TangentSpan::from_line_segment(&strict_segment!(p(0, 0), p(10, 0))),
        TangentSpan::from_line_segment(&strict_segment!(p(10, 0), p(10, 10))),
    ];
    let corner = certify_corner_lookahead_limits(
        &corner_spans,
        r(2),
        r(5),
        r(2),
        r(2),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(corner.joins.len(), 1);
    assert_eq!(
        corner.joins[0].class,
        CornerLookaheadJoinClass::RadiusLimitedCorner
    );
    assert_eq!(corner.joins[0].tangent_join.class, TangentJoinClass::Corner);
    assert!(corner.all_satisfied());
    assert_eq!(corner.first_unsatisfied_join(), None);

    let too_fast = certify_corner_lookahead_limits(
        &corner_spans,
        r(3),
        r(5),
        r(2),
        r(2),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(too_fast.joins[0].certification.has_certified_violation());
    assert_eq!(too_fast.first_unsatisfied_join(), Some(0));

    let g1_spans = vec![
        TangentSpan::from_line_segment(&strict_segment!(p(0, 0), p(5, 0))),
        TangentSpan::from_line_segment(&strict_segment!(p(5, 0), p(10, 0))),
    ];
    let g1 =
        certify_corner_lookahead_limits(&g1_spans, r(5), r(5), r(1), r(1), PredicatePolicy::STRICT)
            .unwrap();
    assert_eq!(g1.joins[0].class, CornerLookaheadJoinClass::StraightThrough);
    assert_eq!(
        g1.joins[0].tangent_join.class,
        TangentJoinClass::G1Continuous
    );
    assert!(g1.all_satisfied());

    let reversal_spans = vec![
        TangentSpan::from_line_segment(&strict_segment!(p(0, 0), p(5, 0))),
        TangentSpan::from_line_segment(&strict_segment!(p(5, 0), p(0, 0))),
    ];
    let stopped = certify_corner_lookahead_limits(
        &reversal_spans,
        Real::zero(),
        r(5),
        r(2),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(
        stopped.joins[0].class,
        CornerLookaheadJoinClass::ReversalStop
    );
    assert_eq!(
        stopped.joins[0].tangent_join.class,
        TangentJoinClass::ReversedTangent
    );
    assert!(stopped.all_satisfied());

    let rolling_reversal = certify_corner_lookahead_limits(
        &reversal_spans,
        r(1),
        r(5),
        r(2),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(
        rolling_reversal.joins[0]
            .certification
            .has_certified_violation()
    );
}

/// Check empty input, feed and acceleration signs, the positive-radius requirement of
/// the corner-only model and an endpoint mismatch.
#[test]
fn corner_lookahead_limits_reject_invalid_inputs_and_uncertified_joins() {
    let spans = vec![
        TangentSpan::from_line_segment(&strict_segment!(p(0, 0), p(10, 0))),
        TangentSpan::from_line_segment(&strict_segment!(p(10, 0), p(10, 10))),
    ];
    assert_eq!(
        certify_corner_lookahead_limits(&[], r(1), r(1), r(1), r(1), PredicatePolicy::STRICT)
            .unwrap_err(),
        RouteCertificationError::EmptyRoute
    );
    assert_eq!(
        certify_corner_lookahead_limits(&spans, r(-1), r(1), r(1), r(1), PredicatePolicy::STRICT)
            .unwrap_err(),
        RouteCertificationError::NegativeFeedRate
    );
    assert_eq!(
        certify_corner_lookahead_limits(
            &spans,
            r(1),
            Real::zero(),
            r(1),
            r(1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::ZeroFeedRate
    );
    assert_eq!(
        certify_corner_lookahead_limits(
            &spans,
            r(1),
            r(1),
            Real::zero(),
            r(1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::ZeroAcceleration
    );
    assert_eq!(
        certify_corner_lookahead_limits(
            &spans,
            r(1),
            r(1),
            r(1),
            Real::zero(),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::ZeroCornerRadius
    );
    assert_eq!(
        certify_corner_lookahead_limits(&spans, r(1), r(1), r(1), r(-1), PredicatePolicy::STRICT)
            .unwrap_err(),
        RouteCertificationError::NegativeCornerRadius
    );

    let mismatch = vec![
        TangentSpan::from_line_segment(&strict_segment!(p(0, 0), p(10, 0))),
        TangentSpan::from_line_segment(&strict_segment!(p(11, 0), p(11, 10))),
    ];
    assert_eq!(
        certify_corner_lookahead_limits(&mismatch, r(1), r(1), r(1), r(1), PredicatePolicy::STRICT)
            .unwrap_err(),
        RouteCertificationError::UnsupportedRouteGeometry
    );
}

/// Two spans and two axes give independent ceilings of 10, 9 and 50/3. Check the
/// limiting rows and replay a feed of 11 against the first axis.
#[test]
fn affine_axis_projection_selects_and_replays_distinct_exact_bottlenecks() {
    let projections = vec![
        AffineSpanAxisProjection {
            absolute_axis_derivatives: vec![rq(3, 5), rq(4, 5)],
        },
        AffineSpanAxisProjection {
            absolute_axis_derivatives: vec![Real::zero(), Real::one()],
        },
    ];
    let axis_limits = vec![
        AxisMotionLimits {
            maximum_velocity: r(6),
            maximum_acceleration: r(8),
            maximum_jerk: r(10),
        },
        AxisMotionLimits {
            maximum_velocity: r(12),
            maximum_acceleration: r(9),
            maximum_jerk: r(21),
        },
    ];

    let planned =
        plan_axis_projected_motion_limits(&projections, &axis_limits, PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(planned.maximum_path_feed, r(10));
    assert_eq!(planned.maximum_path_acceleration, r(9));
    assert_eq!(planned.maximum_path_jerk, rq(50, 3));
    assert_eq!(planned.feed_bottleneck.span_index, 0);
    assert_eq!(planned.feed_bottleneck.axis_index, 0);
    assert_eq!(planned.acceleration_bottleneck.span_index, 1);
    assert_eq!(planned.acceleration_bottleneck.axis_index, 1);
    assert_eq!(planned.jerk_bottleneck.span_index, 0);
    assert_eq!(planned.jerk_bottleneck.axis_index, 0);
    assert_eq!(planned.certification.rows.len(), 4);
    assert!(
        planned
            .certification
            .rows
            .iter()
            .all(|row| row.certification.rows.len() == 3)
    );
    assert_eq!(planned.bottleneck_certification.rows.len(), 3);
    assert!(planned.all_satisfied());

    let unsafe_candidate = certify_axis_projected_motion_limits(
        &projections,
        &axis_limits,
        r(11),
        r(9),
        r(16),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(!unsafe_candidate.all_satisfied());
    assert!(
        unsafe_candidate.rows[0]
            .certification
            .has_certified_violation()
    );
}

/// Reject absent and misshapen projections, negative absolute derivatives and a span
/// with no active axis.
#[test]
fn affine_axis_projection_rejects_empty_mismatched_negative_and_stationary_inputs() {
    let axes = vec![
        AxisMotionLimits {
            maximum_velocity: r(1),
            maximum_acceleration: r(2),
            maximum_jerk: r(3),
        },
        AxisMotionLimits {
            maximum_velocity: r(4),
            maximum_acceleration: r(5),
            maximum_jerk: r(6),
        },
    ];
    assert_eq!(
        plan_axis_projected_motion_limits(&[], &axes, PredicatePolicy::STRICT).unwrap_err(),
        RouteCertificationError::EmptyAxisProjection
    );
    assert_eq!(
        plan_axis_projected_motion_limits(
            &[AffineSpanAxisProjection {
                absolute_axis_derivatives: vec![r(1)],
            }],
            &axes,
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        RouteCertificationError::AxisProjectionShapeMismatch
    );
    assert_eq!(
        plan_axis_projected_motion_limits(
            &[AffineSpanAxisProjection {
                absolute_axis_derivatives: vec![r(-1), r(1)],
            }],
            &axes,
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        RouteCertificationError::NegativeAxisProjection
    );
    assert_eq!(
        plan_axis_projected_motion_limits(
            &[AffineSpanAxisProjection {
                absolute_axis_derivatives: vec![Real::zero(), Real::zero()],
            }],
            &axes,
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        RouteCertificationError::DegenerateAxisProjection
    );
}

/// Replay a stopped entry and exit with feed four at both right-angle corners. All three
/// span transitions and both corner limits must certify.
#[test]
fn lookahead_feed_schedule_certifies_local_corner_and_span_speed_nodes() {
    let line0 = strict_segment!(p(0, 0), p(10, 0));
    let line1 = strict_segment!(p(10, 0), p(10, 20));
    let line2 = strict_segment!(p(10, 20), p(30, 20));
    let route = vec![
        FeedPathElement::Line(line0.clone()),
        FeedPathElement::Line(line1.clone()),
        FeedPathElement::Line(line2.clone()),
    ];
    let spans = vec![
        TangentSpan::from_line_segment(&line0),
        TangentSpan::from_line_segment(&line1),
        TangentSpan::from_line_segment(&line2),
    ];
    let schedule = LookaheadFeedSchedule {
        entry_feed: Real::zero(),
        corner_feeds: vec![r(4), r(4)],
        corner_radii: vec![r(4), r(4)],
        exit_feed: Real::zero(),
    };
    let report = certify_lookahead_feed_schedule(
        &route,
        &spans,
        &schedule,
        r(5),
        r(4),
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.corners.joins.len(), 2);
    assert_eq!(report.spans.len(), 3);
    assert_eq!(
        report.corners.joins[0].class,
        CornerLookaheadJoinClass::RadiusLimitedCorner
    );
    assert_eq!(report.spans[0].path_length, r(10));
    assert_eq!(report.spans[0].start_feed, Real::zero());
    assert_eq!(report.spans[0].end_feed, r(4));
    assert!(report.all_satisfied());
    assert_eq!(report.first_unsatisfied_span(), None);
}

/// From rest the first two reachable speeds are √2 and √202. Braking to rest over the
/// last unit reduces the second to √2.
#[test]
fn lookahead_planner_propagates_exact_forward_and_reverse_reachability() {
    let line0 = strict_segment!(p(0, 0), p(1, 0));
    let line1 = strict_segment!(p(1, 0), p(1, 100));
    let line2 = strict_segment!(p(1, 100), p(2, 100));
    let route = vec![
        FeedPathElement::Line(line0.clone()),
        FeedPathElement::Line(line1.clone()),
        FeedPathElement::Line(line2.clone()),
    ];
    let spans = vec![
        TangentSpan::from_line_segment(&line0),
        TangentSpan::from_line_segment(&line1),
        TangentSpan::from_line_segment(&line2),
    ];
    let limits = LookaheadFeedPlanningLimits {
        maximum_entry_feed: Real::zero(),
        maximum_corner_feeds: vec![r(100), r(100)],
        corner_radii: vec![r(10_000), r(10_000)],
        maximum_exit_feed: Real::zero(),
    };

    let planned = plan_lookahead_feed_schedule(
        &route,
        &spans,
        &limits,
        r(100),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let sqrt_two = r(2).sqrt().unwrap();
    let sqrt_two_hundred_two = r(202).sqrt().unwrap();

    assert_eq!(
        planned.effective_node_feed_limits,
        vec![Real::zero(), r(100), r(100), Real::zero()]
    );
    assert_eq!(
        planned.forward_node_feeds,
        vec![
            Real::zero(),
            sqrt_two.clone(),
            sqrt_two_hundred_two,
            Real::zero(),
        ]
    );
    assert_eq!(planned.schedule.entry_feed, Real::zero());
    assert_eq!(
        planned.schedule.corner_feeds,
        vec![sqrt_two.clone(), sqrt_two]
    );
    assert_eq!(planned.schedule.exit_feed, Real::zero());
    assert_eq!(planned.caller_limit_certifications.len(), 4);
    assert!(planned.all_satisfied());
    assert_eq!(planned.certification.first_unsatisfied_span(), None);
}

/// A straight join can pass at five despite zero radius. A reversal forces zero, and the
/// caller can also require a stop at the straight join.
#[test]
fn lookahead_planner_distinguishes_g1_caller_stops_and_reversals() {
    let line0 = strict_segment!(p(0, 0), p(5, 0));
    let line1 = strict_segment!(p(5, 0), p(10, 0));
    let line2 = strict_segment!(p(10, 0), p(5, 0));
    let route = vec![
        FeedPathElement::Line(line0.clone()),
        FeedPathElement::Line(line1.clone()),
        FeedPathElement::Line(line2.clone()),
    ];
    let spans = vec![
        TangentSpan::from_line_segment(&line0),
        TangentSpan::from_line_segment(&line1),
        TangentSpan::from_line_segment(&line2),
    ];
    let moving_limits = LookaheadFeedPlanningLimits {
        maximum_entry_feed: Real::zero(),
        maximum_corner_feeds: vec![r(5), r(5)],
        corner_radii: vec![Real::zero(), r(100)],
        maximum_exit_feed: Real::zero(),
    };

    let moving = plan_lookahead_feed_schedule(
        &route,
        &spans,
        &moving_limits,
        r(10),
        r(10),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(moving.schedule.corner_feeds, vec![r(5), Real::zero()]);
    assert_eq!(
        moving.certification.corners.joins[0].class,
        CornerLookaheadJoinClass::StraightThrough
    );
    assert_eq!(
        moving.certification.corners.joins[1].class,
        CornerLookaheadJoinClass::ReversalStop
    );
    assert!(moving.all_satisfied());

    let stopped_limits = LookaheadFeedPlanningLimits {
        maximum_corner_feeds: vec![Real::zero(), Real::zero()],
        ..moving_limits
    };
    let stopped = plan_lookahead_feed_schedule(
        &route,
        &spans,
        &stopped_limits,
        r(10),
        r(10),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(
        stopped.schedule.corner_feeds,
        vec![Real::zero(), Real::zero()]
    );
    assert!(stopped.all_satisfied());
}

/// Reject an extra corner on a single span and a negative entry ceiling before
/// constructing a speed proposal.
#[test]
fn lookahead_planner_rejects_invalid_policy_before_proposal() {
    let line = strict_segment!(p(0, 0), p(1, 0));
    let route = vec![FeedPathElement::Line(line.clone())];
    let spans = vec![TangentSpan::from_line_segment(&line)];
    let shape_mismatch = LookaheadFeedPlanningLimits {
        maximum_entry_feed: Real::zero(),
        maximum_corner_feeds: vec![Real::zero()],
        corner_radii: vec![],
        maximum_exit_feed: Real::zero(),
    };
    assert_eq!(
        plan_lookahead_feed_schedule(
            &route,
            &spans,
            &shape_mismatch,
            r(1),
            r(1),
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        RouteCertificationError::ScheduleShapeMismatch
    );

    let negative_entry = LookaheadFeedPlanningLimits {
        maximum_entry_feed: r(-1),
        maximum_corner_feeds: vec![],
        corner_radii: vec![],
        maximum_exit_feed: Real::zero(),
    };
    assert_eq!(
        plan_lookahead_feed_schedule(
            &route,
            &spans,
            &negative_entry,
            r(1),
            r(1),
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        RouteCertificationError::NegativeFeedRate
    );
}

/// A permitted corner speed can exceed what the incoming unit span can reach. Check a
/// separate violation of the radius constraint.
#[test]
fn lookahead_feed_schedule_reports_corner_and_transition_violations() {
    let line0 = strict_segment!(p(0, 0), p(1, 0));
    let line1 = strict_segment!(p(1, 0), p(1, 1));
    let route = vec![
        FeedPathElement::Line(line0.clone()),
        FeedPathElement::Line(line1.clone()),
    ];
    let spans = vec![
        TangentSpan::from_line_segment(&line0),
        TangentSpan::from_line_segment(&line1),
    ];
    let transition_violation = LookaheadFeedSchedule {
        entry_feed: Real::zero(),
        corner_feeds: vec![r(10)],
        corner_radii: vec![r(100)],
        exit_feed: r(10),
    };
    let transition_report = certify_lookahead_feed_schedule(
        &route,
        &spans,
        &transition_violation,
        r(20),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(transition_report.corners.all_satisfied());
    assert!(
        transition_report.spans[0]
            .certification
            .has_certified_violation()
    );
    assert_eq!(transition_report.first_unsatisfied_span(), Some(0));

    let corner_violation = LookaheadFeedSchedule {
        entry_feed: Real::zero(),
        corner_feeds: vec![r(5)],
        corner_radii: vec![r(1)],
        exit_feed: Real::zero(),
    };
    let corner_report = certify_lookahead_feed_schedule(
        &route,
        &spans,
        &corner_violation,
        r(20),
        r(4),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(
        corner_report.corners.joins[0]
            .certification
            .has_certified_violation()
    );
}

/// The schedule permits zero radius at a right-angle corner only with zero feed there.
#[test]
fn lookahead_zero_radius_represents_an_unblended_exact_stop() {
    let line0 = strict_segment!(p(0, 0), p(1, 0));
    let line1 = strict_segment!(p(1, 0), p(1, 1));
    let route = vec![
        FeedPathElement::Line(line0.clone()),
        FeedPathElement::Line(line1.clone()),
    ];
    let spans = vec![
        TangentSpan::from_line_segment(&line0),
        TangentSpan::from_line_segment(&line1),
    ];
    let stopped = LookaheadFeedSchedule {
        entry_feed: Real::zero(),
        corner_feeds: vec![Real::zero()],
        corner_radii: vec![Real::zero()],
        exit_feed: Real::zero(),
    };
    let stopped_report = certify_lookahead_feed_schedule(
        &route,
        &spans,
        &stopped,
        r(10),
        r(10),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(
        stopped_report.corners.joins[0].class,
        CornerLookaheadJoinClass::RadiusLimitedCorner
    );
    assert!(stopped_report.all_satisfied());

    let moving = LookaheadFeedSchedule {
        corner_feeds: vec![r(1)],
        ..stopped
    };
    let moving_report = certify_lookahead_feed_schedule(
        &route,
        &spans,
        &moving,
        r(10),
        r(10),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(
        moving_report.corners.joins[0]
            .certification
            .has_certified_violation()
    );
}

/// For a single line check missing geometry, surplus corner data, a negative entry and
/// zero process limits before replay.
#[test]
fn lookahead_feed_schedule_rejects_shape_and_invalid_process_inputs() {
    let line = strict_segment!(p(0, 0), p(10, 0));
    let route = vec![FeedPathElement::Line(line.clone())];
    let spans = vec![TangentSpan::from_line_segment(&line)];
    let valid_schedule = LookaheadFeedSchedule {
        entry_feed: Real::zero(),
        corner_feeds: vec![],
        corner_radii: vec![],
        exit_feed: Real::zero(),
    };

    assert_eq!(
        certify_lookahead_feed_schedule(
            &[],
            &[],
            &valid_schedule,
            r(1),
            r(1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::EmptyRoute
    );
    let wrong_shape = LookaheadFeedSchedule {
        entry_feed: Real::zero(),
        corner_feeds: vec![r(1)],
        corner_radii: vec![],
        exit_feed: Real::zero(),
    };
    assert_eq!(
        certify_lookahead_feed_schedule(
            &route,
            &spans,
            &wrong_shape,
            r(1),
            r(1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::ScheduleShapeMismatch
    );
    let negative_entry = LookaheadFeedSchedule {
        entry_feed: r(-1),
        corner_feeds: vec![],
        corner_radii: vec![],
        exit_feed: Real::zero(),
    };
    assert_eq!(
        certify_lookahead_feed_schedule(
            &route,
            &spans,
            &negative_entry,
            r(1),
            r(1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::NegativeFeedRate
    );
    assert_eq!(
        certify_lookahead_feed_schedule(
            &route,
            &spans,
            &valid_schedule,
            Real::zero(),
            r(1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::ZeroFeedRate
    );
    assert_eq!(
        certify_lookahead_feed_schedule(
            &route,
            &spans,
            &valid_schedule,
            r(1),
            Real::zero(),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::ZeroAcceleration
    );
}

/// Unit acceleration from rest for ten time units covers 50 and reaches feed ten. Retain
/// the original proposal in the successful report.
#[test]
fn jerk_ramp_feed_schedule_certifies_constant_acceleration_span() {
    let line = strict_segment!(p(0, 0), p(50, 0));
    let route = vec![FeedPathElement::Line(line)];
    let proposal = JerkRampSpanProposal {
        start_feed: Real::zero(),
        end_feed: r(10),
        start_acceleration: r(1),
        end_acceleration: r(1),
        traversal_time: r(10),
    };
    let report = certify_jerk_ramp_feed_schedule(
        &route,
        std::slice::from_ref(&proposal),
        r(12),
        r(1),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.spans.len(), 1);
    assert_eq!(report.spans[0].path_length, r(50));
    assert_eq!(report.spans[0].proposal, proposal);
    assert!(report.all_satisfied());
    assert_eq!(report.first_unsatisfied_span(), None);
}

/// Vary distance, terminal speed and jerk independently. The final ramp changes
/// acceleration by four in three time units against a unit jerk cap.
#[test]
fn jerk_ramp_feed_schedule_reports_distance_velocity_and_jerk_violations() {
    let route = vec![FeedPathElement::Line(strict_segment!(p(0, 0), p(51, 0),))];
    let distance_mismatch = JerkRampSpanProposal {
        start_feed: Real::zero(),
        end_feed: r(10),
        start_acceleration: r(1),
        end_acceleration: r(1),
        traversal_time: r(10),
    };
    let distance_report = certify_jerk_ramp_feed_schedule(
        &route,
        &[distance_mismatch],
        r(12),
        r(1),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(
        distance_report.spans[0]
            .certification
            .has_certified_violation()
    );
    assert_eq!(distance_report.first_unsatisfied_span(), Some(0));

    let velocity_mismatch_route = vec![FeedPathElement::Line(strict_segment!(p(0, 0), p(50, 0),))];
    let velocity_mismatch = JerkRampSpanProposal {
        start_feed: Real::zero(),
        end_feed: r(9),
        start_acceleration: r(1),
        end_acceleration: r(1),
        traversal_time: r(10),
    };
    let velocity_report = certify_jerk_ramp_feed_schedule(
        &velocity_mismatch_route,
        &[velocity_mismatch],
        r(12),
        r(1),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(
        velocity_report.spans[0]
            .certification
            .has_certified_violation()
    );

    let jerk_route = vec![FeedPathElement::Line(strict_segment!(p(0, 0), p(6, 0),))];
    let jerk_mismatch = JerkRampSpanProposal {
        start_feed: r(3),
        end_feed: r(3),
        start_acceleration: r(-2),
        end_acceleration: r(2),
        traversal_time: r(3),
    };
    let jerk_report = certify_jerk_ramp_feed_schedule(
        &jerk_route,
        &[jerk_mismatch],
        r(4),
        r(2),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(jerk_report.spans[0].certification.has_certified_violation());
}

/// Reject an empty route, a missing ramp, negative feed, zero duration and zero feed or
/// jerk ceilings before replaying the proposal.
#[test]
fn jerk_ramp_feed_schedule_rejects_shape_and_invalid_inputs() {
    let line = strict_segment!(p(0, 0), p(10, 0));
    let route = vec![FeedPathElement::Line(line)];
    let valid = JerkRampSpanProposal {
        start_feed: Real::zero(),
        end_feed: r(10),
        start_acceleration: r(1),
        end_acceleration: r(1),
        traversal_time: r(10),
    };
    assert_eq!(
        certify_jerk_ramp_feed_schedule(&[], &[], r(1), r(1), r(1), PredicatePolicy::STRICT)
            .unwrap_err(),
        RouteCertificationError::EmptyRoute
    );
    assert_eq!(
        certify_jerk_ramp_feed_schedule(&route, &[], r(1), r(1), r(1), PredicatePolicy::STRICT)
            .unwrap_err(),
        RouteCertificationError::ScheduleShapeMismatch
    );
    let negative_feed = JerkRampSpanProposal {
        start_feed: r(-1),
        ..valid.clone()
    };
    assert_eq!(
        certify_jerk_ramp_feed_schedule(
            &route,
            &[negative_feed],
            r(1),
            r(1),
            r(1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::NegativeFeedRate
    );
    let zero_time = JerkRampSpanProposal {
        traversal_time: Real::zero(),
        ..valid.clone()
    };
    assert_eq!(
        certify_jerk_ramp_feed_schedule(
            &route,
            &[zero_time],
            r(1),
            r(1),
            r(1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::ZeroTime
    );
    assert_eq!(
        certify_jerk_ramp_feed_schedule(
            &route,
            std::slice::from_ref(&valid),
            Real::zero(),
            r(1),
            r(1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::ZeroFeedRate
    );
    assert_eq!(
        certify_jerk_ramp_feed_schedule(
            &route,
            &[valid],
            r(1),
            r(1),
            Real::zero(),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::ZeroJerk
    );
}

/// Two ramps cover 100/3 and 500/3 units, meeting at feed ten and acceleration two.
/// Check the total and the internal continuity row.
#[test]
fn multi_phase_jerk_ramp_schedule_certifies_length_sum_and_continuity() {
    let route = vec![FeedPathElement::Line(strict_segment!(p(0, 0), p(200, 0),))];
    let phases = vec![vec![
        JerkRampPhaseProposal {
            path_length: rq(100, 3),
            ramp: JerkRampSpanProposal {
                start_feed: Real::zero(),
                end_feed: r(10),
                start_acceleration: Real::zero(),
                end_acceleration: r(2),
                traversal_time: r(10),
            },
        },
        JerkRampPhaseProposal {
            path_length: rq(500, 3),
            ramp: JerkRampSpanProposal {
                start_feed: r(10),
                end_feed: r(20),
                start_acceleration: r(2),
                end_acceleration: Real::zero(),
                traversal_time: r(10),
            },
        },
    ]];
    let report = certify_multi_phase_jerk_ramp_feed_schedule(
        &route,
        &phases,
        r(20),
        r(2),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.elements.len(), 1);
    assert_eq!(report.elements[0].route_length, r(200));
    assert_eq!(report.elements[0].phases.len(), 2);
    assert_eq!(report.elements[0].continuity.len(), 1);
    assert!(report.all_satisfied());
    assert_eq!(report.first_unsatisfied_element(), None);
    assert_eq!(report.elements[0].first_unsatisfied_phase(), None);
}

/// Locate a wrong total length, a one-unit feed jump and an inconsistent second ramp in
/// their respective reports.
#[test]
fn multi_phase_jerk_ramp_schedule_reports_sum_continuity_and_phase_violations() {
    let base = vec![
        JerkRampPhaseProposal {
            path_length: rq(100, 3),
            ramp: JerkRampSpanProposal {
                start_feed: Real::zero(),
                end_feed: r(10),
                start_acceleration: Real::zero(),
                end_acceleration: r(2),
                traversal_time: r(10),
            },
        },
        JerkRampPhaseProposal {
            path_length: rq(500, 3),
            ramp: JerkRampSpanProposal {
                start_feed: r(10),
                end_feed: r(20),
                start_acceleration: r(2),
                end_acceleration: Real::zero(),
                traversal_time: r(10),
            },
        },
    ];
    let length_route = vec![FeedPathElement::Line(strict_segment!(p(0, 0), p(201, 0),))];
    let length_report = certify_multi_phase_jerk_ramp_feed_schedule(
        &length_route,
        std::slice::from_ref(&base),
        r(20),
        r(2),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(
        length_report.elements[0]
            .length_certification
            .has_certified_violation()
    );
    assert_eq!(length_report.first_unsatisfied_element(), Some(0));

    let continuity_route = vec![FeedPathElement::Line(strict_segment!(p(0, 0), p(210, 0),))];
    let continuity_phases = vec![vec![
        base[0].clone(),
        JerkRampPhaseProposal {
            path_length: rq(530, 3),
            ramp: JerkRampSpanProposal {
                start_feed: r(11),
                end_feed: r(21),
                start_acceleration: r(2),
                end_acceleration: Real::zero(),
                traversal_time: r(10),
            },
        },
    ]];
    let continuity_report = certify_multi_phase_jerk_ramp_feed_schedule(
        &continuity_route,
        &continuity_phases,
        r(25),
        r(2),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(continuity_report.elements[0].continuity[0].has_certified_violation());

    let phase_violation = vec![vec![
        base[0].clone(),
        JerkRampPhaseProposal {
            path_length: rq(500, 3),
            ramp: JerkRampSpanProposal {
                start_feed: r(10),
                end_feed: r(30),
                start_acceleration: r(2),
                end_acceleration: Real::zero(),
                traversal_time: r(10),
            },
        },
    ]];
    let phase_report = certify_multi_phase_jerk_ramp_feed_schedule(
        &[FeedPathElement::Line(strict_segment!(p(0, 0), p(200, 0),))],
        &phase_violation,
        r(30),
        r(2),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(
        phase_report.elements[0].phases[1]
            .certification
            .has_certified_violation()
    );
    assert_eq!(phase_report.elements[0].first_unsatisfied_phase(), Some(1));
}

/// Distinguish an empty route and an empty phase list from a phase of zero path length.
#[test]
fn multi_phase_jerk_ramp_schedule_rejects_shape_and_invalid_phase_inputs() {
    let route = vec![FeedPathElement::Line(strict_segment!(p(0, 0), p(1, 0),))];
    let valid_phase = JerkRampPhaseProposal {
        path_length: r(1),
        ramp: JerkRampSpanProposal {
            start_feed: Real::zero(),
            end_feed: r(1),
            start_acceleration: r(1),
            end_acceleration: r(1),
            traversal_time: r(1),
        },
    };
    assert_eq!(
        certify_multi_phase_jerk_ramp_feed_schedule(
            &[],
            &[],
            r(1),
            r(1),
            r(1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::EmptyRoute
    );
    assert_eq!(
        certify_multi_phase_jerk_ramp_feed_schedule(
            &route,
            &[vec![]],
            r(1),
            r(1),
            r(1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::ScheduleShapeMismatch
    );
    let bad_length = JerkRampPhaseProposal {
        path_length: Real::zero(),
        ..valid_phase.clone()
    };
    assert_eq!(
        certify_multi_phase_jerk_ramp_feed_schedule(
            &route,
            &[vec![bad_length]],
            r(1),
            r(1),
            r(1),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RouteCertificationError::UnsupportedRouteGeometry
    );
}

/// Changing feed from two to four over twelve units requires two equal-time phases.
/// Reversing the speed change swaps their distances and negates the peak acceleration.
#[test]
fn monotonic_jerk_planner_certifies_acceleration_and_deceleration() {
    let element = FeedPathElement::Line(strict_segment!(p(0, 0), p(12, 0)));
    let accelerating = plan_monotonic_jerk_transition(
        &element,
        r(2),
        r(4),
        r(4),
        r(1),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(accelerating.phases.len(), 2);
    assert_eq!(accelerating.phases[0].path_length, rq(14, 3));
    assert_eq!(accelerating.phases[1].path_length, rq(22, 3));
    assert_eq!(accelerating.phases[0].ramp.start_feed, r(2));
    assert_eq!(accelerating.phases[0].ramp.end_feed, r(3));
    assert_eq!(accelerating.phases[0].ramp.start_acceleration, r(0));
    assert_eq!(accelerating.phases[0].ramp.end_acceleration, r(1));
    assert_eq!(accelerating.phases[0].ramp.traversal_time, r(2));
    assert_eq!(accelerating.phases[1].ramp.end_feed, r(4));
    assert_eq!(accelerating.phases[1].ramp.end_acceleration, r(0));
    assert!(accelerating.all_satisfied());

    let decelerating = plan_monotonic_jerk_transition(
        &element,
        r(4),
        r(2),
        r(4),
        r(1),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(decelerating.phases[0].path_length, rq(22, 3));
    assert_eq!(decelerating.phases[1].path_length, rq(14, 3));
    assert_eq!(decelerating.phases[0].ramp.end_acceleration, r(-1));
    assert_eq!(decelerating.phases[1].ramp.start_acceleration, r(-1));
    assert!(decelerating.all_satisfied());
}

/// Equal positive boundary feeds divide the ten-unit span into two constant-speed phases
/// lasting 5/2 each.
#[test]
fn monotonic_jerk_planner_keeps_equal_positive_feed_constant() {
    let element = FeedPathElement::Line(strict_segment!(p(0, 0), p(10, 0)));
    let planned = plan_monotonic_jerk_transition(
        &element,
        r(2),
        r(2),
        r(2),
        r(1),
        r(1),
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(planned.phases.len(), 2);
    assert!(planned.phases.iter().all(|phase| {
        phase.path_length == r(5)
            && phase.ramp.start_feed == r(2)
            && phase.ramp.end_feed == r(2)
            && phase.ramp.start_acceleration == r(0)
            && phase.ramp.end_acceleration == r(0)
            && phase.ramp.traversal_time == rq(5, 2)
    }));
    assert!(planned.all_satisfied());
}

/// A point span, two zero boundary feeds, an uncertifiable rapid transition and a
/// negative initial feed have separate outcomes.
#[test]
fn monotonic_jerk_planner_rejects_stationary_or_uncertified_transitions() {
    let element = FeedPathElement::Line(strict_segment!(p(0, 0), p(1, 0)));
    let degenerate = FeedPathElement::Line(strict_segment!(p(0, 0), p(0, 0)));
    assert_eq!(
        plan_monotonic_jerk_transition(
            &degenerate,
            r(1),
            r(1),
            r(1),
            r(1),
            r(1),
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        RouteCertificationError::UnsupportedRouteGeometry
    );
    assert_eq!(
        plan_monotonic_jerk_transition(
            &element,
            Real::zero(),
            Real::zero(),
            r(1),
            r(1),
            r(1),
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        RouteCertificationError::ZeroBoundaryFeeds
    );
    assert_eq!(
        plan_monotonic_jerk_transition(
            &element,
            Real::zero(),
            r(10),
            r(10),
            r(50),
            r(1_000),
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        RouteCertificationError::JerkProposalUncertified
    );
    assert_eq!(
        plan_monotonic_jerk_transition(
            &element,
            r(-1),
            r(1),
            r(1),
            r(1),
            r(1),
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        RouteCertificationError::NegativeFeedRate
    );
}

/// Three halvings lower the one positive G1 node from eight to one, allowing both
/// adjacent unit spans to certify under unit jerk.
#[test]
fn jerk_feasible_lookahead_refines_one_g1_component_exactly() {
    let first = strict_segment!(p(0, 0), p(1, 0));
    let second = strict_segment!(p(1, 0), p(2, 0));
    let route = vec![
        FeedPathElement::Line(first.clone()),
        FeedPathElement::Line(second.clone()),
    ];
    let spans = vec![
        TangentSpan::from_line_segment(&first),
        TangentSpan::from_line_segment(&second),
    ];
    let limits = LookaheadFeedPlanningLimits {
        maximum_entry_feed: Real::zero(),
        maximum_corner_feeds: vec![r(8)],
        corner_radii: vec![Real::zero()],
        maximum_exit_feed: Real::zero(),
    };

    let planned = plan_jerk_feasible_lookahead_schedule(
        &route,
        &spans,
        &limits,
        r(8),
        r(64),
        r(1),
        3,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(planned.acceleration_plan.schedule.corner_feeds, vec![r(8)]);
    assert_eq!(planned.schedule.corner_feeds, vec![r(1)]);
    assert_eq!(planned.positive_node_components.len(), 1);
    assert_eq!(planned.positive_node_components[0].first_node_index, 1);
    assert_eq!(planned.positive_node_components[0].last_node_index, 1);
    assert_eq!(planned.positive_node_components[0].uniform_halvings, 3);
    assert_eq!(planned.span_transitions.len(), 2);
    assert!(planned.span_transitions.iter().all(Option::is_some));
    assert!(planned.all_satisfied());
}

/// An unblended corner remains stopped. Neither span has a positive boundary, so the
/// plan supplies no monotonic transitions and leaves rest-to-rest travel open.
#[test]
fn jerk_feasible_lookahead_preserves_exact_corner_stops() {
    let first = strict_segment!(p(0, 0), p(1, 0));
    let second = strict_segment!(p(1, 0), p(1, 1));
    let route = vec![
        FeedPathElement::Line(first.clone()),
        FeedPathElement::Line(second.clone()),
    ];
    let spans = vec![
        TangentSpan::from_line_segment(&first),
        TangentSpan::from_line_segment(&second),
    ];
    let limits = LookaheadFeedPlanningLimits {
        maximum_entry_feed: Real::zero(),
        maximum_corner_feeds: vec![r(8)],
        corner_radii: vec![Real::zero()],
        maximum_exit_feed: Real::zero(),
    };

    let planned = plan_jerk_feasible_lookahead_schedule(
        &route,
        &spans,
        &limits,
        r(8),
        r(64),
        r(1),
        3,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(planned.acceleration_plan.schedule.corner_feeds, vec![r(0)]);
    assert_eq!(planned.schedule.corner_feeds, vec![r(0)]);
    assert!(planned.positive_node_components.is_empty());
    assert!(planned.span_transitions.iter().all(Option::is_none));
    assert!(planned.all_satisfied());
}

/// Equal positive limits of eight on a unit span need no refinement. Require a retained
/// transition even with a zero halving budget.
#[test]
fn jerk_feasible_lookahead_keeps_constant_positive_feed_without_refinement() {
    let line = strict_segment!(p(0, 0), p(1, 0));
    let route = vec![FeedPathElement::Line(line.clone())];
    let spans = vec![TangentSpan::from_line_segment(&line)];
    let limits = LookaheadFeedPlanningLimits {
        maximum_entry_feed: r(8),
        maximum_corner_feeds: vec![],
        corner_radii: vec![],
        maximum_exit_feed: r(8),
    };

    let planned = plan_jerk_feasible_lookahead_schedule(
        &route,
        &spans,
        &limits,
        r(8),
        r(1),
        r(1),
        0,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(planned.schedule.entry_feed, r(8));
    assert_eq!(planned.schedule.exit_feed, r(8));
    assert_eq!(planned.positive_node_components.len(), 1);
    assert_eq!(planned.positive_node_components[0].first_node_index, 0);
    assert_eq!(planned.positive_node_components[0].last_node_index, 1);
    assert_eq!(planned.positive_node_components[0].uniform_halvings, 0);
    assert!(planned.span_transitions[0].is_some());
    assert!(planned.all_satisfied());
}

/// A stopped corner separates two straight joins. Their respective feeds of eight and
/// four reach one after three and two independent halvings.
#[test]
fn jerk_feasible_lookahead_refines_stop_separated_components_independently() {
    let first = strict_segment!(p(0, 0), p(1, 0));
    let second = strict_segment!(p(1, 0), p(2, 0));
    let third = strict_segment!(p(2, 0), p(2, 1));
    let fourth = strict_segment!(p(2, 1), p(2, 2));
    let route = vec![
        FeedPathElement::Line(first.clone()),
        FeedPathElement::Line(second.clone()),
        FeedPathElement::Line(third.clone()),
        FeedPathElement::Line(fourth.clone()),
    ];
    let spans = vec![
        TangentSpan::from_line_segment(&first),
        TangentSpan::from_line_segment(&second),
        TangentSpan::from_line_segment(&third),
        TangentSpan::from_line_segment(&fourth),
    ];
    let limits = LookaheadFeedPlanningLimits {
        maximum_entry_feed: Real::zero(),
        maximum_corner_feeds: vec![r(8), r(8), r(4)],
        corner_radii: vec![Real::zero(); 3],
        maximum_exit_feed: Real::zero(),
    };

    let planned = plan_jerk_feasible_lookahead_schedule(
        &route,
        &spans,
        &limits,
        r(8),
        r(64),
        r(1),
        3,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(
        planned.acceleration_plan.schedule.corner_feeds,
        vec![r(8), r(0), r(4)]
    );
    assert_eq!(planned.schedule.corner_feeds, vec![r(1), r(0), r(1)]);
    assert_eq!(planned.positive_node_components.len(), 2);
    assert_eq!(planned.positive_node_components[0].uniform_halvings, 3);
    assert_eq!(planned.positive_node_components[1].uniform_halvings, 2);
    assert!(planned.span_transitions.iter().all(Option::is_some));
    assert!(planned.all_satisfied());
}

/// Two halvings cannot certify the unit spans around a node initially at eight. Return
/// the refinement budget error without publishing a plan.
#[test]
fn jerk_feasible_lookahead_fails_closed_at_refinement_bound() {
    let first = strict_segment!(p(0, 0), p(1, 0));
    let second = strict_segment!(p(1, 0), p(2, 0));
    let route = vec![
        FeedPathElement::Line(first.clone()),
        FeedPathElement::Line(second.clone()),
    ];
    let spans = vec![
        TangentSpan::from_line_segment(&first),
        TangentSpan::from_line_segment(&second),
    ];
    let limits = LookaheadFeedPlanningLimits {
        maximum_entry_feed: Real::zero(),
        maximum_corner_feeds: vec![r(8)],
        corner_radii: vec![Real::zero()],
        maximum_exit_feed: Real::zero(),
    };

    assert_eq!(
        plan_jerk_feasible_lookahead_schedule(
            &route,
            &spans,
            &limits,
            r(8),
            r(64),
            r(1),
            2,
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        RouteCertificationError::JerkRefinementBudgetExceeded
    );
}

/// Two three-unit legs add six to the ten-unit baseline. Check each endpoint and certify
/// the resulting length of 16.
#[test]
fn single_detour_meander_adds_exact_length_and_certifies_target() {
    let source = strict_segment!(p(0, 0), p(10, 0));
    let meander =
        single_detour_meander(&source, r(6), OffsetSide::Left, PredicatePolicy::STRICT).unwrap();

    assert_eq!(meander.amplitude, r(3));
    assert_eq!(meander.segments.len(), 3);
    assert_eq!(meander.segments[0].start(), &p(0, 0));
    assert_eq!(meander.segments[0].end(), &p(0, 3));
    assert_eq!(meander.segments[1].start(), &p(0, 3));
    assert_eq!(meander.segments[1].end(), &p(10, 3));
    assert_eq!(meander.segments[2].start(), &p(10, 3));
    assert_eq!(meander.segments[2].end(), &p(10, 0));
    assert_eq!(
        meander.exact_axis_length(PredicatePolicy::STRICT).unwrap(),
        r(16)
    );
    assert!(
        meander
            .certify_target_length(r(16), PredicatePolicy::STRICT)
            .unwrap()
            .all_satisfied()
    );
}

/// A zero extension retains the original segment. Distinguish a negative request from an
/// unsupported diagonal base.
#[test]
fn single_detour_meander_handles_zero_and_rejects_invalid_inputs() {
    let source = strict_segment!(p(0, 0), p(10, 0));
    let diagonal = strict_segment!(p(0, 0), p(1, 1));

    let zero =
        single_detour_meander(&source, r(0), OffsetSide::Left, PredicatePolicy::STRICT).unwrap();
    assert_eq!(zero.segments, vec![source.clone()]);
    assert_eq!(
        zero.exact_axis_length(PredicatePolicy::STRICT).unwrap(),
        r(10)
    );
    assert_eq!(
        single_detour_meander(&source, r(-1), OffsetSide::Left, PredicatePolicy::STRICT)
            .unwrap_err(),
        MeanderError::NegativeExtraLength
    );
    assert_eq!(
        single_detour_meander(&diagonal, r(2), OffsetSide::Left, PredicatePolicy::STRICT)
            .unwrap_err(),
        MeanderError::UnsupportedSourceGeometry
    );
}

/// Divide twelve units into three equal windows and add two units on each outward and
/// return leg. Verify the 24-unit path length.
#[test]
fn multi_detour_meander_splits_source_and_certifies_exact_length() {
    let source = strict_segment!(p(0, 0), p(12, 0));
    let meander =
        multi_detour_meander(&source, r(12), 3, OffsetSide::Left, PredicatePolicy::STRICT).unwrap();

    assert_eq!(meander.bump_count, 3);
    assert_eq!(meander.amplitude, r(2));
    assert_eq!(meander.segments.len(), 9);
    assert_eq!(meander.segments[0].start(), &p(0, 0));
    assert_eq!(meander.segments[0].end(), &p(0, 2));
    assert_eq!(meander.segments[1].start(), &p(0, 2));
    assert_eq!(meander.segments[1].end(), &p(4, 2));
    assert_eq!(meander.segments[2].end(), &p(4, 0));
    assert_eq!(meander.segments[7].start(), &p(8, 2));
    assert_eq!(meander.segments[7].end(), &p(12, 2));
    assert_eq!(
        meander.exact_axis_length(PredicatePolicy::STRICT).unwrap(),
        r(24)
    );
    assert!(
        meander
            .certify_target_length(r(24), PredicatePolicy::STRICT)
            .unwrap()
            .all_satisfied()
    );
}

/// On a descending segment left means increasing x. Check both detours and distinguish
/// zero bumps from negative extension.
#[test]
fn multi_detour_meander_handles_vertical_reversed_and_rejects_bad_bumps() {
    let vertical = strict_segment!(p(0, 10), p(0, 0));
    let meander = multi_detour_meander(
        &vertical,
        r(8),
        2,
        OffsetSide::Left,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(meander.amplitude, r(2));
    assert_eq!(meander.segments.len(), 6);
    assert_eq!(meander.segments[0].start(), &p(0, 10));
    assert_eq!(meander.segments[0].end(), &p(2, 10));
    assert_eq!(meander.segments[1].end(), &p(2, 5));
    assert_eq!(meander.segments[5].end(), &p(0, 0));
    assert_eq!(
        meander.exact_axis_length(PredicatePolicy::STRICT).unwrap(),
        r(18)
    );
    assert_eq!(
        multi_detour_meander(
            &vertical,
            r(8),
            0,
            OffsetSide::Left,
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        MeanderError::ZeroBumps
    );
    assert_eq!(
        multi_detour_meander(
            &vertical,
            r(-1),
            2,
            OffsetSide::Left,
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        MeanderError::NegativeExtraLength
    );
}

/// Successive horizontal runs at heights 2, −2 and 2 must preserve the requested
/// twelve-unit extension.
#[test]
fn alternating_detour_meander_flips_sides_and_certifies_length() {
    let source = strict_segment!(p(0, 0), p(12, 0));
    let meander =
        alternating_detour_meander(&source, r(12), 3, OffsetSide::Left, PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(meander.bump_count, 3);
    assert_eq!(meander.amplitude, r(2));
    assert_eq!(meander.segments.len(), 9);
    assert_eq!(meander.segments[0].end(), &p(0, 2));
    assert_eq!(meander.segments[1].end(), &p(4, 2));
    assert_eq!(meander.segments[3].end(), &p(4, -2));
    assert_eq!(meander.segments[4].end(), &p(8, -2));
    assert_eq!(meander.segments[6].end(), &p(8, 2));
    assert_eq!(meander.segments[7].end(), &p(12, 2));
    assert_eq!(
        meander.exact_axis_length(PredicatePolicy::STRICT).unwrap(),
        r(24)
    );
    assert!(
        meander
            .certify_target_length(r(24), PredicatePolicy::STRICT)
            .unwrap()
            .all_satisfied()
    );
}

/// Keep the ordered amplitudes 1, 3 and 2 across three windows. Each contributes twice
/// its value to the total length.
#[test]
fn nonuniform_detour_meander_retains_amplitudes_and_certifies_length() {
    let source = strict_segment!(p(0, 0), p(12, 0));
    let meander = nonuniform_detour_meander(
        &source,
        vec![r(1), r(3), r(2)],
        OffsetSide::Left,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(meander.amplitudes, vec![r(1), r(3), r(2)]);
    assert_eq!(meander.extra_length, r(12));
    assert_eq!(meander.segments.len(), 9);
    assert_eq!(meander.segments[0].end(), &p(0, 1));
    assert_eq!(meander.segments[1].end(), &p(4, 1));
    assert_eq!(meander.segments[3].end(), &p(4, 3));
    assert_eq!(meander.segments[4].end(), &p(8, 3));
    assert_eq!(meander.segments[6].end(), &p(8, 2));
    assert_eq!(meander.segments[7].end(), &p(12, 2));
    assert_eq!(
        meander.exact_axis_length(PredicatePolicy::STRICT).unwrap(),
        r(24)
    );
    assert!(
        meander
            .certify_target_length(r(24), PredicatePolicy::STRICT)
            .unwrap()
            .all_satisfied()
    );
}

/// Reject absent or negative amplitudes. Two zero amplitudes retain a single original
/// segment with no added length.
#[test]
fn nonuniform_detour_meander_rejects_empty_and_negative_amplitudes() {
    let source = strict_segment!(p(0, 0), p(12, 0));

    assert_eq!(
        nonuniform_detour_meander(&source, vec![], OffsetSide::Left, PredicatePolicy::STRICT)
            .unwrap_err(),
        MeanderError::ZeroBumps
    );
    assert_eq!(
        nonuniform_detour_meander(
            &source,
            vec![r(1), r(-1)],
            OffsetSide::Left,
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        MeanderError::NegativeAmplitude
    );
    let zero = nonuniform_detour_meander(
        &source,
        vec![r(0), r(0)],
        OffsetSide::Left,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(zero.segments, vec![source]);
    assert_eq!(zero.extra_length, Real::zero());
}

/// A rectangle blocks the first upper detour. Keep the obstacle and chosen sides, then
/// replay the full length after switching that window.
#[test]
fn obstacle_aware_detour_meander_selects_clear_side_and_certifies_length() {
    let source = strict_segment!(p(0, 0), p(12, 0));
    let obstacle = MeanderObstacle {
        min: p(-1, 1),
        max: p(2, 3),
    };
    let routed = obstacle_aware_detour_meander(
        &source,
        r(12),
        3,
        OffsetSide::Left,
        vec![obstacle.clone()],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(
        routed.selected_sides,
        vec![OffsetSide::Right, OffsetSide::Left, OffsetSide::Left]
    );
    assert_eq!(routed.obstacles, vec![obstacle]);
    assert_eq!(routed.meander.bump_count, 3);
    assert_eq!(routed.meander.amplitude, r(2));
    assert_eq!(routed.meander.segments[0].end(), &p(0, -2));
    assert_eq!(routed.meander.segments[1].end(), &p(4, -2));
    assert_eq!(routed.meander.segments[3].end(), &p(4, 2));
    assert_eq!(
        routed
            .meander
            .exact_axis_length(PredicatePolicy::STRICT)
            .unwrap(),
        r(24)
    );
    assert!(
        routed
            .meander
            .certify_target_length(r(24), PredicatePolicy::STRICT)
            .unwrap()
            .all_satisfied()
    );
}

/// Check the exact first window and both blockage flags. Only that window must abandon
/// the preferred left side.
#[test]
fn meander_placement_slots_report_exact_side_blockage() {
    let source = strict_segment!(p(0, 0), p(12, 0));
    let obstacle = MeanderObstacle {
        min: p(-1, 1),
        max: p(3, 3),
    };
    let report = classify_meander_placement_slots(
        &source,
        r(2),
        3,
        OffsetSide::Left,
        vec![obstacle.clone()],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.source, source);
    assert_eq!(report.amplitude, r(2));
    assert_eq!(report.obstacles, vec![obstacle]);
    assert_eq!(report.slots.len(), 3);
    assert_eq!(report.slots[0].index, 0);
    assert_eq!(report.slots[0].base.start(), &p(0, 0));
    assert_eq!(report.slots[0].base.end(), &p(4, 0));
    assert_eq!(report.slots[0].amplitude, r(2));
    assert!(report.slots[0].preferred_blocked);
    assert!(!report.slots[0].opposite_blocked);
    assert_eq!(report.slots[0].selected_side, Some(OffsetSide::Right));
    assert_eq!(report.slots[1].selected_side, Some(OffsetSide::Left));
    assert_eq!(report.slots[2].selected_side, Some(OffsetSide::Left));
}

/// A unit disk at (2, 2) blocks the first upper run. Retain the disk and choose right,
/// left, left in window order.
#[test]
fn meander_keepout_slots_block_against_exact_circular_obstacles() {
    let source = strict_segment!(p(0, 0), p(12, 0));
    let keepout = MeanderKeepout::Circular {
        center: p(2, 2),
        radius: r(1),
    };
    let report = classify_meander_placement_slots_with_keepouts(
        &source,
        r(2),
        3,
        OffsetSide::Left,
        vec![keepout.clone()],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.source, source);
    assert_eq!(report.amplitude, r(2));
    assert_eq!(report.keepouts, vec![keepout]);
    assert_eq!(report.slots.len(), 3);
    assert!(report.slots[0].preferred_blocked);
    assert!(!report.slots[0].opposite_blocked);
    assert_eq!(report.slots[0].selected_side, Some(OffsetSide::Right));
    assert_eq!(report.slots[1].selected_side, Some(OffsetSide::Left));
    assert_eq!(report.slots[2].selected_side, Some(OffsetSide::Left));
}

/// A concave orthogonal keepout covers part of the first two preferred runs. Both must
/// switch while the third remains left.
#[test]
fn meander_keepout_slots_block_against_exact_orthogonal_polygons() {
    let source = strict_segment!(p(0, 0), p(12, 0));
    let keepout = MeanderKeepout::OrthogonalPolygon {
        vertices: vec![p(2, 1), p(7, 1), p(7, 3), p(5, 3), p(5, 5), p(2, 5)],
    };
    let report = classify_meander_placement_slots_with_keepouts(
        &source,
        r(2),
        3,
        OffsetSide::Left,
        vec![keepout.clone()],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.keepouts, vec![keepout]);
    assert_eq!(report.slots.len(), 3);
    assert!(report.slots[0].preferred_blocked);
    assert!(!report.slots[0].opposite_blocked);
    assert_eq!(report.slots[0].selected_side, Some(OffsetSide::Right));
    assert!(report.slots[1].preferred_blocked);
    assert!(!report.slots[1].opposite_blocked);
    assert_eq!(report.slots[1].selected_side, Some(OffsetSide::Right));
    assert_eq!(report.slots[2].selected_side, Some(OffsetSide::Left));
}

/// Route the first window below a circular keepout and retain the other preferred sides.
/// The candidate still certifies at length 24.
#[test]
fn keepout_aware_detour_meander_routes_around_round_keepouts() {
    let source = strict_segment!(p(0, 0), p(12, 0));
    let keepout = MeanderKeepout::Circular {
        center: p(2, 2),
        radius: r(1),
    };
    let routed = keepout_aware_detour_meander(
        &source,
        r(12),
        3,
        OffsetSide::Left,
        vec![keepout.clone()],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(
        routed.selected_sides,
        vec![OffsetSide::Right, OffsetSide::Left, OffsetSide::Left]
    );
    assert_eq!(routed.keepouts, vec![keepout]);
    assert_eq!(routed.meander.bump_count, 3);
    assert_eq!(routed.meander.amplitude, r(2));
    assert_eq!(routed.meander.segments[0].end(), &p(0, -2));
    assert_eq!(routed.meander.segments[1].end(), &p(4, -2));
    assert_eq!(
        routed
            .meander
            .exact_axis_length(PredicatePolicy::STRICT)
            .unwrap(),
        r(24)
    );
    assert!(
        routed
            .meander
            .certify_target_length(r(24), PredicatePolicy::STRICT)
            .unwrap()
            .all_satisfied()
    );
}

/// Two separated windows keep their own widths and amplitudes. Only the higher detour
/// meets the rectangular obstacle.
#[test]
fn meander_candidate_slots_accept_arbitrary_windows_and_amplitudes() {
    let first = MeanderPlacementCandidate {
        base: strict_segment!(p(0, 0), p(3, 0)),
        amplitude: r(1),
    };
    let second = MeanderPlacementCandidate {
        base: strict_segment!(p(5, 0), p(11, 0)),
        amplitude: r(3),
    };
    let obstacle = MeanderObstacle {
        min: p(4, 2),
        max: p(12, 4),
    };
    let report = classify_meander_candidate_slots(
        vec![first.clone(), second.clone()],
        OffsetSide::Left,
        vec![obstacle.clone()],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.obstacles, vec![obstacle]);
    assert_eq!(report.slots.len(), 2);
    assert_eq!(report.slots[0].base, first.base);
    assert_eq!(report.slots[0].amplitude, r(1));
    assert_eq!(report.slots[0].selected_side, Some(OffsetSide::Left));
    assert_eq!(report.slots[1].base, second.base);
    assert_eq!(report.slots[1].amplitude, r(3));
    assert!(report.slots[1].preferred_blocked);
    assert!(!report.slots[1].opposite_blocked);
    assert_eq!(report.slots[1].selected_side, Some(OffsetSide::Right));
}

/// Keep both the distant rectangle and the disk. The disk blocks the second preferred
/// run at height three.
#[test]
fn meander_candidate_slots_accept_mixed_keepout_shapes() {
    let first = MeanderPlacementCandidate {
        base: strict_segment!(p(0, 0), p(3, 0)),
        amplitude: r(1),
    };
    let second = MeanderPlacementCandidate {
        base: strict_segment!(p(5, 0), p(11, 0)),
        amplitude: r(3),
    };
    let keepouts = vec![
        MeanderKeepout::Rectangular(MeanderObstacle {
            min: p(20, 20),
            max: p(30, 30),
        }),
        MeanderKeepout::Circular {
            center: p(8, 3),
            radius: r(1),
        },
    ];
    let report = classify_meander_candidate_slots_with_keepouts(
        vec![first.clone(), second.clone()],
        OffsetSide::Left,
        keepouts.clone(),
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.keepouts, keepouts);
    assert_eq!(report.slots.len(), 2);
    assert_eq!(report.slots[0].selected_side, Some(OffsetSide::Left));
    assert!(report.slots[1].preferred_blocked);
    assert!(!report.slots[1].opposite_blocked);
    assert_eq!(report.slots[1].selected_side, Some(OffsetSide::Right));
}

/// Check separate diagnoses for a diagonal base, a negative amplitude and an empty
/// candidate list.
#[test]
fn meander_candidate_slots_reject_invalid_candidate_geometry() {
    let diagonal = MeanderPlacementCandidate {
        base: strict_segment!(p(0, 0), p(3, 2)),
        amplitude: r(1),
    };
    let negative = MeanderPlacementCandidate {
        base: strict_segment!(p(0, 0), p(3, 0)),
        amplitude: r(-1),
    };

    assert_eq!(
        classify_meander_candidate_slots(
            vec![diagonal],
            OffsetSide::Left,
            Vec::new(),
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        MeanderError::UnsupportedSourceGeometry
    );
    assert_eq!(
        classify_meander_candidate_slots(
            vec![negative],
            OffsetSide::Left,
            Vec::new(),
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        MeanderError::NegativeAmplitude
    );
    assert_eq!(
        classify_meander_candidate_slots(
            Vec::new(),
            OffsetSide::Left,
            Vec::new(),
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        MeanderError::ZeroBumps
    );
}

/// Obstacles on both sides leave one reportable window with both flags set and no
/// selected side.
#[test]
fn meander_placement_slots_report_conflicted_windows_without_committing_route() {
    let source = strict_segment!(p(0, 0), p(4, 0));
    let above = MeanderObstacle {
        min: p(-1, 1),
        max: p(5, 3),
    };
    let below = MeanderObstacle {
        min: p(-1, -3),
        max: p(5, -1),
    };
    let report = classify_meander_placement_slots(
        &source,
        r(2),
        1,
        OffsetSide::Left,
        vec![above, below],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.slots.len(), 1);
    assert!(report.slots[0].preferred_blocked);
    assert!(report.slots[0].opposite_blocked);
    assert_eq!(report.slots[0].selected_side, None);
}

/// Distinguish a blocked route from malformed box bounds, a negative radius, a diagonal
/// polygon edge and a self-crossing orthogonal polygon.
#[test]
fn obstacle_aware_detour_meander_rejects_blocked_or_invalid_keepouts() {
    let source = strict_segment!(p(0, 0), p(12, 0));
    let above = MeanderObstacle {
        min: p(-1, 1),
        max: p(5, 3),
    };
    let below = MeanderObstacle {
        min: p(-1, -3),
        max: p(5, -1),
    };
    assert_eq!(
        obstacle_aware_detour_meander(
            &source,
            r(12),
            3,
            OffsetSide::Left,
            vec![above, below],
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        MeanderError::ObstacleConflict
    );

    let invalid = MeanderObstacle {
        min: p(2, 0),
        max: p(1, 1),
    };
    assert_eq!(
        obstacle_aware_detour_meander(
            &source,
            r(12),
            3,
            OffsetSide::Left,
            vec![invalid],
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        MeanderError::InvalidObstacleBounds
    );

    let invalid_disc = MeanderKeepout::Circular {
        center: p(0, 0),
        radius: r(-1),
    };
    assert_eq!(
        classify_meander_placement_slots_with_keepouts(
            &source,
            r(2),
            1,
            OffsetSide::Left,
            vec![invalid_disc],
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        MeanderError::NegativeObstacleRadius
    );

    let diagonal_polygon = MeanderKeepout::OrthogonalPolygon {
        vertices: vec![p(0, 0), p(4, 2), p(4, 4), p(0, 4)],
    };
    assert_eq!(
        classify_meander_placement_slots_with_keepouts(
            &source,
            r(2),
            1,
            OffsetSide::Left,
            vec![diagonal_polygon],
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        MeanderError::InvalidObstaclePolygon
    );

    let self_intersecting_polygon = MeanderKeepout::OrthogonalPolygon {
        vertices: vec![
            p(0, 0),
            p(4, 0),
            p(4, 4),
            p(2, 4),
            p(2, -1),
            p(1, -1),
            p(1, 4),
            p(0, 4),
        ],
    };
    assert_eq!(
        classify_meander_placement_slots_with_keepouts(
            &source,
            r(2),
            1,
            OffsetSide::Left,
            vec![self_intersecting_polygon],
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        MeanderError::InvalidObstaclePolygon
    );
}

/// Convert tenths to a trace of width 3/5 at y = 1. Export must recover the exact record
/// with its original net and layer.
#[test]
fn specctra_grid_trace_import_preserves_exact_source_grid() {
    let record = specctra_grid_trace_record(SpecctraGridTraceRecord {
        net: NetId(7),
        layer: TraceLayer(3),
        start_x: 0,
        start_y: 10,
        end_x: 50,
        end_y: 10,
        width: 6,
        grid_denominator: 10,
    })
    .unwrap();
    let trace = import_specctra_trace_record(&record, PredicatePolicy::STRICT).unwrap();
    let exported = export_specctra_trace_record(&trace);

    assert_eq!(trace.net(), NetId(7));
    assert_eq!(trace.layer(), TraceLayer(3));
    assert_eq!(exported, record);
    assert_eq!(trace.swept().centerline().start(), &Point2::new(r(0), r(1)));
    assert_eq!(trace.swept().centerline().end(), &Point2::new(r(5), r(1)));
    assert_eq!(
        trace.swept().width(),
        &Real::new(Rational::fraction(3, 5).unwrap())
    );
}

/// A zero grid denominator prevents conversion. A negative width fails the trace import
/// path with its own diagnostic.
#[test]
fn specctra_route_import_rejects_invalid_grid_and_negative_width() {
    let invalid_grid = specctra_grid_trace_record(SpecctraGridTraceRecord {
        net: NetId(1),
        layer: TraceLayer(0),
        start_x: 0,
        start_y: 0,
        end_x: 1,
        end_y: 0,
        width: 1,
        grid_denominator: 0,
    })
    .expect_err("zero source grid must be rejected");
    let negative_width = specctra_grid_trace_record(SpecctraGridTraceRecord {
        net: NetId(1),
        layer: TraceLayer(0),
        start_x: 0,
        start_y: 0,
        end_x: 1,
        end_y: 0,
        width: -1,
        grid_denominator: 1,
    })
    .and_then(|record| import_specctra_trace_record(&record, PredicatePolicy::STRICT))
    .expect_err("negative trace width must be rejected");

    assert_eq!(invalid_grid, SpecctraImportError::InvalidGrid);
    assert_eq!(
        negative_width,
        SpecctraImportError::Width(hyperpath::DimensionError::Negative)
    );
}

/// Import a nonplated via on layers one through four from tenths. Verify the signed
/// center coordinates, both diameters and drill intent.
#[test]
fn specctra_grid_via_import_preserves_exact_source_grid() {
    let record = specctra_grid_via_record(SpecctraGridViaRecord {
        net: NetId(7),
        start_layer: TraceLayer(1),
        end_layer: TraceLayer(4),
        x: 25,
        y: -50,
        land_diameter: 12,
        drill_diameter: 6,
        drill_intent: ViaDrillIntent::NonPlated,
        grid_denominator: 10,
    })
    .unwrap();
    let via = import_specctra_via_record(&record, PredicatePolicy::STRICT).unwrap();

    assert_eq!(via.net(), NetId(7));
    assert_eq!(via.start_layer(), TraceLayer(1));
    assert_eq!(via.end_layer(), TraceLayer(4));
    assert_eq!(
        via.center(),
        &Point2::new(r(2) + Real::new(Rational::fraction(1, 2).unwrap()), r(-5))
    );
    assert_eq!(
        via.land_diameter(),
        &Real::new(Rational::fraction(6, 5).unwrap())
    );
    assert_eq!(
        via.drill_diameter().unwrap(),
        &Real::new(Rational::fraction(3, 5).unwrap())
    );
    assert_eq!(record.drill_intent, ViaDrillIntent::NonPlated);
    assert_eq!(via.drill_intent(), ViaDrillIntent::NonPlated);
}

/// Check independent import failures for descending layer order and a negative drill
/// diameter.
#[test]
fn specctra_grid_via_import_rejects_invalid_geometry() {
    let reversed = specctra_grid_via_record(SpecctraGridViaRecord {
        net: NetId(1),
        start_layer: TraceLayer(3),
        end_layer: TraceLayer(1),
        x: 0,
        y: 0,
        land_diameter: 10,
        drill_diameter: 4,
        drill_intent: ViaDrillIntent::Plated,
        grid_denominator: 1,
    })
    .and_then(|record| import_specctra_via_record(&record, PredicatePolicy::STRICT))
    .unwrap_err();
    let negative_drill = specctra_grid_via_record(SpecctraGridViaRecord {
        net: NetId(1),
        start_layer: TraceLayer(0),
        end_layer: TraceLayer(1),
        x: 0,
        y: 0,
        land_diameter: 10,
        drill_diameter: -4,
        drill_intent: ViaDrillIntent::Plated,
        grid_denominator: 1,
    })
    .and_then(|record| import_specctra_via_record(&record, PredicatePolicy::STRICT))
    .unwrap_err();

    assert_eq!(
        reversed,
        SpecctraImportError::Via(hyperpath::ViaError::ReversedLayerSpan)
    );
    assert_eq!(
        negative_drill,
        SpecctraImportError::Via(hyperpath::ViaError::Drill(
            hyperpath::DimensionError::Negative
        ))
    );
}

/// Round-trip two wires with different denominators and signed coordinates, then check
/// that import preserves trace order and identifiers.
#[test]
fn specctra_grid_route_text_round_trips_canonical_records() {
    let records = vec![
        SpecctraGridTraceRecord {
            net: NetId(7),
            layer: TraceLayer(3),
            start_x: 0,
            start_y: 10,
            end_x: 50,
            end_y: 10,
            width: 6,
            grid_denominator: 10,
        },
        SpecctraGridTraceRecord {
            net: NetId(8),
            layer: TraceLayer(4),
            start_x: -2,
            start_y: 3,
            end_x: 9,
            end_y: -11,
            width: 1,
            grid_denominator: 100,
        },
    ];

    let text = serialize_specctra_grid_trace_records(&records);
    let parsed = parse_specctra_grid_trace_records(&text).unwrap();
    let route = import_specctra_text_route(&text, PredicatePolicy::STRICT).unwrap();

    assert_eq!(parsed, records);
    assert_eq!(route.traces().len(), 2);
    assert_eq!(route.traces()[0].net(), NetId(7));
    assert_eq!(route.traces()[1].layer(), TraceLayer(4));
}

/// A plated via at the wire endpoint keeps its layer span and intent when parsed and
/// imported beside the trace.
#[test]
fn specctra_grid_route_text_round_trips_vias_and_wires() {
    let wire = SpecctraGridTraceRecord {
        net: NetId(7),
        layer: TraceLayer(3),
        start_x: 0,
        start_y: 10,
        end_x: 50,
        end_y: 10,
        width: 6,
        grid_denominator: 10,
    };
    let via = SpecctraGridViaRecord {
        net: NetId(7),
        start_layer: TraceLayer(0),
        end_layer: TraceLayer(3),
        x: 50,
        y: 10,
        land_diameter: 12,
        drill_diameter: 6,
        drill_intent: ViaDrillIntent::Plated,
        grid_denominator: 10,
    };
    let text = serialize_specctra_grid_route_records(&hyperpath::SpecctraGridRouteRecords {
        net_aliases: Vec::new(),
        layer_aliases: Vec::new(),
        traces: vec![wire],
        vias: vec![via],
        arcs: Vec::new(),
        keepouts: Vec::new(),
        rules: Vec::new(),
    });
    let parsed = parse_specctra_grid_route_records(&text).unwrap();
    let route = import_specctra_text_route(&text, PredicatePolicy::STRICT).unwrap();

    assert_eq!(parsed.traces, vec![wire]);
    assert_eq!(parsed.vias, vec![via]);
    assert_eq!(route.traces().len(), 1);
    assert_eq!(route.vias().len(), 1);
    assert_eq!(route.vias()[0].start_layer(), TraceLayer(0));
    assert_eq!(route.vias()[0].end_layer(), TraceLayer(3));
    assert_eq!(route.vias()[0].drill_intent(), ViaDrillIntent::Plated);
}

/// An east-to-north quarter turn on a half-unit grid must import as an arc of radius
/// five and width two with no straight trace.
#[test]
fn specctra_grid_arc_wire_round_trips_and_retains_exact_arc() {
    let arc = SpecctraGridArcWireRecord {
        net: NetId(9),
        layer: TraceLayer(2),
        center_x: 0,
        center_y: 0,
        start_x: 10,
        start_y: 0,
        end_x: 0,
        end_y: 10,
        radius: 10,
        direction: ArcDirection::Ccw,
        width: 4,
        grid_denominator: 2,
    };
    let text = serialize_specctra_grid_arc_wire_records(&[arc]);
    let parsed = parse_specctra_grid_route_records(&text).unwrap();
    let exact = specctra_grid_arc_wire_record(arc, PredicatePolicy::STRICT).unwrap();
    let imported = import_specctra_arc_wire_record(&exact, PredicatePolicy::STRICT).unwrap();
    let route = import_specctra_text_route(&text, PredicatePolicy::STRICT).unwrap();

    assert_eq!(parsed.arcs, vec![arc]);
    assert!(parsed.traces.is_empty());
    assert_eq!(exact.net, NetId(9));
    assert_eq!(exact.layer, TraceLayer(2));
    assert_eq!(exact.width, r(2));
    assert_eq!(exact.arc.center(), &p(0, 0));
    assert_eq!(exact.arc.radius(), &r(5));
    assert_eq!(exact.arc.start(), &p(5, 0));
    assert_eq!(exact.arc.end(), &p(0, 5));
    assert_eq!(
        imported.arc.facts().sweep_class,
        ExplicitArcSweepClass::LessThanHalfTurn
    );
    assert_eq!(route.arcs().len(), 1);
    assert_eq!(route.arcs()[0].width.value(), &r(2));
    assert!(route.traces().is_empty());
}

/// Keep a wire and its following arc separate through serialization and import. Verify
/// the center in model coordinates.
#[test]
fn specctra_grid_route_text_round_trips_mixed_arc_records() {
    let wire = SpecctraGridTraceRecord {
        net: NetId(7),
        layer: TraceLayer(3),
        start_x: 0,
        start_y: 10,
        end_x: 50,
        end_y: 10,
        width: 6,
        grid_denominator: 10,
    };
    let arc = SpecctraGridArcWireRecord {
        net: NetId(7),
        layer: TraceLayer(3),
        center_x: 50,
        center_y: 20,
        start_x: 50,
        start_y: 10,
        end_x: 60,
        end_y: 20,
        radius: 10,
        direction: ArcDirection::Ccw,
        width: 6,
        grid_denominator: 10,
    };
    let text = serialize_specctra_grid_route_records(&hyperpath::SpecctraGridRouteRecords {
        net_aliases: Vec::new(),
        layer_aliases: Vec::new(),
        traces: vec![wire],
        vias: Vec::new(),
        arcs: vec![arc],
        keepouts: Vec::new(),
        rules: Vec::new(),
    });
    let parsed = parse_specctra_grid_route_records(&text).unwrap();
    let route = import_specctra_text_route(&text, PredicatePolicy::STRICT).unwrap();

    assert_eq!(parsed.traces, vec![wire]);
    assert_eq!(parsed.arcs, vec![arc]);
    assert_eq!(route.traces().len(), 1);
    assert_eq!(route.arcs().len(), 1);
    assert_eq!(route.arcs()[0].arc.center(), &p(5, 2));
}

/// Round-trip a scoped box, an unscoped disk and a concave orthogonal polygon. Check the
/// exact geometry after grid conversion and the dedicated serializer.
#[test]
fn specctra_grid_route_text_round_trips_retained_keepouts() {
    let rect = SpecctraGridKeepoutRecord {
        layer: Some(TraceLayer(2)),
        shape: SpecctraGridKeepoutShape::Rect {
            min_x: -10,
            min_y: 0,
            max_x: 20,
            max_y: 30,
        },
        grid_denominator: 10,
    };
    let circle = SpecctraGridKeepoutRecord {
        layer: None,
        shape: SpecctraGridKeepoutShape::Circle {
            x: 25,
            y: 30,
            radius: 5,
        },
        grid_denominator: 10,
    };
    let polygon = SpecctraGridKeepoutRecord {
        layer: Some(TraceLayer(1)),
        shape: SpecctraGridKeepoutShape::Polygon {
            vertices: vec![(0, 0), (60, 0), (60, 20), (20, 20), (20, 60), (0, 60)],
        },
        grid_denominator: 10,
    };
    let text = serialize_specctra_grid_route_records(&hyperpath::SpecctraGridRouteRecords {
        net_aliases: Vec::new(),
        layer_aliases: Vec::new(),
        traces: Vec::new(),
        vias: Vec::new(),
        arcs: Vec::new(),
        keepouts: vec![rect.clone(), circle.clone(), polygon.clone()],
        rules: Vec::new(),
    });
    let parsed = parse_specctra_grid_route_records(&text).unwrap();

    assert_eq!(
        parsed.keepouts,
        vec![rect.clone(), circle.clone(), polygon.clone()]
    );
    let exact_rect = specctra_grid_keepout_record(rect.clone(), PredicatePolicy::STRICT).unwrap();
    let exact_circle =
        specctra_grid_keepout_record(circle.clone(), PredicatePolicy::STRICT).unwrap();
    let exact_polygon =
        specctra_grid_keepout_record(polygon.clone(), PredicatePolicy::STRICT).unwrap();
    assert_eq!(exact_rect.layer, Some(TraceLayer(2)));
    assert_eq!(
        exact_rect.keepout,
        MeanderKeepout::Rectangular(MeanderObstacle {
            min: pq(-10, 10, 0, 10),
            max: pq(20, 10, 30, 10),
        })
    );
    assert_eq!(
        exact_circle.keepout,
        MeanderKeepout::Circular {
            center: pq(25, 10, 30, 10),
            radius: rq(5, 10),
        }
    );
    assert_eq!(exact_polygon.layer, Some(TraceLayer(1)));
    assert_eq!(
        exact_polygon.keepout,
        MeanderKeepout::OrthogonalPolygon {
            vertices: vec![
                pq(0, 10, 0, 10),
                pq(60, 10, 0, 10),
                pq(60, 10, 20, 10),
                pq(20, 10, 20, 10),
                pq(20, 10, 60, 10),
                pq(0, 10, 60, 10),
            ],
        }
    );
    assert_eq!(
        import_specctra_keepout_record(&exact_circle),
        exact_circle.keepout
    );
    assert_eq!(
        import_specctra_keepout_record(&exact_polygon),
        exact_polygon.keepout
    );
    assert_eq!(
        serialize_specctra_grid_keepout_records(&[rect, circle, polygon]),
        text
    );
}

/// Retain a net-and-layer rule and a global rule in order. Convert their width and
/// clearance using each rule's own denominator.
#[test]
fn specctra_grid_route_text_round_trips_retained_route_rules() {
    let scoped = SpecctraGridRouteRuleRecord {
        net: Some(NetId(7)),
        layer: Some(TraceLayer(3)),
        clearance: 6,
        width: 8,
        grid_denominator: 10,
    };
    let global = SpecctraGridRouteRuleRecord {
        net: None,
        layer: None,
        clearance: 4,
        width: 5,
        grid_denominator: 20,
    };
    let text = serialize_specctra_grid_route_records(&hyperpath::SpecctraGridRouteRecords {
        net_aliases: Vec::new(),
        layer_aliases: Vec::new(),
        traces: Vec::new(),
        vias: Vec::new(),
        arcs: Vec::new(),
        keepouts: Vec::new(),
        rules: vec![scoped, global],
    });
    let parsed = parse_specctra_grid_route_records(&text).unwrap();

    assert_eq!(parsed.rules, vec![scoped, global]);
    let exact_scoped = specctra_grid_route_rule_record(scoped).unwrap();
    let exact_global = specctra_grid_route_rule_record(global).unwrap();
    assert_eq!(exact_scoped.net, Some(NetId(7)));
    assert_eq!(exact_scoped.layer, Some(TraceLayer(3)));
    assert_eq!(exact_scoped.clearance, rq(6, 10));
    assert_eq!(exact_scoped.width, rq(8, 10));
    assert_eq!(exact_global.net, None);
    assert_eq!(exact_global.layer, None);
    assert_eq!(exact_global.clearance, rq(4, 20));
    assert_eq!(exact_global.width, rq(5, 20));
    assert_eq!(
        serialize_specctra_grid_route_rule_records(&[scoped, global]),
        text
    );
}

/// The trace selects the joint net and layer rule while the arc on another layer uses
/// the net rule. Check the chosen indices and effective limits.
#[test]
fn specctra_route_rule_audit_selects_scoped_width_rules_for_traces_and_arcs() {
    let trace = specctra_grid_trace_record(SpecctraGridTraceRecord {
        net: NetId(7),
        layer: TraceLayer(3),
        start_x: 0,
        start_y: 0,
        end_x: 10,
        end_y: 0,
        width: 8,
        grid_denominator: 10,
    })
    .unwrap();
    let arc = specctra_grid_arc_wire_record(
        SpecctraGridArcWireRecord {
            net: NetId(7),
            layer: TraceLayer(4),
            center_x: 0,
            center_y: 0,
            start_x: 10,
            start_y: 0,
            end_x: 0,
            end_y: 10,
            radius: 10,
            direction: ArcDirection::Ccw,
            width: 9,
            grid_denominator: 10,
        },
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let rules = [
        SpecctraGridRouteRuleRecord {
            net: None,
            layer: None,
            clearance: 2,
            width: 4,
            grid_denominator: 10,
        },
        SpecctraGridRouteRuleRecord {
            net: None,
            layer: Some(TraceLayer(3)),
            clearance: 3,
            width: 6,
            grid_denominator: 10,
        },
        SpecctraGridRouteRuleRecord {
            net: Some(NetId(7)),
            layer: None,
            clearance: 4,
            width: 7,
            grid_denominator: 10,
        },
        SpecctraGridRouteRuleRecord {
            net: Some(NetId(7)),
            layer: Some(TraceLayer(3)),
            clearance: 5,
            width: 8,
            grid_denominator: 10,
        },
    ]
    .into_iter()
    .map(specctra_grid_route_rule_record)
    .collect::<Result<Vec<_>, _>>()
    .unwrap();
    let report = audit_specctra_route_rule_widths(
        std::slice::from_ref(&trace),
        std::slice::from_ref(&arc),
        &rules,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert!(report.all_widths_certified());
    assert_eq!(report.first_width_violation(), None);
    assert_eq!(report.items.len(), 2);
    assert_eq!(report.items[0].item_kind, SpecctraRouteRuleItemKind::Trace);
    assert_eq!(
        report.items[0].selected_scope,
        Some(SpecctraRouteRuleScopeClass::NetLayer)
    );
    assert_eq!(report.items[0].selected_rule_indices, vec![3]);
    assert_eq!(report.items[0].effective_width, Some(rq(8, 10)));
    assert_eq!(report.items[0].effective_clearance, Some(rq(5, 10)));
    assert_eq!(
        report.items[0].width_status,
        SpecctraRouteRuleWidthStatus::Certified
    );
    assert_eq!(report.items[1].item_kind, SpecctraRouteRuleItemKind::Arc);
    assert_eq!(
        report.items[1].selected_scope,
        Some(SpecctraRouteRuleScopeClass::Net)
    );
    assert_eq!(report.items[1].selected_rule_indices, vec![2]);
    assert_eq!(report.items[1].effective_width, Some(rq(7, 10)));
}

/// Distinguish a ruled trace below minimum width from an unruled trace and reject a
/// negative rule value before issuing an audit.
#[test]
fn specctra_route_rule_audit_reports_width_violations_unruled_items_and_bad_inputs() {
    let trace = specctra_grid_trace_record(SpecctraGridTraceRecord {
        net: NetId(9),
        layer: TraceLayer(2),
        start_x: 0,
        start_y: 0,
        end_x: 10,
        end_y: 0,
        width: 4,
        grid_denominator: 10,
    })
    .unwrap();
    let matching_rule = specctra_grid_route_rule_record(SpecctraGridRouteRuleRecord {
        net: Some(NetId(9)),
        layer: Some(TraceLayer(2)),
        clearance: 3,
        width: 6,
        grid_denominator: 10,
    })
    .unwrap();
    let unmatching_rule = specctra_grid_route_rule_record(SpecctraGridRouteRuleRecord {
        net: Some(NetId(1)),
        layer: Some(TraceLayer(2)),
        clearance: 1,
        width: 1,
        grid_denominator: 10,
    })
    .unwrap();

    let violation = audit_specctra_route_rule_widths(
        std::slice::from_ref(&trace),
        &[],
        std::slice::from_ref(&matching_rule),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(!violation.all_widths_certified());
    assert_eq!(
        violation.items[0].width_status,
        SpecctraRouteRuleWidthStatus::Violation
    );
    assert_eq!(violation.first_width_violation().unwrap().item_index, 0);

    let unruled = audit_specctra_route_rule_widths(
        std::slice::from_ref(&trace),
        &[],
        std::slice::from_ref(&unmatching_rule),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(unruled.has_unruled_item());
    assert_eq!(
        unruled.items[0].width_status,
        SpecctraRouteRuleWidthStatus::NoApplicableRule
    );

    let bad_rule = hyperpath::SpecctraRouteRuleRecord {
        net: None,
        layer: None,
        clearance: r(0),
        width: r(-1),
    };
    assert_eq!(
        audit_specctra_route_rule_widths(&[trace], &[], &[bad_rule], PredicatePolicy::STRICT)
            .unwrap_err(),
        SpecctraRouteRuleAuditError::NegativeRuleValue {
            rule_index: 0,
            field: hyperpath::SpecctraRuleField::Width
        }
    );
}

/// Each of three trace pairs inherits clearance five. Only the pair with centerline gap
/// ten clears it. Locate the first failing pair.
#[test]
fn specctra_trace_rule_clearance_audit_replays_pairwise_retained_clearances() {
    let traces = [
        SpecctraGridTraceRecord {
            net: NetId(1),
            layer: TraceLayer(0),
            start_x: 0,
            start_y: 0,
            end_x: 20,
            end_y: 0,
            width: 2,
            grid_denominator: 1,
        },
        SpecctraGridTraceRecord {
            net: NetId(2),
            layer: TraceLayer(0),
            start_x: 0,
            start_y: 10,
            end_x: 20,
            end_y: 10,
            width: 2,
            grid_denominator: 1,
        },
        SpecctraGridTraceRecord {
            net: NetId(3),
            layer: TraceLayer(0),
            start_x: 0,
            start_y: 4,
            end_x: 20,
            end_y: 4,
            width: 2,
            grid_denominator: 1,
        },
    ]
    .into_iter()
    .map(specctra_grid_trace_record)
    .collect::<Result<Vec<_>, _>>()
    .unwrap();
    let rules = [
        SpecctraGridRouteRuleRecord {
            net: None,
            layer: None,
            clearance: 1,
            width: 2,
            grid_denominator: 1,
        },
        SpecctraGridRouteRuleRecord {
            net: Some(NetId(1)),
            layer: Some(TraceLayer(0)),
            clearance: 5,
            width: 2,
            grid_denominator: 1,
        },
        SpecctraGridRouteRuleRecord {
            net: Some(NetId(2)),
            layer: Some(TraceLayer(0)),
            clearance: 4,
            width: 2,
            grid_denominator: 1,
        },
        SpecctraGridRouteRuleRecord {
            net: Some(NetId(3)),
            layer: Some(TraceLayer(0)),
            clearance: 5,
            width: 2,
            grid_denominator: 1,
        },
    ]
    .into_iter()
    .map(specctra_grid_route_rule_record)
    .collect::<Result<Vec<_>, _>>()
    .unwrap();

    let report =
        audit_specctra_trace_rule_clearances(&traces, &rules, PredicatePolicy::STRICT).unwrap();

    assert_eq!(report.item_audits.len(), 3);
    assert_eq!(report.pairs.len(), 3);
    assert!(!report.all_clearances_certified());
    assert_eq!(report.pairs[0].first_index, 0);
    assert_eq!(report.pairs[0].second_index, 1);
    assert_eq!(report.pairs[0].required_clearance, Some(r(5)));
    assert_eq!(
        report.pairs[0].status,
        SpecctraRouteRuleTraceClearanceStatus::CertifiedClear
    );
    assert_eq!(
        report.pairs[0].clearance_report.as_ref().unwrap().axis_gap,
        Some(r(10))
    );
    assert_eq!(report.pairs[1].required_clearance, Some(r(5)));
    assert_eq!(
        report.pairs[1].status,
        SpecctraRouteRuleTraceClearanceStatus::ClearanceViolation
    );
    assert_eq!(report.first_clearance_violation().unwrap().second_index, 2);
    assert_eq!(report.pairs[2].required_clearance, Some(r(5)));
    assert_eq!(
        report.pairs[2].status,
        SpecctraRouteRuleTraceClearanceStatus::ClearanceViolation
    );
}

/// A rule on another net leaves no applicable clearance report. A ruled same-net pair is
/// exempt, and invalid trace width still fails validation.
#[test]
fn specctra_trace_rule_clearance_audit_reports_unruled_same_net_and_bad_inputs() {
    let first = specctra_grid_trace_record(SpecctraGridTraceRecord {
        net: NetId(1),
        layer: TraceLayer(0),
        start_x: 0,
        start_y: 0,
        end_x: 20,
        end_y: 0,
        width: 2,
        grid_denominator: 1,
    })
    .unwrap();
    let second = specctra_grid_trace_record(SpecctraGridTraceRecord {
        net: NetId(2),
        layer: TraceLayer(0),
        start_x: 0,
        start_y: 10,
        end_x: 20,
        end_y: 10,
        width: 2,
        grid_denominator: 1,
    })
    .unwrap();
    let wrong_net_rule = specctra_grid_route_rule_record(SpecctraGridRouteRuleRecord {
        net: Some(NetId(9)),
        layer: Some(TraceLayer(0)),
        clearance: 1,
        width: 1,
        grid_denominator: 1,
    })
    .unwrap();
    let unruled = audit_specctra_trace_rule_clearances(
        &[first.clone(), second.clone()],
        std::slice::from_ref(&wrong_net_rule),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(unruled.has_unruled_pair());
    assert_eq!(
        unruled.pairs[0].status,
        SpecctraRouteRuleTraceClearanceStatus::NoApplicableRule
    );
    assert_eq!(unruled.pairs[0].clearance_report, None);

    let same_net_second = specctra_grid_trace_record(SpecctraGridTraceRecord {
        net: NetId(1),
        layer: TraceLayer(0),
        start_x: 0,
        start_y: 1,
        end_x: 20,
        end_y: 1,
        width: 2,
        grid_denominator: 1,
    })
    .unwrap();
    let global_rule = specctra_grid_route_rule_record(SpecctraGridRouteRuleRecord {
        net: None,
        layer: None,
        clearance: 8,
        width: 1,
        grid_denominator: 1,
    })
    .unwrap();
    let same_net = audit_specctra_trace_rule_clearances(
        &[first.clone(), same_net_second],
        std::slice::from_ref(&global_rule),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert!(same_net.all_clearances_certified());
    assert_eq!(
        same_net.pairs[0].status,
        SpecctraRouteRuleTraceClearanceStatus::NotApplicable
    );

    let negative_width = SpecctraTraceRecord {
        net: NetId(1),
        layer: TraceLayer(0),
        start: p(0, 0),
        end: p(1, 0),
        width: r(-1),
    };
    assert_eq!(
        audit_specctra_trace_rule_clearances(
            &[negative_width],
            std::slice::from_ref(&global_rule),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        SpecctraRouteRuleAuditError::RouteWidth {
            item_kind: SpecctraRouteRuleItemKind::Trace,
            item_index: 0,
            error: hyperpath::DimensionError::Negative
        }
    );
}

/// Preserve net and layer names beside the integer wire record. Import must retain the
/// numeric net even with an alias.
#[test]
fn specctra_grid_route_text_round_trips_net_aliases() {
    let alias = SpecctraNetAlias {
        net: NetId(7),
        name: "USB_DP".to_owned(),
    };
    let layer_alias = SpecctraLayerAlias {
        layer: TraceLayer(3),
        name: "F_Cu".to_owned(),
    };
    let wire = SpecctraGridTraceRecord {
        net: NetId(7),
        layer: TraceLayer(3),
        start_x: 0,
        start_y: 10,
        end_x: 50,
        end_y: 10,
        width: 6,
        grid_denominator: 10,
    };
    let text = serialize_specctra_grid_route_records(&hyperpath::SpecctraGridRouteRecords {
        net_aliases: vec![alias.clone()],
        layer_aliases: vec![layer_alias.clone()],
        traces: vec![wire],
        vias: Vec::new(),
        arcs: Vec::new(),
        keepouts: Vec::new(),
        rules: Vec::new(),
    });
    let parsed = parse_specctra_grid_route_records(&text).unwrap();
    let route = import_specctra_text_route(&text, PredicatePolicy::STRICT).unwrap();

    assert_eq!(parsed.net_aliases, vec![alias]);
    assert_eq!(parsed.layer_aliases, vec![layer_alias]);
    assert_eq!(parsed.traces, vec![wire]);
    assert_eq!(route.traces()[0].net(), NetId(7));
}

/// Read quoted aliases and a nonplated via under nested session metadata. Ignore
/// comments and unrelated placement data and reparse the retained records.
#[test]
fn specctra_grid_route_text_parses_quoted_aliases_comments_and_envelopes() {
    let input = r#"
        (session "demo board"
          ; unrelated DSN/SES metadata must not affect retained route objects
          (placement (component U1 (at 10 20)))
          (autoroute
            (routes
              (net 7 "USB DP")
              (layer 3 "F.Cu signal")
              (wire (net 7) (layer 3) (start 0 10) (end 50 10) (width 6) (grid 10))
              (via (net 7) (layers 0 3) (at 50 10) (land 12) (drill 6)
                   (intent nonplated) (grid 10)))))"#;

    let parsed = parse_specctra_grid_route_records(input).unwrap();
    let route = import_specctra_text_route(input, PredicatePolicy::STRICT).unwrap();
    let serialized = serialize_specctra_grid_route_records(&parsed);
    let reparsed = parse_specctra_grid_route_records(&serialized).unwrap();

    assert_eq!(
        parsed.net_aliases,
        vec![SpecctraNetAlias {
            net: NetId(7),
            name: "USB DP".to_owned()
        }]
    );
    assert_eq!(
        parsed.layer_aliases,
        vec![SpecctraLayerAlias {
            layer: TraceLayer(3),
            name: "F.Cu signal".to_owned()
        }]
    );
    assert_eq!(parsed.traces.len(), 1);
    assert_eq!(parsed.vias.len(), 1);
    assert!(parsed.arcs.is_empty());
    assert_eq!(parsed.vias[0].drill_intent, ViaDrillIntent::NonPlated);
    assert_eq!(route.traces().len(), 1);
    assert_eq!(route.vias().len(), 1);
    assert!(route.arcs().is_empty());
    assert_eq!(reparsed, parsed);
}

/// Lower four path vertices into three directed wires sharing net, layer, width and
/// grid. Confirm a physical width of two after import.
#[test]
fn specctra_path_wire_lowers_to_exact_consecutive_segments() {
    let text = "(pcb \"board\" (library ignored) (routes \
        (wire (net 3) (path 2 8 0 0 10 0 10 10 -5 10) (grid 4))))";
    let parsed = parse_specctra_grid_route_records(text).unwrap();
    let route = import_specctra_text_route(text, PredicatePolicy::STRICT).unwrap();

    assert_eq!(
        parsed.traces,
        vec![
            SpecctraGridTraceRecord {
                net: NetId(3),
                layer: TraceLayer(2),
                start_x: 0,
                start_y: 0,
                end_x: 10,
                end_y: 0,
                width: 8,
                grid_denominator: 4,
            },
            SpecctraGridTraceRecord {
                net: NetId(3),
                layer: TraceLayer(2),
                start_x: 10,
                start_y: 0,
                end_x: 10,
                end_y: 10,
                width: 8,
                grid_denominator: 4,
            },
            SpecctraGridTraceRecord {
                net: NetId(3),
                layer: TraceLayer(2),
                start_x: 10,
                start_y: 10,
                end_x: -5,
                end_y: 10,
                width: 8,
                grid_denominator: 4,
            },
        ]
    );
    assert_eq!(route.traces().len(), 3);
    assert_eq!(route.traces()[0].swept().width(), &r(2));
}

/// Exercise malformed records, invalid grids, alias collisions, rejected geometry and
/// negative rule values. Omitted drill intent remains unspecified and an unknown token
/// fails.
#[test]
fn specctra_grid_route_text_rejects_malformed_and_invalid_routes() {
    assert_eq!(
        parse_specctra_grid_trace_records("(routes (wire (net 1)))").unwrap_err(),
        SpecctraParseError::InvalidSyntax
    );
    assert_eq!(
        parse_specctra_grid_trace_records(
            "(routes (wire (net 1) (layer 0) (start 0 0) (end 1 0) (width 1) (grid 0)))"
        )
        .unwrap_err(),
        SpecctraParseError::InvalidGrid
    );
    assert_eq!(
        import_specctra_text_route(
            "(routes (wire (net 1) (layer 0) (start 0 0) (end 1 0) (width -1) (grid 1)))",
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        SpecctraParseError::Width(hyperpath::DimensionError::Negative)
    );
    assert_eq!(
        import_specctra_text_route(
            "(routes (via (net 1) (layers 2 0) (at 0 0) (land 10) (drill 4) (grid 1)))",
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        SpecctraParseError::Via(hyperpath::ViaError::ReversedLayerSpan)
    );
    assert_eq!(
        import_specctra_text_route(
            "(routes (via (net 1) (layers 0 1) (at 0 0) (land 10) (drill -4) (grid 1)))",
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        SpecctraParseError::Via(hyperpath::ViaError::Drill(
            hyperpath::DimensionError::Negative
        ))
    );
    assert_eq!(
        parse_specctra_grid_route_records(
            "(routes (via (net 1) (layers 0 1) (at 0 0) (land 10) (drill 4) (grid 1)))"
        )
        .unwrap()
        .vias[0]
            .drill_intent,
        ViaDrillIntent::Unspecified
    );
    assert_eq!(
        parse_specctra_grid_route_records(
            "(routes (via (net 1) (layers 0 1) (at 0 0) (land 10) (drill 4) (intent mystery) (grid 1)))"
        )
        .unwrap_err(),
        SpecctraParseError::InvalidDrillIntent
    );
    assert_eq!(
        parse_specctra_grid_route_records("(routes (net 1 A) (net 1 B))").unwrap_err(),
        SpecctraParseError::InvalidNetAlias
    );
    assert_eq!(
        parse_specctra_grid_route_records("(routes (net 1 A) (net 2 A))").unwrap_err(),
        SpecctraParseError::InvalidNetAlias
    );
    assert_eq!(
        parse_specctra_grid_route_records("(routes (layer 1 F_Cu) (layer 1 B_Cu))").unwrap_err(),
        SpecctraParseError::InvalidLayerAlias
    );
    assert_eq!(
        parse_specctra_grid_route_records("(routes (layer 1 F_Cu) (layer 2 F_Cu))").unwrap_err(),
        SpecctraParseError::InvalidLayerAlias
    );
    assert_eq!(
        import_specctra_text_route(
            "(routes (keepout (rect 10 0 0 10) (grid 1)))",
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        SpecctraParseError::InvalidKeepoutBounds
    );
    assert_eq!(
        import_specctra_text_route(
            "(routes (keepout (circle 0 0 -1) (grid 1)))",
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        SpecctraParseError::NegativeRadius
    );
    assert_eq!(
        import_specctra_text_route(
            "(routes (arc (net 1) (layer 0) (center 0 0) (start 1 0) (end 0 1) (radius -1) (direction ccw) (width 1) (grid 1)))",
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        SpecctraParseError::NegativeRadius
    );
    assert_eq!(
        import_specctra_text_route(
            "(routes (arc (net 1) (layer 0) (center 0 0) (start 2 0) (end 0 1) (radius 1) (direction ccw) (width 1) (grid 1)))",
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        SpecctraParseError::InvalidArcGeometry
    );
    assert_eq!(
        parse_specctra_grid_route_records(
            "(routes (arc (net 1) (layer 0) (center 0 0) (start 1 0) (end 0 1) (radius 1) (direction diagonal) (width 1) (grid 1)))"
        )
        .unwrap_err(),
        SpecctraParseError::InvalidArcGeometry
    );
    assert_eq!(
        import_specctra_text_route(
            "(routes (arc (net 1) (layer 0) (center 0 0) (start 1 0) (end 0 1) (radius 1) (direction ccw) (width -1) (grid 1)))",
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        SpecctraParseError::Width(hyperpath::DimensionError::Negative)
    );
    assert_eq!(
        parse_specctra_grid_route_records("(routes (keepout (circle 0 0 1) (grid 0)))")
            .unwrap_err(),
        SpecctraParseError::InvalidGrid
    );
    assert_eq!(
        import_specctra_text_route(
            "(routes (keepout (polygon 0 0 4 2 4 4 0 4) (grid 1)))",
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        SpecctraParseError::InvalidKeepoutPolygon
    );
    assert_eq!(
        import_specctra_text_route(
            "(routes (keepout (polygon 0 0 4 0 4 4 2 4 2 -1 1 -1 1 4 0 4) (grid 1)))",
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        SpecctraParseError::InvalidKeepoutPolygon
    );
    assert_eq!(
        parse_specctra_grid_route_records("(routes (keepout (polygon 0 0 1 0 1) (grid 1)))")
            .unwrap_err(),
        SpecctraParseError::InvalidSyntax
    );
    assert_eq!(
        parse_specctra_grid_route_records(
            "(routes (rule (net 1) (clearance -1) (width 1) (grid 1)))"
        )
        .unwrap_err(),
        SpecctraParseError::NegativeRuleValue(hyperpath::SpecctraRuleField::Clearance)
    );
    assert_eq!(
        parse_specctra_grid_route_records(
            "(routes (rule (net 1) (clearance 1) (width -1) (grid 1)))"
        )
        .unwrap_err(),
        SpecctraParseError::NegativeRuleValue(hyperpath::SpecctraRuleField::Width)
    );
    assert_eq!(
        parse_specctra_grid_route_records("(routes (rule (clearance 1) (width 1) (grid 0)))")
            .unwrap_err(),
        SpecctraParseError::InvalidGrid
    );
    assert_eq!(
        parse_specctra_grid_route_records("(routes (rule (clearance 1) (grid 1)))").unwrap_err(),
        SpecctraParseError::InvalidSyntax
    );
    assert_eq!(
        parse_specctra_grid_route_records("(routes (net 1 \"unterminated))").unwrap_err(),
        SpecctraParseError::InvalidSyntax
    );
    assert_eq!(
        parse_specctra_grid_route_records("(routes (wire (net 1) (path 0 1 0 0 1) (grid 1)))")
            .unwrap_err(),
        SpecctraParseError::InvalidSyntax
    );
    assert_eq!(
        parse_specctra_grid_route_records(
            "(routes (wire (net 1) (path 0 1 0 0 1 1) (layer 0) (grid 1)))"
        )
        .unwrap_err(),
        SpecctraParseError::InvalidSyntax
    );
    assert_eq!(
        parse_specctra_grid_route_records("(session \"empty\" (library ignored))").unwrap_err(),
        SpecctraParseError::InvalidSyntax
    );
}

proptest! {
    #![proptest_config(ProptestConfig {
        failure_persistence: Some(Box::new(proptest::test_runner::FileFailurePersistence::WithSource(
            "proptest-regressions",
        ))),
        ..ProptestConfig::with_cases(128)
    })]

    /// Equal ordinates give a short. Separated parallel centerlines report their exact
    /// integer gap even when copper widths bridge it.
    #[test]
    fn horizontal_parallel_gap_matches_integer_coordinate_difference(
        y0 in -100_i16..=100,
        gap in 0_i16..=100,
        width in 0_i16..=10,
    ) {
        let first = trace(1, 0, p(0, i64::from(y0)), p(10, i64::from(y0)), i64::from(width));
        let second_y = i64::from(y0) + i64::from(gap);
        let second = trace(2, 0, p(0, second_y), p(10, second_y), i64::from(width));
        let report = check_trace_clearance(&first, &second, &r(0), PredicatePolicy::STRICT);
        if gap == 0 {
            prop_assert_eq!(report.status, ClearanceStatus::NoShortViolation);
        } else {
            prop_assert_eq!(report.axis_gap, Some(r(i64::from(gap))));
            prop_assert_eq!(report.centerline_intersection, Some(SegmentIntersection::Disjoint));
        }
    }

    /// At zero requested spacing copper touches or overlaps exactly when twice the axis
    /// gap does not exceed trace width plus pad diameter.
    #[test]
    fn trace_pad_clearance_handles_generated_axis_gaps(
        gap in 0_i16..=100,
        trace_width in 0_i16..=10,
        pad_diameter in 0_i16..=10,
    ) {
        let trace = trace(1, 0, p(0, 0), p(20, 0), i64::from(trace_width));
        let pad = strict_new!(PcbCircularPad;
            NetId(2),
            TraceLayer(0),
            p(10, i64::from(gap)),
            r(i64::from(pad_diameter)),
        ).unwrap();
        let report = check_trace_pad_clearance(&trace, &pad, &r(0), PredicatePolicy::STRICT);

        let doubled_gap = i64::from(gap) * 2;
        let overlap = i64::from(trace_width) + i64::from(pad_diameter);
        if doubled_gap <= overlap {
            prop_assert_eq!(report.status, ClearanceStatus::NoShortViolation);
        } else {
            prop_assert_eq!(report.status, ClearanceStatus::CertifiedClear);
        }
    }

    /// Compare doubled gap with trace width plus drill diameter, keeping the larger via
    /// land out of the hole test.
    #[test]
    fn trace_via_drill_clearance_handles_generated_axis_gaps(
        gap in 0_i16..=100,
        trace_width in 0_i16..=10,
        drill_diameter in 0_i16..=10,
    ) {
        let trace = trace(1, 0, p(0, 0), p(20, 0), i64::from(trace_width));
        let via = strict_drilled_via!(
            NetId(2),
            TraceLayer(0),
            TraceLayer(2),
            p(10, i64::from(gap)),
            r(20),
            r(i64::from(drill_diameter)),
        ).unwrap();
        let report = check_trace_via_drill_clearance(&trace, &via, &r(0), PredicatePolicy::STRICT);

        let doubled_gap = i64::from(gap) * 2;
        let overlap = i64::from(trace_width) + i64::from(drill_diameter);
        if doubled_gap <= overlap {
            prop_assert_eq!(report.status, ClearanceStatus::NoShortViolation);
        } else {
            prop_assert_eq!(report.status, ClearanceStatus::CertifiedClear);
        }
    }

    /// For ordered spans inside a generated stack, count both endpoints and classify
    /// transitions by which exterior layers they reach.
    #[test]
    fn via_layer_transition_generated_spans_stay_in_board_stackup(
        board_layers in 1_u16..=16,
        start in 0_u16..=15,
        end in 0_u16..=15,
    ) {
        prop_assume!(start <= end);
        prop_assume!(end < board_layers);
        let via = strict_new!(PcbViaStack;
            NetId(1),
            TraceLayer(start),
            TraceLayer(end),
            p(0, 0),
            r(10),
        ).unwrap();
        let report = via.classify_layer_transition(board_layers).unwrap();

        prop_assert_eq!(report.start_layer, TraceLayer(start));
        prop_assert_eq!(report.end_layer, TraceLayer(end));
        prop_assert_eq!(report.spanned_layers, end - start + 1);
        if start == end {
            prop_assert_eq!(report.class, ViaLayerTransitionClass::SingleLayerLand);
        } else if start == 0 && end == board_layers - 1 {
            prop_assert_eq!(report.class, ViaLayerTransitionClass::ThroughVia);
        } else if start == 0 || end == board_layers - 1 {
            prop_assert_eq!(report.class, ViaLayerTransitionClass::BlindVia);
        } else {
            prop_assert_eq!(report.class, ViaLayerTransitionClass::BuriedVia);
        }
    }

    /// Intersect two inclusive integer intervals. Use the count and distance between
    /// endpoints to decide overlap, contact, adjacency and direction of separation.
    #[test]
    fn via_layer_span_relation_generated_overlap_count_matches_interval_math(
        a_start in 0_u16..=16,
        a_end in 0_u16..=16,
        b_start in 0_u16..=16,
        b_end in 0_u16..=16,
    ) {
        prop_assume!(a_start <= a_end);
        prop_assume!(b_start <= b_end);
        let first = strict_new!(PcbViaStack;
            NetId(1),
            TraceLayer(a_start),
            TraceLayer(a_end),
            p(0, 0),
            r(10),
        ).unwrap();
        let second = strict_new!(PcbViaStack;
            NetId(2),
            TraceLayer(b_start),
            TraceLayer(b_end),
            p(1, 0),
            r(10),
        ).unwrap();
        let report = first.classify_layer_span_with(&second);
        let overlap_start = a_start.max(b_start);
        let overlap_end = a_end.min(b_end);

        if overlap_start <= overlap_end {
            let shared = u32::from(overlap_end) - u32::from(overlap_start) + 1;
            prop_assert_eq!(report.overlap_start, Some(TraceLayer(overlap_start)));
            prop_assert_eq!(report.overlap_end, Some(TraceLayer(overlap_end)));
            prop_assert_eq!(report.shared_layers, shared);
            if shared == 1 {
                prop_assert_eq!(report.relation, ViaLayerSpanRelation::TouchingLayer);
            } else {
                prop_assert_eq!(report.relation, ViaLayerSpanRelation::OverlappingLayers);
            }
        } else {
            prop_assert_eq!(report.shared_layers, 0);
            prop_assert_eq!(report.overlap_start, None);
            prop_assert_eq!(report.overlap_end, None);
            if a_end.checked_add(1) == Some(b_start) {
                prop_assert_eq!(report.relation, ViaLayerSpanRelation::AdjacentBelow);
            } else if b_end.checked_add(1) == Some(a_start) {
                prop_assert_eq!(report.relation, ViaLayerSpanRelation::AdjacentAbove);
            } else if a_end < b_start {
                prop_assert_eq!(report.relation, ViaLayerSpanRelation::DisjointBelow);
            } else {
                prop_assert_eq!(report.relation, ViaLayerSpanRelation::DisjointAbove);
            }
        }
    }

    /// A plated land must cover the drill diameter plus twice the minimum annular width.
    /// Check the retained intent and diameter as well.
    #[test]
    fn via_drill_policy_generated_plated_ring_matches_annular_requirement(
        land in 0_i16..=64,
        drill in 0_i16..=64,
        minimum in 0_i16..=32,
    ) {
        let via = strict_drilled_via!(
            NetId(1),
            TraceLayer(0),
            TraceLayer(1),
            p(0, 0),
            r(i64::from(land)),
            r(i64::from(drill)),
        ).unwrap();
        let report = via.classify_drill_policy(&r(i64::from(minimum)), PredicatePolicy::STRICT);
        let expected = if i64::from(land) >= i64::from(drill) + 2 * i64::from(minimum) {
            ViaAnnularRingReport::Certified
        } else {
            ViaAnnularRingReport::Violation
        };

        prop_assert_eq!(report.class, ViaDrillPolicyClass::PlatedCopperVia);
        prop_assert_eq!(report.intent, ViaDrillIntent::Plated);
        prop_assert_eq!(report.drill_diameter, Some(r(i64::from(drill))));
        prop_assert_eq!(report.annular_ring, Some(expected));
    }

    /// For plated through vias require both the integer ring inequality and thickness at
    /// most drill diameter times the allowed ratio. A zero drill cannot meet that ratio.
    #[test]
    fn via_fabrication_policy_generated_through_vias_match_exact_rules(
        land in 0_i16..=96,
        drill in 0_i16..=48,
        board_thickness in 1_i16..=96,
        minimum in 0_i16..=24,
        aspect in 1_i16..=16,
    ) {
        let land = i64::from(land);
        let drill = i64::from(drill);
        let board_thickness = i64::from(board_thickness);
        let minimum = i64::from(minimum);
        let aspect = i64::from(aspect);
        let via = strict_drilled_via!(
            NetId(1),
            TraceLayer(0),
            TraceLayer(3),
            p(0, 0),
            r(land),
            r(drill),
        ).unwrap();
        let policy = ViaFabricationPolicy::through_only(
            4,
            r(board_thickness),
            r(minimum),
            r(aspect),
        );
        let report = certify_via_fabrication_policy(
            &via,
            &policy,
            PredicatePolicy::STRICT,
        ).unwrap();
        let annular_ok = land >= drill + 2 * minimum;
        let aspect_ok = board_thickness <= drill * aspect;

        prop_assert!(report.transition_policy.allowed);
        prop_assert_eq!(
            report.drill_policy.annular_ring,
            Some(if annular_ok {
                ViaAnnularRingReport::Certified
            } else {
                ViaAnnularRingReport::Violation
            })
        );
        prop_assert_eq!(
            report.aspect_ratio,
            if aspect_ok {
                ViaAspectRatioReport::Certified
            } else {
                ViaAspectRatioReport::Violation
            }
        );
        prop_assert_eq!(
            report.acceptance,
            if annular_ok && aspect_ok {
                ViaFabricationAcceptance::Accepted
            } else {
                ViaFabricationAcceptance::Rejected
            }
        );
    }

    /// Round-trip one integer wire on a positive grid, including zero width and
    /// coincident endpoints, and check its imported geometry.
    #[test]
    fn specctra_grid_route_text_round_trips_generated_integer_records(
        net in 0_u32..=128,
        layer in 0_u16..=16,
        start_x in -1_000_i16..=1_000,
        start_y in -1_000_i16..=1_000,
        end_x in -1_000_i16..=1_000,
        end_y in -1_000_i16..=1_000,
        width in 0_i16..=64,
        grid_denominator in 1_u64..=10_000,
    ) {
        let records = vec![SpecctraGridTraceRecord {
            net: NetId(net),
            layer: TraceLayer(layer),
            start_x: i64::from(start_x),
            start_y: i64::from(start_y),
            end_x: i64::from(end_x),
            end_y: i64::from(end_y),
            width: i64::from(width),
            grid_denominator,
        }];

        let text = serialize_specctra_grid_trace_records(&records);
        prop_assert_eq!(parse_specctra_grid_trace_records(&text).unwrap(), records);
        let route = import_specctra_text_route(&text, PredicatePolicy::STRICT).unwrap();
        prop_assert_eq!(route.traces().len(), 1);
        let trace = &route.traces()[0];
        let d = i64::try_from(grid_denominator).unwrap();
        prop_assert_eq!(trace.net(), NetId(net));
        prop_assert_eq!(trace.layer(), TraceLayer(layer));
        prop_assert_eq!(trace.swept().width(), &rq(i64::from(width), d));
        let line = trace.swept().centerline();
        prop_assert_eq!(line.start(), &pq(i64::from(start_x), d, i64::from(start_y), d));
        prop_assert_eq!(line.end(), &pq(i64::from(end_x), d, i64::from(end_y), d));
    }

    /// An east-to-north turn keeps its integer record and imports as a single native arc
    /// with grid-scaled radius, endpoints and width.
    #[test]
    fn specctra_grid_arc_wire_generated_quarter_turns_retain_exact_carrier(
        net in 0_u32..=64,
        layer in 0_u16..=16,
        radius in 1_i16..=1_000,
        width in 0_i16..=64,
        grid_denominator in 1_u64..=10_000,
    ) {
        let radius = i64::from(radius);
        let record = SpecctraGridArcWireRecord {
            net: NetId(net),
            layer: TraceLayer(layer),
            center_x: 0,
            center_y: 0,
            start_x: radius,
            start_y: 0,
            end_x: 0,
            end_y: radius,
            radius,
            direction: ArcDirection::Ccw,
            width: i64::from(width),
            grid_denominator,
        };
        let text = serialize_specctra_grid_arc_wire_records(&[record]);
        let parsed = parse_specctra_grid_route_records(&text).unwrap();
        let route = import_specctra_text_route(&text, PredicatePolicy::STRICT).unwrap();
        let exact = specctra_grid_arc_wire_record(record, PredicatePolicy::STRICT).unwrap();

        prop_assert_eq!(parsed.arcs, vec![record]);
        prop_assert!(parsed.traces.is_empty());
        prop_assert_eq!(route.arcs().len(), 1);
        prop_assert_eq!(&route.arcs()[0].arc, &exact.arc);
        prop_assert_eq!(route.arcs()[0].width.value(), &exact.width);
        let d = i64::try_from(grid_denominator).unwrap();
        let arc = &route.arcs()[0].arc;
        prop_assert_eq!(arc.center(), &p(0, 0));
        prop_assert_eq!(arc.radius(), &rq(radius, d));
        prop_assert_eq!(arc.start(), &pq(radius, d, 0, 1));
        prop_assert_eq!(arc.end(), &pq(0, 1, radius, d));
        prop_assert_eq!(arc.direction(), ArcDirection::Ccw);
        prop_assert_eq!(route.arcs()[0].width.value(), &rq(i64::from(width), d));
    }

    /// Three integer path points yield exactly two wires. The middle vertex must be the
    /// first end and the next start even if vertices repeat.
    #[test]
    fn specctra_path_wire_generated_points_lower_to_segment_count(
        net in 0_u32..=64,
        layer in 0_u16..=16,
        x0 in -100_i16..=100,
        y0 in -100_i16..=100,
        x1 in -100_i16..=100,
        y1 in -100_i16..=100,
        x2 in -100_i16..=100,
        y2 in -100_i16..=100,
        width in 0_i16..=64,
        grid_denominator in 1_u64..=10_000,
    ) {
        let text = format!(
            "(session generated (routes (wire (net {net}) (path {layer} {width} {x0} {y0} {x1} {y1} {x2} {y2}) (grid {grid_denominator}))))"
        );
        let parsed = parse_specctra_grid_route_records(&text).unwrap();
        let route = import_specctra_text_route(&text, PredicatePolicy::STRICT).unwrap();

        prop_assert_eq!(parsed.traces.len(), 2);
        prop_assert_eq!(route.traces().len(), 2);
        prop_assert_eq!(parsed.traces[0].end_x, i64::from(x1));
        prop_assert_eq!(parsed.traces[0].end_y, i64::from(y1));
        prop_assert_eq!(parsed.traces[1].start_x, i64::from(x1));
        prop_assert_eq!(parsed.traces[1].start_y, i64::from(y1));
    }

    /// Round-trip a plated via with an ordered layer span, including a single layer.
    /// Import preserves its intent independently of fabrication checks.
    #[test]
    fn specctra_grid_via_text_round_trips_generated_integer_records(
        net in 0_u32..=32,
        start_layer in 0_u16..=7,
        span in 0_u16..=7,
        x in -100_i16..=100,
        y in -100_i16..=100,
        land in 0_i16..=64,
        drill in 0_i16..=64,
        grid_denominator in 1_u64..=10_000,
    ) {
        let end_layer = start_layer.saturating_add(span);
        let records = vec![SpecctraGridViaRecord {
            net: NetId(net),
            start_layer: TraceLayer(start_layer),
            end_layer: TraceLayer(end_layer),
            x: i64::from(x),
            y: i64::from(y),
            land_diameter: i64::from(land),
            drill_diameter: i64::from(drill),
            drill_intent: ViaDrillIntent::Plated,
            grid_denominator,
        }];

        let text = serialize_specctra_grid_via_records(&records);
        let parsed = parse_specctra_grid_route_records(&text).unwrap();
        let route = import_specctra_text_route(&text, PredicatePolicy::STRICT).unwrap();

        prop_assert_eq!(parsed.vias, records);
        prop_assert!(parsed.traces.is_empty());
        prop_assert_eq!(route.vias().len(), 1);
        let d = i64::try_from(grid_denominator).unwrap();
        let via = &route.vias()[0];
        prop_assert_eq!(via.net(), NetId(net));
        prop_assert_eq!(via.center(), &pq(i64::from(x), d, i64::from(y), d));
        prop_assert_eq!(via.land_diameter(), &rq(i64::from(land), d));
        prop_assert_eq!(via.drill_diameter(), Some(&rq(i64::from(drill), d)));
        prop_assert_eq!(route.vias()[0].start_layer(), TraceLayer(start_layer));
        prop_assert_eq!(route.vias()[0].end_layer(), TraceLayer(end_layer));
        prop_assert_eq!(route.vias()[0].drill_intent(), ViaDrillIntent::Plated);
    }

    /// An alias-only record maps a generated NET name back to its numeric identifier
    /// without creating traces or vias.
    #[test]
    fn specctra_grid_net_aliases_round_trip_generated_atoms(
        net in 0_u32..=128,
        suffix in 0_u16..=999,
    ) {
        let alias = SpecctraNetAlias {
            net: NetId(net),
            name: format!("NET_{}", suffix),
        };
        let text = serialize_specctra_grid_route_records(&hyperpath::SpecctraGridRouteRecords {
            net_aliases: vec![alias.clone()],
            layer_aliases: Vec::new(),
            traces: Vec::new(),
            vias: Vec::new(),
            arcs: Vec::new(),
            keepouts: Vec::new(),
            rules: Vec::new(),
        });
        let parsed = parse_specctra_grid_route_records(&text).unwrap();

        prop_assert_eq!(parsed.net_aliases, vec![alias]);
        prop_assert!(parsed.traces.is_empty());
        prop_assert!(parsed.vias.is_empty());
    }

    /// A generated layer name must survive an alias-only round trip without introducing
    /// net names, traces or vias.
    #[test]
    fn specctra_grid_layer_aliases_round_trip_generated_atoms(
        layer in 0_u16..=128,
        suffix in 0_u16..=999,
    ) {
        let alias = SpecctraLayerAlias {
            layer: TraceLayer(layer),
            name: format!("LAYER_{}", suffix),
        };
        let text = serialize_specctra_grid_route_records(&hyperpath::SpecctraGridRouteRecords {
            net_aliases: Vec::new(),
            layer_aliases: vec![alias.clone()],
            traces: Vec::new(),
            vias: Vec::new(),
            arcs: Vec::new(),
            keepouts: Vec::new(),
            rules: Vec::new(),
        });
        let parsed = parse_specctra_grid_route_records(&text).unwrap();

        prop_assert_eq!(parsed.layer_aliases, vec![alias]);
        prop_assert!(parsed.net_aliases.is_empty());
        prop_assert!(parsed.traces.is_empty());
        prop_assert!(parsed.vias.is_empty());
    }

    /// A layer-specific rectangular keepout can have a zero extent. Check its integer
    /// record and imported exact bounds.
    #[test]
    fn specctra_grid_keepouts_round_trip_generated_rectangles(
        min_x in -100_i16..=100,
        min_y in -100_i16..=100,
        width in 0_i16..=100,
        height in 0_i16..=100,
        denominator in 1_u16..=100,
    ) {
        let record = SpecctraGridKeepoutRecord {
            layer: Some(TraceLayer(2)),
            shape: SpecctraGridKeepoutShape::Rect {
                min_x: i64::from(min_x),
                min_y: i64::from(min_y),
                max_x: i64::from(min_x) + i64::from(width),
                max_y: i64::from(min_y) + i64::from(height),
            },
            grid_denominator: u64::from(denominator),
        };
        let text = serialize_specctra_grid_keepout_records(std::slice::from_ref(&record));
        let parsed = parse_specctra_grid_route_records(&text).unwrap();
        let exact = specctra_grid_keepout_record(record.clone(), PredicatePolicy::STRICT).unwrap();

        prop_assert_eq!(parsed.keepouts, vec![record]);
        let d = i64::from(denominator);
        let bounds = MeanderObstacle {
            min: pq(i64::from(min_x), d, i64::from(min_y), d),
            max: pq(i64::from(min_x + width), d, i64::from(min_y + height), d),
        };
        prop_assert_eq!(&exact.keepout, &MeanderKeepout::Rectangular(bounds));
        prop_assert_eq!(import_specctra_keepout_record(&exact), exact.keepout);
    }

    /// Store a positive rectangle as four ordered polygon vertices. Retain their order
    /// and grid-scaled positions through import.
    #[test]
    fn specctra_grid_polygon_keepouts_round_trip_generated_rectangles(
        min_x in -100_i16..=100,
        min_y in -100_i16..=100,
        width in 1_i16..=100,
        height in 1_i16..=100,
        denominator in 1_u16..=100,
    ) {
        let min_x = i64::from(min_x);
        let min_y = i64::from(min_y);
        let max_x = min_x + i64::from(width);
        let max_y = min_y + i64::from(height);
        let record = SpecctraGridKeepoutRecord {
            layer: Some(TraceLayer(2)),
            shape: SpecctraGridKeepoutShape::Polygon {
                vertices: vec![(min_x, min_y), (max_x, min_y), (max_x, max_y), (min_x, max_y)],
            },
            grid_denominator: u64::from(denominator),
        };
        let text = serialize_specctra_grid_keepout_records(std::slice::from_ref(&record));
        let parsed = parse_specctra_grid_route_records(&text).unwrap();
        let exact = specctra_grid_keepout_record(record.clone(), PredicatePolicy::STRICT).unwrap();

        prop_assert_eq!(parsed.keepouts, vec![record]);
        let d = i64::from(denominator);
        let vertices = vec![
            pq(min_x, d, min_y, d), pq(max_x, d, min_y, d),
            pq(max_x, d, max_y, d), pq(min_x, d, max_y, d),
        ];
        prop_assert_eq!(&exact.keepout, &MeanderKeepout::OrthogonalPolygon { vertices });
        prop_assert_eq!(import_specctra_keepout_record(&exact), exact.keepout);
    }

    /// Vary net and layer scope independently. Width and clearance must reduce to the
    /// exact ratios of the retained grid integers.
    #[test]
    fn specctra_grid_route_rules_round_trip_generated_integer_records(
        net in proptest::option::of(0_u32..=128),
        layer in proptest::option::of(0_u16..=16),
        clearance in 0_i16..=64,
        width in 0_i16..=64,
        denominator in 1_u16..=100,
    ) {
        let denominator_i64 = i64::from(denominator);
        let record = SpecctraGridRouteRuleRecord {
            net: net.map(NetId),
            layer: layer.map(TraceLayer),
            clearance: i64::from(clearance),
            width: i64::from(width),
            grid_denominator: u64::from(denominator),
        };
        let text = serialize_specctra_grid_route_rule_records(&[record]);
        let parsed = parse_specctra_grid_route_records(&text).unwrap();
        let exact = specctra_grid_route_rule_record(record).unwrap();

        prop_assert_eq!(parsed.rules, vec![record]);
        prop_assert_eq!(exact.net, record.net);
        prop_assert_eq!(exact.layer, record.layer);
        prop_assert_eq!(exact.clearance, rq(i64::from(clearance), denominator_i64));
        prop_assert_eq!(exact.width, rq(i64::from(width), denominator_i64));
    }

    /// On a common grid compare the net-and-layer audit with integer width ordering. A
    /// trace exactly at the minimum passes.
    #[test]
    fn specctra_route_rule_audit_generated_widths_match_integer_order(
        trace_width in 0_i16..=64,
        rule_width in 0_i16..=64,
        clearance in 0_i16..=64,
        denominator in 1_u16..=100,
    ) {
        let trace = specctra_grid_trace_record(SpecctraGridTraceRecord {
            net: NetId(3),
            layer: TraceLayer(1),
            start_x: 0,
            start_y: 0,
            end_x: 10,
            end_y: 0,
            width: i64::from(trace_width),
            grid_denominator: u64::from(denominator),
        }).unwrap();
        let rule = specctra_grid_route_rule_record(SpecctraGridRouteRuleRecord {
            net: Some(NetId(3)),
            layer: Some(TraceLayer(1)),
            clearance: i64::from(clearance),
            width: i64::from(rule_width),
            grid_denominator: u64::from(denominator),
        }).unwrap();
        let report = audit_specctra_route_rule_widths(
            std::slice::from_ref(&trace),
            &[],
            std::slice::from_ref(&rule),
            PredicatePolicy::STRICT,
        ).unwrap();
        let expected_status = if trace_width >= rule_width {
            SpecctraRouteRuleWidthStatus::Certified
        } else {
            SpecctraRouteRuleWidthStatus::Violation
        };

        prop_assert_eq!(report.items.len(), 1);
        prop_assert_eq!(
            report.items[0].selected_scope,
            Some(SpecctraRouteRuleScopeClass::NetLayer)
        );
        prop_assert_eq!(report.items[0].width_status, expected_status);
        prop_assert_eq!(
            report.all_widths_certified(),
            expected_status == SpecctraRouteRuleWidthStatus::Certified
        );
    }

    /// Use twice the centerline gap to distinguish copper contact, insufficient spacing
    /// and clearance. Equality at a positive required clearance passes.
    #[test]
    fn specctra_trace_rule_clearance_audit_generated_parallel_gaps_match_integer_oracle(
        gap in 0_i16..=128,
        first_width in 0_i16..=32,
        second_width in 0_i16..=32,
        clearance in 0_i16..=32,
    ) {
        let first = specctra_grid_trace_record(SpecctraGridTraceRecord {
            net: NetId(1),
            layer: TraceLayer(0),
            start_x: 0,
            start_y: 0,
            end_x: 32,
            end_y: 0,
            width: i64::from(first_width),
            grid_denominator: 1,
        }).unwrap();
        let second = specctra_grid_trace_record(SpecctraGridTraceRecord {
            net: NetId(2),
            layer: TraceLayer(0),
            start_x: 0,
            start_y: i64::from(gap),
            end_x: 32,
            end_y: i64::from(gap),
            width: i64::from(second_width),
            grid_denominator: 1,
        }).unwrap();
        let rule = specctra_grid_route_rule_record(SpecctraGridRouteRuleRecord {
            net: None,
            layer: None,
            clearance: i64::from(clearance),
            width: 0,
            grid_denominator: 1,
        }).unwrap();
        let report = audit_specctra_trace_rule_clearances(
            &[first, second],
            std::slice::from_ref(&rule),
            PredicatePolicy::STRICT,
        ).unwrap();
        let required = i64::from(first_width) + i64::from(second_width)
            + 2 * i64::from(clearance);
        let doubled_gap = 2 * i64::from(gap);
        let expected_status = if doubled_gap <= i64::from(first_width) + i64::from(second_width) {
            SpecctraRouteRuleTraceClearanceStatus::NoShortViolation
        } else if doubled_gap < required {
            SpecctraRouteRuleTraceClearanceStatus::ClearanceViolation
        } else {
            SpecctraRouteRuleTraceClearanceStatus::CertifiedClear
        };

        prop_assert_eq!(report.pairs.len(), 1);
        prop_assert_eq!(report.pairs[0].required_clearance.clone(), Some(r(i64::from(clearance))));
        prop_assert_eq!(report.pairs[0].status, expected_status);
        prop_assert_eq!(
            report.all_clearances_certified(),
            expected_status == SpecctraRouteRuleTraceClearanceStatus::CertifiedClear
        );
    }

    /// For signed integer controls, evaluation at zero and one returns the two authored
    /// endpoints, even for a collapsed quadratic.
    #[test]
    fn quadratic_bezier_generated_endpoints_evaluate_exactly(
        x0 in -100_i16..=100,
        y0 in -100_i16..=100,
        x1 in -100_i16..=100,
        y1 in -100_i16..=100,
        x2 in -100_i16..=100,
        y2 in -100_i16..=100,
    ) {
        let start = p(i64::from(x0), i64::from(y0));
        let control = p(i64::from(x1), i64::from(y1));
        let end = p(i64::from(x2), i64::from(y2));
        let curve = QuadraticBezier::new(start.clone(), control, end.clone());

        prop_assert_eq!(curve.eval(BezierParameter::new(0, 1).unwrap()), start);
        prop_assert_eq!(curve.eval(BezierParameter::new(1, 1).unwrap()), end);
    }

    /// Both quadratic endpoint derivatives equal twice the adjacent directed control
    /// difference, including zero vectors.
    #[test]
    fn quadratic_bezier_generated_endpoint_hodographs_are_exact(
        x0 in -100_i16..=100,
        y0 in -100_i16..=100,
        x1 in -100_i16..=100,
        y1 in -100_i16..=100,
        x2 in -100_i16..=100,
        y2 in -100_i16..=100,
    ) {
        let start = p(i64::from(x0), i64::from(y0));
        let control = p(i64::from(x1), i64::from(y1));
        let end = p(i64::from(x2), i64::from(y2));
        let curve = QuadraticBezier::new(start.clone(), control.clone(), end.clone());

        prop_assert_eq!(
            curve.derivative(BezierParameter::new(0, 1).unwrap()),
            Point2::new(
                (control.x.clone() - start.x.clone()) * r(2),
                (control.y.clone() - start.y.clone()) * r(2),
            )
        );
        prop_assert_eq!(
            curve.derivative(BezierParameter::new(1, 1).unwrap()),
            Point2::new(
                (end.x.clone() - control.x.clone()) * r(2),
                (end.y.clone() - control.y.clone()) * r(2),
            )
        );
    }

    /// Check interpolation at both endpoints for integer middle weights from zero through
    /// 100. The outer weights remain one.
    #[test]
    fn rational_quadratic_bezier_generated_endpoints_evaluate_exactly(
        x0 in -100_i16..=100,
        y0 in -100_i16..=100,
        x1 in -100_i16..=100,
        y1 in -100_i16..=100,
        x2 in -100_i16..=100,
        y2 in -100_i16..=100,
        weight in 0_i16..=100,
    ) {
        let start = p(i64::from(x0), i64::from(y0));
        let control = p(i64::from(x1), i64::from(y1));
        let end = p(i64::from(x2), i64::from(y2));
        let curve = strict_new!(RationalQuadraticBezier; start.clone(), control, end.clone(), r(i64::from(weight))).unwrap();

        prop_assert_eq!(curve.eval(BezierParameter::new(0, 1).unwrap()).unwrap(), start);
        prop_assert_eq!(curve.eval(BezierParameter::new(1, 1).unwrap()).unwrap(), end);
    }

    /// With unit outer weights the rational endpoint derivatives scale the quadratic
    /// differences by twice the middle weight. Zero weight gives two stationary endpoints.
    #[test]
    fn rational_quadratic_bezier_generated_endpoint_hodographs_are_exact(
        x0 in -100_i16..=100,
        y0 in -100_i16..=100,
        x1 in -100_i16..=100,
        y1 in -100_i16..=100,
        x2 in -100_i16..=100,
        y2 in -100_i16..=100,
        weight in 0_i16..=100,
    ) {
        let start = p(i64::from(x0), i64::from(y0));
        let control = p(i64::from(x1), i64::from(y1));
        let end = p(i64::from(x2), i64::from(y2));
        let weight = r(i64::from(weight));
        let curve = strict_new!(RationalQuadraticBezier;
            start.clone(),
            control.clone(),
            end.clone(),
            weight.clone(),
        ).unwrap();

        prop_assert_eq!(
            curve.derivative(BezierParameter::new(0, 1).unwrap()).unwrap(),
            Point2::new(
                (control.x.clone() - start.x.clone()) * r(2) * weight.clone(),
                (control.y.clone() - start.y.clone()) * r(2) * weight.clone(),
            )
        );
        prop_assert_eq!(
            curve.derivative(BezierParameter::new(1, 1).unwrap()).unwrap(),
            Point2::new(
                (end.x.clone() - control.x.clone()) * r(2) * weight.clone(),
                (end.y.clone() - control.y.clone()) * r(2) * weight,
            )
        );
    }

    /// Vary both interior controls independently and require the cubic to interpolate its
    /// endpoints on the signed grid.
    #[test]
    fn cubic_bezier_generated_endpoints_evaluate_exactly(
        x0 in -100_i16..=100,
        y0 in -100_i16..=100,
        x1 in -100_i16..=100,
        y1 in -100_i16..=100,
        x2 in -100_i16..=100,
        y2 in -100_i16..=100,
        x3 in -100_i16..=100,
        y3 in -100_i16..=100,
    ) {
        let start = p(i64::from(x0), i64::from(y0));
        let control0 = p(i64::from(x1), i64::from(y1));
        let control1 = p(i64::from(x2), i64::from(y2));
        let end = p(i64::from(x3), i64::from(y3));
        let curve = CubicBezier::new(start.clone(), control0, control1, end.clone());

        prop_assert_eq!(curve.eval(BezierParameter::new(0, 1).unwrap()), start);
        prop_assert_eq!(curve.eval(BezierParameter::new(1, 1).unwrap()), end);
    }

    /// Check both cubic endpoint derivatives against three times the directed outer
    /// control edges, including repeated controls.
    #[test]
    fn cubic_bezier_generated_endpoint_hodographs_are_exact(
        x0 in -100_i16..=100,
        y0 in -100_i16..=100,
        x1 in -100_i16..=100,
        y1 in -100_i16..=100,
        x2 in -100_i16..=100,
        y2 in -100_i16..=100,
        x3 in -100_i16..=100,
        y3 in -100_i16..=100,
    ) {
        let start = p(i64::from(x0), i64::from(y0));
        let control0 = p(i64::from(x1), i64::from(y1));
        let control1 = p(i64::from(x2), i64::from(y2));
        let end = p(i64::from(x3), i64::from(y3));
        let curve = CubicBezier::new(start.clone(), control0.clone(), control1.clone(), end.clone());

        prop_assert_eq!(
            curve.derivative(BezierParameter::new(0, 1).unwrap()),
            Point2::new(
                (control0.x.clone() - start.x.clone()) * r(3),
                (control0.y.clone() - start.y.clone()) * r(3),
            )
        );
        prop_assert_eq!(
            curve.derivative(BezierParameter::new(1, 1).unwrap()),
            Point2::new(
                (end.x.clone() - control1.x.clone()) * r(3),
                (end.y.clone() - control1.y.clone()) * r(3),
            )
        );
    }

    /// Verify endpoint interpolation and degree-scaled boundary derivatives on quartic and
    /// quintic control polygons.
    #[test]
    fn higher_order_bezier_generated_endpoints_and_hodographs_are_exact(
        x0 in -50_i16..=50,
        y0 in -50_i16..=50,
        x1 in -50_i16..=50,
        y1 in -50_i16..=50,
        x2 in -50_i16..=50,
        y2 in -50_i16..=50,
        x3 in -50_i16..=50,
        y3 in -50_i16..=50,
        x4 in -50_i16..=50,
        y4 in -50_i16..=50,
        x5 in -50_i16..=50,
        y5 in -50_i16..=50,
    ) {
        let start = p(i64::from(x0), i64::from(y0));
        let control0 = p(i64::from(x1), i64::from(y1));
        let control1 = p(i64::from(x2), i64::from(y2));
        let control2 = p(i64::from(x3), i64::from(y3));
        let end = p(i64::from(x4), i64::from(y4));
        let curve = HigherOrderBezier::quartic(
            start.clone(),
            control0.clone(),
            control1.clone(),
            control2.clone(),
            end.clone(),
        );

        prop_assert_eq!(curve.eval(BezierParameter::new(0, 1).unwrap()), start.clone());
        prop_assert_eq!(curve.eval(BezierParameter::new(1, 1).unwrap()), end.clone());
        prop_assert_eq!(
            curve.derivative(BezierParameter::new(0, 1).unwrap()),
            Point2::new(
                (control0.x.clone() - start.x.clone()) * r(4),
                (control0.y.clone() - start.y.clone()) * r(4),
            )
        );
        prop_assert_eq!(
            curve.derivative(BezierParameter::new(1, 1).unwrap()),
            Point2::new(
                (end.x.clone() - control2.x.clone()) * r(4),
                (end.y.clone() - control2.y.clone()) * r(4),
            )
        );

        let quintic = HigherOrderBezier::quintic(
            start.clone(), control0.clone(), control1,
            p(i64::from(x5), i64::from(y5)), control2.clone(), end.clone(),
        );
        prop_assert_eq!(quintic.eval(BezierParameter::new(0, 1).unwrap()), start.clone());
        prop_assert_eq!(quintic.eval(BezierParameter::new(1, 1).unwrap()), end.clone());
        prop_assert_eq!(
            quintic.derivative(BezierParameter::new(0, 1).unwrap()),
            Point2::new((control0.x - start.x) * r(5), (control0.y - start.y) * r(5))
        );
        prop_assert_eq!(
            quintic.derivative(BezierParameter::new(1, 1).unwrap()),
            Point2::new((end.x - control2.x) * r(5), (end.y - control2.y) * r(5))
        );
    }

    /// An elevated horizontal line has speed twice the control spacing. Its left offset
    /// at the midpoint increases y by exactly the requested distance.
    #[test]
    fn bezier_offset_generated_linear_quadratics_have_exact_unit_normal_witness(
        step in 1_i16..=50,
        distance in 0_i16..=50,
    ) {
        let step = i64::from(step);
        let distance = i64::from(distance);
        let curve = QuadraticBezier::new(p(0, 0), p(step, 0), p(2 * step, 0));
        let sample = offset_quadratic_bezier_sample(
            &curve,
            BezierParameter::new(1, 2).unwrap(),
            r(distance),
            OffsetSide::Left,
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(sample.tangent, p(2 * step, 0));
        prop_assert_eq!(sample.normal, p(0, 2 * step));
        prop_assert_eq!(sample.speed_squared, r(4 * step * step));
        prop_assert_eq!(sample.offset_point, Ok(p(step, distance)));
    }

    /// Count all multiples of the stepover through half the side length, including a
    /// final point ring when division is exact. Verify both corners at every inset.
    #[test]
    fn rectangular_pocket_rings_generated_square_count_matches_exact_half_width(
        size in 2_i16..=100,
        stepover in 1_i16..=20,
    ) {
        let size = i64::from(size);
        let stepover = i64::from(stepover);
        let pocket = strict_new!(RectangularPocket; p(0, 0), p(size, size)).unwrap();
        let report = rectangular_pocket_rings(
            &pocket,
            r(0),
            r(stepover),
            128,
            PredicatePolicy::STRICT,
        ).unwrap();
        let expected = (size / (2 * stepover) + 1) as usize;

        prop_assert_eq!(report.rings.len(), expected);
        prop_assert_eq!(report.stop, RectangularScheduleStop::GeometryExhausted);
        for (index, ring) in report.rings.iter().enumerate() {
            prop_assert_eq!(ring.index, index);
            prop_assert_eq!(&ring.inset, &r(index as i64 * stepover));
            prop_assert_eq!(ring.min.x.clone(), ring.inset.clone());
            prop_assert_eq!(ring.min.y.clone(), ring.inset.clone());
            prop_assert_eq!(ring.max.x.clone(), r(size) - ring.inset.clone());
            prop_assert_eq!(ring.max.y.clone(), r(size) - ring.inset.clone());
        }
    }

    /// Reject a collapsed last ring. Otherwise each square closes in four sides and a
    /// two-leg link joins successive minimum corners.
    #[test]
    fn rectangular_pocket_link_graph_generated_square_links_preserve_ring_chain(
        size in 8_i16..=100,
        stepover in 1_i16..=10,
        max_rings in 2_usize..=16,
    ) {
        let size = i64::from(size);
        let stepover = i64::from(stepover);
        let pocket = strict_new!(RectangularPocket; p(0, 0), p(size, size)).unwrap();
        let report = rectangular_pocket_rings(
            &pocket,
            r(1),
            r(stepover),
            max_rings,
            PredicatePolicy::STRICT,
        ).unwrap();
        let count = (((size - 2) / (2 * stepover) + 1) as usize).min(max_rings);
        prop_assert_eq!(report.rings.len(), count);
        let positive_rings = report.rings.iter().take_while(|ring| {
            ring.min.x != ring.max.x && ring.min.y != ring.max.y
        }).count();

        if positive_rings == 0 || positive_rings != report.rings.len() {
            prop_assert_eq!(2 + 2 * stepover * (count as i64 - 1), size);
            prop_assert_eq!(rectangular_pocket_link_graph(
                pocket,
                r(1),
                r(stepover),
                max_rings,
                PredicatePolicy::STRICT,
            ).unwrap_err(), PocketLinkGraphError::DegenerateRing);
            return Ok(());
        }

        let graph = rectangular_pocket_link_graph(
            pocket,
            r(1),
            r(stepover),
            max_rings,
            PredicatePolicy::STRICT,
        ).unwrap();
        prop_assert_eq!(&graph.rings, &report.rings);
        prop_assert_eq!(graph.ring_segments.len(), graph.rings.len() * 4);
        prop_assert_eq!(
            graph.links.len(),
            graph.rings.len().saturating_sub(1) * 2
        );
        for (ring, sides) in graph.rings.iter().zip(graph.ring_segments.chunks(4)) {
            prop_assert_eq!(sides[0].segment.start(), &ring.min);
            prop_assert_eq!(
                sides[3].segment.end(),
                &ring.min
            );
        }
        for (index, pair) in graph.rings.windows(2).enumerate() {
            let first = &graph.links[index * 2];
            let second = &graph.links[index * 2 + 1];
            prop_assert_eq!(first.segment.start(), &pair[0].min);
            prop_assert_eq!(first.segment.end(), second.segment.start());
            prop_assert_eq!(second.segment.end(), &pair[1].min);
        }
    }

    /// Count width-two centerlines one unit from each boundary or farther. Check the
    /// pitch and full horizontal span of each retained bead.
    #[test]
    fn rectangular_beads_generated_horizontal_count_matches_exact_pitch(
        height in 0_i16..=100,
        spacing in 1_i16..=20,
    ) {
        let height = i64::from(height);
        let spacing = i64::from(spacing);
        let region = strict_new!(RectangularPocket; p(0, 0), p(10, height)).unwrap();
        let report = rectangular_beads(
            &region,
            BeadFillAxis::Horizontal,
            r(2),
            r(spacing),
            128,
            PredicatePolicy::STRICT,
        ).unwrap();
        let expected = if height < 2 {
            0
        } else {
            ((height - 2) / spacing + 1) as usize
        };

        prop_assert_eq!(report.beads.len(), expected);
        prop_assert_eq!(report.stop, RectangularScheduleStop::GeometryExhausted);
        for (index, bead) in report.beads.iter().enumerate() {
            prop_assert_eq!(bead.index, index);
            prop_assert_eq!(&bead.pitch_position, &r(1 + index as i64 * spacing));
            prop_assert_eq!(bead.segment.start().x.clone(), r(0));
            prop_assert_eq!(bead.segment.end().x.clone(), r(10));
            prop_assert_eq!(bead.segment.start().y.clone(), bead.pitch_position.clone());
            prop_assert_eq!(bead.segment.end().y.clone(), bead.pitch_position.clone());
        }
    }

    /// The generated height always fits a first bead. Check that every connector joins
    /// the indexed deposition endpoints in sequence.
    #[test]
    fn rectangular_serpentine_infill_graph_generated_links_are_endpoint_continuous(
        height in 2_i16..=100,
        spacing in 1_i16..=20,
    ) {
        let height = i64::from(height);
        let spacing = i64::from(spacing);
        let region = strict_new!(RectangularPocket; p(0, 0), p(10, height)).unwrap();
        let report = rectangular_beads(
            &region,
            BeadFillAxis::Horizontal,
            r(2),
            r(spacing),
            128,
            PredicatePolicy::STRICT,
        ).unwrap();
        prop_assert_eq!(report.beads.len(), ((height - 2) / spacing + 1) as usize);
        let expected_links = report.beads.len().saturating_sub(1);
        let graph = rectangular_serpentine_infill_graph(
            region,
            BeadFillAxis::Horizontal,
            r(2),
            r(spacing),
            128,
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(graph.links.len(), expected_links);
        prop_assert_eq!(graph.deposition_segments.len(), graph.beads.len());
        for (index, link) in graph.links.iter().enumerate() {
            prop_assert_eq!(link.from_bead, index);
            prop_assert_eq!(link.to_bead, index + 1);
            prop_assert_eq!(
                link.connector.start(),
                graph.deposition_segments[index].end()
            );
            prop_assert_eq!(
                link.connector.end(),
                graph.deposition_segments[index + 1].start()
            );
        }
    }

    /// Apply the margin to each bound independently, including flat and point overhangs.
    /// The generated base contains every expanded footprint.
    #[test]
    fn rectangular_support_footprint_generated_margin_is_exact(
        x0 in 0_i16..=40,
        y0 in 0_i16..=40,
        width in 0_i16..=20,
        height in 0_i16..=20,
        margin in 0_i16..=10,
    ) {
        let x0 = i64::from(x0);
        let y0 = i64::from(y0);
        let width = i64::from(width);
        let height = i64::from(height);
        let margin = i64::from(margin);
        let overhang = strict_new!(RectangularPocket;
            p(x0, y0),
            p(x0 + width, y0 + height),
        ).unwrap();
        let base = strict_new!(RectangularPocket; p(-20, -20), p(80, 80)).unwrap();
        let report = rectangular_support_footprint(
            overhang,
            base,
            r(margin),
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(report.footprint.min(), &p(x0 - margin, y0 - margin));
        prop_assert_eq!(report.footprint.max(), &p(x0 + width + margin, y0 + height + margin));
        prop_assert_eq!(report.status, SupportFootprintStatus::ContainedInBase);
    }

    /// Subtract a positive inner rectangle with equal margins. Check the intersection,
    /// each remaining strip and the exact area removed, including full coverage at zero
    /// margin.
    #[test]
    fn rectangular_region_set_algebra_generated_inner_cut_removes_exact_area(
        x0 in 0_i16..=20,
        y0 in 0_i16..=20,
        width in 1_i16..=20,
        height in 1_i16..=20,
        inset in 0_i16..=5,
    ) {
        let x0 = i64::from(x0);
        let y0 = i64::from(y0);
        let width = i64::from(width);
        let height = i64::from(height);
        let inset = i64::from(inset);
        let subject = strict_new!(RectangularPocket;
            p(x0, y0),
            p(x0 + width + 2 * inset, y0 + height + 2 * inset),
        ).unwrap();
        let cutter = strict_new!(RectangularPocket;
            p(x0 + inset, y0 + inset),
            p(x0 + inset + width, y0 + inset + height),
        ).unwrap();
        let report = subtract_rectangular_region(
            subject,
            cutter,
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(report.relation, RectangularRegionRelation::AreaOverlap);
        prop_assert_eq!(
            report.intersection.as_ref().unwrap().min(),
            &p(x0 + inset, y0 + inset)
        );
        prop_assert_eq!(
            report.intersection.as_ref().unwrap().max(),
            &p(x0 + inset + width, y0 + inset + height)
        );
        let x1 = x0 + inset;
        let x2 = x1 + width;
        let x3 = x2 + inset;
        let y1 = y0 + inset;
        let y2 = y1 + height;
        let y3 = y2 + inset;
        if inset == 0 {
            prop_assert!(report.remainder.is_empty());
        } else {
            let strips = [
                (p(x0, y0), p(x1, y3)),
                (p(x2, y0), p(x3, y3)),
                (p(x1, y0), p(x2, y1)),
                (p(x1, y2), p(x2, y3)),
            ];
            prop_assert_eq!(report.remainder.len(), strips.len());
            for (piece, (low, high)) in report.remainder.iter().zip(strips) {
                prop_assert_eq!(piece.min(), &low);
                prop_assert_eq!(piece.max(), &high);
            }
        }
        let remaining = report.remainder.iter().fold(r(0), |sum, piece| {
            sum + piece.width() * piece.height()
        });
        prop_assert_eq!(r((x3 - x0) * (y3 - y0)) - remaining, r(width * height));
        for piece in &report.remainder {
            prop_assert_ne!(&piece.min().x, &piece.max().x);
            prop_assert_ne!(&piece.min().y, &piece.max().y);
        }
    }

    /// Cut off the right and upper strips in sequence. Verify the remaining lower-left
    /// rectangle, both area totals and each stage certificate.
    #[test]
    fn rectangular_rest_material_generated_cross_cuts_conserve_exact_area(
        width in 2_i16..=80,
        height in 2_i16..=80,
        vertical_x in 1_i16..=79,
        horizontal_y in 1_i16..=79,
    ) {
        let width = i64::from(width);
        let height = i64::from(height);
        let vertical_x = i64::from(vertical_x).min(width - 1);
        let horizontal_y = i64::from(horizontal_y).min(height - 1);
        let stock = strict_new!(RectangularPocket; p(0, 0), p(width, height)).unwrap();
        let cutters = vec![
            strict_new!(RectangularPocket; p(vertical_x, 0), p(width, height)).unwrap(),
            strict_new!(RectangularPocket; p(0, horizontal_y), p(width, height)).unwrap(),
        ];
        let graph = rectangular_rest_material_graph(
            stock,
            cutters,
            PredicatePolicy::STRICT,
        ).unwrap();
        let expected_remaining = r(vertical_x * horizontal_y);
        let expected_removed = r(width * height - vertical_x * horizontal_y);

        prop_assert_eq!(graph.remaining().len(), 1);
        prop_assert_eq!(graph.remaining()[0].min(), &p(0, 0));
        prop_assert_eq!(graph.remaining()[0].max(), &p(vertical_x, horizontal_y));
        prop_assert!(graph.all_area_certified());
        prop_assert_eq!(graph.remaining_area(), expected_remaining);
        prop_assert_eq!(graph.removed_area(), expected_removed);
        prop_assert_eq!(
            graph.remaining().iter().fold(r(0), |sum, piece| {
                sum + piece.width() * piece.height()
            }),
            graph.remaining_area()
        );
        for stage in graph.stages() {
            prop_assert!(stage.area_certification().all_satisfied());
            prop_assert_eq!(stage.cuts().len(), stage.before().len());
        }
    }

    /// A horizontal left offset preserves length and endpoint abscissas. Traversal
    /// direction selects the signed change in height.
    #[test]
    fn horizontal_offset_preserves_generated_integer_axis_length(
        x0 in -100_i16..=100,
        x1 in -100_i16..=100,
        y in -100_i16..=100,
        distance in 0_i16..=100,
    ) {
        prop_assume!(x0 != x1);
        let segment = strict_segment!(
            p(i64::from(x0), i64::from(y)),
            p(i64::from(x1), i64::from(y)),
        );
        let offset = offset_axis_aligned_segment(
            &segment,
            r(i64::from(distance)),
            OffsetSide::Left,
            PredicatePolicy::STRICT,
        ).unwrap();

        let dy = if x1 > x0 { distance } else { -distance };
        let expected_y = r(i64::from(y + dy));
        prop_assert_eq!(&offset.segment.start().y, &expected_y);
        prop_assert_eq!(&offset.segment.end().y, &expected_y);
        prop_assert_eq!(
            offset.segment.axis_length(PredicatePolicy::STRICT),
            segment.axis_length(PredicatePolicy::STRICT)
        );
        prop_assert_eq!(
            offset.segment.start().x.clone() - segment.start().x.clone(),
            Real::zero()
        );
        prop_assert_eq!(
            offset.segment.end().x.clone() - segment.end().x.clone(),
            Real::zero()
        );
    }

    /// A single rectangular detour must add the requested length, including odd
    /// extensions requiring a half-integer amplitude. Replay the target independently.
    #[test]
    fn single_detour_meander_generated_length_is_baseline_plus_extra(
        length in 1_i16..=200,
        extra in 0_i16..=200,
    ) {
        let source = strict_segment!(p(0, 0), p(i64::from(length), 0));
        let meander = single_detour_meander(
            &source,
            r(i64::from(extra)),
            OffsetSide::Left,
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(
            meander.exact_axis_length(PredicatePolicy::STRICT).unwrap(),
            r(i64::from(length) + i64::from(extra))
        );
        prop_assert!(
            meander
                .certify_target_length(r(i64::from(length) + i64::from(extra)), PredicatePolicy::STRICT)
                .unwrap()
                .all_satisfied()
        );
    }

    /// Compare the signed skew of a two-leg route and a straight one with the integer
    /// sum of the legs minus the second length.
    #[test]
    fn differential_pair_skew_generated_axis_routes_certify_exact_difference(
        first_horizontal in 1_i16..=200,
        first_vertical in 1_i16..=200,
        second_horizontal in 1_i16..=200,
    ) {
        let first = vec![
            strict_segment!(p(0, 0), p(i64::from(first_horizontal), 0)),
            strict_segment!(
                p(i64::from(first_horizontal), 0),
                p(i64::from(first_horizontal), i64::from(first_vertical)),
            ),
        ];
        let second = vec![strict_segment!(
            p(0, 10),
            p(i64::from(second_horizontal), 10),
        )];
        let expected = i64::from(first_horizontal) + i64::from(first_vertical)
            - i64::from(second_horizontal);
        let report = certify_differential_pair_skew(
            &first,
            &second,
            r(expected),
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(report.first_length, r(i64::from(first_horizontal) + i64::from(first_vertical)));
        prop_assert_eq!(report.second_length, r(i64::from(second_horizontal)));
        prop_assert_eq!(report.actual_skew, r(expected));
        prop_assert!(report.certification.all_satisfied());
    }

    /// Build the route from a positive integer rate times a positive integer duration
    /// and require exact replay of that product.
    #[test]
    fn constant_feed_time_generated_axis_routes_certify_exact_product(
        feed_rate in 1_i16..=20,
        time in 1_i16..=20,
    ) {
        let path_length = i64::from(feed_rate) * i64::from(time);
        let route = vec![strict_segment!(p(0, 0), p(path_length, 0))];
        let report = certify_constant_feed_time(
            &route,
            r(i64::from(feed_rate)),
            r(i64::from(time)),
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(report.path_length, r(path_length));
        prop_assert!(report.certification.all_satisfied());
    }

    /// Use distance aT²/4 and a feed ceiling twice the peak to force a triangular
    /// rest-to-rest profile.
    #[test]
    fn acceleration_limited_feed_time_generated_triangular_profiles_certify(
        accel_scale in 1_i16..=8,
        time in 1_i16..=20,
    ) {
        let acceleration = 4 * i64::from(accel_scale);
        let time = i64::from(time);
        let path_length = i64::from(accel_scale) * time * time;
        let max_feed = acceleration * time;
        let route = vec![strict_segment!(p(0, 0), p(path_length, 0))];
        let report = certify_acceleration_limited_feed_time(
            &route,
            r(max_feed),
            r(acceleration),
            r(time),
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(report.path_length, r(path_length));
        prop_assert_eq!(report.profile, AccelerationLimitedFeedProfileClass::Triangular);
        prop_assert!(report.certification.all_satisfied());
    }

    /// At unit acceleration the two ramps contribute the square of the maximum feed to
    /// distance. A positive cruise interval forces a trapezoid.
    #[test]
    fn acceleration_limited_feed_time_generated_trapezoidal_profiles_certify(
        max_feed in 1_i16..=20,
        cruise_time in 1_i16..=20,
    ) {
        let max_feed = i64::from(max_feed);
        let cruise_time = i64::from(cruise_time);
        let path_length = max_feed * max_feed + max_feed * cruise_time;
        let target_time = 2 * max_feed + cruise_time;
        let route = vec![strict_segment!(p(0, 0), p(path_length, 0))];
        let report = certify_acceleration_limited_feed_time(
            &route,
            r(max_feed),
            r(1),
            r(target_time),
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(report.path_length, r(path_length));
        prop_assert_eq!(report.profile, AccelerationLimitedFeedProfileClass::Trapezoidal);
        prop_assert!(report.certification.all_satisfied());
    }

    /// For four intervals of duration q and jerk magnitude j, verify length 2jq³, peak
    /// feed jq² and peak acceleration jq.
    #[test]
    fn symmetric_jerk_limited_feed_time_generated_profiles_certify(
        jerk in 1_i16..=6,
        quarter_time in 1_i16..=10,
    ) {
        let jerk = i64::from(jerk);
        let total_time = 4 * i64::from(quarter_time);
        let path_length = jerk * i64::from(quarter_time).pow(3) * 2;
        let peak_feed = jerk * i64::from(quarter_time).pow(2);
        let peak_acceleration = jerk * i64::from(quarter_time);
        let route = vec![strict_segment!(p(0, 0), p(path_length, 0))];
        let report = certify_symmetric_jerk_limited_feed_time(
            &route,
            r(peak_feed),
            r(peak_acceleration),
            r(jerk),
            r(total_time),
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(report.path_length, r(path_length));
        prop_assert_eq!(report.peak_feed_rate, r(peak_feed));
        prop_assert_eq!(report.peak_acceleration, r(peak_acceleration));
        prop_assert!(report.certification.all_satisfied());
    }

    /// Scale all three axis limits by one positive rational derivative. Planning must
    /// recover the original path limits exactly.
    #[test]
    fn affine_axis_projection_generated_exact_bottleneck_replays(
        derivative_numerator in 1_i16..=12,
        derivative_denominator in 1_i16..=12,
        feed in 1_i16..=30,
        acceleration in 1_i16..=30,
        jerk in 1_i16..=30,
    ) {
        let derivative = rq(
            i64::from(derivative_numerator),
            i64::from(derivative_denominator),
        );
        let expected_feed = r(i64::from(feed));
        let expected_acceleration = r(i64::from(acceleration));
        let expected_jerk = r(i64::from(jerk));
        let planned = plan_axis_projected_motion_limits(
            &[AffineSpanAxisProjection {
                absolute_axis_derivatives: vec![derivative.clone()],
            }],
            &[AxisMotionLimits {
                maximum_velocity: &derivative * &expected_feed,
                maximum_acceleration: &derivative * &expected_acceleration,
                maximum_jerk: &derivative * &expected_jerk,
            }],
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert!(planned.all_satisfied());
        prop_assert_eq!(&planned.maximum_path_feed, &expected_feed);
        prop_assert_eq!(&planned.maximum_path_acceleration, &expected_acceleration);
        prop_assert_eq!(&planned.maximum_path_jerk, &expected_jerk);
    }

    /// For a right-angle turn compare the replay verdict with both integer inequalities
    /// on feed and centripetal acceleration.
    #[test]
    fn corner_lookahead_generated_centripetal_bound_matches_integer_oracle(
        feed in 0_i16..=30,
        max_feed in 1_i16..=30,
        acceleration in 1_i16..=20,
        radius in 1_i16..=20,
    ) {
        let spans = vec![
            TangentSpan::from_line_segment(&strict_segment!(p(0, 0), p(10, 0))),
            TangentSpan::from_line_segment(&strict_segment!(p(10, 0), p(10, 10))),
        ];
        let report = certify_corner_lookahead_limits(
            &spans,
            r(i64::from(feed)),
            r(i64::from(max_feed)),
            r(i64::from(acceleration)),
            r(i64::from(radius)),
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(report.joins[0].class, CornerLookaheadJoinClass::RadiusLimitedCorner);
        let expected = i64::from(feed) <= i64::from(max_feed)
            && i64::from(feed).pow(2) <= i64::from(acceleration) * i64::from(radius);
        prop_assert_eq!(report.all_satisfied(), expected);
    }

    /// For one span require both feed caps and a change in squared speed bounded in
    /// magnitude by twice acceleration times length.
    #[test]
    fn lookahead_feed_schedule_generated_span_bound_matches_integer_oracle(
        length in 1_i16..=50,
        start_feed in 0_i16..=30,
        end_feed in 0_i16..=30,
        max_feed in 1_i16..=30,
        acceleration in 1_i16..=30,
    ) {
        let line = strict_segment!(p(0, 0), p(i64::from(length), 0));
        let route = vec![FeedPathElement::Line(line.clone())];
        let spans = vec![TangentSpan::from_line_segment(&line)];
        let schedule = LookaheadFeedSchedule {
            entry_feed: r(i64::from(start_feed)),
            corner_feeds: vec![],
            corner_radii: vec![],
            exit_feed: r(i64::from(end_feed)),
        };
        let report = certify_lookahead_feed_schedule(
            &route,
            &spans,
            &schedule,
            r(i64::from(max_feed)),
            r(i64::from(acceleration)),
            PredicatePolicy::STRICT,
        ).unwrap();

        let start_sq = i64::from(start_feed).pow(2);
        let end_sq = i64::from(end_feed).pow(2);
        let budget = 2 * i64::from(acceleration) * i64::from(length);
        let expected = i64::from(start_feed) <= i64::from(max_feed)
            && i64::from(end_feed) <= i64::from(max_feed)
            && (end_sq - start_sq).abs() <= budget;
        prop_assert_eq!(report.all_satisfied(), expected);
    }

    /// Replay both caller ceilings after planning one span and check that each selected
    /// boundary feed stays within its respective limit.
    #[test]
    fn lookahead_planner_generated_single_spans_replay_every_limit(
        length in 1_i16..=50,
        entry_limit in 0_i16..=30,
        exit_limit in 0_i16..=30,
        max_feed in 1_i16..=30,
        acceleration in 1_i16..=30,
    ) {
        let line = strict_segment!(p(0, 0), p(i64::from(length), 0));
        let route = vec![FeedPathElement::Line(line.clone())];
        let spans = vec![TangentSpan::from_line_segment(&line)];
        let limits = LookaheadFeedPlanningLimits {
            maximum_entry_feed: r(i64::from(entry_limit)),
            maximum_corner_feeds: vec![],
            corner_radii: vec![],
            maximum_exit_feed: r(i64::from(exit_limit)),
        };
        let planned = plan_lookahead_feed_schedule(
            &route,
            &spans,
            &limits,
            r(i64::from(max_feed)),
            r(i64::from(acceleration)),
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert!(planned.all_satisfied());
        prop_assert_eq!(planned.caller_limit_certifications.len(), 2);
        prop_assert!(matches!(
            compare_reals(
                &planned.schedule.entry_feed,
                &limits.maximum_entry_feed,
                PredicatePolicy::STRICT,
            ).value(),
            Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
        ));
        prop_assert!(matches!(
            compare_reals(
                &planned.schedule.exit_feed,
                &limits.maximum_exit_feed,
                PredicatePolicy::STRICT,
            ).value(),
            Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
        ));
    }

    /// Generate even durations and constant positive acceleration. Integrate velocity to
    /// set the length and certify the span at its exact peak limits.
    #[test]
    fn jerk_ramp_generated_constant_acceleration_spans_certify(
        start_feed in 0_i16..=20,
        acceleration in 1_i16..=8,
        half_time in 1_i16..=8,
    ) {
        let start_feed = i64::from(start_feed);
        let acceleration = i64::from(acceleration);
        let time = 2 * i64::from(half_time);
        let end_feed = start_feed + acceleration * time;
        let length = start_feed * time + acceleration * time * time / 2;
        let route = vec![FeedPathElement::Line(strict_segment!(p(0, 0), p(length, 0)))];
        let proposal = JerkRampSpanProposal {
            start_feed: r(start_feed),
            end_feed: r(end_feed),
            start_acceleration: r(acceleration),
            end_acceleration: r(acceleration),
            traversal_time: r(time),
        };
        let report = certify_jerk_ramp_feed_schedule(
            &route,
            &[proposal],
            r(end_feed),
            r(acceleration),
            r(1),
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(report.spans[0].path_length.clone(), r(length));
        prop_assert!(report.all_satisfied());
    }

    /// Opposite jerk phases cover one sixth and five sixths of the path. Preserve the
    /// exact shared feed even when it is a half-integer.
    #[test]
    fn multi_phase_jerk_ramp_generated_two_phase_profiles_certify(
        acceleration in 1_i16..=8,
        time in 1_i16..=12,
    ) {
        let acceleration = i64::from(acceleration);
        let time = i64::from(time);
        let total_length = acceleration * time * time;
        let mid_feed = acceleration * time / 2;
        let end_feed = acceleration * time;
        let route = vec![FeedPathElement::Line(strict_segment!(p(0, 0), p(total_length, 0)))];
        let phases = vec![vec![
            JerkRampPhaseProposal {
                path_length: rq(acceleration * time * time, 6),
                ramp: JerkRampSpanProposal {
                    start_feed: Real::zero(),
                    end_feed: rq(acceleration * time, 2),
                    start_acceleration: Real::zero(),
                    end_acceleration: r(acceleration),
                    traversal_time: r(time),
                },
            },
            JerkRampPhaseProposal {
                path_length: rq(5 * acceleration * time * time, 6),
                ramp: JerkRampSpanProposal {
                    start_feed: rq(acceleration * time, 2),
                    end_feed: r(end_feed),
                    start_acceleration: r(acceleration),
                    end_acceleration: Real::zero(),
                    traversal_time: r(time),
                },
            },
        ]];
        let report = certify_multi_phase_jerk_ramp_feed_schedule(
            &route,
            &phases,
            r(end_feed.max(mid_feed)),
            r(acceleration),
            r(acceleration),
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(report.elements[0].route_length.clone(), r(total_length));
        prop_assert!(report.all_satisfied());
    }

    /// Allow up to 32 halvings on one span. Neither boundary may increase and a
    /// monotonic transition exists exactly when at least one stays positive.
    #[test]
    fn jerk_feasible_lookahead_generated_single_spans_replay_exactly(
        length in 1_i16..=20,
        entry_limit in 0_i16..=20,
        exit_limit in 0_i16..=20,
        max_feed in 1_i16..=20,
        acceleration in 1_i16..=20,
        jerk in 1_i16..=20,
    ) {
        let line = strict_segment!(p(0, 0), p(i64::from(length), 0));
        let route = vec![FeedPathElement::Line(line.clone())];
        let spans = vec![TangentSpan::from_line_segment(&line)];
        let limits = LookaheadFeedPlanningLimits {
            maximum_entry_feed: r(i64::from(entry_limit)),
            maximum_corner_feeds: vec![],
            corner_radii: vec![],
            maximum_exit_feed: r(i64::from(exit_limit)),
        };
        let planned = plan_jerk_feasible_lookahead_schedule(
            &route,
            &spans,
            &limits,
            r(i64::from(max_feed)),
            r(i64::from(acceleration)),
            r(i64::from(jerk)),
            32,
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert!(planned.all_satisfied());
        prop_assert_eq!(planned.span_transitions.len(), 1);
        let has_positive_boundary = planned.schedule.entry_feed != Real::zero()
            || planned.schedule.exit_feed != Real::zero();
        prop_assert_eq!(planned.span_transitions[0].is_some(), has_positive_boundary);
        prop_assert!(matches!(
            compare_reals(
                &planned.schedule.entry_feed,
                &planned.acceleration_plan.schedule.entry_feed,
                PredicatePolicy::STRICT,
            ).value(),
            Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
        ));
        prop_assert!(matches!(
            compare_reals(
                &planned.schedule.exit_feed,
                &planned.acceleration_plan.schedule.exit_feed,
                PredicatePolicy::STRICT,
            ).value(),
            Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
        ));
    }

    /// Choose length as the sum of boundary feeds times one phase duration. Recover two
    /// such phases with zero outer accelerations whenever either feed is positive.
    #[test]
    fn monotonic_jerk_planner_generated_boundaries_replay_exactly(
        start_feed in 0_i16..=20,
        end_feed in 0_i16..=20,
        phase_time in 1_i16..=12,
    ) {
        prop_assume!(start_feed != 0 || end_feed != 0);
        let start_feed = i64::from(start_feed);
        let end_feed = i64::from(end_feed);
        let phase_time = i64::from(phase_time);
        let length = (start_feed + end_feed) * phase_time;
        let feed_limit = start_feed.max(end_feed);
        let dynamic_limit = (end_feed - start_feed).abs().max(1);
        let element = FeedPathElement::Line(strict_segment!(p(0, 0), p(length, 0)));
        let planned = plan_monotonic_jerk_transition(
            &element,
            r(start_feed),
            r(end_feed),
            r(feed_limit),
            r(dynamic_limit),
            r(dynamic_limit),
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(planned.phases.len(), 2);
        prop_assert_eq!(planned.phases[0].ramp.start_feed.clone(), r(start_feed));
        prop_assert_eq!(planned.phases[1].ramp.end_feed.clone(), r(end_feed));
        prop_assert_eq!(planned.phases[0].ramp.start_acceleration.clone(), Real::zero());
        prop_assert_eq!(planned.phases[1].ramp.end_acceleration.clone(), Real::zero());
        prop_assert_eq!(planned.phases[0].ramp.traversal_time.clone(), r(phase_time));
        prop_assert_eq!(planned.phases[1].ramp.traversal_time.clone(), r(phase_time));
        prop_assert!(planned.all_satisfied());
    }

    /// Duplicate the linear generator endpoints. At a sixteenth-grid parameter the cubic
    /// length equals the squared generator times that parameter.
    #[test]
    fn cubic_ph_generated_constant_hodograph_inverse_length_certifies(
        speed_root in 1_i16..=20,
        numerator in 0_i16..=16,
    ) {
        let speed_root = i64::from(speed_root);
        let numerator = i64::from(numerator);
        let curve = strict_new!(CubicPythagoreanHodograph;
            p(0, 0),
            r(speed_root),
            Real::zero(),
            r(speed_root),
            Real::zero(),
        ).unwrap();
        let parameter = BezierParameter::new(numerator, 16).unwrap();
        let target = rq(speed_root * speed_root * numerator, 16);
        let report =
            certify_cubic_ph_inverse_length(&curve, target, parameter, PredicatePolicy::STRICT)
                .unwrap();

        prop_assert_eq!(curve.exact_length(), r(speed_root * speed_root));
        prop_assert!(report.all_satisfied());
    }

    /// A constant real power coefficient and five zeros give constant speed. Check the
    /// full length and inverse replay at sixteenths including both ends.
    #[test]
    fn quintic_ph_generated_constant_hodograph_inverse_length_certifies(
        speed_root in 1_i16..=20,
        numerator in 0_i16..=16,
    ) {
        let speed_root = i64::from(speed_root);
        let numerator = i64::from(numerator);
        let curve = strict_new!(QuinticPythagoreanHodograph;
            p(0, 0),
            r(speed_root),
            Real::zero(),
            Real::zero(),
            Real::zero(),
            Real::zero(),
            Real::zero(),
        ).unwrap();
        let parameter = BezierParameter::new(numerator, 16).unwrap();
        let target = rq(speed_root * speed_root * numerator, 16);
        let report =
            certify_quintic_ph_inverse_length(&curve, target, parameter, PredicatePolicy::STRICT)
                .unwrap();

        prop_assert_eq!(curve.exact_length(), r(speed_root * speed_root));
        prop_assert!(report.all_satisfied());
    }

    /// Square a positive integer generator to get both the displacement and endpoint
    /// derivatives. Require all eight smoothing constraints to pass.
    #[test]
    fn quintic_ph_generated_constant_hodograph_g1_smoothing_certifies(
        speed_root in 1_i16..=20,
    ) {
        let speed_root = i64::from(speed_root);
        let speed = speed_root * speed_root;
        let curve = strict_new!(QuinticPythagoreanHodograph;
            p(0, 0),
            r(speed_root),
            Real::zero(),
            Real::zero(),
            Real::zero(),
            Real::zero(),
            Real::zero(),
        ).unwrap();

        let report = certify_quintic_ph_g1_smoothing(
            &curve,
            p(0, 0),
            p(speed, 0),
            p(speed, 0),
            p(speed, 0),
            PredicatePolicy::STRICT,
        )
        .unwrap();

        prop_assert_eq!(curve.exact_length(), r(speed));
        prop_assert_eq!(report.certification.rows.len(), 8);
        prop_assert!(report.all_satisfied());
    }

    /// For up to eight bumps verify total length and its certificate. Positive extension
    /// gives three segments per bump and zero leaves one segment.
    #[test]
    fn multi_detour_meander_generated_length_is_baseline_plus_extra(
        length in 1_i16..=200,
        extra in 0_i16..=200,
        bump_count in 1_u64..=8,
    ) {
        let source = strict_segment!(p(0, 0), p(i64::from(length), 0));
        let meander = multi_detour_meander(
            &source,
            r(i64::from(extra)),
            bump_count,
            OffsetSide::Left,
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(
            meander.exact_axis_length(PredicatePolicy::STRICT).unwrap(),
            r(i64::from(length) + i64::from(extra))
        );
        prop_assert!(
            meander
                .certify_target_length(r(i64::from(length) + i64::from(extra)), PredicatePolicy::STRICT)
                .unwrap()
                .all_satisfied()
        );
        if extra == 0 {
            prop_assert_eq!(meander.segments.len(), 1);
        } else {
            prop_assert_eq!(meander.segments.len(), bump_count as usize * 3);
        }
    }

    /// For either starting side, alternating detours preserve the requested extension
    /// and use three legs per bump unless the extension vanishes.
    #[test]
    fn alternating_detour_meander_generated_length_is_baseline_plus_extra(
        length in 1_i16..=200,
        extra in 0_i16..=200,
        bump_count in 1_u64..=8,
        starts_left in any::<bool>(),
    ) {
        let source = strict_segment!(p(0, 0), p(i64::from(length), 0));
        let first_side = if starts_left {
            OffsetSide::Left
        } else {
            OffsetSide::Right
        };
        let meander = alternating_detour_meander(
            &source,
            r(i64::from(extra)),
            bump_count,
            first_side,
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(
            meander.exact_axis_length(PredicatePolicy::STRICT).unwrap(),
            r(i64::from(length) + i64::from(extra))
        );
        prop_assert!(
            meander
                .certify_target_length(r(i64::from(length) + i64::from(extra)), PredicatePolicy::STRICT)
                .unwrap()
                .all_satisfied()
        );
        if extra == 0 {
            prop_assert_eq!(meander.segments.len(), 1);
        } else {
            prop_assert_eq!(meander.segments.len(), bump_count as usize * 3);
        }
    }

    /// Three independent nonnegative amplitudes contribute twice their sum. Check both
    /// the measured candidate length and the solver verdict.
    #[test]
    fn nonuniform_detour_meander_generated_length_is_baseline_plus_amplitudes(
        length in 1_i16..=200,
        a in 0_i16..=50,
        b in 0_i16..=50,
        c in 0_i16..=50,
    ) {
        let source = strict_segment!(p(0, 0), p(i64::from(length), 0));
        let amplitudes = vec![r(i64::from(a)), r(i64::from(b)), r(i64::from(c))];
        let expected_extra = i64::from(a + b + c) * 2;
        let meander = nonuniform_detour_meander(
            &source,
            amplitudes,
            OffsetSide::Left,
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(&meander.extra_length, &r(expected_extra));
        prop_assert_eq!(
            meander.exact_axis_length(PredicatePolicy::STRICT).unwrap(),
            r(i64::from(length) + expected_extra)
        );
        prop_assert!(
            meander
                .certify_target_length(r(i64::from(length) + expected_extra), PredicatePolicy::STRICT)
                .unwrap()
                .all_satisfied()
        );
    }

    /// With no obstacles each positive detour stays left. Require the final length and
    /// replay to agree with the requested extension.
    #[test]
    fn obstacle_aware_detour_meander_generated_empty_obstacles_keeps_preferred_side(
        length in 3_i16..=200,
        extra in 1_i16..=200,
        bump_count in 1_u64..=8,
    ) {
        let source = strict_segment!(p(0, 0), p(i64::from(length), 0));
        let routed = obstacle_aware_detour_meander(
            &source,
            r(i64::from(extra)),
            bump_count,
            OffsetSide::Left,
            vec![],
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(
            routed.selected_sides,
            vec![OffsetSide::Left; bump_count as usize]
        );
        prop_assert_eq!(
            routed.meander.exact_axis_length(PredicatePolicy::STRICT).unwrap(),
            r(i64::from(length) + i64::from(extra))
        );
        prop_assert!(
            routed
                .meander
                .certify_target_length(r(i64::from(length) + i64::from(extra)), PredicatePolicy::STRICT)
                .unwrap()
                .all_satisfied()
        );
    }

    /// Check slot indices and amplitudes even at zero amplitude. With neither side
    /// blocked each slot keeps its preferred side.
    #[test]
    fn meander_placement_slots_generated_empty_obstacles_select_preferred_side(
        amplitude in 0_i16..=50,
        bump_count in 1_u64..=8,
    ) {
        let source = strict_segment!(p(0, 0), p(80, 0));
        let report = classify_meander_placement_slots(
            &source,
            r(i64::from(amplitude)),
            bump_count,
            OffsetSide::Left,
            Vec::new(),
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(report.slots.len(), bump_count as usize);
        for (index, slot) in report.slots.iter().enumerate() {
            prop_assert_eq!(slot.index, index as u64);
            prop_assert_eq!(&slot.amplitude, &r(i64::from(amplitude)));
            prop_assert!(!slot.preferred_blocked);
            prop_assert!(!slot.opposite_blocked);
            prop_assert_eq!(slot.selected_side, Some(OffsetSide::Left));
        }
    }

    /// The first upper run always passes through (5, 10). Every generated disk there
    /// forces that window to the right.
    #[test]
    fn meander_keepout_slots_generated_round_obstacles_block_preferred_side(
        radius in 1_i16..=5,
        bump_count in 1_u64..=8,
    ) {
        let source = strict_segment!(p(0, 0), p(80, 0));
        let keepout = MeanderKeepout::Circular {
            center: p(5, 10),
            radius: r(i64::from(radius)),
        };
        let report = classify_meander_placement_slots_with_keepouts(
            &source,
            r(10),
            bump_count,
            OffsetSide::Left,
            vec![keepout],
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(report.slots.len(), bump_count as usize);
        prop_assert!(report.slots[0].preferred_blocked);
        prop_assert!(!report.slots[0].opposite_blocked);
        prop_assert_eq!(report.slots[0].selected_side, Some(OffsetSide::Right));
    }

    /// Two windows with an optional gap retain their independent bases and amplitudes
    /// and both choose right when unobstructed.
    #[test]
    fn meander_candidate_slots_generated_empty_obstacles_keep_amplitudes(
        length_a in 1_i16..=80,
        gap in 0_i16..=20,
        length_b in 1_i16..=80,
        amplitude_a in 0_i16..=30,
        amplitude_b in 0_i16..=30,
    ) {
        let first = MeanderPlacementCandidate {
            base: strict_segment!(p(0, 0), p(i64::from(length_a), 0)),
            amplitude: r(i64::from(amplitude_a)),
        };
        let second_start = i64::from(length_a + gap);
        let second = MeanderPlacementCandidate {
            base: strict_segment!(
                p(second_start, 0),
                p(second_start + i64::from(length_b), 0),
            ),
            amplitude: r(i64::from(amplitude_b)),
        };
        let report = classify_meander_candidate_slots(
            vec![first.clone(), second.clone()],
            OffsetSide::Right,
            Vec::new(),
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(report.slots.len(), 2);
        prop_assert_eq!(&report.slots[0].base, &first.base);
        prop_assert_eq!(&report.slots[0].amplitude, &first.amplitude);
        prop_assert_eq!(report.slots[0].selected_side, Some(OffsetSide::Right));
        prop_assert_eq!(&report.slots[1].base, &second.base);
        prop_assert_eq!(&report.slots[1].amplitude, &second.amplitude);
        prop_assert_eq!(report.slots[1].selected_side, Some(OffsetSide::Right));
    }

    /// A right offset of an east-to-north turn adds the nonnegative distance to the radius
    /// while preserving center and sweep.
    #[test]
    fn cardinal_arc_outward_offset_preserves_generated_quarter_turns(
        cx in -100_i16..=100,
        cy in -100_i16..=100,
        radius in 1_i16..=100,
        distance in 0_i16..=100,
    ) {
        let arc = CircularArc::cardinal(
            p(i64::from(cx), i64::from(cy)),
            r(i64::from(radius)),
            CardinalPoint::East,
            CardinalPoint::North,
            ArcDirection::Ccw,
            PredicatePolicy::STRICT,
        ).unwrap();
        let offset = offset_cardinal_arc(
            &arc,
            r(i64::from(distance)),
            OffsetSide::Right,
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(offset.arc.facts().quarter_turns, arc.facts().quarter_turns);
        prop_assert_eq!(offset.arc.radius(), &r(i64::from(radius) + i64::from(distance)));
        prop_assert_eq!(offset.arc.center(), arc.center());
    }

    /// Orthogonal scaled 3–4–5 vectors on a translated circle give a quarter turn. Its
    /// squared chord is twice the squared radius.
    #[test]
    fn explicit_circular_arc_accepts_generated_pythagorean_endpoints(
        scale in 1_i16..=50,
        cx in -100_i16..=100,
        cy in -100_i16..=100,
    ) {
        let scale = i64::from(scale);
        let center = p(i64::from(cx), i64::from(cy));
        let start = p(i64::from(cx) + 3 * scale, i64::from(cy) + 4 * scale);
        let end = p(i64::from(cx) - 4 * scale, i64::from(cy) + 3 * scale);
        let arc = strict_new!(ExplicitCircularArc;
            center,
            r(5 * scale),
            start.clone(),
            end.clone(),
            ArcDirection::Ccw,
        ).unwrap();

        prop_assert_eq!(arc.start(), &start);
        prop_assert_eq!(arc.end(), &end);
        prop_assert_eq!(&arc.facts().radius_squared, &r(25 * scale * scale));
        prop_assert_eq!(arc.chord_length_squared(), r(50 * scale * scale));
        prop_assert_eq!(arc.facts().sweep_class, ExplicitArcSweepClass::LessThanHalfTurn);
        prop_assert_eq!(
            arc.certified_sweep_length(),
            Some(r(5 * scale) * Real::pi() * Real::new(Rational::fraction(1, 2).unwrap()))
        );
    }

    /// A noncardinal full-turn seam admits the north and east poles in either orientation
    /// and excludes the center.
    #[test]
    fn explicit_circular_arc_generated_full_circle_classifies_cardinal_points_on_arc(
        scale in 1_i16..=50,
        cx in -100_i16..=100,
        cy in -100_i16..=100,
        clockwise in any::<bool>(),
    ) {
        let scale = i64::from(scale);
        let center = p(i64::from(cx), i64::from(cy));
        let start = p(i64::from(cx) + 3 * scale, i64::from(cy) + 4 * scale);
        let direction = if clockwise { ArcDirection::Cw } else { ArcDirection::Ccw };
        let arc = strict_new!(ExplicitCircularArc;
            center.clone(),
            r(5 * scale),
            start.clone(),
            start,
            direction,
        ).unwrap();
        let north = p(i64::from(cx), i64::from(cy) + 5 * scale);
        let east = p(i64::from(cx) + 5 * scale, i64::from(cy));

        prop_assert_eq!(
            arc.classify_point(&north, PredicatePolicy::STRICT),
            ExplicitArcPointClassification::OnArc
        );
        prop_assert_eq!(
            arc.classify_point(&east, PredicatePolicy::STRICT),
            ExplicitArcPointClassification::OnArc
        );
        prop_assert_eq!(
            arc.classify_point(&center, PredicatePolicy::STRICT),
            ExplicitArcPointClassification::OffCircle
        );
    }

    /// The horizontal chord through a scaled seam meets the full circle there and at its
    /// reflection across the vertical axis.
    #[test]
    fn explicit_circular_arc_generated_full_circle_horizontal_line_intersects_twice(
        scale in 1_i16..=50,
    ) {
        let scale = i64::from(scale);
        let arc = strict_new!(ExplicitCircularArc;
            p(0, 0),
            r(5 * scale),
            p(3 * scale, 4 * scale),
            p(3 * scale, 4 * scale),
            ArcDirection::Ccw,
        ).unwrap();
        let line = strict_segment!(p(-10 * scale, 4 * scale), p(10 * scale, 4 * scale));
        let report = arc.intersect_axis_aligned_segment(&line, PredicatePolicy::STRICT);

        prop_assert_eq!(report.class, LineExplicitArcIntersectionClass::Secant);
        prop_assert_eq!(report.points, vec![p(3 * scale, 4 * scale), p(-3 * scale, 4 * scale)]);
    }

    /// A full turn in either direction covers the minor sweep starting at its seam.
    #[test]
    fn explicit_circular_arc_generated_full_circle_covers_minor_arc(
        scale in 1_i16..=50,
        clockwise in any::<bool>(),
    ) {
        let scale = i64::from(scale);
        let direction = if clockwise { ArcDirection::Cw } else { ArcDirection::Ccw };
        let full = strict_new!(ExplicitCircularArc;
            p(0, 0),
            r(5 * scale),
            p(3 * scale, 4 * scale),
            p(3 * scale, 4 * scale),
            direction,
        ).unwrap();
        let minor = strict_new!(ExplicitCircularArc;
            p(0, 0),
            r(5 * scale),
            p(3 * scale, 4 * scale),
            p(-3 * scale, 4 * scale),
            ArcDirection::Ccw,
        ).unwrap();
        let report = full.classify_same_circle_overlap(&minor, PredicatePolicy::STRICT);

        prop_assert_eq!(report.class, ExplicitArcOverlapClass::FirstCoversSecond);
    }

    /// Centers separated by two radii give external tangency at the shared start. Check the
    /// squared evidence and both contact reports.
    #[test]
    fn explicit_circular_arc_generated_external_tangent_relation(
        radius in 1_i16..=50,
    ) {
        let radius = i64::from(radius);
        let left = strict_new!(ExplicitCircularArc;
            p(0, 0),
            r(radius),
            p(radius, 0),
            p(0, radius),
            ArcDirection::Ccw,
        ).unwrap();
        let right = strict_new!(ExplicitCircularArc;
            p(2 * radius, 0),
            r(radius),
            p(radius, 0),
            p(2 * radius, radius),
            ArcDirection::Ccw,
        ).unwrap();
        let report = left.classify_circle_relation(&right, PredicatePolicy::STRICT);

        prop_assert_eq!(report.class, ExplicitCircleRelationClass::ExternallyTangent);
        prop_assert_eq!(report.center_distance_squared, r(4 * radius * radius));
        prop_assert_eq!(report.radius_sum_squared, r(4 * radius * radius));
        prop_assert_eq!(report.tangent_point, Some(p(radius, 0)));
        let arc_report = left.classify_tangent_intersection(&right, PredicatePolicy::STRICT);
        prop_assert_eq!(arc_report.class, ExplicitArcTangentClass::TangentOnBoth);
        prop_assert_eq!(arc_report.tangent_point, Some(p(radius, 0)));
    }

    /// Equal radii 5s and center separation 6s put the common chord at x = 3s with
    /// endpoints at y = ±4s. Retain both in the pair schedule.
    #[test]
    fn explicit_circular_arc_generated_secant_intersections_are_exact(
        scale in 1_i16..=50,
    ) {
        let scale = i64::from(scale);
        let left = strict_new!(ExplicitCircularArc;
            p(0, 0),
            r(5 * scale),
            p(5 * scale, 0),
            p(5 * scale, 0),
            ArcDirection::Ccw,
        ).unwrap();
        let right = strict_new!(ExplicitCircularArc;
            p(6 * scale, 0),
            r(5 * scale),
            p(11 * scale, 0),
            p(11 * scale, 0),
            ArcDirection::Ccw,
        ).unwrap();
        let report = left.intersect_arc(&right, PredicatePolicy::STRICT);

        prop_assert_eq!(report.class, ExplicitArcIntersectionClass::TwoPoints);
        prop_assert_eq!(report.circle_relation, ExplicitCircleRelationClass::Secant);
        prop_assert_eq!(report.points, vec![p(3 * scale, 4 * scale), p(3 * scale, -4 * scale)]);
        let arrangement = left.arrange_with(&right, PredicatePolicy::STRICT);
        prop_assert_eq!(
            arrangement.class,
            ExplicitArcArrangementClass::DifferentCircleTwoPoints
        );
    }

    /// Check the signed quarter rotation and orthogonality at each end for both senses of
    /// traversal. Zero vectors would satisfy the dot products alone.
    #[test]
    fn explicit_circular_arc_generated_tangents_are_perpendicular_to_radii(
        scale in 1_i16..=50,
        clockwise in any::<bool>(),
    ) {
        let scale = i64::from(scale);
        let direction = if clockwise { ArcDirection::Cw } else { ArcDirection::Ccw };
        let arc = strict_new!(ExplicitCircularArc;
            p(0, 0),
            r(5 * scale),
            p(3 * scale, 4 * scale),
            p(-4 * scale, 3 * scale),
            direction,
        ).unwrap();
        let start_tangent = arc.start_tangent();
        let end_tangent = arc.end_tangent();
        let signed = if clockwise { -scale } else { scale };
        prop_assert_eq!(&start_tangent, &p(-4 * signed, 3 * signed));
        prop_assert_eq!(&end_tangent, &p(-3 * signed, -4 * signed));
        let start_dot = arc.start().x.clone() * start_tangent.x
            + arc.start().y.clone() * start_tangent.y;
        let end_dot = arc.end().x.clone() * end_tangent.x
            + arc.end().y.clone() * end_tangent.y;

        prop_assert_eq!(start_dot, Real::zero());
        prop_assert_eq!(end_dot, Real::zero());
    }

    /// Moving outward by 5d increases both endpoint scales by d. Feed the result into the
    /// opposite radial offset to recover the original quarter turn.
    #[test]
    fn explicit_circular_arc_outward_offset_preserves_generated_pythagorean_shape(
        scale in 1_i16..=50,
        distance in 0_i16..=50,
    ) {
        let scale = i64::from(scale);
        let distance = i64::from(distance);
        let arc = strict_new!(ExplicitCircularArc;
            p(0, 0),
            r(5 * scale),
            p(3 * scale, 4 * scale),
            p(-4 * scale, 3 * scale),
            ArcDirection::Ccw,
        ).unwrap();
        let offset = offset_explicit_arc(
            &arc,
            r(5 * distance),
            OffsetSide::Right,
            PredicatePolicy::STRICT,
        ).unwrap();
        let expected_scale = scale + distance;

        prop_assert_eq!(offset.arc.radius(), &r(5 * expected_scale));
        prop_assert_eq!(offset.arc.start(), &p(3 * expected_scale, 4 * expected_scale));
        prop_assert_eq!(offset.arc.end(), &p(-4 * expected_scale, 3 * expected_scale));
        prop_assert_eq!(&offset.arc.facts().radius_squared, &r(25 * expected_scale * expected_scale));
        let restored = offset_explicit_arc(
            &offset.arc, r(5 * distance), OffsetSide::Left, PredicatePolicy::STRICT,
        ).unwrap();
        prop_assert_eq!(restored.arc, arc);
    }

    /// Identity preserves both dimensions and a quarter turn swaps them, including zero
    /// extents.
    #[test]
    fn cardinal_rect_pad_effective_extents_match_rotation(
        width in 0_i16..=100,
        height in 0_i16..=100,
        rotated in any::<bool>(),
    ) {
        let rotation = if rotated {
            CardinalRotation::Deg90
        } else {
            CardinalRotation::Deg0
        };
        let pad = strict_new!(PcbCardinalRectPad;
            NetId(1),
            TraceLayer(0),
            p(0, 0),
            r(i64::from(width)),
            r(i64::from(height)),
            rotation,
        ).unwrap();
        let effective = pad.effective_rect(PredicatePolicy::STRICT).unwrap();

        if rotated {
            prop_assert_eq!(effective.width(), &r(i64::from(height)));
            prop_assert_eq!(effective.height(), &r(i64::from(width)));
        } else {
            prop_assert_eq!(effective.width(), &r(i64::from(width)));
            prop_assert_eq!(effective.height(), &r(i64::from(height)));
        }
    }

    /// Both endpoints stay at least 20 units inside the square. Half-width plus required
    /// spacing is at most 15 for either traversal.
    #[test]
    fn board_clearance_accepts_generated_interior_axis_traces(
        x0 in 20_i16..=80,
        x1 in 20_i16..=80,
        y in 20_i16..=80,
        width in 0_i16..=10,
        clearance in 0_i16..=10,
    ) {
        prop_assume!(x0 != x1);
        let board = strict_new!(PcbBoardOutline; p(0, 0), p(100, 100)).unwrap();
        let trace = trace(
            1,
            0,
            p(i64::from(x0), i64::from(y)),
            p(i64::from(x1), i64::from(y)),
            i64::from(width),
        );

        prop_assert_eq!(
            check_trace_board_clearance(
                &trace,
                &board,
                &r(i64::from(clearance)),
                PredicatePolicy::STRICT,
            ).status,
            ClearanceStatus::CertifiedClear
        );
    }

    /// The square's four half-planes leave at least 20 units around the centerline,
    /// exceeding every generated sweep and clearance.
    #[test]
    fn convex_board_clearance_accepts_generated_interior_axis_traces(
        x0 in 20_i16..=70,
        x1 in 20_i16..=70,
        y in 20_i16..=70,
        width in 0_i16..=8,
        clearance in 0_i16..=8,
    ) {
        prop_assume!(x0 != x1);
        let board = strict_new!(PcbConvexBoardOutline; vec![
            p(0, 0),
            p(100, 0),
            p(100, 100),
            p(0, 100),
        ]).unwrap();
        let trace = trace(
            1,
            0,
            p(i64::from(x0), i64::from(y)),
            p(i64::from(x1), i64::from(y)),
            i64::from(width),
        );

        prop_assert_eq!(
            check_trace_convex_board_clearance(
                &trace,
                &board,
                &r(i64::from(clearance)),
                PredicatePolicy::STRICT,
            ).status,
            ClearanceStatus::CertifiedClear
        );
    }

    /// The centerline stays at least 15 below the notch floor. The generated radius and
    /// clearance require at most twelve.
    #[test]
    fn orthogonal_board_clearance_accepts_generated_lower_lobe_traces(
        x0 in 20_i16..=80,
        x1 in 20_i16..=80,
        y in 20_i16..=25,
        width in 0_i16..=8,
        clearance in 0_i16..=8,
    ) {
        prop_assume!(x0 != x1);
        let board = strict_new!(PcbOrthogonalBoardOutline; vec![
            p(0, 0),
            p(100, 0),
            p(100, 100),
            p(60, 100),
            p(60, 40),
            p(40, 40),
            p(40, 100),
            p(0, 100),
        ]).unwrap();
        let trace = trace(
            1,
            0,
            p(i64::from(x0), i64::from(y)),
            p(i64::from(x1), i64::from(y)),
            i64::from(width),
        );

        prop_assert_eq!(
            check_trace_orthogonal_board_clearance(
                &trace,
                &board,
                &r(i64::from(clearance)),
                PredicatePolicy::STRICT,
            ).status,
            ClearanceStatus::CertifiedClear
        );
    }

    /// Both endpoints lie within radius 20√2. Convexity keeps the entire centerline
    /// there, leaving room for the sweep and clearance.
    #[test]
    fn circular_board_clearance_accepts_generated_interior_diagonal_traces(
        x0 in -20_i16..=20,
        y0 in -20_i16..=20,
        x1 in -20_i16..=20,
        y1 in -20_i16..=20,
        width in 0_i16..=10,
        clearance in 0_i16..=10,
    ) {
        let board = strict_new!(PcbCircularBoardOutline; p(0, 0), r(50)).unwrap();
        let trace = trace(
            1,
            0,
            p(i64::from(x0), i64::from(y0)),
            p(i64::from(x1), i64::from(y1)),
            i64::from(width),
        );

        prop_assert_eq!(
            check_trace_circular_board_clearance(
                &trace,
                &board,
                &r(i64::from(clearance)),
                PredicatePolicy::STRICT,
            ).status,
            ClearanceStatus::CertifiedClear
        );
    }

    /// When both spines coincide, the trace fits at zero spacing exactly when its width
    /// does not exceed the capsule diameter.
    #[test]
    fn obround_board_clearance_accepts_generated_spine_traces(
        length in 1_i16..=200,
        diameter in 0_i16..=40,
        width in 0_i16..=40,
    ) {
        let length = i64::from(length);
        let diameter = i64::from(diameter);
        let width = i64::from(width);
        let board = strict_new!(PcbObroundBoardOutline;
            strict_segment!(p(0, 0), p(length, 0)),
            r(diameter),
        ).unwrap();
        let trace = trace(1, 0, p(0, 0), p(length, 0), width);
        let report =
            check_trace_obround_board_clearance(&trace, &board, &r(0), PredicatePolicy::STRICT);

        if width <= diameter {
            prop_assert_eq!(report.status, ClearanceStatus::CertifiedClear);
        } else {
            prop_assert_eq!(report.status, ClearanceStatus::ClearanceViolation);
        }
    }

    /// At the spine midpoint compare twice the pad's distance to the spine with the
    /// diameter difference. Reject an oversized pad before squaring.
    #[test]
    fn obround_board_pad_clearance_matches_integer_spine_distance(
        y in 0_i16..=60,
        diameter in 0_i16..=80,
        pad_diameter in 0_i16..=20,
    ) {
        let y = i64::from(y);
        let diameter = i64::from(diameter);
        let pad_diameter = i64::from(pad_diameter);
        let board = strict_new!(PcbObroundBoardOutline;
            strict_segment!(p(0, 0), p(100, 0)),
            r(diameter),
        ).unwrap();
        let pad = strict_new!(PcbCircularPad; NetId(1), TraceLayer(0), p(50, y), r(pad_diameter)).unwrap();
        let report = check_circular_pad_obround_board_clearance(
            &pad,
            &board,
            &r(0),
            PredicatePolicy::STRICT,
        );

        let allowable = diameter - pad_diameter;
        if allowable >= 0 && 2 * y <= allowable {
            prop_assert_eq!(report.status, ClearanceStatus::CertifiedClear);
        } else {
            prop_assert_eq!(report.status, ClearanceStatus::ClearanceViolation);
        }
    }

    /// At least 20 units separate the drill center from each board edge. Radius plus
    /// required gap never exceeds 15.
    #[test]
    fn via_drill_board_clearance_accepts_generated_interior_drills(
        x in 20_i16..=80,
        y in 20_i16..=80,
        drill in 0_i16..=10,
        clearance in 0_i16..=10,
    ) {
        let board = strict_new!(PcbBoardOutline; p(0, 0), p(100, 100)).unwrap();
        let via = strict_drilled_via!(
            NetId(1),
            TraceLayer(0),
            TraceLayer(2),
            p(i64::from(x), i64::from(y)),
            r(20),
            r(i64::from(drill)),
        ).unwrap();

        prop_assert_eq!(
            check_via_drill_board_clearance(
                &via,
                &board,
                &r(i64::from(clearance)),
                PredicatePolicy::STRICT,
            ).status,
            ClearanceStatus::CertifiedClear
        );
    }

    /// Disk centers stay 30 units inside the square, accommodating up to ten units each
    /// of radius and spacing.
    #[test]
    fn circular_pad_board_clearance_accepts_generated_interior_pads(
        x in 30_i16..=70,
        y in 30_i16..=70,
        diameter in 0_i16..=20,
        clearance in 0_i16..=10,
    ) {
        let board = strict_new!(PcbBoardOutline; p(0, 0), p(100, 100)).unwrap();
        let pad = strict_new!(PcbCircularPad;
            NetId(1),
            TraceLayer(0),
            p(i64::from(x), i64::from(y)),
            r(i64::from(diameter)),
        ).unwrap();

        prop_assert_eq!(
            check_circular_pad_board_clearance(
                &pad,
                &board,
                &r(i64::from(clearance)),
                PredicatePolicy::STRICT,
            ).status,
            ClearanceStatus::CertifiedClear
        );
    }

    /// A radial center distance of at most 20√2 leaves room for the largest generated
    /// pad and gap inside the radius-50 board.
    #[test]
    fn circular_pad_circular_board_clearance_accepts_generated_interior_pads(
        x in -20_i16..=20,
        y in -20_i16..=20,
        diameter in 0_i16..=20,
        clearance in 0_i16..=10,
    ) {
        let board = strict_new!(PcbCircularBoardOutline; p(0, 0), r(50)).unwrap();
        let pad = strict_new!(PcbCircularPad;
            NetId(1),
            TraceLayer(0),
            p(i64::from(x), i64::from(y)),
            r(i64::from(diameter)),
        ).unwrap();

        prop_assert_eq!(
            check_circular_pad_circular_board_clearance(
                &pad,
                &board,
                &r(i64::from(clearance)),
                PredicatePolicy::STRICT,
            ).status,
            ClearanceStatus::CertifiedClear
        );
    }

    /// Every center is at least 30 units inside. Each half-extent and the requested gap
    /// consume at most ten each.
    #[test]
    fn rect_pad_board_clearance_accepts_generated_interior_pads(
        x in 30_i16..=70,
        y in 30_i16..=70,
        width in 0_i16..=20,
        height in 0_i16..=20,
        clearance in 0_i16..=10,
    ) {
        let board = strict_new!(PcbBoardOutline; p(0, 0), p(100, 100)).unwrap();
        let pad = strict_new!(PcbRectPad;
            NetId(1),
            TraceLayer(0),
            p(i64::from(x), i64::from(y)),
            r(i64::from(width)),
            r(i64::from(height)),
        ).unwrap();

        prop_assert_eq!(
            check_rect_pad_board_clearance(
                &pad,
                &board,
                &r(i64::from(clearance)),
                PredicatePolicy::STRICT,
            ).status,
            ClearanceStatus::CertifiedClear
        );
    }

    /// Restrict the corner radius to fit both dimensions. The entire bounding rectangle
    /// fits the board with the requested margin.
    #[test]
    fn rounded_rect_pad_board_clearance_accepts_generated_interior_pads(
        x in 30_i16..=70,
        y in 30_i16..=70,
        width in 0_i16..=20,
        height in 0_i16..=20,
        radius in 0_i16..=10,
        clearance in 0_i16..=10,
    ) {
        prop_assume!(i32::from(radius) * 2 <= i32::from(width));
        prop_assume!(i32::from(radius) * 2 <= i32::from(height));
        let board = strict_new!(PcbBoardOutline; p(0, 0), p(100, 100)).unwrap();
        let pad = strict_new!(PcbRoundedRectPad;
            NetId(1),
            TraceLayer(0),
            p(i64::from(x), i64::from(y)),
            r(i64::from(width)),
            r(i64::from(height)),
            r(i64::from(radius)),
        ).unwrap();

        prop_assert_eq!(
            check_rounded_rect_pad_board_clearance(
                &pad,
                &board,
                &r(i64::from(clearance)),
                PredicatePolicy::STRICT,
            ).status,
            ClearanceStatus::CertifiedClear
        );
    }

    /// A zero corner radius preserves the sharp rectangle's status. Use the signed
    /// vertical copper gap as an independent check.
    #[test]
    fn rounded_rect_zero_radius_matches_rect_for_generated_trace_gaps(
        pad_y in 5_i16..=40,
        width in 0_i16..=30,
        height in 0_i16..=30,
        clearance in 0_i16..=20,
    ) {
        let trace = trace(1, 0, p(0, 0), p(40, 0), 2);
        let rect = strict_new!(PcbRectPad;
            NetId(2),
            TraceLayer(0),
            p(20, i64::from(pad_y)),
            r(i64::from(width)),
            r(i64::from(height)),
        ).unwrap();
        let rounded = strict_new!(PcbRoundedRectPad;
            NetId(2),
            TraceLayer(0),
            p(20, i64::from(pad_y)),
            r(i64::from(width)),
            r(i64::from(height)),
            r(0),
        ).unwrap();

        let actual = check_trace_rounded_rect_pad_clearance(
            &trace,
            &rounded,
            &r(i64::from(clearance)),
            PredicatePolicy::STRICT,
        ).status;
        let reference = check_trace_rect_pad_clearance(
            &trace,
            &rect,
            &r(i64::from(clearance)),
            PredicatePolicy::STRICT,
        ).status;
        prop_assert_eq!(&actual, &reference);
        let spacing = pad_spacing::spacing(
            0,
            2 * i64::from(pad_y),
            2 + i64::from(height),
            i64::from(clearance),
        );
        prop_assert_eq!(actual, spacing);
    }

    /// A point spine gives a disk. Compare both implementations with the gap obtained by
    /// subtracting the two radii.
    #[test]
    fn degenerate_obround_matches_circular_pad_for_generated_axis_trace_gaps(
        pad_y in 5_i16..=40,
        diameter in 0_i16..=30,
        clearance in 0_i16..=20,
    ) {
        let trace = trace(1, 0, p(0, 0), p(40, 0), 2);
        let circular = strict_new!(PcbCircularPad;
            NetId(2),
            TraceLayer(0),
            p(20, i64::from(pad_y)),
            r(i64::from(diameter)),
        ).unwrap();
        let obround = strict_new!(PcbObroundPad;
            NetId(2),
            TraceLayer(0),
            strict_segment!(p(20, i64::from(pad_y)), p(20, i64::from(pad_y))),
            r(i64::from(diameter)),
        ).unwrap();

        let actual = check_trace_obround_pad_clearance(
            &trace,
            &obround,
            &r(i64::from(clearance)),
            PredicatePolicy::STRICT,
        ).status;
        let reference = check_trace_pad_clearance(
            &trace,
            &circular,
            &r(i64::from(clearance)),
            PredicatePolicy::STRICT,
        ).status;
        prop_assert_eq!(&actual, &reference);
        let spacing = pad_spacing::spacing(
            0,
            2 * i64::from(pad_y),
            2 + i64::from(diameter),
            i64::from(clearance),
        );
        prop_assert_eq!(actual, spacing);
    }

    /// Both spine ends stay at least 30 units inside the board, leaving room for both
    /// caps even with coincident ends.
    #[test]
    fn obround_pad_board_clearance_accepts_generated_interior_axis_spines(
        x0 in 30_i16..=70,
        x1 in 30_i16..=70,
        y in 30_i16..=70,
        diameter in 0_i16..=20,
        clearance in 0_i16..=10,
    ) {
        let board = strict_new!(PcbBoardOutline; p(0, 0), p(100, 100)).unwrap();
        let pad = strict_new!(PcbObroundPad;
            NetId(1),
            TraceLayer(0),
            strict_segment!(
                p(i64::from(x0), i64::from(y)),
                p(i64::from(x1), i64::from(y)),
            ),
            r(i64::from(diameter)),
        ).unwrap();

        prop_assert_eq!(
            check_obround_pad_board_clearance(
                &pad,
                &board,
                &r(i64::from(clearance)),
                PredicatePolicy::STRICT,
            ).status,
            ClearanceStatus::CertifiedClear
        );
    }

    /// Build a convex polygon from the four corners of an even-sided rectangle. Verify
    /// both trace checks against the vertical gap.
    #[test]
    fn convex_rect_pad_matches_rect_for_generated_trace_gaps(
        pad_y in 5_i16..=40,
        width in 0_i16..=30,
        height in 0_i16..=30,
        clearance in 0_i16..=20,
    ) {
        prop_assume!(width > 0);
        prop_assume!(height > 0);
        prop_assume!(width % 2 == 0);
        prop_assume!(height % 2 == 0);
        let trace = trace(1, 0, p(0, 0), p(40, 0), 2);
        let rect = strict_new!(PcbRectPad;
            NetId(2),
            TraceLayer(0),
            p(20, i64::from(pad_y)),
            r(i64::from(width)),
            r(i64::from(height)),
        ).unwrap();
        let half_width = i64::from(width) / 2;
        let half_height = i64::from(height) / 2;
        prop_assume!(half_width > 0);
        prop_assume!(half_height > 0);
        let convex = strict_new!(PcbConvexPad;
            NetId(2),
            TraceLayer(0),
            vec![
                p(20 - half_width, i64::from(pad_y) - half_height),
                p(20 + half_width, i64::from(pad_y) - half_height),
                p(20 + half_width, i64::from(pad_y) + half_height),
                p(20 - half_width, i64::from(pad_y) + half_height),
            ],
        ).unwrap();

        let actual = check_trace_convex_pad_clearance(
            &trace,
            &convex,
            &r(i64::from(clearance)),
            PredicatePolicy::STRICT,
        ).status;
        let reference = check_trace_rect_pad_clearance(
            &trace,
            &rect,
            &r(i64::from(clearance)),
            PredicatePolicy::STRICT,
        ).status;
        prop_assert_eq!(&actual, &reference);
        let spacing = pad_spacing::spacing(
            0,
            2 * i64::from(pad_y),
            2 + i64::from(height),
            i64::from(clearance),
        );
        prop_assert_eq!(actual, spacing);
    }

    /// The four orthogonal sides and the center-and-extents representation must give the
    /// same verdict as the signed vertical gap.
    #[test]
    fn orthogonal_rect_pad_matches_rect_for_generated_trace_gaps(
        pad_y in 5_i16..=40,
        width in 2_i16..=30,
        height in 2_i16..=30,
        clearance in 0_i16..=20,
    ) {
        prop_assume!(width % 2 == 0);
        prop_assume!(height % 2 == 0);
        let trace = trace(1, 0, p(0, 0), p(40, 0), 2);
        let rect = strict_new!(PcbRectPad;
            NetId(2),
            TraceLayer(0),
            p(20, i64::from(pad_y)),
            r(i64::from(width)),
            r(i64::from(height)),
        ).unwrap();
        let half_width = i64::from(width) / 2;
        let half_height = i64::from(height) / 2;
        let orthogonal = strict_new!(PcbOrthogonalPad;
            NetId(2),
            TraceLayer(0),
            vec![
                p(20 - half_width, i64::from(pad_y) - half_height),
                p(20 + half_width, i64::from(pad_y) - half_height),
                p(20 + half_width, i64::from(pad_y) + half_height),
                p(20 - half_width, i64::from(pad_y) + half_height),
            ],
        ).unwrap();

        let actual = check_trace_orthogonal_pad_clearance(
            &trace,
            &orthogonal,
            &r(i64::from(clearance)),
            PredicatePolicy::STRICT,
        ).status;
        let reference = check_trace_rect_pad_clearance(
            &trace,
            &rect,
            &r(i64::from(clearance)),
            PredicatePolicy::STRICT,
        ).status;
        prop_assert_eq!(&actual, &reference);
        let spacing = pad_spacing::spacing(
            0,
            2 * i64::from(pad_y),
            2 + i64::from(height),
            i64::from(clearance),
        );
        prop_assert_eq!(actual, spacing);
    }

    /// Diamond vertices extend at most 20 units from a center at least 30 inside the
    /// board. A ten-unit margin can fit exactly.
    #[test]
    fn convex_pad_board_clearance_accepts_generated_interior_diamonds(
        x in 30_i16..=70,
        y in 30_i16..=70,
        radius in 1_i16..=20,
        clearance in 0_i16..=10,
    ) {
        let board = strict_new!(PcbBoardOutline; p(0, 0), p(100, 100)).unwrap();
        let x = i64::from(x);
        let y = i64::from(y);
        let radius = i64::from(radius);
        let pad = strict_new!(PcbConvexPad;
            NetId(1),
            TraceLayer(0),
            vec![
                p(x, y + radius),
                p(x + radius, y),
                p(x, y - radius),
                p(x - radius, y),
            ],
        ).unwrap();

        prop_assert_eq!(
            check_convex_pad_board_clearance(
                &pad,
                &board,
                &r(i64::from(clearance)),
                PredicatePolicy::STRICT,
            ).status,
            ClearanceStatus::CertifiedClear
        );
    }

    /// Using the identity frame preserves rectangular clearance even for a zero extent.
    /// Check both representations against the integer gap.
    #[test]
    fn oriented_rect_axis_aligned_matches_rect_for_generated_trace_gaps(
        pad_y in 5_i16..=40,
        width in 0_i16..=30,
        height in 0_i16..=30,
        clearance in 0_i16..=20,
    ) {
        let trace = trace(1, 0, p(0, 0), p(40, 0), 2);
        let rect = strict_new!(PcbRectPad;
            NetId(2),
            TraceLayer(0),
            p(20, i64::from(pad_y)),
            r(i64::from(width)),
            r(i64::from(height)),
        ).unwrap();
        let oriented = PcbOrientedRectPad::new(
            NetId(2),
            TraceLayer(0),
            p(20, i64::from(pad_y)),
            r(i64::from(width)),
            r(i64::from(height)),
            Point2::new(r(1), r(0)),
            PredicatePolicy::STRICT,
        ).unwrap();

        let actual = check_trace_oriented_rect_pad_clearance(
            &trace,
            &oriented,
            &r(i64::from(clearance)),
            PredicatePolicy::STRICT,
        ).status;
        let reference = check_trace_rect_pad_clearance(
            &trace,
            &rect,
            &r(i64::from(clearance)),
            PredicatePolicy::STRICT,
        ).status;
        prop_assert_eq!(&actual, &reference);
        let spacing = pad_spacing::spacing(
            0,
            2 * i64::from(pad_y),
            2 + i64::from(height),
            i64::from(clearance),
        );
        prop_assert_eq!(actual, spacing);
    }

    /// Rotation by the (3/5, 4/5) frame bounds each projected half-extent by 14. The
    /// board fits the translated pad and margin.
    #[test]
    fn oriented_rect_board_clearance_accepts_generated_pythagorean_interior_pads(
        x in -20_i16..=20,
        y in -20_i16..=20,
        width in 0_i16..=20,
        height in 0_i16..=20,
        clearance in 0_i16..=20,
    ) {
        let board = strict_new!(PcbBoardOutline; p(-100, -100), p(100, 100)).unwrap();
        let pad = PcbOrientedRectPad::new(
            NetId(1),
            TraceLayer(0),
            p(i64::from(x), i64::from(y)),
            r(i64::from(width)),
            r(i64::from(height)),
            Point2::new(rq(3, 5), rq(4, 5)),
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(
            check_oriented_rect_pad_board_clearance(
                &pad,
                &board,
                &r(i64::from(clearance)),
                PredicatePolicy::STRICT,
            ).status,
            ClearanceStatus::CertifiedClear
        );
    }

    /// Scale a nonzero integer vector in both directions. The sign of the multiplier
    /// selects alignment or opposition.
    #[test]
    fn tangent_alignment_handles_generated_scaled_vectors(
        x in -50_i16..=50,
        y in -50_i16..=50,
        a in 1_i16..=20,
        b in 1_i16..=20,
    ) {
        prop_assume!(x != 0 || y != 0);
        let base = p(i64::from(x), i64::from(y));
        let same = Point2::new(base.x.clone() * r(i64::from(a)), base.y.clone() * r(i64::from(a)));
        let opposite = Point2::new(-base.x.clone() * r(i64::from(b)), -base.y.clone() * r(i64::from(b)));

        prop_assert_eq!(
            classify_tangent_alignment(&base, &same, PredicatePolicy::STRICT),
            TangentAlignment::SameDirection
        );
        prop_assert_eq!(
            classify_tangent_alignment(&base, &opposite, PredicatePolicy::STRICT),
            TangentAlignment::OppositeDirection
        );
    }

    /// At an arbitrary shared endpoint, positive rescaling of the nonzero tangent
    /// preserves both pieces of G1 evidence.
    #[test]
    fn tangent_join_accepts_generated_same_endpoint_scaled_vectors(
        x in -50_i16..=50,
        y in -50_i16..=50,
        tx in -50_i16..=50,
        ty in -50_i16..=50,
        scale in 1_i16..=20,
    ) {
        prop_assume!(tx != 0 || ty != 0);
        let endpoint = p(i64::from(x), i64::from(y));
        let tangent = p(i64::from(tx), i64::from(ty));
        let scaled = Point2::new(
            tangent.x.clone() * r(i64::from(scale)),
            tangent.y.clone() * r(i64::from(scale)),
        );
        let report = classify_tangent_join(
            &endpoint,
            &tangent,
            &endpoint,
            &scaled,
            PredicatePolicy::STRICT,
        );

        prop_assert_eq!(report.class, TangentJoinClass::G1Continuous);
        prop_assert_eq!(report.endpoints_equal, Some(true));
        prop_assert_eq!(report.alignment, Some(TangentAlignment::SameDirection));
    }

    /// Both endpoint tangents must equal the signed displacement, including zero when
    /// the endpoints coincide.
    #[test]
    fn line_segment_generated_tangent_matches_endpoint_displacement(
        x0 in -100_i16..=100,
        y0 in -100_i16..=100,
        x1 in -100_i16..=100,
        y1 in -100_i16..=100,
    ) {
        let start = p(i64::from(x0), i64::from(y0));
        let end = p(i64::from(x1), i64::from(y1));
        let segment = strict_segment!(start.clone(), end.clone());
        let expected = Point2::new(end.x - start.x, end.y - start.y);

        prop_assert_eq!(segment.direction_vector(), expected.clone());
        prop_assert_eq!(segment.start_tangent(), expected.clone());
        prop_assert_eq!(segment.end_tangent(), expected);
    }

    /// Positive half-lengths place the generated integer crossing inside both segments.
    /// Each source must split into exactly two spans.
    #[test]
    fn line_arrangement_generated_axis_crossings_split_both_segments(
        x in -50_i16..=50,
        y in -50_i16..=50,
        horizontal_half in 1_i16..=50,
        vertical_half in 1_i16..=50,
    ) {
        let x = i64::from(x);
        let y = i64::from(y);
        let horizontal_half = i64::from(horizontal_half);
        let vertical_half = i64::from(vertical_half);
        let horizontal = strict_segment!(
            p(x - horizontal_half, y),
            p(x + horizontal_half, y),
        );
        let vertical = strict_segment!(
            p(x, y - vertical_half),
            p(x, y + vertical_half),
        );

        let report = arrange_line_segments(&[horizontal, vertical], PredicatePolicy::STRICT).unwrap();

        prop_assert_eq!(report.events[0].class, SegmentIntersection::Proper);
        prop_assert_eq!(report.events[0].point.as_ref().unwrap(), &p(x, y));
        prop_assert_eq!(report.breakpoints[0].len(), 3);
        prop_assert_eq!(report.breakpoints[1].len(), 3);
        prop_assert_eq!(report.fragments.len(), 4);
    }

    /// The second interval starts strictly inside the first and extends right. The common
    /// interval has positive length even when the far endpoints coincide.
    #[test]
    fn line_arrangement_generated_collinear_overlap_splits_union_endpoints(
        a in -100_i16..=80,
        len_a in 4_i16..=80,
        offset in 1_i16..=20,
        len_b in 2_i16..=80,
    ) {
        prop_assume!(offset < len_a);
        let a = i64::from(a);
        let len_a = i64::from(len_a);
        let offset = i64::from(offset);
        let len_b = i64::from(len_b);
        let first = strict_segment!(p(a, 7), p(a + len_a, 7));
        let second = strict_segment!(p(a + offset, 7), p(a + offset + len_b, 7));

        let report = arrange_line_segments(&[first, second], PredicatePolicy::STRICT).unwrap();

        prop_assert_eq!(report.events[0].class, SegmentIntersection::CollinearOverlap);
        let overlap = report.events[0].overlap.as_ref().unwrap();
        let left = p(a + offset, 7);
        let right = p(a + len_a.min(offset + len_b), 7);
        prop_assert_eq!(overlap.start(), &left);
        prop_assert_eq!(overlap.end(), &right);
        for breaks in &report.breakpoints {
            prop_assert!(breaks.iter().any(|cut| cut.point == left));
            prop_assert!(breaks.iter().any(|cut| cut.point == right));
        }
    }

    /// A padded horizontal diameter gives two distinct cuts for every generated positive
    /// radius. One is already the full turn’s seam.
    #[test]
    fn line_arc_arrangement_generated_full_circle_axis_secants_split_line(
        cx in -50_i16..=50,
        cy in -50_i16..=50,
        radius in 1_i16..=40,
        pad in 1_i16..=40,
    ) {
        let cx = i64::from(cx);
        let cy = i64::from(cy);
        let radius = i64::from(radius);
        let pad = i64::from(pad);
        let line = strict_segment!(
            p(cx - radius - pad, cy),
            p(cx + radius + pad, cy),
        );
        let arc = strict_new!(ExplicitCircularArc;
            p(cx, cy),
            r(radius),
            p(cx + radius, cy),
            p(cx + radius, cy),
            ArcDirection::Ccw,
        )
        .unwrap();

        let report = arrange_line_segments_with_explicit_arcs(&[line], &[arc], PredicatePolicy::STRICT).unwrap();

        prop_assert_eq!(report.events[0].class, LineArcArrangementEventClass::Secant);
        prop_assert_eq!(report.events[0].points.len(), 2);
        prop_assert_eq!(report.line_breakpoints[0].len(), 4);
        prop_assert_eq!(report.arc_breakpoints[0].len(), 2);
        prop_assert_eq!(report.line_fragments.len(), 3);
        prop_assert_eq!(report.arc_fragments.len(), 2);
        prop_assert!(report.line_breakpoints[0].iter().any(|breakpoint| breakpoint.point == p(cx - radius, cy)));
        prop_assert!(report.line_breakpoints[0].iter().any(|breakpoint| breakpoint.point == p(cx + radius, cy)));
        prop_assert!(report.arc_breakpoints[0].iter().any(|breakpoint| breakpoint.point == p(cx - radius, cy)));
        prop_assert!(report.arc_breakpoints[0].iter().any(|breakpoint| breakpoint.point == p(cx + radius, cy)));
    }

    /// The shared split point must equal direct evaluation between the original
    /// endpoints.
    #[test]
    fn quadratic_bezier_arrangement_generated_split_preserves_endpoints(
        x0 in -50_i16..=50,
        y0 in -50_i16..=50,
        x1 in -50_i16..=50,
        y1 in -50_i16..=50,
        x2 in -50_i16..=50,
        y2 in -50_i16..=50,
        numerator in 1_i64..=9,
    ) {
        let parameter = BezierParameter::new(numerator, 10).unwrap();
        let curve = QuadraticBezier::new(
            p(i64::from(x0), i64::from(y0)),
            p(i64::from(x1), i64::from(y1)),
            p(i64::from(x2), i64::from(y2)),
        );
        let report = arrange_quadratic_beziers(std::slice::from_ref(&curve), &[vec![parameter]], PredicatePolicy::STRICT).unwrap();

        prop_assert_eq!(report.fragments.len(), 2);
        prop_assert_eq!(report.fragments[0].curve.start(), curve.start());
        prop_assert_eq!(report.fragments[0].curve.end(), &curve.eval(parameter));
        prop_assert_eq!(report.fragments[1].curve.start(), &curve.eval(parameter));
        prop_assert_eq!(report.fragments[1].curve.end(), curve.end());
    }

    /// Scaling the arch preserves both chord endpoints and their source parameters.
    #[test]
    fn line_quadratic_bezier_generated_endpoint_events_survive_scale(
        x0 in -20_i16..=20,
        width in 1_i16..=40,
        lift in 1_i16..=40,
    ) {
        let start_x = i64::from(x0);
        let width = i64::from(width);
        let lift = i64::from(lift);
        let curve = QuadraticBezier::new(
            p(start_x, 0),
            p(start_x + width, lift),
            p(start_x + 2 * width, 0),
        );
        let line = strict_segment!(p(start_x, 0), p(start_x + 2 * width, 0));

        let report =
            intersect_axis_aligned_line_quadratic_bezier(&line, &curve, PredicatePolicy::STRICT);

        prop_assert_eq!(report.class, LineQuadraticBezierIntersectionClass::TwoPoints);
        prop_assert_eq!(report.intersections.len(), 2);
        prop_assert_eq!(report.intersections[0].parameter.clone(), r(0));
        prop_assert_eq!(report.intersections[0].point.clone(), curve.start().clone());
        prop_assert_eq!(report.intersections[1].parameter.clone(), r(1));
        prop_assert_eq!(report.intersections[1].point.clone(), curve.end().clone());
    }

    /// Across translated and scaled arches the half-height tangent splits each source
    /// once.
    #[test]
    fn line_quadratic_bezier_arrangement_generated_tangencies_split_once(
        x0 in -20_i16..=20,
        width in 1_i16..=40,
        lift in 1_i16..=40,
    ) {
        let start_x = i64::from(x0);
        let width = i64::from(width);
        let lift = i64::from(lift);
        let curve = QuadraticBezier::new(
            p(start_x, 0),
            p(start_x + width, lift),
            p(start_x + 2 * width, 0),
        );
        let line = strict_segment!(
            pq(start_x * 2, 2, lift, 2),
            pq((start_x + 2 * width) * 2, 2, lift, 2),
        );

        let report = arrange_line_segments_with_quadratic_beziers(
            &[line],
            &[curve],
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(report.events[0].class, LineQuadraticBezierIntersectionClass::Tangent);
        prop_assert_eq!(report.line_breakpoints[0].len(), 3);
        prop_assert_eq!(report.bezier_breakpoints[0].len(), 3);
        prop_assert_eq!(report.bezier_breakpoints[0][1].parameter.clone(), rq(1, 2));
        prop_assert_eq!(report.bezier_fragments.len(), 2);
        prop_assert_eq!(report.bezier_fragments[0].curve.end(), report.bezier_fragments[1].curve.start());
    }

    /// Clip an elevated line to an interior interval of half its width. Integer division
    /// shifts the left cut for odd half-widths. Both cuts must survive.
    #[test]
    fn line_quadratic_bezier_arrangement_generated_degree_elevated_overlaps_split(
        x0 in -20_i16..=20,
        width in 4_i16..=40,
    ) {
        let start_x = i64::from(x0);
        let width = i64::from(width);
        let curve = QuadraticBezier::new(
            p(start_x, 0),
            p(start_x + width, 0),
            p(start_x + 2 * width, 0),
        );
        let line = strict_segment!(
            p(start_x + width / 2, 0),
            p(start_x + width + width / 2, 0),
        );

        let report = arrange_line_segments_with_quadratic_beziers(
            &[line],
            &[curve],
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(report.events[0].class, LineQuadraticBezierIntersectionClass::Overlap);
        prop_assert_eq!(report.events[0].intersection.intersections.len(), 2);
        prop_assert_eq!(report.line_fragments.len(), 1);
        prop_assert_eq!(report.bezier_fragments.len(), 3);
        prop_assert_eq!(report.bezier_breakpoints[0].len(), 4);
    }

    /// Translation and positive scaling of 2t + t² preserve the inverse parameters 1/4
    /// and 3/4 and leave the shorter line whole.
    #[test]
    fn line_quadratic_bezier_arrangement_generated_monotone_nonlinear_overlaps_split(
        x0 in -20_i16..=20,
        width in 1_i16..=40,
    ) {
        let start_x = i64::from(x0);
        let width = i64::from(width);
        let curve = QuadraticBezier::new(
            p(start_x, 0),
            p(start_x + width, 0),
            p(start_x + 3 * width, 0),
        );
        let line = strict_segment!(
            Point2::new(rq(16 * start_x + 9 * width, 16), r(0)),
            Point2::new(rq(16 * start_x + 33 * width, 16), r(0)),
        );

        let report = arrange_line_segments_with_quadratic_beziers(
            &[line],
            &[curve],
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(report.events[0].class, LineQuadraticBezierIntersectionClass::Overlap);
        prop_assert_eq!(report.events[0].intersection.intersections.len(), 2);
        prop_assert_eq!(report.bezier_breakpoints[0].len(), 4);
        prop_assert_eq!(report.bezier_breakpoints[0][1].parameter.clone(), rq(1, 4));
        prop_assert_eq!(report.bezier_breakpoints[0][2].parameter.clone(), rq(3, 4));
        prop_assert_eq!(report.line_fragments.len(), 1);
        prop_assert_eq!(report.bezier_fragments.len(), 3);
    }

    /// The cubic has height 3h·t(1−t). A horizontal secant at 9h/16 gives quarter and
    /// three-quarter cuts on every generated arch.
    #[test]
    fn line_cubic_bezier_arrangement_generated_quadratic_secants_split(
        x0 in -20_i16..=20,
        width in 2_i16..=40,
        lift in 1_i16..=40,
    ) {
        let start_x = i64::from(x0);
        let width = i64::from(width);
        let lift = i64::from(lift);
        let curve = CubicBezier::new(
            p(start_x, 0),
            Point2::new(rq(3 * start_x + width, 3), r(lift)),
            Point2::new(rq(3 * start_x + 2 * width, 3), r(lift)),
            p(start_x + width, 0),
        );
        let secant_y = rq(9 * lift, 16);
        let line = strict_segment!(
            Point2::new(r(start_x), secant_y.clone()),
            Point2::new(r(start_x + width), secant_y),
        );

        let report = arrange_line_segments_with_cubic_beziers(
            &[line],
            &[curve],
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(report.events[0].class, LineCubicBezierIntersectionClass::TwoPoints);
        prop_assert_eq!(report.events[0].intersection.intersections.len(), 2);
        prop_assert_eq!(report.cubic_breakpoints[0].len(), 4);
        prop_assert_eq!(report.cubic_breakpoints[0][1].parameter.clone(), rq(1, 4));
        prop_assert_eq!(report.cubic_breakpoints[0][2].parameter.clone(), rq(3, 4));
        prop_assert_eq!(report.line_fragments.len(), 3);
        prop_assert_eq!(report.cubic_fragments.len(), 3);
    }

    /// Intersect (t, t³) with a horizontal line through a chosen interior tenth. Require
    /// one isolated support root and both coordinate images in bounds even with an
    /// unknown direct class.
    #[test]
    fn line_cubic_bezier_generated_true_cubic_support_roots_are_retained(
        numerator in 1_i64..=9,
    ) {
        let parameter = rq(numerator, 10);
        let support = parameter.clone() * parameter.clone() * parameter;
        let curve = CubicBezier::new(
            p(0, 0),
            pq(1, 3, 0, 1),
            pq(2, 3, 0, 1),
            p(1, 1),
        );
        let line = strict_segment!(
            Point2::new(r(0), support.clone()),
            Point2::new(r(1), support),
        );

        let report = intersect_axis_aligned_line_cubic_bezier(
            &line,
            &curve,
            PredicatePolicy::STRICT,
        );

        prop_assert_eq!(report.class, LineCubicBezierIntersectionClass::Unknown);
        prop_assert_eq!(report.intersections.len(), 0);
        prop_assert_eq!(report.algebraic_support_roots.len(), 1);
        prop_assert_eq!(
            report.algebraic_support_roots[0].parameter_domain,
            LineCubicAlgebraicRootDomain::InsideUnitInterval
        );
        prop_assert_eq!(
            report.algebraic_support_roots[0]
                .parameter
                .interval
                .distinct_root_count,
            1
        );
        prop_assert_eq!(
            &report.algebraic_support_roots[0].point_image.x.status,
            &AlgebraicRootPolynomialImageStatus::Transformed
        );
        prop_assert_eq!(
            &report.algebraic_support_roots[0].point_image.y.status,
            &AlgebraicRootPolynomialImageStatus::Transformed
        );
        prop_assert_eq!(
            report.algebraic_support_roots[0]
                .point_image
                .segment_domain,
            LineCubicAlgebraicPointDomain::InsideSegmentBounds
        );
    }

    /// Recover the chosen tenth on both sources from the cubic support root. Check both
    /// sequences before using the exact promotion to split the line and cubic.
    #[test]
    fn line_cubic_bezier_arrangement_generated_true_cubic_roots_retain_algebraic_breakpoints(
        numerator in 1_i64..=9,
    ) {
        let parameter = rq(numerator, 10);
        let support = parameter.clone() * parameter.clone() * parameter.clone();
        let curve = CubicBezier::new(
            p(0, 0),
            pq(1, 3, 0, 1),
            pq(2, 3, 0, 1),
            p(1, 1),
        );
        let line = strict_segment!(
            Point2::new(r(0), support.clone()),
            Point2::new(r(1), support),
        );

        let report = arrange_line_segments_with_cubic_beziers(
            &[line],
            &[curve],
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(report.events[0].class, LineCubicBezierIntersectionClass::Unknown);
        prop_assert_eq!(report.algebraic_breakpoints.len(), 1);
        prop_assert_eq!(
            report.algebraic_breakpoints[0].domain,
            LineCubicBezierAlgebraicBreakpointDomain::InsideLineAndCurve
        );
        prop_assert_eq!(
            &report.algebraic_breakpoints[0].line_parameter.status,
            &AlgebraicRootPolynomialImageStatus::Transformed
        );
        prop_assert_eq!(report.algebraic_breakpoint_sequences.len(), 2);
        prop_assert!(
            report
                .algebraic_breakpoint_sequences
                .iter()
                .all(|sequence| sequence.class
                    == LineCubicBezierAlgebraicBreakpointSequenceClass::Ordered
                    && sequence.breakpoints == vec![0]
                    && sequence.blockers.is_empty())
        );
        prop_assert_eq!(report.exact_algebraic_breakpoint_promotions.len(), 1);
        prop_assert_eq!(
            &report.exact_algebraic_breakpoint_promotions[0].cubic_parameter,
            &parameter
        );
        prop_assert_eq!(
            &report.exact_algebraic_breakpoint_promotions[0].line_parameter,
            &parameter
        );
        prop_assert_eq!(report.line_breakpoints[0].len(), 3);
        prop_assert_eq!(report.cubic_breakpoints[0].len(), 3);
        prop_assert_eq!(report.line_fragments.len(), 2);
        prop_assert_eq!(report.cubic_fragments.len(), 2);
    }

    /// A slope-one line through a chosen point of (t, t³) may meet it again. Require an
    /// in-domain root with both coordinate images and a retained arrangement breakpoint.
    #[test]
    fn line_cubic_bezier_generated_general_true_cubic_support_roots_are_retained(
        numerator in 1_i64..=9,
    ) {
        let parameter = rq(numerator, 10);
        let support_offset = parameter.clone() * parameter.clone() * parameter.clone()
            - parameter.clone();
        let curve = CubicBezier::new(
            p(0, 0),
            pq(1, 3, 0, 1),
            pq(2, 3, 0, 1),
            p(1, 1),
        );
        let line = strict_segment!(
            Point2::new(r(0), support_offset.clone()),
            Point2::new(r(1), r(1) + support_offset),
        );

        let report = intersect_line_cubic_bezier(
            &line,
            &curve,
            PredicatePolicy::STRICT,
        );

        prop_assert_eq!(report.class, LineCubicBezierIntersectionClass::Unknown);
        prop_assert!(report.intersections.is_empty());
        prop_assert!(!report.algebraic_support_roots.is_empty());
        let has_retained_inside_root = report.algebraic_support_roots.iter().any(|root| {
            root.parameter_domain == LineCubicAlgebraicRootDomain::InsideUnitInterval
                && root.point_image.segment_domain
                    == LineCubicAlgebraicPointDomain::InsideSegmentBounds
                && root.point_image.x.status == AlgebraicRootPolynomialImageStatus::Transformed
                && root.point_image.y.status == AlgebraicRootPolynomialImageStatus::Transformed
        });
        prop_assert!(has_retained_inside_root);

        let arrangement = arrange_line_segments_with_cubic_beziers(
            &[line],
            &[curve],
            PredicatePolicy::STRICT,
        ).unwrap();
        let has_retained_breakpoint = arrangement.algebraic_breakpoints.iter().any(|breakpoint| {
            breakpoint.domain == LineCubicBezierAlgebraicBreakpointDomain::InsideLineAndCurve
                && breakpoint.line_parameter.status
                    == AlgebraicRootPolynomialImageStatus::Transformed
        });
        prop_assert!(has_retained_breakpoint);
    }

    /// Put a shorter integer segment inside an elevated cubic line. Truncate both
    /// quarter offsets downward and require both overlap boundaries to split the cubic.
    #[test]
    fn line_cubic_bezier_arrangement_generated_degree_elevated_overlaps_split(
        x0 in -20_i16..=20,
        width in 4_i16..=40,
    ) {
        let start_x = i64::from(x0);
        let width = i64::from(width);
        let curve = CubicBezier::new(
            p(start_x, 0),
            Point2::new(rq(3 * start_x + width, 3), r(0)),
            Point2::new(rq(3 * start_x + 2 * width, 3), r(0)),
            p(start_x + width, 0),
        );
        let line = strict_segment!(
            p(start_x + width / 4, 0),
            p(start_x + (3 * width) / 4, 0),
        );

        let report = arrange_line_segments_with_cubic_beziers(
            &[line],
            &[curve],
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(report.events[0].class, LineCubicBezierIntersectionClass::Overlap);
        prop_assert_eq!(report.events[0].intersection.intersections.len(), 2);
        prop_assert_eq!(report.line_fragments.len(), 1);
        prop_assert_eq!(report.cubic_fragments.len(), 3);
        prop_assert_eq!(report.cubic_breakpoints[0].len(), 4);
    }

    /// Enclose a monotone nonlinear cubic in a longer line. Its endpoints cut only the
    /// line. Extrapolated inverse roots must never enter the split sequences.
    #[test]
    fn line_cubic_bezier_generated_nonlinear_same_support_endpoint_overlap_splits(
        x0 in -20_i16..=20,
        width in 1_i16..=20,
    ) {
        let start_x = i64::from(x0);
        let width = i64::from(width);
        let curve = CubicBezier::new(
            p(start_x, 0),
            p(start_x + width, 0),
            p(start_x + 7 * width, 0),
            p(start_x + 8 * width, 0),
        );
        let line = strict_segment!(p(start_x - width, 0), p(start_x + 9 * width, 0));

        let report = arrange_line_segments_with_cubic_beziers(
            &[line],
            &[curve],
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(report.events[0].class, LineCubicBezierIntersectionClass::Overlap);
        prop_assert_eq!(
            report.events[0].intersection.support_overlap.as_ref().unwrap().monotonicity,
            LineCubicBezierSupportOverlapMonotonicity::Monotone
        );
        prop_assert_eq!(report.support_overlaps.len(), 1);
        prop_assert!(
            report
                .algebraic_overlap_breakpoints
                .iter()
                .all(|breakpoint| breakpoint.domain
                    == LineCubicBezierAlgebraicOverlapBreakpointDomain::OutsideCubic)
        );
        prop_assert!(report.algebraic_overlap_breakpoint_orders.is_empty());
        prop_assert!(report.algebraic_overlap_breakpoint_sequences.is_empty());
        prop_assert!(report.algebraic_overlap_source_spans.is_empty());
        prop_assert!(report.algebraic_overlap_endpoint_envelopes.is_empty());
        prop_assert!(report.exact_algebraic_overlap_breakpoint_promotions.is_empty());
        prop_assert_eq!(report.events[0].intersection.intersections[0].parameter.clone(), r(0));
        prop_assert_eq!(report.events[0].intersection.intersections[1].parameter.clone(), r(1));
        prop_assert_eq!(report.line_fragments.len(), 3);
        prop_assert_eq!(report.cubic_fragments.len(), 1);
        prop_assert_eq!(report.cubic_breakpoints[0].len(), 2);
    }

    /// For positive weight w the arch touches y=w·lift/(w+1) at the unique midpoint
    /// visit.
    #[test]
    fn line_rational_quadratic_bezier_arrangement_generated_tangencies_split_once(
        x0 in -20_i16..=20,
        width in 1_i16..=40,
        lift in 1_i16..=40,
        weight in 1_i16..=8,
    ) {
        let start_x = i64::from(x0);
        let width = i64::from(width);
        let lift = i64::from(lift);
        let conic = strict_new!(RationalQuadraticBezier;
            p(start_x, 0),
            p(start_x + width, lift),
            p(start_x + 2 * width, 0),
            r(i64::from(weight)),
        ).unwrap();
        let tangent_y = rq(i64::from(weight) * lift, i64::from(weight) + 1);
        let line = strict_segment!(
            Point2::new(r(start_x), tangent_y.clone()),
            Point2::new(r(start_x + 2 * width), tangent_y),
        );

        let report = arrange_line_segments_with_rational_quadratic_beziers(
            &[line],
            &[conic],
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(report.events[0].class, LineRationalQuadraticBezierIntersectionClass::Tangent);
        prop_assert_eq!(report.conic_breakpoints[0].len(), 3);
        prop_assert_eq!(report.conic_breakpoints[0][1].parameter.clone(), rq(1, 2));
        prop_assert_eq!(report.conic_fragments.len(), 2);
        prop_assert_eq!(
            &report.conic_fragments[0].end.point,
            &report.conic_fragments[1].start.point
        );
    }

    /// Recover the two quarter cuts of a horizontal weighted conic from their images.
    /// The intervening segment stays whole.
    #[test]
    fn line_rational_quadratic_bezier_arrangement_generated_monotone_overlaps_split(
        x0 in -20_i16..=20,
        width in 1_i16..=40,
        weight in 1_i16..=8,
    ) {
        let start_x = i64::from(x0);
        let width = i64::from(width);
        let weight = i64::from(weight);
        let conic = strict_new!(RationalQuadraticBezier;
            p(start_x, 0),
            p(start_x + width, 0),
            p(start_x + 2 * width, 0),
            r(weight),
        ).unwrap();
        let left = conic.eval(BezierParameter::new(1, 4).unwrap()).unwrap();
        let right = conic.eval(BezierParameter::new(3, 4).unwrap()).unwrap();
        let line = strict_segment!(left, right);

        let report = arrange_line_segments_with_rational_quadratic_beziers(
            &[line],
            &[conic],
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(report.events[0].class, LineRationalQuadraticBezierIntersectionClass::Overlap);
        prop_assert_eq!(report.events[0].intersection.intersections.len(), 2);
        prop_assert_eq!(report.conic_breakpoints[0].len(), 4);
        prop_assert_eq!(report.conic_breakpoints[0][1].parameter.clone(), rq(1, 4));
        prop_assert_eq!(report.conic_breakpoints[0][2].parameter.clone(), rq(3, 4));
        prop_assert_eq!(report.line_fragments.len(), 1);
        prop_assert_eq!(report.conic_fragments.len(), 3);
    }

    /// The axis-only predicate declines a diagonal segment. The general arrangement
    /// recovers the original quarter and three-quarter parameters on the weighted conic.
    #[test]
    fn line_rational_quadratic_bezier_arrangement_generated_general_monotone_overlaps_split(
        x0 in -20_i16..=20,
        width in 1_i16..=40,
        weight in 1_i16..=8,
    ) {
        let start = i64::from(x0);
        let width = i64::from(width);
        let weight = i64::from(weight);
        let conic = strict_new!(RationalQuadraticBezier;
            p(start, start),
            p(start + width, start + width),
            p(start + 2 * width, start + 2 * width),
            r(weight),
        ).unwrap();
        let left = conic.eval(BezierParameter::new(1, 4).unwrap()).unwrap();
        let right = conic.eval(BezierParameter::new(3, 4).unwrap()).unwrap();
        let line = strict_segment!(left, right);

        let legacy_report = intersect_axis_aligned_line_rational_quadratic_bezier(
            &line,
            &conic,
            PredicatePolicy::STRICT,
        );
        prop_assert_eq!(legacy_report.class, LineRationalQuadraticBezierIntersectionClass::Unknown);

        let report = arrange_line_segments_with_rational_quadratic_beziers(
            &[line],
            &[conic],
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(report.events[0].class, LineRationalQuadraticBezierIntersectionClass::Overlap);
        prop_assert_eq!(report.events[0].intersection.intersections.len(), 2);
        prop_assert_eq!(report.conic_breakpoints[0].len(), 4);
        prop_assert_eq!(report.conic_breakpoints[0][1].parameter.clone(), rq(1, 4));
        prop_assert_eq!(report.conic_breakpoints[0][2].parameter.clone(), rq(3, 4));
        prop_assert_eq!(report.line_fragments.len(), 1);
        prop_assert_eq!(report.conic_fragments.len(), 3);
    }

    /// A returning conic visits the near boundary twice and the far boundary at its
    /// apex. Require three ordered curve visits, a blocked line tie and just the
    /// midpoint promotion.
    #[test]
    fn line_rational_quadratic_bezier_arrangement_generated_nonmonotone_overlaps_retain_evidence(
        x0 in -20_i16..=20,
        width in 2_i16..=40,
    ) {
        let start_x = i64::from(x0);
        let width = i64::from(width);
        let conic = strict_new!(RationalQuadraticBezier;
            p(start_x, 0),
            p(start_x + width, 0),
            p(start_x, 0),
            r(1),
        ).unwrap();
        let line = strict_segment!(
            Point2::new(rq(4 * start_x + width, 4), r(0)),
            Point2::new(rq(4 * start_x + 2 * width, 4), r(0)),
        );

        let report = arrange_line_segments_with_rational_quadratic_beziers(
            &[line],
            &[conic],
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(report.events[0].class, LineRationalQuadraticBezierIntersectionClass::Unknown);
        prop_assert_eq!(report.support_overlaps.len(), 1);
        prop_assert_eq!(
            report.support_overlaps[0].overlap.monotonicity,
            LineRationalQuadraticBezierSupportOverlapMonotonicity::NonMonotone
        );
        prop_assert_eq!(report.support_overlaps[0].overlap.inverse_boundary_roots.len(), 2);
        prop_assert!(
            report.support_overlaps[0]
                .overlap
                .inverse_boundary_roots
                .iter()
                .all(|boundary| !boundary.roots.is_empty())
        );
        prop_assert!(
            report.support_overlaps[0]
                .overlap
                .inverse_boundary_roots
                .iter()
                .flat_map(|boundary| boundary.roots.iter())
                .all(|root| root.parameter_domain
                    == LineRationalQuadraticBezierInverseRootDomain::InsideUnitInterval)
        );
        prop_assert_eq!(report.algebraic_breakpoints.len(), 3);
        prop_assert!(
            report
                .algebraic_breakpoints
                .iter()
                .all(|breakpoint| breakpoint.domain
                    == LineRationalQuadraticBezierAlgebraicBreakpointDomain::InsideLineAndCurve)
        );
        prop_assert_eq!(report.algebraic_breakpoint_orders.len(), 3);
        prop_assert!(
            report
                .algebraic_breakpoint_orders
                .iter()
                .all(|order| order.order
                    != LineRationalQuadraticBezierAlgebraicBreakpointOrderClass::Unknown)
        );
        prop_assert_eq!(report.algebraic_breakpoint_sequences.len(), 2);
        prop_assert!(
            report
                .algebraic_breakpoint_sequences
                .iter()
                .any(|sequence| sequence.source
                    == LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource::Curve(0)
                    && sequence.class
                        == LineRationalQuadraticBezierAlgebraicBreakpointSequenceClass::Ordered
                    && sequence.blockers.is_empty())
        );
        prop_assert!(
            report
                .algebraic_breakpoint_sequences
                .iter()
                .any(|sequence| sequence.source
                    == LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource::Line(0)
                    && sequence.class
                        == LineRationalQuadraticBezierAlgebraicBreakpointSequenceClass::Ambiguous
                    && !sequence.blockers.is_empty())
        );
        prop_assert_eq!(report.algebraic_source_spans.len(), 4);
        prop_assert_eq!(report.line_breakpoints[0].len(), 2);
        // The line ends exactly at the conic's apex, t = 1/2: that double root
        // has an exact rational witness and is promoted to a conic breakpoint.
        prop_assert_eq!(report.exact_algebraic_breakpoint_promotions.len(), 1);
        prop_assert_eq!(report.exact_algebraic_breakpoint_promotions[0].parameter.clone(), rq(1, 2));
        prop_assert_eq!(report.conic_breakpoints[0].len(), 3);
        prop_assert_eq!(report.conic_breakpoints[0][1].parameter.clone(), rq(1, 2));
    }

    /// Cut a cubic with arbitrary small integer controls at an interior tenth. Both
    /// sides must meet at the evaluated point and preserve the two outer endpoints.
    #[test]
    fn cubic_bezier_arrangement_generated_split_preserves_endpoints(
        x0 in -20_i16..=20,
        y0 in -20_i16..=20,
        x1 in -20_i16..=20,
        y1 in -20_i16..=20,
        x2 in -20_i16..=20,
        y2 in -20_i16..=20,
        x3 in -20_i16..=20,
        y3 in -20_i16..=20,
        numerator in 1_i64..=9,
    ) {
        let parameter = BezierParameter::new(numerator, 10).unwrap();
        let curve = CubicBezier::new(
            p(i64::from(x0), i64::from(y0)),
            p(i64::from(x1), i64::from(y1)),
            p(i64::from(x2), i64::from(y2)),
            p(i64::from(x3), i64::from(y3)),
        );
        let report = arrange_cubic_beziers(std::slice::from_ref(&curve), &[vec![parameter]], PredicatePolicy::STRICT).unwrap();

        prop_assert_eq!(report.fragments.len(), 2);
        prop_assert_eq!(report.fragments[0].curve.start(), curve.start());
        prop_assert_eq!(report.fragments[0].curve.end(), &curve.eval(parameter));
        prop_assert_eq!(report.fragments[1].curve.start(), &curve.eval(parameter));
        prop_assert_eq!(report.fragments[1].curve.end(), curve.end());
    }

    /// Converting an integer segment to a tangent span preserves endpoint order and the
    /// same unnormalized displacement at each end.
    #[test]
    fn tangent_span_from_generated_line_retains_exact_displacement(
        x0 in -100_i16..=100,
        y0 in -100_i16..=100,
        x1 in -100_i16..=100,
        y1 in -100_i16..=100,
    ) {
        let start = p(i64::from(x0), i64::from(y0));
        let end = p(i64::from(x1), i64::from(y1));
        let segment = strict_segment!(start.clone(), end.clone());
        let span = TangentSpan::from_line_segment(&segment);
        let expected = Point2::new(end.x.clone() - start.x.clone(), end.y.clone() - start.y.clone());

        prop_assert_eq!(span.start, start);
        prop_assert_eq!(span.start_tangent, expected.clone());
        prop_assert_eq!(span.end, end);
        prop_assert_eq!(span.end_tangent, expected);
    }

    /// A positive multiple of a nonzero integer vector gives an exactly vanishing cross
    /// residual in the solver model.
    #[test]
    fn tangent_alignment_problem_certifies_generated_parallel_vectors(
        x in -20_i16..=20,
        y in -20_i16..=20,
        scale in 1_i16..=20,
    ) {
        prop_assume!(x != 0 || y != 0);
        let candidate = p(i64::from(x), i64::from(y));
        let target = Point2::new(
            candidate.x.clone() * r(i64::from(scale)),
            candidate.y.clone() * r(i64::from(scale)),
        );
        let model = tangent_alignment_problem(candidate, target);

        prop_assert!(certify_tangent_alignment_candidate(&model).all_satisfied());
    }

    /// Every negative multiple has a strictly negative dot product. Replay must certify
    /// a violation despite parallelism.
    #[test]
    fn oriented_tangent_alignment_problem_rejects_generated_opposites(
        x in -20_i16..=20,
        y in -20_i16..=20,
        scale in 1_i16..=20,
    ) {
        prop_assume!(x != 0 || y != 0);
        let candidate = p(i64::from(x), i64::from(y));
        let target = Point2::new(
            -candidate.x.clone() * r(i64::from(scale)),
            -candidate.y.clone() * r(i64::from(scale)),
        );
        let model = oriented_tangent_alignment_problem(candidate, target);

        prop_assert!(certify_tangent_alignment_candidate(&model).has_certified_violation());
    }

    /// Generate coincident endpoints and a nonzero tangent with positive scale. All
    /// endpoint and orientation constraints must certify together.
    #[test]
    fn g1_join_problem_certifies_generated_same_endpoint_scaled_tangent(
        x in -20_i16..=20,
        y in -20_i16..=20,
        tx in -20_i16..=20,
        ty in -20_i16..=20,
        scale in 1_i16..=20,
    ) {
        prop_assume!(tx != 0 || ty != 0);
        let endpoint = p(i64::from(x), i64::from(y));
        let tangent = p(i64::from(tx), i64::from(ty));
        let target_tangent = Point2::new(
            tangent.x.clone() * r(i64::from(scale)),
            tangent.y.clone() * r(i64::from(scale)),
        );
        let model = g1_join_problem(endpoint.clone(), tangent, endpoint, target_tangent);

        prop_assert!(certify_g1_join_candidate(&model).all_satisfied());
    }

    /// A pair of supplied spans sharing position and direction has no failing join,
    /// regardless of the positive speed ratio.
    #[test]
    fn tangent_chain_accepts_generated_two_span_g1_join(
        x in -20_i16..=20,
        y in -20_i16..=20,
        tx in -20_i16..=20,
        ty in -20_i16..=20,
        scale in 1_i16..=20,
    ) {
        prop_assume!(tx != 0 || ty != 0);
        let endpoint = p(i64::from(x), i64::from(y));
        let tangent = p(i64::from(tx), i64::from(ty));
        let scaled = Point2::new(
            tangent.x.clone() * r(i64::from(scale)),
            tangent.y.clone() * r(i64::from(scale)),
        );
        let spans = vec![
            TangentSpan {
                start: p(0, 0),
                start_tangent: tangent.clone(),
                end: endpoint.clone(),
                end_tangent: tangent.clone(),
            },
            TangentSpan {
                start: endpoint,
                start_tangent: scaled.clone(),
                end: p(1, 1),
                end_tangent: scaled,
            },
        ];
        let report = classify_tangent_chain(&spans, PredicatePolicy::STRICT);

        prop_assert!(report.all_g1_continuous());
        prop_assert_eq!(report.first_non_g1_join(), None);
    }

    /// Replay a single shared endpoint and proportional tangents through the chain
    /// solver. Require success with no uncertified join.
    #[test]
    fn g1_chain_certifies_generated_two_span_g1_join(
        x in -20_i16..=20,
        y in -20_i16..=20,
        tx in -20_i16..=20,
        ty in -20_i16..=20,
        scale in 1_i16..=20,
    ) {
        prop_assume!(tx != 0 || ty != 0);
        let endpoint = p(i64::from(x), i64::from(y));
        let tangent = p(i64::from(tx), i64::from(ty));
        let scaled = Point2::new(
            tangent.x.clone() * r(i64::from(scale)),
            tangent.y.clone() * r(i64::from(scale)),
        );
        let spans = vec![
            TangentSpan {
                start: p(0, 0),
                start_tangent: tangent.clone(),
                end: endpoint.clone(),
                end_tangent: tangent,
            },
            TangentSpan {
                start: endpoint,
                start_tangent: scaled.clone(),
                end: p(1, 1),
                end_tangent: scaled,
            },
        ];
        let report = certify_g1_chain(&spans);

        prop_assert!(report.all_certified());
        prop_assert_eq!(report.first_uncertified_join(), None);
    }
}
