//! Public path, motion, fabrication and interchange tests. The test
//! modules share the exact fixtures below. Keep the generated cases
//! together so they replay the saved path_primitives regression seeds.
//! Each property requests 128 accepted cases and replays persisted
//! failures. Generated domains can include rare coincidences, so keep
//! deterministic boundary cases in the corresponding test modules.
//! Constructors default to strict predicates unless a test selects a policy.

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

#[path = "path_primitives/acceleration.rs"]
mod acceleration;
#[path = "path_primitives/arcs.rs"]
mod arcs;
#[path = "path_primitives/boards.rs"]
mod boards;
#[path = "path_primitives/conic.rs"]
mod conic;
#[path = "path_primitives/constant_feed.rs"]
mod constant_feed;
#[path = "path_primitives/copper.rs"]
mod copper;
#[path = "path_primitives/corners.rs"]
mod corners;
#[path = "path_primitives/cubic.rs"]
mod cubic;
#[path = "path_primitives/detours.rs"]
mod detours;
#[path = "path_primitives/displacements.rs"]
mod displacements;
#[path = "path_primitives/evaluation.rs"]
mod evaluation;
#[path = "path_primitives/grid.rs"]
mod grid;
#[path = "path_primitives/infill.rs"]
mod infill;
#[path = "path_primitives/lengths.rs"]
mod lengths;
#[path = "path_primitives/lookahead.rs"]
mod lookahead;
#[path = "path_primitives/loops.rs"]
mod loops;
#[path = "path_primitives/margins.rs"]
mod margins;
#[path = "path_primitives/mixed.rs"]
mod mixed;
#[path = "path_primitives/offsets.rs"]
mod offsets;
#[path = "support/pad_spacing.rs"]
mod pad_spacing;
#[path = "path_primitives/pads.rs"]
mod pads;
#[path = "path_primitives/ph.rs"]
mod ph;
#[path = "path_primitives/phases.rs"]
mod phases;
#[path = "path_primitives/placement.rs"]
mod placement;
#[path = "path_primitives/pockets.rs"]
mod pockets;
#[path = "path_primitives/projection.rs"]
mod projection;
#[path = "path_primitives/quadratic.rs"]
mod quadratic;
#[path = "path_primitives/ramps.rs"]
mod ramps;
#[path = "path_primitives/records.rs"]
mod records;
#[path = "path_primitives/refinement.rs"]
mod refinement;
#[path = "../../hypersolve/tests/support/represented_roots.rs"]
mod represented_roots;
#[path = "path_primitives/segments.rs"]
mod segments;
#[path = "path_primitives/spacing.rs"]
mod spacing;
#[path = "path_primitives/stock.rs"]
mod stock;
#[path = "path_primitives/sweeps.rs"]
mod sweeps;
#[path = "path_primitives/symmetric_jerk.rs"]
mod symmetric_jerk;
#[path = "path_primitives/syntax.rs"]
mod syntax;
#[path = "path_primitives/tangents.rs"]
mod tangents;
#[path = "path_primitives/transitions.rs"]
mod transitions;
#[path = "path_primitives/vias.rs"]
mod vias;
#[path = "path_primitives/widths.rs"]
mod widths;
#[path = "path_primitives/windows.rs"]
mod windows;

use hyperlimit::{Point2, PredicatePolicy, SegmentIntersection, compare_reals};
use hyperpath::{
    AccelerationLimitedFeedProfileClass, AffineSpanAxisProjection, ArcDirection, ArcOffsetError,
    Axis, AxisMotionLimits, BeadFillAxis, BezierOffsetError, BezierParameter, BezierParameterError,
    BoardContourError, BoardContourOrientation, CardinalPoint, CardinalRotation, CircularArc,
    CircularArcError, ClearanceStatus, CornerLookaheadJoinClass, CubicBezier,
    CubicPythagoreanHodograph, DrillBoardClearanceReport, ExplicitArcArrangementClass,
    ExplicitArcIntersectionClass, ExplicitArcOverlapClass, ExplicitArcPointClassification,
    ExplicitArcSweepClass, ExplicitArcTangentClass, ExplicitCircleRelationClass,
    ExplicitCircularArc, FeedPathElement, HigherOrderBezier, HigherOrderBezierError,
    InfillGraphError, JerkLimitedFeedTimeReport, JerkRampPhaseProposal, JerkRampSpanProposal,
    LineArcArrangementEventClass, LineCubicAlgebraicPointDomain, LineCubicAlgebraicRootDomain,
    LineCubicBezierAlgebraicBreakpointDomain, LineCubicBezierAlgebraicBreakpointSequenceClass,
    LineCubicBezierAlgebraicOverlapBreakpointDomain, LineCubicBezierIntersectionClass,
    LineCubicBezierSupportOverlapMonotonicity, LineExplicitArcIntersectionClass, LineOffsetError,
    LinePathSegment, LineQuadraticBezierIntersectionClass,
    LineRationalQuadraticBezierAlgebraicBreakpointDomain,
    LineRationalQuadraticBezierAlgebraicBreakpointOrderClass,
    LineRationalQuadraticBezierAlgebraicBreakpointSequenceClass,
    LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource,
    LineRationalQuadraticBezierIntersectionClass, LineRationalQuadraticBezierInverseRootDomain,
    LineRationalQuadraticBezierSupportOverlapMonotonicity, LookaheadFeedPlanningLimits,
    LookaheadFeedSchedule, MeanderError, MeanderKeepout, MeanderObstacle,
    MeanderPlacementCandidate, NetId, OffsetSide, PcbBoardOutline, PcbCardinalRectPad,
    PcbCircularBoardOutline, PcbCircularPad, PcbConvexBoardOutline, PcbConvexPad,
    PcbObroundBoardOutline, PcbObroundPad, PcbOrientedRectPad, PcbOrthogonalBoardOutline,
    PcbOrthogonalPad, PcbRectPad, PcbRoundedRectPad, PcbTrace, PcbViaStack, PhCurveError,
    PocketLinkGraphError, PocketRingError, PocketRingSide, QuadraticBezier,
    QuinticPythagoreanHodograph, RationalQuadraticBezier, RationalQuadraticBezierError,
    RectPadCheck, RectPadError, RectangularBeadError, RectangularPocket, RectangularPocketError,
    RectangularRegionRelation, RectangularRestMaterialError, RectangularScheduleStop,
    RouteCertificationError, SpecctraGridArcWireRecord, SpecctraGridKeepoutRecord,
    SpecctraGridKeepoutShape, SpecctraGridRouteRuleRecord, SpecctraGridTraceRecord,
    SpecctraGridViaRecord, SpecctraImportError, SpecctraLayerAlias, SpecctraNetAlias,
    SpecctraParseError, SpecctraRouteRuleAuditError, SpecctraRouteRuleItemKind,
    SpecctraRouteRuleScopeClass, SpecctraRouteRuleTraceClearanceStatus,
    SpecctraRouteRuleWidthStatus, SpecctraTraceRecord, SupportFootprintError,
    SupportFootprintStatus, SweptLineSegment, TangentAlignment, TangentJoinClass,
    TangentJoinReport, TangentSpan, TraceLayer, ViaAnnularRingReport, ViaAspectRatioReport,
    ViaDrillIntent, ViaDrillPolicyClass, ViaFabricationAcceptance, ViaFabricationError,
    ViaFabricationPolicy, ViaLayerSpanRelation, ViaLayerTransitionClass,
    alternating_detour_meander, arrange_cubic_beziers, arrange_line_segments,
    arrange_line_segments_with_cubic_beziers, arrange_line_segments_with_explicit_arcs,
    arrange_line_segments_with_quadratic_beziers,
    arrange_line_segments_with_rational_quadratic_beziers, arrange_quadratic_beziers,
    audit_specctra_route_rule_widths, audit_specctra_trace_rule_clearances,
    certify_acceleration_limited_feed_time, certify_acceleration_limited_feed_time_for_path,
    certify_axis_projected_motion_limits, certify_constant_feed_time,
    certify_constant_feed_time_for_path, certify_corner_lookahead_limits,
    certify_cubic_ph_inverse_length, certify_differential_pair_skew, certify_g1_chain,
    certify_g1_join_candidate, certify_jerk_ramp_feed_schedule, certify_length_extension,
    certify_lookahead_feed_schedule, certify_multi_phase_jerk_ramp_feed_schedule,
    certify_quintic_ph_g1_smoothing, certify_quintic_ph_g1_smoothing_between,
    certify_quintic_ph_inverse_length, certify_symmetric_jerk_limited_feed_time,
    certify_symmetric_jerk_limited_feed_time_for_path, certify_tangent_alignment_candidate,
    certify_via_fabrication_policy, check_cardinal_rect_pad_board_clearance,
    check_circular_pad_board_clearance, check_circular_pad_circular_board_clearance,
    check_circular_pad_obround_board_clearance, check_convex_pad_board_clearance,
    check_obround_pad_board_clearance, check_oriented_rect_pad_board_clearance,
    check_orthogonal_pad_board_clearance, check_rect_pad_board_clearance,
    check_rounded_rect_pad_board_clearance, check_trace_board_clearance,
    check_trace_cardinal_rect_pad_clearance, check_trace_circular_board_clearance,
    check_trace_clearance, check_trace_convex_board_clearance, check_trace_convex_pad_clearance,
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

/// Build a trace with a strictly admitted swept centerline and integral width.
fn trace(net: u32, layer: u16, start: Point2, end: Point2, width: i64) -> PcbTrace {
    strict_new!(PcbTrace;
        NetId(net),
        TraceLayer(layer),
        strict_new!(SweptLineSegment; strict_segment!(start, end), r(width)).unwrap(),
    )
}

/// Quarter and three-quarter coordinates on a weighted line with controls
/// at start, start + step and start + 2·step. The first Bernstein weights
/// are proportional to (9, 6·weight, 1) and the second triple reverses them.
/// The generated steps and weights are positive and at most 40 and 8.
fn conic_quarters(start: i64, step: i64, weight: i64) -> [Real; 2] {
    let denominator = 3 * weight + 5;
    [1, 9].map(|end| rq(start * denominator + (3 * weight + end) * step, denominator))
}

proptest! {
    #![proptest_config(ProptestConfig {
        failure_persistence: Some(Box::new(proptest::test_runner::FileFailurePersistence::WithSource(
            "proptest-regressions",
        ))),
        ..ProptestConfig::with_cases(128)
    })]

    /// Equal-width traces short when their centerline gap is at most the width.
    /// Distinct parallel centerlines still have a measurable gap in that case.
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
            prop_assert_eq!(&report.status, &ClearanceStatus::NoShortViolation);
        } else {
            prop_assert_eq!(report.axis_gap, Some(r(i64::from(gap))));
            prop_assert_eq!(report.centerline_intersection, Some(SegmentIntersection::Disjoint));
        }
        prop_assert_eq!(
            report.status,
            pad_spacing::spacing(0, 2 * i64::from(gap), 2 * i64::from(width), 0)
        );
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
        prop_assert_eq!(route.arcs()[0].net, NetId(net));
        prop_assert_eq!(route.arcs()[0].layer, TraceLayer(layer));
    }

    /// Three integer path points yield exactly two wires. The middle vertex must be the
    /// first end and the next start even if vertices repeat. Check the exact
    /// directed segments and their shared routing metadata after import.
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
        let d = i64::try_from(grid_denominator).unwrap();
        let vertices = [(x0, y0), (x1, y1), (x2, y2)]
            .map(|(x, y)| pq(i64::from(x), d, i64::from(y), d));
        for (wire, ends) in route.traces().iter().zip(vertices.windows(2)) {
            prop_assert_eq!(wire.net(), NetId(net));
            prop_assert_eq!(wire.layer(), TraceLayer(layer));
            prop_assert_eq!(wire.swept().width(), &rq(i64::from(width), d));
            prop_assert_eq!(wire.swept().centerline().start(), &ends[0]);
            prop_assert_eq!(wire.swept().centerline().end(), &ends[1]);
        }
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
        prop_assert_eq!(exact.layer, Some(TraceLayer(2)));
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
        prop_assert_eq!(exact.layer, Some(TraceLayer(2)));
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

        prop_assert_eq!(report.items().len(), 1);
        prop_assert_eq!(
            report.items()[0].selected_scope,
            Some(SpecctraRouteRuleScopeClass::NetLayer)
        );
        prop_assert_eq!(report.items()[0].width_status, expected_status);
        prop_assert_eq!(
            report.all_widths_certified(),
            expected_status == SpecctraRouteRuleWidthStatus::Certified
        );
        let item = &report.items()[0];
        let d = i64::from(denominator);
        prop_assert_eq!(item.selected_rule_indices.as_slice(), &[0]);
        prop_assert_eq!(&item.effective_width, &Some(rq(i64::from(rule_width), d)));
        prop_assert_eq!(&item.effective_clearance, &Some(rq(i64::from(clearance), d)));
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

        prop_assert_eq!(report.pairs().len(), 1);
        prop_assert_eq!(report.pairs()[0].required_clearance.clone(), Some(r(i64::from(clearance))));
        prop_assert_eq!(report.pairs()[0].status, expected_status);
        prop_assert_eq!(
            report.all_clearances_certified(),
            expected_status == SpecctraRouteRuleTraceClearanceStatus::CertifiedClear
        );
        prop_assert!(report.widths().all_widths_certified());
        let pair = &report.pairs()[0];
        prop_assert_eq!((pair.first_index, pair.second_index), (0, 1));
        prop_assert_eq!(
            &pair.clearance_report.as_ref().unwrap().status,
            &pad_spacing::spacing(
                0, doubled_gap, i64::from(first_width + second_width), i64::from(clearance),
            )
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
    /// horizontal then vertical link joins successive minimum corners. Check
    /// all four directed edges against the inset computed from the step.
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
            let lo = 1 + ring.index as i64 * stepover;
            let hi = size - lo;
            let corners = [p(lo, lo), p(hi, lo), p(hi, hi), p(lo, hi), p(lo, lo)];
            for (edge, ends) in sides.iter().zip(corners.windows(2)) {
                prop_assert_eq!(edge.ring_index, ring.index);
                prop_assert_eq!(edge.segment.start(), &ends[0]);
                prop_assert_eq!(edge.segment.end(), &ends[1]);
            }
        }
        for (index, pair) in graph.rings.windows(2).enumerate() {
            let first = &graph.links[index * 2];
            let second = &graph.links[index * 2 + 1];
            prop_assert_eq!(first.segment.start(), &pair[0].min);
            prop_assert_eq!(first.segment.end(), second.segment.start());
            let lo = 1 + index as i64 * stepover;
            prop_assert_eq!(first.segment.end(), &p(lo + stepover, lo));
            for (leg, link) in [first, second].into_iter().enumerate() {
                prop_assert_eq!((link.from_ring, link.to_ring), (index, index + 1));
                prop_assert_eq!(link.leg_index, leg);
            }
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
    /// the indexed deposition endpoints in sequence and that the traversal
    /// alternates across the full width at the specified pitch.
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
        prop_assert_eq!(graph.beads.len(), report.beads.len());
        for (index, segment) in graph.deposition_segments.iter().enumerate() {
            let y = 1 + index as i64 * spacing;
            let x = if index % 2 == 0 { 0 } else { 10 };
            prop_assert_eq!(segment.start(), &p(x, y));
            prop_assert_eq!(segment.end(), &p(10 - x, y));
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
    /// rectangle, the intermediate full-height strip, both area totals and each
    /// stage certificate.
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
        prop_assert_eq!(graph.stages().len(), 2);
        let first = &graph.stages()[0];
        let second = &graph.stages()[1];
        prop_assert_eq!((first.cutter_index(), second.cutter_index()), (0, 1));
        prop_assert_eq!(first.before(), std::slice::from_ref(graph.stock()));
        prop_assert_eq!(first.after().len(), 1);
        prop_assert_eq!(first.after()[0].min(), &p(0, 0));
        prop_assert_eq!(first.after()[0].max(), &p(vertical_x, height));
        prop_assert_eq!(second.before(), first.after());
        prop_assert_eq!(second.after(), graph.remaining());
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
        prop_assert_eq!(
            offset.segment.axis_length(PredicatePolicy::STRICT),
            Some(r(i64::from((x1 - x0).abs())))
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
    /// boundary feed reaches the smaller of its own cap and the speed reachable
    /// from the opposite cap. Compare squared speeds to avoid approximating roots.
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
        let entry = i64::from(entry_limit.min(max_feed)).pow(2);
        let exit = i64::from(exit_limit.min(max_feed)).pow(2);
        let budget = 2 * i64::from(acceleration) * i64::from(length);
        let schedule = &planned.schedule;
        prop_assert_eq!(&schedule.entry_feed * &schedule.entry_feed, r(entry.min(exit + budget)));
        prop_assert_eq!(&schedule.exit_feed * &schedule.exit_feed, r(exit.min(entry + budget)));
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
            r(end_feed),
            r(acceleration),
            r(acceleration),
            PredicatePolicy::STRICT,
        ).unwrap();

        prop_assert_eq!(report.elements[0].route_length.clone(), r(total_length));
        prop_assert!(report.all_satisfied());
        let retained = &report.elements[0].phases;
        prop_assert_eq!(retained.len(), 2);
        for (row, proposed) in retained.iter().zip(&phases[0]) {
            prop_assert_eq!(&row.proposal, proposed);
        }
        let mid_feed = rq(end_feed, 2);
        prop_assert_eq!(&retained[0].proposal.ramp.end_feed, &mid_feed);
        prop_assert_eq!(&retained[1].proposal.ramp.start_feed, &mid_feed);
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
    /// Check the integrated distances and the shared velocity and acceleration.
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
        let shared_feed = rq(start_feed + end_feed, 2);
        let shared_acceleration = rq(end_feed - start_feed, phase_time);
        let first = &planned.phases[0];
        let second = &planned.phases[1];
        prop_assert_eq!(&first.ramp.end_feed, &shared_feed);
        prop_assert_eq!(&second.ramp.start_feed, &shared_feed);
        prop_assert_eq!(&first.ramp.end_acceleration, &shared_acceleration);
        prop_assert_eq!(&second.ramp.start_acceleration, &shared_acceleration);
        prop_assert_eq!(&first.path_length, &rq((5 * start_feed + end_feed) * phase_time, 6));
        prop_assert_eq!(&second.path_length, &rq((start_feed + 5 * end_feed) * phase_time, 6));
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
    /// and use three legs per bump unless the extension vanishes. Verify every
    /// directed leg against its rational window and signed height.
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
        if extra > 0 {
            let count = i64::try_from(bump_count).unwrap();
            let (bumps, remainder) = meander.segments.as_chunks::<3>();
            prop_assert!(remainder.is_empty());
            for (i, legs) in bumps.iter().enumerate() {
                let index = i as i64;
                let sign = if starts_left == (i % 2 == 0) { 1 } else { -1 };
                let height = sign * i64::from(extra);
                let left = index * i64::from(length);
                let right = left + i64::from(length);
                let corners = [
                    pq(left, count, 0, 1), pq(left, count, height, 2 * count),
                    pq(right, count, height, 2 * count), pq(right, count, 0, 1),
                ];
                for (leg, ends) in legs.iter().zip(corners.windows(2)) {
                    prop_assert_eq!(leg.start(), &ends[0]);
                    prop_assert_eq!(leg.end(), &ends[1]);
                }
            }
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
    /// while preserving center and sweep. Offset back to the original arc.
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
        let radius = i64::from(radius + distance);
        prop_assert_eq!(offset.arc.start(), p(i64::from(cx) + radius, i64::from(cy)));
        prop_assert_eq!(offset.arc.end(), p(i64::from(cx), i64::from(cy) + radius));
        prop_assert_eq!(offset.arc.direction(), ArcDirection::Ccw);
        let restored = offset_cardinal_arc(
            &offset.arc, r(i64::from(distance)), OffsetSide::Left, PredicatePolicy::STRICT,
        ).unwrap();
        prop_assert_eq!(restored.arc, arc);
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
    /// Each source must split at one half into two consecutive spans. Check the
    /// original source, parameter evidence and directed ends of all four pieces.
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
        let center = p(x, y);
        for (source, endpoints) in [
            [p(x - horizontal_half, y), center.clone(), p(x + horizontal_half, y)],
            [p(x, y - vertical_half), center, p(x, y + vertical_half)],
        ].into_iter().enumerate() {
            let cuts = &report.breakpoints[source];
            let half = [horizontal_half, vertical_half][source];
            prop_assert_eq!(&cuts[1].parameter_numerator, &r(2 * half * half));
            prop_assert_eq!(&cuts[1].parameter_denominator, &r(4 * half * half));
            for (index, ends) in endpoints.windows(2).enumerate() {
                let part = &report.fragments[2 * source + index];
                prop_assert_eq!(part.source_segment, source);
                prop_assert_eq!(&part.start, &cuts[index]);
                prop_assert_eq!(&part.end, &cuts[index + 1]);
                prop_assert_eq!(part.segment.start(), &ends[0]);
                prop_assert_eq!(part.segment.end(), &ends[1]);
            }
        }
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
    /// radius. Starting at the eastern seam, the two counterclockwise halves
    /// traverse the upper and lower semicircles in that order.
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
        let east = p(cx + radius, cy);
        let west = p(cx - radius, cy);
        let halves = [(&east, &west), (&west, &east)];
        for (piece, (start, end)) in report.arc_fragments.iter().zip(halves) {
            prop_assert_eq!(piece.source_arc, 0);
            prop_assert_eq!(piece.arc.start(), start);
            prop_assert_eq!(piece.arc.end(), end);
            prop_assert_eq!(piece.arc.center(), &p(cx, cy));
            prop_assert_eq!(piece.arc.direction(), ArcDirection::Ccw);
            prop_assert_eq!(piece.arc.facts().sweep_class, ExplicitArcSweepClass::HalfTurn);
        }
    }

    /// Check each quadratic restriction at both ends and its midpoint. Evaluate
    /// the original Bernstein polynomial on the corresponding twentieth grid
    /// with integer numerators, independent of the subdivision implementation.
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
        prop_assert_eq!(report.fragments[0].end.parameter, parameter);
        prop_assert_eq!(report.fragments[1].start.parameter, parameter);
        for (part, (lo, hi)) in report.fragments.iter().zip([(0, numerator), (numerator, 10)]) {
            prop_assert_eq!(part.source, 0);
            prop_assert_eq!(part.start.parameter.to_real(), rq(lo, 10));
            prop_assert_eq!(part.end.parameter.to_real(), rq(hi, 10));
            for i in 0..=2 {
                let t = (2 - i) * lo + i * hi;
                let u = 20 - t;
                let coordinate = |values: [i16; 3]| {
                    let [a, b, c] = values.map(i64::from);
                    rq(a * u * u + 2 * b * u * t + c * t * t, 20_i64.pow(2))
                };
                let expected = Point2::new(coordinate([x0, x1, x2]), coordinate([y0, y1, y2]));
                prop_assert_eq!(part.curve.eval(BezierParameter::new(i, 2).unwrap()), expected);
            }
        }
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

    /// For a = n/10 the diagonal meets (t, t³) where
    /// (t − a)(t² + at + a² − 1) vanishes. The quadratic has one negative root
    /// and one in (0, 1). Its discriminant (400 − 3n²)/100 is never a square
    /// for these nine tenths. Check both visits and their order on both sources.
    /// Only the rational visit supplies a native cut, so face walks must wait.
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

        use hyperpath::LineCubicBezierAlgebraicBreakpointSequenceSource as Source;
        use represented_roots::{assert_selects, assert_selects_root_of, sqrt};
        let n = numerator;
        let radical = sqrt(400 - 3 * n * n);
        let negative = (r(-n) - &radical) * rq(1, 20);
        let positive = (r(-n) + radical) * rq(1, 20);
        let factor = [n * n - 100, 10 * n, 100];
        // On the line y = t + b/1000. Substitute t = y - b/1000 into
        // the quadratic factor and clear denominators for the ordinate.
        let b = n.pow(3) - 100 * n;
        let y_factor = [
            b * b - 100 * n * b + 10_000 * (n * n - 100),
            100_000 * n - 2_000 * b,
            1_000_000,
        ];
        let roots = &report.algebraic_support_roots;
        prop_assert_eq!(roots.len(), 3);
        assert_selects_root_of(&roots[0].parameter, &negative, &factor);
        prop_assert_eq!(
            roots[0].parameter_domain, LineCubicAlgebraicRootDomain::OutsideUnitInterval
        );
        prop_assert_eq!(
            roots[0].point_image.segment_domain, LineCubicAlgebraicPointDomain::OutsideSegmentBounds
        );

        // The two positive roots exchange order at the minimum of t³ − t.
        let rational_index = usize::from(3 * n * n > 100);
        prop_assert_eq!(arrangement.algebraic_breakpoints.len(), 2);
        for (i, cut) in arrangement.algebraic_breakpoints.iter().enumerate() {
            let root = &roots[i + 1];
            prop_assert_eq!(
                root.parameter_domain, LineCubicAlgebraicRootDomain::InsideUnitInterval
            );
            prop_assert_eq!(
                root.point_image.segment_domain, LineCubicAlgebraicPointDomain::InsideSegmentBounds
            );
            prop_assert_eq!(&cut.cubic_parameter, &root.parameter);
            prop_assert_eq!(&cut.point_image, &root.point_image);
            let ordinate = cut.point_image.y.representation.as_ref().unwrap();
            if i == rational_index {
                assert_selects(ordinate, &rq(n.pow(3), 1000));
            } else {
                assert_selects_root_of(ordinate, &(&positive + rq(b, 1000)), &y_factor);
            }
            for selection in [
                &cut.cubic_parameter,
                cut.point_image.x.representation.as_ref().unwrap(),
                cut.line_parameter.representation.as_ref().unwrap(),
            ] {
                if i == rational_index {
                    assert_selects(selection, &parameter);
                } else {
                    assert_selects_root_of(selection, &positive, &factor);
                }
            }
        }
        let sequences = &arrangement.algebraic_breakpoint_sequences;
        prop_assert_eq!(sequences.len(), 2);
        for source in [Source::Curve(0), Source::Line(0)] {
            let sequence = sequences.iter().find(|row| row.source == source).unwrap();
            prop_assert_eq!(
                sequence.class, LineCubicBezierAlgebraicBreakpointSequenceClass::Ordered
            );
            prop_assert_eq!(sequence.breakpoints.as_slice(), &[0, 1]);
            prop_assert!(sequence.blockers.is_empty());
        }
        let promotions = &arrangement.exact_algebraic_breakpoint_promotions;
        prop_assert_eq!(promotions.len(), 1);
        prop_assert_eq!(promotions[0].algebraic_breakpoint, rational_index);
        prop_assert_eq!(&promotions[0].point, &pq(n, 10, n.pow(3), 1000));
        let graph = &arrangement.cell_graph;
        prop_assert_eq!(graph.edges.len(), 4);
        prop_assert_eq!(graph.half_edges.len(), 8);
        prop_assert!(graph.half_edges.iter().all(|edge| edge.next.is_none()));
        prop_assert!(graph.faces.is_empty());
        prop_assert!(graph.unresolved_walks.is_empty());
        prop_assert!(graph.loop_roles.is_empty());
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
    /// Check both coordinates from the integer weights. The intervening segment stays whole.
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
        let [lo, hi] = conic_quarters(start_x, width, weight);
        prop_assert_eq!(&left, &Point2::new(lo, r(0)));
        prop_assert_eq!(&right, &Point2::new(hi, r(0)));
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
        let [lo, hi] = conic_quarters(start, width, weight);
        prop_assert_eq!(&left, &Point2::new(lo.clone(), lo));
        prop_assert_eq!(&right, &Point2::new(hi.clone(), hi));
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
    /// midpoint promotion. The near visits solve 8t² − 8t + 1 = 0 and map
    /// to the same line endpoint on opposite sides of the apex.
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
        let source = LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource::Curve(0);
        let visits = report.algebraic_breakpoint_sequences.iter()
            .find(|row| row.source == source)
            .unwrap();
        prop_assert_eq!(visits.breakpoints.len(), 3);
        for (i, &index) in visits.breakpoints.iter().enumerate() {
            let cut = &report.algebraic_breakpoints[index];
            if i == 1 {
                represented_roots::assert_selects(&cut.conic_parameter, &rq(1, 2));
                prop_assert_eq!(&cut.line_parameter, &r(1));
                prop_assert_eq!(&cut.point, &pq(2 * start_x + width, 2, 0, 1));
            } else {
                let delta = represented_roots::sqrt(2) * rq(1, 4);
                let expected = if i == 0 { rq(1, 2) - delta } else { rq(1, 2) + delta };
                represented_roots::assert_selects_root_of(
                    &cut.conic_parameter, &expected, &[1, -8, 8],
                );
                prop_assert_eq!(&cut.line_parameter, &r(0));
                prop_assert_eq!(&cut.point, &pq(4 * start_x + width, 4, 0, 1));
            }
        }
    }

    /// Split at a tenth and compare both cubics at thirds, including their
    /// endpoints. Four distinct values determine a polynomial of degree at most
    /// three. Use the original integer controls and a common denominator of 30³.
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
        prop_assert_eq!(report.fragments[0].end.parameter, parameter);
        prop_assert_eq!(report.fragments[1].start.parameter, parameter);
        for (part, (lo, hi)) in report.fragments.iter().zip([(0, numerator), (numerator, 10)]) {
            prop_assert_eq!(part.source, 0);
            prop_assert_eq!(part.start.parameter.to_real(), rq(lo, 10));
            prop_assert_eq!(part.end.parameter.to_real(), rq(hi, 10));
            for i in 0..=3 {
                let t = (3 - i) * lo + i * hi;
                let u = 30 - t;
                let coordinate = |values: [i16; 4]| {
                    let [a, b, c, d] = values.map(i64::from);
                    let sum = a * u.pow(3) + 3 * b * u * u * t + 3 * c * u * t * t + d * t.pow(3);
                    rq(sum, 30_i64.pow(3))
                };
                let expected = Point2::new(
                    coordinate([x0, x1, x2, x3]), coordinate([y0, y1, y2, y3]),
                );
                prop_assert_eq!(part.curve.eval(BezierParameter::new(i, 3).unwrap()), expected);
            }
        }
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
        prop_assert_eq!(report.joins.len(), 1);
        prop_assert_eq!(report.joins[0].class, TangentJoinClass::G1Continuous);
    }

    /// Replay a single shared endpoint and proportional tangents through the chain
    /// solver. The position and cross residuals vanish. The final strict lower
    /// bound stores the negative of the dot product.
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
        prop_assert_eq!(report.joins.len(), 1);
        let rows = &report.joins[0].rows;
        let norm = i64::from(tx).pow(2) + i64::from(ty).pow(2);
        let residuals = [0, 0, 0, -i64::from(scale) * norm];
        prop_assert_eq!(rows.len(), residuals.len());
        for (row, expected) in rows.iter().zip(residuals) {
            prop_assert_eq!(&row.signed_residual, &Some(r(expected)));
        }
    }
}
