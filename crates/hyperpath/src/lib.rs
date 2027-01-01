//! Path geometry, routing and manufacturing checks over exact scalars.
//!
//! Start with [`LinePathSegment`], [`ExplicitCircularArc`] or the
//! [Bézier carriers](bezier). Arithmetic uses `hyperreal`, geometric
//! decisions use `hyperlimit` and constraint replay uses `hypersolve`.
//! A computed candidate can still have a violated or undecided constraint.
//! Inspect the report for the operation you need.
//!
//! | Task | Evidence to inspect |
//! | --- | --- |
//! | [Split a Bézier](bezier_arrangement) | Supply curve-curve cuts. Direct line predicates distinguish native visits from represented roots. |
//! | [Combine curve families](mixed_curve_arrangement) | Check pair events, native fragments and [walks](curve_cell). Missing faces alone cannot prove an empty region. |
//! | [Propose an offset](offset) | A sample describes a point at one parameter. Contour joins and trimming remain separate. |
//! | [Plan motion](routing) | Check span, join and machine constraints for the proposed schedule. |
//! | [Check a board](pcb) | Inspect individual clearance and via policy decisions. [Interchange](specctra) preserves a supported subset of grid records. |
//! | [Plan rectangular cuts](cam) | Check ring stops, candidate links and rest-material area replay. |
//!
//! # A transverse contact at a stationary parameter
//!
//! The curve below follows y = (2t−1)² along the vertical axis. Its
//! velocity vanishes at the origin. The horizontal segment meets the
//! image once, and the line is transverse to the vertical departure.
//!
//! ```
//! use hyperlimit::{Point2, PredicatePolicy};
//! use hyperpath::{LinePathSegment, LineQuadraticBezierIntersectionClass,
//!     QuadraticBezier, intersect_line_quadratic_bezier};
//! use hyperreal::Real;
//!
//! let point = |x: i32, y: i32| Point2::new(Real::from(x), Real::from(y));
//! let policy = PredicatePolicy::STRICT;
//! let segment = LinePathSegment::new(point(-1, 0), point(1, 0), policy).unwrap();
//! let curve = QuadraticBezier::new(point(0, 1), point(0, -1), point(0, 1));
//! let report = intersect_line_quadratic_bezier(&segment, &curve, policy);
//! assert_eq!(report.class, LineQuadraticBezierIntersectionClass::OnePoint);
//! assert_eq!(report.intersections.len(), 1);
//! assert_eq!(report.intersections[0].point, point(0, 0));
//! ```

// Exercise the packaged guide against the same public API as an external caller.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
mod readme_examples {}

pub mod arc;
pub mod arrangement;
pub mod bezier;
pub mod bezier_arrangement;
pub mod cam;
pub mod curve_cell;
pub mod mixed_bezier_arrangement;
pub mod mixed_conic_arrangement;
pub mod mixed_cubic_arrangement;
pub mod mixed_curve_arrangement;
pub mod offset;
pub mod pcb;
pub mod pcb_circular_board;
pub mod pcb_convex_pad;
pub mod pcb_obround_board;
pub mod pcb_obround_pad;
pub mod pcb_oriented;
pub mod pcb_orthogonal_pad;
mod pcb_shared;
pub mod ph;
pub mod ph_smoothing;
pub mod routing;
pub mod segment;
pub mod solve;
pub mod specctra;
mod specctra_syntax;
pub mod swept;
pub mod tangent;

/// Circle support and directed sweep evidence distinguish complete circles from the
/// selected arcs.
pub use arc::{
    ArcDirection, ArcMidpointError, CardinalPoint, CircularArc, CircularArcError, CircularArcFacts,
    ExplicitArcArrangementClass, ExplicitArcArrangementReport, ExplicitArcIntersectionClass,
    ExplicitArcIntersectionReport, ExplicitArcOverlapClass, ExplicitArcOverlapReport,
    ExplicitArcPointClassification, ExplicitArcSweepClass, ExplicitArcTangentClass,
    ExplicitArcTangentReport, ExplicitCircleRelationClass, ExplicitCircleRelationReport,
    ExplicitCircularArc, ExplicitCircularArcFacts, LineExplicitArcIntersectionClass,
    LineExplicitArcIntersectionReport,
};
/// Segment and arc arrangements retain source indices through splitting and graph
/// construction.
pub use arrangement::{
    ExplicitArcArrangementBreakpoint, ExplicitArcArrangementError, ExplicitArcArrangementFragment,
    ExplicitArcSetArrangementEvent, ExplicitArcSetArrangementReport, LineArcArrangementEvent,
    LineArcArrangementEventClass, LineArcArrangementReport, LineArrangementBreakpoint,
    LineArrangementCellEdge, LineArrangementCellFace, LineArrangementCellFaceClass,
    LineArrangementCellGraph, LineArrangementCellVertex, LineArrangementError,
    LineArrangementEvent, LineArrangementFacts, LineArrangementFragment, LineArrangementHalfEdge,
    LineArrangementReport, arrange_explicit_arcs, arrange_line_segments,
    arrange_line_segments_with_explicit_arcs,
};
/// Validated unit parameters drive evaluation of polynomial spans and normalized
/// rational quadratics.
pub use bezier::{
    BezierParameter, BezierParameterError, CubicBezier, CubicBezierFacts, HigherOrderBezier,
    HigherOrderBezierError, HigherOrderBezierFacts, QuadraticBezier, QuadraticBezierFacts,
    RationalQuadraticBezier, RationalQuadraticBezierError, RationalQuadraticBezierFacts,
};
/// Separate supplied subdivision parameters from discovered line contacts and
/// algebraic inverse evidence.
pub use bezier_arrangement::{
    BezierArrangementBreakpoint, BezierArrangementError, BezierContactFailure,
    CubicBezierArrangementFragment, CubicBezierArrangementReport, HomogeneousPoint2,
    LineCubicAlgebraicPointDomain, LineCubicAlgebraicRootDomain,
    LineCubicBezierAlgebraicInverseRoot, LineCubicBezierAlgebraicPointImage,
    LineCubicBezierAlgebraicSupportRoot, LineCubicBezierIntersection,
    LineCubicBezierIntersectionClass, LineCubicBezierIntersectionReport,
    LineCubicBezierInverseBoundaryRoots, LineCubicBezierInverseBoundarySource,
    LineCubicBezierSupportOverlap, LineCubicBezierSupportOverlapMonotonicity,
    LineQuadraticBezierIntersection, LineQuadraticBezierIntersectionClass,
    LineQuadraticBezierIntersectionReport, LineRationalQuadraticBezierAlgebraicInverseRoot,
    LineRationalQuadraticBezierIntersection, LineRationalQuadraticBezierIntersectionClass,
    LineRationalQuadraticBezierIntersectionReport, LineRationalQuadraticBezierInverseBoundaryRoots,
    LineRationalQuadraticBezierInverseBoundarySource, LineRationalQuadraticBezierInverseRootDomain,
    LineRationalQuadraticBezierSupportOverlap,
    LineRationalQuadraticBezierSupportOverlapMonotonicity, QuadraticBezierArrangementFragment,
    QuadraticBezierArrangementReport, RationalQuadraticBezierArrangementFragment,
    RationalQuadraticBezierArrangementReport, arrange_cubic_beziers, arrange_quadratic_beziers,
    arrange_rational_quadratic_beziers, intersect_axis_aligned_line_cubic_bezier,
    intersect_axis_aligned_line_quadratic_bezier,
    intersect_axis_aligned_line_rational_quadratic_bezier, intersect_line_cubic_bezier,
    intersect_line_quadratic_bezier, intersect_line_rational_quadratic_bezier,
};
/// Rectangular machining and deposition plans retain stock, pass and connector
/// decisions for replay.
pub use cam::{
    AdditiveBeadLine, AdditiveInfillLink, BeadFillAxis, InfillGraphError, PocketLinkGraphError,
    PocketLinkSegment, PocketOffsetRing, PocketRingError, PocketRingReport, PocketRingSegment,
    PocketRingSide, RectangularBeadError, RectangularBeadReport, RectangularInfillGraph,
    RectangularPocket, RectangularPocketError, RectangularPocketLinkGraph,
    RectangularRegionDifference, RectangularRegionIntersection, RectangularRegionRelation,
    RectangularRestCutRecord, RectangularRestMaterialError, RectangularRestMaterialGraph,
    RectangularRestMaterialStage, RectangularScheduleStop, RectangularSupportReport,
    RegionBooleanError, SupportFootprintError, SupportFootprintStatus,
    intersect_rectangular_regions, rectangular_beads, rectangular_pocket_link_graph,
    rectangular_pocket_rings, rectangular_rest_material_graph, rectangular_serpentine_infill_graph,
    rectangular_support_footprint, subtract_rectangular_region,
};
/// Inspect incidence and successor links before using face areas and loop roles.
pub use curve_cell::{
    CurveArrangementCellEdge, CurveArrangementCellEdgeKind, CurveArrangementCellError,
    CurveArrangementCellFace, CurveArrangementCellFaceClass, CurveArrangementCellGraph,
    CurveArrangementCellVertex, CurveArrangementHalfEdge, CurveArrangementLoopRoleBlocker,
    CurveArrangementLoopRoleClass, CurveArrangementLoopRoleReport, CurveArrangementUnresolvedWalk,
};
/// Line contacts split quadratics at native real parameters, including separate
/// visits to one point.
pub use mixed_bezier_arrangement::{
    LineQuadraticBezierArrangementError, LineQuadraticBezierArrangementEvent,
    LineQuadraticBezierArrangementFacts, LineQuadraticBezierArrangementReport,
    MixedLineArrangementBreakpoint, MixedLineArrangementFragment, QuadraticBezierRealBreakpoint,
    QuadraticBezierRealFragment, arrange_line_segments_with_quadratic_beziers,
};
/// Rational quadratic restrictions preserve all homogeneous weights and the origin of
/// promoted visits.
pub use mixed_conic_arrangement::{
    LineRationalQuadraticBezierAlgebraicBreakpoint,
    LineRationalQuadraticBezierAlgebraicBreakpointDomain,
    LineRationalQuadraticBezierAlgebraicBreakpointOrder,
    LineRationalQuadraticBezierAlgebraicBreakpointOrderClass,
    LineRationalQuadraticBezierAlgebraicBreakpointSequence,
    LineRationalQuadraticBezierAlgebraicBreakpointSequenceBlocker,
    LineRationalQuadraticBezierAlgebraicBreakpointSequenceClass,
    LineRationalQuadraticBezierAlgebraicBreakpointSequenceSource,
    LineRationalQuadraticBezierAlgebraicEndpointEnvelope,
    LineRationalQuadraticBezierAlgebraicSourceSpan,
    LineRationalQuadraticBezierAlgebraicSourceSpanBoundary,
    LineRationalQuadraticBezierArrangementError, LineRationalQuadraticBezierArrangementEvent,
    LineRationalQuadraticBezierArrangementFacts, LineRationalQuadraticBezierArrangementReport,
    LineRationalQuadraticBezierExactAlgebraicBreakpointPromotion,
    LineRationalQuadraticBezierSupportOverlapCandidate, MixedConicLineArrangementBreakpoint,
    MixedConicLineArrangementFragment, RationalQuadraticBezierRealBreakpoint,
    RationalQuadraticBezierRealFragment, arrange_line_segments_with_rational_quadratic_beziers,
};
/// Cubic line contacts retain root selections and projected order separately from
/// native cuts.
pub use mixed_cubic_arrangement::{
    CubicBezierRealBreakpoint, CubicBezierRealFragment, LineCubicBezierAlgebraicBreakpoint,
    LineCubicBezierAlgebraicBreakpointDomain, LineCubicBezierAlgebraicBreakpointOrder,
    LineCubicBezierAlgebraicBreakpointOrderClass, LineCubicBezierAlgebraicBreakpointSequence,
    LineCubicBezierAlgebraicBreakpointSequenceBlocker,
    LineCubicBezierAlgebraicBreakpointSequenceClass,
    LineCubicBezierAlgebraicBreakpointSequenceSource, LineCubicBezierAlgebraicEndpointEnvelope,
    LineCubicBezierAlgebraicOverlapBreakpoint, LineCubicBezierAlgebraicOverlapBreakpointDomain,
    LineCubicBezierAlgebraicOverlapBreakpointOrder,
    LineCubicBezierAlgebraicOverlapBreakpointOrderClass,
    LineCubicBezierAlgebraicOverlapBreakpointSequence,
    LineCubicBezierAlgebraicOverlapBreakpointSequenceBlocker,
    LineCubicBezierAlgebraicOverlapBreakpointSequenceClass,
    LineCubicBezierAlgebraicOverlapBreakpointSequenceSource,
    LineCubicBezierAlgebraicOverlapEndpointEnvelope, LineCubicBezierAlgebraicOverlapSourceSpan,
    LineCubicBezierAlgebraicOverlapSourceSpanBoundary, LineCubicBezierAlgebraicSourceSpan,
    LineCubicBezierAlgebraicSourceSpanBoundary, LineCubicBezierArrangementError,
    LineCubicBezierArrangementEvent, LineCubicBezierArrangementFacts,
    LineCubicBezierArrangementReport, LineCubicBezierExactAlgebraicBreakpointPromotion,
    LineCubicBezierExactAlgebraicOverlapBreakpointPromotion,
    LineCubicBezierSupportOverlapCandidate, MixedCubicLineArrangementBreakpoint,
    MixedCubicLineArrangementFragment, arrange_line_segments_with_cubic_beziers,
};
/// Mixed schedules require evidence for interactions between fragments from distinct
/// curve sources.
pub use mixed_curve_arrangement::{
    LineMixedBezierArrangementError, LineMixedBezierArrangementFacts,
    LineMixedBezierArrangementReport, LineMixedCubicAlgebraicEvidence,
    LineMixedRationalQuadraticAlgebraicEvidence, MixedCurveEndpointRelation,
    MixedCurveEndpointTangentClass, MixedCurveFragmentEndpoint, MixedCurveFragmentRef,
    MixedCurveFragmentSeparation, MixedCurveFragmentSeparationClass, MixedCurveSourceRef,
    arrange_line_segments_with_mixed_beziers, arrange_line_segments_with_mixed_curves,
};
/// A line or arc offset describes one support. A Bézier sample describes only one
/// parameter.
pub use offset::{
    ArcOffsetCandidate, ArcOffsetError, BezierOffsetError, BezierOffsetSampleCandidate,
    ExplicitArcOffsetCandidate, LineOffsetCandidate, LineOffsetError, OffsetSide,
    offset_axis_aligned_segment, offset_cardinal_arc, offset_cubic_bezier_sample,
    offset_explicit_arc, offset_higher_order_bezier_sample, offset_quadratic_bezier_sample,
};
/// Keep the input geometry and rule for replay. Clearance reports provide a
/// status and optional witnesses. Via reports record individual process decisions.
pub use pcb::{
    BoardBoundsError, BoardContourError, BoardContourOrientation, CardinalRotation,
    ClearanceStatus, DrillBoardClearanceReport, NetId, PadBoardClearanceReport, PcbBoardOutline,
    PcbCardinalRectPad, PcbCircularPad, PcbConvexBoardOutline, PcbOrthogonalBoardOutline,
    PcbPadFacts, PcbRectPad, PcbRoundedRectPad, PcbRoundedRectPadFacts, PcbTrace, PcbTraceFacts,
    PcbViaStack, RectPadCheck, RectPadError, TraceClearanceReport, TraceLayer, TraceWidthClass,
    ViaAnnularRingReport, ViaAspectRatioReport, ViaDrillIntent, ViaDrillPolicyClass,
    ViaDrillPolicyReport, ViaError, ViaFabricationAcceptance, ViaFabricationError,
    ViaFabricationField, ViaFabricationPolicy, ViaFabricationReport, ViaLayerError,
    ViaLayerSpanRelation, ViaLayerSpanReport, ViaLayerTransitionClass, ViaLayerTransitionReport,
    ViaTransitionPolicyReport, certify_via_fabrication_policy,
    check_cardinal_rect_pad_board_clearance, check_circular_pad_board_clearance,
    check_rect_pad_board_clearance, check_rounded_rect_pad_board_clearance,
    check_trace_board_clearance, check_trace_cardinal_rect_pad_clearance, check_trace_clearance,
    check_trace_convex_board_clearance, check_trace_orthogonal_board_clearance,
    check_trace_pad_clearance, check_trace_rect_pad_clearance,
    check_trace_rounded_rect_pad_clearance, check_trace_via_clearance,
    check_trace_via_drill_clearance, check_via_drill_board_clearance,
};
/// Test swept traces and circular pads against the inside of a disk.
pub use pcb_circular_board::{
    PcbCircularBoardOutline, PcbCircularBoardOutlineFacts,
    check_circular_pad_circular_board_clearance, check_trace_circular_board_clearance,
};
/// Check a strictly convex polygon pad against the board or a swept trace.
pub use pcb_convex_pad::{
    PcbConvexPad, PcbConvexPadFacts, check_convex_pad_board_clearance,
    check_trace_convex_pad_clearance,
};
/// A spine and diameter describe the board boundary used for trace and circular pad
/// clearance.
pub use pcb_obround_board::{
    PcbObroundBoardOutline, PcbObroundBoardOutlineFacts,
    check_circular_pad_obround_board_clearance, check_trace_obround_board_clearance,
};
/// Check capsule-shaped copper using its center segment and diameter.
pub use pcb_obround_pad::{
    PcbObroundPad, PcbObroundPadFacts, check_obround_pad_board_clearance,
    check_trace_obround_pad_clearance,
};
/// Test board and trace separation from a rectangular pad in its own orientation.
pub use pcb_oriented::{
    PcbOrientedRectPad, PcbOrientedRectPadFacts, check_oriented_rect_pad_board_clearance,
    check_trace_oriented_rect_pad_clearance,
};
/// Rectilinear pad checks retain concavities in the supplied polygon.
pub use pcb_orthogonal_pad::{
    PcbOrthogonalPad, PcbOrthogonalPadFacts, check_orthogonal_pad_board_clearance,
    check_trace_orthogonal_pad_clearance,
};
/// The polynomial speed of a Pythagorean hodograph supports exact length and inverse
/// candidate replay.
pub use ph::{
    CubicPhFacts, CubicPhInverseLengthReport, CubicPythagoreanHodograph, PhCurveError,
    QuinticPhFacts, QuinticPhInverseLengthReport, QuinticPythagoreanHodograph,
    certify_cubic_ph_inverse_length, certify_quintic_ph_inverse_length,
};
/// Verify a supplied quintic span against oriented endpoint requirements.
pub use ph_smoothing::{
    QuinticPhG1SmoothingReport, certify_quintic_ph_g1_smoothing,
    certify_quintic_ph_g1_smoothing_between,
};
/// Route candidates, feed schedules and machine limits require independent checks of
/// the retained constraints.
pub use routing::{
    AccelerationLimitedFeedProfileClass, AccelerationLimitedFeedTimeReport,
    AffineSpanAxisProjection, AxisMotionLimits, AxisProjectedMotionLimitsReport,
    AxisProjectionBottleneck, AxisProjectionRowReport, ConstantFeedTimeReport,
    CornerLookaheadJoinClass, CornerLookaheadJoinReport, CornerLookaheadLimitReport,
    DifferentialPairSkewReport, FeedPathElement, JerkFeasibleNodeComponent,
    JerkLimitedFeedTimeReport, JerkRampElementPhaseReport, JerkRampFeedScheduleReport,
    JerkRampPhaseProposal, JerkRampPhaseReport, JerkRampSpanProposal, JerkRampSpanReport,
    KeepoutAwareDetourMeander, LengthMatchProblem, LookaheadFeedPlanningLimits,
    LookaheadFeedSchedule, LookaheadFeedScheduleReport, LookaheadSpanTransitionReport,
    MeanderCandidatePlacementReport, MeanderError, MeanderKeepout,
    MeanderKeepoutCandidatePlacementReport, MeanderKeepoutPlacementReport, MeanderObstacle,
    MeanderPlacementCandidate, MeanderPlacementReport, MeanderPlacementSlot, MultiDetourMeander,
    MultiPhaseJerkRampFeedScheduleReport, NonUniformDetourMeander, ObstacleAwareDetourMeander,
    PlannedAxisProjectedMotionLimits, PlannedJerkFeasibleLookaheadSchedule,
    PlannedLookaheadFeedSchedule, PlannedMonotonicJerkTransition, RouteCertificationError,
    SingleDetourMeander, alternating_detour_meander, certify_acceleration_limited_feed_time,
    certify_acceleration_limited_feed_time_for_path, certify_axis_projected_motion_limits,
    certify_constant_feed_time, certify_constant_feed_time_for_path,
    certify_corner_lookahead_limits, certify_differential_pair_skew,
    certify_jerk_ramp_feed_schedule, certify_length_extension, certify_lookahead_feed_schedule,
    certify_multi_phase_jerk_ramp_feed_schedule, certify_symmetric_jerk_limited_feed_time,
    certify_symmetric_jerk_limited_feed_time_for_path, classify_meander_candidate_slots,
    classify_meander_candidate_slots_with_keepouts, classify_meander_placement_slots,
    classify_meander_placement_slots_with_keepouts, keepout_aware_detour_meander,
    length_match_problem, multi_detour_meander, nonuniform_detour_meander,
    obstacle_aware_detour_meander, plan_axis_projected_motion_limits,
    plan_jerk_feasible_lookahead_schedule, plan_lookahead_feed_schedule,
    plan_monotonic_jerk_transition, single_detour_meander,
};
/// A directed finite segment carries its endpoints, bounds and available axial
/// ordering evidence.
pub use segment::{
    Axis, LinePathSegment, LinePathSegmentError, LinePathSegmentFacts, SegmentParameterOrder,
};
/// Lower domain requirements into solver expressions for subsequent candidate replay.
pub use solve::{
    PcbConstraintSet, RectangularRegion, ToolpathConstraintSet, bezier_offset_sample_constraints,
    center_clearance_squared_constraint, constant_feed_time_equation,
    differential_pair_skew_equation, length_match_equation, rectangular_difference_area_equation,
    rectangular_region_area_equation, rectangular_region_containment_constraints,
    symmetric_jerk_limited_feed_time_equation,
};
/// Import, export and audit the supported fixed-grid route records and their rule
/// scopes.
pub use specctra::{
    SpecctraArcWireRecord, SpecctraGridArcWireRecord, SpecctraGridKeepoutRecord,
    SpecctraGridKeepoutShape, SpecctraGridRouteRecords, SpecctraGridRouteRuleRecord,
    SpecctraGridTraceRecord, SpecctraGridViaRecord, SpecctraImportError, SpecctraKeepoutRecord,
    SpecctraLayerAlias, SpecctraNetAlias, SpecctraParseError, SpecctraRoute, SpecctraRouteArc,
    SpecctraRouteBezier, SpecctraRouteRuleAudit, SpecctraRouteRuleAuditError,
    SpecctraRouteRuleItemAudit, SpecctraRouteRuleItemKind, SpecctraRouteRuleRecord,
    SpecctraRouteRuleScopeClass, SpecctraRouteRuleTraceClearanceAudit,
    SpecctraRouteRuleTraceClearancePairAudit, SpecctraRouteRuleTraceClearanceStatus,
    SpecctraRouteRuleWidthStatus, SpecctraRuleField, SpecctraTraceRecord, SpecctraViaRecord,
    audit_specctra_route_rule_widths, audit_specctra_trace_rule_clearances,
    export_specctra_trace_record, export_specctra_via_record, import_specctra_arc_wire_record,
    import_specctra_keepout_record, import_specctra_text_route, import_specctra_trace_record,
    import_specctra_via_record, parse_specctra_grid_route_records,
    parse_specctra_grid_trace_records, serialize_specctra_grid_arc_wire_records,
    serialize_specctra_grid_keepout_records, serialize_specctra_grid_route_records,
    serialize_specctra_grid_route_rule_records, serialize_specctra_grid_trace_records,
    serialize_specctra_grid_via_records, specctra_grid_arc_wire_record,
    specctra_grid_keepout_record, specctra_grid_route_rule_record, specctra_grid_trace_record,
    specctra_grid_via_record,
};
/// Retain centerline and width facts together for tool or trace clearance.
pub use swept::{DimensionError, SweptLineSegment, SweptLineSegmentFacts, WireWidth};
/// Test endpoint continuity and forward alignment with exact vector relations.
pub use tangent::{
    G1ChainCertificationReport, G1JoinProblem, TangentAlignment, TangentAlignmentProblem,
    TangentChainReport, TangentJoinClass, TangentJoinReport, TangentSpan, certify_g1_chain,
    certify_g1_join_candidate, certify_tangent_alignment_candidate, classify_tangent_alignment,
    classify_tangent_chain, classify_tangent_join, g1_join_problem,
    oriented_tangent_alignment_problem, tangent_alignment_problem, tangent_cross, tangent_dot,
    tangent_norm_squared,
};
